// SPDX-License-Identifier: AGPL-3.0-only

use std::collections::{BTreeMap, BTreeSet};
use std::os::unix::net::UnixStream;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::Duration;

use cerulion_core::graph_replay::{self as wire, Command, Emission, Event, Grant};

use super::super::log::{EntityId, EntityKind, LoadedLog, NodeState, OutputKind, Record};
use super::super::{gate::GraphAnswers, log::GraphQuery};
use super::{AnyBridge, Binding, Endpoint, StagedFrame, State};

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub(super) struct Waiter {
    pub thread: u32,
    pub set: usize,
}

enum Turn {
    Idle,
    Queued(Grant),
    Offered {
        id: u64,
        recorded_take: Option<u64>,
        owner: Waiter,
        key: usize,
        topic: String,
    },
    Taken {
        id: u64,
        recorded_take: Option<u64>,
        owner: Waiter,
        topic: String,
        outputs: Vec<Emission>,
        bytes: usize,
    },
    Restoring,
    Finished,
    Failed(String),
}

pub(super) enum Park {
    Grant { grant: Grant, key: usize },
    Finished,
}

struct Admissions {
    turn: Turn,
    queries: BTreeMap<Option<u64>, GraphAnswers>,
    last_grant: Option<u64>,
    sets: BTreeMap<Waiter, Attachments>,
    clock_guards: BTreeMap<usize, Waiter>,
}

#[derive(Clone, Default, Eq, PartialEq)]
pub(super) struct Attachments {
    pub topics: BTreeMap<String, usize>,
    pub guards: BTreeSet<usize>,
}

impl Attachments {
    fn unresolved_clock_wake(&self) -> String {
        let topic = self
            .topics
            .keys()
            .next()
            .map_or("an executor without subscriptions", String::as_str);
        format!("/clock triggered a guard on {topic}; its timer work cannot be ordered")
    }
}

struct Control {
    admissions: Mutex<Admissions>,
    changed: Condvar,
    channel: Mutex<UnixStream>,
}

pub(super) struct GraphWorker {
    control: Arc<Control>,
    schemas: BTreeMap<(bool, String), u64>,
}

fn hidden(topic: &str) -> bool {
    matches!(topic, "/clock" | "/tf" | "/tf_static")
}

pub(super) fn housekeeping(topic: &str) -> bool {
    matches!(topic, "/rosout" | "/parameter_events")
}

impl Control {
    fn lock(&self) -> MutexGuard<'_, Admissions> {
        self.admissions.lock().unwrap_or_else(|p| p.into_inner())
    }

    fn send(&self, event: Event) -> Result<(), String> {
        let mut channel = self.channel.lock().unwrap_or_else(|p| p.into_inner());
        wire::send(&mut *channel, &event)
            .map_err(|error| format!("graph control write failed: {error}"))
    }

    fn fail(&self, reason: &str) {
        let mut state = self.lock();
        if !matches!(state.turn, Turn::Failed(_) | Turn::Finished) {
            state.turn = Turn::Failed(reason.to_string());
            let _ = self.send(Event::Failed {
                reason: reason.to_string(),
            });
        }
        self.changed.notify_all();
    }

    fn run(&self, mut reader: UnixStream, mut anchor: Option<(u64, Vec<NodeState>)>) {
        loop {
            let command: Command = match wire::recv(&mut reader) {
                Ok(command) => command,
                Err(error) => {
                    tracing::error!(error = %error, "graph replay lost the supervisor");
                    // A foreign callback may never return to an executor or honor SIGINT.
                    super::signal_process(super::SIGKILL);
                    return;
                }
            };
            let finished = matches!(command, Command::Finish);
            if let Err(reason) = self.command(command, &mut anchor) {
                self.fail(&reason);
                super::request_shutdown();
                return;
            }
            if finished {
                super::request_shutdown();
                return;
            }
        }
    }

    fn command(
        &self,
        command: Command,
        anchor: &mut Option<(u64, Vec<NodeState>)>,
    ) -> Result<(), String> {
        let mut state = self.lock();
        if !matches!(state.turn, Turn::Idle) {
            return Err(
                "the supervisor issued a command before the outstanding grant returned".into(),
            );
        }
        match command {
            Command::Grant(grant) => {
                if state.last_grant.is_some_and(|id| id >= grant.id) {
                    return Err(format!("repeated or decreasing graph grant {}", grant.id));
                }
                state.last_grant = Some(grant.id);
                state.turn = Turn::Queued(grant);
            }
            Command::Restore { anchor_k } => {
                let (_, states) = anchor
                    .take()
                    .filter(|(k, _)| *k == anchor_k)
                    .ok_or_else(|| format!("no planned state anchor at {anchor_k}"))?;
                if state.sets.is_empty() {
                    return Err("cannot restore before the participant has parked".into());
                }
                state.turn = Turn::Restoring;
                drop(state);
                crate::api::state_hooks::restore(&states).map_err(|error| error.to_string())?;
                state = self.lock();
                if !matches!(state.turn, Turn::Restoring) {
                    return Err("participant left its barrier while restoring".into());
                }
                state.turn = Turn::Idle;
                self.send(Event::Restored { anchor_k })?;
            }
            Command::Finish => {
                state.turn = Turn::Finished;
                self.send(Event::Finished)?;
            }
        }
        self.changed.notify_all();
        Ok(())
    }
}

impl GraphWorker {
    pub(super) fn connect(log: &LoadedLog) -> Result<Self, String> {
        let recording = super::graph_recording::summarize(log)?;
        let anchor = recording
            .cut
            .as_ref()
            .and_then(|cut| cut.anchor_k)
            .map(|k| {
                log.records
                    .iter()
                    .find_map(|record| match record {
                        Record::Anchor(anchor) if anchor.k == k => Some((k, anchor.states.clone())),
                        _ => None,
                    })
                    .ok_or_else(|| format!("the selected state anchor {k} is missing"))
            })
            .transpose()?;
        let schemas = recording
            .endpoints
            .iter()
            .map(|e| ((e.publisher, e.topic.clone()), e.schema_hash))
            .collect();
        let reader = wire::connect()
            .map_err(|error| format!("cannot connect to graph supervisor: {error}"))?;
        let mut writer = reader.try_clone().map_err(|e| e.to_string())?;
        writer
            .set_write_timeout(Some(Duration::from_secs(10)))
            .map_err(|e| e.to_string())?;
        wire::send_registration(&mut writer, recording)
            .map_err(|e| format!("cannot send graph recording: {e}"))?;
        let control = Arc::new(Control {
            admissions: Mutex::new(Admissions {
                turn: Turn::Idle,
                queries: super::graph::callback_queries(&log.records)?,
                last_grant: None,
                sets: BTreeMap::new(),
                clock_guards: BTreeMap::new(),
            }),
            changed: Condvar::new(),
            channel: Mutex::new(writer),
        });
        let inbound = Arc::clone(&control);
        std::thread::Builder::new()
            .name("graph replay control".into())
            .spawn(move || inbound.run(reader, anchor))
            .map_err(|e| e.to_string())?;
        Ok(Self { control, schemas })
    }

    pub(super) fn bind(
        &self,
        endpoint: &Endpoint,
        st: &State,
        schema: Option<(&AnyBridge, bool)>,
    ) -> Result<Option<EntityId>, String> {
        let direct = st.timeline.endpoints.get(endpoint).copied();
        if !matches!(
            endpoint.kind,
            EntityKind::Publisher | EntityKind::Subscription
        ) || housekeeping(&endpoint.topic)
        {
            return Ok(direct);
        }
        if st
            .bindings
            .values()
            .any(|b| b.endpoint.kind == endpoint.kind && b.endpoint.topic == endpoint.topic)
        {
            return Err(format!("ambiguous graph endpoint on {}", endpoint.topic));
        }
        let bridge = schema
            .map(|(bridge, _)| bridge)
            .ok_or_else(|| format!("missing graph schema on {}", endpoint.topic))?;
        match self.schemas.get(&(
            endpoint.kind == EntityKind::Publisher,
            endpoint.topic.clone(),
        )) {
            Some(expected) if *expected != bridge.schema_hash() => {
                return Err(format!(
                    "recorded and live schema differ on {}",
                    endpoint.topic
                ));
            }
            None if endpoint.kind == EntityKind::Subscription => {
                return Err(format!(
                    "no graph input route for the new subscription {}",
                    endpoint.topic
                ));
            }
            _ => {}
        }
        if direct.is_some() {
            return Ok(direct);
        }
        let mut matched = st
            .timeline
            .endpoints
            .iter()
            .filter(|(e, _)| e.kind == endpoint.kind && e.topic == endpoint.topic);
        match (matched.next(), matched.next()) {
            (None, _) => Ok(None),
            (Some((_, &id)), None)
                if endpoint.kind == EntityKind::Subscription
                    && matches!(endpoint.topic.as_str(), "/tf" | "/tf_static") =>
            {
                Ok(Some(id))
            }
            _ => Err(format!(
                "cannot uniquely bind the recorded owner of {}",
                endpoint.topic
            )),
        }
    }

    pub(super) fn park(
        &self,
        owner: Waiter,
        attached: Attachments,
        other_work: bool,
        finite_wait: bool,
    ) -> Result<Park, String> {
        let mut state = self.control.lock();
        if matches!(state.turn, Turn::Finished | Turn::Failed(_)) {
            return match &state.turn {
                Turn::Failed(e) => Err(e.clone()),
                _ => Ok(Park::Finished),
            };
        }
        if attached.guards.iter().any(|key| {
            state
                .clock_guards
                .get(key)
                .is_some_and(|origin| *origin != owner)
        }) {
            return Err(attached.unresolved_clock_wake());
        }
        let topics = &attached.topics;
        let has_clock = topics.contains_key("/clock");
        let has_tf = topics.contains_key("/tf") || topics.contains_key("/tf_static");
        if (has_clock || has_tf)
            && (other_work || (has_clock && has_tf) || topics.keys().any(|t| !hidden(t)))
        {
            return Err(format!(
                "cannot order {} on a wait set shared with application work",
                if has_clock { "/clock" } else { "/tf" }
            ));
        }
        if finite_wait {
            let topic = topics.keys().next().map_or("unlabelled", String::as_str);
            return Err(format!("cannot exclude a timer on the {topic} wait set"));
        }
        if state.sets.iter().any(|(w, competing)| {
            *w != owner && topics.keys().any(|t| competing.topics.contains_key(t))
        }) {
            return Err("a graph subscription is attached to more than one wait set".into());
        }
        if state.sets.get(&owner) != Some(&attached) {
            state.sets.insert(owner, attached.clone());
            self.control.send(Event::Parked {
                topics: topics.keys().cloned().collect(),
            })?;
        }
        match &state.turn {
            Turn::Offered {
                owner: granted,
                topic,
                ..
            } if owner.thread == granted.thread => {
                return Err(format!(
                    "executor reentered wait before taking its grant on {topic}"
                ))
            }
            Turn::Taken {
                owner: granted,
                topic,
                ..
            } if owner.thread == granted.thread && owner.set != granted.set => {
                return Err(format!(
                    "executor reentered a different wait set after taking {topic}"
                ))
            }
            Turn::Taken { owner: granted, .. } if *granted == owner => {
                let Turn::Taken { id, outputs, .. } =
                    std::mem::replace(&mut state.turn, Turn::Idle)
                else {
                    unreachable!()
                };
                self.control.send(Event::Complete { id, outputs })?;
            }
            _ => {}
        }
        loop {
            match &state.turn {
                Turn::Queued(grant) if topics.contains_key(&grant.endpoint) => {
                    let Turn::Queued(grant) = std::mem::replace(&mut state.turn, Turn::Idle) else {
                        unreachable!()
                    };
                    let key = topics[&grant.endpoint];
                    state.turn = Turn::Offered {
                        id: grant.id,
                        recorded_take: grant.recorded_take,
                        owner,
                        key,
                        topic: grant.endpoint.clone(),
                    };
                    return Ok(Park::Grant { grant, key });
                }
                Turn::Finished => return Ok(Park::Finished),
                Turn::Failed(reason) => return Err(reason.clone()),
                _ => {}
            }
            state = self
                .control
                .changed
                .wait(state)
                .unwrap_or_else(|p| p.into_inner());
        }
    }

    pub(super) fn starting(&self) -> bool {
        let state = self.control.lock();
        state.last_grant.is_none() && matches!(state.turn, Turn::Idle)
    }

    pub(super) fn query(
        &self,
        thread: u32,
        query: GraphQuery,
        name: &str,
    ) -> Result<(i32, u64), String> {
        let mut state = self.control.lock();
        let at = match &state.turn {
            Turn::Taken {
                recorded_take: Some(k),
                owner,
                ..
            } if owner.thread == thread => Some(*k),
            Turn::Idle if state.last_grant.is_none() => None,
            _ => {
                return Err(format!(
                    "graph query {query:?} on {name} has no recorded callback"
                ))
            }
        };
        state
            .queries
            .get_mut(&at)
            .and_then(|answers| answers.next(query, name))
            .map(|g| (g.ret, g.answer))
            .ok_or_else(|| {
                format!("no recorded answer for graph query {query:?} on {name} at {at:?}")
            })
    }

    pub(super) fn guard_triggered(&self, key: usize, thread: u32) {
        let mut state = self.control.lock();
        let origin = match &state.turn {
            Turn::Taken { owner, topic, .. } if owner.thread == thread && topic == "/clock" => {
                *owner
            }
            _ => return,
        };
        // An override ROS clock can wake a timer guard even when RCL passed
        // an infinite timeout. Its callback runs above RMW on the target set.
        // TimeSource can notify its own executor after the callback. That executor
        // cannot advance its clock while parked; a due timer makes its next RCL
        // wait nonblocking. Another already parked set can run a newly due timer.
        state.clock_guards.insert(key, origin);
        if let Some((_, target)) = state
            .sets
            .iter()
            .find(|(owner, set)| **owner != origin && set.guards.contains(&key))
        {
            let reason = target.unresolved_clock_wake();
            drop(state);
            self.control.fail(&reason);
        }
    }

    pub(super) fn guard_destroyed(&self, key: usize) {
        let mut state = self.control.lock();
        state.clock_guards.remove(&key);
        for attached in state.sets.values_mut() {
            attached.guards.remove(&key);
        }
    }

    pub(super) fn taken(&self, key: usize, thread: u32) -> Result<(), String> {
        let mut state = self.control.lock();
        match std::mem::replace(&mut state.turn, Turn::Idle) {
            Turn::Offered {
                id,
                recorded_take,
                owner,
                key: granted,
                topic,
            } if key == granted && thread == owner.thread => {
                state.turn = Turn::Taken {
                    id,
                    recorded_take,
                    owner,
                    topic,
                    outputs: Vec::new(),
                    bytes: 0,
                };
                Ok(())
            }
            original => {
                state.turn = original;
                Err("a subscription took a graph grant outside its owning executor".into())
            }
        }
    }

    pub(super) fn published(
        &self,
        binding: Option<&Binding>,
        kind: OutputKind,
        staged: Option<StagedFrame>,
        thread: u32,
    ) -> Result<(), String> {
        let binding = binding.ok_or("graph publish came from an unbound endpoint")?;
        let topic = &binding.endpoint.topic;
        if kind == OutputKind::Publish && housekeeping(topic) {
            return Ok(());
        }
        let schema = binding
            .output_schema
            .as_ref()
            .ok_or_else(|| format!("missing schema for graph output on {topic}"))?;
        let Some(StagedFrame::Publish(frame)) = staged else {
            return Err(format!(
                "graph output on {topic} has no supported publish frame"
            ));
        };
        let mut state = self.control.lock();
        let Turn::Taken {
            owner,
            topic: cause,
            outputs,
            bytes,
            ..
        } = &mut state.turn
        else {
            return Err(format!("publish on {topic} outside a consumed graph grant"));
        };
        if thread != owner.thread || hidden(cause) {
            return Err(format!(
                "publish on {topic} has no application turn for its executor"
            ));
        }
        *bytes = bytes
            .checked_add(frame.len())
            .filter(|n| *n <= wire::MAX_PACKET / 4 && outputs.len() < 4096)
            .ok_or_else(|| format!("graph turn exceeded its output limit on {topic}"))?;
        outputs.push(Emission {
            topic: topic.clone(),
            schema_name: schema.schema_name.clone(),
            schema_hash: schema.schema_hash,
            fixed_size: schema.wire_fixed_size,
            frame,
        });
        Ok(())
    }

    pub(super) fn stopping(&self, failure: Option<&str>) {
        self.control
            .fail(failure.unwrap_or("ROS process shut down before the graph finished"));
    }

    pub(super) fn retired(&self, set: usize) {
        let mut state = self.control.lock();
        state.sets.retain(|owner, _| owner.set != set);
        if matches!(&state.turn, Turn::Offered { owner, .. } | Turn::Taken { owner, .. } if owner.set == set)
        {
            drop(state);
            self.control
                .fail("the granted wait set was destroyed before its executor returned");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn worker() -> (GraphWorker, UnixStream) {
        let (tx, rx) = UnixStream::pair().unwrap();
        rx.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        (
            GraphWorker {
                control: Arc::new(Control {
                    admissions: Mutex::new(Admissions {
                        turn: Turn::Idle,
                        queries: BTreeMap::new(),
                        last_grant: None,
                        sets: BTreeMap::new(),
                        clock_guards: BTreeMap::new(),
                    }),
                    changed: Condvar::new(),
                    channel: Mutex::new(tx),
                }),
                schemas: BTreeMap::new(),
            },
            rx,
        )
    }

    const WAITER: Waiter = Waiter { thread: 3, set: 12 };
    fn topics(name: &str) -> Attachments {
        Attachments {
            topics: BTreeMap::from([(name.to_owned(), 9)]),
            guards: BTreeSet::new(),
        }
    }

    fn offer(w: &GraphWorker) {
        w.control
            .command(
                Command::Grant(Grant {
                    id: 1,
                    recorded_take: Some(137),
                    epoch: 42,
                    endpoint: "/plan".into(),
                    sequence: 8,
                    writer: [1; 16],
                    source_ts: 37,
                    received_ts: 39,
                    frame: vec![7],
                }),
                &mut None,
            )
            .unwrap();
        assert!(matches!(
            w.park(WAITER, topics("/plan"), false, false),
            Ok(Park::Grant { key: 9, .. })
        ));
    }

    #[test]
    fn a_take_and_return_to_the_granted_wait_set_completes_exactly_one_turn() {
        let (w, mut rx) = worker();
        offer(&w);
        assert!(matches!(wire::recv(&mut rx), Ok(Event::Parked { .. })));
        w.taken(9, WAITER.thread).unwrap();
        std::thread::scope(|scope| {
            let reentry = scope.spawn(|| w.park(WAITER, topics("/plan"), false, false));
            let event: Event = wire::recv(&mut rx).unwrap();
            assert!(matches!(event, Event::Complete { id:1, outputs } if outputs.is_empty()));
            w.control.command(Command::Finish, &mut None).unwrap();
            assert!(matches!(reentry.join().unwrap(), Ok(Park::Finished)));
        });
    }

    #[test]
    fn callback_graph_answers_follow_the_original_take_and_calling_executor() {
        use crate::replay::log::{GraphRec, TakeKind, TakeRec, WaitRec};
        let query = GraphQuery::CountPublishers;
        let graph = |k, thread, answer| {
            Record::Graph(GraphRec {
                k,
                thread,
                query,
                name: "/samples".into(),
                ret: 0,
                answer,
            })
        };
        let take = |k| {
            Record::Take(TakeRec {
                k,
                thread: 19,
                entity: 1,
                kind: TakeKind::Message,
                ret: 0,
                taken: true,
                seq: 0,
                source_ts: 0,
                received_ts: 0,
                guid: [0; 16],
                body: vec![],
            })
        };
        let (w, _rx) = worker();
        w.control.lock().queries = super::super::graph::callback_queries(&[
            graph(1, 19, 0),
            take(115),
            graph(116, 19, 9),
            take(137),
            Record::Wait(WaitRec {
                k: 138,
                thread: 4,
                ret: 0,
                timeout_ns: -1,
                attached: vec![],
                ready: vec![],
            }),
            graph(139, 19, 1),
            graph(140, 19, 2),
        ])
        .unwrap();
        assert_eq!(w.query(1, query, "/samples"), Ok((0, 0)));
        offer(&w);
        w.taken(9, WAITER.thread).unwrap();
        assert!(w.query(4, query, "/samples").is_err());
        for expected in [1, 2] {
            assert_eq!(w.query(WAITER.thread, query, "/samples"), Ok((0, expected)));
        }
        assert!(w.query(WAITER.thread, query, "/samples").is_err());
        if let Turn::Taken { recorded_take, .. } = &mut w.control.lock().turn {
            *recorded_take = None;
        }
        assert!(w
            .query(WAITER.thread, query, "/samples")
            .unwrap_err()
            .contains("no recorded callback"));
    }

    #[test]
    fn a_different_set_even_on_the_same_thread_cannot_return_another_callbacks_grant() {
        let (w, _rx) = worker();
        offer(&w);
        assert!(w.taken(9, WAITER.thread + 1).is_err());
        assert!(w.taken(8, WAITER.thread).is_err());
        assert!(
            matches!(w.park(WAITER, topics("/plan"), false, false), Err(why) if why.contains("before taking"))
        );
        w.taken(9, WAITER.thread).unwrap();
        let wrong = Waiter {
            set: WAITER.set + 1,
            ..WAITER
        };
        assert!(
            matches!(w.park(wrong, topics("/tf"), false, false), Err(why) if why.contains("different wait set"))
        );
        assert!(w.control.command(Command::Finish, &mut None).is_err());
    }

    #[test]
    fn an_unproved_combined_wait_set_is_refused_before_sending_parked() {
        let (w, _rx) = worker();
        let both = Attachments {
            topics: BTreeMap::from([("/tf".into(), 1), ("/samples".into(), 2)]),
            guards: BTreeSet::new(),
        };
        assert!(matches!(w.park(WAITER, both, false, false), Err(why) if why.contains("/tf")));
        assert!(
            matches!(w.park(WAITER, topics("/clock"), false, true), Err(why) if why.contains("timer"))
        );
        assert!(
            matches!(w.park(WAITER, topics("/stage"), false, true), Err(why) if why.contains("timer on the /stage"))
        );
    }

    #[test]
    fn only_an_attached_guard_triggered_by_the_consuming_clock_thread_refuses_the_wait_set() {
        let (w, mut rx) = worker();
        let app = Waiter { thread: 4, set: 13 };
        let mut attached = topics("/stage");
        attached.guards.insert(37);
        std::thread::scope(|scope| {
            let parked = scope.spawn(|| w.park(app, attached, false, false));
            assert!(matches!(wire::recv(&mut rx), Ok(Event::Parked { .. })));
            w.control.lock().turn = Turn::Taken {
                id: 3,
                recorded_take: Some(317),
                owner: WAITER,
                topic: "/clock".into(),
                outputs: Vec::new(),
                bytes: 0,
            };
            let mut clock = topics("/clock");
            clock.guards.insert(58);
            w.control.lock().sets.insert(WAITER, clock);
            w.guard_triggered(58, WAITER.thread);
            w.guard_triggered(37, app.thread);
            w.guard_triggered(91, WAITER.thread);
            assert!(matches!(w.control.lock().turn, Turn::Taken { .. }));
            w.guard_triggered(37, WAITER.thread);
            assert!(
                matches!(wire::recv(&mut rx), Ok(Event::Failed { reason }) if reason.contains("/stage"))
            );
            assert!(matches!(parked.join().unwrap(), Err(why) if why.contains("/clock")));
        });
    }
}
