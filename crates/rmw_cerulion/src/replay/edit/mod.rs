mod feed;
mod graph;
mod graph_recording;
mod outbag;
mod participant;
mod report;
mod sched;
mod timeline;

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use cerulion_bag::TopicSchema;
use cerulion_core::graph_replay::SOCKET_ENV;
use cerulion_core::transport::service::{
    derive_client_guid, reply_topic, request_topic, ServiceEnvelope,
};
use cerulion_core::wire::WireHeader;

use super::log::{
    EntityId, EntityKind, GraphQuery, LoadedLog, LogEnding, OutputKind, ProcessHeader, TakeKind,
    TakeRec,
};
use super::oracle::Out;
use super::{detect::Detector, holds_python_gil, null_events, thread_ix, WaitArrays};
use crate::bridge::AnyBridge;
use crate::ffi::{self, RMW_RET_ERROR, RMW_RET_OK, RMW_RET_TIMEOUT};
use crate::runtime::GuardConditionState;
use feed::BagFeed;
use outbag::{BagStatus, OutBag};
pub(super) use outbag::{RpcFrame, StagedFrame};
use participant::{Attachments, GraphWorker, Park, Waiter};
use report::{Deviation, Fingerprint, Provenance, Report};
use sched::{decide, Decision, Phase, Sched, Token, World};
use timeline::{Endpoint, Event, Mailbox, Pos, Timeline};

const START_QUIET: Duration = Duration::from_millis(60);
const START_LIMIT: Duration = Duration::from_millis(400);
const TURN_LIMIT: Duration = Duration::from_secs(5);
const DRAIN_LIMIT: Duration = Duration::from_millis(100);
const DONE_IDLE: Duration = Duration::from_millis(20);

#[derive(Debug, PartialEq, Eq)]
pub(crate) struct EditRequest {
    pub log: PathBuf,
    pub input_bag: Option<PathBuf>,
    pub record_out: Option<PathBuf>,
}

pub(super) enum GuardRole {
    NodeGraph(String),
    OpaqueLive,
}

struct Binding {
    endpoint: Endpoint,
    recorded: Option<EntityId>,
    mailbox: Mailbox,
    feed_latched: Option<bool>,
    output_schema: Option<TopicSchema>,
    graph_input: Option<feed::FrameLayout>,
    pending_requests: BTreeSet<i64>,
}

struct State {
    timeline: Timeline,
    feed: Option<BagFeed>,
    outbag: Option<OutBag>,
    stimulus: BTreeMap<u32, u64>,
    clock_stamp: u64,
    cursor: Pos,
    sched: Sched,
    first_wait: Option<Instant>,
    last_creation: Instant,
    pending_deadline: Option<Instant>,
    waited_threads: BTreeSet<u32>,
    nodes: BTreeMap<String, Option<usize>>,
    seen_nodes: BTreeSet<String>,
    guards: BTreeMap<usize, GuardRole>,
    names: BTreeSet<Endpoint>,
    bindings: BTreeMap<usize, Binding>,
    attached: BTreeMap<EntityId, usize>,
    matched_requests: BTreeSet<(EntityId, i64)>,
    waiters: BTreeMap<u32, Vec<usize>>,
    clock_only: BTreeMap<u32, bool>,
    missing: BTreeMap<Endpoint, usize>,
    skipped: BTreeMap<Endpoint, usize>,
    report: Report,
    failure: Option<String>,
}

pub(crate) struct EditSession {
    path: PathBuf,
    capture: bool,
    state: Mutex<State>,
    epoch: Mutex<u64>,
    changed: Condvar,
    detector: Detector,
    worker: Option<GraphWorker>,
}

fn executable(cmdline: &[String]) -> Result<&[String], String> {
    let bad = || "the delivery log does not identify a supported executable".to_string();
    let program = cmdline.first().filter(|s| !s.is_empty()).ok_or_else(bad)?;
    let filename = std::path::Path::new(program)
        .file_name()
        .and_then(|s| s.to_str());
    if filename.is_some_and(|s| s.starts_with("python")) {
        let script = cmdline
            .iter()
            .enumerate()
            .skip(1)
            .find(|(_, arg)| !arg.starts_with('-'));
        let (i, _) = script.ok_or_else(bad)?;
        if cmdline[1..i].iter().any(|a| {
            a.starts_with("-m") || a.starts_with("-c") || a.starts_with("-W") || a.starts_with("-X")
        }) {
            return Err(bad());
        }
        Ok(&cmdline[..=i])
    } else {
        Ok(&cmdline[..1])
    }
}

fn check_identity(recorded: &ProcessHeader, live: &ProcessHeader) -> Result<(), String> {
    if recorded.format != live.format {
        return Err("delivery log format differs".into());
    }
    if recorded.ros_distro != live.ros_distro {
        return Err("ROS_DISTRO differs from the delivery log".into());
    }
    if recorded.built_for != live.built_for {
        return Err("the rmw build era differs from the delivery log".into());
    }
    if executable(&recorded.cmdline)? != executable(&live.cmdline)? {
        return Err("the executable or Python script differs from the delivery log".into());
    }
    Ok(())
}

impl EditSession {
    pub(super) fn start(request: EditRequest) -> Result<Self, String> {
        if std::env::var_os(SOCKET_ENV).is_some() {
            if request.record_out.is_some() || request.input_bag.is_some() {
                return Err(
                    "a graph worker cannot read a companion bag or write a process output".into(),
                );
            }
            return Self::load(&request, true);
        }
        let log_path = &request.log;
        let report = report::path(log_path);
        if [
            Some(log_path),
            request.input_bag.as_ref(),
            request.record_out.as_ref(),
        ]
        .into_iter()
        .flatten()
        .any(|path| same_artifact(path, &report))
        {
            return Err(
                "rmw_cerulion edit replay refused: the report aliases an input or output file"
                    .into(),
            );
        }
        match Self::load(&request, false) {
            Ok(edit) => Ok(edit),
            Err(why) => {
                let reason = format!("rmw_cerulion edit replay refused: {why}");
                report::write_refused(log_path, &reason);
                Err(reason)
            }
        }
    }

    fn load(request: &EditRequest, graph: bool) -> Result<Self, String> {
        let path = &request.log;
        if let Some(output) = &request.record_out {
            if [Some(path), request.input_bag.as_ref()]
                .into_iter()
                .flatten()
                .any(|input| same_artifact(input, output))
            {
                return Err("the output bag aliases an input file".into());
            }
        }
        let log = if graph {
            LoadedLog::read_for_graph(path)?
        } else {
            LoadedLog::read(path)?
        };
        let live = super::live_header();
        check_identity(&log.header, &live)?;
        let worker = graph.then(|| GraphWorker::connect(&log)).transpose()?;
        let provenance = Provenance::new(&log.header, &live);
        let mut deviations = BTreeSet::new();
        if log.header.cmdline != live.cmdline {
            deviations.insert(Deviation::CommandLine);
        }
        if let LogEnding::Incomplete(reason) = &log.ending {
            deviations.insert(Deviation::IncompleteLog {
                reason: reason.clone(),
            });
        }
        let timeline = Timeline::from_log(log)?;
        let feed =
            request
                .input_bag
                .as_deref()
                .and_then(|path| match BagFeed::load(path, &timeline) {
                    Ok(feed) => Some(feed),
                    Err(refusal) => {
                        tracing::warn!(error = %refusal, "edit replay companion bag refused");
                        deviations.insert(Deviation::FeedRefused {
                            name: "companion bag".into(),
                            refusal,
                        });
                        None
                    }
                });
        let capture = request.record_out.is_some() || worker.is_some();
        let report = Report {
            provenance,
            deviations,
            edited: BTreeMap::new(),
            feed_alignment: feed.as_ref().map(|feed| feed.alignment),
            output_bag: if capture {
                BagStatus::Running
            } else {
                BagStatus::Disabled
            },
        };
        if worker.is_none() {
            report
                .write(path, "running", None, &timeline.outputs)
                .map_err(|e| format!("cannot write edit replay report: {e}"))?;
        }
        let outbag = request
            .record_out
            .as_deref()
            .map(OutBag::open)
            .transpose()?;
        Ok(Self {
            path: path.to_path_buf(),
            capture,
            state: Mutex::new(State {
                timeline,
                feed,
                outbag,
                stimulus: BTreeMap::new(),
                clock_stamp: 0,
                cursor: Pos::default(),
                sched: Sched {
                    phase: Phase::Starting,
                    token: None,
                },
                first_wait: None,
                last_creation: Instant::now(),
                pending_deadline: None,
                waited_threads: BTreeSet::new(),
                nodes: BTreeMap::new(),
                seen_nodes: BTreeSet::new(),
                guards: BTreeMap::new(),
                names: BTreeSet::new(),
                bindings: BTreeMap::new(),
                attached: BTreeMap::new(),
                matched_requests: BTreeSet::new(),
                waiters: BTreeMap::new(),
                clock_only: BTreeMap::new(),
                missing: BTreeMap::new(),
                skipped: BTreeMap::new(),
                report,
                failure: None,
            }),
            epoch: Mutex::new(0),
            changed: Condvar::new(),
            detector: Detector::default(),
            worker,
        })
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn epoch(&self) -> MutexGuard<'_, u64> {
        self.epoch.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub(super) fn wake(&self) {
        let mut epoch = self.epoch();
        *epoch = epoch.wrapping_add(1);
        self.changed.notify_all();
    }

    pub(super) fn guard_woke(&self, key: usize) {
        if let Some(worker) = &self.worker {
            worker.guard_triggered(key, thread_ix());
        }
        self.wake();
    }

    pub(super) fn node(&self, name: String) -> Result<(), String> {
        let mut st = self.lock();
        if st.nodes.contains_key(&name) {
            let why = format!("ambiguous live node {name}");
            let refused = self.refuse(&mut st, &why);
            drop(st);
            if refused {
                request_shutdown();
            }
            return Err(why);
        }
        if !st.timeline.nodes.contains(&name) {
            st.report
                .deviations
                .insert(Deviation::NodeAdded { name: name.clone() });
        }
        st.seen_nodes.insert(name.clone());
        st.nodes.insert(name, None);
        st.last_creation = Instant::now();
        self.wake();
        Ok(())
    }

    pub(super) fn guard(&self, key: usize, role: GuardRole) {
        let mut st = self.lock();
        if let GuardRole::NodeGraph(name) = &role {
            st.nodes.insert(name.clone(), Some(key));
        }
        st.guards.insert(key, role);
        self.wake();
    }

    pub(super) fn endpoint(
        &self,
        kind: EntityKind,
        key: usize,
        topic: &str,
        owner: String,
        schema: Option<(&AnyBridge, bool)>,
    ) -> bool {
        let mut st = self.lock();
        let endpoint = Endpoint {
            owner,
            kind,
            topic: topic.to_string(),
        };
        if !st.names.insert(endpoint.clone()) {
            let refused = self.refuse(
                &mut st,
                &format!("ambiguous live endpoint {}", endpoint.label()),
            );
            drop(st);
            if refused {
                request_shutdown();
            }
            return false;
        }
        let recorded = if let Some(worker) = &self.worker {
            match worker.bind(&endpoint, &st, schema) {
                Ok(id) => id,
                Err(reason) => {
                    drop(st);
                    self.fail(&reason);
                    return false;
                }
            }
        } else {
            st.timeline.endpoints.get(&endpoint).copied()
        };
        let mut mailbox = Mailbox::default();
        let mut feed_latched = None;
        if let Some(id) = recorded {
            st.attached.insert(id, key);
        } else if kind == EntityKind::Subscription {
            let selection = st
                .feed
                .as_ref()
                .zip(schema)
                .map(|(feed, (bridge, latched))| feed.select(topic, bridge, latched))
                .transpose();
            match selection {
                Ok(Some(Some(selection))) => {
                    feed_latched = Some(selection.latched);
                    let frontier = st.cursor;
                    let first_future = selection.frames.partition_point(|f| f.pos <= frontier);
                    if selection.latched && first_future != 0 {
                        let feed = st.feed.as_ref().expect("selected companion feed");
                        mailbox.push(feed.take(selection.frames[first_future - 1]));
                    }
                    for frame in &selection.frames[first_future..] {
                        st.timeline
                            .events
                            .entry(frame.pos)
                            .or_insert(Event::Feed(*frame));
                    }
                }
                Err(refusal) => {
                    tracing::warn!(topic, error = %refusal, "edit replay companion channel refused");
                    st.report.deviations.insert(Deviation::FeedRefused {
                        name: endpoint.label(),
                        refusal,
                    });
                }
                Ok(_) => {}
            }
            if feed_latched.is_none() {
                st.report.deviations.insert(Deviation::Unfed {
                    name: endpoint.label(),
                });
            }
        }
        if kind == EntityKind::Publisher {
            st.report.edited.entry(endpoint.clone()).or_default();
        }
        let output_schema = if self.capture && kind == EntityKind::Publisher {
            schema.map(|(bridge, _)| outbag::schema(topic, bridge))
        } else {
            None
        };
        let graph_input = if self.worker.is_some() && kind == EntityKind::Subscription {
            schema.map(|(bridge, _)| feed::FrameLayout::of(bridge))
        } else {
            None
        };
        st.bindings.insert(
            key,
            Binding {
                endpoint,
                recorded,
                mailbox,
                feed_latched,
                output_schema,
                graph_input,
                pending_requests: BTreeSet::new(),
            },
        );
        st.last_creation = Instant::now();
        self.wake();
        true
    }

    pub(super) fn destroyed(&self, key: usize) {
        let mut st = self.lock();
        if let Some(role) = st.guards.remove(&key) {
            if let Some(worker) = &self.worker {
                worker.guard_destroyed(key);
            }
            if let GuardRole::NodeGraph(name) = role {
                st.nodes.remove(&name);
            }
        }
        if let Some(mut binding) = st.bindings.remove(&key) {
            st.names.remove(&binding.endpoint);
            if let Some(id) = binding.recorded {
                st.attached.remove(&id);
            }
            if let Phase::ClockQueued { key: clock_key, .. } = st.sched.phase {
                if key == clock_key {
                    st.sched.phase = Phase::Playing;
                }
            }
            for sequence in binding.pending_requests {
                st.report.deviations.insert(Deviation::RequestUnanswered {
                    name: binding.endpoint.label(),
                    sequence,
                });
            }
            let dropped = binding.mailbox.discard();
            if dropped != 0 {
                *st.missing.entry(binding.endpoint).or_default() += dropped;
            }
        }
        self.wake();
    }

    fn request_sent(st: &mut State, key: usize, seq: i64, fp: Fingerprint) {
        let id = st.bindings.get(&key).and_then(|binding| binding.recorded);
        let matched =
            id.filter(|&id| {
                st.timeline.requests.get(&(id, seq)).is_some_and(|request| {
                    request.fingerprint == fp && request.response > st.cursor
                }) && st.matched_requests.insert((id, seq))
            });
        if matched.is_some() {
            if let Some(binding) = st.bindings.get_mut(&key) {
                binding.pending_requests.insert(seq);
            }
        } else {
            Self::unanswered(st, key, seq);
        }
    }

    fn unanswered(st: &mut State, key: usize, sequence: i64) {
        if let Some(binding) = st.bindings.get(&key) {
            st.report.deviations.insert(Deviation::RequestUnanswered {
                name: binding.endpoint.label(),
                sequence,
            });
        }
    }

    pub(super) fn take(&self, key: usize, kind: TakeKind) -> Result<Option<TakeRec>, ()> {
        let mut st = self.lock();
        if st.failure.is_some() {
            return Err(());
        }
        let thread = thread_ix();
        if let Some(why) = self
            .detector
            .on_take(thread, st.waited_threads.contains(&thread))
        {
            let refused = self.refuse(&mut st, &why);
            drop(st);
            if refused {
                request_shutdown();
            }
            return Err(());
        }
        if let Some(worker) = &self.worker {
            let rec = st.bindings.get_mut(&key).and_then(|b| b.mailbox.take(kind));
            if rec.is_some() {
                if let Err(reason) = worker.taken(key, thread) {
                    drop(st);
                    self.fail(&reason);
                    return Err(());
                }
            }
            return Ok(rec);
        }
        if st.sched.token.is_some_and(|token| token.thread != thread) {
            return Ok(None);
        }
        let rec = st.bindings.get_mut(&key).and_then(|b| b.mailbox.take(kind));
        if let Some(take) = &rec {
            if !st.bindings.values().any(|b| b.mailbox.is_ready()) {
                st.pending_deadline = None;
            }
            let clock_taken = kind == TakeKind::Message
                && st
                    .bindings
                    .get(&key)
                    .is_some_and(|b| b.endpoint.topic == "/clock");
            if let Ok(stamp) = u64::try_from(take.source_ts) {
                if stamp != 0 || kind == TakeKind::Message {
                    st.stimulus.insert(thread, stamp);
                }
                if clock_taken {
                    st.clock_stamp = stamp;
                }
            }
            if clock_taken {
                st.sched.phase = Phase::Playing;
            }
            let token = st.sched.token.get_or_insert_with(|| Token {
                thread,
                until: Instant::now() + TURN_LIMIT,
                clock_taken: false,
                took_any: false,
            });
            token.clock_taken |= clock_taken;
            token.took_any = true;
            self.wake();
        }
        Ok(rec)
    }

    pub(super) fn capture_enabled(&self) -> bool {
        self.capture
    }

    pub(super) fn output(
        &self,
        key: usize,
        kind: OutputKind,
        out: Out,
        sequence: Option<i64>,
        staged: Option<StagedFrame>,
    ) {
        if out.ret != RMW_RET_OK {
            return;
        }
        let mut st = self.lock();
        if let Some(worker) = &self.worker {
            if let Err(reason) = worker.published(st.bindings.get(&key), kind, staged, thread_ix())
            {
                drop(st);
                self.fail(&reason);
            }
            return;
        }
        let fingerprint = Fingerprint {
            hash: out.hash,
            len: out.len,
        };
        if let Some(sequence) = sequence {
            Self::request_sent(&mut st, key, sequence, fingerprint);
        }
        if kind == OutputKind::Publish && out.has_payload {
            if let Some(endpoint) = st.bindings.get(&key).map(|b| b.endpoint.clone()) {
                st.report
                    .edited
                    .entry(endpoint)
                    .or_default()
                    .push(fingerprint);
            }
        }
        let State {
            bindings,
            timeline,
            outbag,
            stimulus,
            ..
        } = &mut *st;
        let Some(bag) = outbag else {
            return;
        };
        let stamp = stimulus.get(&thread_ix()).copied().unwrap_or(0);
        let Some(binding) = bindings.get(&key) else {
            bag.fail("output came from an unbound endpoint".into());
            return;
        };
        match staged {
            Some(StagedFrame::Publish(frame)) => {
                if let Some(schema) = &binding.output_schema {
                    bag.append(schema, frame, stamp);
                } else {
                    bag.fail(format!(
                        "output schema is missing for {}",
                        binding.endpoint.label()
                    ));
                }
            }
            Some(StagedFrame::Rpc(mut rpc)) => {
                if let Some(seq) = sequence {
                    rpc.envelope.sequence = seq;
                    rpc.envelope.client_guid = stable_guid(&binding.endpoint);
                    rpc.schema.topic = request_topic(&binding.endpoint.topic);
                } else {
                    if let Some(client) = timeline
                        .client_guids
                        .get(&rpc.envelope.client_guid)
                        .and_then(|id| timeline.by_id.get(id))
                    {
                        rpc.envelope.client_guid = stable_guid(client);
                    } else if timeline
                        .unmapped_local_client_topics
                        .contains(&binding.endpoint.topic)
                    {
                        bag.fail(format!(
                            "cannot pair captured reply on {}: recording has a local client \
                             without a recorded GUID",
                            binding.endpoint.topic
                        ));
                        return;
                    }
                    rpc.schema.topic =
                        reply_topic(&binding.endpoint.topic, &rpc.envelope.client_guid);
                }
                rpc.envelope.write_to_buf(
                    &mut rpc.frame[WireHeader::SIZE..WireHeader::SIZE + ServiceEnvelope::SIZE],
                );
                bag.append(&rpc.schema, rpc.frame, stamp);
            }
            None => bag.fail(format!(
                "output bytes were not captured for {}",
                binding.endpoint.label()
            )),
        }
    }

    pub(super) fn graph(
        &self,
        query: GraphQuery,
        name: &str,
        live: impl FnOnce() -> (i32, u64),
    ) -> (i32, u64) {
        if let Some(worker) = &self.worker {
            return worker
                .query(thread_ix(), query, name)
                .unwrap_or_else(|why| {
                    self.fail(&why);
                    (RMW_RET_ERROR, 0)
                });
        }
        let mut st = self.lock();
        let ceiling = st.timeline.graph_ceiling(st.cursor.k);
        if let Some(answer) = st.timeline.graph.at(ceiling, query, name) {
            return answer;
        }
        let inferred = matches!(
            query,
            GraphQuery::CountPublishers | GraphQuery::SubscriptionMatchedPublishers
        ) && st
            .bindings
            .values()
            .any(|b| b.endpoint.topic == name && b.feed_latched.is_some());
        let name = name.to_string();
        let query = format!("{query:?}");
        st.report.deviations.insert(if inferred {
            Deviation::GraphInferred { name, query }
        } else {
            Deviation::LocalOnly { name, query }
        });
        drop(st);
        let (ret, count) = live();
        (
            ret,
            if inferred && ret == RMW_RET_OK {
                count.max(1)
            } else {
                count
            },
        )
    }

    pub(super) fn decode_failed(&self, topic: &str) {
        if self.worker.is_some() {
            self.fail(&format!("could not decode granted frame on {topic}"));
            return;
        }
        self.lock()
            .report
            .deviations
            .insert(Deviation::DecodeFailed {
                name: topic.to_string(),
            });
    }

    pub(super) fn fail(&self, why: &str) {
        let refused = {
            let mut st = self.lock();
            self.refuse(&mut st, why)
        };
        if refused {
            request_shutdown();
        }
    }

    fn refuse(&self, st: &mut State, why: &str) -> bool {
        if st.failure.is_none() && st.sched.phase != Phase::Done {
            st.failure = Some(why.to_string());
            let _ = ffi::rcutils_set_error_state_best_effort(why);
            tracing::error!(reason = why, "edit replay refused");
            self.finalize(st, "refused");
            self.wake();
            return true;
        }
        false
    }

    pub(super) fn finish(&self) {
        let mut st = self.lock();
        if st.sched.phase != Phase::Done {
            self.finalize(&mut st, "stopped");
            self.wake();
        }
    }

    fn finalize(&self, st: &mut State, status: &str) {
        if let Some(worker) = &self.worker {
            worker.stopping(st.failure.as_deref());
            st.sched.phase = Phase::Done;
            return;
        }
        for node in st.timeline.nodes.difference(&st.seen_nodes) {
            st.report
                .deviations
                .insert(Deviation::NodeMissing { name: node.clone() });
        }
        for (e, count) in std::mem::take(&mut st.missing) {
            st.report.deviations.insert(Deviation::EntityMissing {
                name: e.label(),
                inputs_dropped: count,
            });
        }
        for (e, count) in std::mem::take(&mut st.skipped) {
            st.report.deviations.insert(Deviation::InputsSkipped {
                name: e.label(),
                inputs_dropped: count,
            });
        }
        let status = if let Some(bag) = st.outbag.take() {
            st.report.output_bag = bag.finalize();
            if status == "complete" && matches!(st.report.output_bag, BagStatus::Failed { .. }) {
                "capture_failed"
            } else {
                status
            }
        } else {
            status
        };
        if let Err(error) = st.report.write(
            &self.path,
            status,
            st.failure.as_deref(),
            &st.timeline.outputs,
        ) {
            super::note(
                tracing::Level::ERROR,
                &format!("could not write edit replay report: {error}"),
            );
            st.failure
                .get_or_insert_with(|| "could not write edit replay report".into());
        }
        st.sched.phase = Phase::Done;
    }

    /// # Safety
    /// Every live guard handle tracked in `st.nodes` must point to a valid
    /// `GuardConditionState` until `destroyed()` removes it.
    unsafe fn advance(&self, st: &mut State, now: Instant) {
        let mut started = false;
        let mut released = false;
        while let Some((_, event)) = st.timeline.events.first_key_value() {
            match event {
                Event::Boundary(_) if started => break,
                Event::Input(take) if released && st.timeline.is_clock(take) => break,
                Event::Input(take)
                    if released
                        && st
                            .attached
                            .get(&take.entity)
                            .and_then(|key| st.bindings.get(key))
                            .is_some_and(|b| b.mailbox.is_full()) =>
                {
                    break
                }
                Event::Feed(frame)
                    if released
                        && st.feed.as_ref().is_some_and(|feed| {
                            let topic = feed.topic(*frame);
                            topic == "/clock"
                                || st.bindings.values().any(|b| {
                                    b.endpoint.topic == topic
                                        && b.feed_latched
                                            .is_some_and(|latched| frame.applies(latched))
                                        && b.mailbox.is_full()
                                })
                        }) =>
                {
                    break
                }
                _ => {}
            }
            let (pos, event) = st
                .timeline
                .events
                .pop_first()
                .expect("peeked timeline position");
            st.cursor = pos;
            started = true;
            match event {
                Event::Boundary(nodes) => {
                    for node in nodes {
                        if let Some(Some(key)) = st.nodes.get(&node) {
                            // SAFETY: `key` is a live `GuardConditionState` pointer
                            // removed by `destroyed()` before the allocation is freed.
                            (&*(*key as *const GuardConditionState)).trigger();
                        }
                    }
                }
                Event::Input(take) => {
                    let clock = st.timeline.is_clock(&take);
                    let id = take.entity;
                    let Some((&key, binding)) = st
                        .attached
                        .get(&id)
                        .and_then(|key| Some((key, st.bindings.get_mut(key)?)))
                    else {
                        if let Some(endpoint) = st.timeline.by_id.get(&id) {
                            *st.missing.entry(endpoint.clone()).or_default() += 1;
                        }
                        continue;
                    };
                    if take.kind == TakeKind::Response
                        && !binding.pending_requests.remove(&take.seq)
                    {
                        *st.skipped.entry(binding.endpoint.clone()).or_default() += 1;
                        continue;
                    }
                    if binding.mailbox.push(take) {
                        *st.skipped.entry(binding.endpoint.clone()).or_default() += 1;
                    }
                    released = true;
                    if clock {
                        st.sched.phase = Phase::ClockQueued {
                            key,
                            until: now + DRAIN_LIMIT,
                        };
                        break;
                    }
                }
                Event::Feed(frame) => {
                    let Some(feed) = &st.feed else {
                        continue;
                    };
                    let topic = feed.topic(frame);
                    let mut clock = None;
                    for (&key, binding) in &mut st.bindings {
                        if binding.endpoint.topic == topic
                            && binding
                                .feed_latched
                                .is_some_and(|latched| frame.applies(latched))
                        {
                            if binding.mailbox.push(feed.take(frame)) {
                                *st.skipped.entry(binding.endpoint.clone()).or_default() += 1;
                            }
                            released = true;
                            if topic == "/clock" {
                                clock.get_or_insert(key);
                            }
                        }
                    }
                    if let Some(key) = clock {
                        st.sched.phase = Phase::ClockQueued {
                            key,
                            until: now + DRAIN_LIMIT,
                        };
                        break;
                    }
                }
            }
        }
        if released {
            st.pending_deadline = Some(now + DRAIN_LIMIT);
        }
        self.wake();
    }

    /// # Safety
    /// Follows the `rmw_wait` ABI contract for `arrays`, `events`, and `timeout`.
    pub(super) unsafe fn wait(
        &self,
        arrays: WaitArrays,
        events: *mut ffi::rmw_events_t,
        owner: &AtomicU32,
        timeout: *const ffi::rmw_time_t,
    ) -> i32 {
        null_events(events);
        let thread = thread_ix();
        if let Some(why) = self.detector.on_wait(owner, thread) {
            self.fail(&why);
        }
        if let Some(worker) = &self.worker {
            let mut attached = Attachments::default();
            let mut other_work = false;
            {
                let mut st = self.lock();
                st.waited_threads.insert(thread);
                arrays.for_each_slot(|kind, slot| {
                    let key = *slot as usize;
                    if kind == EntityKind::Guard {
                        attached.guards.insert(key);
                        return;
                    }
                    let Some(b) = st.bindings.get(&key) else {
                        return;
                    };
                    if kind == EntityKind::Subscription {
                        if !participant::housekeeping(&b.endpoint.topic) {
                            attached.topics.insert(b.endpoint.topic.clone(), key);
                        }
                    } else {
                        other_work = true;
                    }
                });
            }
            let waiter = Waiter {
                thread,
                set: std::ptr::from_ref(owner) as usize,
            };
            // TimeSource can enter wait before its callback group has a subscription.
            // Release its real construction guard so rclcpp can collect the new entity.
            if attached.topics.is_empty() && !other_work && timeout.is_null() {
                while worker.starting() {
                    let epoch = *self.epoch();
                    let st = self.lock();
                    let mut ready = BTreeSet::new();
                    arrays.for_each_slot(|kind, slot| {
                        let key = *slot as usize;
                        if kind == EntityKind::Guard && st.consume_guard(key) {
                            ready.insert(key);
                        }
                    });
                    drop(st);
                    if !ready.is_empty() {
                        arrays.for_each_slot(|kind, slot| {
                            if kind != EntityKind::Guard || !ready.contains(&(*slot as usize)) {
                                *slot = std::ptr::null_mut();
                            }
                        });
                        return RMW_RET_OK;
                    }
                    let guard = self.epoch();
                    if *guard == epoch {
                        drop(
                            self.changed
                                .wait_timeout(guard, DRAIN_LIMIT)
                                .unwrap_or_else(|p| p.into_inner()),
                        );
                    }
                }
            }
            let result = worker
                .park(waiter, attached, other_work, !timeout.is_null())
                .and_then(|park| {
                    let Park::Grant { grant, key } = park else {
                        return Ok(None);
                    };
                    let mut st = self.lock();
                    let binding = st.bindings.get_mut(&key).ok_or_else(|| {
                        format!("graph subscription {} was destroyed", grant.endpoint)
                    })?;
                    let layout = binding
                        .graph_input
                        .ok_or_else(|| format!("missing input schema on {}", grant.endpoint))?;
                    let body = layout
                        .body(&grant.frame)
                        .map_err(|e| format!("{} on {}", e, grant.endpoint))?;
                    if binding.mailbox.is_ready() {
                        return Err(format!("graph mailbox was not empty on {}", grant.endpoint));
                    }
                    binding.mailbox.push(TakeRec {
                        k: grant.id,
                        thread,
                        entity: binding.recorded.unwrap_or_default(),
                        kind: TakeKind::Message,
                        ret: RMW_RET_OK,
                        taken: true,
                        seq: i64::from(grant.sequence),
                        source_ts: grant.source_ts,
                        received_ts: grant.received_ts,
                        guid: grant.writer,
                        body: body.to_vec(),
                    });
                    Ok(Some(key))
                });
            return match result {
                Ok(Some(key)) => {
                    arrays.for_each_slot(|kind, slot| {
                        if kind != EntityKind::Subscription || *slot as usize != key {
                            *slot = std::ptr::null_mut();
                        }
                    });
                    RMW_RET_OK
                }
                Ok(None) => {
                    arrays.null_all();
                    RMW_RET_TIMEOUT
                }
                Err(reason) => {
                    arrays.null_all();
                    self.fail(&reason);
                    RMW_RET_ERROR
                }
            };
        }
        let now = Instant::now();
        let deadline = timeout.as_ref().and_then(|t| {
            now.checked_add(Duration::from_secs(t.sec).saturating_add(Duration::from_nanos(t.nsec)))
        });
        let holds_gil = holds_python_gil();
        let mut st = self.lock();
        st.waited_threads.insert(thread);
        let mut keys = Vec::new();
        let mut attached_keys = BTreeSet::new();
        let mut clock = false;
        let mut other = false;
        arrays.for_each_slot(|kind, slot| {
            let key = *slot as usize;
            if key == 0 {
                return;
            }
            if kind == EntityKind::Guard {
                keys.push(key);
            } else {
                attached_keys.insert(key);
                if st.bindings.get(&key).is_some_and(|b| {
                    b.endpoint.topic == "/clock" && kind == EntityKind::Subscription
                }) {
                    clock = true;
                } else {
                    other = true;
                }
            }
        });
        st.waiters.insert(thread, keys);
        st.clock_only.insert(thread, clock && !other);
        st.first_wait.get_or_insert(now);
        let mut returned_token = false;
        if let Some(token) = st.sched.token.filter(|token| token.thread == thread) {
            returned_token = true;
            st.sched.token = None;
            if token.clock_taken && st.sched.phase != Phase::Done {
                st.sched.phase = Phase::TimerCheck {
                    clock_thread: thread,
                    until: now + DRAIN_LIMIT,
                };
            } else if token.took_any {
                match &mut st.sched.phase {
                    Phase::ClockQueued { until, .. }
                    | Phase::TimerCheck { until, .. }
                    | Phase::Draining { until } => *until = now + DRAIN_LIMIT,
                    Phase::Starting | Phase::Playing | Phase::Done => {}
                }
            }
            if token.took_any && st.bindings.values().any(|b| b.mailbox.is_ready()) {
                st.pending_deadline = Some(now + DRAIN_LIMIT);
            } else if !st.bindings.values().any(|b| b.mailbox.is_ready()) {
                st.pending_deadline = None;
            }
            self.wake();
        }
        let mut advanced = false;
        let (ret, signal, idle_done) = loop {
            let epoch = *self.epoch();
            let now = Instant::now();
            let first_wait = *st.first_wait.as_ref().expect("first wait recorded");
            let quiet = st.last_creation.max(first_wait) + START_QUIET;
            let settle = quiet.min(first_wait + START_LIMIT);
            let all_bound = st
                .timeline
                .expected_inputs
                .iter()
                .all(|id| st.attached.contains_key(id));
            let mut ready = false;
            arrays.for_each_slot(|kind, slot| ready |= st.ready(kind, *slot as usize));
            let pending = st.bindings.values().any(|b| b.mailbox.is_ready());
            let pending_other = st
                .bindings
                .iter()
                .any(|(key, b)| b.mailbox.is_ready() && !attached_keys.contains(key));
            if pending_other {
                st.pending_deadline.get_or_insert(now + DRAIN_LIMIT);
            } else if !pending {
                st.pending_deadline = None;
            }
            let pending_expired = st.pending_deadline.is_some_and(|until| now >= until);
            let world = World {
                now,
                thread,
                clock_only: clock && !other,
                split_clock: matches!(st.sched.phase, Phase::TimerCheck { clock_thread, .. }
                    if st.clock_only.get(&clock_thread) == Some(&true)
                        && (st.timeline.split_clock || st.clock_only.values().any(|only| !only))),
                holds_gil,
                settled: all_bound || now >= settle,
                advance: returned_token && !advanced,
                more: !st.timeline.events.is_empty(),
                ready,
                pending,
                pending_other,
                pending_expired,
                guards_triggered: st
                    .waiters
                    .values()
                    .flatten()
                    .any(|&key| st.guard_triggered(key)),
                expired: deadline.is_some_and(|t| now >= t),
            };
            match decide(&st.sched, &world) {
                Decision::Start => st.sched.phase = Phase::Playing,
                Decision::Advance => {
                    self.advance(&mut st, now);
                    advanced = true;
                }
                decision @ (Decision::Ready | Decision::CheckTimers) => {
                    let timer = decision == Decision::CheckTimers;
                    if timer {
                        st.sched.phase = Phase::Playing;
                        let stamp = st.clock_stamp;
                        st.stimulus.insert(thread, stamp);
                    }
                    let mut kept = false;
                    arrays.for_each_slot(|kind, slot| {
                        let key = *slot as usize;
                        let keep = if kind == EntityKind::Guard {
                            st.consume_guard(key)
                        } else {
                            !timer && st.ready(kind, key)
                        };
                        kept |= keep;
                        if !keep {
                            *slot = std::ptr::null_mut();
                        }
                    });
                    st.sched.token = Some(Token {
                        thread,
                        until: now + TURN_LIMIT,
                        clock_taken: false,
                        took_any: false,
                    });
                    break (
                        if kept { RMW_RET_OK } else { RMW_RET_TIMEOUT },
                        false,
                        false,
                    );
                }
                Decision::ExpireClock(key) => {
                    if let Some(b) = st.bindings.get_mut(&key) {
                        let count = b.mailbox.discard();
                        let endpoint = b.endpoint.clone();
                        *st.skipped.entry(endpoint).or_default() += count;
                    }
                    st.sched.phase = Phase::Playing;
                }
                Decision::BeginDrain => {
                    st.sched.phase = Phase::Draining {
                        until: now + DRAIN_LIMIT,
                    }
                }
                Decision::DropPending => {
                    let State {
                        bindings, skipped, ..
                    } = &mut *st;
                    for b in bindings.values_mut() {
                        let count = b.mailbox.discard();
                        if count != 0 {
                            *skipped.entry(b.endpoint.clone()).or_default() += count;
                        }
                    }
                    st.pending_deadline = None;
                }
                Decision::Finish => {
                    self.finalize(&mut st, "complete");
                    self.wake();
                    arrays.null_all();
                    break (
                        if st.failure.is_some() {
                            RMW_RET_ERROR
                        } else {
                            RMW_RET_TIMEOUT
                        },
                        true,
                        false,
                    );
                }
                Decision::Timeout => {
                    arrays.null_all();
                    break (
                        if st.failure.is_some() {
                            RMW_RET_ERROR
                        } else {
                            RMW_RET_TIMEOUT
                        },
                        false,
                        false,
                    );
                }
                Decision::Done => {
                    arrays.null_all();
                    break (
                        if st.failure.is_some() {
                            RMW_RET_ERROR
                        } else {
                            RMW_RET_TIMEOUT
                        },
                        false,
                        true,
                    );
                }
                Decision::Watchdog => {
                    let refused =
                        self.refuse(&mut st, "an edit replay executor did not return its turn");
                    arrays.null_all();
                    break (RMW_RET_ERROR, refused, false);
                }
                Decision::Park => {
                    let until = if let Some(token) = st.sched.token {
                        deadline.map_or(token.until, |t| token.until.min(t))
                    } else {
                        let until = match st.sched.phase {
                            Phase::Starting => settle,
                            Phase::ClockQueued { until, .. }
                            | Phase::TimerCheck { until, .. }
                            | Phase::Draining { until } => until,
                            Phase::Playing => st.pending_deadline.unwrap_or(now + DRAIN_LIMIT),
                            Phase::Done => now + DONE_IDLE,
                        };
                        let until = if until <= now {
                            now + DRAIN_LIMIT
                        } else {
                            until
                        };
                        deadline.map_or(until, |t| until.min(t))
                    };
                    drop(st);
                    let guard = self.epoch();
                    if *guard == epoch {
                        drop(
                            self.changed
                                .wait_timeout(
                                    guard,
                                    until.saturating_duration_since(Instant::now()),
                                )
                                .unwrap_or_else(|e| e.into_inner()),
                        );
                    } else {
                        drop(guard);
                    }
                    st = self.lock();
                }
            }
        };
        st.waiters.remove(&thread);
        drop(st);
        if signal {
            request_shutdown();
        } else if idle_done && ret == RMW_RET_TIMEOUT {
            let pause = deadline.map_or(DONE_IDLE, |t| {
                t.saturating_duration_since(Instant::now()).min(DONE_IDLE)
            });
            if !pause.is_zero() {
                std::thread::sleep(pause);
            }
        }
        ret
    }

    pub(super) fn retired_wait_set(&self, owner: &AtomicU32) {
        if let Some(worker) = &self.worker {
            worker.retired(std::ptr::from_ref(owner) as usize);
        }
    }
}

impl State {
    fn ready(&self, kind: EntityKind, key: usize) -> bool {
        if kind == EntityKind::Guard {
            self.guard_triggered(key)
        } else {
            self.bindings
                .get(&key)
                .is_some_and(|b| b.mailbox.is_ready())
        }
    }

    fn guard_triggered(&self, key: usize) -> bool {
        self.guards.contains_key(&key)
            // SAFETY: `key` is tracked in `self.guards` until `destroyed()` runs
            // before `GuardConditionState` is freed.
            && unsafe {
                (&*(key as *const GuardConditionState))
                    .triggered
                    .load(Ordering::Acquire)
            }
    }

    fn consume_guard(&self, key: usize) -> bool {
        if !self.guards.contains_key(&key) {
            return false;
        }
        // SAFETY: `key` is tracked in `self.guards` until `destroyed()` runs
        // before `GuardConditionState` is freed.
        let guard = unsafe { &*(key as *const GuardConditionState) };
        let triggered = guard.triggered.swap(false, Ordering::AcqRel);
        if triggered {
            if let Some(doorbell) = &guard.doorbell {
                doorbell.drain();
            }
        }
        triggered
    }
}

fn stable_guid(endpoint: &Endpoint) -> [u8; 16] {
    derive_client_guid(&endpoint.owner, &endpoint.topic, 0)
}

fn same_artifact(a: &Path, b: &Path) -> bool {
    if a == b {
        return true;
    }
    if let (Ok(a), Ok(b)) = (a.metadata(), b.metadata()) {
        use std::os::unix::fs::MetadataExt;
        if a.dev() == b.dev() && a.ino() == b.ino() {
            return true;
        }
    }
    fn resolved(path: &Path) -> Option<PathBuf> {
        path.canonicalize().ok().or_else(|| {
            let absolute = std::path::absolute(path).ok()?;
            Some(
                absolute
                    .parent()?
                    .canonicalize()
                    .ok()?
                    .join(absolute.file_name()?),
            )
        })
    }
    resolved(a).zip(resolved(b)).is_some_and(|(a, b)| a == b)
}

const SIGKILL: i32 = 9;

fn request_shutdown() {
    const SIGINT: i32 = 2;
    signal_process(SIGINT);
}

fn signal_process(signal: i32) {
    extern "C" {
        fn kill(pid: i32, sig: i32) -> i32;
    }
    // SAFETY: the signal is sent only to this replay process.
    if unsafe { kill(std::process::id() as i32, signal) } != 0 {
        tracing::error!(error = %std::io::Error::last_os_error(), "could not request edit replay shutdown");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn process(args: &[&str]) -> ProcessHeader {
        ProcessHeader {
            format: crate::replay::log::RECORD_VERSION,
            cmdline: args.iter().map(ToString::to_string).collect(),
            ros_distro: "humble".into(),
            built_for: "humble".into(),
            library_digest: "original".into(),
            executable_digest: "01".into(),
            era: "humble".into(),
            codec: "packed-le-v1".into(),
            pid: 1,
        }
    }

    #[test]
    fn edit_accepts_changed_arguments_and_rebuilt_libraries_for_the_same_program() {
        for program in [
            &["/install/lib/pkg/node"][..],
            &["/bin/python3", "-u", "/install/lib/pkg/node.py"][..],
        ] {
            let mut recorded = process(program);
            recorded
                .cmdline
                .extend(["--ros-args".into(), "-p".into(), "gain:=1.0".into()]);
            let mut live = process(program);
            live.cmdline
                .extend(["--ros-args".into(), "-p".into(), "gain:=2.0".into()]);
            live.library_digest = "rebuilt".into();
            assert!(check_identity(&recorded, &live).is_ok());
            assert!(super::super::check_identity(&recorded, &live).is_err());
        }
    }

    #[test]
    fn edit_refuses_different_processes_formats_distros_and_eras() {
        let recorded = process(&["/bin/python3", "/app/main.py"]);
        for (args, field, want) in [
            (["/bin/python3", "/app/other.py"], 0, "script"),
            (["/bin/python4", "/app/main.py"], 0, "executable"),
            (["/bin/python3", "/app/main.py"], 1, "format"),
            (["/bin/python3", "/app/main.py"], 2, "ROS_DISTRO"),
            (["/bin/python3", "/app/main.py"], 3, "build era"),
        ] {
            let mut live = process(&args);
            match field {
                1 => live.format += 1,
                2 => live.ros_distro = "jazzy".into(),
                3 => live.built_for = "jazzy".into(),
                _ => {}
            }
            assert!(check_identity(&recorded, &live).unwrap_err().contains(want));
        }
    }
}
