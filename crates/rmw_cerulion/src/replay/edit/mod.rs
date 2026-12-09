mod graph;
mod report;
mod sched;
mod timeline;

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use super::log::{
    EntityId, EntityKind, GraphQuery, LoadedLog, LogEnding, OutputKind, ProcessHeader, TakeKind,
    TakeRec,
};
use super::oracle::Out;
use super::{detect::Detector, holds_python_gil, null_events, thread_ix, WaitArrays};
use crate::ffi::{self, RMW_RET_ERROR, RMW_RET_OK, RMW_RET_TIMEOUT};
use crate::runtime::GuardConditionState;
use report::{Deviation, Fingerprint, Provenance, Report};
use sched::{decide, Decision, Phase, Sched, Token, World};
use timeline::{Endpoint, Event, Mailbox, Pos, Timeline};

const START_QUIET: Duration = Duration::from_millis(12);
const START_LIMIT: Duration = Duration::from_millis(100);
const TURN_LIMIT: Duration = Duration::from_secs(5);
const DRAIN_LIMIT: Duration = Duration::from_millis(100);

#[derive(Debug, PartialEq, Eq)]
pub(crate) struct EditRequest {
    pub log: PathBuf,
}

pub(super) enum GuardRole {
    NodeGraph(String),
    OpaqueLive,
}

struct Binding {
    endpoint: Endpoint,
    recorded: Option<EntityId>,
    mailbox: Mailbox,
    pending_requests: BTreeSet<i64>,
}

struct State {
    timeline: Timeline,
    cursor: Pos,
    sched: Sched,
    first_wait: Option<Instant>,
    last_creation: Instant,
    nodes: BTreeMap<String, Option<usize>>,
    seen_nodes: BTreeSet<String>,
    guards: BTreeMap<usize, GuardRole>,
    names: BTreeSet<Endpoint>,
    bindings: BTreeMap<usize, Binding>,
    attached: BTreeMap<EntityId, usize>,
    waiters: BTreeMap<u32, Vec<usize>>,
    missing: BTreeMap<Endpoint, usize>,
    skipped: BTreeMap<Endpoint, usize>,
    report: Report,
    failure: Option<String>,
}

pub(crate) struct EditSession {
    path: PathBuf,
    state: Mutex<State>,
    epoch: Mutex<u64>,
    changed: Condvar,
    detector: Detector,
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
        let log_path = &request.log;
        match Self::load(log_path) {
            Ok(edit) => Ok(edit),
            Err(why) => {
                let reason = format!("rmw_cerulion edit replay refused: {why}");
                report::write_refused(log_path, &reason);
                Err(reason)
            }
        }
    }

    fn load(path: &std::path::Path) -> Result<Self, String> {
        let log = LoadedLog::read(path)?;
        let live = super::live_header();
        check_identity(&log.header, &live)?;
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
        let report = Report {
            provenance,
            deviations,
            edited: BTreeMap::new(),
        };
        report
            .write(path, "running", None, &timeline.outputs)
            .map_err(|e| format!("cannot write edit replay report: {e}"))?;
        Ok(Self {
            path: path.to_path_buf(),
            state: Mutex::new(State {
                timeline,
                cursor: Pos::default(),
                sched: Sched {
                    phase: Phase::Starting,
                    token: None,
                },
                first_wait: None,
                last_creation: Instant::now(),
                nodes: BTreeMap::new(),
                seen_nodes: BTreeSet::new(),
                guards: BTreeMap::new(),
                names: BTreeSet::new(),
                bindings: BTreeMap::new(),
                attached: BTreeMap::new(),
                waiters: BTreeMap::new(),
                missing: BTreeMap::new(),
                skipped: BTreeMap::new(),
                report,
                failure: None,
            }),
            epoch: Mutex::new(0),
            changed: Condvar::new(),
            detector: Detector::default(),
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

    pub(super) fn node(&self, name: String) -> Result<(), String> {
        let mut st = self.lock();
        if st.nodes.contains_key(&name) {
            let why = format!("ambiguous live node {name}");
            self.refuse(&mut st, &why);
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
    ) -> bool {
        let mut st = self.lock();
        let endpoint = Endpoint {
            owner,
            kind,
            topic: topic.to_string(),
        };
        if !st.names.insert(endpoint.clone()) {
            self.refuse(
                &mut st,
                &format!("ambiguous live endpoint {}", endpoint.label()),
            );
            return false;
        }
        let recorded = st.timeline.endpoints.get(&endpoint).copied();
        if let Some(id) = recorded {
            st.attached.insert(id, key);
        } else if kind == EntityKind::Subscription {
            st.report.deviations.insert(Deviation::Unfed {
                name: endpoint.label(),
            });
        }
        st.bindings.insert(
            key,
            Binding {
                endpoint,
                recorded,
                mailbox: Mailbox::default(),
                pending_requests: BTreeSet::new(),
            },
        );
        st.last_creation = Instant::now();
        self.wake();
        true
    }

    pub(super) fn destroyed(&self, key: usize) {
        let mut st = self.lock();
        if let Some(GuardRole::NodeGraph(name)) = st.guards.remove(&key) {
            st.nodes.remove(&name);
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

    pub(super) fn request_sent(&self, key: usize, seq: i64, payload: &[u8]) {
        let mut st = self.lock();
        let fp = Fingerprint {
            hash: super::log::fnv1a(payload),
            len: payload.len() as u32,
        };
        let id = st.bindings.get(&key).and_then(|binding| binding.recorded);
        let matched = id
            .and_then(|id| st.timeline.requests.get(&(id, seq)))
            .is_some_and(|request| request.fingerprint == fp && request.response > st.cursor);
        if matched {
            if let Some(binding) = st.bindings.get_mut(&key) {
                binding.pending_requests.insert(seq);
            }
        } else {
            self.unanswered(&mut st, key, seq);
        }
    }

    fn unanswered(&self, st: &mut State, key: usize, sequence: i64) {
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
        if st.sched.token.is_some_and(|token| token.thread != thread) {
            return Ok(None);
        }
        let rec = st.bindings.get_mut(&key).and_then(|b| b.mailbox.take(kind));
        if rec.is_some() {
            let clock_taken =
                matches!(st.sched.phase, Phase::ClockQueued { key: k, .. } if k == key);
            if clock_taken {
                st.sched.phase = Phase::Playing;
            }
            let token = st.sched.token.get_or_insert_with(|| Token {
                thread,
                until: Instant::now() + TURN_LIMIT,
                clock_taken: false,
            });
            token.clock_taken |= clock_taken;
            self.wake();
        }
        Ok(rec)
    }

    pub(super) fn output(&self, key: usize, kind: OutputKind, out: Out) {
        if kind != OutputKind::Publish || out.ret != RMW_RET_OK || !out.has_payload {
            return;
        }
        let mut st = self.lock();
        if let Some(endpoint) = st.bindings.get(&key).map(|b| b.endpoint.clone()) {
            st.report
                .edited
                .entry(endpoint)
                .or_default()
                .push(Fingerprint {
                    hash: out.hash,
                    len: out.len,
                });
        }
    }

    pub(super) fn graph(
        &self,
        query: GraphQuery,
        name: &str,
        live: impl FnOnce() -> (i32, u64),
    ) -> (i32, u64) {
        let mut st = self.lock();
        if let Some(answer) = st.timeline.graph.at(st.cursor.k, query, name) {
            return answer;
        }
        st.report.deviations.insert(Deviation::LocalOnly {
            name: name.to_string(),
            query: format!("{query:?}"),
        });
        drop(st);
        live()
    }

    pub(super) fn decode_failed(&self, topic: &str) {
        self.lock()
            .report
            .deviations
            .insert(Deviation::DecodeFailed {
                name: topic.to_string(),
            });
    }

    pub(super) fn fail(&self, why: &str) {
        self.refuse(&mut self.lock(), why);
    }

    fn refuse(&self, st: &mut State, why: &str) {
        if st.failure.is_none() && st.sched.phase != Phase::Done {
            st.failure = Some(why.to_string());
            let _ = ffi::rcutils_set_error_state_best_effort(why);
            tracing::error!(reason = why, "edit replay refused");
            self.finalize(st, "refused");
            self.wake();
        }
    }

    pub(super) fn finish(&self) {
        let mut st = self.lock();
        if st.sched.phase != Phase::Done {
            self.finalize(&mut st, "stopped");
            self.wake();
        }
    }

    fn finalize(&self, st: &mut State, status: &str) {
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

    unsafe fn advance(&self, st: &mut State, now: Instant) {
        let mut started = false;
        let mut released = false;
        while let Some((_, event)) = st.timeline.events.first_key_value() {
            match event {
                Event::Boundary(_) if started => break,
                Event::Input(take) if released && st.timeline.is_clock(take) => break,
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
            }
        }
        self.wake();
    }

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
        let now = Instant::now();
        let deadline = timeout.as_ref().and_then(|t| {
            now.checked_add(Duration::from_secs(t.sec).saturating_add(Duration::from_nanos(t.nsec)))
        });
        let holds_gil = holds_python_gil();
        let mut st = self.lock();
        let mut keys = Vec::new();
        let mut clock = false;
        let mut other = false;
        arrays.for_each_slot(|kind, slot| {
            let key = *slot as usize;
            if key == 0 {
                return;
            }
            if kind == EntityKind::Guard {
                keys.push(key);
            } else if st
                .bindings
                .get(&key)
                .is_some_and(|b| b.endpoint.topic == "/clock" && kind == EntityKind::Subscription)
            {
                clock = true;
            } else {
                other = true;
            }
        });
        st.waiters.insert(thread, keys);
        st.first_wait.get_or_insert(now);
        if let Some(token) = st.sched.token.filter(|token| token.thread == thread) {
            st.sched.token = None;
            if token.clock_taken && st.sched.phase != Phase::Done {
                st.sched.phase = Phase::TimerCheck {
                    clock_thread: thread,
                    until: now + DRAIN_LIMIT,
                };
            }
            self.wake();
        }
        let mut advanced = false;
        let (ret, signal) = loop {
            let epoch = *self.epoch();
            let now = Instant::now();
            let quiet = st
                .last_creation
                .max(*st.first_wait.as_ref().expect("first wait recorded"))
                + START_QUIET;
            let settle =
                quiet.min(*st.first_wait.as_ref().expect("first wait recorded") + START_LIMIT);
            let mut ready = false;
            arrays.for_each_slot(|kind, slot| ready |= st.ready(kind, *slot as usize));
            let world = World {
                now,
                thread,
                clock_only: clock && !other,
                split_clock: st.timeline.split_clock,
                holds_gil,
                settled: now >= settle,
                advance: !advanced,
                more: !st.timeline.events.is_empty(),
                ready,
                pending: st.bindings.values().any(|b| b.mailbox.is_ready()),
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
                    });
                    break (if kept { RMW_RET_OK } else { RMW_RET_TIMEOUT }, false);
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
                    );
                }
                Decision::Timeout | Decision::Done => {
                    arrays.null_all();
                    break (
                        if st.failure.is_some() {
                            RMW_RET_ERROR
                        } else {
                            RMW_RET_TIMEOUT
                        },
                        false,
                    );
                }
                Decision::Watchdog => {
                    self.refuse(&mut st, "an edit replay executor did not return its turn");
                    arrays.null_all();
                    break (RMW_RET_ERROR, true);
                }
                Decision::Park => {
                    let until = if let Some(token) = st.sched.token {
                        token.until
                    } else {
                        let until = match st.sched.phase {
                            Phase::Starting => settle,
                            Phase::ClockQueued { until, .. }
                            | Phase::TimerCheck { until, .. }
                            | Phase::Draining { until } => until,
                            _ => now + DRAIN_LIMIT,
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
        }
        ret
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

#[cfg(unix)]
fn request_shutdown() {
    extern "C" {
        fn kill(pid: i32, sig: i32) -> i32;
    }
    const SIGINT: i32 = 2;
    if unsafe { kill(std::process::id() as i32, SIGINT) } != 0 {
        tracing::error!(error = %std::io::Error::last_os_error(), "could not request edit replay shutdown");
    }
}

#[cfg(not(unix))]
fn request_shutdown() {}
