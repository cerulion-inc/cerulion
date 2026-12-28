// SPDX-License-Identifier: AGPL-3.0-only
//! The act verbs: publish a message, call a service, snapshot a camera topic
//! and read one message, on this robot's local shared memory, for a paired
//! peer over the ops plane.
//!
//! | verb | caps | args | result |
//! |---|---|---|---|
//! | `topic-publish` | `CAP_TELEOP` | `topic`, `type`, `message`, `times`?, `rate_hz`?, `wait_subscribers_s`? | `topic`, `type`, `frames`, `subscribers`, `skipped`, `line` |
//! | `service-call` | `CAP_TELEOP` | `service`, `type`, `request`?, `timeout_s`? | `response`, `response_text` (the same response as one JSON line, fields in declaration order) |
//! | `topic-snapshot` | `CAP_OBSERVE` | `topic`, `timeout_s`?, `quality`? | `jpeg_base64`, `width`, `height`, `encoding`, `stamp_ns`, `bytes` |
//! | `topic-echo-once` | `CAP_OBSERVE` | `topic`, `timeout_s`? | `type`, `stamp_ns`, `sequence`, `message` |
//!
//! `message` and `request` are a JSON object, or a string holding JSON or
//! YAML. Types resolve from the built-in ROS 2 corpus and the `.msg`/`.srv`
//! store under the directory [`SCHEMAS_DIR_ENV`] names (the workspace
//! `schemas/` layout: `<pkg>/msg/*.msg`, `<pkg>/srv/*.srv`). The operations
//! are [`cerulion_msgio`]'s, the same ones `cerulion topic pub`,
//! `service call` and `topic snapshot` run on a desk.
//!
//! `topic-publish` and `service-call` check the e-stop, then the control
//! lease. For the e-stop, each is refused while the e-stop latch
//! (`cerud::lease::ControlLease`) is engaged or an engage is counted on the
//! [`EstopLease`], a running publish or call stops at the next check (every 10 ms) after either, and
//! each `topic-publish` frame and the `service-call` request are sent only
//! while the verb holds the lease's lock and reads, under it, the latch clear
//! and no engage counted. The publishers those sends go through are built
//! with [`cerulion_core::FullQueueSend::Discard`], so a send skips a
//! subscriber whose queue is full instead of waiting on it. An engage counts
//! itself in before it waits for the lease's lock, so it waits for at most
//! the one send that holds the lock: after the count, each running act verb
//! takes the lock at most once more, to read the count, and sends nothing. A
//! skipped delivery is reported: `skipped` counts them in a `topic-publish`
//! result and its `line` says so, and a `service-call` request that no
//! server's queue took fails as unavailable naming the full request queue. A
//! publish still running
//! [`PUBLISH_DEADLINE`] after it started is stopped too. A `message` or
//! `request` longer than [`MAX_MESSAGE_TEXT_BYTES`] is refused. A topic under
//! the reserved `/__cerulion` namespace or a network mirror is refused by every
//! act verb; read imported topics on their source robot.
//!
//! Every act verb answers in one order. `topic-publish` and `service-call`
//! read the e-stop first, so while it holds every call to them is refused
//! with the e-stop reason, and check the control lease next. Each verb then
//! checks its arguments (required keys, numbers and limits, and for those two
//! verbs that the type resolves on this robot) before it reads anything in shared memory, so such a
//! malformed request is a usage error whatever the topic's state. Only then
//! does it read the topic's network mirror marker and remote access policy
//! and take the topic's remote lease. The `message` or `request` text itself
//! is parsed and encoded after that, when the publish or call runs.
//!
//! A failure is `CerudError::Verb` with a message that starts with the
//! error's class (`usage: `, `encode: `, `unavailable: `, `internal: `,
//! [`cerulion_msgio::text::VerbError::to_classed`]), from which a desk
//! recovers the CLI exit code.

use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use cerud::lease::EstopState;
use cerud::transport::CallerIdentity;
use cerud::verbs::{ExecutionContext, LivenessProbeOutcome, VerbHandler};
use cerud::{CerudError, CerudResult};
use cerulion_core::wire::{MaxSliceLen, WireHeader};
use cerulion_core::{Clock, FullQueueSend, RealClock, ReinjectOutcome, TransportManager};
use cerulion_msgio::text::{
    frame_to_json, message_frame, qualified_type_name, InterfaceKind, VerbError,
};
use cerulion_msgio::{publish, service, snapshot};
use serde_json::{json, Value};

use crate::estop_lease::EstopLease;
use crate::host::ShutdownFlag;

/// Register the four act verbs in `verbs`; `topic-publish` and
/// `service-call` check the e-stop and control lease on `lease`, the robot's
/// one shared control lease and the count of the engages that wait for its
/// lock. Every daemon ops constructor registers them through this function,
/// with a clone of the `EstopLease` its `engage-estop` verb engages through; a
/// library host registers refusals under the same names instead.
pub fn register(verbs: &mut cerud::verbs::VerbRegistry, lease: EstopLease) {
    register_with_shutdown(verbs, lease, None);
}

pub(crate) fn register_with_shutdown(
    verbs: &mut cerud::verbs::VerbRegistry,
    lease: EstopLease,
    shutdown: Option<Arc<ShutdownFlag>>,
) {
    let mut topic_publish = TopicPublishVerb::new(lease.clone());
    let mut service_call = ServiceCallVerb::new(lease);
    if let Some(flag) = shutdown {
        topic_publish = topic_publish.with_shutdown_flag(flag.clone());
        service_call = service_call.with_shutdown_flag(flag);
    }
    verbs
        .register(Box::new(topic_publish))
        .register(Box::new(service_call))
        .register(Box::new(TopicSnapshotVerb))
        .register(Box::new(TopicEchoOnceVerb));
}

/// Publish a message on a topic.
pub const TOPIC_PUBLISH: &str = "topic-publish";
/// Call a service once.
pub const SERVICE_CALL: &str = "service-call";
/// The newest frame of a camera topic as a JPEG.
pub const TOPIC_SNAPSHOT: &str = "topic-snapshot";
/// One message of a topic, decoded.
pub const TOPIC_ECHO_ONCE: &str = "topic-echo-once";

/// The environment variable naming the schema directory the act verbs
/// resolve message and service types from.
pub const SCHEMAS_DIR_ENV: &str = "CERULION_REMOTED_SCHEMAS_DIR";

/// How often a running publish checks the e-stop.
const ESTOP_POLL: Duration = Duration::from_millis(10);

/// The default `timeout_s` of `topic-snapshot` and `topic-echo-once`.
const DEFAULT_READ_TIMEOUT: Duration = Duration::from_secs(5);

/// The largest result the verbs return, as serialized JSON: the 16 MiB ops
/// frame cap less room for the response envelope.
const MAX_RESULT_BYTES: usize = 12 * 1024 * 1024;

/// The largest frame `topic-echo-once` decodes: its JSON form can be several
/// times the frame's size, and the result is refused past
/// [`MAX_RESULT_BYTES`].
const MAX_ECHO_FRAME_BYTES: usize = MAX_RESULT_BYTES / 8;

/// The longest single timeout a caller may ask for.
const MAX_TIMEOUT: Duration = Duration::from_secs(60);

/// The longest a `topic-publish` may run in all (subscriber wait plus
/// frames), inside the ops session's 120 s deadline.
const MAX_PUBLISH_SPAN: Duration = Duration::from_secs(90);

/// Maximum allowed span from the first message to the last message of a remote
/// `topic-publish` request.
pub const MAX_REMOTE_PUBLISH_SPAN: Duration = Duration::from_millis(500);

/// Grace margin above [`MAX_REMOTE_PUBLISH_SPAN`] before a slow publish is
/// stopped, so normal scheduler jitter does not drop the last message of an
/// exact-500 ms request.
pub const REMOTE_PUBLISH_OVERRUN_MARGIN: Duration = Duration::from_millis(50);

/// If the first frame of a non-single-shot remote publish would go out more
/// than this long after the robot read the request, the robot probes whether
/// the client's transport is still reachable before publishing.
pub const CLIENT_LIVENESS_AGE_THRESHOLD: Duration = Duration::from_millis(100);

/// Total time budget for the client reachability probe, including opening the
/// one-way QUIC stream and waiting for acknowledgement.
pub const CLIENT_LIVENESS_PROBE_TIMEOUT: Duration = Duration::from_secs(1);

/// When the watcher stops a `topic-publish` that is still running: the 90 s
/// span the request was checked against plus room for the encode and the
/// linger, inside the ops session's 120 s deadline. A frame
/// that takes longer to send than its period delays every later one, so the
/// span check alone does not bound the run.
pub const PUBLISH_DEADLINE: Duration = Duration::from_secs(100);

/// The longest `message` or `request` text the verbs read (1 MiB). The
/// encode holds the parsed text, the tree with omitted fields filled in and
/// that tree's re-serialized text at once, so the cap bounds that memory
/// below what the 16 MiB ops frame would allow.
pub const MAX_MESSAGE_TEXT_BYTES: usize = 1 << 20;

fn remote_lease(
    topic: &str,
) -> CerudResult<cerulion_core::transport::egress_scope::RemoteTopicLease> {
    cerulion_core::TransportManager::get_or_init()
        .and_then(|manager| manager.acquire_remote_topic_lease(topic))
        .map_err(|error| verb_error(VerbError::Unavailable(error.to_string())))
}

fn servable(topic: &str) -> CerudResult<()> {
    let requested_topic = topic;
    let canonical;
    let topic = if topic.starts_with('/') {
        topic
    } else {
        canonical = format!("/{topic}");
        &canonical
    };
    let manager = cerulion_core::TransportManager::get_or_init()
        .map_err(|error| verb_error(VerbError::Unavailable(error.to_string())))?;
    // An act verb runs on a blocking thread of its own: it waits out a marker
    // being torn down.
    crate::wire::wire_servable(
        &manager,
        topic,
        cerulion_core::transport::TeardownWait::Bounded,
    )
    .map_err(|refusal| {
        let message = refusal.message(requested_topic);
        match refusal {
            crate::wire::SourceRefusal::Reserved => verb_error(VerbError::Usage(message)),
            crate::wire::SourceRefusal::Mirror
            | crate::wire::SourceRefusal::MarkerUnavailable(_)
            | crate::wire::SourceRefusal::Excluded(_) => {
                verb_error(VerbError::Unavailable(message))
            }
        }
    })
}

fn schemas_dir() -> Option<PathBuf> {
    std::env::var_os(SCHEMAS_DIR_ENV)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

/// A verb failure as the ops error carrying its class.
fn verb_error(e: VerbError) -> CerudError {
    CerudError::Verb(e.to_classed())
}

fn usage(message: String) -> CerudError {
    verb_error(VerbError::Usage(message))
}

fn str_arg<'a>(args: &'a Value, key: &str) -> CerudResult<&'a str> {
    args.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| usage(format!("missing string argument `{key}`")))
}

fn optional_fencing_token(args: &Value) -> CerudResult<Option<u64>> {
    match args.get("fencing_token") {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_u64()
            .filter(|t| *t >= 1)
            .map(Some)
            .ok_or_else(|| usage("`fencing_token` must be an integer >= 1".to_string())),
    }
}

fn optional_lease_id(args: &Value) -> CerudResult<Option<&str>> {
    match args.get("lease_id") {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_str()
            .filter(|s| !s.is_empty())
            .map(Some)
            .ok_or_else(|| usage("`lease_id` must be a non-empty string".to_string())),
    }
}

/// A message argument: a JSON object (used as JSON text) or a string of
/// JSON or YAML, at most [`MAX_MESSAGE_TEXT_BYTES`] long; absent is `{}`.
fn text_arg(args: &Value, key: &str) -> CerudResult<String> {
    let text = match args.get(key) {
        None | Some(Value::Null) => "{}".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(v @ Value::Object(_)) => v.to_string(),
        Some(_) => {
            return Err(usage(format!(
                "`{key}` must be a JSON object or a JSON/YAML string"
            )))
        }
    };
    if text.len() > MAX_MESSAGE_TEXT_BYTES {
        return Err(usage(format!(
            "`{key}` is {} bytes of text; the act verbs read at most {MAX_MESSAGE_TEXT_BYTES}",
            text.len()
        )));
    }
    Ok(text)
}

fn seconds_arg(args: &Value, key: &str, default: Duration) -> CerudResult<Duration> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(v) => v
            .as_f64()
            .and_then(|s| Duration::try_from_secs_f64(s).ok())
            .filter(|d| *d <= MAX_TIMEOUT)
            .ok_or_else(|| {
                usage(format!(
                    "`{key}` must be a number of seconds from 0 to {}",
                    MAX_TIMEOUT.as_secs()
                ))
            }),
    }
}

/// The result checked against [`MAX_RESULT_BYTES`].
fn bounded(result: Value) -> CerudResult<Value> {
    let len = result.to_string().len();
    if len > MAX_RESULT_BYTES {
        return Err(verb_error(VerbError::Encode(format!(
            "the result is {len} bytes, over the {MAX_RESULT_BYTES}-byte limit of one ops reply"
        ))));
    }
    Ok(result)
}

/// The flag a read verb's waits poll; it stays set, so a wait ends at its
/// timeout.
fn running() -> AtomicBool {
    AtomicBool::new(true)
}

/// Sets its flag when dropped, panics included.
struct SetOnDrop<'a>(&'a AtomicBool);

impl Drop for SetOnDrop<'_> {
    fn drop(&mut self) {
        self.0.store(true, std::sync::atomic::Ordering::Relaxed);
    }
}

/// Why [`watched`] or [`send_unless_blocked`] stopped an act verb.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Stop {
    /// The e-stop latch engaged.
    Estop,
    /// The caller's control lease was preempted or expired mid-operation.
    LeaseLost,
    /// Another operator acquired an exclusive control lease mid-operation.
    LeaseHeld {
        held_by: String,
        role: &'static str,
        fencing_token: u64,
    },
    /// Strict `require_lease` mode became active with no lease held.
    LeaseRequired,
    /// The host runtime is shutting down.
    Shutdown,
    /// The client connection closed or the ops session deadline fired.
    ConnectionClosed,
    /// The client reachability probe did not receive acknowledgement in time.
    ClientUnconfirmed,
    /// Publishing ran longer than [`MAX_REMOTE_PUBLISH_SPAN`] plus
    /// [`REMOTE_PUBLISH_OVERRUN_MARGIN`] after the first frame was sent.
    SlowRun,
    /// The deadline passed.
    Deadline,
}

#[derive(Clone)]
struct SlowRunWatch {
    first_send_at: Arc<OnceLock<Instant>>,
    frames_done: Arc<AtomicBool>,
    limit: Duration,
    /// Clock the slow-run cut-off reads.
    clock: CutoffClock,
}

/// Test-only clock for the slow-run cut-off. It starts at a real `Instant`
/// and moves only when a test advances it, so cut-off tests do not depend on
/// how late the OS wakes a sleeping thread. Shipped builds have no such clock
/// and read `Instant::now()`.
#[cfg(test)]
#[derive(Clone, Debug)]
struct CutoffTestClock(Arc<std::sync::Mutex<(Instant, Duration)>>);

#[cfg(test)]
impl CutoffTestClock {
    fn new() -> Self {
        Self(Arc::new(std::sync::Mutex::new((
            Instant::now(),
            Duration::ZERO,
        ))))
    }

    fn now(&self) -> Instant {
        let (origin, offset) = *self.0.lock().unwrap_or_else(|e| e.into_inner());
        origin + offset
    }

    fn advance(&self, by: Duration) {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).1 += by;
    }
}

/// The clock the slow-run cut-off reads, in the watcher and in both send
/// gates. In shipped builds it holds no state and `now()` is
/// `Instant::now()`. In tests it can follow a [`CutoffTestClock`] that the
/// test advances.
#[derive(Clone, Debug, Default)]
struct CutoffClock {
    #[cfg(test)]
    controlled: Option<CutoffTestClock>,
}

impl CutoffClock {
    fn now(&self) -> Instant {
        #[cfg(test)]
        if let Some(clock) = &self.controlled {
            return clock.now();
        }
        Instant::now()
    }

    /// Follow `clock` instead of `Instant::now()`.
    #[cfg(test)]
    fn follow(clock: CutoffTestClock) -> Self {
        Self {
            controlled: Some(clock),
        }
    }

    /// Move the controlled clock forward by `by`. Does nothing when the clock
    /// reads `Instant::now()`.
    #[cfg(test)]
    fn advance(&self, by: Duration) {
        if let Some(clock) = &self.controlled {
            clock.advance(by);
        }
    }
}

/// Exact span from the first message to the last message of `times` messages
/// at `rate_hz`: zero for a single message, `(times - 1) / rate` otherwise.
/// Computing directly from `(times - 1) / rate` avoids refusing exact-500 ms
/// inputs whose per-frame period rounds up by a nanosecond (for example
/// 4 at 6 Hz or 31 at 60 Hz).
pub(crate) fn first_to_last_span(times: u64, rate_hz: Option<f64>) -> Duration {
    if times <= 1 {
        return Duration::ZERO;
    }
    let rate = rate_hz.unwrap_or(publish::DEFAULT_REPEAT_RATE_HZ);
    if !(rate.is_finite() && rate > 0.0) {
        return Duration::MAX;
    }
    let secs = ((times - 1) as f64) / rate;
    Duration::try_from_secs_f64(secs).unwrap_or(Duration::MAX)
}

fn trim_decimal(mut raw: String) -> String {
    if raw.contains('.') {
        while raw.ends_with('0') {
            raw.pop();
        }
        if raw.ends_with('.') {
            raw.pop();
        }
    }
    raw
}

fn format_rate_clause(rate_hz: Option<f64>) -> String {
    match rate_hz {
        None => "at the default 1 Hz".to_string(),
        Some(rate) => {
            let formatted = if rate.fract() == 0.0 && rate.abs() < 1e15 {
                format!("{rate:.0}")
            } else {
                let fixed = trim_decimal(format!("{rate:.6}"));
                // A small valid rate such as 0.0000001 rounds to 0 at six decimals.
                if fixed
                    .trim_start_matches('-')
                    .chars()
                    .all(|c| c == '0' || c == '.')
                {
                    format!("{rate}")
                } else {
                    fixed
                }
            };
            format!("at {formatted} Hz")
        }
    }
}

fn format_publish_span(span: Duration) -> String {
    if span >= Duration::from_secs(100_000_000) {
        return "more than 500 ms".to_string();
    }
    if span >= Duration::from_secs(1) {
        let secs = span.as_secs_f64();
        let raw = if secs >= 10.0 {
            format!("{secs:.1}")
        } else {
            format!("{secs:.3}")
        };
        return format!("{} s", trim_decimal(raw));
    }
    let micros = span.as_micros();
    if micros >= 501_000 {
        format!("{} ms", (micros + 500) / 1_000)
    } else if micros >= 500_100 {
        format!(
            "{} ms",
            trim_decimal(format!("{:.1}", (micros as f64) / 1_000.0))
        )
    } else {
        "over 500 ms".to_string()
    }
}

fn remote_publish_span_refusal(times: u64, rate_hz: Option<f64>, span: Duration) -> CerudError {
    let limit_ms = MAX_REMOTE_PUBLISH_SPAN.as_millis();
    usage(format!(
        "remote publish refused: {times} frames {} would span {} from first to last, over the {limit_ms} ms limit. Nothing was published. Send fewer frames, or raise --rate so the first-to-last span is {limit_ms} ms or less.",
        format_rate_clause(rate_hz),
        format_publish_span(span),
    ))
}

pub(crate) fn is_shutting_down(shutdown: Option<&ShutdownFlag>) -> bool {
    shutdown.is_some_and(ShutdownFlag::is_requested)
}

/// The error a verb returns when host shutdown has been requested:
/// `unavailable: the host is shutting down; refusing <verb>`.
pub(crate) fn shutdown_refusal(verb: &str) -> CerudError {
    verb_error(VerbError::Unavailable(format!(
        "the host is shutting down; refusing {verb}"
    )))
}

/// Upper bound on how long daemon shutdown waits for an in-flight act-verb
/// send holding [`EstopLease`]'s lock to finish before continuing teardown.
/// In-memory sends complete in microseconds; the bound ensures shutdown never
/// waits unboundedly if the lock is unexpectedly stalled.
pub(crate) const SHUTDOWN_LOCK_BOUND: Duration = Duration::from_millis(250);

/// Upper bound on how long daemon shutdown waits for any `restart`
/// `Command::spawn()` already admitted before [`ShutdownFlag::request`] to
/// return and drop its [`crate::host::RestartSpawnGuard`].
///
/// Kept bounded inside [`crate::shutdown::DEFAULT_HARD_EXIT`] (30 s) so a
/// hung OS `spawn` syscall cannot stall shutdown indefinitely. Returns
/// immediately with zero delay when no spawn is active and never waits on a
/// running child process (the guard is dropped right after `Command::spawn()`
/// returns and before `child.wait()`). If this bound expires while an admitted
/// guard is still held, [`DaemonShutdownGate::signal_async_within`] records
/// the timeout in observable state, logs a single `tracing::error!` noting
/// that spawn-before-teardown ordering could not be guaranteed, and returns
/// `false` so teardown stays within `DEFAULT_HARD_EXIT`. Production callers
/// (`BoundPlane::serve`) do not abort teardown on `false`, so that error log
/// is the runtime record of the ordering limit.
pub(crate) const RESTART_SPAWN_SETTLE_BOUND: Duration = Duration::from_secs(2);

/// Poll interval while waiting asynchronously for an in-flight act-verb send
/// to release [`EstopLease`]'s lock during daemon shutdown.
const SHUTDOWN_LOCK_POLL: Duration = Duration::from_millis(1);

/// Daemon shutdown gate serialized with [`EstopLease`]'s send-gate lock.
///
/// Act verbs read [`flag`](Self::flag) while holding `lease.lock()` inside
/// [`send_unless_blocked_or_defer`] (the same mutex held across every
/// `topic-publish` and `service-call` send). Signaling shutdown first sets
/// `flag` synchronously so watchers stop, new requests are refused, and queued
/// senders cannot starve the mutex, then acquires `lease.lock()` within a
/// single shared [`SHUTDOWN_LOCK_BOUND`] deadline across all callers to drain
/// any single send already holding the lock and records `committed` under that
/// lock before returning.
#[derive(Clone)]
pub(crate) struct DaemonShutdownGate {
    flag: Arc<ShutdownFlag>,
    committed: Arc<AtomicBool>,
    deadline: Arc<OnceLock<Instant>>,
    warned_timeout: Arc<AtomicBool>,
    spawn_deadline: Arc<OnceLock<Instant>>,
    spawn_settle_timed_out: Arc<AtomicBool>,
    lease: EstopLease,
}

impl DaemonShutdownGate {
    pub(crate) fn new(lease: EstopLease) -> Self {
        Self {
            flag: Arc::new(ShutdownFlag::new()),
            committed: Arc::new(AtomicBool::new(false)),
            deadline: Arc::new(OnceLock::new()),
            warned_timeout: Arc::new(AtomicBool::new(false)),
            spawn_deadline: Arc::new(OnceLock::new()),
            spawn_settle_timed_out: Arc::new(AtomicBool::new(false)),
            lease,
        }
    }

    /// Shared shutdown flag passed into `OpsHost::Daemon` and act verbs.
    pub(crate) fn flag(&self) -> Arc<ShutdownFlag> {
        Arc::clone(&self.flag)
    }

    /// Whether a synchronized shutdown commit under `lease.lock()` completed.
    #[cfg(test)]
    pub(crate) fn is_committed(&self) -> bool {
        self.committed.load(std::sync::atomic::Ordering::Acquire)
    }

    /// Whether the bounded wait for admitted `restart` `Command::spawn()`
    /// guards expired with at least one guard still held.
    #[cfg(test)]
    pub(crate) fn spawn_settle_timed_out(&self) -> bool {
        self.spawn_settle_timed_out
            .load(std::sync::atomic::Ordering::Acquire)
    }

    /// Mark shutdown requested synchronously with a wait-free atomic `fetch_or`
    /// on the shared shutdown/clear-admission word and latch the single shared
    /// deadline `Instant::now() + max_wait` if it has not been started yet.
    fn request_with_bound(&self, max_wait: Duration) -> Instant {
        self.flag.request();
        *self.deadline.get_or_init(|| Instant::now() + max_wait)
    }

    /// Mark shutdown requested synchronously with a plain atomic store,
    /// without waiting for a blocking worker or acquiring `lease.lock()`.
    pub(crate) fn request(&self) {
        let _ = self.request_with_bound(SHUTDOWN_LOCK_BOUND);
    }

    /// Non-blocking path for async callers and `Drop`: sets `flag`
    /// synchronously and commits under `lease.try_lock()` when uncontended.
    pub(crate) fn try_signal_nonblocking(&self) -> bool {
        self.request();
        if self.committed.load(std::sync::atomic::Ordering::Acquire) {
            return true;
        }
        let _guard = match self.lease.try_lock() {
            Ok(guard) => guard,
            Err(std::sync::TryLockError::Poisoned(err)) => err.into_inner(),
            Err(std::sync::TryLockError::WouldBlock) => return false,
        };
        self.committed
            .store(true, std::sync::atomic::Ordering::Release);
        true
    }

    /// Request shutdown synchronously and wait asynchronously for any single
    /// in-flight send holding `lease.lock()` to finish (bounded by `max_wait`)
    /// and for any already-admitted `restart` `Command::spawn()` guard to drop
    /// (bounded by `spawn_wait`, shared across repeated calls on the same
    /// gate). Never queues on Tokio's blocking pool and never holds
    /// `lease.lock()` across an await point.
    ///
    /// Returns `true` only when both the lease lock settled and all admitted
    /// restart spawn guards dropped within their bounds. If `spawn_wait`
    /// expires while a guard is still held, records `spawn_settle_timed_out`,
    /// logs an error, and returns `false` rather than silently treating the
    /// spawn as ordered.
    pub(crate) async fn signal_async_with_bounds(
        &self,
        max_wait: Duration,
        spawn_wait: Duration,
    ) -> bool {
        let deadline = self.request_with_bound(max_wait);
        let lease_settled = if self.try_signal_nonblocking() {
            true
        } else {
            loop {
                let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
                    if self.try_signal_nonblocking() {
                        break true;
                    }
                    if !self
                        .warned_timeout
                        .swap(true, std::sync::atomic::Ordering::AcqRel)
                    {
                        tracing::warn!(
                            wait_ms = max_wait.as_millis() as u64,
                            "cerulion_remoted: lease lock remained held past shutdown gate bound; \
                             continuing teardown with shutdown flag set"
                        );
                    }
                    break false;
                };
                tokio::time::sleep(remaining.min(SHUTDOWN_LOCK_POLL)).await;
                if self.try_signal_nonblocking() {
                    break true;
                }
            }
        };
        // Fast path: zero delay and no timer when no restart spawn is active.
        let spawns_settled = if self.flag.active_restart_spawns() == 0 {
            true
        } else {
            let spawn_deadline = *self
                .spawn_deadline
                .get_or_init(|| Instant::now() + spawn_wait);
            let remaining = spawn_deadline.saturating_duration_since(Instant::now());
            self.flag.wait_for_restart_spawns(remaining).await
        };
        if !spawns_settled
            && !self
                .spawn_settle_timed_out
                .swap(true, std::sync::atomic::Ordering::AcqRel)
        {
            tracing::error!(
                wait_ms = spawn_wait.as_millis() as u64,
                active_spawns = self.flag.active_restart_spawns(),
                "cerulion_remoted: admitted restart spawn guard remained active past shutdown \
                 settle bound; spawn-before-teardown ordering could not be guaranteed before \
                 continuing teardown inside DEFAULT_HARD_EXIT"
            );
        }
        lease_settled && spawns_settled
    }

    /// Request shutdown synchronously and synchronize with the send gate
    /// within `max_wait` and with admitted restart spawns within
    /// [`RESTART_SPAWN_SETTLE_BOUND`].
    pub(crate) async fn signal_async_within(&self, max_wait: Duration) -> bool {
        self.signal_async_with_bounds(max_wait, RESTART_SPAWN_SETTLE_BOUND)
            .await
    }

    /// Request shutdown synchronously and synchronize with the send gate
    /// asynchronously within a single shared [`SHUTDOWN_LOCK_BOUND`] deadline.
    pub(crate) async fn signal_async(&self) -> bool {
        self.signal_async_within(SHUTDOWN_LOCK_BOUND).await
    }

    /// Synchronous bounded wait used by non-async unit tests.
    #[cfg(test)]
    pub(crate) fn signal_within(&self, max_wait: Duration) -> bool {
        let deadline = self.request_with_bound(max_wait);
        if self.try_signal_nonblocking() {
            return true;
        }
        loop {
            let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
                return self.try_signal_nonblocking();
            };
            std::thread::sleep(remaining.min(Duration::from_micros(200)));
            // ALLOW: test-only bounded wait for in-flight act-verb send under lease lock
            if self.try_signal_nonblocking() {
                return true;
            }
        }
    }

    /// Synchronous shutdown commit within [`SHUTDOWN_LOCK_BOUND`] for non-async unit tests.
    #[cfg(test)]
    pub(crate) fn signal(&self) -> bool {
        self.signal_within(SHUTDOWN_LOCK_BOUND)
    }
}

/// Run `op` with a running flag that a watcher thread clears when, given
/// one, `deadline` passes, `shutdown` is set, or the e-stop on `lease` engages,
/// checked every [`ESTOP_POLL`] in that order.
fn watched_with_shutdown<R>(
    lease: &EstopLease,
    verb: &'static str,
    deadline: Option<Instant>,
    shutdown: Option<&Arc<ShutdownFlag>>,
    op: impl FnOnce(&AtomicBool) -> R,
) -> (R, Option<Stop>) {
    watched_with_controls(lease, verb, deadline, shutdown, None, None, op)
}

fn watched_with_controls<R>(
    lease: &EstopLease,
    verb: &'static str,
    deadline: Option<Instant>,
    shutdown: Option<&Arc<ShutdownFlag>>,
    cancel: Option<&Arc<AtomicBool>>,
    slow_run: Option<SlowRunWatch>,
    op: impl FnOnce(&AtomicBool) -> R,
) -> (R, Option<Stop>) {
    if is_shutting_down(shutdown.map(Arc::as_ref)) {
        return (op(&AtomicBool::new(false)), Some(Stop::Shutdown));
    }
    if cancel.is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire)) {
        return (op(&AtomicBool::new(false)), Some(Stop::ConnectionClosed));
    }
    if refuse_under_estop(lease, verb).is_err() {
        return (op(&AtomicBool::new(false)), Some(Stop::Estop));
    }
    let running = Arc::new(AtomicBool::new(true));
    let done = Arc::new(AtomicBool::new(false));
    let watcher = {
        let (running, done, lease, shutdown, cancel) = (
            running.clone(),
            done.clone(),
            lease.clone(),
            shutdown.cloned(),
            cancel.cloned(),
        );
        std::thread::spawn(move || {
            while !done.load(std::sync::atomic::Ordering::Relaxed) {
                let stop = if is_shutting_down(shutdown.as_deref()) {
                    Some(Stop::Shutdown)
                } else if cancel
                    .as_ref()
                    .is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire))
                {
                    Some(Stop::ConnectionClosed)
                } else if deadline.is_some_and(|at| Instant::now() >= at) {
                    Some(Stop::Deadline)
                } else if slow_run.as_ref().is_some_and(|watch| {
                    !watch.frames_done.load(std::sync::atomic::Ordering::Acquire)
                        && watch
                            .first_send_at
                            .get()
                            .is_some_and(|at| watch.clock.now() >= *at + watch.limit)
                }) {
                    Some(Stop::SlowRun)
                } else if estop_reads_engaged(&lease) {
                    Some(Stop::Estop)
                } else {
                    None
                };
                if stop.is_some() {
                    running.store(false, std::sync::atomic::Ordering::Release);
                    return stop;
                }
                std::thread::sleep(ESTOP_POLL); // ALLOW: e-stop/shutdown watch for one act verb, ends with it
            }
            None
        })
    };
    let out = {
        let _stop = SetOnDrop(&done);
        op(&running)
    };
    let stop = watcher.join().unwrap_or(Some(Stop::Estop));
    (out, stop)
}

#[cfg(test)]
fn watched<R>(
    lease: &EstopLease,
    verb: &'static str,
    deadline: Option<Instant>,
    op: impl FnOnce(&AtomicBool) -> R,
) -> (R, Option<Stop>) {
    watched_with_shutdown(lease, verb, deadline, None, op)
}

/// The e-stop on `lease` read without waiting for its lock: true when an
/// engage is counted, or when the latch reads engaged under `try_lock` or the
/// lock is poisoned; false when the latch reads clear or another thread
/// holds the lock. A send holding the lock reads the latch and the count
/// itself under it, and the next [`ESTOP_POLL`] reads them again.
fn estop_reads_engaged(lease: &EstopLease) -> bool {
    if lease.engage_pending() {
        return true;
    }
    match lease.try_lock() {
        Ok(lease) => !matches!(lease.estop(), EstopState::Clear),
        Err(std::sync::TryLockError::Poisoned(_)) => true,
        Err(std::sync::TryLockError::WouldBlock) => false,
    }
}

/// Refuse `verb` while the robot's e-stop holds ([`EstopLease::holds`]): the
/// latch is engaged or an engage is counted. A counted engage refuses without
/// taking the lease's lock.
fn refuse_under_estop(lease: &EstopLease, verb: &str) -> CerudResult<()> {
    if lease.holds() {
        return Err(estop_refusal(verb));
    }
    Ok(())
}

/// The error [`refuse_under_estop`] answers for `verb`:
/// `unavailable: the robot's e-stop is engaged, so <verb> is refused`.
pub(crate) fn estop_refusal(verb: &str) -> CerudError {
    verb_error(VerbError::Unavailable(format!(
        "the robot's e-stop is engaged, so {verb} is refused"
    )))
}

/// Outcome of [`send_unless_blocked`]: either `send` ran, or e-stop / control
/// lease blocked it under the shared lease lock.
#[derive(Debug, Clone, PartialEq, Eq)]
enum SendGateOutcome {
    Sent,
    Estop,
    LeaseLost,
    LeaseHeld {
        held_by: String,
        role: &'static str,
        fencing_token: u64,
    },
    LeaseRequired,
}

/// Result of [`send_unless_blocked_or_defer`].
enum GateStep {
    Done(SendGateOutcome),
    /// The gate checks passed, but `proceed` asked not to send yet.
    Deferred,
}

/// Run `send` while holding `lease`'s lock, if under that lock its e-stop
/// latch reads clear, no engage is counted, and the caller is permitted under
/// the live control lease at `lease.mono_now_ns()` (re-checking active holder
/// even when admission started unleased so a newly granted exclusive lease
/// stops competing multi-frame or waiting sends immediately).
#[cfg(test)]
fn send_unless_blocked(
    lease: &EstopLease,
    caller_id: Option<&str>,
    admitted_token: Option<u64>,
    send: &mut dyn FnMut(),
) -> SendGateOutcome {
    match send_unless_blocked_or_defer(lease, caller_id, admitted_token, &mut || true, send) {
        GateStep::Done(outcome) => outcome,
        GateStep::Deferred => unreachable!("proceed always returns true here"),
    }
}

/// [`send_unless_blocked`], except that once the checks pass, `proceed` runs
/// while the lease lock is still held. When `proceed` returns false, `send`
/// does not run, and the result is [`GateStep::Deferred`]. Because
/// [`DaemonShutdownGate::signal_async`] acquires the same lease lock before
/// committing shutdown, every send either finishes before shutdown commits or
/// observes the shutdown flag in `proceed` and aborts without sending.
fn send_unless_blocked_or_defer(
    lease: &EstopLease,
    caller_id: Option<&str>,
    admitted_token: Option<u64>,
    proceed: &mut dyn FnMut() -> bool,
    send: &mut dyn FnMut(),
) -> GateStep {
    match lease.lock() {
        Ok(mut latch) => {
            if !matches!(latch.estop(), EstopState::Clear) || lease.engage_pending() {
                return GateStep::Done(SendGateOutcome::Estop);
            }
            let mono_now = lease.mono_now_ns();
            let _ = latch.poll_deadman(mono_now);
            match admitted_token {
                Some(token) => {
                    let Some(session) = caller_id else {
                        return GateStep::Done(SendGateOutcome::LeaseLost);
                    };
                    if latch
                        .validate_fencing_token(session, token, mono_now)
                        .is_err()
                    {
                        return GateStep::Done(SendGateOutcome::LeaseLost);
                    }
                }
                None => match latch.active_holder(mono_now) {
                    Some(holder) if caller_id != Some(holder.session.as_str()) => {
                        return GateStep::Done(SendGateOutcome::LeaseHeld {
                            held_by: holder.session.clone(),
                            role: holder.role.as_str(),
                            fencing_token: holder.fencing_token,
                        });
                    }
                    None if lease.require_lease() => {
                        return GateStep::Done(SendGateOutcome::LeaseRequired);
                    }
                    Some(_) | None => {}
                },
            }
            if !proceed() {
                return GateStep::Deferred;
            }
            send();
            GateStep::Done(SendGateOutcome::Sent)
        }
        Err(_) => GateStep::Done(SendGateOutcome::Estop),
    }
}

/// Slow-run cutoff parameters re-checked under the lease lock before sending.
#[derive(Clone, Copy)]
struct SendCutoff<'a> {
    first_send_at: &'a OnceLock<Instant>,
    limit: Duration,
    clock: &'a CutoffClock,
}

impl SendCutoff<'_> {
    fn expired(self) -> bool {
        self.first_send_at
            .get()
            .is_some_and(|at| self.clock.now().saturating_duration_since(*at) > self.limit)
    }
}

fn gate_interrupted(
    running: &AtomicBool,
    shutdown: Option<&ShutdownFlag>,
    cancel: Option<&AtomicBool>,
    cutoff: Option<SendCutoff<'_>>,
) -> bool {
    !running.load(std::sync::atomic::Ordering::Acquire)
        || is_shutting_down(shutdown)
        || cancel.is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire))
        || cutoff.is_some_and(SendCutoff::expired)
}

fn interrupted_send_stop(
    shutdown: Option<&ShutdownFlag>,
    cancel: Option<&AtomicBool>,
    cutoff: Option<SendCutoff<'_>>,
    watcher_already_stopped: bool,
) -> Option<Stop> {
    if watcher_already_stopped {
        return None;
    }
    if is_shutting_down(shutdown) {
        Some(Stop::Shutdown)
    } else if cancel.is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire)) {
        Some(Stop::ConnectionClosed)
    } else if cutoff.is_some_and(SendCutoff::expired) {
        Some(Stop::SlowRun)
    } else {
        None
    }
}

/// Run `send` under `lease`'s lock via [`send_unless_blocked_or_defer`] only if
/// `running` still reads true, the host `shutdown` flag is clear, the live
/// `cancel` flag is clear, and any slow-run `cutoff` has not expired under the
/// lock; otherwise return `Err(LivenessProbeOutcome::Interrupted)` without
/// invoking `send`.
#[allow(clippy::too_many_arguments)]
fn send_unless_blocked_if_running(
    lease: &EstopLease,
    caller_id: Option<&str>,
    admitted_token: Option<u64>,
    running: &AtomicBool,
    shutdown: Option<&ShutdownFlag>,
    cancel: Option<&AtomicBool>,
    cutoff: Option<SendCutoff<'_>>,
    send: &mut dyn FnMut(),
) -> Result<SendGateOutcome, LivenessProbeOutcome> {
    match send_unless_blocked_or_defer(
        lease,
        caller_id,
        admitted_token,
        &mut || !gate_interrupted(running, shutdown, cancel, cutoff),
        send,
    ) {
        GateStep::Done(outcome) => Ok(outcome),
        GateStep::Deferred => Err(LivenessProbeOutcome::Interrupted),
    }
}

/// Runs the client liveness probe for an aged request, then sends through the
/// send gate. The age, `running` flag, host `shutdown` flag, live `cancel`
/// flag, and slow-run `cutoff` are read under the lease lock, after the gate
/// has waited for it, so time spent blocked on the lock counts and a stop,
/// shutdown, disconnect, or cutoff expiry arriving while waiting on the lock
/// aborts before sending or probing. When the request is aged, nothing is sent
/// yet and the lock is released before the probe runs. The gate is then taken
/// again, and its e-stop, lease, `running`, `shutdown`, live `cancel`, and
/// `cutoff` checks run again before the send. The probe runs at most once per
/// request.
#[allow(clippy::too_many_arguments)]
fn send_after_liveness_check(
    lease: &EstopLease,
    caller_id: Option<&str>,
    admitted_token: Option<u64>,
    probe: Option<&cerud::verbs::ClientLivenessProbe>,
    request_received_at: Instant,
    checked: &mut bool,
    running: &AtomicBool,
    shutdown: Option<&ShutdownFlag>,
    cancel: Option<&AtomicBool>,
    cutoff: Option<SendCutoff<'_>>,
    send: &mut dyn FnMut(),
) -> Result<SendGateOutcome, LivenessProbeOutcome> {
    let Some(probe) = probe else {
        return send_unless_blocked_if_running(
            lease,
            caller_id,
            admitted_token,
            running,
            shutdown,
            cancel,
            cutoff,
            send,
        );
    };
    if !*checked {
        let mut interrupted = false;
        let step = send_unless_blocked_or_defer(
            lease,
            caller_id,
            admitted_token,
            &mut || {
                if gate_interrupted(running, shutdown, cancel, cutoff) {
                    interrupted = true;
                    return false;
                }
                Instant::now().saturating_duration_since(request_received_at)
                    <= CLIENT_LIVENESS_AGE_THRESHOLD
            },
            send,
        );
        if interrupted {
            return Err(LivenessProbeOutcome::Interrupted);
        }
        *checked = true;
        match step {
            GateStep::Done(outcome) => return Ok(outcome),
            GateStep::Deferred => {}
        }
        match probe(running, CLIENT_LIVENESS_PROBE_TIMEOUT) {
            LivenessProbeOutcome::Alive => {}
            other => return Err(other),
        }
    }
    send_unless_blocked_if_running(
        lease,
        caller_id,
        admitted_token,
        running,
        shutdown,
        cancel,
        cutoff,
        send,
    )
}

#[cfg(test)]
fn send_unless_estop(lease: &EstopLease, send: &mut dyn FnMut()) -> bool {
    send_unless_blocked(lease, None, None, send) == SendGateOutcome::Sent
}

/// How old a single-shot `topic-publish` request may be when its frame is
/// sent: the 300 ms deadman of the robot's teleop safety gate
/// (`temi_safety_gate::DEADMAN_TIMEOUT`), which judges a command's age from
/// its wire stamp. A single-shot frame is stamped with its request's
/// [`Admission`], so the gate counts the time the request spent here, and a
/// request older than this at its send is refused instead of sent. The gate
/// applies its own check when it reads the frame.
const SINGLE_SHOT_MAX_AGE: Duration = Duration::from_millis(300);

/// A single-shot request's admission: the transport clock's reading when the
/// verb took the request, which becomes its frame's wire stamp, and how old
/// the request may get before that frame is sent ([`SINGLE_SHOT_MAX_AGE`]
/// outside tests). The production transport clock ([`RealClock`]) is a
/// monotonic uptime clock, so the stamp is never the 0 the gate drops as
/// unstamped, and it is never ahead of a later reading of the same clock.
#[derive(Debug, Clone, Copy)]
struct Admission {
    stamp_ns: u64,
    max_age: Duration,
}

impl Admission {
    /// The request's age when the same clock reads `now_ns`, if it is older
    /// than `max_age`. Exactly `max_age` is still in time, as it is for the
    /// safety gate; a reading behind the stamp is age zero.
    fn expired(self, now_ns: u64) -> Option<Duration> {
        let age = Duration::from_nanos(now_ns.saturating_sub(self.stamp_ns));
        (age > self.max_age).then_some(age)
    }
}

/// The process transport's clock: its own once it runs, and before then the
/// [`RealClock`] that [`TransportManager::get_or_init`] starts it with, so a
/// reading taken before it starts is on the clock that stamps its frames.
fn process_transport_now_ns() -> u64 {
    match TransportManager::get() {
        Ok(manager) => manager.clock().now_ns(),
        Err(_) => RealClock.now_ns(),
    }
}

/// Minimum slice capacity for cached embedded injectors so routine teleop
/// payloads share one publisher slot without churn.
const CACHED_INJECTOR_MIN_SLICE_LEN: u32 = 4096;

/// Cached shared [`cerulion_core::transport::network::IngressInjector`] for one
/// canonical topic on an injected [`TransportManager`].
struct CachedInjector {
    schema_hash: u64,
    max_slice_len: u32,
    injector: cerulion_core::transport::network::IngressInjector,
    sequence: std::sync::atomic::AtomicU32,
}

type SharedInjectorSlot = Arc<std::sync::Mutex<Option<CachedInjector>>>;
type SharedInjectorCache = std::sync::Mutex<std::collections::HashMap<String, SharedInjectorSlot>>;

/// `topic-publish`: publish frames of one message on a local topic. Refused
/// while the e-stop is engaged or while another operator holds the active
/// control lease; each frame goes out only with the latch read clear, no
/// engage counted, and the live control lease re-checked under the lease's
/// lock at its send.
pub struct TopicPublishVerb {
    lease: EstopLease,
    allowed_topics: Option<BTreeSet<String>>,
    single_shot_only: bool,
    single_shot_max_age: Duration,
    transport: Option<Arc<TransportManager>>,
    injectors: SharedInjectorCache,
    shutdown: Option<Arc<ShutdownFlag>>,
    #[cfg(test)]
    post_send_delay: Option<Duration>,
    cutoff_clock: CutoffClock,
    /// Added to the test clock after each sent frame but the last.
    #[cfg(test)]
    cutoff_step: Duration,
    /// Added to the test clock once, after the subscriber wait and before the
    /// first frame.
    #[cfg(test)]
    cutoff_before_first: Duration,
    /// Added to the test clock after the last frame, before the tail.
    #[cfg(test)]
    cutoff_after_last: Duration,
    /// Invoked in tests immediately after the final frame is sent, before the
    /// publish loop returns.
    #[cfg(test)]
    after_last_send: Option<Arc<dyn Fn() + Send + Sync>>,
}

impl TopicPublishVerb {
    /// The verb, checking the e-stop and control lease on `lease`. An
    /// `Arc<Mutex<ControlLease>>` becomes an [`EstopLease`] with a count of
    /// its own.
    pub fn new(lease: impl Into<EstopLease>) -> Self {
        Self {
            lease: lease.into(),
            allowed_topics: None,
            single_shot_only: false,
            single_shot_max_age: SINGLE_SHOT_MAX_AGE,
            transport: None,
            injectors: std::sync::Mutex::new(std::collections::HashMap::new()),
            shutdown: None,
            #[cfg(test)]
            post_send_delay: None,
            cutoff_clock: CutoffClock::default(),
            #[cfg(test)]
            cutoff_step: Duration::ZERO,
            #[cfg(test)]
            cutoff_before_first: Duration::ZERO,
            #[cfg(test)]
            cutoff_after_last: Duration::ZERO,
            #[cfg(test)]
            after_last_send: None,
        }
    }

    /// Restrict `topic-publish` to canonical topics in `allowed_topics`.
    pub(crate) fn with_allowed_topics(mut self, allowed_topics: BTreeSet<String>) -> Self {
        self.allowed_topics = Some(allowed_topics);
        self
    }

    /// Reject server-side repeat loops (`times > 1`) so every teleop heartbeat
    /// requires a fresh request from a connected desk. Each frame is stamped
    /// with its request's admission time on the transport clock, and a request
    /// still unsent after the verb's single-shot window ([`SINGLE_SHOT_MAX_AGE`]
    /// outside tests) is refused with nothing published. Without an injected transport the verb publishes on
    /// the process transport the same way.
    pub(crate) fn with_single_shot_only(mut self) -> Self {
        self.single_shot_only = true;
        self
    }

    /// Give single-shot requests `max_age` instead of [`SINGLE_SHOT_MAX_AGE`],
    /// for tests whose subject is not the window, so a loaded run cannot
    /// expire their requests.
    #[cfg(test)]
    fn with_single_shot_max_age(mut self, max_age: Duration) -> Self {
        self.single_shot_max_age = max_age;
        self
    }

    /// Publish through an injected [`TransportManager`] instead of the process
    /// singleton (used by embedded hosts running `local-transport`).
    pub(crate) fn with_transport(mut self, transport: Arc<TransportManager>) -> Self {
        self.transport = Some(transport);
        self
    }

    /// Abort in-flight waits and repeated publishes when `shutdown` is set.
    pub(crate) fn with_shutdown_flag(mut self, shutdown: Arc<ShutdownFlag>) -> Self {
        self.shutdown = Some(shutdown);
        self
    }

    /// Inject a deterministic sleep after each sent frame (before the last) so
    /// tests can exercise slow-run stopping on both publish loops.
    #[cfg(test)]
    fn with_post_send_delay(mut self, delay: Duration) -> Self {
        self.post_send_delay = Some(delay);
        self
    }

    /// Drive the slow-run cut-off from `clock`, adding `step` to it after each
    /// sent frame but the last.
    #[cfg(test)]
    fn with_cutoff_clock(mut self, clock: CutoffTestClock, step: Duration) -> Self {
        self.cutoff_clock = CutoffClock::follow(clock);
        self.cutoff_step = step;
        self
    }

    /// Add `before_first` to the test clock before the first frame and
    /// `after_last` after the last frame.
    #[cfg(test)]
    fn with_cutoff_edges(mut self, before_first: Duration, after_last: Duration) -> Self {
        self.cutoff_before_first = before_first;
        self.cutoff_after_last = after_last;
        self
    }

    /// Run `hook` immediately after the final frame is sent in tests.
    #[cfg(test)]
    fn with_after_last_send(mut self, hook: Arc<dyn Fn() + Send + Sync>) -> Self {
        self.after_last_send = Some(hook);
        self
    }

    fn execute_inner(
        &self,
        caller_id: Option<&str>,
        args: &Value,
        ctx: Option<&ExecutionContext>,
    ) -> CerudResult<Value> {
        // Age counts from when the server read the request, so time spent on
        // authorization and the intent receipt before this handler still counts.
        let request_received_at = ctx
            .and_then(|ctx| ctx.request_read_at)
            .unwrap_or_else(Instant::now);
        // A single-shot request's admission, read on the clock that stamps its
        // frame before anything else runs: its age counts from here.
        let admission = self.single_shot_only.then(|| Admission {
            stamp_ns: match &self.transport {
                Some(manager) => manager.clock().now_ns(),
                None => process_transport_now_ns(),
            },
            max_age: self.single_shot_max_age,
        });
        refuse_under_estop(&self.lease, TOPIC_PUBLISH)?;
        if is_shutting_down(self.shutdown.as_deref()) {
            return Err(verb_error(VerbError::Unavailable(format!(
                "the host is shutting down; refusing {TOPIC_PUBLISH}"
            ))));
        }
        let provided_token = optional_fencing_token(args)?;
        let provided_lease_id = optional_lease_id(args)?;
        let admitted_lease = self
            .lease
            .check_control_lease(
                caller_id,
                provided_token,
                provided_lease_id,
                self.lease.mono_now_ns(),
            )
            .map_err(CerudError::Lease)?;
        let topic = str_arg(args, "topic")?;
        if let Some(allowed) = &self.allowed_topics {
            let canonical = if topic.starts_with('/') {
                topic.to_string()
            } else {
                format!("/{topic}")
            };
            if !allowed.contains(&canonical) {
                return Err(verb_error(VerbError::Unavailable(format!(
                    "topic '{topic}' is not in the embedded teleop publish allowlist"
                ))));
            }
        }
        let type_arg = str_arg(args, "type")?;
        let message = text_arg(args, "message")?;
        let times = match args.get("times") {
            None | Some(Value::Null) => 1,
            Some(v) => v
                .as_u64()
                .filter(|n| *n >= 1)
                .ok_or_else(|| usage("`times` must be an integer of at least 1".to_string()))?,
        };
        if self.single_shot_only && times > 1 {
            return Err(usage(
                "embedded teleop requires single-shot publishes (`times` must be 1); send a fresh \
                 request for each heartbeat"
                    .to_string(),
            ));
        }
        let rate_hz = match args.get("rate_hz") {
            None | Some(Value::Null) => None,
            Some(v) => Some(
                v.as_f64()
                    .ok_or_else(|| usage("`rate_hz` must be a number".to_string()))?,
            ),
        };
        let wait = seconds_arg(
            args,
            "wait_subscribers_s",
            publish::DEFAULT_WAIT_SUBSCRIBERS,
        )?;
        let period = publish::publish_period(times, rate_hz).map_err(verb_error)?;
        let publish_span = first_to_last_span(times, rate_hz);
        if publish_span > MAX_REMOTE_PUBLISH_SPAN {
            return Err(remote_publish_span_refusal(times, rate_hz, publish_span));
        }
        let frames_span = publish::frames_span(period, times);
        if wait.saturating_add(frames_span) > MAX_PUBLISH_SPAN {
            return Err(usage(format!(
                "the subscriber wait plus {times} frames at that rate take longer than {} s",
                MAX_PUBLISH_SPAN.as_secs()
            )));
        }
        let name = qualified_type_name(type_arg, InterfaceKind::Message).map_err(verb_error)?;
        let walker =
            cerulion_msgio::checked_walker(cerulion_msgio::store_schemas(schemas_dir().as_deref()))
                .map_err(verb_error)?;
        if !walker.knows(&name) {
            return Err(usage(format!(
                "unknown message type '{name}' on this robot: not a built-in ROS 2 type and not \
                 in the {SCHEMAS_DIR_ENV} store"
            )));
        }
        let canonical_topic = if topic.starts_with('/') {
            topic.to_string()
        } else {
            format!("/{topic}")
        };
        let admitted_token = admitted_lease.as_ref().map(|(_, token)| *token);
        // A single-shot request always publishes through `publish_on_manager`,
        // on the process transport when none is injected, so its frame keeps
        // its admission age and expires from it.
        let process_transport;
        let manager = match &self.transport {
            Some(manager) => Some(manager),
            None if self.single_shot_only => {
                process_transport = cerulion_core::TransportManager::get_or_init()
                    .map_err(|error| verb_error(VerbError::Unavailable(error.to_string())))?;
                Some(&process_transport)
            }
            None => None,
        };
        let cancel = if self.single_shot_only {
            None
        } else {
            ctx.and_then(|c| c.cancel.as_ref())
        };
        let liveness_probe = if self.single_shot_only {
            None
        } else {
            ctx.and_then(|c| c.liveness_probe.as_ref())
        };
        if cancel.is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire)) {
            return Err(verb_error(VerbError::Unavailable(
                "Nothing was published because the client connection closed.".to_string(),
            )));
        }
        let deadline = Instant::now() + PUBLISH_DEADLINE;
        let slow_run_limit = MAX_REMOTE_PUBLISH_SPAN + REMOTE_PUBLISH_OVERRUN_MARGIN;
        let first_send_at: Arc<OnceLock<Instant>> = Arc::new(OnceLock::new());
        let frames_done = Arc::new(AtomicBool::new(false));
        let slow_run = (!self.single_shot_only).then(|| SlowRunWatch {
            first_send_at: Arc::clone(&first_send_at),
            frames_done: Arc::clone(&frames_done),
            limit: slow_run_limit,
            clock: self.cutoff_clock.clone(),
        });
        let send_cutoff = (!self.single_shot_only).then(|| SendCutoff {
            first_send_at: &first_send_at,
            limit: slow_run_limit,
            clock: &self.cutoff_clock,
        });
        let mut sent_count: u64 = 0;
        let mut liveness_checked = false;
        let mut send_stop: Option<Stop> = None;
        let (report, stop) = if let Some(manager) = manager {
            crate::wire::wire_servable(
                manager,
                &canonical_topic,
                cerulion_core::transport::TeardownWait::Bounded,
            )
            .map_err(|refusal| {
                let message = refusal.message(topic);
                match refusal {
                    crate::wire::SourceRefusal::Reserved => verb_error(VerbError::Usage(message)),
                    crate::wire::SourceRefusal::Mirror
                    | crate::wire::SourceRefusal::MarkerUnavailable(_)
                    | crate::wire::SourceRefusal::Excluded(_) => {
                        verb_error(VerbError::Unavailable(message))
                    }
                }
            })?;
            let _remote_lease = manager
                .acquire_remote_topic_lease(&canonical_topic)
                .map_err(|error| verb_error(VerbError::Unavailable(error.to_string())))?;
            watched_with_controls(
                &self.lease,
                TOPIC_PUBLISH,
                Some(deadline),
                self.shutdown.as_ref(),
                cancel,
                slow_run,
                |running| {
                    publish_on_manager(
                        manager,
                        &self.injectors,
                        &canonical_topic,
                        &message,
                        times,
                        period,
                        wait,
                        &walker,
                        &name,
                        admission,
                        running,
                        |send| {
                            if is_shutting_down(self.shutdown.as_deref()) {
                                running.store(false, std::sync::atomic::Ordering::Release);
                                send_stop = Some(Stop::Shutdown);
                                return;
                            }
                            if cancel
                                .is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire))
                            {
                                running.store(false, std::sync::atomic::Ordering::Relaxed);
                                send_stop = Some(Stop::ConnectionClosed);
                                return;
                            }
                            #[cfg(test)]
                            if first_send_at.get().is_none() {
                                self.cutoff_clock.advance(self.cutoff_before_first);
                            }
                            if send_cutoff.is_some_and(SendCutoff::expired) {
                                running.store(false, std::sync::atomic::Ordering::Relaxed);
                                send_stop = Some(Stop::SlowRun);
                                return;
                            }
                            // Start the slow-run window when the first send begins, not when it
                            // returns, so a slow first send does not give later frames a new window.
                            let mut send_marked = || {
                                if first_send_at.get().is_none() {
                                    let _ = first_send_at.set(self.cutoff_clock.now());
                                }
                                send();
                            };
                            let gate = match send_after_liveness_check(
                                &self.lease,
                                caller_id,
                                admitted_token,
                                liveness_probe,
                                request_received_at,
                                &mut liveness_checked,
                                running,
                                self.shutdown.as_deref(),
                                cancel.map(Arc::as_ref),
                                send_cutoff,
                                &mut send_marked,
                            ) {
                                Ok(gate) => gate,
                                Err(LivenessProbeOutcome::Interrupted) => {
                                    let watcher_already_stopped =
                                        !running.load(std::sync::atomic::Ordering::Acquire);
                                    running.store(false, std::sync::atomic::Ordering::Release);
                                    if let Some(reason) = interrupted_send_stop(
                                        self.shutdown.as_deref(),
                                        cancel.map(Arc::as_ref),
                                        send_cutoff,
                                        watcher_already_stopped,
                                    ) {
                                        send_stop = Some(reason);
                                    }
                                    return;
                                }
                                Err(LivenessProbeOutcome::Alive) => {
                                    unreachable!(
                                        "an alive probe returns Ok from the liveness check"
                                    )
                                }
                                Err(LivenessProbeOutcome::Unconfirmed) => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::ClientUnconfirmed);
                                    return;
                                }
                            };
                            match gate {
                                SendGateOutcome::Sent => {
                                    sent_count += 1;
                                    if sent_count >= times {
                                        frames_done
                                            .store(true, std::sync::atomic::Ordering::Release);
                                    }
                                    #[cfg(test)]
                                    if let Some(delay) = self.post_send_delay {
                                        if sent_count < times {
                                            std::thread::sleep(delay);
                                        }
                                    }
                                    #[cfg(test)]
                                    if sent_count < times {
                                        self.cutoff_clock.advance(self.cutoff_step);
                                    } else {
                                        self.cutoff_clock.advance(self.cutoff_after_last);
                                        if let Some(ref hook) = self.after_last_send {
                                            hook();
                                        }
                                    }
                                }
                                SendGateOutcome::Estop => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::Estop);
                                }
                                SendGateOutcome::LeaseLost => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::LeaseLost);
                                }
                                SendGateOutcome::LeaseHeld {
                                    held_by,
                                    role,
                                    fencing_token,
                                } => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::LeaseHeld {
                                        held_by,
                                        role,
                                        fencing_token,
                                    });
                                }
                                SendGateOutcome::LeaseRequired => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::LeaseRequired);
                                }
                            }
                        },
                    )
                },
            )
        } else {
            servable(topic)?;
            let _remote_lease = remote_lease(topic)?;
            let req = publish::PubRequest {
                topic,
                message: &message,
                times,
                rate_hz,
                wait_subscribers: wait,
            };
            // The publish loop polls the running flag in the subscriber wait,
            // between frames and in the linger, and sends each frame through
            // send_unless_blocked.
            watched_with_controls(
                &self.lease,
                TOPIC_PUBLISH,
                Some(deadline),
                self.shutdown.as_ref(),
                cancel,
                slow_run,
                |running| {
                    publish::publish_message_gated(
                        &req,
                        &walker,
                        &name,
                        running,
                        |_| (),
                        |send| {
                            if is_shutting_down(self.shutdown.as_deref()) {
                                running.store(false, std::sync::atomic::Ordering::Release);
                                send_stop = Some(Stop::Shutdown);
                                return;
                            }
                            if cancel
                                .is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire))
                            {
                                running.store(false, std::sync::atomic::Ordering::Relaxed);
                                send_stop = Some(Stop::ConnectionClosed);
                                return;
                            }
                            #[cfg(test)]
                            if first_send_at.get().is_none() {
                                self.cutoff_clock.advance(self.cutoff_before_first);
                            }
                            if send_cutoff.is_some_and(SendCutoff::expired) {
                                running.store(false, std::sync::atomic::Ordering::Relaxed);
                                send_stop = Some(Stop::SlowRun);
                                return;
                            }
                            // Start the slow-run window when the first send begins, not when it
                            // returns, so a slow first send does not give later frames a new window.
                            let mut send_marked = || {
                                if first_send_at.get().is_none() {
                                    let _ = first_send_at.set(self.cutoff_clock.now());
                                }
                                send();
                            };
                            let gate = match send_after_liveness_check(
                                &self.lease,
                                caller_id,
                                admitted_token,
                                liveness_probe,
                                request_received_at,
                                &mut liveness_checked,
                                running,
                                self.shutdown.as_deref(),
                                cancel.map(Arc::as_ref),
                                send_cutoff,
                                &mut send_marked,
                            ) {
                                Ok(gate) => gate,
                                Err(LivenessProbeOutcome::Interrupted) => {
                                    let watcher_already_stopped =
                                        !running.load(std::sync::atomic::Ordering::Acquire);
                                    running.store(false, std::sync::atomic::Ordering::Release);
                                    if let Some(reason) = interrupted_send_stop(
                                        self.shutdown.as_deref(),
                                        cancel.map(Arc::as_ref),
                                        send_cutoff,
                                        watcher_already_stopped,
                                    ) {
                                        send_stop = Some(reason);
                                    }
                                    return;
                                }
                                Err(LivenessProbeOutcome::Alive) => {
                                    unreachable!(
                                        "an alive probe returns Ok from the liveness check"
                                    )
                                }
                                Err(LivenessProbeOutcome::Unconfirmed) => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::ClientUnconfirmed);
                                    return;
                                }
                            };
                            match gate {
                                SendGateOutcome::Sent => {
                                    sent_count += 1;
                                    if sent_count >= times {
                                        frames_done
                                            .store(true, std::sync::atomic::Ordering::Release);
                                    }
                                    #[cfg(test)]
                                    if let Some(delay) = self.post_send_delay {
                                        if sent_count < times {
                                            std::thread::sleep(delay);
                                        }
                                    }
                                    #[cfg(test)]
                                    if sent_count < times {
                                        self.cutoff_clock.advance(self.cutoff_step);
                                    } else {
                                        self.cutoff_clock.advance(self.cutoff_after_last);
                                        if let Some(ref hook) = self.after_last_send {
                                            hook();
                                        }
                                    }
                                }
                                SendGateOutcome::Estop => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::Estop);
                                }
                                SendGateOutcome::LeaseLost => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::LeaseLost);
                                }
                                SendGateOutcome::LeaseHeld {
                                    held_by,
                                    role,
                                    fencing_token,
                                } => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::LeaseHeld {
                                        held_by,
                                        role,
                                        fencing_token,
                                    });
                                }
                                SendGateOutcome::LeaseRequired => {
                                    running.store(false, std::sync::atomic::Ordering::Relaxed);
                                    send_stop = Some(Stop::LeaseRequired);
                                }
                            }
                        },
                    )
                },
            )
        };
        let stop = send_stop.or(stop);
        let sent = report.as_ref().map_or(0, |r| r.frames);
        let skipped = report
            .as_ref()
            .ok()
            .and_then(publish::PubReport::skipped_note)
            .map(|note| format!("; {note}"))
            .unwrap_or_default();
        match stop {
            Some(Stop::Estop) => {
                return Err(verb_error(VerbError::Unavailable(format!(
                    "the robot's e-stop engaged after {sent} of {times} frames{skipped}"
                ))))
            }
            Some(Stop::LeaseLost) => {
                return Err(CerudError::Lease(format!(
                    "stale_fencing_token: control lease was preempted or expired after {sent} of \
                     {times} frames{skipped}"
                )))
            }
            Some(Stop::LeaseHeld {
                held_by,
                role,
                fencing_token,
            }) => {
                return Err(CerudError::Lease(format!(
                    "lease_held: control lease acquired by '{held_by}' (role {role}, \
                     fencing_token {fencing_token}) after {sent} of {times} frames{skipped}"
                )))
            }
            Some(Stop::LeaseRequired) => {
                return Err(CerudError::Lease(format!(
                    "lease_required: control lease required after {sent} of {times} frames{skipped}"
                )))
            }
            // Never report a shutdown error if every requested frame already went out.
            Some(Stop::Shutdown) if sent < times => {
                return Err(verb_error(VerbError::Unavailable(format!(
                    "the host is shutting down after {sent} of {times} frames{skipped}"
                ))))
            }
            Some(Stop::Shutdown) => {}
            Some(Stop::ClientUnconfirmed) => {
                return Err(verb_error(VerbError::Unavailable(
                    "Nothing was published: the robot could not confirm that the client was still connected. If you were trying to stop the robot, use its hardware stop."
                        .to_string(),
                )));
            }
            Some(Stop::ConnectionClosed) => {
                if sent == 0 {
                    return Err(verb_error(VerbError::Unavailable(
                        "Nothing was published because the client connection closed.".to_string(),
                    )));
                }
                return Err(verb_error(VerbError::Unavailable(format!(
                    "the publish was stopped after {sent} of {times} frames because the client connection closed{skipped}."
                ))));
            }
            // Never report a slow-run error if every requested message already went out.
            Some(Stop::SlowRun) if sent < times => {
                if sent == 0 {
                    return Err(verb_error(VerbError::Unavailable(format!(
                        "the publish was stopped before any frame went out because it ran longer than {} ms.",
                        MAX_REMOTE_PUBLISH_SPAN.as_millis()
                    ))));
                }
                return Err(verb_error(VerbError::Unavailable(format!(
                    "the publish was stopped after {sent} of {times} frames because it ran longer than {} ms{skipped}.",
                    MAX_REMOTE_PUBLISH_SPAN.as_millis()
                ))));
            }
            Some(Stop::SlowRun) => {}
            Some(Stop::Deadline) => {
                return Err(verb_error(VerbError::Internal(format!(
                    "the publish was still running {} s after it started and was stopped after \
                     {sent} of {times} frames{skipped}",
                    PUBLISH_DEADLINE.as_secs()
                ))))
            }
            None => {}
        }
        let report = report.map_err(verb_error)?;
        Ok(json!({
            "topic": report.topic,
            "type": report.type_name,
            "frames": report.frames,
            "subscribers": report.subscribers,
            "skipped": report.skipped,
            "line": report.line(),
        }))
    }
}

fn injector_slot_for(cache: &SharedInjectorCache, topic: &str) -> SharedInjectorSlot {
    let mut map = cache.lock().unwrap_or_else(|e| e.into_inner());
    Arc::clone(
        map.entry(topic.to_string())
            .or_insert_with(|| Arc::new(std::sync::Mutex::new(None))),
    )
}

/// Maximum number of times `publish_on_manager` retries a single frame when
/// `slot_lock` is contended or replaced by an overlapping publish of another
/// type or larger size between pre-send preparation and the non-blocking send
/// check. Guards against livelock under continuous mixed-type contention.
const MAX_SLOT_RETRY_ATTEMPTS: usize = 128;

fn ensure_cached_injector(
    slot_lock: &SharedInjectorSlot,
    manager: &TransportManager,
    topic: &str,
    schema_hash: u64,
    required_len: u32,
) -> Result<(), VerbError> {
    let mut guard = slot_lock.lock().unwrap_or_else(|e| e.into_inner());
    let matches = guard.as_ref().is_some_and(|cached| {
        cached.schema_hash == schema_hash && cached.max_slice_len >= required_len
    });
    if !matches {
        // Drop any incompatible or smaller cached injector BEFORE opening the
        // replacement so at most one cached publisher slot is ever held per topic.
        let prior_seq = guard.take().map_or(0, |old| {
            if old.schema_hash == schema_hash {
                old.sequence.load(std::sync::atomic::Ordering::Relaxed)
            } else {
                0
            }
        });
        let target_len = required_len.max(CACHED_INJECTOR_MIN_SLICE_LEN);
        let slot = MaxSliceLen::try_new(target_len).ok_or_else(|| {
            VerbError::Encode(format!(
                "a {target_len}-byte frame passes the u32 size field"
            ))
        })?;
        let injector = manager
            .create_ingress_injector_with(topic, schema_hash, slot, FullQueueSend::Discard)
            .map_err(VerbError::from)?;
        *guard = Some(CachedInjector {
            schema_hash,
            max_slice_len: target_len,
            injector,
            sequence: std::sync::atomic::AtomicU32::new(prior_seq),
        });
    }
    Ok(())
}

// Test-only signal fired when a publish on this thread enters its subscriber wait.
// It is thread-local, so another publish on another thread cannot wake it.
// Shipped builds have no such hook.
#[cfg(test)]
thread_local! {
    static SUBSCRIBER_WAIT_ENTERED: std::cell::RefCell<Option<std::sync::Arc<dyn Fn() + Send + Sync>>> =
        const { std::cell::RefCell::new(None) };
}

#[cfg(test)]
fn note_subscriber_wait_entered() {
    let hook = SUBSCRIBER_WAIT_ENTERED.with(|slot| slot.borrow().clone());
    if let Some(hook) = hook {
        hook();
    }
}

#[cfg(test)]
fn set_subscriber_wait_entered_hook(hook: Option<std::sync::Arc<dyn Fn() + Send + Sync>>) {
    SUBSCRIBER_WAIT_ENTERED.with(|slot| {
        *slot.borrow_mut() = hook;
    });
}

/// Publish frames on an injected [`TransportManager`] (for embedded hosts
/// running `local-transport` without a process-wide singleton), reusing one
/// cached [`cerulion_core::transport::network::IngressInjector`] per topic
/// and applying the same e-stop / lease `send_gate` per frame.
///
/// `admission` is a single-shot request's [`Admission`], on `manager`'s
/// clock. With it, the subscriber wait ends once the request is older than
/// its `max_age`, the frame is stamped with the admission stamp instead of
/// its send time, and a request older than `max_age` when its frame is about
/// to go out (checked under `send_gate`, so slot retries count) is refused
/// unsent.
#[allow(clippy::too_many_arguments)]
fn publish_on_manager(
    manager: &TransportManager,
    injectors: &SharedInjectorCache,
    topic: &str,
    message: &str,
    times: u64,
    period: Duration,
    wait_subscribers: Duration,
    walker: &cerulion_core::codegen::FrameWalker,
    name: &str,
    admission: Option<Admission>,
    running: &AtomicBool,
    mut send_gate: impl FnMut(&mut dyn FnMut()),
) -> Result<publish::PubReport, VerbError> {
    let mut frame = message_frame(walker, name, message, 0)?;
    let mut header = WireHeader::read_from_buf(&frame)
        .ok_or_else(|| VerbError::Encode("the encoded frame has no header".to_string()))?;
    let required_len = u32::try_from(frame.len()).map_err(|_| {
        VerbError::Encode(format!(
            "a {}-byte frame passes the u32 size field",
            frame.len()
        ))
    })?;
    if MaxSliceLen::try_new(required_len).is_none() {
        return Err(VerbError::Encode(format!(
            "a {}-byte frame passes the u32 size field",
            frame.len()
        )));
    }

    let slot_lock = injector_slot_for(injectors, topic);
    ensure_cached_injector(&slot_lock, manager, topic, header.schema_hash, required_len)?;

    // Honor `wait_subscribers_s` with the same bounded, cancellable wait as
    // `cerulion_msgio::publish::publish_message_gated`, without holding the
    // injector lock across sleeps.
    if !wait_subscribers.is_zero() {
        #[cfg(test)]
        note_subscriber_wait_entered();
        let wait_until = Instant::now() + wait_subscribers;
        while running.load(std::sync::atomic::Ordering::Relaxed) && Instant::now() < wait_until {
            if admission
                .is_some_and(|admitted| admitted.expired(manager.clock().now_ns()).is_some())
            {
                break;
            }
            let count = {
                let guard = slot_lock.lock().unwrap_or_else(|e| e.into_inner());
                guard
                    .as_ref()
                    .and_then(|cached| cached.injector.subscriber_count())
                    .unwrap_or(0)
            };
            if count > 0 {
                break;
            }
            let remaining = wait_until.saturating_duration_since(Instant::now());
            std::thread::sleep(remaining.min(ESTOP_POLL)); // ALLOW: bounded subscriber wait in embedded act verb
        }
    }

    let mut frames = 0u64;
    let mut subscribers = 0usize;
    let mut skipped = 0u64;
    let mut next = Instant::now();
    // When the first frame's send is entered, after the send gate has run its
    // checks (slot retries included). A gate that takes long (a client
    // liveness probe) must not make the later frames overdue, so pacing is
    // re-based on it once the first frame is out.
    let mut first_send_entered: Option<Instant> = None;
    while frames < times && running.load(std::sync::atomic::Ordering::Relaxed) {
        if frames > 0 {
            next += period;
            while Instant::now() < next {
                if !running.load(std::sync::atomic::Ordering::Relaxed) {
                    break;
                }
                let remaining = next.saturating_duration_since(Instant::now());
                std::thread::sleep(remaining.min(ESTOP_POLL)); // ALLOW: bounded inter-frame wait in act verb
            }
            if !running.load(std::sync::atomic::Ordering::Relaxed) {
                break;
            }
        }
        enum GateSendOutcome {
            Sent(ReinjectOutcome, usize),
            Retry,
            Expired {
                age: Duration,
                max_age: Duration,
                attached: usize,
            },
        }

        let mut slot_retries = 0usize;
        let sent = loop {
            if !running.load(std::sync::atomic::Ordering::Relaxed) {
                break None;
            }
            // Prepare any missing/incompatible/undersized injector OUTSIDE
            // `send_gate` so `self.lease` (the e-stop lock) is never held while
            // waiting on `slot_lock` or opening/creating shared-memory services.
            ensure_cached_injector(&slot_lock, manager, topic, header.schema_hash, required_len)?;

            let mut outcome = None;
            send_gate(&mut || {
                if frames == 0 {
                    first_send_entered = Some(Instant::now());
                }
                // Lock order is strictly `self.lease` (held by `send_gate`) -> `slot_lock`.
                // Use non-blocking `try_lock` ONLY and never create/open services
                // here so `engage-estop` is never delayed by injector contention
                // or setup.
                let guard = match slot_lock.try_lock() {
                    Ok(guard) => guard,
                    Err(std::sync::TryLockError::Poisoned(poisoned)) => poisoned.into_inner(),
                    Err(std::sync::TryLockError::WouldBlock) => {
                        outcome = Some(GateSendOutcome::Retry);
                        return;
                    }
                };
                match guard.as_ref() {
                    Some(cached)
                        if cached.schema_hash == header.schema_hash
                            && cached.max_slice_len >= required_len =>
                    {
                        let now_ns = manager.clock().now_ns();
                        if let Some(admitted) = admission {
                            if let Some(age) = admitted.expired(now_ns) {
                                outcome = Some(GateSendOutcome::Expired {
                                    age,
                                    max_age: admitted.max_age,
                                    attached: cached.injector.subscriber_count().unwrap_or(0),
                                });
                                return;
                            }
                        }
                        header.sequence = cached
                            .sequence
                            .fetch_add(1, std::sync::atomic::Ordering::Relaxed)
                            .wrapping_add(1);
                        header.timestamp_ns =
                            admission.map_or(now_ns, |admitted| admitted.stamp_ns);
                        header.write_to_buf(&mut frame[..WireHeader::SIZE]);
                        let before = cached.injector.subscriber_count().unwrap_or(0);
                        let reinject = cached.injector.reinject_raw(&frame);
                        let after = cached.injector.subscriber_count().unwrap_or(0);
                        outcome = Some(GateSendOutcome::Sent(reinject, before.min(after)));
                    }
                    _ => {
                        outcome = Some(GateSendOutcome::Retry);
                    }
                }
            });

            match outcome {
                None => break None,
                Some(GateSendOutcome::Sent(reinject, attached)) => {
                    break Some((reinject, attached));
                }
                Some(GateSendOutcome::Expired {
                    age,
                    max_age,
                    attached,
                }) => {
                    return Err(VerbError::Unavailable(format!(
                        "the request was {} ms old when its frame was about to be sent on '{topic}' \
                         with {attached} subscriber(s) attached, past the {} ms single-shot \
                         window, so nothing was published; send a fresh request",
                        age.as_millis(),
                        max_age.as_millis()
                    )));
                }
                Some(GateSendOutcome::Retry) => {
                    slot_retries += 1;
                    if slot_retries >= MAX_SLOT_RETRY_ATTEMPTS {
                        return Err(VerbError::Internal(format!(
                            "publishing frame {} on '{topic}' could not acquire a matching \
                             injector after {MAX_SLOT_RETRY_ATTEMPTS} retries",
                            frames + 1
                        )));
                    }
                    std::thread::yield_now();
                }
            }
        };
        match sent {
            None => break,
            Some((ReinjectOutcome::Injected { recipients }, attached)) => {
                frames += 1;
                if frames == 1 {
                    if let Some(at) = first_send_entered {
                        next = at;
                    }
                }
                subscribers = recipients;
                skipped += attached.saturating_sub(recipients) as u64;
            }
            Some((other, _)) => {
                return Err(VerbError::Internal(format!(
                    "publishing frame {} on '{topic}' failed: {other:?}",
                    frames + 1
                )));
            }
        }
    }
    if frames == 0 {
        return Err(VerbError::Internal(format!(
            "interrupted before any frame was published on '{topic}'"
        )));
    }
    // The cached injector remains alive on `TopicPublishVerb` across calls, so
    // its loan pool is not dropped immediately after send and no per-call
    // linger sleep is needed.
    Ok(publish::PubReport {
        topic: topic.to_string(),
        type_name: name.to_string(),
        frames,
        subscribers,
        skipped,
    })
}

impl VerbHandler for TopicPublishVerb {
    fn name(&self) -> &'static str {
        TOPIC_PUBLISH
    }

    fn is_mutating(&self) -> bool {
        true
    }

    fn execute(&self, args: &Value) -> CerudResult<Value> {
        self.execute_inner(None, args, None)
    }

    fn execute_with_caller(&self, caller: &CallerIdentity, args: &Value) -> CerudResult<Value> {
        self.execute_inner(Some(&caller.id), args, None)
    }

    fn execute_with_context(
        &self,
        caller: &CallerIdentity,
        args: &Value,
        ctx: &ExecutionContext,
    ) -> CerudResult<Value> {
        self.execute_inner(Some(&caller.id), args, Some(ctx))
    }
}

/// `service-call`: call a service on this robot once. Refused while the
/// e-stop is engaged or while another operator holds the active control lease;
/// the request goes out only with the latch read clear, no engage counted, and
/// the live control lease re-checked under the lease's lock at the send.
pub struct ServiceCallVerb {
    lease: EstopLease,
    shutdown: Option<Arc<ShutdownFlag>>,
}

impl ServiceCallVerb {
    /// The verb, checking the e-stop and control lease on `lease`. An
    /// `Arc<Mutex<ControlLease>>` becomes an [`EstopLease`] with a count of
    /// its own.
    pub fn new(lease: impl Into<EstopLease>) -> Self {
        Self {
            lease: lease.into(),
            shutdown: None,
        }
    }

    /// Refuse new calls and abort in-flight waits when `shutdown` is set.
    pub(crate) fn with_shutdown_flag(mut self, shutdown: Arc<ShutdownFlag>) -> Self {
        self.shutdown = Some(shutdown);
        self
    }

    fn execute_inner(&self, caller_id: Option<&str>, args: &Value) -> CerudResult<Value> {
        refuse_under_estop(&self.lease, SERVICE_CALL)?;
        if is_shutting_down(self.shutdown.as_deref()) {
            return Err(verb_error(VerbError::Unavailable(format!(
                "the host is shutting down; refusing {SERVICE_CALL}"
            ))));
        }
        let provided_token = optional_fencing_token(args)?;
        let provided_lease_id = optional_lease_id(args)?;
        let admitted_lease = self
            .lease
            .check_control_lease(
                caller_id,
                provided_token,
                provided_lease_id,
                self.lease.mono_now_ns(),
            )
            .map_err(CerudError::Lease)?;
        let service_name = str_arg(args, "service")?;
        let type_arg = str_arg(args, "type")?;
        let request = text_arg(args, "request")?;
        let timeout = seconds_arg(args, "timeout_s", service::DEFAULT_CALL_TIMEOUT)?;
        service::check_service_name(service_name).map_err(verb_error)?;
        let types = service::resolve_store_service_types(type_arg, schemas_dir().as_deref())
            .map_err(verb_error)?;
        servable(service_name)?;
        let request_topic = cerulion_core::transport::service::request_topic(service_name);
        servable(&request_topic)?;
        let _request_lease = remote_lease(&request_topic)?;
        let req = service::CallRequest {
            service: service_name,
            type_name: type_arg,
            request: &request,
            timeout,
        };
        let admitted_token = admitted_lease.as_ref().map(|(_, token)| *token);
        let mut send_stop: Option<Stop> = None;
        let (call, stop) = watched_with_shutdown(
            &self.lease,
            SERVICE_CALL,
            None,
            self.shutdown.as_ref(),
            |running| {
                service::service_call_gated(&req, &types, running, |send| {
                    if is_shutting_down(self.shutdown.as_deref()) {
                        running.store(false, std::sync::atomic::Ordering::Release);
                        send_stop = Some(Stop::Shutdown);
                        return;
                    }
                    match send_unless_blocked_if_running(
                        &self.lease,
                        caller_id,
                        admitted_token,
                        running,
                        self.shutdown.as_deref(),
                        None,
                        None,
                        send,
                    ) {
                        Ok(SendGateOutcome::Sent) => {}
                        Ok(SendGateOutcome::Estop) => {
                            running.store(false, std::sync::atomic::Ordering::Release);
                            send_stop = Some(Stop::Estop);
                        }
                        Ok(SendGateOutcome::LeaseLost) => {
                            running.store(false, std::sync::atomic::Ordering::Release);
                            send_stop = Some(Stop::LeaseLost);
                        }
                        Ok(SendGateOutcome::LeaseHeld {
                            held_by,
                            role,
                            fencing_token,
                        }) => {
                            running.store(false, std::sync::atomic::Ordering::Release);
                            send_stop = Some(Stop::LeaseHeld {
                                held_by,
                                role,
                                fencing_token,
                            });
                        }
                        Ok(SendGateOutcome::LeaseRequired) => {
                            running.store(false, std::sync::atomic::Ordering::Release);
                            send_stop = Some(Stop::LeaseRequired);
                        }
                        Err(_) => {
                            let watcher_already_stopped =
                                !running.load(std::sync::atomic::Ordering::Acquire);
                            running.store(false, std::sync::atomic::Ordering::Release);
                            if let Some(reason) = interrupted_send_stop(
                                self.shutdown.as_deref(),
                                None,
                                None,
                                watcher_already_stopped,
                            ) {
                                send_stop = Some(reason);
                            }
                        }
                    }
                })
            },
        );
        let stop = send_stop.or(stop);
        let text = match (call, stop) {
            (Err(e), Some(Stop::Estop)) => {
                return Err(verb_error(VerbError::Unavailable(format!(
                    "the robot's e-stop engaged, so {SERVICE_CALL} stopped without a response: {e}"
                ))))
            }
            (Err(_), Some(Stop::Shutdown)) => {
                return Err(verb_error(VerbError::Unavailable(format!(
                    "the host is shutting down, so {SERVICE_CALL} stopped without a response"
                ))))
            }
            (_, Some(Stop::LeaseLost)) => {
                return Err(CerudError::Lease(format!(
                    "stale_fencing_token: control lease was preempted or expired before \
                     {SERVICE_CALL} was sent"
                )))
            }
            (
                _,
                Some(Stop::LeaseHeld {
                    held_by,
                    role,
                    fencing_token,
                }),
            ) => {
                return Err(CerudError::Lease(format!(
                    "lease_held: control lease acquired by '{held_by}' (role {role}, \
                     fencing_token {fencing_token}) before {SERVICE_CALL} was sent"
                )))
            }
            (_, Some(Stop::LeaseRequired)) => {
                return Err(CerudError::Lease(format!(
                    "lease_required: control lease required before {SERVICE_CALL} was sent"
                )))
            }
            (call, _) => call.map_err(verb_error)?,
        };
        let response: Value = serde_json::from_str(&text)
            .map_err(|e| verb_error(VerbError::Encode(format!("the response is not JSON: {e}"))))?;
        bounded(json!({ "response": response, "response_text": text }))
    }
}

impl VerbHandler for ServiceCallVerb {
    fn name(&self) -> &'static str {
        SERVICE_CALL
    }

    fn is_mutating(&self) -> bool {
        true
    }

    fn execute(&self, args: &Value) -> CerudResult<Value> {
        self.execute_inner(None, args)
    }

    fn execute_with_caller(&self, caller: &CallerIdentity, args: &Value) -> CerudResult<Value> {
        self.execute_inner(Some(&caller.id), args)
    }
}

/// `topic-snapshot`: the newest frame of a local camera topic as a JPEG.
pub struct TopicSnapshotVerb;

impl VerbHandler for TopicSnapshotVerb {
    fn name(&self) -> &'static str {
        TOPIC_SNAPSHOT
    }

    fn is_mutating(&self) -> bool {
        false
    }

    fn execute(&self, args: &Value) -> CerudResult<Value> {
        let topic = str_arg(args, "topic")?;
        let timeout = seconds_arg(args, "timeout_s", DEFAULT_READ_TIMEOUT)?;
        let quality = match args.get("quality") {
            None | Some(Value::Null) => snapshot::DEFAULT_JPEG_QUALITY,
            Some(v) => v
                .as_u64()
                .filter(|q| (1..=100).contains(q))
                .map(|q| q as u8)
                .ok_or_else(|| usage("`quality` must be an integer from 1 to 100".to_string()))?,
        };
        servable(topic)?;
        let _remote_lease = remote_lease(topic)?;
        let walker =
            cerulion_msgio::checked_walker(cerulion_msgio::store_schemas(schemas_dir().as_deref()))
                .map_err(verb_error)?;
        let frame = newest_frame(topic, timeout)?;
        let (jpeg, width, height, encoding, stamp_ns) =
            snapshot::frame_to_jpeg(&walker, &frame, quality).map_err(verb_error)?;
        bounded(json!({
            "jpeg_base64": snapshot::base64_encode(&jpeg),
            "width": width,
            "height": height,
            "encoding": encoding,
            "stamp_ns": stamp_ns,
            "bytes": jpeg.len(),
        }))
    }
}

/// `topic-echo-once`: one message of a local topic, decoded to JSON.
pub struct TopicEchoOnceVerb;

impl VerbHandler for TopicEchoOnceVerb {
    fn name(&self) -> &'static str {
        TOPIC_ECHO_ONCE
    }

    fn is_mutating(&self) -> bool {
        false
    }

    fn execute(&self, args: &Value) -> CerudResult<Value> {
        let topic = str_arg(args, "topic")?;
        let timeout = seconds_arg(args, "timeout_s", DEFAULT_READ_TIMEOUT)?;
        servable(topic)?;
        let _remote_lease = remote_lease(topic)?;
        let walker =
            cerulion_msgio::checked_walker(cerulion_msgio::store_schemas(schemas_dir().as_deref()))
                .map_err(verb_error)?;
        let frame = newest_frame(topic, timeout)?;
        if frame.len() > MAX_ECHO_FRAME_BYTES {
            return Err(verb_error(VerbError::Encode(format!(
                "the frame is {} bytes; topic-echo-once decodes frames up to {MAX_ECHO_FRAME_BYTES} \
                 bytes",
                frame.len()
            ))));
        }
        echo_result(&walker, &frame)
    }
}

/// The `topic-echo-once` result for one whole frame.
fn echo_result(walker: &cerulion_core::codegen::FrameWalker, frame: &[u8]) -> CerudResult<Value> {
    let header = cerulion_core::wire::WireHeader::read_from_buf(frame)
        .ok_or_else(|| verb_error(VerbError::Encode("the frame has no header".to_string())))?;
    let type_name = walker
        .schema_name_for_hash(header.schema_hash)
        .ok_or_else(|| {
            verb_error(VerbError::Encode(format!(
                "no type on this robot has the frame's schema hash 0x{:016x}",
                header.schema_hash
            )))
        })?
        .to_string();
    let message = frame_to_json(walker, frame).map_err(verb_error)?;
    let message: Value = serde_json::from_str(&message)
        .map_err(|e| verb_error(VerbError::Encode(format!("the message is not JSON: {e}"))))?;
    bounded(json!({
        "type": type_name,
        "stamp_ns": header.timestamp_ns,
        "sequence": header.sequence,
        "message": message,
    }))
}

/// The newest frame of the local topic within `timeout`.
fn newest_frame(topic: &str, timeout: Duration) -> CerudResult<Vec<u8>> {
    let manager = cerulion_core::TransportManager::get_or_init()
        .map_err(|error| verb_error(VerbError::Unavailable(error.to_string())))?;
    let _local_source = manager
        .acquire_local_topic_lease(topic)
        .map_err(|error| verb_error(VerbError::Unavailable(error.to_string())))?;
    let running = running();
    let deadline = Instant::now() + timeout;
    let (_transport, subscriber) =
        snapshot::open_local_topic(topic, deadline, &running).map_err(verb_error)?;
    snapshot::take_newest_frame(&subscriber, deadline, &running)
        .map_err(verb_error)?
        .ok_or_else(|| {
            verb_error(VerbError::Unavailable(format!(
                "no frame on '{}' within {} s",
                topic.escape_debug(),
                timeout.as_secs_f64()
            )))
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerud::lease::ControlLease;
    use std::sync::atomic::Ordering;
    use std::sync::{mpsc, Mutex};

    fn lease() -> EstopLease {
        EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))))
    }

    #[test]
    #[serial_test::serial]
    fn publish_and_call_are_refused_under_an_engaged_estop_and_reserved_topics_always() {
        let l = lease();
        l.lock().unwrap().engage_estop("test");
        let err = TopicPublishVerb::new(l.clone())
            .execute(&json!({"topic": "/x", "type": "std_msgs/String"}))
            .unwrap_err();
        assert_eq!(class_of(err), "unavailable");
        let err = ServiceCallVerb::new(l)
            .execute(&json!({"service": "/s", "type": "std_srvs/srv/Trigger"}))
            .unwrap_err();
        assert_eq!(class_of(err), "unavailable");
        for topic in ["/__cerulion/gateway_topics", "__cerulion/x", "/__cerulion"] {
            let err = TopicPublishVerb::new(lease())
                .execute(&json!({"topic": topic, "type": "std_msgs/String"}))
                .unwrap_err();
            assert!(
                matches!(err, CerudError::Verb(ref message) if message == &format!(
                    "usage: '{topic}' is in Cerulion's reserved control-plane namespace"
                )),
                "{topic}: {err}"
            );
        }
    }

    #[test]
    fn an_engaged_estop_is_the_answer_before_any_argument_is_read() {
        let l = lease();
        l.lock().unwrap().engage_estop("test");
        let publish = TopicPublishVerb::new(l.clone());
        let call = ServiceCallVerb::new(l);
        for (verb, args, refused) in [
            (&publish as &dyn VerbHandler, json!({}), TOPIC_PUBLISH),
            (&publish, json!({"topic": "/x", "times": 0}), TOPIC_PUBLISH),
            (
                &publish,
                json!({"topic": "/__cerulion/x", "type": "std_msgs/String"}),
                TOPIC_PUBLISH,
            ),
            (&call, json!({}), SERVICE_CALL),
            (
                &call,
                json!({"service": "/", "type": "a/srv/B"}),
                SERVICE_CALL,
            ),
        ] {
            let err = verb.execute(&args).unwrap_err();
            assert!(
                matches!(err, CerudError::Verb(ref message) if message == &format!(
                    "unavailable: the robot's e-stop is engaged, so {refused} is refused"
                )),
                "{} {args}: {err}",
                verb.name()
            );
        }
    }

    fn class_of(e: CerudError) -> String {
        match e {
            CerudError::Verb(m) => m.split(':').next().unwrap_or("").to_string(),
            other => panic!("not a verb error: {other:?}"),
        }
    }

    #[test]
    fn the_mutating_verbs_are_publish_and_call() {
        assert!(TopicPublishVerb::new(lease()).is_mutating());
        assert!(ServiceCallVerb::new(lease()).is_mutating());
        assert!(!TopicSnapshotVerb.is_mutating());
        assert!(!TopicEchoOnceVerb.is_mutating());
        let names = [
            TopicPublishVerb::new(lease()).name(),
            ServiceCallVerb::new(lease()).name(),
            TopicSnapshotVerb.name(),
            TopicEchoOnceVerb.name(),
        ];
        assert_eq!(
            names,
            [
                "topic-publish",
                "service-call",
                "topic-snapshot",
                "topic-echo-once"
            ]
        );
    }

    /// Every case is malformed, so each is answered before any marker opens:
    /// the answer cannot depend on another test's markers on the same topic.
    #[test]
    fn missing_and_malformed_arguments_are_usage_errors() {
        let publish = TopicPublishVerb::new(lease());
        let call = ServiceCallVerb::new(lease());
        for (verb, args) in [
            (&publish as &dyn VerbHandler, json!({})),
            (
                &publish,
                json!({"topic": "/x", "type": "std_msgs/String", "times": 0}),
            ),
            (
                &publish,
                json!({"topic": "/x", "type": "std_msgs/String", "times": 100, "rate_hz": 1}),
            ),
            (
                &publish,
                json!({"topic": "/x", "type": "std_msgs/String", "message": 5}),
            ),
            (
                &publish,
                json!({"topic": "/x", "type": "std_msgs/String", "times": 2, "rate_hz": 1e10}),
            ),
            (
                &publish,
                json!({"topic": "/x", "type": "std_msgs/String", "times": u64::MAX,
                       "rate_hz": 1e9}),
            ),
            (
                &publish,
                json!({"topic": "/x", "type": "std_msgs/String",
                       "message": "x".repeat(MAX_MESSAGE_TEXT_BYTES + 1)}),
            ),
            (
                &call,
                json!({"service": "/s", "type": "std_srvs/srv/Trigger",
                       "request": "x".repeat(MAX_MESSAGE_TEXT_BYTES + 1)}),
            ),
            (&publish, json!({"topic": "/x", "type": "nope_msgs/Nope"})),
            (&call, json!({"service": "/s"})),
            (
                &call,
                json!({"service": "/", "type": "std_srvs/srv/Trigger"}),
            ),
            (
                &call,
                json!({"service": "/s", "type": "a/srv/B", "timeout_s": -1}),
            ),
            (&TopicSnapshotVerb, json!({"topic": "/c", "quality": 0})),
            (&TopicEchoOnceVerb, json!({"timeout_s": 1})),
        ] {
            let err = verb.execute(&args).unwrap_err();
            assert_eq!(class_of(err), "usage", "{} {args}", verb.name());
        }
    }

    #[test]
    fn the_watcher_clears_the_flag_at_the_deadline_and_at_an_estop() {
        let hold = |running: &AtomicBool| {
            let start = Instant::now();
            while running.load(std::sync::atomic::Ordering::Relaxed)
                && start.elapsed() < Duration::from_secs(5)
            {
                std::thread::sleep(Duration::from_millis(5));
            }
            start.elapsed()
        };
        let deadline = Instant::now() + Duration::from_millis(50);
        let (held, stop) = watched(&lease(), TOPIC_PUBLISH, Some(deadline), hold);
        assert_eq!(stop, Some(Stop::Deadline));
        assert!(held < Duration::from_secs(4), "held {held:?}");
        let engaged = lease();
        let (held, stop) = watched(&engaged, TOPIC_PUBLISH, None, |running| {
            engaged.lock().unwrap().engage_estop("test");
            hold(running)
        });
        assert_eq!(stop, Some(Stop::Estop));
        assert!(held < Duration::from_secs(4), "held {held:?}");
        // Engaged before the call: the operation starts with the flag
        // already cleared.
        let (set_at_start, stop) = watched(&engaged, TOPIC_PUBLISH, None, |running| {
            running.load(std::sync::atomic::Ordering::Relaxed)
        });
        assert!(!set_at_start);
        assert_eq!(stop, Some(Stop::Estop));
        let (_, stop) = watched(&lease(), TOPIC_PUBLISH, None, |_| ());
        assert_eq!(stop, None);
    }

    #[test]
    fn a_deadline_stop_does_not_wait_for_the_lease_lock() {
        // The operation holds the lease's lock until the flag clears or 5 s
        // pass, as a send that does not return would.
        let l = lease();
        let deadline = Instant::now() + Duration::from_millis(50);
        let (held, stop) = watched(&l, TOPIC_PUBLISH, Some(deadline), |running| {
            let _lock = l.lock().unwrap();
            let start = Instant::now();
            while running.load(std::sync::atomic::Ordering::Relaxed)
                && start.elapsed() < Duration::from_secs(5)
            {
                std::thread::sleep(Duration::from_millis(5));
            }
            start.elapsed()
        });
        assert_eq!(stop, Some(Stop::Deadline));
        assert!(
            held < Duration::from_secs(4),
            "the watcher waited for the lease's lock before reading the deadline: held {held:?}"
        );
    }

    #[test]
    fn the_send_runs_under_the_lease_lock_and_not_under_an_engaged_latch() {
        let l = lease();
        let mut lock_held_during_send = None;
        let ran = send_unless_estop(&l, &mut || {
            lock_held_during_send = Some(matches!(
                l.try_lock(),
                Err(std::sync::TryLockError::WouldBlock)
            ));
        });
        assert!(ran);
        assert_eq!(
            lock_held_during_send,
            Some(true),
            "the send ran with the lease's lock released"
        );
        l.lock().unwrap().engage_estop("test");
        let mut sent = false;
        assert!(!send_unless_estop(&l, &mut || sent = true));
        assert!(!sent);
    }

    #[test]
    fn unleased_send_is_blocked_immediately_when_another_desk_acquires_lease() {
        let mono = crate::clock::MonotonicClock::fixed(1_000_000_000);
        let l = lease().with_monotonic_clock(mono.clone());

        // Desk A starts unleased (admitted_token = None): first send succeeds.
        let mut count = 0u32;
        assert_eq!(
            send_unless_blocked(&l, Some("desk-a"), None, &mut || count += 1),
            SendGateOutcome::Sent
        );
        assert_eq!(count, 1);

        // Desk B acquires exclusive control lease mid-stream.
        l.lock()
            .unwrap()
            .acquire("desk-b", cerud::lease::LeaseRole::Operator, mono.now_ns());

        // Desk A's next send is immediately blocked with LeaseHeld naming desk-b.
        assert_eq!(
            send_unless_blocked(&l, Some("desk-a"), None, &mut || count += 1),
            SendGateOutcome::LeaseHeld {
                held_by: "desk-b".to_string(),
                role: "operator",
                fencing_token: 1,
            }
        );
        assert_eq!(count, 1, "blocked send must not execute");

        // Desk B itself may still send.
        assert_eq!(
            send_unless_blocked(&l, Some("desk-b"), None, &mut || count += 1),
            SendGateOutcome::Sent
        );
        assert_eq!(count, 2);

        // Release and enable strict require_lease: unleased send gets LeaseRequired.
        l.lock().unwrap().release("desk-b").unwrap();
        let strict = l.with_require_lease(true);
        assert_eq!(
            send_unless_blocked(&strict, Some("desk-a"), None, &mut || count += 1),
            SendGateOutcome::LeaseRequired
        );
        assert_eq!(count, 2);
    }

    /// Sends back to back through [`send_unless_estop`] on another thread,
    /// each send busy for 20 us under the lease's lock, runs `engage` once
    /// the sends have started, and returns how many sends started while an
    /// engage was counted. The sender stops when the gate refuses, at the
    /// second such send, or after 2 s.
    fn sends_while_an_engage_waits(l: &EstopLease, engage: impl FnOnce()) -> u32 {
        let sending = Arc::new(AtomicBool::new(false));
        let sender = {
            let (l, sending) = (l.clone(), sending.clone());
            std::thread::spawn(move || {
                let start = Instant::now();
                let mut during = 0u32;
                while during < 2 && start.elapsed() < Duration::from_secs(2) {
                    let ran = send_unless_estop(&l, &mut || {
                        if l.engage_pending() {
                            during += 1;
                        }
                        sending.store(true, Ordering::SeqCst);
                        let until = Instant::now() + Duration::from_micros(20);
                        while Instant::now() < until {
                            std::hint::spin_loop();
                        }
                    });
                    if !ran {
                        break;
                    }
                }
                during
            })
        };
        while !sending.load(Ordering::SeqCst) {
            std::thread::yield_now();
        }
        engage();
        sender.join().unwrap()
    }

    /// A capture ask that asks for nothing.
    struct NoCapture;

    impl crate::flashback::EstopCaptureAsk for NoCapture {
        fn ask(&self, _by: &str) {}
    }

    #[test]
    fn an_engage_waits_for_at_most_the_send_holding_the_lease_lock() {
        // The lease is a std Mutex, which lets a sender that unlocks and
        // locks again at once take it ahead of the waiting engage; a count
        // the gate did not read would let sends run while the engage waits.
        for trial in 0..20 {
            let l = lease();
            let during = sends_while_an_engage_waits(&l, || {
                l.engage("test");
            });
            assert!(
                during <= 1,
                "trial {trial}: {during} sends started while the engage waited for the lock"
            );
            assert!(!matches!(l.lock().unwrap().estop(), EstopState::Clear));
        }
        for trial in 0..20 {
            let l = lease();
            let verb = crate::pairing_verbs::EngageEstopVerb::with_capture_ask(
                l.clone(),
                Arc::new(NoCapture),
            );
            let during = sends_while_an_engage_waits(&l, || {
                verb.execute_with_caller(
                    &cerud::transport::CallerIdentity::verified("test"),
                    &json!({}),
                )
                .unwrap();
            });
            assert!(
                during <= 1,
                "trial {trial}: {during} sends started while engage-estop waited for the lock"
            );
            assert!(!matches!(l.lock().unwrap().estop(), EstopState::Clear));
        }
    }

    /// Holds `l`'s lock, starts `engage` on another thread, and returns
    /// whether the engage read as counted within 2 s, with `check` run while
    /// it is counted and the lock is held. The lock is then released and the
    /// engage joined.
    fn while_an_engage_waits(
        l: &EstopLease,
        engage: impl FnOnce() + Send + 'static,
        check: impl FnOnce(),
    ) -> bool {
        let held = l.lock().unwrap();
        let engager = std::thread::spawn(engage);
        let until = Instant::now() + Duration::from_secs(2);
        while !l.engage_pending() && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(1));
        }
        let counted = l.engage_pending();
        if counted {
            check();
        }
        drop(held);
        engager.join().unwrap();
        counted
    }

    #[test]
    fn an_engage_is_counted_while_it_waits_for_the_lease_lock_and_after_it_is_not() {
        let l = lease();
        let engaging = l.clone();
        assert!(
            while_an_engage_waits(
                &l,
                move || {
                    let _ = engaging.engage("test");
                },
                || ()
            ),
            "EstopLease::engage did not count itself in while it waited for the lock"
        );
        assert!(!l.engage_pending(), "the engage was not counted out");
        assert!(!matches!(l.lock().unwrap().estop(), EstopState::Clear));

        let l = lease();
        let verb =
            crate::pairing_verbs::EngageEstopVerb::with_capture_ask(l.clone(), Arc::new(NoCapture));
        let engage = move || {
            verb.execute_with_caller(
                &cerud::transport::CallerIdentity::verified("test"),
                &json!({}),
            )
            .unwrap();
        };
        assert!(
            while_an_engage_waits(&l, engage, || ()),
            "engage-estop did not count itself in while it waited for the lock"
        );
        assert!(!l.engage_pending(), "engage-estop was not counted out");
        assert!(!matches!(l.lock().unwrap().estop(), EstopState::Clear));
    }

    #[test]
    fn a_counted_engage_reads_as_engaged_without_the_lease_lock() {
        let l = lease();
        let engaging = l.clone();
        let (tx, rx) = mpsc::channel();
        let refusing = l.clone();
        let counted = while_an_engage_waits(
            &l,
            move || {
                let _ = engaging.engage("test");
            },
            || {
                assert!(
                    estop_reads_engaged(&l),
                    "the watcher's read missed the counted engage"
                );
                std::thread::spawn(move || {
                    let _ = tx.send(refuse_under_estop(&refusing, TOPIC_PUBLISH).is_err());
                });
                assert_eq!(
                    rx.recv_timeout(Duration::from_secs(2)),
                    Ok(true),
                    "the refusal waited for the lease's lock instead of reading the counted engage"
                );
            },
        );
        assert!(counted);
    }

    #[test]
    #[serial_test::serial]
    fn a_bad_message_value_is_an_encode_error_before_any_frame_is_sent() {
        let err = TopicPublishVerb::new(lease())
            .execute(
                &json!({"topic": "/c1_act/bad", "type": "std_msgs/msg/UInt8",
                             "message": {"data": 256}}),
            )
            .unwrap_err();
        assert_eq!(class_of(err), "encode");
    }

    #[test]
    fn an_echo_result_names_the_type_and_carries_the_message() {
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let mut frame =
            cerulion_msgio::text::message_frame(&walker, "std_msgs/String", "data: hi", 9).unwrap();
        let mut header = cerulion_core::wire::WireHeader::read_from_buf(&frame).unwrap();
        header.sequence = 4;
        header.write_to_buf(&mut frame);
        assert_eq!(
            echo_result(&walker, &frame).unwrap(),
            json!({"type": "std_msgs/String", "stamp_ns": 9, "sequence": 4,
                   "message": {"data": "hi"}})
        );
    }

    #[test]
    fn watched_with_shutdown_aborts_immediately_when_shutdown_flag_fires() {
        let l = lease();
        let shutdown = Arc::new(ShutdownFlag::new());
        let trigger = Arc::clone(&shutdown);
        let (_, stop) = watched_with_shutdown(
            &l,
            TOPIC_PUBLISH,
            Some(Instant::now() + Duration::from_secs(5)),
            Some(&shutdown),
            |running| {
                trigger.request();
                let until = Instant::now() + Duration::from_secs(2);
                while running.load(std::sync::atomic::Ordering::Relaxed) && Instant::now() < until {
                    std::thread::sleep(Duration::from_millis(5));
                }
            },
        );
        assert_eq!(stop, Some(Stop::Shutdown));
    }

    #[test]
    fn embedded_teleop_single_shot_rejects_server_side_repeats() {
        let allowed = BTreeSet::from(["/teleop/cmd_requested".to_string()]);
        let verb = TopicPublishVerb::new(lease())
            .with_allowed_topics(allowed)
            .with_single_shot_only();

        for (times, rate_hz) in [(2u64, 5.0f64), (450, 5.0)] {
            let err = verb
                .execute(&json!({
                    "topic": "/teleop/cmd_requested",
                    "type": "std_msgs/msg/String",
                    "message": {"data": "{\"x\":0.2,\"y\":0.0,\"seq\":1}"},
                    "times": times,
                    "rate_hz": rate_hz,
                    "wait_subscribers_s": 0.0
                }))
                .expect_err("embedded teleop must refuse server-side repeats (times > 1)");
            let msg = err.to_string();
            assert_eq!(class_of(err), "usage");
            assert!(
                msg.contains("single-shot"),
                "expected single-shot refusal message, got: {msg}"
            );
        }
    }

    #[test]
    #[serial_test::serial]
    fn default_topic_publish_path_aborts_immediately_on_shutdown() {
        let l = lease();
        let shutdown = Arc::new(ShutdownFlag::new());
        let trigger = Arc::clone(&shutdown);
        let verb = TopicPublishVerb::new(l).with_shutdown_flag(shutdown);
        let topic = format!("/c1_act/default_shutdown_{}", std::process::id());
        // Opening the transport and the topic can take seconds on a busy machine,
        // and is not the wait this test is about. Shut down once the topic is open,
        // and measure from there.
        let trigger_thread = std::thread::spawn({
            let topic = topic.clone();
            move || {
                let manager = TransportManager::get_or_init().unwrap();
                let until = Instant::now() + Duration::from_secs(30);
                while !manager.list_topics().unwrap().contains(&topic) {
                    assert!(Instant::now() < until, "the publish never opened {topic}");
                    std::thread::sleep(Duration::from_millis(5));
                }
                let shut_down = Instant::now();
                trigger.request();
                shut_down
            }
        });
        let err = verb
            .execute(&json!({
                "topic": topic,
                "type": "std_msgs/msg/String",
                "message": {"data": "hello"},
                "wait_subscribers_s": 60.0
            }))
            .expect_err("default publish path must abort when shutdown flag fires");
        let returned = Instant::now();
        let elapsed = returned.duration_since(trigger_thread.join().unwrap());
        assert!(
            elapsed < Duration::from_secs(2),
            "default publish path waited {elapsed:?} instead of aborting on shutdown"
        );
        let msg = err.to_string();
        assert!(
            msg.contains("shutting down"),
            "expected shutdown error, got: {msg}"
        );
    }

    #[test]
    fn publish_on_manager_honors_wait_subscribers_for_late_subscriber() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_wait_sub_{}", std::process::id());
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let running = AtomicBool::new(true);

        let injectors = Arc::new(SharedInjectorCache::default());
        let (published, published_rx) = mpsc::channel();
        let join = late_subscriber(
            Arc::clone(&manager),
            topic.clone(),
            {
                let injectors = Arc::clone(&injectors);
                let topic = topic.clone();
                move || wait_for_cached_injector(&injectors, &topic)
            },
            published_rx,
        );
        let result = publish_on_manager(
            &manager,
            &injectors,
            &topic,
            r#"{"data":"hello"}"#,
            1,
            Duration::ZERO,
            // The wait ends when the subscriber attaches, so only a busy machine
            // uses more than a moment of it.
            Duration::from_secs(30),
            &walker,
            "std_msgs/String",
            None,
            &running,
            |send| send(),
        );
        published.send(()).unwrap();
        let (_, delivered) = join.join().unwrap();
        let report = result.expect("publish_on_manager succeeds");
        assert_eq!(report.frames, 1);
        assert_eq!(report.subscribers, 1);
        assert_eq!(delivered.len(), 1, "the late subscriber received the frame");
    }

    #[test]
    fn overlapping_embedded_publishes_share_one_publisher_slot() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_overlap_slot_{}", std::process::id());
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let probe = message_frame(&walker, "std_msgs/String", r#"{"data":"probe"}"#, 0).unwrap();
        let schema_hash = WireHeader::read_from_buf(&probe).unwrap().schema_hash;

        // Occupy 1 of the 2 default publisher slots with an external publisher
        // (mirroring an Android app that holds a publisher on /teleop/cmd_requested).
        let _external_pub = manager
            .create_ingress_injector_with(
                &topic,
                schema_hash,
                MaxSliceLen::try_new(4096).unwrap(),
                FullQueueSend::Discard,
            )
            .expect("external publisher occupies slot 1");
        let sub = manager
            .create_subscriber(&topic)
            .expect("subscriber attaches");

        let allowed = BTreeSet::from([topic.clone()]);
        let verb = Arc::new(
            TopicPublishVerb::new(lease())
                .with_allowed_topics(allowed)
                .with_single_shot_only()
                .with_single_shot_max_age(UNHURRIED_WINDOW)
                .with_transport(Arc::clone(&manager)),
        );

        let barrier = Arc::new(std::sync::Barrier::new(8));
        let mut handles = Vec::with_capacity(8);
        for i in 0..8usize {
            let verb = Arc::clone(&verb);
            let topic = topic.clone();
            let barrier = Arc::clone(&barrier);
            handles.push(std::thread::spawn(move || {
                barrier.wait();
                let payload = if i == 7 {
                    r#"{"x":0.0,"y":0.0,"seq":8}"#
                } else {
                    r#"{"x":0.2,"y":0.0,"seq":1}"#
                };
                verb.execute(&json!({
                    "topic": topic,
                    "type": "std_msgs/msg/String",
                    "message": {"data": payload},
                    "wait_subscribers_s": 0.0
                }))
            }));
        }

        for (i, handle) in handles.into_iter().enumerate() {
            let res = handle
                .join()
                .expect("worker thread did not panic")
                .unwrap_or_else(|e| panic!("overlapping publish {i} failed: {e}"));
            assert_eq!(res["frames"], 1);
        }

        let mut received = 0usize;
        sub.try_receive(|_| received += 1).unwrap();
        assert_eq!(
            received, 8,
            "subscriber must receive all 8 overlapping publishes"
        );
    }

    #[test]
    fn wrong_type_publish_does_not_block_later_teleop_commands_on_same_topic() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_wrong_type_slot_{}", std::process::id());
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let probe = message_frame(&walker, "std_msgs/String", r#"{"data":"probe"}"#, 0).unwrap();
        let string_schema_hash = WireHeader::read_from_buf(&probe).unwrap().schema_hash;

        // Occupy 1 of the 2 default publisher slots with an external publisher.
        let _external_pub = manager
            .create_ingress_injector_with(
                &topic,
                string_schema_hash,
                MaxSliceLen::try_new(4096).unwrap(),
                FullQueueSend::Discard,
            )
            .expect("external publisher occupies slot 1");
        let sub = manager
            .create_subscriber(&topic)
            .expect("subscriber attaches");

        let allowed = BTreeSet::from([topic.clone()]);
        let verb = TopicPublishVerb::new(lease())
            .with_allowed_topics(allowed)
            .with_single_shot_only()
            .with_single_shot_max_age(UNHURRIED_WINDOW)
            .with_transport(Arc::clone(&manager));

        // Publish a wrong message type (std_msgs/Bool) first and prove it
        // populates the topic cache before the valid std_msgs/String publish
        // replaces it.
        let wrong = verb.execute(&json!({
            "topic": topic,
            "type": "std_msgs/msg/Bool",
            "message": {"data": true},
            "wait_subscribers_s": 0.0
        }));
        assert!(
            wrong.is_ok(),
            "initial std_msgs/Bool publish should populate the topic cache: {wrong:?}"
        );

        // A valid std_msgs/String stop command immediately afterward must drop
        // any incompatible cached injector and succeed without slot exhaustion.
        let ok = verb
            .execute(&json!({
                "topic": topic,
                "type": "std_msgs/msg/String",
                "message": {"data": "{\"x\":0.0,\"y\":0.0,\"seq\":1}"},
                "wait_subscribers_s": 0.0
            }))
            .expect("valid std_msgs/String command must succeed after wrong-type publish");
        assert_eq!(ok["frames"], 1);

        let mut string_frames = 0usize;
        sub.try_receive(|msg| {
            if msg.header().schema_hash == string_schema_hash {
                string_frames += 1;
            }
        })
        .unwrap();
        assert_eq!(
            string_frames, 1,
            "subscriber must receive the valid std_msgs/String command"
        );
    }

    #[test]
    fn deterministic_slot_replacement_during_subscriber_wait_rechecks_schema_under_send_lock() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_wait_swap_{}", std::process::id());
        let cache = Arc::new(SharedInjectorCache::default());
        let running = Arc::new(AtomicBool::new(true));

        let mgr_a = Arc::clone(&manager);
        let cache_a = Arc::clone(&cache);
        let topic_a = topic.clone();
        let running_a = Arc::clone(&running);
        let string_thread = std::thread::spawn(move || {
            let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
            publish_on_manager(
                &mgr_a,
                &cache_a,
                &topic_a,
                r#"{"data":"{\"x\":0.0,\"y\":0.0,\"seq\":99}"}"#,
                1,
                Duration::ZERO,
                Duration::from_secs(3),
                &walker,
                "std_msgs/String",
                None,
                &running_a,
                |send| send(),
            )
        });

        // Wait until the String publish has populated the topic slot and
        // entered the subscriber wait.
        let wait_populated = Instant::now() + Duration::from_secs(2);
        while Instant::now() < wait_populated {
            let populated = {
                let map = cache.lock().unwrap();
                map.get(&topic)
                    .is_some_and(|slot| slot.lock().unwrap().is_some())
            };
            if populated {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }

        // Replace the cached slot with a std_msgs/Bool injector while the
        // String publish is still waiting for a subscriber.
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let bool_report = publish_on_manager(
            &manager,
            &cache,
            &topic,
            r#"{"data":true}"#,
            1,
            Duration::ZERO,
            Duration::ZERO,
            &walker,
            "std_msgs/Bool",
            None,
            &running,
            |send| send(),
        )
        .expect("std_msgs/Bool publish replaces the cached slot");
        assert_eq!(bool_report.frames, 1);

        // Attach a subscriber so the String publish exits its subscriber wait
        // and proceeds into the send critical section.
        let _sub = manager
            .create_subscriber(&topic)
            .expect("subscriber attaches");

        let string_report = string_thread
            .join()
            .expect("String publish thread did not panic")
            .expect("String publish must recheck schema under send lock and succeed");
        assert_eq!(string_report.frames, 1);
    }

    #[test]
    fn overlapping_mixed_type_publishes_do_not_reject_valid_stop_requests() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_mixed_race_{}", std::process::id());
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let probe = message_frame(&walker, "std_msgs/String", r#"{"data":"probe"}"#, 0).unwrap();
        let string_schema_hash = WireHeader::read_from_buf(&probe).unwrap().schema_hash;

        // Occupy 1 of the 2 default publisher slots with an external publisher.
        let _external_pub = manager
            .create_ingress_injector_with(
                &topic,
                string_schema_hash,
                MaxSliceLen::try_new(4096).unwrap(),
                FullQueueSend::Discard,
            )
            .expect("external publisher occupies slot 1");
        let _sub = manager
            .create_subscriber(&topic)
            .expect("subscriber attaches");

        let allowed = BTreeSet::from([topic.clone()]);
        let verb = Arc::new(
            TopicPublishVerb::new(lease())
                .with_allowed_topics(allowed)
                .with_single_shot_only()
                .with_single_shot_max_age(UNHURRIED_WINDOW)
                .with_transport(Arc::clone(&manager)),
        );

        const THREADS: usize = 8;
        const ROUNDS: usize = 5;
        for round in 0..ROUNDS {
            let barrier = Arc::new(std::sync::Barrier::new(THREADS));
            let mut handles = Vec::with_capacity(THREADS);
            for i in 0..THREADS {
                let verb = Arc::clone(&verb);
                let topic = topic.clone();
                let barrier = Arc::clone(&barrier);
                let is_stop = i % 2 == 0;
                handles.push(std::thread::spawn(move || {
                    barrier.wait();
                    let args = if is_stop {
                        json!({
                            "topic": topic,
                            "type": "std_msgs/msg/String",
                            "message": {"data": "{\"x\":0.0,\"y\":0.0,\"seq\":1}"},
                            "wait_subscribers_s": 0.0
                        })
                    } else {
                        json!({
                            "topic": topic,
                            "type": "std_msgs/msg/Bool",
                            "message": {"data": true},
                            "wait_subscribers_s": 0.0
                        })
                    };
                    (is_stop, verb.execute(&args))
                }));
            }
            for (i, handle) in handles.into_iter().enumerate() {
                let (is_stop, res) = handle.join().expect("worker thread did not panic");
                if is_stop {
                    let ok = res.unwrap_or_else(|e| {
                        panic!("round {round} worker {i} valid std_msgs/String stop failed: {e}")
                    });
                    assert_eq!(ok["frames"], 1);
                }
            }
        }
    }

    #[test]
    fn engage_estop_is_not_delayed_by_a_busy_injector_slot() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_estop_busy_slot_{}", std::process::id());
        let cache = Arc::new(SharedInjectorCache::default());
        let l = lease();
        let running = Arc::new(AtomicBool::new(true));
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();

        // Pre-populate the topic slot with a matching std_msgs/String injector.
        let init_report = publish_on_manager(
            &manager,
            &cache,
            &topic,
            r#"{"data":"init"}"#,
            1,
            Duration::ZERO,
            Duration::ZERO,
            &walker,
            "std_msgs/String",
            None,
            &running,
            |send| send(),
        )
        .expect("pre-populate topic slot");
        assert_eq!(init_report.frames, 1);

        let (entered_tx, entered_rx) = mpsc::channel();
        let (ready_tx, ready_rx) = mpsc::channel();
        let mgr_pub = Arc::clone(&manager);
        let cache_pub = Arc::clone(&cache);
        let topic_pub = topic.clone();
        let lease_pub = l.clone();
        let running_pub = Arc::clone(&running);
        let pub_thread = std::thread::spawn(move || {
            let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
            let mut synced = false;
            publish_on_manager(
                &mgr_pub,
                &cache_pub,
                &topic_pub,
                r#"{"data":"{\"x\":0.2,\"y\":0.0,\"seq\":2}"}"#,
                1,
                Duration::ZERO,
                Duration::ZERO,
                &walker,
                "std_msgs/String",
                None,
                &running_pub,
                |send| {
                    if !synced {
                        synced = true;
                        let _ = entered_tx.send(());
                        let _ = ready_rx.recv();
                    }
                    let _ = send_unless_blocked(&lease_pub, None, None, send);
                },
            )
        });

        // Wait until the publisher passed pre-send preparation and is about to
        // enter `send_gate`, then hold `slot_lock` from the test thread.
        entered_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("publisher reached send_gate");
        let slot = injector_slot_for(&cache, &topic);
        let slot_guard = slot.lock().unwrap();
        ready_tx.send(()).unwrap();
        std::thread::sleep(Duration::from_millis(80));

        // Measure `l.engage("test")` on a helper thread with a bounded timeout
        // so a blocking regression fails quickly rather than deadlocking the test.
        let lease_estop = l.clone();
        let (estop_tx, estop_rx) = mpsc::channel();
        let estop_thread = std::thread::spawn(move || {
            let started = Instant::now();
            let _ = lease_estop.engage("test");
            let _ = estop_tx.send(started.elapsed());
        });

        let estop_outcome = estop_rx.recv_timeout(Duration::from_millis(300));

        // Always release `slot_lock` and stop the publisher so threads exit cleanly
        // even if the assertion below fails.
        running.store(false, std::sync::atomic::Ordering::SeqCst);
        drop(slot_guard);
        let _ = estop_thread.join();
        let _ = pub_thread.join();

        let elapsed = estop_outcome.expect(
            "engage-estop blocked for >300 ms while injector slot_lock was busy (stop lock held across slot wait)",
        );
        assert!(
            elapsed < Duration::from_millis(300),
            "engage-estop took {elapsed:?}, expected <300 ms"
        );
        assert!(
            !matches!(l.lock().unwrap().estop(), EstopState::Clear),
            "e-stop latch must be engaged"
        );
    }

    /// A single-shot window no loaded run outlasts, for tests whose subject is
    /// not the window itself.
    const UNHURRIED_WINDOW: Duration = Duration::from_secs(60);

    /// A subscriber wait no loaded run outlasts, inside [`MAX_PUBLISH_SPAN`].
    const UNHURRIED_WAIT_S: f64 = 30.0;

    #[test]
    fn a_single_shot_request_is_in_time_up_to_its_window_like_the_safety_gate() {
        // Hand-written vectors: the gate keeps a command whose age is at most
        // 300 ms and drops one older than that.
        for (stamp_ns, now_ns, max_age, expected) in [
            (
                5_000_000_000u64,
                5_000_000_000u64,
                SINGLE_SHOT_MAX_AGE,
                None,
            ),
            (5_000_000_000, 5_299_999_999, SINGLE_SHOT_MAX_AGE, None),
            (5_000_000_000, 5_300_000_000, SINGLE_SHOT_MAX_AGE, None),
            (
                5_000_000_000,
                5_300_000_001,
                SINGLE_SHOT_MAX_AGE,
                Some(Duration::from_nanos(300_000_001)),
            ),
            (
                5_000_000_000,
                7_000_000_000,
                SINGLE_SHOT_MAX_AGE,
                Some(Duration::from_secs(2)),
            ),
            // A reading behind the stamp is age zero, never an underflowed
            // huge age.
            (5_000_000_000, 4_999_999_999, SINGLE_SHOT_MAX_AGE, None),
            (
                0,
                u64::MAX,
                SINGLE_SHOT_MAX_AGE,
                Some(Duration::from_nanos(u64::MAX)),
            ),
            // The window a test may set is the one judged.
            (5_000_000_000, 7_000_000_000, Duration::from_secs(2), None),
            (
                5_000_000_000,
                7_000_000_001,
                Duration::from_secs(2),
                Some(Duration::from_nanos(2_000_000_001)),
            ),
        ] {
            assert_eq!(
                Admission { stamp_ns, max_age }.expired(now_ns),
                expected,
                "stamp {stamp_ns} now {now_ns} window {max_age:?}"
            );
        }
    }

    /// Wait until the publish path has cached its injector for `topic`, which
    /// it does after the request's admission and before its subscriber wait.
    fn wait_for_cached_injector(cache: &SharedInjectorCache, topic: &str) {
        let until = Instant::now() + Duration::from_secs(30);
        loop {
            let cached = cache
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .get(topic)
                .is_some_and(|slot| slot.lock().unwrap_or_else(|e| e.into_inner()).is_some());
            if cached {
                return;
            }
            assert!(
                Instant::now() < until,
                "the publish never cached an injector for {topic}"
            );
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// A subscriber on `topic` that attaches once `attach_when` returns, then
    /// reads its queue once `published` says the publish call has returned (a
    /// frame sent is in the queue by then). Returns the manager clock read
    /// just before it began to attach (no frame can reach it, and no
    /// publisher can count it, before then) and every frame's wire stamp.
    fn late_subscriber(
        manager: Arc<TransportManager>,
        topic: String,
        attach_when: impl FnOnce() + Send + 'static,
        published: mpsc::Receiver<()>,
    ) -> std::thread::JoinHandle<(u64, Vec<u64>)> {
        std::thread::spawn(move || {
            attach_when();
            let attaching_ns = manager.clock().now_ns();
            let sub = manager
                .create_subscriber(&topic)
                .expect("late subscriber attaches");
            published
                .recv_timeout(Duration::from_secs(60))
                .expect("the publish call returns");
            let mut stamps = Vec::new();
            sub.try_receive(|msg| stamps.push(msg.header().timestamp_ns))
                .unwrap();
            (attaching_ns, stamps)
        })
    }

    fn single_shot_verb(topic: &str) -> TopicPublishVerb {
        TopicPublishVerb::new(lease())
            .with_allowed_topics(BTreeSet::from([topic.to_string()]))
            .with_single_shot_only()
    }

    fn movement_request(topic: &str, wait_subscribers_s: f64) -> Value {
        json!({
            "topic": topic,
            "type": "std_msgs/msg/String",
            "message": {"data": "{\"x\":0.2,\"y\":0.0,\"seq\":1}"},
            "wait_subscribers_s": wait_subscribers_s
        })
    }

    /// Assert `err` is the expired single-shot refusal, naming `attached`
    /// subscribers when given.
    fn assert_expired_refusal(err: CerudError, attached: Option<usize>) {
        let message = err.to_string();
        let tail = "past the 300 ms single-shot window, so nothing was published; send a fresh \
                    request";
        let expected = match attached {
            Some(attached) => format!("with {attached} subscriber(s) attached, {tail}"),
            None => tail.to_string(),
        };
        assert!(
            matches!(&err, CerudError::Verb(text) if text.starts_with("unavailable: ")
                && text.contains(&expected)),
            "expected the expired single-shot refusal, got: {message}"
        );
    }

    /// The safety node of the two late-attach tests. It waits until `verb`
    /// has cached its injector for `topic`, which the verb does after it
    /// admitted the request, then until the manager clock is past the
    /// single-shot window from that point, and attaches only then: certainly
    /// later than the window, and while a request that kept waiting for a
    /// subscriber would still be waiting. It reads its queue once told, on the
    /// returned channel, that the call returned.
    fn safety_node_past_the_window(
        manager: &Arc<TransportManager>,
        verb: &Arc<TopicPublishVerb>,
        topic: &str,
    ) -> (mpsc::Sender<()>, std::thread::JoinHandle<(u64, Vec<u64>)>) {
        let (published_tx, published_rx) = mpsc::channel::<()>();
        let node = {
            let manager = Arc::clone(manager);
            let verb = Arc::clone(verb);
            let topic = topic.to_string();
            late_subscriber(
                Arc::clone(&manager),
                topic.clone(),
                move || {
                    wait_for_cached_injector(&verb.injectors, &topic);
                    let admitted_by_ns = manager.clock().now_ns();
                    let window_ns = u64::try_from(SINGLE_SHOT_MAX_AGE.as_nanos()).unwrap();
                    while manager.clock().now_ns() <= admitted_by_ns + window_ns {
                        std::thread::sleep(Duration::from_millis(5));
                    }
                },
                published_rx,
            )
        };
        (published_tx, node)
    }

    #[test]
    fn a_movement_request_expires_before_a_safety_node_that_attaches_late() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_late_gate_{}", std::process::id());
        let verb = Arc::new(single_shot_verb(&topic).with_transport(Arc::clone(&manager)));
        let (published, node) = safety_node_past_the_window(&manager, &verb, &topic);

        // Without the window the request would still be waiting out its 30 s
        // for a subscriber when the safety node attaches, and would reach it
        // stamped fresh. With the window it is refused; whether the node had
        // begun to attach by the last check decides the subscriber count.
        let result = verb.execute(&movement_request(&topic, UNHURRIED_WAIT_S));
        published.send(()).unwrap();
        let (_, delivered) = node.join().unwrap();

        assert_expired_refusal(
            result.expect_err("a request older than the deadman must not be published"),
            None,
        );
        assert_eq!(
            delivered,
            Vec::<u64>::new(),
            "the safety node that attached past the window received the request"
        );
    }

    #[test]
    #[serial_test::serial]
    fn a_movement_request_expires_on_the_process_transport_when_none_is_injected() {
        let manager = cerulion_core::TransportManager::get_or_init().expect("process transport");
        let topic = format!("/embedded_late_gate_process_{}", std::process::id());
        let verb = Arc::new(single_shot_verb(&topic));
        let (published, node) = safety_node_past_the_window(&manager, &verb, &topic);

        let result = verb.execute(&movement_request(&topic, UNHURRIED_WAIT_S));
        published.send(()).unwrap();
        let (_, delivered) = node.join().unwrap();

        assert_expired_refusal(
            result.expect_err("a request older than the deadman must not be published"),
            None,
        );
        assert_eq!(
            delivered,
            Vec::<u64>::new(),
            "the safety node that attached past the window received the request"
        );
    }

    #[test]
    fn a_movement_request_with_no_subscriber_expires_at_its_window_not_its_wait() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_no_gate_{}", std::process::id());
        let verb = single_shot_verb(&topic).with_transport(Arc::clone(&manager));

        let started = Instant::now();
        let err = verb
            .execute(&movement_request(&topic, UNHURRIED_WAIT_S))
            .expect_err("a request older than the deadman must not be published");
        let elapsed = started.elapsed();

        assert_expired_refusal(err, Some(0));
        assert!(
            elapsed < Duration::from_secs(10),
            "the expired request kept waiting for {elapsed:?} of its {UNHURRIED_WAIT_S} s \
             subscriber wait"
        );
    }

    #[test]
    fn a_request_that_ages_out_inside_the_send_gate_is_refused_unsent() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_slow_gate_{}", std::process::id());
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let sub = manager
            .create_subscriber(&topic)
            .expect("subscriber attaches");
        let injectors = SharedInjectorCache::default();
        let running = AtomicBool::new(true);

        let err = publish_on_manager(
            &manager,
            &injectors,
            &topic,
            r#"{"data":"{\"x\":0.2,\"y\":0.0,\"seq\":1}"}"#,
            1,
            Duration::ZERO,
            Duration::ZERO,
            &walker,
            "std_msgs/String",
            Some(Admission {
                stamp_ns: manager.clock().now_ns(),
                max_age: SINGLE_SHOT_MAX_AGE,
            }),
            &running,
            |send| {
                // The send gate is held past the window (a contended lease
                // lock or slot retries) after the pre-send checks passed.
                std::thread::sleep(Duration::from_millis(350));
                send();
            },
        )
        .expect_err("a request that aged out in the send gate must not be published");

        match err {
            VerbError::Unavailable(message) => assert!(
                message
                    .contains("with 1 subscriber(s) attached, past the 300 ms single-shot window"),
                "{message}"
            ),
            other => panic!("expected an unavailable refusal, got {other:?}"),
        }
        let mut received = 0usize;
        sub.try_receive(|_| received += 1).unwrap();
        assert_eq!(received, 0, "the aged-out request reached the subscriber");
        let slot = injector_slot_for(&injectors, &topic);
        let sequence = slot
            .lock()
            .unwrap()
            .as_ref()
            .expect("the injector was cached")
            .sequence
            .load(Ordering::Relaxed);
        assert_eq!(
            sequence, 0,
            "the refused frame consumed a wire sequence number"
        );
    }

    #[test]
    fn a_prompt_request_is_delivered_stamped_with_its_admission_time() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_prompt_gate_{}", std::process::id());
        let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
        let injectors = Arc::new(SharedInjectorCache::default());
        let running = AtomicBool::new(true);
        let admission = Admission {
            stamp_ns: manager.clock().now_ns(),
            max_age: UNHURRIED_WINDOW,
        };
        let (published, published_rx) = mpsc::channel();
        let node = {
            let injectors = Arc::clone(&injectors);
            let topic = topic.clone();
            late_subscriber(
                Arc::clone(&manager),
                topic.clone(),
                move || wait_for_cached_injector(&injectors, &topic),
                published_rx,
            )
        };

        let report = publish_on_manager(
            &manager,
            &injectors,
            &topic,
            r#"{"data":"{\"x\":0.2,\"y\":0.0,\"seq\":1}"}"#,
            1,
            Duration::ZERO,
            Duration::from_secs_f64(UNHURRIED_WAIT_S),
            &walker,
            "std_msgs/String",
            Some(admission),
            &running,
            |send| send(),
        )
        .expect("a request inside its window is published");
        published.send(()).unwrap();
        let (attaching_ns, delivered) = node.join().unwrap();

        assert_eq!(report.frames, 1);
        assert_eq!(report.subscribers, 1);
        assert_eq!(
            delivered,
            vec![admission.stamp_ns],
            "the safety node must receive the request once, stamped at admission"
        );
        assert_ne!(
            delivered[0], 0,
            "a zero stamp is dropped by the safety gate"
        );
        assert!(
            delivered[0] < attaching_ns,
            "stamp {} is not before the safety node began to attach at {attaching_ns}",
            delivered[0]
        );
    }

    #[test]
    fn a_prompt_movement_request_through_the_verb_is_stamped_before_its_wait() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_prompt_verb_{}", std::process::id());
        let verb = Arc::new(
            single_shot_verb(&topic)
                .with_single_shot_max_age(UNHURRIED_WINDOW)
                .with_transport(Arc::clone(&manager)),
        );
        let called_ns = manager.clock().now_ns();
        let (published, published_rx) = mpsc::channel();
        let node = {
            let verb = Arc::clone(&verb);
            let topic = topic.clone();
            late_subscriber(
                Arc::clone(&manager),
                topic.clone(),
                move || wait_for_cached_injector(&verb.injectors, &topic),
                published_rx,
            )
        };

        let result = verb
            .execute(&movement_request(&topic, UNHURRIED_WAIT_S))
            .expect("a request inside its window is published");
        published.send(()).unwrap();
        let (attaching_ns, delivered) = node.join().unwrap();

        assert_eq!(result["frames"], 1);
        assert_eq!(result["subscribers"], 1);
        assert_eq!(delivered.len(), 1, "{delivered:?}");
        let stamp_ns = delivered[0];
        // The verb admits the request after `called_ns` and caches its
        // injector after that; the safety node begins to attach only then,
        // and the frame goes out only once it has. So the admission stamp
        // falls between the two, and a send-time stamp could not.
        assert!(
            stamp_ns >= called_ns,
            "stamp {stamp_ns} is before the request was made at {called_ns}"
        );
        assert!(
            stamp_ns < attaching_ns,
            "stamp {stamp_ns} is not before the safety node began to attach at {attaching_ns}"
        );
    }

    #[test]
    fn a_repeatable_publish_still_waits_for_a_late_subscriber_and_stamps_its_send() {
        // The daemon form of the verb (no single-shot limit) keeps its
        // send-time stamp and its full subscriber wait.
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/embedded_repeatable_{}", std::process::id());
        let verb = Arc::new(TopicPublishVerb::new(lease()).with_transport(Arc::clone(&manager)));
        let (published, published_rx) = mpsc::channel();
        let node = {
            let verb = Arc::clone(&verb);
            let topic = topic.clone();
            late_subscriber(
                Arc::clone(&manager),
                topic.clone(),
                move || {
                    wait_for_cached_injector(&verb.injectors, &topic);
                    // Past any single-shot window, so a frame that still
                    // arrives was never judged by one.
                    std::thread::sleep(SINGLE_SHOT_MAX_AGE + Duration::from_millis(100));
                },
                published_rx,
            )
        };

        let result = verb
            .execute(&movement_request(&topic, UNHURRIED_WAIT_S))
            .expect("a repeatable publish waits out a late subscriber");
        published.send(()).unwrap();
        let (attaching_ns, delivered) = node.join().unwrap();

        assert_eq!(result["frames"], 1);
        assert_eq!(result["subscribers"], 1);
        assert_eq!(delivered.len(), 1, "{delivered:?}");
        assert!(
            delivered[0] >= attaching_ns,
            "a repeatable publish must stamp its send time, after the subscriber began to attach"
        );
    }

    #[test]
    fn remote_publish_refuses_spans_over_500ms_with_actionable_text() {
        let verb = TopicPublishVerb::new(lease());

        // Exact refusal text for 200 frames at 10 Hz (19.9 s span).
        let err = verb
            .execute(&json!({
                "topic": "/x",
                "type": "std_msgs/String",
                "times": 200,
                "rate_hz": 10.0,
            }))
            .unwrap_err();
        let text = err.to_string();
        assert_eq!(class_of(err), "usage");
        assert!(
            text.contains(
                "remote publish refused: 200 frames at 10 Hz would span 19.9 s from first to last, over the 500 ms limit. Nothing was published. Send fewer frames, or raise --rate so the first-to-last span is 500 ms or less."
            ),
            "unexpected refusal text: {text}"
        );

        // Just over 500 ms at 10 Hz: 7 frames = 600 ms span.
        let err = verb
            .execute(&json!({
                "topic": "/x",
                "type": "std_msgs/String",
                "times": 7,
                "rate_hz": 10.0,
            }))
            .unwrap_err();
        let text = err.to_string();
        assert_eq!(class_of(err), "usage");
        assert!(
            text.contains("7 frames at 10 Hz would span 600 ms from first to last"),
            "unexpected refusal text: {text}"
        );

        // Default rate (rate_hz omitted): 2 frames at default 1 Hz = 1 s span.
        let err = verb
            .execute(&json!({
                "topic": "/x",
                "type": "std_msgs/String",
                "times": 2,
            }))
            .unwrap_err();
        let text = err.to_string();
        assert_eq!(class_of(err), "usage");
        assert!(
            text.contains("2 frames at the default 1 Hz would span 1 s from first to last"),
            "unexpected refusal text: {text}"
        );

        // Just over 500 ms (fractional rate): must never print "0.5 s" or "500 ms.".
        let err = verb
            .execute(&json!({
                "topic": "/x",
                "type": "std_msgs/String",
                "times": 2,
                "rate_hz": 1.9999,
            }))
            .unwrap_err();
        let text = err.to_string();
        assert_eq!(class_of(err), "usage");
        assert!(
            !text.contains("would span 0.5 s") && !text.contains("would span 500 ms"),
            "refusal rounded over-limit span down to 500 ms: {text}"
        );

        // Other over-limit inputs including rounding-adjacent ones.
        for args in [
            json!({"topic": "/x", "type": "std_msgs/String", "times": 17, "rate_hz": 30.0}),
            json!({"topic": "/x", "type": "std_msgs/String", "times": 5, "rate_hz": 6.0}),
            json!({"topic": "/x", "type": "std_msgs/String", "times": 2, "rate_hz": 1.5}),
        ] {
            let err = verb.execute(&args).unwrap_err();
            assert_eq!(class_of(err), "usage", "{args}");
        }
    }

    #[test]
    #[cfg_attr(
        target_os = "macos",
        ignore = "real-time pacing depends on sleep wakeups, which GitHub's macOS runners delay by tens of ms; runs on Linux"
    )]
    fn remote_publish_allows_exact_500ms_including_rounding_edges_and_single_message() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let verb = TopicPublishVerb::new(lease()).with_transport(Arc::clone(&manager));

        // Exact 500 ms cases including rates where 1/rate rounds up in nanoseconds
        // (6 Hz, 18 Hz, 24 Hz, 60 Hz) or down (30 Hz), plus single-message with and
        // without a subscriber wait.
        for (idx, (times, rate_hz, wait_s)) in [
            (6u64, Some(10.0f64), 0.0f64),
            (16, Some(30.0), 0.0),
            (4, Some(6.0), 0.0),
            (10, Some(18.0), 0.0),
            (13, Some(24.0), 0.0),
            (31, Some(60.0), 0.0),
            (2, Some(2.0), 0.0),
            (1, None, 0.0),
            (1, None, 0.15),
        ]
        .into_iter()
        .enumerate()
        {
            let topic = format!("/remote_limit_exact_{}_{idx}", std::process::id());
            let mut args = json!({
                "topic": topic,
                "type": "std_msgs/String",
                "message": {"data": "ok"},
                "times": times,
                "wait_subscribers_s": wait_s,
            });
            if let Some(rate) = rate_hz {
                args["rate_hz"] = json!(rate);
            }
            let out = verb
                .execute(&args)
                .unwrap_or_else(|e| panic!("case {idx} ({args}) must be allowed: {e}"));
            assert_eq!(out["frames"], times, "case {idx}");
        }
    }

    #[test]
    #[serial_test::serial]
    fn remote_publish_slow_run_stops_early_on_injected_and_process_transports() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");

        // 1. Injected transport (publish_on_manager).
        let injected_topic = format!("/remote_limit_slow_inj_{}", std::process::id());
        let injected_verb = TopicPublishVerb::new(lease())
            .with_transport(Arc::clone(&manager))
            .with_post_send_delay(Duration::from_millis(220));
        let err = injected_verb
            .execute(&json!({
                "topic": injected_topic,
                "type": "std_msgs/String",
                "message": {"data": "slow"},
                "times": 6,
                "rate_hz": 20.0,
                "wait_subscribers_s": 0.0,
            }))
            .expect_err("slow injected publish must stop early");
        let text = err.to_string();
        assert_eq!(class_of(err), "unavailable");
        assert!(
            text.contains("the publish was stopped after ")
                && text.contains(" of 6 frames because it ran longer than 500 ms."),
            "unexpected slow-run error (injected): {text}"
        );

        // 2. Process transport (publish_message_gated).
        let process_topic = format!("/remote_limit_slow_proc_{}", std::process::id());
        let process_verb =
            TopicPublishVerb::new(lease()).with_post_send_delay(Duration::from_millis(220));
        let err = process_verb
            .execute(&json!({
                "topic": process_topic,
                "type": "std_msgs/String",
                "message": {"data": "slow"},
                "times": 6,
                "rate_hz": 20.0,
                "wait_subscribers_s": 0.0,
            }))
            .expect_err("slow process publish must stop early");
        let text = err.to_string();
        assert_eq!(class_of(err), "unavailable");
        assert!(
            text.contains("the publish was stopped after ")
                && text.contains(" of 6 frames because it ran longer than 500 ms."),
            "unexpected slow-run error (process): {text}"
        );
    }

    #[test]
    fn remote_publish_context_cancel_during_wait_publishes_nothing() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let cancel = Arc::new(AtomicBool::new(false));
        let trigger = Arc::clone(&cancel);
        let verb = TopicPublishVerb::new(lease()).with_transport(manager);
        let topic = format!("/remote_limit_ctx_cancel_{}", std::process::id());
        let caller = CallerIdentity::verified("desk-cancel");
        let ctx = ExecutionContext {
            cancel: Some(cancel),
            liveness_probe: None,
            request_read_at: None,
        };
        let (entered_tx, entered_rx) = mpsc::channel();
        let worker = std::thread::spawn(move || {
            set_subscriber_wait_entered_hook(Some(Arc::new(move || {
                let _ = entered_tx.send(());
            })));
            let result = verb.execute_with_context(
                &caller,
                &json!({
                    "topic": topic,
                    "type": "std_msgs/String",
                    "message": {"data": "never"},
                    "times": 1,
                    "wait_subscribers_s": 5.0,
                }),
                &ctx,
            );
            set_subscriber_wait_entered_hook(None);
            result
        });
        entered_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("subscriber wait was not entered before cancel");
        let started = Instant::now();
        trigger.store(true, Ordering::Release);
        let err = worker
            .join()
            .unwrap()
            .expect_err("cancel during wait must stop with zero published");
        assert!(
            started.elapsed() < Duration::from_secs(2),
            "cancel took too long: {:?}",
            started.elapsed()
        );
        let text = err.to_string();
        assert_eq!(class_of(err), "unavailable");
        assert!(
            text.contains("Nothing was published because the client connection closed."),
            "unexpected cancel error: {text}"
        );
    }

    #[test]
    fn embedded_single_shot_ignores_session_cancel_and_behaves_unchanged() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let topic = format!("/teleop_single_shot_unchanged_{}", std::process::id());
        let allowed = BTreeSet::from([topic.clone()]);
        let verb = TopicPublishVerb::new(lease())
            .with_allowed_topics(allowed)
            .with_single_shot_only()
            .with_single_shot_max_age(UNHURRIED_WINDOW)
            .with_transport(manager);
        let caller = CallerIdentity::verified("phone-teleop");
        let ctx = ExecutionContext {
            cancel: Some(Arc::new(AtomicBool::new(true))),
            liveness_probe: None,
            request_read_at: None,
        };
        let out = verb
            .execute_with_context(
                &caller,
                &json!({
                    "topic": topic,
                    "type": "std_msgs/String",
                    "message": {"data": "cmd"},
                    "times": 1,
                    "wait_subscribers_s": 0.0,
                }),
                &ctx,
            )
            .expect("embedded single-shot must stay unchanged");
        assert_eq!(out["frames"], 1);
    }

    #[test]
    #[ignore = "measurement bench: prints first-to-last overshoot over 30 runs idle and loaded"]
    #[serial_test::serial]
    fn measure_exact_500ms_overshoot_idle_and_loaded() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        const RUNS: usize = 30;

        for loaded in [false, true] {
            let stop_burn = Arc::new(AtomicBool::new(false));
            let mut burners = Vec::new();
            if loaded {
                for _ in 0..4 {
                    let flag = Arc::clone(&stop_burn);
                    burners.push(std::thread::spawn(move || {
                        let mut acc = 1u64;
                        while !flag.load(Ordering::Relaxed) {
                            acc = acc.wrapping_mul(6364136223846793005).wrapping_add(1);
                            std::hint::black_box(acc);
                        }
                    }));
                }
            }

            for use_injected in [true, false] {
                let label = format!(
                    "{}_{}",
                    if use_injected { "injected" } else { "process" },
                    if loaded { "loaded" } else { "idle" }
                );
                let mut overshoots_ms = Vec::with_capacity(RUNS);
                let mut frame_span_overshoots_ms = Vec::with_capacity(RUNS);
                let mut dropped = 0usize;
                for run in 0..RUNS {
                    let topic = format!("/overshoot_{label}_{}_{run}", std::process::id());
                    let arrivals = Arc::new(std::sync::Mutex::new(Vec::<Instant>::new()));
                    let sub_done = Arc::new(AtomicBool::new(false));
                    let sub_ready = Arc::new(AtomicBool::new(false));
                    let sub_thread = {
                        let topic = topic.clone();
                        let arrivals = Arc::clone(&arrivals);
                        let sub_done = Arc::clone(&sub_done);
                        let sub_ready = Arc::clone(&sub_ready);
                        let injected_mgr = if use_injected {
                            Some(Arc::clone(&manager))
                        } else {
                            None
                        };
                        std::thread::spawn(move || {
                            let mgr = injected_mgr.unwrap_or_else(|| {
                                cerulion_core::TransportManager::get_or_init()
                                    .expect("process transport")
                            });
                            let sub = mgr.create_subscriber(&topic).expect("create subscriber");
                            sub_ready.store(true, Ordering::Release);
                            while !sub_done.load(Ordering::Relaxed) {
                                let _ = sub
                                    .try_receive(|_| arrivals.lock().unwrap().push(Instant::now()));
                                std::thread::sleep(Duration::from_millis(1));
                            }
                        })
                    };
                    while !sub_ready.load(Ordering::Acquire) {
                        std::thread::sleep(Duration::from_millis(1));
                    }
                    let verb = if use_injected {
                        TopicPublishVerb::new(lease()).with_transport(Arc::clone(&manager))
                    } else {
                        TopicPublishVerb::new(lease())
                    };
                    let started = Instant::now();
                    let res = verb.execute(&json!({
                        "topic": topic,
                        "type": "std_msgs/String",
                        "message": {"data": "m"},
                        "times": 6,
                        "rate_hz": 10.0,
                        "wait_subscribers_s": 0.0,
                    }));
                    let elapsed = started.elapsed();
                    std::thread::sleep(Duration::from_millis(10));
                    sub_done.store(true, Ordering::Relaxed);
                    let _ = sub_thread.join();
                    let times_seen = arrivals.lock().unwrap().clone();
                    match res {
                        Ok(v) if v["frames"] == 6 => {
                            // Process transport includes a 500 ms post-publish linger.
                            let publish_elapsed = if use_injected {
                                elapsed
                            } else {
                                elapsed.saturating_sub(Duration::from_millis(500))
                            };
                            let overshoot = publish_elapsed
                                .saturating_sub(MAX_REMOTE_PUBLISH_SPAN)
                                .as_secs_f64()
                                * 1000.0;
                            overshoots_ms.push(overshoot);
                            if let (Some(first), Some(last)) =
                                (times_seen.first(), times_seen.last())
                            {
                                let span = last.saturating_duration_since(*first);
                                let span_over =
                                    span.saturating_sub(MAX_REMOTE_PUBLISH_SPAN).as_secs_f64()
                                        * 1000.0;
                                frame_span_overshoots_ms.push(span_over);
                            }
                        }
                        _ => dropped += 1,
                    }
                }
                overshoots_ms.sort_by(|a, b| a.total_cmp(b));
                frame_span_overshoots_ms.sort_by(|a, b| a.total_cmp(b));
                let pct = |xs: &[f64], num: usize, den: usize| -> f64 {
                    xs.get((xs.len() * num) / den).copied().unwrap_or(0.0)
                };
                let p50 = pct(&overshoots_ms, 1, 2);
                let p95 = pct(&overshoots_ms, 95, 100);
                let max = overshoots_ms.last().copied().unwrap_or(0.0);
                let fp50 = pct(&frame_span_overshoots_ms, 1, 2);
                let fp95 = pct(&frame_span_overshoots_ms, 95, 100);
                let fmax = frame_span_overshoots_ms.last().copied().unwrap_or(0.0);
                eprintln!(
                    "overshoot[{label}]: runs={RUNS} dropped={dropped} wall_p50={p50:.2}ms wall_p95={p95:.2}ms wall_max={max:.2}ms frame_span_p50={fp50:.2}ms frame_span_p95={fp95:.2}ms frame_span_max={fmax:.2}ms margin={}ms",
                    REMOTE_PUBLISH_OVERRUN_MARGIN.as_millis()
                );
                assert_eq!(
                    dropped, 0,
                    "{label}: dropped last message on exact-500ms request"
                );
            }

            stop_burn.store(true, Ordering::Relaxed);
            for b in burners {
                let _ = b.join();
            }
        }
    }

    #[test]
    fn client_liveness_probe_behavior_across_fresh_aged_unconfirmed_estop_and_single_shot() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let caller = CallerIdentity::verified("desk-probe");

        // 1. Fresh request (<= 100 ms): probe is skipped.
        let calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let calls_c = Arc::clone(&calls);
        let ctx = ExecutionContext {
            cancel: None,
            liveness_probe: Some(Arc::new(move |_, _| {
                calls_c.fetch_add(1, Ordering::Relaxed);
                LivenessProbeOutcome::Alive
            })),
            // Stamped 1 hour ahead, so the request stays fresh however long the
            // runner takes to reach the first send. The age uses a saturating
            // subtraction, so a read time in the future counts as 0.
            request_read_at: Some(Instant::now() + Duration::from_secs(3600)),
        };
        let verb = TopicPublishVerb::new(lease()).with_transport(Arc::clone(&manager));
        let out = verb
            .execute_with_context(
                &caller,
                &json!({
                    "topic": format!("/probe_fresh_{}", std::process::id()),
                    "type": "std_msgs/String",
                    "message": {"data": "fresh"},
                    "times": 1,
                    "wait_subscribers_s": 0.0,
                }),
                &ctx,
            )
            .expect("fresh request publishes without probing");
        assert_eq!(out["frames"], 1);
        assert_eq!(calls.load(Ordering::Relaxed), 0);

        // 2. Aged request (> 100 ms, wait timed out) + Alive: probes once and publishes.
        let calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let calls_c = Arc::clone(&calls);
        let ctx = ExecutionContext {
            cancel: None,
            liveness_probe: Some(Arc::new(move |_, timeout| {
                assert_eq!(timeout, CLIENT_LIVENESS_PROBE_TIMEOUT);
                calls_c.fetch_add(1, Ordering::Relaxed);
                LivenessProbeOutcome::Alive
            })),
            // Read 200 ms ago, so the request is aged even if the subscriber wait ends early.
            request_read_at: Instant::now().checked_sub(Duration::from_millis(200)),
        };
        let out = verb
            .execute_with_context(
                &caller,
                &json!({
                    "topic": format!("/probe_aged_ok_{}", std::process::id()),
                    "type": "std_msgs/String",
                    "message": {"data": "aged"},
                    "times": 1,
                    "wait_subscribers_s": 0.15,
                }),
                &ctx,
            )
            .expect("acked probe allows publish");
        assert_eq!(out["frames"], 1);
        assert_eq!(calls.load(Ordering::Relaxed), 1);

        // 3. Aged request + Unconfirmed: zero frames published, clear error.
        let unconfirmed_topic = format!("/probe_unconfirmed_wait_{}", std::process::id());
        let ctx = ExecutionContext {
            cancel: None,
            liveness_probe: Some(Arc::new(|_, _| LivenessProbeOutcome::Unconfirmed)),
            // Read 200 ms ago, so the request is aged even if the subscriber wait ends early.
            request_read_at: Instant::now().checked_sub(Duration::from_millis(200)),
        };
        let verb_delay = TopicPublishVerb::new(lease()).with_transport(Arc::clone(&manager));
        let err = verb_delay
            .execute_with_context(
                &caller,
                &json!({
                    "topic": unconfirmed_topic,
                    "type": "std_msgs/String",
                    "message": {"data": "never"},
                    "times": 1,
                    "wait_subscribers_s": 0.15,
                }),
                &ctx,
            )
            .expect_err("unconfirmed probe must refuse publish");
        let text = err.to_string();
        assert_eq!(class_of(err), "unavailable");
        assert!(
            text.contains(
                "Nothing was published: the robot could not confirm that the client was still connected. If you were trying to stop the robot, use its hardware stop."
            ),
            "unexpected unconfirmed error: {text}"
        );

        // 4. E-stop engaged during the probe: zero frames published and reports e-stop.
        let estop_lease = lease();
        let estop_trigger = estop_lease.clone();
        let ctx = ExecutionContext {
            cancel: None,
            liveness_probe: Some(Arc::new(move |running, _| {
                estop_trigger.lock().unwrap().engage_estop("during probe");
                let until = Instant::now() + Duration::from_secs(1);
                while running.load(Ordering::Relaxed) && Instant::now() < until {
                    std::thread::sleep(Duration::from_millis(5));
                }
                LivenessProbeOutcome::Interrupted
            })),
            // Read 200 ms ago, so the request is aged even if the subscriber wait ends early.
            request_read_at: Instant::now().checked_sub(Duration::from_millis(200)),
        };
        let verb_estop = TopicPublishVerb::new(estop_lease).with_transport(Arc::clone(&manager));
        let err = verb_estop
            .execute_with_context(
                &caller,
                &json!({
                    "topic": format!("/probe_estop_{}", std::process::id()),
                    "type": "std_msgs/String",
                    "message": {"data": "never"},
                    "times": 1,
                    "wait_subscribers_s": 0.15,
                }),
                &ctx,
            )
            .expect_err("e-stop during probe must fail with e-stop");
        let text = err.to_string();
        assert_eq!(class_of(err), "unavailable");
        assert!(
            text.contains("e-stop engaged after 0 of 1 frames"),
            "expected e-stop error, got: {text}"
        );

        // 5. Embedded single-shot never probes even when aged > 100 ms.
        let ss_topic = format!("/probe_single_shot_{}", std::process::id());
        let calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let calls_c = Arc::clone(&calls);
        let ctx = ExecutionContext {
            cancel: None,
            liveness_probe: Some(Arc::new(move |_, _| {
                calls_c.fetch_add(1, Ordering::Relaxed);
                LivenessProbeOutcome::Unconfirmed
            })),
            // Read 200 ms ago, so the request is aged even if the subscriber wait ends early.
            request_read_at: Instant::now().checked_sub(Duration::from_millis(200)),
        };
        let ss_verb = TopicPublishVerb::new(lease())
            .with_allowed_topics(BTreeSet::from([ss_topic.clone()]))
            .with_single_shot_only()
            .with_single_shot_max_age(UNHURRIED_WINDOW)
            .with_transport(manager);
        let out = ss_verb
            .execute_with_context(
                &caller,
                &json!({
                    "topic": ss_topic,
                    "type": "std_msgs/String",
                    "message": {"data": "ss"},
                    "times": 1,
                    "wait_subscribers_s": 0.15,
                }),
                &ctx,
            )
            .expect("embedded single-shot must never run liveness probe");
        assert_eq!(out["frames"], 1);
        assert_eq!(calls.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn fresh_request_blocked_on_the_lease_lock_past_100ms_probes_without_holding_it() {
        // Calls the send path directly, so the held lock can only delay the send
        // gate. Holding it before the handler starts would instead block the
        // e-stop admission check, and the request would be aged before it ever
        // reached the gate.
        for _transport in ["injected", "process"] {
            let gate_lease = lease();
            let calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let lock_free = Arc::new(AtomicBool::new(false));
            let calls_c = Arc::clone(&calls);
            let lock_free_c = Arc::clone(&lock_free);
            let probe_lease = gate_lease.clone();
            let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |_, _| {
                calls_c.fetch_add(1, Ordering::Relaxed);
                // The probe must run without the lease lock held.
                if let Ok(guard) = probe_lease.try_lock() {
                    lock_free_c.store(true, Ordering::Relaxed);
                    drop(guard);
                }
                LivenessProbeOutcome::Alive
            });
            let running = AtomicBool::new(true);
            let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            // Fresh when the send starts. The gate holds it past 100 ms.
            let request_received_at = Instant::now();
            let held = gate_lease.lock().unwrap();
            let send_lease = gate_lease.clone();
            let sent_c = Arc::clone(&sent);
            let publish = std::thread::spawn(move || {
                let mut checked = false;
                send_after_liveness_check(
                    &send_lease,
                    None,
                    None,
                    Some(&probe),
                    request_received_at,
                    &mut checked,
                    &running,
                    None,
                    None,
                    None,
                    &mut || {
                        sent_c.fetch_add(1, Ordering::Relaxed);
                    },
                )
            });
            // Hold the lease lock for longer than the 100 ms liveness age.
            std::thread::sleep(Duration::from_millis(250));
            assert_eq!(
                calls.load(Ordering::Relaxed),
                0,
                "{_transport}: the probe ran while the lease lock was held"
            );
            assert_eq!(
                sent.load(Ordering::Relaxed),
                0,
                "{_transport}: sent while held"
            );
            drop(held);
            let outcome = publish.join().unwrap().expect("probe completes");
            assert_eq!(outcome, SendGateOutcome::Sent, "{_transport}");
            assert_eq!(sent.load(Ordering::Relaxed), 1, "{_transport}");
            assert_eq!(
                calls.load(Ordering::Relaxed),
                1,
                "{_transport}: a request that waited past 100 ms on the lease lock must probe"
            );
            assert!(
                lock_free.load(Ordering::Relaxed),
                "{_transport}: the probe held the lease lock"
            );
        }
    }

    #[test]
    fn send_after_liveness_check_fresh_first_gate_aborts_when_running_clears_under_lock() {
        let gate_lease = lease();
        let probe_calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let probe_calls_c = Arc::clone(&probe_calls);
        let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |_, _| {
            probe_calls_c.fetch_add(1, Ordering::Relaxed);
            LivenessProbeOutcome::Alive
        });
        let running = Arc::new(AtomicBool::new(true));
        let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        // Future receive time keeps the request fresh (!aged) regardless of scheduling.
        let request_received_at = Instant::now() + Duration::from_secs(3600);
        let (entered_tx, entered_rx) = std::sync::mpsc::channel();

        let held = gate_lease.lock().unwrap();
        let send_lease = gate_lease.clone();
        let running_c = Arc::clone(&running);
        let sent_c = Arc::clone(&sent);
        let publish = std::thread::spawn(move || {
            let mut checked = false;
            entered_tx.send(()).unwrap();
            send_after_liveness_check(
                &send_lease,
                None,
                None,
                Some(&probe),
                request_received_at,
                &mut checked,
                &running_c,
                None,
                None,
                None,
                &mut || {
                    sent_c.fetch_add(1, Ordering::Relaxed);
                },
            )
        });

        entered_rx.recv().unwrap();
        running.store(false, Ordering::Release);
        drop(held);

        let outcome = publish.join().unwrap();
        assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
        assert_eq!(
            sent.load(Ordering::Relaxed),
            0,
            "fresh first gate must not send after running became false"
        );
        assert_eq!(
            probe_calls.load(Ordering::Relaxed),
            0,
            "fresh first gate must not run liveness probe after running became false"
        );
    }

    #[test]
    fn send_after_liveness_check_post_probe_gate_aborts_when_running_clears_under_lock() {
        let gate_lease = lease();
        let probe_calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let probe_calls_c = Arc::clone(&probe_calls);
        let probe_entered = Arc::new(std::sync::Barrier::new(2));
        let probe_release = Arc::new(std::sync::Barrier::new(2));
        let probe_returning = Arc::new(std::sync::Barrier::new(2));
        let probe_entered_c = Arc::clone(&probe_entered);
        let probe_release_c = Arc::clone(&probe_release);
        let probe_returning_c = Arc::clone(&probe_returning);
        let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |running, _| {
            probe_calls_c.fetch_add(1, Ordering::Relaxed);
            probe_entered_c.wait();
            probe_release_c.wait();
            assert!(
                running.load(Ordering::Acquire),
                "running should still be true while probe completes"
            );
            probe_returning_c.wait();
            LivenessProbeOutcome::Alive
        });
        let running = Arc::new(AtomicBool::new(true));
        let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        // Past receive time ensures the request is aged (> 100 ms) so the probe runs.
        let request_received_at = Instant::now()
            .checked_sub(Duration::from_secs(1))
            .unwrap_or_else(Instant::now);

        let send_lease = gate_lease.clone();
        let running_c = Arc::clone(&running);
        let sent_c = Arc::clone(&sent);
        let publish = std::thread::spawn(move || {
            let mut checked = false;
            send_after_liveness_check(
                &send_lease,
                None,
                None,
                Some(&probe),
                request_received_at,
                &mut checked,
                &running_c,
                None,
                None,
                None,
                &mut || {
                    sent_c.fetch_add(1, Ordering::Relaxed);
                },
            )
        });

        // Wait until the first gate released the lease lock and entered the probe.
        probe_entered.wait();
        let held = gate_lease.lock().unwrap();
        probe_release.wait();
        probe_returning.wait();
        // Flip running to false before releasing the lease lock so the post-probe gate sees it.
        running.store(false, Ordering::Release);
        drop(held);

        let outcome = publish.join().unwrap();
        assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
        assert_eq!(
            sent.load(Ordering::Relaxed),
            0,
            "post-probe gate must not send after running became false"
        );
        assert_eq!(probe_calls.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn send_after_liveness_check_no_probe_gate_aborts_when_running_clears_under_lock() {
        let gate_lease = lease();
        let running = Arc::new(AtomicBool::new(true));
        let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let (entered_tx, entered_rx) = std::sync::mpsc::channel();

        let held = gate_lease.lock().unwrap();
        let send_lease = gate_lease.clone();
        let running_c = Arc::clone(&running);
        let sent_c = Arc::clone(&sent);
        let publish = std::thread::spawn(move || {
            let mut checked = false;
            entered_tx.send(()).unwrap();
            send_after_liveness_check(
                &send_lease,
                None,
                None,
                None,
                Instant::now(),
                &mut checked,
                &running_c,
                None,
                None,
                None,
                &mut || {
                    sent_c.fetch_add(1, Ordering::Relaxed);
                },
            )
        });

        entered_rx.recv().unwrap();
        running.store(false, Ordering::Release);
        drop(held);

        let outcome = publish.join().unwrap();
        assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
        assert_eq!(
            sent.load(Ordering::Relaxed),
            0,
            "probe-free gate must not send after running became false"
        );
    }

    #[test]
    fn send_after_liveness_check_under_lock_live_cancel_aborts_without_sending_or_probing() {
        // 1. No-probe gate: live cancel set while blocked on the lock, running stays true.
        {
            let gate_lease = lease();
            let running = Arc::new(AtomicBool::new(true));
            let cancel = Arc::new(AtomicBool::new(false));
            let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let (entered_tx, entered_rx) = std::sync::mpsc::channel();

            let held = gate_lease.lock().unwrap();
            let send_lease = gate_lease.clone();
            let running_c = Arc::clone(&running);
            let cancel_c = Arc::clone(&cancel);
            let sent_c = Arc::clone(&sent);
            let publish = std::thread::spawn(move || {
                let mut checked = false;
                entered_tx.send(()).unwrap();
                send_after_liveness_check(
                    &send_lease,
                    None,
                    None,
                    None,
                    Instant::now(),
                    &mut checked,
                    &running_c,
                    None,
                    Some(&cancel_c),
                    None,
                    &mut || {
                        sent_c.fetch_add(1, Ordering::Relaxed);
                    },
                )
            });

            entered_rx.recv().unwrap();
            cancel.store(true, Ordering::Release);
            drop(held);

            let outcome = publish.join().unwrap();
            assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
            assert_eq!(
                sent.load(Ordering::Relaxed),
                0,
                "no-probe gate must not send when live cancel sets under lock"
            );
        }

        // 2. Fresh and aged first-gate requests: live cancel set while blocked on the lock,
        // running stays true. Neither send nor liveness probe may run.
        for (label, request_received_at) in [
            ("fresh", Instant::now() + Duration::from_secs(3600)),
            (
                "aged",
                Instant::now()
                    .checked_sub(Duration::from_secs(1))
                    .unwrap_or_else(Instant::now),
            ),
        ] {
            let gate_lease = lease();
            let probe_calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let probe_calls_c = Arc::clone(&probe_calls);
            let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |_, _| {
                probe_calls_c.fetch_add(1, Ordering::Relaxed);
                LivenessProbeOutcome::Alive
            });
            let running = Arc::new(AtomicBool::new(true));
            let cancel = Arc::new(AtomicBool::new(false));
            let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let (entered_tx, entered_rx) = std::sync::mpsc::channel();

            let held = gate_lease.lock().unwrap();
            let send_lease = gate_lease.clone();
            let running_c = Arc::clone(&running);
            let cancel_c = Arc::clone(&cancel);
            let sent_c = Arc::clone(&sent);
            let publish = std::thread::spawn(move || {
                let mut checked = false;
                entered_tx.send(()).unwrap();
                send_after_liveness_check(
                    &send_lease,
                    None,
                    None,
                    Some(&probe),
                    request_received_at,
                    &mut checked,
                    &running_c,
                    None,
                    Some(&cancel_c),
                    None,
                    &mut || {
                        sent_c.fetch_add(1, Ordering::Relaxed);
                    },
                )
            });

            entered_rx.recv().unwrap();
            cancel.store(true, Ordering::Release);
            drop(held);

            let outcome = publish.join().unwrap();
            assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted), "{label}");
            assert_eq!(
                sent.load(Ordering::Relaxed),
                0,
                "{label}: first gate must not send when live cancel sets under lock"
            );
            assert_eq!(
                probe_calls.load(Ordering::Relaxed),
                0,
                "{label}: first gate must not probe when live cancel sets under lock"
            );
        }
    }

    #[test]
    fn send_after_liveness_check_under_lock_live_cancel_post_probe_aborts() {
        let gate_lease = lease();
        let probe_calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let probe_calls_c = Arc::clone(&probe_calls);
        let probe_entered = Arc::new(std::sync::Barrier::new(2));
        let probe_release = Arc::new(std::sync::Barrier::new(2));
        let probe_returning = Arc::new(std::sync::Barrier::new(2));
        let probe_entered_c = Arc::clone(&probe_entered);
        let probe_release_c = Arc::clone(&probe_release);
        let probe_returning_c = Arc::clone(&probe_returning);
        let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |running, _| {
            probe_calls_c.fetch_add(1, Ordering::Relaxed);
            probe_entered_c.wait();
            probe_release_c.wait();
            assert!(
                running.load(Ordering::Acquire),
                "running should stay true while probe completes"
            );
            probe_returning_c.wait();
            LivenessProbeOutcome::Alive
        });
        let running = Arc::new(AtomicBool::new(true));
        let cancel = Arc::new(AtomicBool::new(false));
        let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let request_received_at = Instant::now()
            .checked_sub(Duration::from_secs(1))
            .unwrap_or_else(Instant::now);

        let send_lease = gate_lease.clone();
        let running_c = Arc::clone(&running);
        let cancel_c = Arc::clone(&cancel);
        let sent_c = Arc::clone(&sent);
        let publish = std::thread::spawn(move || {
            let mut checked = false;
            send_after_liveness_check(
                &send_lease,
                None,
                None,
                Some(&probe),
                request_received_at,
                &mut checked,
                &running_c,
                None,
                Some(&cancel_c),
                None,
                &mut || {
                    sent_c.fetch_add(1, Ordering::Relaxed);
                },
            )
        });

        probe_entered.wait();
        let held = gate_lease.lock().unwrap();
        probe_release.wait();
        probe_returning.wait();
        cancel.store(true, Ordering::Release);
        drop(held);

        let outcome = publish.join().unwrap();
        assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
        assert_eq!(
            sent.load(Ordering::Relaxed),
            0,
            "post-probe gate must not send when live cancel sets under lock"
        );
        assert_eq!(probe_calls.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn send_after_liveness_check_under_lock_live_cutoff_aborts_without_sending() {
        let slow_run_limit = MAX_REMOTE_PUBLISH_SPAN + REMOTE_PUBLISH_OVERRUN_MARGIN;

        for with_probe in [false, true] {
            let gate_lease = lease();
            let running = Arc::new(AtomicBool::new(true));
            let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let test_clock = CutoffTestClock::new();
            let cutoff_clock = CutoffClock::follow(test_clock.clone());
            let first_send_at = Arc::new(OnceLock::new());
            let _ = first_send_at.set(cutoff_clock.now());
            let (entered_tx, entered_rx) = std::sync::mpsc::channel();

            let held = gate_lease.lock().unwrap();
            let send_lease = gate_lease.clone();
            let running_c = Arc::clone(&running);
            let sent_c = Arc::clone(&sent);
            let first_send_at_c = Arc::clone(&first_send_at);
            let cutoff_clock_c = cutoff_clock.clone();
            let publish = std::thread::spawn(move || {
                let probe: cerud::verbs::ClientLivenessProbe =
                    Arc::new(|_, _| LivenessProbeOutcome::Alive);
                // On a subsequent frame, liveness has already been checked.
                let mut checked = with_probe;
                let cutoff = SendCutoff {
                    first_send_at: &first_send_at_c,
                    limit: slow_run_limit,
                    clock: &cutoff_clock_c,
                };
                entered_tx.send(()).unwrap();
                send_after_liveness_check(
                    &send_lease,
                    None,
                    None,
                    with_probe.then_some(&probe),
                    Instant::now(),
                    &mut checked,
                    &running_c,
                    None,
                    None,
                    Some(cutoff),
                    &mut || {
                        sent_c.fetch_add(1, Ordering::Relaxed);
                    },
                )
            });

            entered_rx.recv().unwrap();
            test_clock.advance(slow_run_limit + Duration::from_millis(1));
            drop(held);

            let outcome = publish.join().unwrap();
            assert_eq!(
                outcome,
                Err(LivenessProbeOutcome::Interrupted),
                "with_probe={with_probe}"
            );
            assert_eq!(
                sent.load(Ordering::Relaxed),
                0,
                "with_probe={with_probe}: gate must not send after cutoff expires under lock"
            );
        }

        // Control: not cancelled and at/within slow_run_limit still sends normally.
        let gate_lease = lease();
        let running = AtomicBool::new(true);
        let cancel = AtomicBool::new(false);
        let test_clock = CutoffTestClock::new();
        let cutoff_clock = CutoffClock::follow(test_clock.clone());
        let first_send_at = OnceLock::new();
        let _ = first_send_at.set(cutoff_clock.now());
        test_clock.advance(slow_run_limit);
        let mut checked = true;
        let mut sent = 0usize;
        let cutoff = SendCutoff {
            first_send_at: &first_send_at,
            limit: slow_run_limit,
            clock: &cutoff_clock,
        };
        let outcome = send_after_liveness_check(
            &gate_lease,
            None,
            None,
            None,
            Instant::now(),
            &mut checked,
            &running,
            None,
            Some(&cancel),
            Some(cutoff),
            &mut || sent += 1,
        );
        assert_eq!(outcome, Ok(SendGateOutcome::Sent));
        assert_eq!(sent, 1);
    }

    #[test]
    fn interrupted_send_stop_under_lock_live_cancel_and_cutoff_preserve_reason() {
        let slow_run_limit = MAX_REMOTE_PUBLISH_SPAN + REMOTE_PUBLISH_OVERRUN_MARGIN;
        let test_clock = CutoffTestClock::new();
        let cutoff_clock = CutoffClock::follow(test_clock.clone());
        let first_send_at = OnceLock::new();
        let _ = first_send_at.set(cutoff_clock.now());
        let cutoff = SendCutoff {
            first_send_at: &first_send_at,
            limit: slow_run_limit,
            clock: &cutoff_clock,
        };
        let cancel = AtomicBool::new(false);

        // Neither shutdown, cancel, nor cutoff tripped: returns None so watcher stop reason is preserved.
        assert_eq!(
            interrupted_send_stop(None, Some(&cancel), Some(cutoff), false),
            None
        );

        // Live cancel set: ConnectionClosed.
        cancel.store(true, Ordering::Release);
        assert_eq!(
            interrupted_send_stop(None, Some(&cancel), Some(cutoff), false),
            Some(Stop::ConnectionClosed)
        );

        // Cutoff expired without cancel: SlowRun.
        cancel.store(false, Ordering::Release);
        test_clock.advance(slow_run_limit + Duration::from_millis(1));
        assert_eq!(
            interrupted_send_stop(None, Some(&cancel), Some(cutoff), false),
            Some(Stop::SlowRun)
        );

        // The watcher already cleared running for a higher-priority stop
        // (shutdown or deadline). Leave the reason unset so that watcher
        // result is not replaced by SlowRun or ConnectionClosed.
        assert_eq!(
            interrupted_send_stop(None, Some(&cancel), Some(cutoff), true),
            None,
            "a watcher stop already recorded must keep its own reason"
        );
        cancel.store(false, Ordering::Release);
        assert_eq!(
            interrupted_send_stop(None, Some(&cancel), Some(cutoff), true),
            None,
            "an expired cutoff must not replace a watcher stop already recorded"
        );

        // Both cancel and cutoff tripped: ConnectionClosed takes precedence (matches watcher order).
        cancel.store(true, Ordering::Release);
        assert_eq!(
            interrupted_send_stop(None, Some(&cancel), Some(cutoff), false),
            Some(Stop::ConnectionClosed)
        );

        // Shutdown takes precedence over both cancel and cutoff, unless the watcher already stopped.
        let shutdown = ShutdownFlag::new();
        shutdown.request();
        assert_eq!(
            interrupted_send_stop(Some(&shutdown), Some(&cancel), Some(cutoff), false),
            Some(Stop::Shutdown)
        );
        assert_eq!(
            interrupted_send_stop(Some(&shutdown), Some(&cancel), Some(cutoff), true),
            None
        );
    }

    #[test]
    fn send_after_liveness_check_under_lock_live_shutdown_aborts_without_sending_or_probing() {
        // 1. No-probe gate: shutdown set while blocked on the lease lock, running stays true.
        {
            let gate_lease = lease();
            let running = Arc::new(AtomicBool::new(true));
            let shutdown = Arc::new(ShutdownFlag::new());
            let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let (entered_tx, entered_rx) = std::sync::mpsc::channel();

            let held = gate_lease.lock().unwrap();
            let send_lease = gate_lease.clone();
            let running_c = Arc::clone(&running);
            let shutdown_c = Arc::clone(&shutdown);
            let sent_c = Arc::clone(&sent);
            let publish = std::thread::spawn(move || {
                let mut checked = false;
                entered_tx.send(()).unwrap();
                send_after_liveness_check(
                    &send_lease,
                    None,
                    None,
                    None,
                    Instant::now(),
                    &mut checked,
                    &running_c,
                    Some(&shutdown_c),
                    None,
                    None,
                    &mut || {
                        sent_c.fetch_add(1, Ordering::Relaxed);
                    },
                )
            });

            entered_rx.recv().unwrap();
            shutdown.request();
            drop(held);

            let outcome = publish.join().unwrap();
            assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
            assert_eq!(
                sent.load(Ordering::Relaxed),
                0,
                "no-probe gate must not send when shutdown sets under lock"
            );
        }

        // 2. Fresh and aged first-gate requests: shutdown set while blocked on the lock.
        for (label, request_received_at) in [
            ("fresh", Instant::now() + Duration::from_secs(3600)),
            (
                "aged",
                Instant::now()
                    .checked_sub(Duration::from_secs(1))
                    .unwrap_or_else(Instant::now),
            ),
        ] {
            let gate_lease = lease();
            let probe_calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let probe_calls_c = Arc::clone(&probe_calls);
            let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |_, _| {
                probe_calls_c.fetch_add(1, Ordering::Relaxed);
                LivenessProbeOutcome::Alive
            });
            let running = Arc::new(AtomicBool::new(true));
            let shutdown = Arc::new(ShutdownFlag::new());
            let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let (entered_tx, entered_rx) = std::sync::mpsc::channel();

            let held = gate_lease.lock().unwrap();
            let send_lease = gate_lease.clone();
            let running_c = Arc::clone(&running);
            let shutdown_c = Arc::clone(&shutdown);
            let sent_c = Arc::clone(&sent);
            let publish = std::thread::spawn(move || {
                let mut checked = false;
                entered_tx.send(()).unwrap();
                send_after_liveness_check(
                    &send_lease,
                    None,
                    None,
                    Some(&probe),
                    request_received_at,
                    &mut checked,
                    &running_c,
                    Some(&shutdown_c),
                    None,
                    None,
                    &mut || {
                        sent_c.fetch_add(1, Ordering::Relaxed);
                    },
                )
            });

            entered_rx.recv().unwrap();
            shutdown.request();
            drop(held);

            let outcome = publish.join().unwrap();
            assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted), "{label}");
            assert_eq!(
                sent.load(Ordering::Relaxed),
                0,
                "{label}: first gate must not send when shutdown sets under lock"
            );
            assert_eq!(
                probe_calls.load(Ordering::Relaxed),
                0,
                "{label}: first gate must not probe when shutdown sets under lock"
            );
        }

        // 3. Post-probe gate: shutdown set after probe completes and before second lock take.
        {
            let gate_lease = lease();
            let probe_entered = Arc::new(std::sync::Barrier::new(2));
            let probe_release = Arc::new(std::sync::Barrier::new(2));
            let probe_returning = Arc::new(std::sync::Barrier::new(2));
            let probe_entered_c = Arc::clone(&probe_entered);
            let probe_release_c = Arc::clone(&probe_release);
            let probe_returning_c = Arc::clone(&probe_returning);
            let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |running, _| {
                probe_entered_c.wait();
                probe_release_c.wait();
                assert!(running.load(Ordering::Acquire));
                probe_returning_c.wait();
                LivenessProbeOutcome::Alive
            });
            let running = Arc::new(AtomicBool::new(true));
            let shutdown = Arc::new(ShutdownFlag::new());
            let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let request_received_at = Instant::now()
                .checked_sub(Duration::from_secs(1))
                .unwrap_or_else(Instant::now);

            let send_lease = gate_lease.clone();
            let running_c = Arc::clone(&running);
            let shutdown_c = Arc::clone(&shutdown);
            let sent_c = Arc::clone(&sent);
            let publish = std::thread::spawn(move || {
                let mut checked = false;
                send_after_liveness_check(
                    &send_lease,
                    None,
                    None,
                    Some(&probe),
                    request_received_at,
                    &mut checked,
                    &running_c,
                    Some(&shutdown_c),
                    None,
                    None,
                    &mut || {
                        sent_c.fetch_add(1, Ordering::Relaxed);
                    },
                )
            });

            probe_entered.wait();
            let held = gate_lease.lock().unwrap();
            probe_release.wait();
            probe_returning.wait();
            shutdown.request();
            drop(held);

            let outcome = publish.join().unwrap();
            assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
            assert_eq!(
                sent.load(Ordering::Relaxed),
                0,
                "post-probe gate must not send when shutdown sets under lock"
            );
        }
    }

    #[test]
    fn topic_publish_and_service_call_refuse_new_requests_when_shutdown_set() {
        let shutdown = Arc::new(ShutdownFlag::new());
        shutdown.request();
        let pub_verb = TopicPublishVerb::new(lease()).with_shutdown_flag(Arc::clone(&shutdown));
        let pub_err = pub_verb
            .execute(&json!({
                "topic": "/shutdown_unit/pub",
                "type": "std_msgs/msg/String",
                "message": "{\"data\": \"blocked\"}",
            }))
            .expect_err("topic-publish must refuse once shutdown is set");
        let pub_text = pub_err.to_string();
        assert_eq!(class_of(pub_err), "unavailable");
        assert!(
            pub_text.contains("the host is shutting down; refusing topic-publish"),
            "unexpected error: {pub_text}"
        );

        let svc_verb = ServiceCallVerb::new(lease()).with_shutdown_flag(shutdown);
        let svc_err = svc_verb
            .execute(&json!({
                "service": "/shutdown_unit/srv",
                "type": "std_srvs/srv/Trigger",
                "request": "{}",
            }))
            .expect_err("service-call must refuse once shutdown is set");
        let svc_text = svc_err.to_string();
        assert_eq!(class_of(svc_err), "unavailable");
        assert!(
            svc_text.contains("the host is shutting down; refusing service-call"),
            "unexpected error: {svc_text}"
        );
    }

    #[test]
    fn daemon_shutdown_gate_serializes_with_in_flight_send_and_blocks_queued_senders() {
        let gate_lease = lease();
        let gate = DaemonShutdownGate::new(gate_lease.clone());
        let flag = gate.flag();
        let running = Arc::new(AtomicBool::new(true));

        let (in_send_tx, in_send_rx) = std::sync::mpsc::channel();
        let (release_send_tx, release_send_rx) = std::sync::mpsc::channel();
        let first_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let first_sent_c = Arc::clone(&first_sent);
        let lease_first = gate_lease.clone();
        let flag_first = Arc::clone(&flag);
        let running_first = Arc::clone(&running);

        let first_sender = std::thread::spawn(move || {
            send_unless_blocked_if_running(
                &lease_first,
                None,
                None,
                &running_first,
                Some(&flag_first),
                None,
                None,
                &mut || {
                    in_send_tx.send(()).unwrap();
                    release_send_rx.recv().unwrap();
                    first_sent_c.fetch_add(1, Ordering::Relaxed);
                },
            )
        });

        // Sender 1 holds lease.lock() inside send().
        in_send_rx.recv().unwrap();

        let (shutdown_done_tx, shutdown_done_rx) = std::sync::mpsc::channel();
        let gate_bg = gate.clone();
        let shutdown_thread = std::thread::spawn(move || {
            let committed = gate_bg.signal();
            let _ = shutdown_done_tx.send(committed);
        });

        // Wait until gate.signal() has set the shutdown flag and is waiting on lease.lock().
        let wait_deadline = Instant::now() + Duration::from_secs(2);
        while !flag.is_requested() && Instant::now() < wait_deadline {
            std::thread::yield_now();
        }
        assert!(flag.is_requested(), "shutdown flag must be set");

        // While Sender 1 still holds lease.lock(), shutdown must NOT have committed yet.
        assert!(
            shutdown_done_rx
                .recv_timeout(Duration::from_millis(25))
                .is_err(),
            "shutdown must wait for the in-flight lock-guarded send before committing"
        );
        assert!(
            !gate.is_committed(),
            "shutdown must not mark committed while a send holds lease.lock()"
        );

        // Queue two more senders (direct gate and liveness-probe gate) while shutdown waits.
        let queued_direct_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let queued_direct_sent_c = Arc::clone(&queued_direct_sent);
        let lease_q1 = gate_lease.clone();
        let flag_q1 = Arc::clone(&flag);
        let running_q1 = Arc::clone(&running);
        let (q1_entered_tx, q1_entered_rx) = std::sync::mpsc::channel();
        let queued_direct = std::thread::spawn(move || {
            q1_entered_tx.send(()).unwrap();
            send_unless_blocked_if_running(
                &lease_q1,
                None,
                None,
                &running_q1,
                Some(&flag_q1),
                None,
                None,
                &mut || {
                    queued_direct_sent_c.fetch_add(1, Ordering::Relaxed);
                },
            )
        });

        let queued_probe_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let queued_probe_sent_c = Arc::clone(&queued_probe_sent);
        let queued_probe_calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let queued_probe_calls_c = Arc::clone(&queued_probe_calls);
        let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |_, _| {
            queued_probe_calls_c.fetch_add(1, Ordering::Relaxed);
            LivenessProbeOutcome::Alive
        });
        let lease_q2 = gate_lease.clone();
        let flag_q2 = Arc::clone(&flag);
        let running_q2 = Arc::clone(&running);
        let (q2_entered_tx, q2_entered_rx) = std::sync::mpsc::channel();
        let queued_probe = std::thread::spawn(move || {
            let mut checked = false;
            q2_entered_tx.send(()).unwrap();
            send_after_liveness_check(
                &lease_q2,
                None,
                None,
                Some(&probe),
                Instant::now()
                    .checked_sub(Duration::from_secs(1))
                    .unwrap_or_else(Instant::now),
                &mut checked,
                &running_q2,
                Some(&flag_q2),
                None,
                None,
                &mut || {
                    queued_probe_sent_c.fetch_add(1, Ordering::Relaxed);
                },
            )
        });

        q1_entered_rx.recv().unwrap();
        q2_entered_rx.recv().unwrap();
        std::thread::sleep(Duration::from_millis(5));

        // Release Sender 1: it completes before shutdown commits, and neither queued sender sends.
        release_send_tx.send(()).unwrap();

        assert_eq!(first_sender.join().unwrap(), Ok(SendGateOutcome::Sent));
        assert_eq!(first_sent.load(Ordering::Relaxed), 1);
        assert!(
            shutdown_done_rx
                .recv_timeout(Duration::from_secs(2))
                .unwrap(),
            "shutdown must commit once Sender 1 releases lease.lock()"
        );
        shutdown_thread.join().unwrap();
        assert!(gate.is_committed());

        assert_eq!(
            queued_direct.join().unwrap(),
            Err(LivenessProbeOutcome::Interrupted)
        );
        assert_eq!(queued_direct_sent.load(Ordering::Relaxed), 0);
        assert_eq!(
            queued_probe.join().unwrap(),
            Err(LivenessProbeOutcome::Interrupted)
        );
        assert_eq!(queued_probe_sent.load(Ordering::Relaxed), 0);
        assert_eq!(queued_probe_calls.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn daemon_shutdown_gate_between_check_and_send_blocks_all_send_paths() {
        // 1. Direct send gate (service-call and no-probe topic-publish) after shutdown commits.
        {
            let gate_lease = lease();
            let gate = DaemonShutdownGate::new(gate_lease.clone());
            let flag = gate.flag();
            let running = AtomicBool::new(true);
            let mut sent = 0usize;

            assert!(!is_shutting_down(Some(&flag)));
            assert!(gate.signal());
            assert!(gate.is_committed());

            let outcome = send_unless_blocked_if_running(
                &gate_lease,
                None,
                None,
                &running,
                Some(&flag),
                None,
                None,
                &mut || sent += 1,
            );
            assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
            assert_eq!(sent, 0);
        }

        // 2. Post-probe send path: shutdown commits after liveness probe returns Alive,
        // right before the second lock-guarded send.
        {
            let gate_lease = lease();
            let gate = DaemonShutdownGate::new(gate_lease.clone());
            let flag = gate.flag();
            let running = AtomicBool::new(true);
            let mut sent = 0usize;
            let mut checked = false;
            let gate_in_probe = gate.clone();
            let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |running, _| {
                assert!(running.load(Ordering::Acquire));
                assert!(gate_in_probe.signal());
                LivenessProbeOutcome::Alive
            });
            let aged = Instant::now()
                .checked_sub(Duration::from_secs(1))
                .unwrap_or_else(Instant::now);

            let outcome = send_after_liveness_check(
                &gate_lease,
                None,
                None,
                Some(&probe),
                aged,
                &mut checked,
                &running,
                Some(&flag),
                None,
                None,
                &mut || sent += 1,
            );
            assert!(checked, "liveness probe must have run before shutdown");
            assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
            assert_eq!(
                sent, 0,
                "post-probe send must not run when shutdown commits between probe and send"
            );
        }

        // 3. End-to-end TopicPublishVerb (single-shot and repeating): shutdown commits
        // inside the aged liveness probe, between admission/probe and the final send.
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let caller = CallerIdentity::verified("desk-shutdown-gate");
        for (times, rate_hz, suffix) in [(1u64, None, "single"), (5u64, Some(50.0), "repeat")] {
            let topic = format!("/shutdown_gate/{suffix}_{}", std::process::id());
            let sub = manager
                .create_subscriber(&topic)
                .expect("create_subscriber");
            let gate_lease = lease();
            let gate = DaemonShutdownGate::new(gate_lease.clone());
            let gate_in_probe = gate.clone();
            let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |_, _| {
                assert!(gate_in_probe.signal());
                LivenessProbeOutcome::Alive
            });
            let verb = TopicPublishVerb::new(gate_lease)
                .with_transport(Arc::clone(&manager))
                .with_shutdown_flag(gate.flag());
            let ctx = ExecutionContext {
                request_read_at: Some(
                    Instant::now()
                        .checked_sub(Duration::from_secs(1))
                        .unwrap_or_else(Instant::now),
                ),
                cancel: None,
                liveness_probe: Some(probe),
            };
            let mut args = json!({
                "topic": topic,
                "type": "std_msgs/msg/String",
                "message": "{\"data\": \"must-not-send\"}",
                "times": times,
                "wait_subscribers_s": 0.0,
            });
            if let Some(hz) = rate_hz {
                args["rate_hz"] = json!(hz);
            }
            let err = verb
                .execute_with_context(&caller, &args, &ctx)
                .expect_err("topic-publish must abort when shutdown commits before send");
            let text = err.to_string();
            assert_eq!(class_of(err), "unavailable");
            assert!(
                text.contains(&format!(
                    "the host is shutting down after 0 of {times} frames"
                )),
                "unexpected error for times={times}: {text}"
            );
            let mut received = 0usize;
            let _ = sub.try_receive(|_| received += 1);
            assert_eq!(
                received, 0,
                "zero frames may be published for times={times} after shutdown commits"
            );
        }
    }

    #[test]
    fn daemon_shutdown_gate_wait_is_bounded_and_keeps_estop_working() {
        let gate_lease = lease();
        let gate = DaemonShutdownGate::new(gate_lease.clone());
        let flag = gate.flag();

        let held = gate_lease.lock().unwrap();
        let start = Instant::now();
        let gate_bg = gate.clone();
        let committed =
            std::thread::spawn(move || gate_bg.signal_within(Duration::from_millis(20)))
                .join()
                .unwrap();
        let elapsed = start.elapsed();

        assert!(
            !committed,
            "signal_within must return false when lease.lock() stays held past its bound"
        );
        assert!(
            elapsed < Duration::from_millis(250),
            "shutdown wait must stay bounded, took {elapsed:?}"
        );
        assert!(
            flag.is_requested(),
            "shutdown flag must still be set even if the lock wait timed out"
        );
        assert!(!gate.is_committed());
        drop(held);

        // Even after a timed-out wait, no subsequent send can proceed.
        let running = AtomicBool::new(true);
        let mut sent = 0usize;
        let outcome = send_unless_blocked_if_running(
            &gate_lease,
            None,
            None,
            &running,
            Some(&flag),
            None,
            None,
            &mut || sent += 1,
        );
        assert_eq!(outcome, Err(LivenessProbeOutcome::Interrupted));
        assert_eq!(sent, 0);

        // A second signal commits cleanly under the now-free lock.
        assert!(gate.signal());
        assert!(gate.is_committed());

        // engage-estop continues to work after shutdown commits.
        let _ = gate_lease.engage_in_memory("operator-during-shutdown");
        assert!(
            gate_lease.holds(),
            "engage-estop must remain usable during daemon shutdown"
        );
    }

    #[test]
    fn topic_publish_under_lock_live_cancel_post_probe_reports_connection_closed() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let gate_lease = lease();
        let cancel = Arc::new(AtomicBool::new(false));
        let probe_entered = Arc::new(std::sync::Barrier::new(2));
        let probe_release = Arc::new(std::sync::Barrier::new(2));
        let probe_returning = Arc::new(std::sync::Barrier::new(2));
        let probe_entered_c = Arc::clone(&probe_entered);
        let probe_release_c = Arc::clone(&probe_release);
        let probe_returning_c = Arc::clone(&probe_returning);
        let probe: cerud::verbs::ClientLivenessProbe = Arc::new(move |running, _| {
            probe_entered_c.wait();
            probe_release_c.wait();
            assert!(
                running.load(Ordering::Acquire),
                "running should stay true while probe completes"
            );
            probe_returning_c.wait();
            LivenessProbeOutcome::Alive
        });
        let ctx = ExecutionContext {
            cancel: Some(Arc::clone(&cancel)),
            liveness_probe: Some(probe),
            request_read_at: Instant::now().checked_sub(Duration::from_secs(1)),
        };
        let topic = format!("/live_cancel_post_probe_{}", std::process::id());
        let sub = manager
            .create_subscriber(&topic)
            .expect("subscriber attaches");
        let verb = TopicPublishVerb::new(gate_lease.clone()).with_transport(Arc::clone(&manager));
        let caller = CallerIdentity::verified("desk-live-cancel");
        let worker = std::thread::spawn(move || {
            verb.execute_with_context(
                &caller,
                &json!({
                    "topic": topic,
                    "type": "std_msgs/String",
                    "message": {"data": "never"},
                    "times": 1,
                    "wait_subscribers_s": 0.0,
                }),
                &ctx,
            )
        });

        probe_entered.wait();
        let held = gate_lease.lock().unwrap();
        probe_release.wait();
        probe_returning.wait();
        cancel.store(true, Ordering::Release);
        drop(held);

        let err = worker
            .join()
            .unwrap()
            .expect_err("live cancel under post-probe lock must refuse publish");
        let text = err.to_string();
        assert_eq!(class_of(err), "unavailable");
        assert!(
            text.contains("Nothing was published because the client connection closed."),
            "expected connection-closed error, got: {text}"
        );
        let mut received = 0usize;
        while sub.try_receive(|_| received += 1).expect("try_receive") > 0 {}
        assert_eq!(received, 0, "no frame may be delivered after live cancel");
    }

    #[test]
    #[serial_test::serial]
    fn remote_publish_errors_from_this_change_never_contain_two_consecutive_spaces() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let caller = CallerIdentity::verified("desk-spaces");
        let pid = std::process::id();
        let mut texts: Vec<String> = Vec::new();

        // Refusal, with and without a rate, and spans printed in ms and s.
        let verb = TopicPublishVerb::new(lease()).with_transport(Arc::clone(&manager));
        for args in [
            json!({"topic": "/x", "type": "std_msgs/String", "times": 200, "rate_hz": 10.0}),
            json!({"topic": "/x", "type": "std_msgs/String", "times": 2}),
            json!({"topic": "/x", "type": "std_msgs/String", "times": 7, "rate_hz": 10.0}),
            json!({"topic": "/x", "type": "std_msgs/String", "times": 6, "rate_hz": 9.5}),
            json!({"topic": "/x", "type": "std_msgs/String", "times": 100, "rate_hz": 0.5}),
        ] {
            texts.push(verb.execute(&args).expect_err("over 500 ms").to_string());
        }
        for (times, rate) in [(2u64, 1.0f64), (7, 10.0), (3, 0.0000001)] {
            texts.push(
                remote_publish_span_refusal(
                    times,
                    Some(rate),
                    first_to_last_span(times, Some(rate)),
                )
                .to_string(),
            );
        }
        texts.push(remote_publish_span_refusal(2, None, first_to_last_span(2, None)).to_string());

        // Slow run, some frames sent, on both transports.
        for injected in [true, false] {
            let mut slow =
                TopicPublishVerb::new(lease()).with_post_send_delay(Duration::from_millis(220));
            if injected {
                slow = slow.with_transport(Arc::clone(&manager));
            }
            texts.push(
                slow.execute(&json!({
                    "topic": format!("/spaces_slow_{injected}_{pid}"),
                    "type": "std_msgs/String",
                    "message": {"data": "slow"},
                    "times": 6,
                    "rate_hz": 20.0,
                    "wait_subscribers_s": 0.0,
                }))
                .expect_err("slow run stops")
                .to_string(),
            );
        }

        // Connection already closed before the request runs.
        let closed = ExecutionContext {
            cancel: Some(Arc::new(AtomicBool::new(true))),
            liveness_probe: None,
            request_read_at: None,
        };
        texts.push(
            verb.execute_with_context(
                &caller,
                &json!({
                    "topic": format!("/spaces_closed_{pid}"),
                    "type": "std_msgs/String",
                    "message": {"data": "x"},
                    "times": 1,
                }),
                &closed,
            )
            .expect_err("closed connection publishes nothing")
            .to_string(),
        );

        // Connection closed mid-publish, after some frames went out.
        let cancel = Arc::new(AtomicBool::new(false));
        let trigger = Arc::clone(&cancel);
        let mid = ExecutionContext {
            cancel: Some(cancel),
            liveness_probe: None,
            request_read_at: None,
        };
        let mid_topic = format!("/spaces_closed_mid_{pid}");
        let sub = manager
            .create_subscriber(&mid_topic)
            .expect("subscriber attaches");
        let mid_verb = TopicPublishVerb::new(lease()).with_transport(Arc::clone(&manager));
        let mid_args = json!({
            "topic": mid_topic,
            "type": "std_msgs/String",
            "message": {"data": "x"},
            "times": 6,
            "rate_hz": 10.0,
            "wait_subscribers_s": 0.0,
        });
        let mid_caller = caller.clone();
        let worker =
            std::thread::spawn(move || mid_verb.execute_with_context(&mid_caller, &mid_args, &mid));
        let first_frame_deadline = Instant::now() + Duration::from_secs(5);
        let mut saw_first = false;
        while Instant::now() < first_frame_deadline {
            if sub.try_receive(|_| {}).expect("try_receive") > 0 {
                saw_first = true;
                break;
            }
            if worker.is_finished() {
                break;
            }
            std::thread::yield_now();
        }
        assert!(
            saw_first,
            "mid-publish cancel must wait until the first frame is published"
        );
        trigger.store(true, Ordering::Release);
        let mid_text = worker
            .join()
            .unwrap()
            .expect_err("close mid-publish stops")
            .to_string();
        assert!(
            mid_text.contains("the publish was stopped after ")
                && mid_text.contains("because the client connection closed"),
            "expected a mid-publish connection-closed error, got: {mid_text}"
        );
        texts.push(mid_text);

        // Client liveness not confirmed after an aged wait.
        let unconfirmed = ExecutionContext {
            cancel: None,
            liveness_probe: Some(Arc::new(|_, _| LivenessProbeOutcome::Unconfirmed)),
            request_read_at: None,
        };
        texts.push(
            verb.execute_with_context(
                &caller,
                &json!({
                    "topic": format!("/spaces_unconfirmed_{pid}"),
                    "type": "std_msgs/String",
                    "message": {"data": "x"},
                    "times": 1,
                    "wait_subscribers_s": 0.15,
                }),
                &unconfirmed,
            )
            .expect_err("unconfirmed probe publishes nothing")
            .to_string(),
        );

        assert!(texts.len() >= 12, "expected every error path: {texts:?}");
        for text in &texts {
            assert!(
                !text.contains("  "),
                "user-facing error contains two consecutive spaces: {text:?}"
            );
        }
    }

    #[test]
    #[cfg_attr(
        target_os = "macos",
        ignore = "real-time pacing depends on sleep wakeups, which GitHub's macOS runners delay by tens of ms; runs on Linux"
    )]
    #[serial_test::serial]
    fn frames_after_a_slow_client_probe_keep_their_rate_on_both_transports() {
        let pid = std::process::id();
        for injected in [true, false] {
            let manager = if injected {
                cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                    .expect("init transport manager")
            } else {
                cerulion_core::TransportManager::get_or_init().expect("process transport")
            };
            let topic = format!("/probe_pacing_{injected}_{pid}");
            let arrivals: Arc<Mutex<Vec<Instant>>> = Arc::new(Mutex::new(Vec::new()));
            let done = Arc::new(AtomicBool::new(false));
            // No subscriber at first, so the 600 ms subscriber wait runs on and
            // the request is older than 100 ms when the first frame would go
            // out. The subscriber attaches 300 ms in, during that wait.
            let reader = {
                let manager = Arc::clone(&manager);
                let topic = topic.clone();
                let arrivals = Arc::clone(&arrivals);
                let done = Arc::clone(&done);
                std::thread::spawn(move || {
                    std::thread::sleep(Duration::from_millis(300));
                    let sub = manager
                        .create_subscriber(&topic)
                        .expect("subscriber attaches");
                    while !done.load(Ordering::Acquire) {
                        let _ = sub.try_receive(|_| {
                            arrivals.lock().unwrap().push(Instant::now());
                        });
                        std::thread::sleep(Duration::from_millis(1));
                    }
                })
            };

            let probe_calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let probe_calls_c = Arc::clone(&probe_calls);
            let ctx = ExecutionContext {
                cancel: None,
                liveness_probe: Some(Arc::new(move |_, _| {
                    probe_calls_c.fetch_add(1, Ordering::Relaxed);
                    std::thread::sleep(Duration::from_millis(400));
                    LivenessProbeOutcome::Alive
                })),
                request_read_at: None,
            };
            let mut verb = TopicPublishVerb::new(lease());
            if injected {
                verb = verb.with_transport(Arc::clone(&manager));
            }
            let caller = CallerIdentity::verified("desk-pacing");
            let out = verb
                .execute_with_context(
                    &caller,
                    &json!({
                        "topic": topic,
                        "type": "std_msgs/String",
                        "message": {"data": "pace"},
                        "times": 6,
                        "rate_hz": 10.0,
                        "wait_subscribers_s": 0.6,
                    }),
                    &ctx,
                )
                .unwrap_or_else(|e| panic!("injected={injected}: publish failed: {e}"));
            assert_eq!(out["frames"], 6, "injected={injected}");
            assert_eq!(
                probe_calls.load(Ordering::Relaxed),
                1,
                "injected={injected}: the slow probe must run once"
            );

            let deadline = Instant::now() + Duration::from_secs(2);
            while arrivals.lock().unwrap().len() < 6 && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(5));
            }
            done.store(true, Ordering::Release);
            reader.join().unwrap();
            let at = arrivals.lock().unwrap().clone();
            assert_eq!(
                at.len(),
                6,
                "injected={injected}: subscriber saw {}",
                at.len()
            );
            let gaps: Vec<u128> = at
                .windows(2)
                .map(|w| w[1].duration_since(w[0]).as_millis())
                .collect();
            let span = at[5].duration_since(at[0]).as_millis();
            eprintln!("injected={injected} gaps_ms={gaps:?} first_to_last_ms={span}");
            for (i, gap) in gaps.iter().enumerate() {
                assert!(
                    (60..=160).contains(gap),
                    "injected={injected}: gap {i} was {gap} ms, expected about 100 ms (gaps {gaps:?})"
                );
            }
            assert!(
                (400..=650).contains(&span),
                "injected={injected}: first-to-last was {span} ms, expected about 500 ms"
            );
        }
    }

    /// Runs one exact-500 ms request (6 messages at 10 Hz) on the controlled
    /// cut-off clock, which moves by `step` after each sent frame but the last,
    /// by `before_first` before the first frame and by `after_last` after the
    /// last. Returns the verb result.
    fn cutoff_clock_request(
        manager: &Arc<cerulion_core::TransportManager>,
        injected: bool,
        label: &str,
        step: Duration,
        before_first: Duration,
        after_last: Duration,
    ) -> CerudResult<serde_json::Value> {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let topic = format!(
            "/cutoff_clock_{label}_{injected}_{}_{n}",
            std::process::id()
        );
        let sub_manager = if injected {
            Arc::clone(manager)
        } else {
            cerulion_core::TransportManager::get_or_init().expect("process transport")
        };
        // A separate subscriber, attached before the request, so no subscriber
        // wait runs and frames have somewhere to go.
        let _sub = sub_manager
            .create_subscriber(&topic)
            .expect("subscriber attaches");
        let mut verb = TopicPublishVerb::new(lease())
            .with_cutoff_clock(CutoffTestClock::new(), step)
            .with_cutoff_edges(before_first, after_last);
        if injected {
            verb = verb.with_transport(Arc::clone(manager));
        }
        verb.execute(&json!({
            "topic": topic,
            "type": "std_msgs/String",
            "message": {"data": "clock"},
            "times": 6,
            "rate_hz": 10.0,
            "wait_subscribers_s": 0.0,
        }))
    }

    #[test]
    #[serial_test::serial]
    fn controlled_clock_exact_500ms_request_is_allowed_and_finishes_on_both_transports() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        for injected in [true, false] {
            // 5 gaps of 100 ms: first to last is exactly 500 ms.
            let out = cutoff_clock_request(
                &manager,
                injected,
                "exact",
                Duration::from_millis(100),
                Duration::ZERO,
                Duration::ZERO,
            )
            .unwrap_or_else(|e| panic!("injected={injected}: exact 500 ms must finish: {e}"));
            assert_eq!(out["frames"], 6, "injected={injected}");
        }
    }

    #[test]
    #[serial_test::serial]
    fn controlled_clock_span_over_500ms_but_under_550ms_finishes_on_both_transports() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        for injected in [true, false] {
            // 5 gaps of 109 ms: first to last is 545 ms, over 500 and under 550.
            let out = cutoff_clock_request(
                &manager,
                injected,
                "under",
                Duration::from_millis(109),
                Duration::ZERO,
                Duration::ZERO,
            )
            .unwrap_or_else(|e| {
                panic!("injected={injected}: a 545 ms span must finish under the 550 ms stop: {e}")
            });
            assert_eq!(out["frames"], 6, "injected={injected}");
        }
    }

    #[test]
    #[serial_test::serial]
    fn controlled_clock_span_just_past_550ms_stops_with_the_sent_count_on_both_transports() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        for injected in [true, false] {
            // 111 ms per gap. Frame 5 goes out at 4 x 111 = 444 ms, and the
            // clock then reads 5 x 111 = 555 ms, just past the 550 ms stop, so
            // frame 6 is not sent.
            let err = cutoff_clock_request(
                &manager,
                injected,
                "over",
                Duration::from_millis(111),
                Duration::ZERO,
                Duration::ZERO,
            )
            .expect_err("a span past 550 ms must stop before the last message");
            let text = err.to_string();
            assert_eq!(class_of(err), "unavailable", "injected={injected}");
            // Frame 1 at 0, frame 2 at 111, frame 3 at 222, frame 4 at 333,
            // frame 5 at 444, then 555 ms before frame 6: stopped after 5.
            let expected =
                "the publish was stopped after 5 of 6 frames because it ran longer than 500 ms.";
            assert!(
                text.contains(expected),
                "injected={injected}: expected {expected:?}, got {text:?}"
            );
        }
    }

    #[test]
    #[serial_test::serial]
    fn controlled_clock_time_before_the_first_message_and_after_the_last_is_not_counted() {
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        for injected in [true, false] {
            // 5 s pass on the clock before the first frame (setup and the
            // subscriber wait) and 5 s after the last (the tail). Neither is
            // part of the first-to-last span, which stays 500 ms.
            let out = cutoff_clock_request(
                &manager,
                injected,
                "edges",
                Duration::from_millis(100),
                Duration::from_secs(5),
                Duration::from_secs(5),
            )
            .unwrap_or_else(|e| {
                panic!("injected={injected}: time before the first and after the last message must not count: {e}")
            });
            assert_eq!(out["frames"], 6, "injected={injected}");
        }
    }

    #[test]
    #[serial_test::serial]
    fn topic_publish_reports_success_when_shutdown_starts_after_final_frame_on_both_paths() {
        // 1. Default process-transport path (`publish::publish_message_gated`):
        // signal shutdown during the real 500 ms post-send linger after the
        // only requested frame has already reached the subscriber.
        {
            let process_mgr =
                cerulion_core::TransportManager::get_or_init().expect("process transport");
            let topic = format!("/shutdown_post_send_linger_{}", std::process::id());
            let sub = process_mgr
                .create_subscriber(&topic)
                .expect("create_subscriber");
            let shutdown = Arc::new(ShutdownFlag::new());
            let verb = TopicPublishVerb::new(lease()).with_shutdown_flag(Arc::clone(&shutdown));
            let topic_for_pub = topic.clone();
            let handle = std::thread::spawn(move || {
                verb.execute(&json!({
                    "topic": topic_for_pub,
                    "type": "std_msgs/msg/String",
                    "message": "{\"data\": \"final\"}",
                    "times": 1,
                    "wait_subscribers_s": 2.0,
                }))
            });

            let wait_deadline = Instant::now() + Duration::from_secs(5);
            let mut received = 0usize;
            while received == 0 && Instant::now() < wait_deadline {
                let _ = sub.try_receive(|_| received += 1);
                if received == 0 {
                    std::thread::sleep(Duration::from_millis(2));
                }
            }
            assert_eq!(
                received, 1,
                "subscriber must receive the final frame before shutdown starts"
            );

            // Signal shutdown while publish_message_gated is in its post-send linger.
            let signaled_at = Instant::now();
            shutdown.request();

            let out = handle
                .join()
                .unwrap()
                .expect("completed publish interrupted during post-send linger must succeed");
            let after_signal = signaled_at.elapsed();
            assert_eq!(out["frames"], 1);
            assert_eq!(out["subscribers"], 1);
            assert_eq!(out["skipped"], 0);
            assert!(
                after_signal < Duration::from_millis(400),
                "shutdown should cut the 500 ms post-send linger short (took {after_signal:?})"
            );
        }

        // 2. Injected-transport path (`publish_on_manager`): signal shutdown
        // immediately after the final frame is sent and hold until the watcher
        // observes Stop::Shutdown before returning.
        {
            let manager =
                cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                    .expect("init transport manager");
            let topic = format!("/shutdown_post_send_mgr_{}", std::process::id());
            let sub = manager
                .create_subscriber(&topic)
                .expect("create_subscriber");
            let shutdown = Arc::new(ShutdownFlag::new());
            let shutdown_hook = Arc::clone(&shutdown);
            let verb = TopicPublishVerb::new(lease())
                .with_transport(Arc::clone(&manager))
                .with_shutdown_flag(Arc::clone(&shutdown))
                .with_after_last_send(Arc::new(move || {
                    shutdown_hook.request();
                    std::thread::sleep(ESTOP_POLL * 4);
                }));

            let out = verb
                .execute(&json!({
                    "topic": topic,
                    "type": "std_msgs/msg/String",
                    "message": "{\"data\": \"final\"}",
                    "times": 2,
                    "rate_hz": 50.0,
                    "wait_subscribers_s": 2.0,
                }))
                .expect("completed publish on publish_on_manager must succeed when shutdown starts after last frame");
            assert_eq!(out["frames"], 2);
            assert_eq!(out["subscribers"], 1);
            assert_eq!(out["skipped"], 0);

            let mut received = 0usize;
            let _ = sub.try_receive(|_| received += 1);
            assert_eq!(received, 2);
        }
    }

    #[test]
    #[serial_test::serial]
    fn topic_publish_partial_publish_returns_shutdown_error_on_both_paths() {
        let injected_mgr =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        let process_mgr =
            cerulion_core::TransportManager::get_or_init().expect("process transport");

        for injected in [true, false] {
            let topic = format!("/shutdown_partial_{injected}_{}", std::process::id());
            let sub = if injected {
                injected_mgr.create_subscriber(&topic)
            } else {
                process_mgr.create_subscriber(&topic)
            }
            .expect("create_subscriber");

            let shutdown = Arc::new(ShutdownFlag::new());
            let mut verb = TopicPublishVerb::new(lease()).with_shutdown_flag(Arc::clone(&shutdown));
            if injected {
                verb = verb.with_transport(Arc::clone(&injected_mgr));
            }
            let topic_for_pub = topic.clone();
            let handle = std::thread::spawn(move || {
                verb.execute(&json!({
                    "topic": topic_for_pub,
                    "type": "std_msgs/msg/String",
                    "message": "{\"data\": \"partial\"}",
                    "times": 10,
                    "rate_hz": 25.0,
                    "wait_subscribers_s": 2.0,
                }))
            });

            let wait_deadline = Instant::now() + Duration::from_secs(5);
            let mut received = 0usize;
            while received == 0 && Instant::now() < wait_deadline {
                let _ = sub.try_receive(|_| received += 1);
                if received == 0 {
                    std::thread::sleep(Duration::from_millis(2));
                }
            }
            assert!(
                received >= 1,
                "injected={injected}: subscriber must receive at least one frame before shutdown"
            );

            shutdown.request();

            let err = handle
                .join()
                .unwrap()
                .expect_err("partial publish interrupted by shutdown must return an error");
            let text = err.to_string();
            assert_eq!(class_of(err), "unavailable", "injected={injected}");
            assert!(
                text.contains("the host is shutting down after ") && text.contains(" of 10 frames"),
                "injected={injected}: unexpected error: {text}"
            );
            let after_prefix = text
                .split("the host is shutting down after ")
                .nth(1)
                .expect("prefix present");
            let reported_sent: u64 = after_prefix
                .split(" of 10 frames")
                .next()
                .expect("suffix present")
                .parse()
                .expect("sent count is an integer");
            assert!(
                (1..10).contains(&reported_sent),
                "injected={injected}: expected partial count in 1..10, got {reported_sent}"
            );

            // Drain any frames already queued before execute returned, then prove no more arrive.
            let _ = sub.try_receive(|_| {});
            std::thread::sleep(Duration::from_millis(60));
            let mut after_return = 0usize;
            let _ = sub.try_receive(|_| after_return += 1);
            assert_eq!(
                after_return, 0,
                "injected={injected}: no frames may arrive after shutdown aborted publish"
            );
        }
    }
}
