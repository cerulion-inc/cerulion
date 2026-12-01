// SPDX-License-Identifier: AGPL-3.0-only
//! The journal: the one place tool calls enter the graph.
//!
//! A std thread owns the transport ports (they stay on the thread that made
//! them): one publisher on the manifest's calls topic, one subscriber on its
//! results topic, and one subscriber per `robot://state/{name}` topic. Every
//! frame is a `std_msgs/String` holding JSON.
//!
//! A call is published as `{"call_id", "tool", "args"}`, plus `"caller"` when a
//! remote caller is in scope ([`crate::caller`]). The graph answers on
//! the results topic with a JSON object carrying the same `call_id`. The
//! thread never blocks on an answer: it keeps every published call in a
//! pending table, reads EVERY frame on the results topic in arrival order, and
//! completes the call whose `call_id` a frame carries. A frame that matches no
//! pending call is dropped.
//!
//! Requests arrive on two queues. The urgent queue carries the e-stop and is
//! read before the normal queue on every pass of the loop, and drained again
//! after a normal request is taken and before it is published, so an e-stop
//! frame is published within one pass (about a millisecond) whatever else is
//! pending. A latch-gated call (every mutating tool) is published only while
//! the shared e-stop latch is clear; the check runs immediately before the
//! publish. A latch-gated call whose caller stopped waiting is never
//! published. Under RCP 2 the driver's `hold`, `estop` and `estop_clear`
//! also ride the urgent queue, so none waits behind a slow call or a move;
//! `move_joints` rides the normal queue. An arm command other than a stop is
//! answered [`JournalError::Cancelled`] and not published once its caller is
//! gone or its MCP request is cancelled, read when the journal takes it; a
//! clear that a newer stop overtook is answered [`JournalError::Overtaken`]
//! and not published.
//!
//! Because the calls topic is an input the graph consumes, a `--record` bag
//! holds every published call, and `cerulion bag play --resim all --verify`
//! re-injects them and recomputes the answers.

use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use cerulion_core::message::ShmMessage;
use cerulion_core::transport::egress_scope::RemoteTopicLease;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{CerulionPublisher, CerulionSubscriber, TransportManager};
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::Value;
use tokio::sync::oneshot;

use crate::manifest::{JournalConfig, StateResource};
use crate::RcpdError;

/// The largest call frame the publisher can carry, bytes.
pub const MAX_CALL_BYTES: u32 = 64 * 1024;

/// The largest serialized call (`{"call_id", "tool", "args"}`) accepted for
/// publishing, bytes: [`MAX_CALL_BYTES`] less room for the wire header and
/// the string's offset table.
pub const MAX_CALL_JSON_BYTES: usize = MAX_CALL_BYTES as usize - 1024;

/// How long the loop sleeps when nothing is queued or pending.
const IDLE: Duration = Duration::from_millis(1);
pub(crate) const DRIVER_OBSERVATION: &str = "\0driver.observation";
pub(crate) const DISCOVERY_POSES: &str = "\0discovery.poses";
pub(crate) const DRIVER_FRESHNESS: Duration = Duration::from_secs(1);
// Keep enough recent samples to join a slower camera stream to driver time.
const DRIVER_HISTORY: usize = 64;

/// Why a journaled call produced no answer.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum JournalError {
    /// The graph did not answer within the tool's timeout. The call WAS
    /// published, so the graph may still act on it.
    #[error("no answer on {topic} within {timeout_ms} ms")]
    Timeout {
        /// The results topic.
        topic: String,
        /// The timeout that lapsed.
        timeout_ms: u64,
    },
    /// The call could not be published.
    #[error("publish on {topic} failed: {reason}")]
    Publish {
        /// The calls topic.
        topic: String,
        /// The transport's explanation.
        reason: String,
    },
    /// The e-stop latch closed before the call was published; it was not.
    #[error("the e-stop engaged before the call was published")]
    Estopped,
    /// The observation expired before dispatch; the call was not published.
    #[error("no driver observation received in the last second")]
    SourceStale,
    /// The MCP request was cancelled before dispatch; the call was not
    /// published.
    #[error("the request was cancelled before its command was published")]
    Cancelled,
    /// A newer stop engaged before the clear was dispatched; it was not
    /// published.
    #[error("a newer stop is pending")]
    Overtaken,
    /// A `hold` was queued after the move and before its dispatch; the move
    /// was not published.
    #[error("a hold queued after the move preempted it before it was published")]
    Fenced,
    /// The journal thread is gone.
    #[error("the journal thread stopped")]
    Stopped,
}

struct CallRequest {
    call_id: u64,
    frame: String,
    timeout: Duration,
    /// Publish even while the e-stop latch is closed (the e-stop itself, and
    /// read-only tools).
    bypass_latch: bool,
    remote_scope: Vec<cerulion_core::transport::egress_scope::RemoteTopicLease>,
    reply: oneshot::Sender<Result<Value, JournalError>>,
    arm: Option<ArmAdmission>,
}

#[derive(Debug)]
pub(crate) enum ArmLane {
    /// A move on an observation that `arrived`, queued when `stops.holds`
    /// read `fence`.
    Move {
        arrived: Instant,
        stops: Arc<Stops>,
        fence: u64,
    },
    Hold,
    Stop,
    /// A clear of the stop `generation` an observation that `arrived` showed,
    /// requested when `stops.engages` read `seen`.
    Clear {
        arrived: Instant,
        stops: Arc<Stops>,
        seen: u64,
        generation: u64,
    },
}

/// The daemon's stop counters, shared with the journal so a queued clear or
/// move is checked against them again when the journal takes it.
#[derive(Debug, Default)]
pub(crate) struct Stops {
    /// How many `hold` frames have been queued; a move queued under an older
    /// count is fenced.
    holds: AtomicU64,
    /// How many times `estop` has been called.
    pub(crate) engages: AtomicU64,
    /// How many driver `estop` calls that engaged the daemon latch have queued
    /// their frames.
    pub(crate) driver_stops_queued: AtomicU64,
    /// The newest stop generation sent to or acknowledged by the driver.
    pub(crate) stop_generation: AtomicU64,
}

impl Stops {
    /// Count a `hold` about to be queued; every move queued before it holds
    /// an older fence.
    pub(crate) fn queue_hold(&self) {
        self.holds.fetch_add(1, Ordering::SeqCst);
    }

    /// The fence a move queued now carries.
    pub(crate) fn hold_fence(&self) -> u64 {
        self.holds.load(Ordering::SeqCst)
    }

    /// Whether a `hold` was queued after a move that carries `fence`.
    fn fenced(&self, fence: u64) -> bool {
        self.hold_fence() != fence
    }

    /// Whether a stop overtook a clear of `generation` requested when
    /// `engages` read `seen`: an `estop` called or queued since, or a newer
    /// generation sent.
    pub(crate) fn overtake(&self, seen: u64, generation: u64) -> bool {
        self.engages.load(Ordering::SeqCst) != seen
            || self.driver_stops_queued.load(Ordering::SeqCst) != seen
            || generation < self.stop_generation.load(Ordering::SeqCst)
    }
}

/// Whether the MCP request behind an arm command was cancelled or dropped.
/// The journal reads it when it takes the command from its queue, so no
/// watcher task has to run first.
#[derive(Clone)]
pub(crate) struct Cancel(Arc<dyn Fn() -> bool + Send + Sync>);

impl Cancel {
    pub(crate) fn new(cancelled: impl Fn() -> bool + Send + Sync + 'static) -> Self {
        Self(Arc::new(cancelled))
    }

    pub(crate) fn is_cancelled(&self) -> bool {
        (self.0)()
    }
}

struct ArmAdmission {
    lane: ArmLane,
    cancel: Option<Cancel>,
    published: oneshot::Sender<()>,
}

pub(crate) struct ArmDispatch {
    published: oneshot::Receiver<()>,
    answer: oneshot::Receiver<Result<Value, JournalError>>,
}

impl ArmDispatch {
    pub(crate) async fn published(&mut self) -> bool {
        (&mut self.published).await.is_ok()
    }

    pub(crate) async fn answer(self) -> Result<Value, JournalError> {
        self.answer.await.map_err(|_| JournalError::Stopped)?
    }
}

/// The newest frame per state resource, plus a bounded driver history.
type NewestState = Arc<Mutex<BTreeMap<String, VecDeque<StateFrame>>>>;

#[derive(Clone)]
struct StateFrame {
    text: String,
    remotely_visible: bool,
    arrived: Instant,
    origin: u128,
    source_stamp_ns: Option<u64>,
    source_epoch: Instant,
}

// Index the raw frame here; the caller validates the matched observation.
#[derive(serde::Deserialize)]
struct ObservationStamp {
    observed_at_ns: u64,
}

pub(crate) fn captured_state_visible(
    producer_allowed: bool,
    origin: u128,
    publishers: &[cerulion_core::transport::TopicPublisherNode],
) -> bool {
    producer_allowed
        && publishers
            .iter()
            .any(|publisher| publisher.publisher == origin)
}

/// The handle async code uses to reach the journal thread.
#[derive(Clone)]
pub struct Journal {
    normal: mpsc::Sender<CallRequest>,
    urgent: mpsc::Sender<CallRequest>,
    state: NewestState,
    /// The topic of each state name, for a remote read's lease.
    state_topics: Arc<BTreeMap<String, String>>,
    manager: Arc<TransportManager>,
    config: JournalConfig,
}

impl std::fmt::Debug for Journal {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.debug_struct("Journal").finish_non_exhaustive()
    }
}

impl Journal {
    /// Open the ports on a new thread; returns once they exist. Normal calls
    /// are refused while `latch` is set.
    ///
    /// # Errors
    ///
    /// [`RcpdError::Transport`] when a port cannot be created,
    /// [`RcpdError::ObserverSpawn`] when the thread cannot start.
    pub fn spawn(
        manager: Arc<TransportManager>,
        config: JournalConfig,
        state: Vec<StateResource>,
        latch: Arc<AtomicBool>,
    ) -> Result<Self, RcpdError> {
        let (normal, normal_rx) = mpsc::channel();
        let (urgent, urgent_rx) = mpsc::channel();
        let newest: NewestState = Arc::new(Mutex::new(
            state
                .iter()
                .map(|s| (s.name.clone(), VecDeque::new()))
                .collect(),
        ));
        let state_topics = Arc::new(
            state
                .iter()
                .map(|s| (s.name.clone(), s.topic.clone()))
                .collect(),
        );
        let thread_newest = Arc::clone(&newest);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);
        let scope_manager = Arc::clone(&manager);
        let scope_config = config.clone();
        std::thread::Builder::new()
            .name(String::from("rcp-journal"))
            .spawn(move || {
                let ports = match Ports::open(&manager, &config, &state, latch, thread_newest) {
                    Ok(ports) => {
                        let _ = ready_tx.send(Ok(()));
                        ports
                    }
                    Err(e) => {
                        let _ = ready_tx.send(Err(e));
                        return;
                    }
                };
                ports.run(&urgent_rx, &normal_rx);
            })
            .map_err(RcpdError::ObserverSpawn)?;
        match ready_rx.recv() {
            Ok(Ok(())) => Ok(Self {
                normal,
                urgent,
                state: newest,
                state_topics,
                manager: scope_manager,
                config: scope_config,
            }),
            Ok(Err(e)) => Err(e),
            Err(_) => Err(RcpdError::Session {
                reason: String::from("the journal thread exited before opening its ports"),
            }),
        }
    }

    /// Admit a remote operation before its journal ports can reach the graph.
    pub fn remote_scope(
        &self,
    ) -> Result<
        Vec<cerulion_core::transport::egress_scope::RemoteTopicLease>,
        cerulion_core::TransportError,
    > {
        [&self.config.calls_topic, &self.config.results_topic]
            .into_iter()
            .map(|topic| self.manager.acquire_remote_topic_lease(topic))
            .collect()
    }

    /// The serialized frame for one call, as it will be published. Inside a
    /// [`crate::caller::scope`] the frame also carries `"caller"`.
    pub fn frame(call_id: u64, tool: &str, args: &Value) -> String {
        match crate::caller::remote() {
            Some(caller) => serde_json::json!({
                "call_id": call_id, "tool": tool, "args": args, "caller": caller
            })
            .to_string(),
            None => {
                serde_json::json!({ "call_id": call_id, "tool": tool, "args": args }).to_string()
            }
        }
    }

    /// Publish one call and wait for the graph's answer to it. A
    /// `latch_gated` call is not published while the e-stop latch is closed.
    ///
    /// # Errors
    ///
    /// [`JournalError`] when the call is not published or not answered.
    pub async fn call(
        &self,
        call_id: u64,
        frame: String,
        timeout: Duration,
        latch_gated: bool,
    ) -> Result<Value, JournalError> {
        self.call_with_scope(call_id, frame, timeout, latch_gated, Vec::new())
            .await
    }

    /// Keep remote admission in the queued request and pending answer, including cancellation.
    pub(crate) async fn call_with_scope(
        &self,
        call_id: u64,
        frame: String,
        timeout: Duration,
        latch_gated: bool,
        remote_scope: Vec<cerulion_core::transport::egress_scope::RemoteTopicLease>,
    ) -> Result<Value, JournalError> {
        Self::submit(
            &self.normal,
            call_id,
            frame,
            timeout,
            !latch_gated,
            remote_scope,
        )
        .await
    }

    /// Queue the e-stop call on the urgent queue, which is read ahead of
    /// everything else, latch or not. The call is queued when this returns;
    /// the returned future waits for the graph's answer.
    ///
    /// # Errors
    ///
    /// The future yields [`JournalError`] when the call is not published or
    /// not answered.
    pub fn urgent(
        &self,
        call_id: u64,
        frame: String,
        timeout: Duration,
    ) -> impl std::future::Future<Output = Result<Value, JournalError>> + Send + 'static {
        let (reply, answer) = oneshot::channel();
        let queued = self.urgent.send(CallRequest {
            call_id,
            frame,
            timeout,
            bypass_latch: true,
            remote_scope: Vec::new(),
            reply,
            arm: None,
        });
        async move {
            queued.map_err(|_| JournalError::Stopped)?;
            answer.await.map_err(|_| JournalError::Stopped)?
        }
    }

    pub(crate) fn submit_arm(
        &self,
        call_id: u64,
        frame: String,
        timeout: Duration,
        lane: ArmLane,
        remote_scope: Vec<RemoteTopicLease>,
        cancel: Option<Cancel>,
    ) -> ArmDispatch {
        let queue = if matches!(lane, ArmLane::Move { .. }) {
            &self.normal
        } else {
            &self.urgent
        };
        let (reply, answer) = oneshot::channel();
        let (sent, published) = oneshot::channel();
        let bypass_latch = matches!(lane, ArmLane::Stop | ArmLane::Clear { .. });
        let _ = queue.send(CallRequest {
            call_id,
            frame,
            timeout,
            bypass_latch,
            remote_scope,
            reply,
            arm: Some(ArmAdmission {
                lane,
                cancel,
                published: sent,
            }),
        });
        ArmDispatch { published, answer }
    }

    pub(crate) fn has_driver(&self) -> bool {
        self.state
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .contains_key(DRIVER_OBSERVATION)
    }

    async fn submit(
        queue: &mpsc::Sender<CallRequest>,
        call_id: u64,
        frame: String,
        timeout: Duration,
        bypass_latch: bool,
        remote_scope: Vec<cerulion_core::transport::egress_scope::RemoteTopicLease>,
    ) -> Result<Value, JournalError> {
        let (reply, answer) = oneshot::channel();
        queue
            .send(CallRequest {
                call_id,
                frame,
                timeout,
                bypass_latch,
                remote_scope,
                reply,
                arm: None,
            })
            .map_err(|_| JournalError::Stopped)?;
        answer.await.map_err(|_| JournalError::Stopped)?
    }

    /// The newest frame seen on the state topic named `name`; `None` when the
    /// name is unknown or nothing has arrived yet.
    pub fn state(&self, name: &str) -> Option<String> {
        self.state_sample(name, false)
            .ok()
            .flatten()
            .map(|(text, _)| text)
    }

    /// Serve only state captured from an admitted live producer, even after it exits.
    pub fn remote_state(&self, name: &str) -> Result<Option<String>, String> {
        self.state_sample(name, true)
            .map(|sample| sample.map(|(text, _)| text))
    }

    /// The newest frame on the state topic `name` and when it arrived, for a
    /// remote caller that holds no lease of its own: the frame's producer was
    /// admitted when it was captured, and the topic admits remote access now
    /// (its lease is held across the read).
    pub(crate) fn remote_sample(&self, name: &str) -> Result<Option<(String, Instant)>, String> {
        let _lease = self.state_lease(name)?;
        self.state_sample(name, true)
    }

    fn state_lease(&self, name: &str) -> Result<Option<RemoteTopicLease>, String> {
        self.state_topics
            .get(name)
            .map(|topic| self.remote_lease(topic))
            .transpose()
    }

    pub(crate) fn driver_sample_at(
        &self,
        stamp_ns: u64,
        image_arrived: Instant,
        remote: bool,
    ) -> Result<Option<(String, Instant)>, String> {
        let _lease = if remote {
            self.state_lease(DRIVER_OBSERVATION)?
        } else {
            None
        };
        self.select_state(DRIVER_OBSERVATION, remote, |frame| {
            frame.source_stamp_ns == Some(stamp_ns) && frame.source_epoch <= image_arrived
        })
    }

    /// Remote admission on `topic` now, held while a remote read of it runs.
    pub(crate) fn remote_lease(&self, topic: &str) -> Result<RemoteTopicLease, String> {
        self.manager
            .acquire_remote_topic_lease(topic)
            .map_err(|error| error.to_string())
    }

    pub(crate) fn state_sample(
        &self,
        name: &str,
        remote: bool,
    ) -> Result<Option<(String, Instant)>, String> {
        self.select_state(name, remote, |_| true)
    }

    pub(crate) fn driver_history(&self, remote: bool) -> Result<Vec<(String, Instant)>, String> {
        let _lease = if remote {
            self.state_lease(DRIVER_OBSERVATION)?
        } else {
            None
        };
        let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        let Some(frames) = state.get(DRIVER_OBSERVATION) else {
            return Ok(Vec::new());
        };
        if remote && frames.iter().any(|frame| !frame.remotely_visible) {
            self.manager.record_remote_access_refusal();
            return Err("cached state belongs to an excluded or unavailable producer".into());
        }
        Ok(frames
            .iter()
            .map(|frame| (frame.text.clone(), frame.arrived))
            .collect())
    }

    fn select_state(
        &self,
        name: &str,
        remote: bool,
        matches: impl Fn(&StateFrame) -> bool,
    ) -> Result<Option<(String, Instant)>, String> {
        let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        match state
            .get(name)
            .and_then(|frames| frames.iter().rev().find(|frame| matches(frame)))
        {
            Some(frame) if remote && !frame.remotely_visible => {
                self.manager.record_remote_access_refusal();
                Err("cached state belongs to an excluded or unavailable producer".into())
            }
            frame => Ok(frame.map(|frame| (frame.text.clone(), frame.arrived))),
        }
    }

    /// Age the cached driver observation to exercise the freshness gate.
    #[cfg(feature = "test-helpers")]
    #[doc(hidden)]
    pub fn age_driver_observation_for_test(&self) {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        let frames = state
            .get_mut(DRIVER_OBSERVATION)
            .expect("configured driver observation");
        assert!(!frames.is_empty(), "cached driver observation");
        for frame in frames {
            frame.arrived = Instant::now() - DRIVER_FRESHNESS;
        }
    }
}

struct Pending {
    _remote_scope: Vec<cerulion_core::transport::egress_scope::RemoteTopicLease>,
    deadline: Instant,
    timeout: Duration,
    reply: oneshot::Sender<Result<Value, JournalError>>,
}

struct Ports {
    manager: Arc<TransportManager>,
    calls_topic: String,
    results_topic: String,
    calls: CerulionPublisher,
    results: CerulionSubscriber,
    state: Vec<(String, String, CerulionSubscriber)>,
    newest: NewestState,
    latch: Arc<AtomicBool>,
    pending: BTreeMap<u64, Pending>,
}

/// What [`Ports::publish`] does with one request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Gate {
    /// Publish the frame.
    Publish,
    /// Answer [`JournalError::Estopped`]; nothing is published.
    Refuse,
    /// The caller stopped waiting (its MCP request was cancelled); nothing is
    /// published or answered.
    Drop,
}

/// The gate for a request: a `bypass_latch` request (estop, read tools) is
/// always published. A latch-gated one is refused while `latch` is closed,
/// and dropped when `reply_closed` says its caller is gone. The latch is read
/// first: a latch seen open after an `estop_clear` opened it was opened after
/// that clear took `call_lock`, which a cancelled call had already released,
/// so the cancel is visible to `reply_closed`.
fn gate(bypass_latch: bool, latch: &AtomicBool, reply_closed: impl FnOnce() -> bool) -> Gate {
    if bypass_latch {
        Gate::Publish
    } else if latch.load(Ordering::SeqCst) {
        Gate::Refuse
    } else if reply_closed() {
        Gate::Drop
    } else {
        Gate::Publish
    }
}

/// What happens at dispatch to an arm command that passed [`gate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ArmGate {
    /// Publish the frame.
    Publish,
    /// Answer [`JournalError::Cancelled`]; nothing is published.
    Cancelled,
    /// Answer [`JournalError::Overtaken`]; nothing is published.
    Overtaken,
    /// Answer [`JournalError::Fenced`]; nothing is published.
    Fenced,
    /// Answer [`JournalError::SourceStale`]; nothing is published.
    Stale,
}

/// A stop always publishes. Any other arm command is refused once its caller
/// is gone or its request is cancelled; a clear is refused when a newer stop
/// overtook it, a move when a `hold` was queued after it; a move or clear is
/// refused when its observation arrived [`DRIVER_FRESHNESS`] or longer before
/// `now`.
fn arm_gate(lane: &ArmLane, caller_gone: bool, now: Instant) -> ArmGate {
    match lane {
        ArmLane::Stop => ArmGate::Publish,
        _ if caller_gone => ArmGate::Cancelled,
        ArmLane::Clear {
            stops,
            seen,
            generation,
            ..
        } if stops.overtake(*seen, *generation) => ArmGate::Overtaken,
        ArmLane::Move { stops, fence, .. } if stops.fenced(*fence) => ArmGate::Fenced,
        ArmLane::Move { arrived, .. } | ArmLane::Clear { arrived, .. }
            if now.saturating_duration_since(*arrived) >= DRIVER_FRESHNESS =>
        {
            ArmGate::Stale
        }
        _ => ArmGate::Publish,
    }
}

/// The smallest `std_msgs/String` payload a reader can be built over: the
/// fixed section plus one 8-byte offset table entry per variable field.
const MIN_STRING_PAYLOAD: usize = RosString::WIRE_FIXED_SIZE + 8 * RosString::VARIABLE_FIELD_COUNT;

/// The text of one `std_msgs/String` payload, or why it was dropped.
///
/// The generated reader asserts on a payload too short for its offset table
/// or not 8-byte aligned, so both are refused first; anything else the reader
/// panics on is caught, so a malformed frame from any local publisher costs
/// that frame, never the journal thread.
pub(crate) fn decode_string(payload: &[u8]) -> Result<String, String> {
    if payload.len() < MIN_STRING_PAYLOAD {
        return Err(format!(
            "payload of {} bytes is shorter than the {MIN_STRING_PAYLOAD} a String needs",
            payload.len()
        ));
    }
    if payload.as_ptr().align_offset(8) != 0 {
        return Err(String::from("payload is not 8-byte aligned"));
    }
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        RosString::build_reader(payload)
            .data()
            .map(str::to_owned)
            .map_err(|e| e.to_string())
    }))
    .unwrap_or_else(|_| Err(String::from("the reader refused the payload")))
}

/// Decode every frame queued on `subscriber`, oldest first.
pub(crate) fn drain_strings(subscriber: &CerulionSubscriber, topic: &str) -> Vec<String> {
    drain_stamped_strings(subscriber, topic)
        .into_iter()
        .map(|frame| frame.text)
        .collect()
}

/// One decoded `std_msgs/String` frame with its wire metadata.
#[derive(Debug, Clone)]
pub(crate) struct StampedString {
    /// The text.
    pub(crate) text: String,
    /// The wire timestamp (`timestamp_ns`) its publisher stamped.
    pub(crate) wire_ns: u64,
    /// Its publisher's id ([`cerulion_core::ReceivedMessage::origin`]).
    pub(crate) origin: u128,
}

/// Decode every frame queued on `subscriber`, oldest first, each with its
/// wire timestamp and its publisher's id.
pub(crate) fn drain_stamped_strings(
    subscriber: &CerulionSubscriber,
    topic: &str,
) -> Vec<StampedString> {
    let mut out = Vec::new();
    let read = subscriber.try_receive(|message| {
        if message.header().schema_hash != RosString::SCHEMA_HASH {
            tracing::warn!(topic, "dropped a frame that is not std_msgs/String");
            return;
        }
        match decode_string(message.payload()) {
            Ok(text) => out.push(StampedString {
                text,
                wire_ns: message.header().timestamp_ns,
                origin: message.origin(),
            }),
            Err(reason) => tracing::warn!(topic, %reason, "dropped a malformed frame"),
        }
    });
    if let Err(e) = read {
        tracing::warn!(topic, error = %e, "receive failed");
    }
    out
}

impl Ports {
    fn open(
        manager: &Arc<TransportManager>,
        config: &JournalConfig,
        state: &[StateResource],
        latch: Arc<AtomicBool>,
        newest: NewestState,
    ) -> Result<Self, RcpdError> {
        let calls = manager
            .create_publisher_simple(&config.calls_topic, MaxSliceLen::const_new(MAX_CALL_BYTES))?;
        let results = manager.create_subscriber(&config.results_topic)?;
        let mut state_ports = Vec::new();
        for entry in state {
            state_ports.push((
                entry.name.clone(),
                entry.topic.clone(),
                manager.create_subscriber(&entry.topic)?,
            ));
        }
        let ports = Self {
            manager: Arc::clone(manager),
            calls_topic: config.calls_topic.clone(),
            results_topic: config.results_topic.clone(),
            calls,
            results,
            state: state_ports,
            newest,
            latch,
            pending: BTreeMap::new(),
        };
        // Answers queued before this daemon started belong to no call of it.
        let stale = drain_strings(&ports.results, &ports.results_topic).len();
        if stale > 0 {
            tracing::info!(stale, "dropped answers queued before start");
        }
        Ok(ports)
    }

    fn run(mut self, urgent: &mpsc::Receiver<CallRequest>, normal: &mpsc::Receiver<CallRequest>) {
        loop {
            let mut busy = false;
            match urgent.try_recv() {
                Ok(request) => {
                    self.publish(request);
                    busy = true;
                }
                Err(mpsc::TryRecvError::Empty) => {}
                Err(mpsc::TryRecvError::Disconnected) => return,
            }
            if !busy {
                match normal.try_recv() {
                    Ok(request) => {
                        // An urgent request queued before this one was taken
                        // (an estop queued inside the latch lock ahead of a
                        // clear) is published first.
                        while let Ok(first) = urgent.try_recv() {
                            self.publish(first);
                        }
                        self.publish(request);
                        busy = true;
                    }
                    Err(mpsc::TryRecvError::Empty) => {}
                    Err(mpsc::TryRecvError::Disconnected) => return,
                }
            }
            busy |= self.collect_answers();
            self.expire();
            self.refresh_state();
            if !busy {
                std::thread::sleep(IDLE);
            }
        }
    }

    fn publish(&mut self, request: CallRequest) {
        match gate(request.bypass_latch, &self.latch, || {
            request.reply.is_closed()
        }) {
            Gate::Publish => {}
            Gate::Refuse => {
                let _ = request.reply.send(Err(JournalError::Estopped));
                return;
            }
            Gate::Drop => return,
        }
        if let Some(arm) = &request.arm {
            let caller_gone =
                request.reply.is_closed() || arm.cancel.as_ref().is_some_and(Cancel::is_cancelled);
            let refused = match arm_gate(&arm.lane, caller_gone, Instant::now()) {
                ArmGate::Publish => None,
                ArmGate::Cancelled => Some(JournalError::Cancelled),
                ArmGate::Overtaken => Some(JournalError::Overtaken),
                ArmGate::Fenced => Some(JournalError::Fenced),
                ArmGate::Stale => Some(JournalError::SourceStale),
            };
            if let Some(error) = refused {
                let _ = request.reply.send(Err(error));
                return;
            }
        }
        let topic = self.calls_topic.clone();
        let fail = |reason: String| JournalError::Publish { topic, reason };
        let published = match self.calls.loan_proxy::<RosString>() {
            // The frame is published when the proxy drops.
            Ok(mut proxy) => proxy
                .set_data(&request.frame)
                .map_err(|e| fail(e.to_string())),
            Err(e) => Err(fail(e.to_string())),
        };
        match published {
            Ok(()) => {
                if let Some(arm) = request.arm {
                    let _ = arm.published.send(());
                }
                self.pending.insert(
                    request.call_id,
                    Pending {
                        _remote_scope: request.remote_scope,
                        deadline: Instant::now() + request.timeout,
                        timeout: request.timeout,
                        reply: request.reply,
                    },
                );
            }
            Err(e) => {
                let _ = request.reply.send(Err(e));
            }
        }
    }

    /// Complete every pending call answered on the results topic. Returns
    /// whether any frame arrived.
    fn collect_answers(&mut self) -> bool {
        let frames = drain_strings(&self.results, &self.results_topic);
        let any = !frames.is_empty();
        for text in frames {
            let answer: Value = match serde_json::from_str(&text) {
                Ok(answer) => answer,
                Err(e) => {
                    tracing::warn!(error = %e, "dropped a non-JSON answer");
                    continue;
                }
            };
            let Some(call_id) = answer.get("call_id").and_then(Value::as_u64) else {
                tracing::warn!("dropped an answer without a call_id");
                continue;
            };
            match self.pending.remove(&call_id) {
                Some(pending) => {
                    let _ = pending.reply.send(Ok(answer));
                }
                None => tracing::debug!(call_id, "dropped an answer to no pending call"),
            }
        }
        any
    }

    fn expire(&mut self) {
        let now = Instant::now();
        let lapsed: Vec<u64> = self
            .pending
            .iter()
            .filter(|(_, p)| p.deadline <= now)
            .map(|(id, _)| *id)
            .collect();
        for call_id in lapsed {
            if let Some(pending) = self.pending.remove(&call_id) {
                let _ = pending.reply.send(Err(JournalError::Timeout {
                    topic: self.results_topic.clone(),
                    timeout_ms: u64::try_from(pending.timeout.as_millis()).unwrap_or(u64::MAX),
                }));
            }
        }
    }

    fn refresh_state(&mut self) {
        for (name, topic, subscriber) in &self.state {
            let drained = drain_stamped_strings(subscriber, topic);
            if !drained.is_empty() {
                let driver = name == DRIVER_OBSERVATION;
                let keep = if driver { DRIVER_HISTORY } else { 1 };
                let skip = drained.len().saturating_sub(keep);
                let arrived = Instant::now();
                // Private frames and queued frames from a retired publisher must
                // never become public when the producer's exclusion disappears.
                // The refresh loop never waits for a marker being torn down.
                let local_scope = self
                    .manager
                    .retain_local_topic_scope(topic, cerulion_core::transport::TeardownWait::Never);
                let publishers = self.manager.topic_publisher_nodes(topic);
                let producer_allowed = matches!(&local_scope, Ok(None));
                drop(local_scope);
                let mut state = self.newest.lock().unwrap_or_else(PoisonError::into_inner);
                let frames = state.get_mut(name).expect("configured state resource");
                for frame in drained.into_iter().skip(skip) {
                    let source_stamp_ns = if driver {
                        serde_json::from_str::<ObservationStamp>(&frame.text)
                            .ok()
                            .map(|o| o.observed_at_ns)
                    } else {
                        None
                    };
                    // Start a new history for a replacement driver or a reset clock.
                    if !driver
                        || source_stamp_ns.is_none()
                        || frames.back().is_some_and(|last| {
                            last.origin != frame.origin || last.source_stamp_ns > source_stamp_ns
                        })
                    {
                        frames.clear();
                    }
                    let source_epoch = frames.back().map_or(arrived, |last| last.source_epoch);
                    if frames.len() == keep {
                        frames.pop_front();
                    }
                    frames.push_back(StateFrame {
                        text: frame.text,
                        remotely_visible: publishers.as_ref().is_ok_and(|publishers| {
                            captured_state_visible(producer_allowed, frame.origin, publishers)
                        }),
                        arrived,
                        origin: frame.origin,
                        source_stamp_ns,
                        source_epoch,
                    });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::AtomicBool;

    use std::sync::atomic::Ordering;
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use cerulion_core::message::ShmMessage;
    use cerulion_core::{TransportConfig, TransportManager};
    use native_ros2_messages::std_msgs::String as RosString;

    use super::{
        arm_gate, decode_string, gate, ArmGate, ArmLane, Cancel, Gate, Journal, JournalError,
        Stops, DRIVER_FRESHNESS,
    };
    use crate::manifest::JournalConfig;

    /// A move queued when `stops.holds` read `fence`.
    fn movement(arrived: Instant, stops: &Arc<Stops>, fence: u64) -> ArmLane {
        ArmLane::Move {
            arrived,
            stops: stops.clone(),
            fence,
        }
    }

    /// A clear of generation 1 requested when no estop had been called.
    fn clear(arrived: Instant, stops: &Arc<Stops>) -> ArmLane {
        ArmLane::Clear {
            arrived,
            stops: stops.clone(),
            seen: 0,
            generation: 1,
        }
    }

    #[test]
    fn an_arm_command_is_refused_without_its_caller_and_on_an_aged_observation() {
        // docs/rcp.md, Arm driver tools: a move or clear needs an observation
        // received less than one second ago, a command cancelled before it is
        // published is never published, and a refusal publishes no command.
        let now = Instant::now();
        let young = now - (DRIVER_FRESHNESS - Duration::from_millis(1));
        let aged = now - DRIVER_FRESHNESS;
        let stops = Arc::new(Stops::default());
        for (lane, caller_gone, expected) in [
            (ArmLane::Stop, true, ArmGate::Publish),
            (ArmLane::Stop, false, ArmGate::Publish),
            (ArmLane::Hold, false, ArmGate::Publish),
            (ArmLane::Hold, true, ArmGate::Cancelled),
            (movement(now, &stops, 0), false, ArmGate::Publish),
            (movement(young, &stops, 0), false, ArmGate::Publish),
            (movement(aged, &stops, 0), false, ArmGate::Stale),
            (movement(aged, &stops, 0), true, ArmGate::Cancelled),
            // A hold queued after the move, whatever the observation's age.
            (movement(now, &stops, 1), false, ArmGate::Fenced),
            (movement(aged, &stops, 1), false, ArmGate::Fenced),
            (movement(now, &stops, 1), true, ArmGate::Cancelled),
            (clear(now, &stops), false, ArmGate::Publish),
            (clear(young, &stops), false, ArmGate::Publish),
            (clear(aged, &stops), false, ArmGate::Stale),
            (clear(aged, &stops), true, ArmGate::Cancelled),
            (clear(now, &stops), true, ArmGate::Cancelled),
        ] {
            for _ in 0..2 {
                assert_eq!(arm_gate(&lane, caller_gone, now), expected, "{lane:?}");
            }
        }
    }

    #[test]
    fn a_clear_is_overtaken_by_any_stop_newer_than_its_snapshot() {
        // docs/rcp.md, Arm driver tools: "A newer stop wins", even one that
        // engages while the clear waits to be published.
        let now = Instant::now();
        let aged = now - DRIVER_FRESHNESS;
        for (engages, queued, generation, expected) in [
            (0, 0, 0, ArmGate::Publish),
            (0, 0, 1, ArmGate::Publish),
            // An estop called since the snapshot, before its frame is queued.
            (1, 0, 1, ArmGate::Overtaken),
            // Its frame queued too.
            (1, 1, 1, ArmGate::Overtaken),
            // A frame queued with no engage counted against the snapshot.
            (0, 1, 1, ArmGate::Overtaken),
            // A newer generation sent.
            (0, 0, 2, ArmGate::Overtaken),
        ] {
            let stops = Arc::new(Stops::default());
            stops.engages.store(engages, Ordering::SeqCst);
            stops.driver_stops_queued.store(queued, Ordering::SeqCst);
            stops.stop_generation.store(generation, Ordering::SeqCst);
            for _ in 0..2 {
                assert_eq!(arm_gate(&clear(now, &stops), false, now), expected);
            }
            // An overtaken clear is refused whatever the observation's age.
            if expected == ArmGate::Overtaken {
                assert_eq!(arm_gate(&clear(aged, &stops), false, now), expected);
            }
        }
    }

    /// A journal on topics private to `tag`, with no graph answering, its
    /// transport and its calls topic.
    fn journal(tag: &str) -> (Journal, Arc<TransportManager>, String) {
        let tag = format!("rcpd_journal_unit_{tag}_{}", std::process::id());
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: tag.clone(),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("transport");
        let config = JournalConfig {
            calls_topic: format!("/{tag}/calls"),
            results_topic: format!("/{tag}/results"),
        };
        let calls = config.calls_topic.clone();
        let latch = Arc::new(AtomicBool::new(false));
        let journal = Journal::spawn(mgr.clone(), config, Vec::new(), latch).expect("journal");
        (journal, mgr, calls)
    }

    /// The `tool` of each frame queued on `calls` after `settle`.
    fn published(calls: &cerulion_core::CerulionSubscriber, settle: Duration) -> Vec<String> {
        std::thread::sleep(settle);
        let mut tools = Vec::new();
        calls
            .try_receive(|m| {
                let reader = RosString::build_reader(m.payload());
                let frame: serde_json::Value =
                    serde_json::from_str(reader.data().unwrap()).unwrap();
                tools.push(frame["tool"].as_str().unwrap().to_owned());
            })
            .unwrap();
        tools
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_command_cancelled_before_dispatch_is_never_published_but_a_stop_is() {
        // docs/rcp.md, Arm driver tools: a `hold` or `estop_clear` whose MCP
        // request is cancelled before it is published is never published;
        // `estop` always publishes. The request reads cancelled before the
        // journal takes it, and no task runs in between.
        let (journal, mgr, topic) = journal("cancelled");
        let calls = mgr.create_subscriber(&topic).expect("tap");
        let cancelled = || Some(Cancel::new(|| true));
        let stops = Arc::new(Stops::default());
        let frame = |tool: &str| format!(r#"{{"call_id":1,"tool":"{tool}","args":{{}}}}"#);
        let timeout = Duration::from_millis(200);
        for (tool, lane) in [
            ("hold", ArmLane::Hold),
            ("estop_clear", clear(Instant::now(), &stops)),
        ] {
            let mut dispatch =
                journal.submit_arm(1, frame(tool), timeout, lane, Vec::new(), cancelled());
            assert!(!dispatch.published().await, "{tool}");
            assert_eq!(dispatch.answer().await, Err(JournalError::Cancelled));
        }
        let mut stop = journal.submit_arm(
            2,
            frame("estop"),
            timeout,
            ArmLane::Stop,
            Vec::new(),
            cancelled(),
        );
        assert!(stop.published().await);
        assert!(matches!(
            stop.answer().await,
            Err(JournalError::Timeout { .. })
        ));
        assert_eq!(published(&calls, Duration::from_millis(50)), ["estop"]);
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_move_queued_before_a_hold_is_never_published_after_it() {
        // docs/rcp.md, Arm driver tools: "A `hold` fences every move queued
        // before it". The hold rides the urgent queue and is published first;
        // the older move is answered fenced and never reaches the driver.
        let (journal, mgr, topic) = journal("fenced");
        let calls = mgr.create_subscriber(&topic).expect("tap");
        let stops = Arc::new(Stops::default());
        let lane = movement(Instant::now(), &stops, 0);
        // The hold is queued after the move read its fence.
        stops.queue_hold();
        let frame =
            |id: u64, tool: &str| format!(r#"{{"call_id":{id},"tool":"{tool}","args":{{}}}}"#);
        let timeout = Duration::from_millis(200);
        let mut moved =
            journal.submit_arm(1, frame(1, "move_joints"), timeout, lane, Vec::new(), None);
        let mut held = journal.submit_arm(
            2,
            frame(2, "hold"),
            timeout,
            ArmLane::Hold,
            Vec::new(),
            None,
        );
        assert!(held.published().await);
        assert!(!moved.published().await);
        assert_eq!(moved.answer().await, Err(JournalError::Fenced));
        assert_eq!(published(&calls, Duration::from_millis(50)), ["hold"]);
        // A move queued after the hold reads the new fence and is published.
        let lane = movement(Instant::now(), &stops, 1);
        let mut later =
            journal.submit_arm(3, frame(3, "move_joints"), timeout, lane, Vec::new(), None);
        assert!(later.published().await);
        assert_eq!(
            published(&calls, Duration::from_millis(50)),
            ["move_joints"]
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_clear_overtaken_after_it_was_queued_is_never_published() {
        // docs/rcp.md, Arm driver tools: a clear that a newer stop overtook
        // before it was published returns `estop_overtaken` and publishes
        // nothing. The estop lands after the clear read its snapshot.
        let (journal, mgr, topic) = journal("overtaken");
        let calls = mgr.create_subscriber(&topic).expect("tap");
        let stops = Arc::new(Stops::default());
        let lane = clear(Instant::now(), &stops);
        stops.engages.fetch_add(1, Ordering::SeqCst);
        let frame = String::from(r#"{"call_id":1,"tool":"estop_clear","args":{}}"#);
        let mut dispatch =
            journal.submit_arm(1, frame, Duration::from_millis(200), lane, Vec::new(), None);
        assert!(!dispatch.published().await);
        assert_eq!(dispatch.answer().await, Err(JournalError::Overtaken));
        assert!(published(&calls, Duration::from_millis(50)).is_empty());
    }

    #[test]
    fn cached_state_visibility_never_promotes_a_private_or_retired_origin() {
        let publishers = [cerulion_core::transport::TopicPublisherNode {
            publisher: 17,
            node_name: None,
        }];
        for _ in 0..2 {
            assert!(super::captured_state_visible(true, 17, &publishers));
            assert!(!super::captured_state_visible(false, 17, &publishers));
            assert!(!super::captured_state_visible(true, 19, &publishers));
            assert!(!super::captured_state_visible(true, 17, &[]));
        }
    }

    #[test]
    fn a_cancelled_gated_call_is_dropped_and_an_estop_or_read_is_not() {
        let open = AtomicBool::new(false);
        let closed = AtomicBool::new(true);
        let (live_tx, _live_rx) = tokio::sync::oneshot::channel::<()>();
        let (gone_tx, gone_rx) = tokio::sync::oneshot::channel::<()>();
        drop(gone_rx);
        let live = || live_tx.is_closed();
        let gone = || gone_tx.is_closed();
        assert_eq!(gate(false, &open, live), Gate::Publish);
        assert_eq!(
            gate(false, &open, gone),
            Gate::Drop,
            "a cancelled call is dropped"
        );
        assert_eq!(gate(false, &closed, live), Gate::Refuse);
        assert_eq!(gate(false, &closed, gone), Gate::Refuse);
        assert_eq!(
            gate(true, &open, gone),
            Gate::Publish,
            "a cancelled estop still publishes"
        );
        assert_eq!(gate(true, &closed, gone), Gate::Publish);
    }

    /// A 16-byte window of a zeroed buffer starting `skew` bytes past an
    /// 8-byte boundary.
    fn window(buf: &mut [u8], skew: usize) -> &mut [u8] {
        let start = buf.as_ptr().align_offset(8) + skew;
        &mut buf[start..start + 16]
    }

    #[test]
    fn short_and_misaligned_payloads_are_refused_not_panicked_on() {
        assert!(decode_string(&[]).is_err());
        let mut buf = vec![0u8; 64];
        assert!(decode_string(&window(&mut buf, 0)[..4]).is_err());
        // An offset table entry pointing far past the payload.
        let entry = window(&mut buf, 0);
        entry[..4].copy_from_slice(&1_000_000u32.to_le_bytes());
        entry[4..8].copy_from_slice(&1_000u32.to_le_bytes());
        assert!(decode_string(entry).is_err());
        let mut buf = vec![0u8; 64];
        assert!(decode_string(window(&mut buf, 1)).is_err());
    }
}
