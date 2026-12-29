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
//! also ride the urgent queue, so none waits behind a slow call. An arm
//! command other than a stop is answered [`JournalError::Cancelled`] and not
//! published once its caller is gone or its MCP request is cancelled, read
//! when the journal takes it; a clear that a newer stop overtook is answered
//! [`JournalError::Overtaken`] and not published.
//!
//! Because the calls topic is an input the graph consumes, a `--record` bag
//! holds every published call, and `cerulion bag play --resim all --verify`
//! re-injects them and recomputes the answers.

use std::collections::{BTreeMap, HashSet};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::time::{Duration, Instant};

use cerulion_core::message::ShmMessage;
use cerulion_core::transport::egress_scope::RemoteTopicLease;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{CerulionPublisher, CerulionSubscriber, TopicPublisherNode, TransportManager};
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::Value;
use tokio::sync::oneshot;

use crate::eye::source::{Publishers, Source, PUBLISHERS_KEPT};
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
pub(crate) const DRIVER_FRESHNESS: Duration = Duration::from_secs(1);
/// How long a clear waits for received observations to be decoded.
const DECODE_WAIT: Duration = Duration::from_millis(250);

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
    reply: Reply,
    arm: Option<ArmAdmission>,
}

#[derive(Debug)]
pub(crate) enum ArmLane {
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

/// The daemon's stop counters, shared with the journal so a queued clear is
/// checked against them again when the journal takes it.
#[derive(Debug, Default)]
pub(crate) struct Stops {
    /// How many times `estop` has been called.
    pub(crate) engages: AtomicU64,
    /// How many driver `estop` frames have been queued.
    pub(crate) driver_stops_queued: AtomicU64,
    /// The newest stop generation sent to or acknowledged by the driver.
    pub(crate) stop_generation: AtomicU64,
}

impl Stops {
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

/// Where a call's answer goes.
enum Reply {
    Parsed(oneshot::Sender<Result<Value, JournalError>>),
    /// Driver outcomes stay text: parsing into a `Value` would drop repeated
    /// keys that the typed outcome parser refuses.
    Raw(oneshot::Sender<Result<String, JournalError>>),
}

impl Reply {
    fn is_closed(&self) -> bool {
        match self {
            Self::Parsed(reply) => reply.is_closed(),
            Self::Raw(reply) => reply.is_closed(),
        }
    }

    fn refuse(self, error: JournalError) {
        match self {
            Self::Parsed(reply) => {
                let _ = reply.send(Err(error));
            }
            Self::Raw(reply) => {
                let _ = reply.send(Err(error));
            }
        }
    }

    fn answer(self, parsed: Value, raw: String) {
        match self {
            Self::Parsed(reply) => {
                let _ = reply.send(Ok(parsed));
            }
            Self::Raw(reply) => {
                let _ = reply.send(Ok(raw));
            }
        }
    }
}

pub(crate) struct ArmDispatch {
    published: oneshot::Receiver<()>,
    answer: oneshot::Receiver<Result<String, JournalError>>,
}

impl ArmDispatch {
    pub(crate) async fn published(&mut self) -> bool {
        (&mut self.published).await.is_ok()
    }

    /// The outcome frame exactly as the driver published it.
    pub(crate) async fn answer(self) -> Result<String, JournalError> {
        self.answer.await.map_err(|_| JournalError::Stopped)?
    }
}

/// The newest frame per state resource name.
type NewestState = Arc<Mutex<BTreeMap<String, Option<StateFrame>>>>;

#[derive(Clone)]
struct StateFrame {
    /// Shared, so the state lock is never held across a copy.
    text: Arc<String>,
    remotely_visible: bool,
    arrived: Instant,
    /// The stop state of a valid driver observation.
    stop: Option<cerulion_rcp::ObservedStop>,
}

/// Cache `frame` as the newest of `name`; the replaced frame is freed after
/// the lock is released.
fn store_newest(newest: &NewestState, name: &str, frame: StateFrame) {
    let replaced = newest
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .insert(name.to_owned(), Some(frame));
    drop(replaced);
}

#[derive(Default)]
struct Mailbox {
    waiting: Option<StateFrame>,
    closed: bool,
    /// Frames handed to the decoder so far.
    received: u64,
    /// Every frame up to this count is decoded or was replaced by a decoded
    /// one.
    decoded: u64,
    #[cfg(test)]
    stalled: bool,
}

/// Decodes driver observations on a thread of its own, so that neither the
/// journal thread, which publishes stops, nor a stop's caller ever parses
/// one. A frame enters the cache only once decoded, with its text and stop
/// state together and its original arrival time. Only the newest waiting
/// frame is kept.
struct StopDecoder(Arc<(Mutex<Mailbox>, Condvar)>);

impl StopDecoder {
    fn spawn(newest: NewestState) -> std::io::Result<Self> {
        let shared = Arc::new((Mutex::new(Mailbox::default()), Condvar::new()));
        let worker = Arc::clone(&shared);
        std::thread::Builder::new()
            .name(String::from("rcp-observation"))
            .spawn(move || {
                let (mailbox, wake) = &*worker;
                loop {
                    let (mut frame, count) = {
                        let mut mailbox = mailbox.lock().unwrap_or_else(PoisonError::into_inner);
                        loop {
                            #[cfg(test)]
                            let ready = !mailbox.stalled;
                            #[cfg(not(test))]
                            let ready = true;
                            if ready {
                                if let Some(frame) = mailbox.waiting.take() {
                                    break (frame, mailbox.received);
                                }
                            }
                            if mailbox.closed {
                                return;
                            }
                            mailbox = wake.wait(mailbox).unwrap_or_else(PoisonError::into_inner);
                        }
                    };
                    frame.stop = cerulion_rcp::Observation::parse(&frame.text)
                        .ok()
                        .map(|observation| observation.stop);
                    store_newest(&newest, DRIVER_OBSERVATION, frame);
                    mailbox
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .decoded = count;
                }
            })?;
        Ok(Self(shared))
    }

    fn submit(&self, frame: StateFrame) {
        let (mailbox, wake) = &*self.0;
        let skipped = {
            let mut mailbox = mailbox.lock().unwrap_or_else(PoisonError::into_inner);
            mailbox.received += 1;
            mailbox.waiting.replace(frame)
        };
        wake.notify_one();
        drop(skipped);
    }

    #[cfg(test)]
    fn settle(&self) {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            {
                let mailbox = self.0 .0.lock().unwrap();
                if mailbox.decoded == mailbox.received {
                    return;
                }
            }
            assert!(Instant::now() < deadline, "the decoder did not settle");
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

impl Drop for StopDecoder {
    fn drop(&mut self) {
        let (mailbox, wake) = &*self.0;
        mailbox
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .closed = true;
        wake.notify_one();
    }
}

fn captured_state_visible(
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
    decoder: Option<Arc<(Mutex<Mailbox>, Condvar)>>,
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
            state.iter().map(|s| (s.name.clone(), None)).collect(),
        ));
        let state_topics = Arc::new(
            state
                .iter()
                .map(|s| (s.name.clone(), s.topic.clone()))
                .collect(),
        );
        let thread_newest = Arc::clone(&newest);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);
        let (decoder_tx, decoder_rx) = mpsc::channel();
        let scope_manager = Arc::clone(&manager);
        let scope_config = config.clone();
        std::thread::Builder::new()
            .name(String::from("rcp-journal"))
            .spawn(move || {
                let ports = match Ports::open(&manager, &config, &state, latch, thread_newest) {
                    Ok(ports) => {
                        let _ = decoder_tx.send(ports.decoder.as_ref().map(|d| Arc::clone(&d.0)));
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
                decoder: decoder_rx.recv().ok().flatten(),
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
            reply: Reply::Parsed(reply),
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
        let queue = &self.urgent;
        let (reply, answer) = oneshot::channel();
        let (sent, published) = oneshot::channel();
        let bypass_latch = matches!(lane, ArmLane::Stop | ArmLane::Clear { .. });
        let _ = queue.send(CallRequest {
            call_id,
            frame,
            timeout,
            bypass_latch,
            remote_scope,
            reply: Reply::Raw(reply),
            arm: Some(ArmAdmission {
                lane,
                cancel,
                published: sent,
            }),
        });
        ArmDispatch { published, answer }
    }

    pub(crate) fn has_driver(&self) -> bool {
        // Read without a lock: an `estop` asks before it closes the latch.
        self.state_topics.contains_key(DRIVER_OBSERVATION)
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
                reply: Reply::Parsed(reply),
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
        let _lease = match self.state_topics.get(name) {
            Some(topic) => Some(
                self.manager
                    .acquire_remote_topic_lease(topic)
                    .map_err(|error| error.to_string())?,
            ),
            None => None,
        };
        self.state_sample(name, true)
    }

    pub(crate) fn state_sample(
        &self,
        name: &str,
        remote: bool,
    ) -> Result<Option<(String, Instant)>, String> {
        let frame = {
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            state.get(name).cloned().flatten()
        };
        match frame {
            Some(frame) if remote && !frame.remotely_visible => {
                self.manager.record_remote_access_refusal();
                Err("cached state belongs to an excluded or unavailable producer".into())
            }
            frame => Ok(frame.map(|frame| (frame.text.to_string(), frame.arrived))),
        }
    }

    /// The stop state decoded from the newest driver observation and when
    /// that frame arrived. Copies two fixed-size values and decodes nothing,
    /// so it is safe under the stop lock. `remote` applies the capture-time
    /// check of [`Self::state_sample`].
    pub(crate) fn driver_stop(
        &self,
        remote: bool,
    ) -> Result<Option<(cerulion_rcp::ObservedStop, Instant)>, String> {
        let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        match state.get(DRIVER_OBSERVATION).and_then(Option::as_ref) {
            Some(frame) if remote && !frame.remotely_visible => {
                self.manager.record_remote_access_refusal();
                Err("cached state belongs to an excluded or unavailable producer".into())
            }
            frame => Ok(frame.and_then(|frame| frame.stop.map(|stop| (stop, frame.arrived)))),
        }
    }

    /// Wait, for at most [`DECODE_WAIT`], until every driver
    /// observation received before this call is decoded. Frames received
    /// later do not extend the wait. Returns whether the decoder caught up.
    pub(crate) async fn decoded_so_far(&self) -> bool {
        let Some(decoder) = &self.decoder else {
            return true;
        };
        let progress = || {
            let mailbox = decoder.0.lock().unwrap_or_else(PoisonError::into_inner);
            (mailbox.received, mailbox.decoded)
        };
        let (target, _) = progress();
        let deadline = Instant::now() + DECODE_WAIT;
        while progress().1 < target {
            if Instant::now() >= deadline {
                return false;
            }
            tokio::time::sleep(IDLE).await;
        }
        true
    }

    /// Whether a driver observation waits for the decoder.
    #[cfg(test)]
    pub(crate) fn decoder_has_waiting(&self) -> bool {
        self.decoder
            .as_ref()
            .unwrap()
            .0
            .lock()
            .unwrap()
            .waiting
            .is_some()
    }

    /// Replace the cached driver observation's text and keep what was
    /// decoded from it, so a reader that decodes again sees `text`.
    #[cfg(test)]
    pub(crate) fn overwrite_driver_text(&self, text: &str) {
        let mut state = self.state.lock().unwrap();
        let frame = state.get_mut(DRIVER_OBSERVATION).unwrap().as_mut().unwrap();
        frame.text = Arc::new(text.to_owned());
    }

    /// Hold back or release the observation decoder.
    #[cfg(test)]
    pub(crate) fn stall_decoder(&self, stalled: bool) {
        let (mailbox, wake) = &**self.decoder.as_ref().unwrap();
        mailbox.lock().unwrap().stalled = stalled;
        wake.notify_one();
    }
}

struct Pending {
    _remote_scope: Vec<cerulion_core::transport::egress_scope::RemoteTopicLease>,
    deadline: Instant,
    timeout: Duration,
    reply: Reply,
}

struct StatePort {
    name: String,
    topic: String,
    subscriber: CerulionSubscriber,
    /// Instant captured before the previous successful drain of `subscriber`
    /// began (initially before `subscriber` was created). Any frame drained
    /// now could have been buffered since then.
    previous_drain: Instant,
}

/// Cache shared across a driver's observation and outcome ports classifying
/// their publishers. Steady-state frames cost one map lookup; an unseen origin
/// triggers at most one `topic_publisher_nodes` listing per drain, departed
/// origins are remembered so they do not re-list, and transient listing errors
/// never blacklist a live publisher.
#[derive(Debug, Default)]
struct DriverSourceFilter {
    publishers: Publishers,
    departed: HashSet<u128>,
}

impl DriverSourceFilter {
    fn is_live_with<E: std::fmt::Display>(
        &mut self,
        topic: &str,
        origin: u128,
        listed_this_drain: &mut bool,
        list: impl FnOnce() -> Result<Vec<TopicPublisherNode>, E>,
    ) -> bool {
        if let Some(source) = self.publishers.get(origin) {
            return matches!(source, Source::Live);
        }
        if self.departed.contains(&origin) {
            return false;
        }
        if !*listed_this_drain {
            *listed_this_drain = true;
            match list() {
                Ok(listed) => {
                    self.publishers.learn_with(&listed, |source| match source {
                        Source::Replay(node) => tracing::warn!(
                            topic,
                            node = ?node,
                            "a replay publishes on a driver topic: its frames are dropped"
                        ),
                        Source::Unnamed => tracing::warn!(
                            topic,
                            "a publisher on a driver topic runs under a node whose details \
                             cannot be read: its frames are dropped"
                        ),
                        Source::Live => {}
                    });
                    if self.publishers.get(origin).is_none() {
                        if self.departed.len() >= PUBLISHERS_KEPT {
                            self.departed.clear();
                        }
                        self.departed.insert(origin);
                        tracing::warn!(
                            topic,
                            "an unidentified publisher sent a frame on a driver topic: \
                             its frames are dropped"
                        );
                    }
                }
                Err(error) => {
                    tracing::warn!(
                        topic,
                        error = %error,
                        "the driver topic's publishers were not listed; dropping frame"
                    );
                }
            }
        }
        matches!(self.publishers.get(origin), Some(Source::Live))
    }

    fn is_live(
        &mut self,
        manager: &TransportManager,
        topic: &str,
        origin: u128,
        listed_this_drain: &mut bool,
    ) -> bool {
        self.is_live_with(topic, origin, listed_this_drain, || {
            manager.topic_publisher_nodes(topic)
        })
    }
}

struct Ports {
    manager: Arc<TransportManager>,
    calls_topic: String,
    results_topic: String,
    calls: CerulionPublisher,
    results: CerulionSubscriber,
    /// `Some` only when a driver is configured (`DRIVER_OBSERVATION` present):
    /// filters replay and unidentified publishers on the outcome and
    /// observation ports.
    driver_sources: Option<DriverSourceFilter>,
    decoder: Option<StopDecoder>,
    state: Vec<StatePort>,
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
    /// Answer [`JournalError::SourceStale`]; nothing is published.
    Stale,
}

/// A stop always publishes. Any other arm command is refused once its caller
/// is gone or its request is cancelled; a clear is refused when a newer stop
/// overtook it, or when its observation arrived [`DRIVER_FRESHNESS`] or longer
/// before `now`.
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
        ArmLane::Clear { arrived, .. }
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
    drain_stamped_strings_checked(subscriber, topic).0
}

/// [`drain_stamped_strings`], also reporting whether `try_receive` succeeded.
fn drain_stamped_strings_checked(
    subscriber: &CerulionSubscriber,
    topic: &str,
) -> (Vec<StampedString>, bool) {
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
    let ok = match read {
        Ok(_) => true,
        Err(e) => {
            tracing::warn!(topic, error = %e, "receive failed");
            false
        }
    };
    (out, ok)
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
            let previous_drain = Instant::now();
            // A driver observation's age is bounded by `previous_drain`;
            // requesting zero late-joiner history keeps retained frames
            // published before this subscriber existed from arriving and
            // looking fresh.
            let subscriber = if entry.name == DRIVER_OBSERVATION {
                manager.create_subscriber_with_history_request(
                    &entry.topic,
                    manager.default_topic_config(),
                    manager.subscriber_buffer_size(),
                    0,
                )?
            } else {
                manager.create_subscriber(&entry.topic)?
            };
            state_ports.push(StatePort {
                name: entry.name.clone(),
                topic: entry.topic.clone(),
                subscriber,
                previous_drain,
            });
        }
        let has_driver = state.iter().any(|entry| entry.name == DRIVER_OBSERVATION);
        let ports = Self {
            manager: Arc::clone(manager),
            calls_topic: config.calls_topic.clone(),
            results_topic: config.results_topic.clone(),
            calls,
            results,
            driver_sources: has_driver.then(DriverSourceFilter::default),
            decoder: if has_driver {
                Some(StopDecoder::spawn(Arc::clone(&newest)).map_err(RcpdError::ObserverSpawn)?)
            } else {
                None
            },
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
                request.reply.refuse(JournalError::Estopped);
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
                ArmGate::Stale => Some(JournalError::SourceStale),
            };
            if let Some(error) = refused {
                request.reply.refuse(error);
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
                request.reply.refuse(e);
            }
        }
    }

    /// Complete every pending call answered on the results topic. Returns
    /// whether any frame arrived.
    fn collect_answers(&mut self) -> bool {
        let frames = drain_stamped_strings(&self.results, &self.results_topic);
        let any = !frames.is_empty();
        let mut listed = false;
        for frame in frames {
            if let Some(filter) = &mut self.driver_sources {
                if !filter.is_live(
                    &self.manager,
                    &self.results_topic,
                    frame.origin,
                    &mut listed,
                ) {
                    continue;
                }
            }
            let answer: Value = match serde_json::from_str(&frame.text) {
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
                    pending.reply.answer(answer, frame.text);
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
                pending.reply.refuse(JournalError::Timeout {
                    topic: self.results_topic.clone(),
                    timeout_ms: u64::try_from(pending.timeout.as_millis()).unwrap_or(u64::MAX),
                });
            }
        }
    }

    fn refresh_state(&mut self) {
        for port in &mut self.state {
            let started = Instant::now();
            let (frames, ok) = drain_stamped_strings_checked(&port.subscriber, &port.topic);
            let arrived = port.previous_drain;
            if ok {
                port.previous_drain = started;
            }
            let newest_frame = match (port.name == DRIVER_OBSERVATION, &mut self.driver_sources) {
                (true, Some(filter)) => {
                    let mut listed = false;
                    frames
                        .into_iter()
                        .filter(|frame| {
                            filter.is_live(&self.manager, &port.topic, frame.origin, &mut listed)
                        })
                        .last()
                }
                _ => frames.into_iter().last(),
            };
            if let Some(frame) = newest_frame {
                // Private frames and queued frames from a retired publisher must
                // never become public when the producer's exclusion disappears.
                // The refresh loop never waits for a marker being torn down.
                let local_scope = self.manager.retain_local_topic_scope(
                    &port.topic,
                    cerulion_core::transport::TeardownWait::Never,
                );
                let remotely_visible =
                    self.manager
                        .topic_publisher_nodes(&port.topic)
                        .is_ok_and(|publishers| {
                            captured_state_visible(
                                matches!(&local_scope, Ok(None)),
                                frame.origin,
                                &publishers,
                            )
                        });
                drop(local_scope);
                let frame = StateFrame {
                    text: Arc::new(frame.text),
                    remotely_visible,
                    arrived,
                    stop: None,
                };
                match &self.decoder {
                    Some(decoder) if port.name == DRIVER_OBSERVATION => decoder.submit(frame),
                    _ => store_newest(&self.newest, &port.name, frame),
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
        // docs/rcp.md, Arm driver tools: a clear needs an observation received
        // less than one second ago, a command cancelled before it is published
        // is never published, and a refusal publishes no command.
        let now = Instant::now();
        let young = now - (DRIVER_FRESHNESS - Duration::from_millis(1));
        let aged = now - DRIVER_FRESHNESS;
        let stops = Arc::new(Stops::default());
        for (lane, caller_gone, expected) in [
            (ArmLane::Stop, true, ArmGate::Publish),
            (ArmLane::Stop, false, ArmGate::Publish),
            (ArmLane::Hold, false, ArmGate::Publish),
            (ArmLane::Hold, true, ArmGate::Cancelled),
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

    #[test]
    fn stalled_journal_drain_bounds_observation_freshness_by_previous_drain() {
        // docs/rcp.md, Arm driver tools: `estop_clear` needs a driver
        // observation received less than one second ago; a stalled journal
        // must not make an old buffered frame look fresh at drain time.
        let tag = format!("rcpd_journal_stale_drain_{}", std::process::id());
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
        let obs_topic = format!("/{tag}/observations");
        let state = vec![crate::manifest::StateResource {
            name: super::DRIVER_OBSERVATION.into(),
            topic: obs_topic.clone(),
        }];
        let newest: super::NewestState = Arc::new(std::sync::Mutex::new(
            std::collections::BTreeMap::from([(super::DRIVER_OBSERVATION.into(), None)]),
        ));
        let latch = Arc::new(AtomicBool::new(false));
        let mut ports =
            super::Ports::open(&mgr, &config, &state, latch, newest.clone()).expect("ports");
        let mut publisher = mgr
            .create_publisher_simple(
                &obs_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("publisher");
        let send = |publisher: &mut cerulion_core::CerulionPublisher, text: &str| {
            let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
            proxy.set_data(text).expect("set");
            drop(proxy);
        };
        let sample = || {
            let guard = newest.lock().unwrap();
            let frame = guard
                .get(super::DRIVER_OBSERVATION)
                .and_then(|entry| entry.as_ref())
                .expect("observation frame");
            (frame.text.to_string(), frame.arrived)
        };

        ports.refresh_settled();
        send(&mut publisher, r#"{"seq":1}"#);
        std::thread::sleep(DRIVER_FRESHNESS + Duration::from_millis(50));
        ports.refresh_settled();
        let stops = Arc::new(Stops::default());
        let (text, arrived) = sample();
        assert_eq!(text, r#"{"seq":1}"#);
        assert_eq!(
            arm_gate(&clear(arrived, &stops), false, Instant::now()),
            ArmGate::Stale,
            "a frame buffered across a stall longer than DRIVER_FRESHNESS must be stale"
        );

        send(&mut publisher, r#"{"seq":2}"#);
        ports.refresh_settled();
        let (text, arrived) = sample();
        assert_eq!(text, r#"{"seq":2}"#);
        assert_eq!(
            arm_gate(&clear(arrived, &stops), false, Instant::now()),
            ArmGate::Publish,
            "a later frame drained after a prompt gap must be fresh"
        );
    }

    #[test]
    fn retained_driver_observation_published_before_open_does_not_count_as_fresh() {
        // docs/rcp.md, Arm driver tools: a retained observation published
        // before the journal subscribed has an unknown age and must not count
        // as fresh for `estop_clear`.
        let tag = format!("rcpd_journal_retained_history_{}", std::process::id());
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: tag.clone(),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("transport");
        let obs_topic = format!("/{tag}/observations");
        let mut publisher = mgr
            .create_publisher(
                &obs_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
                1,
            )
            .expect("history publisher");
        let send = |publisher: &mut cerulion_core::CerulionPublisher, text: &str| {
            let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
            proxy.set_data(text).expect("set");
            drop(proxy);
        };
        send(&mut publisher, r#"{"seq":1}"#);

        let config = JournalConfig {
            calls_topic: format!("/{tag}/calls"),
            results_topic: format!("/{tag}/results"),
        };
        let state = vec![crate::manifest::StateResource {
            name: super::DRIVER_OBSERVATION.into(),
            topic: obs_topic,
        }];
        let newest: super::NewestState = Arc::new(std::sync::Mutex::new(
            std::collections::BTreeMap::from([(super::DRIVER_OBSERVATION.into(), None)]),
        ));
        let latch = Arc::new(AtomicBool::new(false));
        let mut ports =
            super::Ports::open(&mgr, &config, &state, latch, newest.clone()).expect("ports");
        // Drive late-joiner retained history delivery as the graph runtime does.
        publisher.check_subscriber_events();
        ports.refresh_settled();
        let stops = Arc::new(Stops::default());
        let retained_is_fresh = newest
            .lock()
            .unwrap()
            .get(super::DRIVER_OBSERVATION)
            .and_then(|entry| entry.as_ref())
            .is_some_and(|frame| {
                arm_gate(&clear(frame.arrived, &stops), false, Instant::now()) == ArmGate::Publish
            });
        assert!(
            !retained_is_fresh,
            "retained history published before open must not count as fresh"
        );

        send(&mut publisher, r#"{"seq":2}"#);
        ports.refresh_settled();
        let guard = newest.lock().unwrap();
        let frame = guard
            .get(super::DRIVER_OBSERVATION)
            .and_then(|entry| entry.as_ref())
            .expect("post-open observation");
        assert_eq!(*frame.text, r#"{"seq":2}"#);
        assert_eq!(
            arm_gate(&clear(frame.arrived, &stops), false, Instant::now()),
            ArmGate::Publish
        );
    }

    #[test]
    fn driver_source_filter_caches_class_bounds_lookups_and_survives_transient_errors() {
        let mut filter = super::DriverSourceFilter::default();
        let mut calls = 0usize;
        let nodes = vec![
            cerulion_core::TopicPublisherNode {
                publisher: 1,
                node_name: Some("so101_driver".into()),
            },
            cerulion_core::TopicPublisherNode {
                publisher: 2,
                node_name: Some(crate::eye::source::BAG_PLAY_NODE.into()),
            },
            cerulion_core::TopicPublisherNode {
                publisher: 3,
                node_name: Some(format!("{}unit", crate::eye::source::RESIM_NODE_PREFIX)),
            },
            cerulion_core::TopicPublisherNode {
                publisher: 4,
                node_name: None,
            },
        ];

        // Transient listing error drops the frame, bounds to one lookup in the
        // drain, and does NOT blacklist the live publisher for the next drain.
        let mut listed = false;
        assert!(!filter.is_live_with("/obs", 1, &mut listed, || {
            calls += 1;
            Err::<Vec<_>, _>("transient")
        }));
        assert!(!filter.is_live_with("/obs", 1, &mut listed, || {
            calls += 1;
            Ok::<_, &str>(nodes.clone())
        }));
        assert_eq!(calls, 1, "at most one listing per drain");

        // Next drain succeeds: publisher 1 is live, 2/3/4 are cached as dropped.
        let mut listed = false;
        assert!(filter.is_live_with("/obs", 1, &mut listed, || {
            calls += 1;
            Ok::<_, &str>(nodes.clone())
        }));
        assert_eq!(calls, 2);
        // Steady-state lookups never re-list.
        assert!(
            filter.is_live_with("/obs", 1, &mut false, || -> Result<_, &str> {
                panic!("cached live publisher must not re-list");
            })
        );
        for dropped in [2u128, 3, 4] {
            assert!(
                !filter.is_live_with("/obs", dropped, &mut false, || -> Result<_, &str> {
                    panic!("cached dropped publisher {dropped} must not re-list");
                })
            );
        }

        // Unseen departed publisher (absent from Ok(listed)) is dropped and
        // remembered so later drains do not re-list it.
        let mut listed = false;
        assert!(!filter.is_live_with("/obs", 99, &mut listed, || {
            calls += 1;
            Ok::<_, &str>(nodes.clone())
        }));
        assert_eq!(calls, 3);
        assert!(
            !filter.is_live_with("/obs", 99, &mut false, || -> Result<_, &str> {
                panic!("departed publisher must not re-list on later drains");
            })
        );
    }

    fn send_ros_string(publisher: &mut cerulion_core::CerulionPublisher, text: &str) {
        let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
        proxy.set_data(text).expect("set");
        drop(proxy);
    }

    #[test]
    fn driver_observation_single_batch_keeps_live_over_replay_and_drops_departed_publisher() {
        let root = cerulion_core::testing::iceoryx_test_config();
        let tag = format!("rcpd_journal_batch_filter_{}", std::process::id());
        let mk = |name: &str| {
            TransportManager::init_for_test(
                TransportConfig {
                    node_name: name.to_owned(),
                    ..Default::default()
                },
                root.clone(),
            )
            .expect("transport")
        };
        let host_mgr = mk(&format!("{tag}_host"));
        let live_mgr = mk(&format!("{tag}_driver"));
        let replay_mgr = mk(crate::eye::source::BAG_PLAY_NODE);

        let config = JournalConfig {
            calls_topic: format!("/{tag}/commands"),
            results_topic: format!("/{tag}/outcomes"),
        };
        let obs_topic = format!("/{tag}/observations");
        let state = vec![crate::manifest::StateResource {
            name: super::DRIVER_OBSERVATION.into(),
            topic: obs_topic.clone(),
        }];
        let newest: super::NewestState = Arc::new(std::sync::Mutex::new(
            std::collections::BTreeMap::from([(super::DRIVER_OBSERVATION.into(), None)]),
        ));
        let latch = Arc::new(AtomicBool::new(false));
        let mut ports =
            super::Ports::open(&host_mgr, &config, &state, latch, newest.clone()).expect("ports");

        // 1. A publisher that connects, publishes, and departs BEFORE its
        //    frame is drained is unidentified and must be dropped.
        {
            let ghost_mgr = mk(&format!("{tag}_ghost"));
            let mut ghost_pub = ghost_mgr
                .create_publisher_simple(
                    &obs_topic,
                    cerulion_core::wire::MaxSliceLen::const_new(1024),
                )
                .expect("ghost pub");
            // Connect the subscriber to `ghost_pub` while it is alive (zero
            // frames sent yet, so `driver_sources` has not cached its id),
            // then send and drop both publisher and node before draining.
            ports.refresh_settled();
            send_ros_string(&mut ghost_pub, r#"{"seq":999,"from":"ghost"}"#);
        }
        ports.refresh_settled();
        assert!(
            newest
                .lock()
                .unwrap()
                .get(super::DRIVER_OBSERVATION)
                .and_then(|entry| entry.as_ref())
                .is_none(),
            "departed publisher frame must be dropped"
        );

        // 2. Single batch containing [live, replay] must keep the live frame.
        let mut live_pub = live_mgr
            .create_publisher_simple(
                &obs_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("live pub");
        let mut replay_pub = replay_mgr
            .create_publisher_simple(
                &obs_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("replay pub");
        send_ros_string(&mut live_pub, r#"{"seq":1,"from":"live"}"#);
        send_ros_string(&mut replay_pub, r#"{"seq":2,"from":"bag_play"}"#);
        ports.refresh_settled();

        let guard = newest.lock().unwrap();
        let frame = guard
            .get(super::DRIVER_OBSERVATION)
            .and_then(|entry| entry.as_ref())
            .expect("live frame kept from [live, replay] batch");
        assert_eq!(*frame.text, r#"{"seq":1,"from":"live"}"#);
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn driver_ports_drop_replay_publishers_while_accepting_live_ones() {
        let root = cerulion_core::testing::iceoryx_test_config();
        let tag = format!("rcpd_driver_replay_{}", std::process::id());
        let commands_topic = format!("/{tag}/commands");
        let outcomes_topic = format!("/{tag}/outcomes");
        let obs_topic = format!("/{tag}/observations");
        let wait = Duration::from_secs(5);
        let settle = Duration::from_millis(120);

        let mk = |name: &str| {
            TransportManager::init_for_test(
                TransportConfig {
                    node_name: name.to_owned(),
                    ..Default::default()
                },
                root.clone(),
            )
            .expect("transport")
        };

        let host_mgr = mk(&format!("{tag}_host"));
        let live_mgr = mk(&format!("{tag}_driver_live"));
        let play_mgr = mk(crate::eye::source::BAG_PLAY_NODE);
        let replay_mgr = mk(&format!("{}x", crate::eye::source::RESIM_NODE_PREFIX));

        let config = JournalConfig {
            calls_topic: commands_topic,
            results_topic: outcomes_topic.clone(),
        };
        let state = vec![crate::manifest::StateResource {
            name: super::DRIVER_OBSERVATION.into(),
            topic: obs_topic.clone(),
        }];
        let latch = Arc::new(AtomicBool::new(false));
        let journal =
            super::Journal::spawn(host_mgr, config, state, latch).expect("driver journal");

        let mut live_obs = live_mgr
            .create_publisher_simple(
                &obs_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("live obs");
        let mut play_obs = play_mgr
            .create_publisher_simple(
                &obs_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("play obs");
        let mut live_out = live_mgr
            .create_publisher_simple(
                &outcomes_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("live out");
        let mut play_out = play_mgr
            .create_publisher_simple(
                &outcomes_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("play out");

        // 1. cerulion_bag_play observations alone are never accepted.
        send_ros_string(
            &mut play_obs,
            &serde_json::json!({"seq": 100, "from": "bag_play"}).to_string(),
        );
        tokio::time::sleep(settle).await;
        assert!(journal.decoded_so_far().await);
        assert!(
            journal
                .state_sample(super::DRIVER_OBSERVATION, false)
                .expect("sample")
                .is_none(),
            "bag_play observations must be dropped"
        );

        // 2. Live observation is accepted; following bag_play frame does not overwrite it.
        send_ros_string(
            &mut live_obs,
            &serde_json::json!({"seq": 1, "from": "live"}).to_string(),
        );
        send_ros_string(
            &mut play_obs,
            &serde_json::json!({"seq": 102, "from": "bag_play"}).to_string(),
        );
        let deadline = Instant::now() + wait;
        let seen = loop {
            if let Ok(Some((text, _))) = journal.state_sample(super::DRIVER_OBSERVATION, false) {
                if let Ok(val) = serde_json::from_str::<serde_json::Value>(&text) {
                    if val["seq"].as_u64() == Some(1) {
                        break val;
                    }
                }
            }
            assert!(Instant::now() < deadline, "timed out waiting for live obs");
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        assert_eq!(seen["from"], "live");
        tokio::time::sleep(settle).await;
        assert!(journal.decoded_so_far().await);
        let (latest_text, _) = journal
            .state_sample(super::DRIVER_OBSERVATION, false)
            .expect("sample")
            .expect("live observation retained");
        let latest: serde_json::Value = serde_json::from_str(&latest_text).expect("json");
        assert_eq!(latest["seq"], 1);
        assert_eq!(latest["from"], "live");

        // 3. cerulion_bag_play outcome carrying the pending call_id must NOT
        //    complete the call; only the live driver's outcome completes it.
        let call_id = 42u64;
        let mut dispatch = journal.submit_arm(
            call_id,
            serde_json::json!({"call_id": call_id, "tool": "hold", "args": {}}).to_string(),
            wait,
            super::ArmLane::Hold,
            Vec::new(),
            None,
        );
        assert!(dispatch.published().await);

        send_ros_string(
            &mut play_out,
            &serde_json::json!({"call_id": call_id, "outcome": "completed", "from": "bag_play"})
                .to_string(),
        );
        let mut answer_fut = Box::pin(dispatch.answer());
        tokio::select! {
            biased;
            res = &mut answer_fut => {
                panic!("bag_play outcome must not complete pending call: {res:?}");
            }
            () = tokio::time::sleep(settle) => {}
        }
        send_ros_string(
            &mut live_out,
            &serde_json::json!({"call_id": call_id, "outcome": "completed", "from": "live"})
                .to_string(),
        );
        let answer = tokio::time::timeout(wait, answer_fut)
            .await
            .expect("live outcome answered")
            .expect("live outcome ok");
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&answer).unwrap()["from"],
            "live"
        );

        // 4. Swap bag_play for cerulion_replay_x (topics default to 2 publisher
        //    slots) and verify the same exclusion on observations and outcomes.
        drop(play_obs);
        drop(play_out);
        let mut replay_obs = replay_mgr
            .create_publisher_simple(
                &obs_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("replay obs");
        let mut replay_out = replay_mgr
            .create_publisher_simple(
                &outcomes_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("replay out");

        send_ros_string(
            &mut replay_obs,
            &serde_json::json!({"seq": 103, "from": "replay_x"}).to_string(),
        );
        tokio::time::sleep(settle).await;
        assert!(journal.decoded_so_far().await);
        let (latest_text, _) = journal
            .state_sample(super::DRIVER_OBSERVATION, false)
            .expect("sample")
            .expect("live observation still retained");
        let latest: serde_json::Value = serde_json::from_str(&latest_text).expect("json");
        assert_eq!(latest["seq"], 1);
        assert_eq!(latest["from"], "live");

        let call_id_2 = 43u64;
        let mut dispatch_2 = journal.submit_arm(
            call_id_2,
            serde_json::json!({"call_id": call_id_2, "tool": "hold", "args": {}}).to_string(),
            wait,
            super::ArmLane::Hold,
            Vec::new(),
            None,
        );
        assert!(dispatch_2.published().await);
        send_ros_string(
            &mut replay_out,
            &serde_json::json!({"call_id": call_id_2, "outcome": "completed", "from": "replay_x"})
                .to_string(),
        );
        let mut answer_fut_2 = Box::pin(dispatch_2.answer());
        tokio::select! {
            biased;
            res = &mut answer_fut_2 => {
                panic!("replay_x outcome must not complete pending call: {res:?}");
            }
            () = tokio::time::sleep(settle) => {}
        }
        send_ros_string(
            &mut live_out,
            &serde_json::json!({"call_id": call_id_2, "outcome": "completed", "from": "live"})
                .to_string(),
        );
        let answer_2 = tokio::time::timeout(wait, answer_fut_2)
            .await
            .expect("live outcome 2 answered")
            .expect("live outcome 2 ok");
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&answer_2).unwrap()["from"],
            "live"
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn journal_without_driver_still_accepts_replay_node_names() {
        let root = cerulion_core::testing::iceoryx_test_config();
        let tag = format!("rcpd_nodriver_replay_{}", std::process::id());
        let calls_topic = format!("/{tag}/calls");
        let results_topic = format!("/{tag}/results");
        let state_topic = format!("/{tag}/state");
        let wait = Duration::from_secs(5);

        let mk = |name: &str| {
            TransportManager::init_for_test(
                TransportConfig {
                    node_name: name.to_owned(),
                    ..Default::default()
                },
                root.clone(),
            )
            .expect("transport")
        };

        let host_mgr = mk(&format!("{tag}_host"));
        let play_mgr = mk(crate::eye::source::BAG_PLAY_NODE);

        let config = JournalConfig {
            calls_topic: calls_topic.clone(),
            results_topic: results_topic.clone(),
        };
        let state = vec![crate::manifest::StateResource {
            name: "pose".into(),
            topic: state_topic.clone(),
        }];
        let latch = Arc::new(AtomicBool::new(false));
        let journal =
            super::Journal::spawn(host_mgr, config, state, latch).expect("ordinary journal");

        let calls_tap = play_mgr.create_subscriber(&calls_topic).expect("calls tap");
        let mut play_state = play_mgr
            .create_publisher_simple(
                &state_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("play state");
        let mut play_results = play_mgr
            .create_publisher_simple(
                &results_topic,
                cerulion_core::wire::MaxSliceLen::const_new(1024),
            )
            .expect("play results");

        send_ros_string(
            &mut play_state,
            &serde_json::json!({"seq": 7, "from": "bag_play"}).to_string(),
        );
        let deadline = Instant::now() + wait;
        let seen = loop {
            if let Ok(Some((text, _))) = journal.state_sample("pose", false) {
                if let Ok(val) = serde_json::from_str::<serde_json::Value>(&text) {
                    if val["seq"].as_u64() == Some(7) {
                        break val;
                    }
                }
            }
            assert!(Instant::now() < deadline, "timed out waiting for pose");
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        assert_eq!(seen["from"], "bag_play");

        let call_id = 77u64;
        let call_fut = tokio::spawn({
            let journal = journal.clone();
            async move {
                journal
                    .call(
                        call_id,
                        serde_json::json!({"call_id": call_id, "tool": "ping", "args": {}})
                            .to_string(),
                        wait,
                        false,
                    )
                    .await
            }
        });
        // Observe the published call on `calls_tap` before answering so the
        // journal has registered `call_id` in `pending`.
        let tap_deadline = Instant::now() + wait;
        loop {
            let frames = super::drain_strings(&calls_tap, &calls_topic);
            if frames.iter().any(|text| {
                serde_json::from_str::<serde_json::Value>(text)
                    .ok()
                    .and_then(|v| v["call_id"].as_u64())
                    == Some(call_id)
            }) {
                break;
            }
            assert!(Instant::now() < tap_deadline, "timed out waiting for call");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        send_ros_string(
            &mut play_results,
            &serde_json::json!({"call_id": call_id, "ok": true, "from": "bag_play"}).to_string(),
        );
        let reply = tokio::time::timeout(wait, call_fut)
            .await
            .expect("call finished")
            .expect("task joined")
            .expect("call ok");
        assert_eq!(reply["from"], "bag_play");
    }
    impl super::Ports {
        /// Drain state and wait for the observation decoder.
        fn refresh_settled(&mut self) {
            self.refresh_state();
            if let Some(decoder) = &self.decoder {
                decoder.settle();
            }
        }
    }
}
