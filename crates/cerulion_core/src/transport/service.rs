// SPDX-License-Identifier: AGPL-3.0-only
//! Deterministic request-response (services) over Cerulion pub/sub.
//!
//! ROS 2's rmw layer makes services MANDATORY (rcl init fails on missing
//! symbols) and actions decompose into services + topics at the rcl
//! level — so `rmw_cerulion` cannot exist without a request-response
//! primitive. This module implements
//! **services as correlated topics** — the public contract carries an
//! explicit correlation envelope, and the carrier can later be swapped to
//! iceoryx2's native request-response ports behind the same API.
//!
//! # Topology
//!
//! ```text
//! client                                  server
//!   │  publish  svc/{service}/request       │  (one topic, N clients)
//!   │ ───────────────────────────────────►  │  FIFO drain (non-coalescing)
//!   │                                       │
//!   │  subscribe svc/{service}/reply/{guid} │  (one topic PER CLIENT)
//!   │ ◄───────────────────────────────────  │  lazy publisher per client
//! ```
//!
//! Per-client reply topics (instead of one shared reply topic) mean a
//! client is never woken by — and never drains — another client's
//! replies. The reply-topic name embeds the client GUID in hex (32
//! chars), keeping well within iceoryx2's service-name length limit for
//! realistic service names.
//!
//! The server keeps a reply publisher and a request-sequence entry per
//! client GUID, and forgets a client whose reply topic has no subscriber
//! left: when a request arrives from a GUID it holds no entry for, it checks
//! every other client it holds and drops the departed ones, and a response that
//! reaches no subscriber drops that client's entries. A client that is
//! dropped and recreated under a new GUID (an `rmw_cerulion` client after a
//! restart) therefore leaves nothing behind once the next new client sends
//! a request. A client in a process that crashed counts as present until
//! iceoryx2's dead-node cleanup removes its subscriber.
//!
//! # Wire format
//!
//! Each frame is a normal Cerulion wire frame published via
//! `publish_raw`:
//!
//! ```text
//! [WireHeader (40 B)][ServiceEnvelope (24 B)][opaque payload …]
//! ```
//!
//! The envelope carries the rmw correlation contract verbatim
//! (`rmw_request_id_t`: 16-byte writer GUID + i64 sequence number), so
//! the rmw bridge maps 1:1 with no translation table. The payload is
//! opaque bytes — for the rmw bridge that is the CDR-serialized
//! request/response (services are NOT the zero-copy hot path; the
//! design accepts 1 copy per service message, matching
//! `rmw_iceoryx`).
//!
//! # Taking: one message per call, never a drain-everything pass
//!
//! Both take paths —
//! [`ServiceClient::try_take_one_response`] and
//! [`ServiceServer::try_take_one_request`] — deliver AT MOST ONE message
//! per call and return whether they delivered one; call again to take the
//! next. That is the rmw take contract (`rmw_take_request` /
//! `rmw_take_response` hand ONE message to rcl per call), and it is the
//! only shape the sole production consumer of this module ever drives.
//!
//! There is deliberately NO drain-everything counterpart. A caller that
//! takes one at a time loses nothing: the take is FIFO and
//! non-coalescing, so what it does not take stays queued behind it
//! (Principle #6). A drain-everything call, by contrast, forces its
//! caller to buffer or discard the surplus it never asked for — and the
//! one caller that exists must hand back exactly one. The two halves of
//! the pair would only ever be reached from tests; they
//! are absent rather than kept as a symmetric-looking API that
//! production must remember not to call.
//!
//! # Determinism (Principles #2, #7)
//!
//! Nothing in this module reads the wall clock or any RNG:
//!
//! - Client GUIDs are a pure function of `(node_id, service, instance)`
//!   — see [`derive_client_guid`]. Same inputs → same GUID, every run.
//!   A caller may pass its own GUID instead: `rmw_cerulion` passes a
//!   host-unique entity gid (process id included), which differs per run,
//!   so a restarted `rmw_cerulion` client replies on a new topic.
//! - Sequence numbers are a per-client monotonic counter starting at 1,
//!   or at the number the caller gives
//!   [`ServiceClient::start_sequence_at`].
//! - Which clients a server still holds (see "Topology") depends on whether
//!   their reply subscribers are attached when a new client's first request
//!   is taken, so the request-sequence diagnostics of a client that left and
//!   came back under the same GUID depend on when it left.
//! - Timestamps come from the transport's [`Clock`] (the `VirtualClock`
//!   under replay).
//! - Requests are taken through the subscriber's FIFO, non-coalescing
//!   `try_receive_one` — NEVER the latest-wins `try_view` path (a
//!   coalesced request would be silently lost; Principle #6).
//!
//! Truth is in the data: correlation lives in the envelope bytes on the
//! wire, not in callback identity (Principle #2).
//!
//! # Loss bounds (read this before relying on services)
//!
//! The carrier is iceoryx2 pub/sub with a BOUNDED safe-overflow queue
//! (`subscriber_buffer_size`, default 16): when more than that many
//! requests (or responses) accumulate between drains, the OLDEST are
//! displaced. The drains themselves are FIFO and non-coalescing — the
//! loss can only happen in the queue behind them. Mitigations:
//!
//! - The server WARNS on per-client sequence gaps (the wire carries the
//!   evidence — contiguous client sequences from 1), so displacement is
//!   never silent.
//! - `send_response` WARNS when a response reaches zero subscribers.
//! - There is NO timeout/retransmit layer here: the caller owns its deadline and
//!   any resend. A caller that waits for [`ServiceClient::server_available`]
//!   before it sends once is not exposed to a request sent before a new server
//!   can receive it: that count is the one a send goes by.
//!
//! # Known limits
//!
//! - The `svc/` topic prefix is shared namespace: a plain data topic
//!   literally named `svc/x/request` would collide with service `x`'s
//!   request channel. Schema-hash gating degrades this loudly (foreign
//!   frames warn + skip) but treat `svc/` as RESERVED for services.
//! - `ServiceServer` keeps one lazily-created reply publisher per client
//!   GUID until that client's reply subscriber is gone (see "Topology"). A
//!   client in a crashed process holds its entries until iceoryx2 removes
//!   the dead process's ports.
//! - The 16-byte GUID matches `RMW_GID_STORAGE_SIZE` on ROS 2 Iron and
//!   later (Humble used 24 — not a target).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock, Weak};
use std::time::{Duration, Instant};

use iceoryx2::port::notifier::Notifier;
use iceoryx2::port::publisher::Publisher;
use iceoryx2::service::port_factory::PortFactory as _;

use super::events::PubSubEvent;
use super::notify_delivery_latch::{
    ListenerCountTiming, NotifyDeliveryAction, NotifyDeliveryLatch,
};
use super::rmw_graph_registry::RmwGraphChangeWatcher;
use super::CerService;

/// Cap on pre-warmed reply publishers per action send_goal server so a
/// misbehaving burst of idle clients cannot exhaust the process FD limit.
const MAX_PREWARMED_REPLY_PUBS_PER_SERVER: usize = 32;

/// Minimum interval between CerService::list scans triggered by graph-change
/// bursts during bringup.
const GRAPH_SCAN_DEBOUNCE: Duration = Duration::from_millis(150);

/// Low-rate fallback tick while at least one ServiceServer is alive.
const PREWARM_FALLBACK_TICK: Duration = Duration::from_secs(5);

/// True when service is a ROS 2 action send_goal service.
///
/// Pre-warming reply publishers is strictly scoped to /_action/send_goal to
/// eliminate first-goal disk stalls while keeping idle cancel_goal,
/// get_result, parameter, and lifecycle service pairs at zero extra FDs.
fn is_action_send_goal_service(service: &str) -> bool {
    let norm = normalize_service(service);
    norm == "_action/send_goal" || norm.ends_with("/_action/send_goal")
}

/// Parse the 32-hex-char client GUID from a reply topic matching reply_prefix
/// (svc/{norm}/reply/).
fn parse_reply_guid(topic: &str, reply_prefix: &str) -> Option<[u8; 16]> {
    let hex = topic.strip_prefix(reply_prefix)?;
    if hex.len() != 32 {
        return None;
    }
    let mut guid = [0u8; 16];
    for (i, byte) in guid.iter_mut().enumerate() {
        *byte = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).ok()?;
    }
    Some(guid)
}

/// No-listener publisher for a single-writer service reply topic.
///
/// Reply topics have history_size == 0, never deliver retained history, and
/// never use notify elision. Keeping this separate from the ABI-pinned
/// CerulionPublisher omits the unused server-side event listener (saving 4
/// kept FDs and 1 .port_tag fsync per client) with zero ABI impact.
pub(crate) struct ReplyPublisher {
    topic: Arc<str>,
    publisher: Publisher<CerService, [u8], ()>,
    notifier: Notifier<CerService>,
    event_service: iceoryx2::service::port_factory::event::PortFactory<CerService>,
    notify_delivery_latch: NotifyDeliveryLatch,
}

impl ReplyPublisher {
    pub(crate) fn new(
        topic: Arc<str>,
        publisher: Publisher<CerService, [u8], ()>,
        notifier: Notifier<CerService>,
        event_service: iceoryx2::service::port_factory::event::PortFactory<CerService>,
    ) -> Self {
        Self {
            topic,
            publisher,
            notifier,
            event_service,
            notify_delivery_latch: NotifyDeliveryLatch::new(),
        }
    }

    /// Publish a pre-built raw wire frame using safe iceoryx2 slice write.
    fn publish_raw(&self, data: &[u8]) -> TransportResult<usize> {
        let sample = self.publisher.loan_slice_uninit(data.len()).map_err(|e| {
            crate::error::TransportError::Loan {
                topic: self.topic.to_string(),
                reason: format!("{e}"),
            }
        })?;
        let sample = sample.write_from_slice(data);
        sample
            .send()
            .map_err(|e| crate::error::TransportError::Publish {
                topic: self.topic.to_string(),
                reason: format!("{e}"),
            })
    }

    /// Wake the client reply subscriber via SentSample.
    fn notify_sent_sample(&self) -> Result<usize, iceoryx2::port::notifier::NotifierNotifyError> {
        let result = self
            .notifier
            .notify_with_custom_event_id(PubSubEvent::SentSample.into());
        let triggered = *result.as_ref().unwrap_or(&0);
        if self.notify_delivery_latch.needs_classification(triggered) {
            let live_n = self.event_service.dynamic_config().number_of_listeners();
            match self.notify_delivery_latch.on_notify(
                triggered,
                live_n,
                ListenerCountTiming::AfterNotify,
            ) {
                NotifyDeliveryAction::None => {}
                NotifyDeliveryAction::Warn { undelivered } => {
                    tracing::warn!(
                        topic = %self.topic,
                        triggered,
                        listeners = live_n,
                        undelivered,
                        "SentSample notify on service reply reached fewer listeners than attached"
                    );
                }
                NotifyDeliveryAction::Debug {
                    undelivered,
                    suppressed,
                } => {
                    tracing::debug!(
                        topic = %self.topic,
                        triggered,
                        listeners = live_n,
                        undelivered,
                        suppressed,
                        "SentSample notify on service reply still failing (suppressed)"
                    );
                }
                NotifyDeliveryAction::Recovered { suppressed } => {
                    tracing::info!(
                        topic = %self.topic,
                        triggered,
                        listeners = live_n,
                        suppressed,
                        "SentSample notify on service reply recovered"
                    );
                }
            }
        }
        result
    }
}

enum ReplySlot {
    Creating,
    Ready(Arc<ReplyPublisher>),
}

struct ServerReplyState {
    service: String,
    request_topic: String,
    reply_prefix: String,
    prewarm_enabled: bool,
    reply_max_slice_len: MaxSliceLen,
    transport: Arc<TransportManager>,
    /// The request data service, opened once when the server is created and
    /// shared so the worker can read its live port counts straight from
    /// shared memory. `None` when that open failed; the gate then lets the
    /// scan run and discovery falls back as before.
    request_ports: Option<
        Arc<
            iceoryx2::service::port_factory::publish_subscribe::PortFactory<
                super::CerService,
                [u8],
                (),
            >,
        >,
    >,
    /// Per-client reply publisher slots, separate from request_sub so
    /// off-thread pre-warm and departed-client cleanup never hold the server
    /// lock across disk I/O.
    slots: Mutex<BTreeMap<[u8; 16], ReplySlot>>,
    slot_cv: Condvar,
    /// Highest sequence seen per client (also read/pruned by off-thread
    /// departed-client cleanup).
    last_seen_seq: Mutex<BTreeMap<[u8; 16], i64>>,
    sweep_requested: AtomicBool,
    sweep_exclude_guid: Mutex<Option<[u8; 16]>>,
    /// Clients whose response reached no subscriber. The worker drops them
    /// without probing, as the response path used to do inline.
    void_reply_guids: Mutex<BTreeSet<[u8; 16]>>,
}

impl ServerReplyState {
    fn get_or_create_reply_pub(&self, guid: &[u8; 16]) -> TransportResult<Arc<ReplyPublisher>> {
        loop {
            let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
            match slots.get(guid) {
                Some(ReplySlot::Ready(pub_arc)) => return Ok(Arc::clone(pub_arc)),
                Some(ReplySlot::Creating) => {
                    let _guard = self.slot_cv.wait(slots).unwrap_or_else(|e| e.into_inner());
                    continue;
                }
                None => {
                    slots.insert(*guid, ReplySlot::Creating);
                }
            }
            drop(slots);

            let topic = reply_topic(&self.service, guid);
            let created = self.transport.create_reply_publisher(
                &topic,
                self.reply_max_slice_len,
                TopicServiceConfig::for_service_reply(self.transport.subscriber_buffer_size()),
            );

            let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
            match created {
                Ok(publisher) => {
                    let arc = Arc::new(publisher);
                    slots.insert(*guid, ReplySlot::Ready(Arc::clone(&arc)));
                    self.slot_cv.notify_all();
                    tracing::debug!(
                        service = %self.service,
                        topic = %topic,
                        "service reply publisher created for client"
                    );
                    return Ok(arc);
                }
                Err(err) => {
                    slots.remove(guid);
                    self.slot_cv.notify_all();
                    return Err(err);
                }
            }
        }
    }

    /// Caller must have verified the sole-server gate (exactly one subscriber
    /// on the request topic) for this server.
    fn try_prewarm_guid(&self, guid: &[u8; 16]) {
        {
            let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
            if slots.contains_key(guid) || slots.len() >= MAX_PREWARMED_REPLY_PUBS_PER_SERVER {
                return;
            }
            slots.insert(*guid, ReplySlot::Creating);
        }

        let topic = reply_topic(&self.service, guid);
        // Only pre-warm a reply topic whose client is still subscribed.
        let client_live = self
            .transport
            .topic_subscriber_count_checked(&topic)
            .is_some_and(|n| n > 0);
        let created = if client_live {
            Some(self.transport.create_reply_publisher(
                &topic,
                self.reply_max_slice_len,
                TopicServiceConfig::for_service_reply(self.transport.subscriber_buffer_size()),
            ))
        } else {
            None
        };

        let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        match created {
            Some(Ok(publisher)) => {
                slots.insert(*guid, ReplySlot::Ready(Arc::new(publisher)));
                tracing::debug!(
                    service = %self.service,
                    topic = %topic,
                    "pre-warmed service reply publisher for discovered client"
                );
            }
            Some(Err(err)) => {
                slots.remove(guid);
                tracing::debug!(
                    service = %self.service,
                    topic = %topic,
                    error = %err,
                    "pre-warm skipped for reply topic (will fall back on first reply)"
                );
            }
            None => {
                slots.remove(guid);
            }
        }
        self.slot_cv.notify_all();
    }

    fn sweep_departed_clients(&self) {
        #[cfg(any(test, feature = "test-helpers"))]
        {
            *LAST_SWEEP_THREAD.lock().unwrap_or_else(|e| e.into_inner()) = Some((
                std::thread::current().name().map(str::to_owned),
                std::thread::current().id(),
            ));
            SWEEP_RUNS.fetch_add(1, Ordering::Relaxed);
        }
        let void_guids = std::mem::take(
            &mut *self
                .void_reply_guids
                .lock()
                .unwrap_or_else(|e| e.into_inner()),
        );
        let exclude = self
            .sweep_exclude_guid
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take();
        let mut guids: BTreeSet<[u8; 16]> = {
            let seq = self.last_seen_seq.lock().unwrap_or_else(|e| e.into_inner());
            seq.keys().copied().collect()
        };
        {
            let slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
            for (guid, slot) in slots.iter() {
                if matches!(slot, ReplySlot::Ready(_)) {
                    guids.insert(*guid);
                }
            }
        }
        if let Some(arrived) = exclude {
            guids.remove(&arrived);
        }
        let mut departed: Vec<[u8; 16]> = void_guids.iter().copied().collect();
        for guid in &departed {
            guids.remove(guid);
        }
        if guids.is_empty() && departed.is_empty() {
            return;
        }

        let mut unprobed = 0usize;
        let mut first_unprobed = None;
        for guid in guids {
            let topic = reply_topic(&self.service, &guid);
            match self.transport.topic_subscriber_count_checked(&topic) {
                Some(0) => {
                    tracing::debug!(
                        service = %self.service,
                        topic = %topic,
                        "service client departed; its reply publisher is dropped"
                    );
                    departed.push(guid);
                }
                Some(_) => {}
                None => {
                    unprobed += 1;
                    first_unprobed.get_or_insert(topic);
                }
            }
        }
        if unprobed > 0 {
            tracing::warn!(
                service = %self.service,
                clients = unprobed,
                first_topic = first_unprobed.as_deref().unwrap_or(""),
                "could not probe the reply topics of these service clients for a \
                 subscriber; their reply publishers are kept"
            );
        }
        if departed.is_empty() {
            return;
        }
        let mut to_drop = Vec::with_capacity(departed.len());
        {
            let mut slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
            for guid in &departed {
                if matches!(slots.get(guid), Some(ReplySlot::Ready(_))) {
                    if let Some(slot) = slots.remove(guid) {
                        to_drop.push(slot);
                    }
                }
            }
        }
        {
            let mut seq = self.last_seen_seq.lock().unwrap_or_else(|e| e.into_inner());
            for guid in &departed {
                seq.remove(guid);
            }
        }
        // Drop all departed reply publishers outside locks so unlink syscalls
        // never block request handling or response sending.
        drop(to_drop);
    }

    /// Zero-disk-I/O gate for the `list_topics()` discovery scan: true when
    /// this server is the sole request subscriber, is below the pre-warm cap,
    /// and has more request publishers than known clients.
    ///
    /// On the 5 s periodic tick, `sweep_departed_clients()` runs first so
    /// departed clients drop out of `known` before this gate is checked; if
    /// steady-state `publishers <= known`, `list_topics()` is skipped. The
    /// lazy fallback on the client's first request still covers any short
    /// same-count A-leaves/B-joins window between sweeps.
    fn wants_list_scan(&self) -> bool {
        let Some(request_ports) = self.request_ports.as_ref() else {
            return true;
        };
        let cfg = request_ports.dynamic_config();
        let (publishers, subscribers) = (cfg.number_of_publishers(), cfg.number_of_subscribers());
        if subscribers != 1 {
            return false;
        }
        let slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        if slots.len() >= MAX_PREWARMED_REPLY_PUBS_PER_SERVER {
            return false;
        }
        let known = slots
            .values()
            .filter(|slot| matches!(slot, ReplySlot::Ready(_)))
            .count();
        publishers > known
    }

    /// Sole-server gate read from the already-open request data service.
    fn is_sole_request_server(&self) -> bool {
        self.request_ports
            .as_ref()
            .is_none_or(|request_ports| request_ports.dynamic_config().number_of_subscribers() == 1)
    }

    fn known_client_count(&self) -> usize {
        let slots = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        slots
            .values()
            .filter(|slot| matches!(slot, ReplySlot::Ready(_)))
            .count()
    }

    fn tracked_client_count(&self) -> usize {
        self.last_seen_seq
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .len()
    }
}

#[cfg(any(test, feature = "test-helpers"))]
static LAST_SWEEP_THREAD: Mutex<Option<(Option<String>, std::thread::ThreadId)>> = Mutex::new(None);
#[cfg(any(test, feature = "test-helpers"))]
static SWEEP_RUNS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Test seam: name and id of the thread that last ran departed-client
/// cleanup.
#[cfg(any(test, feature = "test-helpers"))]
pub fn last_departed_cleanup_thread_for_test() -> Option<(Option<String>, std::thread::ThreadId)> {
    LAST_SWEEP_THREAD
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .clone()
}

/// Test seam: how many times departed-client cleanup has run.
#[cfg(any(test, feature = "test-helpers"))]
pub fn departed_cleanup_runs_for_test() -> u64 {
    SWEEP_RUNS.load(Ordering::Relaxed)
}

#[cfg(any(test, feature = "test-helpers"))]
static PREWARM_LIST_SCANS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
#[cfg(any(test, feature = "test-helpers"))]
static PREWARM_DIRTY_GEN: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
#[cfg(any(test, feature = "test-helpers"))]
static PREWARM_EVALUATED_GEN: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
#[cfg(any(test, feature = "test-helpers"))]
static LAST_DIRECT_PREWARM_THREAD: Mutex<Option<(Option<String>, std::thread::ThreadId)>> =
    Mutex::new(None);

/// Test seam: how many `list_topics()` scans the pre-warm worker has run.
#[cfg(any(test, feature = "test-helpers"))]
pub fn prewarm_list_scans_for_test() -> u64 {
    PREWARM_LIST_SCANS.load(Ordering::Relaxed)
}

/// Test seam: latest pre-warm dirty generation queued on `cer-svc-prewarm`.
#[cfg(any(test, feature = "test-helpers"))]
pub fn prewarm_dirty_generation_for_test() -> u64 {
    PREWARM_DIRTY_GEN.load(Ordering::Acquire)
}

/// Test seam: latest pre-warm dirty generation whose `wants_list_scan()` gate
/// evaluation (and any resulting `list_topics()` scan) has completed on
/// `cer-svc-prewarm`.
#[cfg(any(test, feature = "test-helpers"))]
pub fn prewarm_evaluated_generation_for_test() -> u64 {
    PREWARM_EVALUATED_GEN.load(Ordering::Acquire)
}

/// Test seam: name and id of the thread that last ran a direct in-process
/// client pre-warm.
#[cfg(any(test, feature = "test-helpers"))]
pub fn last_direct_prewarm_thread_for_test() -> Option<(Option<String>, std::thread::ThreadId)> {
    LAST_DIRECT_PREWARM_THREAD
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .clone()
}

/// In-process client announcement: (transport pointer key, normalized
/// request topic, client GUID). The pointer is only compared, never
/// dereferenced.
struct DirectPrewarmNotify {
    transport_key: usize,
    request_topic: String,
    guid: [u8; 16],
}

struct DirectWorkerState {
    servers: Vec<Weak<ServerReplyState>>,
    direct: Vec<DirectPrewarmNotify>,
}

/// Dedicated fast-lane worker for in-process `send_goal` client pre-warming.
///
/// Kept on its own thread (`cer-svc-direct`) and lock so intra-process clients
/// never wait behind an in-flight `list_topics()` discovery scan on
/// `cer-svc-prewarm`. Spawned lazily on the first `prewarm_enabled` server
/// registration and parked with zero FDs and only `Weak` refs while idle.
struct DirectPrewarmWorker {
    state: Mutex<DirectWorkerState>,
    cv: Condvar,
}

impl DirectPrewarmWorker {
    fn cell() -> &'static OnceLock<Arc<Self>> {
        static WORKER: OnceLock<Arc<DirectPrewarmWorker>> = OnceLock::new();
        &WORKER
    }

    fn get() -> Option<&'static Arc<Self>> {
        Self::cell().get()
    }

    fn global() -> &'static Arc<Self> {
        Self::cell().get_or_init(|| {
            let worker = Arc::new(DirectPrewarmWorker {
                state: Mutex::new(DirectWorkerState {
                    servers: Vec::new(),
                    direct: Vec::new(),
                }),
                cv: Condvar::new(),
            });
            let worker_bg = Arc::clone(&worker);
            let _ = std::thread::Builder::new()
                .name("cer-svc-direct".to_string())
                .spawn(move || worker_bg.run());
            worker
        })
    }

    fn register(&self, server: &Arc<ServerReplyState>) {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        state.servers.retain(|w| w.strong_count() > 0);
        state.servers.push(Arc::downgrade(server));
        self.cv.notify_one();
    }

    fn notify_client(&self, transport_key: usize, request_topic: String, guid: [u8; 16]) {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        state.servers.retain(|w| w.strong_count() > 0);
        if state.servers.is_empty() {
            state.direct.clear();
            return;
        }
        state.direct.push(DirectPrewarmNotify {
            transport_key,
            request_topic,
            guid,
        });
        self.cv.notify_one();
    }

    fn run(self: Arc<Self>) {
        loop {
            let (live_servers, direct) = {
                let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
                loop {
                    state.servers.retain(|w| w.strong_count() > 0);
                    if state.servers.is_empty() {
                        state.direct.clear();
                    }
                    if !state.direct.is_empty() {
                        break;
                    }
                    state = self.cv.wait(state).unwrap_or_else(|e| e.into_inner());
                }
                let direct = std::mem::take(&mut state.direct);
                let live: Vec<_> = state.servers.iter().filter_map(Weak::upgrade).collect();
                (live, direct)
            };

            for notify in &direct {
                for server in &live_servers {
                    if Arc::as_ptr(&server.transport) as usize != notify.transport_key
                        || server.request_topic != notify.request_topic
                    {
                        continue;
                    }
                    if server.is_sole_request_server() {
                        #[cfg(any(test, feature = "test-helpers"))]
                        {
                            *LAST_DIRECT_PREWARM_THREAD
                                .lock()
                                .unwrap_or_else(|e| e.into_inner()) = Some((
                                std::thread::current().name().map(str::to_owned),
                                std::thread::current().id(),
                            ));
                        }
                        server.try_prewarm_guid(&notify.guid);
                    }
                }
            }
        }
    }
}

struct PrewarmWorkerState {
    servers: Vec<Weak<ServerReplyState>>,
    wake_generation: u64,
    prewarm_dirty: bool,
    #[cfg(any(test, feature = "test-helpers"))]
    prewarm_dirty_gen: u64,
}

struct ServicePrewarmWorker {
    state: Mutex<PrewarmWorkerState>,
    cv: Condvar,
}

impl ServicePrewarmWorker {
    fn global() -> &'static Arc<Self> {
        static WORKER: OnceLock<Arc<ServicePrewarmWorker>> = OnceLock::new();
        WORKER.get_or_init(|| {
            let worker = Arc::new(ServicePrewarmWorker {
                state: Mutex::new(PrewarmWorkerState {
                    servers: Vec::new(),
                    wake_generation: 0,
                    prewarm_dirty: false,
                    #[cfg(any(test, feature = "test-helpers"))]
                    prewarm_dirty_gen: 0,
                }),
                cv: Condvar::new(),
            });
            let worker_bg = Arc::clone(&worker);
            let _ = std::thread::Builder::new()
                .name("cer-svc-prewarm".to_string())
                .spawn(move || worker_bg.run());
            worker
        })
    }

    fn register(&self, server: &Arc<ServerReplyState>) {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        state.servers.push(Arc::downgrade(server));
        if server.prewarm_enabled {
            state.prewarm_dirty = true;
            #[cfg(any(test, feature = "test-helpers"))]
            {
                state.prewarm_dirty_gen = state.prewarm_dirty_gen.wrapping_add(1);
                PREWARM_DIRTY_GEN.store(state.prewarm_dirty_gen, Ordering::Release);
            }
        }
        state.wake_generation = state.wake_generation.wrapping_add(1);
        self.cv.notify_one();
    }

    fn wake(&self, prewarm_dirty: bool) {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if prewarm_dirty {
            state.prewarm_dirty = true;
            #[cfg(any(test, feature = "test-helpers"))]
            {
                state.prewarm_dirty_gen = state.prewarm_dirty_gen.wrapping_add(1);
                PREWARM_DIRTY_GEN.store(state.prewarm_dirty_gen, Ordering::Release);
            }
        }
        state.wake_generation = state.wake_generation.wrapping_add(1);
        self.cv.notify_one();
    }

    fn run(self: Arc<Self>) {
        let mut watchers: BTreeMap<usize, RmwGraphChangeWatcher> = BTreeMap::new();
        let mut last_list_scan: Option<Instant> = None;
        let mut last_periodic = Instant::now();
        let mut seen_gen = 0u64;
        loop {
            #[cfg(any(test, feature = "test-helpers"))]
            let mut dirty_gen = 0u64;
            let (live_servers, should_prewarm, periodic) = {
                let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
                state.servers.retain(|w| w.strong_count() > 0);
                if state.servers.is_empty() {
                    // Release all graph watchers while idle so dropped
                    // TransportManagers are never retained by the singleton.
                    drop(state);
                    watchers.clear();
                    let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    while state.servers.is_empty() {
                        state = self.cv.wait(state).unwrap_or_else(|e| e.into_inner());
                    }
                    seen_gen = state.wake_generation;
                    last_periodic = Instant::now();
                    let prewarm = std::mem::take(&mut state.prewarm_dirty);
                    #[cfg(any(test, feature = "test-helpers"))]
                    {
                        dirty_gen = state.prewarm_dirty_gen;
                    }
                    let live: Vec<_> = state.servers.iter().filter_map(Weak::upgrade).collect();
                    (live, prewarm, false)
                } else {
                    if state.wake_generation == seen_gen {
                        // Wake at the periodic tick, or earlier when a pending
                        // scan only waits out the rest of the debounce window.
                        let mut timeout =
                            PREWARM_FALLBACK_TICK.saturating_sub(last_periodic.elapsed());
                        if state.prewarm_dirty {
                            let remaining = last_list_scan
                                .map(|last| GRAPH_SCAN_DEBOUNCE.saturating_sub(last.elapsed()))
                                .unwrap_or(Duration::ZERO);
                            timeout = timeout.min(remaining);
                        }
                        if !timeout.is_zero() {
                            let (guard, _) = self
                                .cv
                                .wait_timeout(state, timeout)
                                .unwrap_or_else(|e| e.into_inner());
                            state = guard;
                        }
                    }
                    seen_gen = state.wake_generation;
                    let periodic = last_periodic.elapsed() >= PREWARM_FALLBACK_TICK;
                    if periodic {
                        last_periodic = Instant::now();
                    }
                    state.servers.retain(|w| w.strong_count() > 0);
                    let prewarm = std::mem::take(&mut state.prewarm_dirty) || periodic;
                    #[cfg(any(test, feature = "test-helpers"))]
                    {
                        dirty_gen = state.prewarm_dirty_gen;
                    }
                    let live: Vec<_> = state.servers.iter().filter_map(Weak::upgrade).collect();
                    (live, prewarm, periodic)
                }
            };

            // Prune watchers for any TransportManager that no longer has a
            // live send_goal server.
            let mut active_prewarm_transports: BTreeMap<usize, Arc<TransportManager>> =
                BTreeMap::new();
            for server in &live_servers {
                if server.prewarm_enabled {
                    let key = Arc::as_ptr(&server.transport) as usize;
                    active_prewarm_transports
                        .entry(key)
                        .or_insert_with(|| Arc::clone(&server.transport));
                }
            }
            watchers.retain(|key, _| active_prewarm_transports.contains_key(key));
            for (&key, transport) in &active_prewarm_transports {
                if let std::collections::btree_map::Entry::Vacant(entry) = watchers.entry(key) {
                    let worker_cb = Arc::clone(&self);
                    if let Ok(watcher) = transport.watch_rmw_graph_changes(move || {
                        worker_cb.wake(true);
                    }) {
                        entry.insert(watcher);
                    }
                }
            }

            // 1. Departed-client cleanup for all services (off-thread). Runs
            // first on an explicit request or the 5 s periodic tick so departed
            // clients drop out of known_client_count before wants_list_scan().
            for server in &live_servers {
                let requested = server.sweep_requested.swap(false, Ordering::AcqRel);
                if requested || periodic {
                    server.sweep_departed_clients();
                }
            }

            // 2. Scoped /_action/send_goal discovery scan for clients that did
            // not announce in-process (other processes, client before server).
            if should_prewarm {
                if active_prewarm_transports.is_empty() {
                    #[cfg(any(test, feature = "test-helpers"))]
                    PREWARM_EVALUATED_GEN.store(dirty_gen, Ordering::Release);
                    continue;
                }
                let debounce_ok = last_list_scan
                    .map(|t| t.elapsed() >= GRAPH_SCAN_DEBOUNCE)
                    .unwrap_or(true);
                if !debounce_ok {
                    let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
                    state.prewarm_dirty = true;
                    continue;
                }
                let scan_servers: Vec<&Arc<ServerReplyState>> = live_servers
                    .iter()
                    .filter(|s| s.prewarm_enabled && s.wants_list_scan())
                    .collect();
                if scan_servers.is_empty() {
                    #[cfg(any(test, feature = "test-helpers"))]
                    PREWARM_EVALUATED_GEN.store(dirty_gen, Ordering::Release);
                    continue;
                }
                let mut topics_by_transport: BTreeMap<usize, Vec<String>> = BTreeMap::new();
                for server in &scan_servers {
                    let key = Arc::as_ptr(&server.transport) as usize;
                    if let std::collections::btree_map::Entry::Vacant(entry) =
                        topics_by_transport.entry(key)
                    {
                        #[cfg(any(test, feature = "test-helpers"))]
                        PREWARM_LIST_SCANS.fetch_add(1, Ordering::Relaxed);
                        if let Ok(topics) = server.transport.list_topics() {
                            entry.insert(topics);
                        }
                    }
                }
                #[cfg(any(test, feature = "test-helpers"))]
                PREWARM_EVALUATED_GEN.store(dirty_gen, Ordering::Release);
                // Stamp after the scan returns so a slow scan cannot make the
                // next one immediately eligible.
                last_list_scan = Some(Instant::now());
                for server in scan_servers {
                    let key = Arc::as_ptr(&server.transport) as usize;
                    let Some(topics) = topics_by_transport.get(&key) else {
                        continue;
                    };
                    if !server.is_sole_request_server() {
                        continue;
                    }
                    for topic in topics {
                        if let Some(guid) = parse_reply_guid(topic, &server.reply_prefix) {
                            server.try_prewarm_guid(&guid);
                        }
                    }
                }
            }
        }
    }
}

use crate::clock::Clock;
use crate::error::TransportResult;
use crate::wire::{fnv1a_hash, MaxSliceLen, WireHeader};

use super::failure_regime_latch::FailureRegimeLatch;
use super::frame_drop_latch::{
    report_envelope_intact, report_schema_hash_match, report_schema_hash_mismatch,
    report_short_envelope, FrameDropSite,
};
use super::publisher::CerulionPublisher;
use super::subscriber::CerulionSubscriber;
use super::{FullQueueSend, TopicServiceConfig, TransportManager};

/// Correlation envelope carried on every service frame, immediately
/// after the `WireHeader`. Mirrors `rmw_request_id_t` exactly:
/// 16-byte client (writer) GUID + i64 sequence number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ServiceEnvelope {
    /// The CLIENT's GUID — identifies which client a request came from
    /// (and therefore which reply topic the response goes to). Mint via
    /// [`derive_client_guid`] for replay-stable values.
    pub client_guid: [u8; 16],
    /// Client-minted sequence number; the response echoes it back
    /// verbatim. Starts at 1, monotonic per client.
    pub sequence: i64,
}

impl ServiceEnvelope {
    /// Wire size of the envelope in bytes.
    pub const SIZE: usize = 24;

    /// Serialize into `buf[..Self::SIZE]` (little-endian sequence).
    pub fn write_to_buf(&self, buf: &mut [u8]) {
        buf[..16].copy_from_slice(&self.client_guid);
        buf[16..24].copy_from_slice(&self.sequence.to_le_bytes());
    }

    /// Deserialize from `buf[..Self::SIZE]`. Returns `None` when the
    /// buffer is too short.
    pub fn read_from_buf(buf: &[u8]) -> Option<Self> {
        if buf.len() < Self::SIZE {
            return None;
        }
        let mut client_guid = [0u8; 16];
        client_guid.copy_from_slice(&buf[..16]);
        let mut seq = [0u8; 8];
        seq.copy_from_slice(&buf[16..24]);
        Some(Self {
            client_guid,
            sequence: i64::from_le_bytes(seq),
        })
    }
}

/// Derive a replay-stable client GUID from node identity.
///
/// A pure function of its inputs — NEVER wall-clock or RNG (Principle
/// #7: two runs of the same graph mint identical GUIDs, so recorded
/// service traffic replays bit-identically). Collision resistance is
/// best-effort (two FNV-1a hashes over salt-differentiated compositions
/// — decorrelated in practice, not formally independent); GUIDs only need to be unique among the live clients of one
/// service, where `instance` already disambiguates same-node clients.
pub fn derive_client_guid(node_id: &str, service: &str, instance: u64) -> [u8; 16] {
    // Normalize first so the SAME logical service spelled with or without a
    // leading slash ("/x" vs "x") mints the SAME replay-stable GUID —
    // matching request_topic/reply_topic, which also normalize (otherwise
    // a recording and a replay spelling the service differently
    // would desync the GUID from the reply topic).
    let service = normalize_service(service);
    let service = service.as_str();
    // Length-prefixed composition — a delimiter scheme is injectable
    // (node_id="p|q|p", service="q" collides with node_id="p",
    // service="q|p|q" in both orderings). Length
    // prefixes make the composed byte string a bijection of the inputs.
    let compose = |salt: u8| {
        let mut bytes = Vec::with_capacity(1 + 8 + node_id.len() + 8 + service.len() + 8);
        bytes.push(salt);
        bytes.extend_from_slice(&(node_id.len() as u64).to_le_bytes());
        bytes.extend_from_slice(node_id.as_bytes());
        bytes.extend_from_slice(&(service.len() as u64).to_le_bytes());
        bytes.extend_from_slice(service.as_bytes());
        bytes.extend_from_slice(&instance.to_le_bytes());
        bytes
    };
    let h1 = fnv1a_hash(&compose(1));
    let h2 = fnv1a_hash(&compose(2));
    let mut guid = [0u8; 16];
    guid[..8].copy_from_slice(&h1.to_le_bytes());
    guid[8..].copy_from_slice(&h2.to_le_bytes());
    guid
}

/// Normalize a service name into the middle chunk of an `svc/.../...`
/// topic. Collapses every run of slashes — leading, interior, AND trailing
/// — by dropping empty path segments, so an absolute ROS name
/// (`/compute_ik`) or a sloppily-formed one (`/ns//svc_x/`) never yields a
/// `svc//` double-slash. An empty path chunk is an INVALID zenoh key if the
/// topic is bridged cross-machine, and a standalone-API hazard even today;
/// the rmw path strips upstream (`runtime.rs`), but normalizing here
/// protects every other caller too. Inner namespace
/// boundaries (single slashes) are preserved.
///
/// A name that is empty or all-slashes normalizes to `""` — there is no
/// valid topic for it; `create_service_{client,server}` reject that loudly
/// via [`validate_service_name`] rather than emit a degenerate `svc//` key.
fn normalize_service(service: &str) -> String {
    service
        .split('/')
        .filter(|seg| !seg.is_empty())
        .collect::<Vec<_>>()
        .join("/")
}

/// Reject a service name that normalizes to empty (empty or all-slashes)
/// before it can build a degenerate `svc//request` topic. Returns the
/// failure reason as a `String` (mirroring [`validate_topic_name`]); the
/// caller maps it to the role-appropriate `TransportError` variant. Loud at
/// the API boundary (project rule: prefer a loud error over a silent malformed
/// key).
fn validate_service_name(service: &str) -> Result<(), String> {
    if normalize_service(service).is_empty() {
        return Err(format!(
            "service name '{service}' is empty after slash normalization \
             (empty or all-slashes) — cannot build a valid svc/ topic"
        ));
    }
    Ok(())
}

/// Topic carrying requests for `service`.
pub fn request_topic(service: &str) -> String {
    format!("svc/{}/request", normalize_service(service))
}

/// Per-client topic carrying replies for `service` to `client_guid`.
pub fn reply_topic(service: &str, client_guid: &[u8; 16]) -> String {
    let mut hex = String::with_capacity(32);
    for b in client_guid {
        use std::fmt::Write;
        write!(hex, "{b:02x}").expect("writing to String cannot fail");
    }
    format!("svc/{}/reply/{hex}", normalize_service(service))
}

/// Build one service wire frame: `[WireHeader][ServiceEnvelope][payload]`.
///
/// Fails loudly when the frame exceeds the wire format's u32 size field —
/// the receive path clamps to `total_size`, so an unchecked cast would
/// become silent truncation at the receiver if a future allocation
/// strategy ever allowed >4 GiB loans.
fn build_frame(
    service: &str,
    schema_hash: u64,
    envelope: &ServiceEnvelope,
    payload: &[u8],
    sequence_low: u32,
    timestamp_ns: u64,
) -> TransportResult<Vec<u8>> {
    let total_size = WireHeader::SIZE + ServiceEnvelope::SIZE + payload.len();
    let total_size_u32 =
        u32::try_from(total_size).map_err(|_| crate::error::TransportError::Publish {
            topic: service.to_string(),
            reason: format!("service frame of {total_size} bytes exceeds the u32 wire size field"),
        })?;
    let header = WireHeader {
        schema_hash,
        total_size: total_size_u32,
        offset_table_offset: 0,
        offset_table_count: 0,
        sequence: sequence_low,
        timestamp_ns,
        step_tag: crate::wire::StepTag::UNTAGGED,
    };
    let mut frame = vec![0u8; total_size];
    header.write_to_buf(&mut frame[..WireHeader::SIZE]);
    envelope.write_to_buf(&mut frame[WireHeader::SIZE..WireHeader::SIZE + ServiceEnvelope::SIZE]);
    frame[WireHeader::SIZE + ServiceEnvelope::SIZE..].copy_from_slice(payload);
    Ok(frame)
}

/// Parse `[ServiceEnvelope][payload]` out of a received frame's payload
/// (the `WireHeader` was already stripped by the subscriber). Returns
/// `None` (with a loud warning at the caller) when the frame is too
/// short to carry an envelope.
fn parse_frame(payload: &[u8]) -> Option<(ServiceEnvelope, &[u8])> {
    let envelope = ServiceEnvelope::read_from_buf(payload)?;
    Some((envelope, &payload[ServiceEnvelope::SIZE..]))
}

/// Client side of a Cerulion service: sends requests, takes correlated
/// responses.
pub struct ServiceClient {
    service: String,
    guid: [u8; 16],
    request_pub: CerulionPublisher,
    reply_sub: CerulionSubscriber,
    /// Read by [`Self::server_count`] only against an iceoryx2 that cannot count
    /// a publisher's connections.
    #[cfg(not(iceoryx2_connected_subscribers))]
    transport: Arc<TransportManager>,
    /// Replay-stable monotonic sequence counter (first request = 1,
    /// matching rmw conventions where 0 is "no request").
    next_sequence: i64,
    request_schema_hash: u64,
    response_schema_hash: u64,
    clock: Arc<dyn Clock>,
    /// Flood-suppression + unconditional counter for responses
    /// dropped on the schema-hash gate. A hash mismatch is a type SKEW,
    /// so it fails every frame until somebody redeploys — a bare
    /// per-frame `warn!` here is the disk-fill class. One latch
    /// per client, and a client binds ONE service name for its lifetime,
    /// so this is per-topic keying with no map (see
    /// [`frame_drop_latch`](super::frame_drop_latch)).
    /// Shared by BOTH response take paths — same topic, same condition.
    response_hash_mismatches: FailureRegimeLatch,
    /// The FRAMING-skew twin of `response_hash_mismatches` — a
    /// response whose hash MATCHED but whose payload is too short to hold
    /// the envelope. Same per-frame flood shape, so the same latch
    /// treatment; a SEPARATE latch because the two conditions have
    /// different remedies and neither regime may swallow the other's loud
    /// head. Shared by both response take paths.
    short_response_frames: FailureRegimeLatch,
}

impl ServiceClient {
    /// Send `payload` as a request; returns the minted sequence number
    /// for correlation with
    /// [`try_take_one_response`](Self::try_take_one_response).
    pub fn send_request(&mut self, payload: &[u8]) -> TransportResult<i64> {
        self.send_request_counted(payload)
            .map(|(sequence, _servers)| sequence)
    }

    /// [`Self::send_request`], also returning how many servers the request
    /// was delivered to: the recipient count of the request publisher's
    /// send. A server whose request queue was full is not counted when the
    /// client was built with [`FullQueueSend::Discard`]
    /// ([`TransportManager::create_service_client_with`]).
    pub fn send_request_counted(&mut self, payload: &[u8]) -> TransportResult<(i64, usize)> {
        // Mint the sequence but COMMIT it only after a successful
        // publish — a failed send must not burn a number, or the
        // server's gap detector would report a spurious "request LOST"
        // for traffic that never existed.
        let sequence = self.next_sequence;
        let envelope = ServiceEnvelope {
            client_guid: self.guid,
            sequence,
        };
        let frame = build_frame(
            &self.service,
            self.request_schema_hash,
            &envelope,
            payload,
            sequence as u32,
            self.clock.now_ns(),
        )?;
        let servers = self.request_pub.publish_raw(&frame)?;
        // Publish succeeded — commit the sequence number.
        self.next_sequence += 1;
        // Drain our own publisher-side listener BEFORE notifying: the
        // notify below is delivered to ALL listeners on the event
        // service INCLUDING our own (iceoryx2 does not skip self).
        // `loan_proxy` drains on every publish for the pub/sub path;
        // services bypass it.
        //
        // The reason this call had is GONE, and no replacement has been found.
        // 0.9.1's undrained listener filled its datagram socket and turned every
        // later notify into a warning line per publish. 0.10 carries the event id
        // in a shared-memory counting bitset, swallows a full doorbell into the
        // NOTIFIED state and returns Ok for a notify into that state before the
        // send, so an undrained listener costs a publisher no syscall, and
        // draining it re-enables one per notify rather than saving one. Nothing
        // waits on THIS publisher's own listener: the field is private and its
        // only use is the non-blocking drain this call makes.
        //
        // What is left is the SubscriberConnected arm, and history is off for
        // service topics, so `deliver_history` returns at its `history_size == 0`
        // gate. The call is kept because removing it is a behaviour change this
        // migration is not making, and it is filed. Its cost is whatever the gate
        // inside it allows: a relaxed listener-count load per request, and a
        // drain only while that gate is armed.
        self.request_pub.check_subscriber_events();
        // Wake any server blocked in wait_for_request — publish_raw does
        // NOT notify (it serves history replay, whose event protocol is
        // SentHistory); without this, a waiting server burns its full
        // timeout before draining (measured, not assumed).
        // Best-effort: the data is already in SHM; a notify failure can
        // only delay a poller, not lose data.
        if let Err(e) = self.request_pub.notify_sent_sample() {
            tracing::debug!(service = %self.service, error = ?e, "request notify failed");
        }
        tracing::debug!(
            service = %self.service,
            sequence,
            size_bytes = payload.len(),
            "service request sent"
        );
        Ok((sequence, servers))
    }

    /// Number this client's next request `first` (at least 1) instead of
    /// the next number of its own count. A response carries the sequence of
    /// the request it answers, so a late response to an earlier client on
    /// the same GUID matches none of this client's requests while their
    /// numbers differ from every number the earlier client sent.
    pub fn start_sequence_at(&mut self, first: i64) {
        self.next_sequence = first.max(1);
    }

    /// The client's GUID (envelope identity).
    pub fn guid(&self) -> [u8; 16] {
        self.guid
    }

    /// How many responses this client has dropped on the
    /// schema-hash gate, across both take paths and all regimes.
    ///
    /// UNCONDITIONAL and never reset — the Principle #3 signal that
    /// survives the loud head scrolling away and the repeats being
    /// `debug!`-suppressed. A nonzero and GROWING value means this client
    /// and the server disagree on the response type.
    pub fn schema_mismatch_count(&self) -> u64 {
        self.response_hash_mismatches.total_failures()
    }

    /// How many responses this client has dropped because the frame
    /// was too short to hold the envelope, across both take paths and all
    /// regimes. The FRAMING-skew counterpart to
    /// [`schema_mismatch_count`](Self::schema_mismatch_count); same
    /// unconditional, never-reset contract.
    pub fn short_frame_count(&self) -> u64 {
        self.short_response_frames.total_failures()
    }

    /// Non-consuming readiness probe: true when a response is queued
    /// (backs `rmw_wait`).
    pub fn has_pending_response(&self) -> bool {
        self.reply_sub.has_pending_sample()
    }

    /// Take AT MOST ONE response — the ONLY response take path, because
    /// the rmw take contract is one message per call. Call
    /// it again to take the next; it never coalesces, so nothing queued
    /// is lost by taking one at a time (Principle #6).
    ///
    /// Frames failing validation (short envelope, wrong schema hash,
    /// foreign GUID) are skipped LOUDLY — never silently — and the take
    /// continues past them, so a corrupt frame cannot wedge it. The two
    /// per-frame skew classes (wrong hash, short envelope) ride shared
    /// flood latches, so a persistently skewed peer is loud once per
    /// regime and at each decade of the running total rather than once
    /// per frame; the foreign-GUID arm stays a bare `warn!` because
    /// per-client reply topics make it unreachable in practice.
    pub fn try_take_one_response<F>(&mut self, mut f: F) -> TransportResult<bool>
    where
        F: FnMut(i64, &[u8]),
    {
        let service = &self.service;
        let expected_hash = self.response_schema_hash;
        let own_guid = self.guid;
        let hash_latch = &mut self.response_hash_mismatches;
        let short_latch = &mut self.short_response_frames;
        let mut delivered = false;
        // Loop: skip invalid frames (warned) until one valid response or
        // the queue is empty — a corrupt frame must not wedge the take.
        loop {
            let got = self.reply_sub.try_receive_one(|msg| {
                if msg.header().schema_hash != expected_hash {
                    report_schema_hash_mismatch(
                        hash_latch,
                        FrameDropSite::ServiceResponse,
                        service,
                        expected_hash,
                        msg.header().schema_hash,
                    );
                    return;
                }
                report_schema_hash_match(hash_latch, FrameDropSite::ServiceResponse, service);
                match parse_frame(msg.payload()) {
                    Some((envelope, payload)) => {
                        report_envelope_intact(
                            short_latch,
                            FrameDropSite::ServiceResponse,
                            service,
                        );
                        if envelope.client_guid != own_guid {
                            tracing::warn!(
                                service = %service,
                                "service response with foreign client GUID, skipping"
                            );
                            return;
                        }
                        f(envelope.sequence, payload);
                        delivered = true;
                    }
                    None => {
                        report_short_envelope(
                            short_latch,
                            FrameDropSite::ServiceResponse,
                            service,
                            msg.payload().len(),
                        );
                    }
                }
            })?;
            if delivered || !got {
                return Ok(delivered);
            }
        }
    }

    /// True when a request sent now reaches at least one server (backs
    /// `rmw_service_server_is_available`): at least one server is subscribed to
    /// this service's request topic AND connected to this client's request
    /// publisher. Cross-process: iceoryx2's service registry is host-global.
    ///
    /// A server is counted by the request topic a moment before this client
    /// can send to it, so a client that waits on the topic's count and sends
    /// once can reach nobody; this reads the count a send goes by
    /// ([`CerulionPublisher::connected_subscribers`]). Against an iceoryx2
    /// without that count it reads the topic-wide count.
    pub fn server_available(&self) -> bool {
        self.server_count() > 0
    }

    /// How many servers a request sent now reaches, from every process on this
    /// host: those subscribed to this service's request topic and connected to
    /// this client's request publisher. A server whose connection cannot be
    /// established is left out of the count (iceoryx2 logs the warning); see
    /// [`Self::server_available`].
    pub fn server_count(&self) -> usize {
        #[cfg(iceoryx2_connected_subscribers)]
        {
            self.request_pub.reachable_subscribers()
        }
        #[cfg(not(iceoryx2_connected_subscribers))]
        {
            self.transport
                .topic_subscriber_count(&request_topic(&self.service))
        }
    }

    /// The backpressure strategy of the request publisher's port.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn request_backpressure_strategy_for_test(
        &self,
    ) -> iceoryx2::prelude::BackpressureStrategy {
        self.request_pub.backpressure_strategy_for_test()
    }

    /// The service name.
    pub fn service(&self) -> &str {
        &self.service
    }

    /// Borrow the reply subscriber (rmw wait-set integration: the
    /// subscriber's event listener is the wakeup source for "client has
    /// a response ready").
    pub fn reply_subscriber(&self) -> &CerulionSubscriber {
        &self.reply_sub
    }
}

/// Server side of a Cerulion service: drains requests FIFO, sends
/// correlated responses back on per-client reply topics.
pub struct ServiceServer {
    service: String,
    request_sub: CerulionSubscriber,
    /// Shared reply-publisher table and sequence tracker. Action send_goal
    /// servers pre-warm no-listener reply publishers off-thread when sole
    /// subscriber on the request topic; all services sweep departed clients
    /// off-thread so disk openat/fsync/unlink never stall request take or
    /// first reply.
    reply_state: Arc<ServerReplyState>,
    request_schema_hash: u64,
    response_schema_hash: u64,
    clock: Arc<dyn Clock>,
    /// Server-side monotonic counter for response WireHeader sequences
    /// (the authoritative correlation id is the echoed envelope).
    responses_sent: u64,
    /// Flood-suppression + unconditional counter for requests
    /// dropped on the schema-hash gate -- the server-side twin of
    /// ServiceClient::response_hash_mismatches.
    request_hash_mismatches: FailureRegimeLatch,
    /// The FRAMING-skew twin -- the server-side counterpart of
    /// ServiceClient::short_response_frames.
    short_request_frames: FailureRegimeLatch,
}

impl Drop for ServiceServer {
    fn drop(&mut self) {
        // Wake the background worker so it prunes this dead Weak and any
        // unused graph watcher promptly.
        ServicePrewarmWorker::global().wake(false);
    }
}

impl ServiceServer {
    /// Send payload as the response to the request identified by envelope.
    ///
    /// Uses a pre-warmed reply publisher when available (/_action/send_goal),
    /// waiting on an in-flight pre-warm if one is underway or falling back to
    /// lazy creation otherwise. A response that reaches no subscriber drops
    /// the client's publisher and sequence entry.
    pub fn send_response(
        &mut self,
        envelope: &ServiceEnvelope,
        payload: &[u8],
    ) -> TransportResult<()> {
        let publisher = self
            .reply_state
            .get_or_create_reply_pub(&envelope.client_guid)?;

        self.responses_sent += 1;
        let frame = build_frame(
            &self.service,
            self.response_schema_hash,
            envelope,
            payload,
            self.responses_sent as u32,
            self.clock.now_ns(),
        )?;
        let recipients = publisher.publish_raw(&frame)?;
        if recipients == 0 {
            tracing::warn!(
                service = %self.service,
                sequence = envelope.sequence,
                "service response delivered to ZERO subscribers — client gone?"
            );
        }
        if let Err(e) = publisher.notify_sent_sample() {
            tracing::debug!(service = %self.service, error = ?e, "response notify failed");
        }
        // Release this call's reference before any later drop.
        drop(publisher);
        if recipients == 0 {
            // No subscriber on the reply topic: the client is gone. Hand its
            // publisher and sequence entry to the background worker instead of
            // unlinking here, and make sure an earlier new-client sweep does
            // not skip this GUID.
            {
                let mut exclude = self
                    .reply_state
                    .sweep_exclude_guid
                    .lock()
                    .unwrap_or_else(|e| e.into_inner());
                if *exclude == Some(envelope.client_guid) {
                    *exclude = None;
                }
            }
            self.reply_state
                .void_reply_guids
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .insert(envelope.client_guid);
            self.reply_state
                .sweep_requested
                .store(true, Ordering::Release);
            ServicePrewarmWorker::global().wake(false);
        }
        tracing::debug!(
            service = %self.service,
            sequence = envelope.sequence,
            size_bytes = payload.len(),
            "service response sent"
        );
        Ok(())
    }

    /// Non-consuming readiness probe: true when a request is queued
    /// (backs rmw_wait).
    pub fn has_pending_request(&self) -> bool {
        self.request_sub.has_pending_sample()
    }

    /// Take AT MOST ONE request -- the ONLY request take path.
    pub fn try_take_one_request<F>(&mut self, mut f: F) -> TransportResult<bool>
    where
        F: FnMut(ServiceEnvelope, &[u8]),
    {
        let service = &self.service;
        let expected_hash = self.request_schema_hash;
        let last_seen_mutex = &self.reply_state.last_seen_seq;
        let hash_latch = &mut self.request_hash_mismatches;
        let short_latch = &mut self.short_request_frames;
        let mut delivered = false;
        let mut new_client: Option<[u8; 16]> = None;
        loop {
            let got = self.request_sub.try_receive_one(|msg| {
                if msg.header().schema_hash != expected_hash {
                    report_schema_hash_mismatch(
                        hash_latch,
                        FrameDropSite::ServiceRequest,
                        service,
                        expected_hash,
                        msg.header().schema_hash,
                    );
                    return;
                }
                report_schema_hash_match(hash_latch, FrameDropSite::ServiceRequest, service);
                match parse_frame(msg.payload()) {
                    Some((envelope, payload)) => {
                        report_envelope_intact(short_latch, FrameDropSite::ServiceRequest, service);
                        let prev = {
                            let mut last_seen =
                                last_seen_mutex.lock().unwrap_or_else(|e| e.into_inner());
                            match last_seen.insert(envelope.client_guid, envelope.sequence) {
                                Some(prev) => prev,
                                None => {
                                    new_client = Some(envelope.client_guid);
                                    0
                                }
                            }
                        };
                        if envelope.sequence > prev + 1 {
                            tracing::warn!(
                                service = %service,
                                expected_sequence = prev + 1,
                                actual_sequence = envelope.sequence,
                                "request sequence gap — requests were LOST to queue \
                                 overflow (drain more often; the queue bound is the \
                                 process-wide subscriber_buffer_size fixed at \
                                 transport init)"
                            );
                        } else if envelope.sequence <= prev {
                            tracing::info!(
                                service = %service,
                                previous_sequence = prev,
                                actual_sequence = envelope.sequence,
                                "request sequence went backwards — client restarted \
                                 with a reused GUID"
                            );
                        }
                        f(envelope, payload);
                        delivered = true;
                    }
                    None => {
                        report_short_envelope(
                            short_latch,
                            FrameDropSite::ServiceRequest,
                            service,
                            msg.payload().len(),
                        );
                    }
                }
            })?;
            if delivered || !got {
                if let Some(arrived) = new_client {
                    // Schedule departed-client cleanup on the background worker
                    // so openat/unlink syscalls never stall request take.
                    *self
                        .reply_state
                        .sweep_exclude_guid
                        .lock()
                        .unwrap_or_else(|e| e.into_inner()) = Some(arrived);
                    self.reply_state
                        .sweep_requested
                        .store(true, Ordering::Release);
                    ServicePrewarmWorker::global().wake(false);
                }
                return Ok(delivered);
            }
        }
    }

    /// The service name.
    pub fn service(&self) -> &str {
        &self.service
    }

    /// Number of clients this server holds a reply publisher for: the clients
    /// it has replied to, less those it has forgotten after they departed.
    pub fn known_client_count(&self) -> usize {
        self.reply_state.known_client_count()
    }

    /// Test seam: live event-service listener count on the reply topic of
    /// client_guid (1 = client reply_sub only, proving no server listener).
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn reply_event_listener_count_for_test(&self, client_guid: &[u8; 16]) -> Option<usize> {
        let slots = self
            .reply_state
            .slots
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        match slots.get(client_guid) {
            Some(ReplySlot::Ready(pub_arc)) => {
                Some(pub_arc.event_service.dynamic_config().number_of_listeners())
            }
            _ => None,
        }
    }

    /// Number of clients this server tracks request sequences for: the
    /// clients it has taken a request from, less those it has forgotten
    /// after they departed.
    pub fn tracked_client_count(&self) -> usize {
        self.reply_state.tracked_client_count()
    }

    /// Borrow the request subscriber (rmw wait-set integration: the
    /// subscriber's event listener is the wakeup source for "service has
    /// a request ready").
    pub fn request_subscriber(&self) -> &CerulionSubscriber {
        &self.request_sub
    }

    /// How many requests this server has dropped on the
    /// schema-hash gate, across both take paths and all regimes.
    ///
    /// UNCONDITIONAL and never reset — see
    /// [`ServiceClient::schema_mismatch_count`]. A nonzero and GROWING
    /// value means a client and this server disagree on the request type.
    pub fn schema_mismatch_count(&self) -> u64 {
        self.request_hash_mismatches.total_failures()
    }

    /// How many requests this server has dropped because the frame
    /// was too short to hold the envelope — the FRAMING-skew counterpart to
    /// [`schema_mismatch_count`](Self::schema_mismatch_count). Same
    /// unconditional, never-reset contract.
    pub fn short_frame_count(&self) -> u64 {
        self.short_request_frames.total_failures()
    }
}

impl TransportManager {
    /// Create the client side of a service.
    ///
    /// `client_guid` should come from [`derive_client_guid`] (replay-stable)
    /// or the rmw layer's gid (host-unique, different per run); it must be
    /// unique among live clients of this service. `request_schema_hash` /
    /// `response_schema_hash` identify the service's request/response
    /// types on the wire (e.g. FNV-1a of
    /// `"moveit_msgs/srv/GetPlanningScene_Request"`).
    pub fn create_service_client(
        self: &Arc<Self>,
        service: &str,
        client_guid: [u8; 16],
        max_slice_len: MaxSliceLen,
        request_schema_hash: u64,
        response_schema_hash: u64,
    ) -> TransportResult<ServiceClient> {
        self.create_service_client_with(
            service,
            client_guid,
            max_slice_len,
            request_schema_hash,
            response_schema_hash,
            FullQueueSend::ConfigDefault,
        )
    }

    /// [`Self::create_service_client`] with the request publisher's
    /// full-queue send set by `full_queue`. With [`FullQueueSend::Discard`]
    /// [`ServiceClient::send_request_counted`] returns without waiting on a
    /// server whose request queue is full, and counts only the servers the
    /// request reached.
    pub fn create_service_client_with(
        self: &Arc<Self>,
        service: &str,
        client_guid: [u8; 16],
        max_slice_len: MaxSliceLen,
        request_schema_hash: u64,
        response_schema_hash: u64,
        full_queue: FullQueueSend,
    ) -> TransportResult<ServiceClient> {
        validate_service_name(service).map_err(|reason| {
            crate::error::TransportError::PublisherCreation {
                // The raw input — NOT request_topic(service), which for a
                // reject-worthy name is itself the degenerate `svc//request`
                // the validation exists to prevent.
                topic: service.to_string(),
                reason,
            }
        })?;
        // Explicit role-based provisioning. The client's
        // request publisher fans into a multi-writer request topic; its
        // reply subscriber opens a single-writer per-client reply topic.
        let request_pub = self.create_publisher_sending(
            &request_topic(service),
            max_slice_len,
            0,
            TopicServiceConfig::for_service_request(self.subscriber_buffer_size()),
            full_queue,
        )?;
        let reply_sub = self.create_subscriber_with_buffers(
            &reply_topic(service, &client_guid),
            TopicServiceConfig::for_service_reply(self.subscriber_buffer_size()),
            self.subscriber_buffer_size(),
        )?;
        tracing::debug!(service = %service, "service client created");
        if is_action_send_goal_service(service) {
            if let Some(direct) = DirectPrewarmWorker::get() {
                direct.notify_client(
                    Arc::as_ptr(self) as usize,
                    request_topic(service),
                    client_guid,
                );
            }
        }
        Ok(ServiceClient {
            service: service.to_string(),
            guid: client_guid,
            request_pub,
            reply_sub,
            #[cfg(not(iceoryx2_connected_subscribers))]
            transport: Arc::clone(self),
            next_sequence: 1,
            request_schema_hash,
            response_schema_hash,
            clock: self.clock_arc(),
            response_hash_mismatches: FailureRegimeLatch::new(),
            short_response_frames: FailureRegimeLatch::new(),
        })
    }

    /// Create the server side of a service.
    pub fn create_service_server(
        self: &Arc<Self>,
        service: &str,
        max_slice_len: MaxSliceLen,
        request_schema_hash: u64,
        response_schema_hash: u64,
    ) -> TransportResult<ServiceServer> {
        validate_service_name(service).map_err(|reason| {
            crate::error::TransportError::SubscriberCreation {
                // Raw input, not the degenerate request_topic (see the
                // client side).
                topic: service.to_string(),
                reason,
            }
        })?;
        // The server subscribes to the multi-writer request
        // topic with the same role provisioning the clients publish under
        // (open_or_create requires consistent caps across all participants).
        let request_sub = self.create_subscriber_with_buffers(
            &request_topic(service),
            TopicServiceConfig::for_service_request(self.subscriber_buffer_size()),
            self.subscriber_buffer_size(),
        )?;
        tracing::debug!(service = %service, "service server created");
        let norm = normalize_service(service);
        let reply_state = Arc::new(ServerReplyState {
            service: service.to_string(),
            request_topic: request_topic(service),
            reply_prefix: format!("svc/{norm}/reply/"),
            prewarm_enabled: is_action_send_goal_service(service),
            reply_max_slice_len: max_slice_len,
            transport: Arc::clone(self),
            request_ports: {
                let name: Result<iceoryx2::prelude::ServiceName, _> =
                    format!("{}/data", request_topic(service))
                        .as_str()
                        .try_into();
                name.ok()
                    .and_then(|name| {
                        self.node
                            .service_builder(&name)
                            .publish_subscribe::<[u8]>()
                            .open()
                            .ok()
                    })
                    .map(Arc::new)
            },
            slots: Mutex::new(BTreeMap::new()),
            slot_cv: Condvar::new(),
            last_seen_seq: Mutex::new(BTreeMap::new()),
            sweep_requested: AtomicBool::new(false),
            sweep_exclude_guid: Mutex::new(None),
            void_reply_guids: Mutex::new(BTreeSet::new()),
        });
        if reply_state.prewarm_enabled {
            DirectPrewarmWorker::global().register(&reply_state);
        }
        ServicePrewarmWorker::global().register(&reply_state);
        Ok(ServiceServer {
            service: service.to_string(),
            request_sub,
            reply_state,
            request_schema_hash,
            response_schema_hash,
            clock: self.clock_arc(),
            responses_sent: 0,
            request_hash_mismatches: FailureRegimeLatch::new(),
            short_request_frames: FailureRegimeLatch::new(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn envelope_round_trips_bit_identically() {
        let envelope = ServiceEnvelope {
            client_guid: [
                0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD,
                0xEE, 0xFF,
            ],
            sequence: -42,
        };
        let mut buf = [0u8; ServiceEnvelope::SIZE];
        envelope.write_to_buf(&mut buf);
        let parsed = ServiceEnvelope::read_from_buf(&buf).expect("parse");
        assert_eq!(parsed, envelope);

        // Too-short buffers parse as None, never panic.
        assert_eq!(ServiceEnvelope::read_from_buf(&buf[..23]), None);
        assert_eq!(ServiceEnvelope::read_from_buf(&[]), None);
    }

    #[test]
    fn derive_client_guid_is_deterministic_and_distinct() {
        let a1 = derive_client_guid("move_group", "/get_planning_scene", 0);
        let a2 = derive_client_guid("move_group", "/get_planning_scene", 0);
        assert_eq!(a1, a2, "same inputs must mint the same GUID (replay)");

        // Each input dimension changes the GUID.
        assert_ne!(
            a1,
            derive_client_guid("move_group", "/get_planning_scene", 1)
        );
        assert_ne!(a1, derive_client_guid("rviz", "/get_planning_scene", 0));
        assert_ne!(a1, derive_client_guid("move_group", "/compute_ik", 0));
    }

    #[test]
    fn topic_names_are_per_service_and_per_client() {
        let guid = derive_client_guid("n", "s", 0);
        // Absolute ROS names are normalized — the leading slash is
        // stripped so no `svc//` double-slash (an invalid zenoh key if
        // bridged) is produced.
        assert_eq!(request_topic("/compute_ik"), "svc/compute_ik/request");
        assert_eq!(request_topic("/compute_ik"), request_topic("compute_ik"));
        let reply = reply_topic("/compute_ik", &guid);
        assert!(reply.starts_with("svc/compute_ik/reply/"));
        // 32 hex chars of GUID.
        assert_eq!(reply.len(), "svc/compute_ik/reply/".len() + 32);
        // Inner namespace slashes are preserved.
        assert_eq!(request_topic("/ns/svc_x"), "svc/ns/svc_x/request");

        // Every slash-run pathology collapses — NO `svc//` ever escapes
        // (leading trim alone would leave interior/trailing/all-slash
        // double-slashes). Each must contain no empty `//` chunk.
        for (name, want) in [
            ("//compute_ik", "svc/compute_ik/request"), // multi-leading
            ("/ns//svc_x", "svc/ns/svc_x/request"),     // interior
            ("compute_ik/", "svc/compute_ik/request"),  // trailing
            ("/a//b/", "svc/a/b/request"),              // mixed
        ] {
            assert_eq!(request_topic(name), want, "request_topic({name:?})");
            assert!(!request_topic(name).contains("//"), "{name:?} left a //");
            assert!(
                !reply_topic(name, &guid).contains("//"),
                "{name:?} reply //"
            );
        }

        // Distinct clients → distinct reply topics.
        let other = derive_client_guid("n", "s", 1);
        assert_ne!(reply, reply_topic("/compute_ik", &other));
    }

    #[test]
    fn empty_or_all_slash_service_names_are_rejected_not_silently_degenerate() {
        // normalize_service collapses these to "" (no valid topic exists);
        // validate_service_name must reject them LOUDLY rather than let a
        // degenerate `svc//request` key reach iceoryx2.
        for bad in ["", "/", "//", "///"] {
            assert_eq!(
                normalize_service(bad),
                "",
                "{bad:?} should normalize to empty"
            );
            assert!(
                validate_service_name(bad).is_err(),
                "service name {bad:?} must be rejected loudly",
            );
        }
        // A real name (even sloppily formed) passes.
        assert!(validate_service_name("/ns//svc_x/").is_ok());
    }

    #[test]
    fn derive_client_guid_normalizes_service_like_the_topics() {
        // "/x" and "x" are the same logical service → same replay-stable
        // GUID (matches request_topic/reply_topic normalization).
        assert_eq!(
            derive_client_guid("node", "/get_planning_scene", 0),
            derive_client_guid("node", "get_planning_scene", 0),
        );
        assert_eq!(
            derive_client_guid("node", "/ns//svc", 3),
            derive_client_guid("node", "ns/svc", 3),
        );
    }

    #[test]
    fn normalize_service_is_idempotent() {
        // The rmw path normalizes upstream (ros_topic_to_cerulion) and then
        // request_topic/reply_topic/derive_client_guid each normalize AGAIN —
        // double-normalization must be a no-op or the guid/topic lockstep
        // breaks.
        for name in [
            "compute_ik",
            "/compute_ik",
            "ns/get_planning_scene",
            "/ns//svc_x/",
            "a//b///c",
        ] {
            let once = normalize_service(name);
            let twice = normalize_service(&once);
            assert_eq!(once, twice, "normalize_service not idempotent on {name:?}");
        }
    }

    #[test]
    fn derive_client_guid_is_byte_stable_for_the_common_name() {
        // ABSOLUTE pin (not a self-comparison): a no-slash name's GUID must
        // never change — recorded service bags and the rmw gid depend on it
        // (Principle #7). normalize_service is the identity on a no-slash
        // name, so this value equals the pre-normalization-fix bytes; a
        // future transform that mangled the common case (which the
        // '/x'==' x' equivalence test would NOT catch) breaks this pin.
        assert_eq!(
            derive_client_guid("move_group", "get_planning_scene", 0),
            [
                0x02, 0x93, 0xdb, 0x4a, 0xf7, 0xf0, 0x36, 0x4a, 0x6b, 0x6f, 0xc4, 0xa6, 0x86, 0xfc,
                0x46, 0xaa,
            ],
        );
    }

    #[test]
    fn frame_build_parse_round_trip() {
        let envelope = ServiceEnvelope {
            client_guid: [7u8; 16],
            sequence: 99,
        };
        let payload = b"cdr-bytes-here";
        let frame =
            build_frame("/svc_test", 0xABCD, &envelope, payload, 99, 123_456).expect("frame");

        let header = WireHeader::read_from_buf(&frame).expect("header");
        assert_eq!(header.schema_hash, 0xABCD);
        assert_eq!(header.total_size as usize, frame.len());
        assert_eq!(header.offset_table_count, 0);
        assert_eq!(header.timestamp_ns, 123_456);

        let (parsed, body) = parse_frame(&frame[WireHeader::SIZE..]).expect("frame");
        assert_eq!(parsed, envelope);
        assert_eq!(body, payload);
    }
}
