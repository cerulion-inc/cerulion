// SPDX-License-Identifier: AGPL-3.0-only
//! Zenoh network transport session and task lifecycle.
//!
//! Manages the zenoh session and a background network task for cross-machine
//! communication. Both are lazy: the session is created on first access, and the
//! network task starts only when the first network subscriber is added.
//!
//! # Design
//!
//! One transport-owned serving session at a time per process, opened lazily.
//! Multicast scouting is disabled by default to prevent accidental discovery
//! of unrelated zenoh nodes on the same network.
//!
//! The network task runs on a dedicated OS thread with a single-threaded tokio
//! runtime (Principle #9: use tokio). It starts when the first network subscriber
//! is registered and stops when the last one is removed.
//!
//! A gateway process ALSO runs a second dedicated OS thread - the demand
//! RECONCILER ([`NetworkManager::start_demand_reconciler`]) - the query-shaped
//! belt to the subscriber watch's suspenders: it runs one bounded liveliness
//! demand gather every ~1 s and reconciles the announced topics' egress flags,
//! so egress still starts when subscriber-interest propagation fails on a strict
//! connect-only link.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::time::{Duration, Instant};

use once_cell::sync::OnceCell;
use zenoh::Wait;

use super::bridge::TopicBridgeManager;
use super::carrier::{EgressQos, EgressReliability, NetworkTls};
use super::cerulion_q::{self, CatalogEntry, CatalogProvenance, QueryVerb, SchemaDoc};
use super::demand_authorizer::{
    AllowAllAuthorizer, DemandAuthorizer, DemandDecision, DemandSubject, LanAccess,
    LanAccessAuthorizer,
};
use super::discovery::{
    liveliness_prefix, query_announce_entries_with_completeness, query_live_topics_by_prefix,
    TopicToken,
};
use super::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use super::gateway::is_reserved_topic;
use super::hosted_runs::{HostedRuns, HostedServe};
use super::publisher::CerulionPublisher;
use super::run_artifacts;
use super::run_registry;
use super::team_auth::{NetworkAuth, TeamSession};
use super::TransportManager;
use crate::error::{TransportError, TransportResult};
use crate::fire_tap::Cursor;
use crate::wire::{WireHeader, WIRE_HEADER_VERSION};

// Re-entrant READ acquire for `announce_gate`: the demand queryable and the
// liveliness Put arm hold the gate's read guard across a reply that can itself
// reach `announce_egress_topic` (the permissive probe's heal-announce), and a
// plain second `read()` there deadlocks against a queued `set_lan_access`
// writer. A call on a gate this thread already holds proceeds without
// re-locking: it is already inside the guarded section.
thread_local! {
    static HELD_LAN_GATES: std::cell::RefCell<Vec<usize>> =
        const { std::cell::RefCell::new(Vec::new()) };
}

struct LanGateRead<'a> {
    _guard: Option<std::sync::RwLockReadGuard<'a, ()>>,
    pushed: Option<usize>,
}

impl Drop for LanGateRead<'_> {
    fn drop(&mut self) {
        if let Some(key) = self.pushed {
            HELD_LAN_GATES.with(|held| {
                let mut held = held.borrow_mut();
                if let Some(i) = held.iter().rposition(|k| *k == key) {
                    held.swap_remove(i);
                }
            });
        }
    }
}

type TestHook = Arc<dyn Fn() + Send + Sync>;

fn lan_gate_read(gate: &Arc<std::sync::RwLock<()>>) -> LanGateRead<'_> {
    let key = Arc::as_ptr(gate) as usize;
    if HELD_LAN_GATES.with(|held| held.borrow().contains(&key)) {
        return LanGateRead {
            _guard: None,
            pushed: None,
        };
    }
    let guard = gate
        .read()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    HELD_LAN_GATES.with(|held| held.borrow_mut().push(key));
    LanGateRead {
        _guard: Some(guard),
        pushed: Some(key),
    }
}

/// Zenoh session mode (node role in the network topology).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ZenohMode {
    /// Peer mode: participates in mesh topology (default).
    #[default]
    Peer,
    /// Client mode: connects to a router, does not route traffic.
    Client,
    /// Router mode: accepts connections from clients and peers.
    Router,
}

impl ZenohMode {
    fn as_str(self) -> &'static str {
        match self {
            ZenohMode::Peer => "\"peer\"",
            ZenohMode::Client => "\"client\"",
            ZenohMode::Router => "\"router\"",
        }
    }
}

/// The opt-in switch for zenoh multicast scouting (UDP `224.0.0.224:7446`).
///
/// Read when a `NetworkConfig` is built: by `cerulion-netd` and `cerulion-vizd`
/// at daemon start, by `graph run` for a permissive gateway process it spawns
/// itself, and by the `topic list` discovery session. A permissive `graph run`
/// whose egress rides an already running `cerulion-netd` gets that daemon's
/// boot-time value. Peers
/// are found through the `_cerulion._tcp` mDNS browse and the peer cache, so
/// with the switch unset a session sends no scout packets and answers none.
/// The value `on` (trimmed, ASCII case-insensitive) sets
/// [`NetworkConfig::multicast_scouting`] for networks where mDNS does not cross;
/// both ends of a link need it, since a session with multicast scouting off
/// neither sends nor answers scouts.
pub const MULTICAST_SCOUTING_ENV: &str = "CERULION_MULTICAST_SCOUTING";

/// What a [`MULTICAST_SCOUTING_ENV`] value selects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MulticastScoutingSwitch {
    /// Unset, empty, or `off`: no multicast scouting.
    Off,
    /// `on`: multicast scouting enabled.
    On,
    /// Any other non-empty value: multicast scouting stays off and the reader
    /// logs a warning naming the value.
    OffUnrecognized,
}

/// Classify a [`MULTICAST_SCOUTING_ENV`] value. Pure.
///
/// The value is trimmed and compared ASCII case-insensitively: `on` enables,
/// `off` / empty / unset disable, anything else disables and is reported as
/// [`MulticastScoutingSwitch::OffUnrecognized`].
pub fn classify_multicast_scouting(value: Option<&str>) -> MulticastScoutingSwitch {
    let Some(v) = value.map(str::trim) else {
        return MulticastScoutingSwitch::Off;
    };
    if v.is_empty() || v.eq_ignore_ascii_case("off") {
        MulticastScoutingSwitch::Off
    } else if v.eq_ignore_ascii_case("on") {
        MulticastScoutingSwitch::On
    } else {
        MulticastScoutingSwitch::OffUnrecognized
    }
}

/// Read [`MULTICAST_SCOUTING_ENV`] from the process environment and return
/// whether multicast scouting is enabled. An unrecognized value logs one
/// `warn!` and returns `false`; `on` logs one `info!`.
pub fn multicast_scouting_from_env() -> bool {
    let raw = std::env::var(MULTICAST_SCOUTING_ENV).ok();
    match classify_multicast_scouting(raw.as_deref()) {
        MulticastScoutingSwitch::Off => false,
        MulticastScoutingSwitch::On => {
            tracing::info!(
                "{MULTICAST_SCOUTING_ENV}=on: zenoh multicast scouting enabled (UDP 7446)"
            );
            true
        }
        MulticastScoutingSwitch::OffUnrecognized => {
            tracing::warn!(
                value = raw.as_deref().unwrap_or(""),
                "{MULTICAST_SCOUTING_ENV} is set but is neither \"on\" nor \"off\"; zenoh \
                 multicast scouting stays OFF. Set {MULTICAST_SCOUTING_ENV}=on to enable it."
            );
            false
        }
    }
}

/// Configuration for the zenoh network transport.
///
/// Defaults are safe for local development: scouting disabled, no endpoints.
/// For cross-machine communication, configure `connect_endpoints` or
/// `listen_endpoints` to reach remote peers/routers.
#[derive(Debug, Clone)]
pub struct NetworkConfig {
    /// Zenoh mode (peer, client, or router).
    pub mode: ZenohMode,
    /// Remote endpoints to connect to (e.g., `["tcp/192.168.1.10:7447"]`).
    pub connect_endpoints: Vec<String>,
    /// Local endpoints to listen on (e.g., `["tcp/0.0.0.0:7447"]`).
    pub listen_endpoints: Vec<String>,
    /// Enable multicast scouting (disabled by default).
    pub multicast_scouting: bool,
    /// Enable gossip scouting (disabled by default).
    pub gossip_scouting: bool,
    /// HARD-BOUND the session's zenoh CONNECT phase at 1 s so a
    /// black-hole (dead / unroutable / SYN-dropping) connect locator cannot stall
    /// the caller past that bound. When `true`, `NetworkManager::build_zenoh_config`
    /// sets `connect/timeout_ms: 1000` (a POSITIVE global timeout - zenoh 1.8
    /// wraps the whole connect phase in `tokio::time::timeout` ONLY when this is
    /// non-zero; a `0` would run the attempts inline and unbounded, each paying
    /// up to the 10 s transport open_timeout), `connect/retry/period_init_ms: 0`
    /// (single inline attempt per endpoint - a reachable robot connects BEFORE
    /// the open returns, so a gather immediately after cannot race the TCP
    /// connect), and `connect/exit_on_failure: false` (a fast per-endpoint
    /// connect failure like ENETUNREACH does not fail the open).
    ///
    /// IMPORTANT - the 1 s bound is FATAL, not merely slow: zenoh 1.8's
    /// `start_peer` propagates the global-timeout Elapsed error UNCONDITIONALLY
    /// (`exit_on_failure` is NOT consulted on that arm) and tries endpoints
    /// SEQUENTIALLY, so ONE candidate that HANGS the connect (SYN-drop, or a TCP
    /// tarpit that accepts but never speaks zenoh) can consume the whole 1 s
    /// budget and make `zenoh::open` FAIL, losing every OTHER reachable robot.
    /// This flag is therefore only HALF the stall defense - the CALLER
    /// (`topic_cmd::query_remote_topics_with_candidates`) TCP-PRE-FILTERS EVERY
    /// connect endpoint before folding it in: ladder candidates at a short
    /// budget, and EXPLICIT `--connect` locators at a budget equal to this 1 s
    /// bound. An endpoint that cannot TCP-connect within its budget could not
    /// have contributed to the gather anyway, so it is SKIPPED FOR THE RUN (a
    /// loud warn for an explicit locator) rather than folded in - and the caller
    /// retries the open once with the reachable-explicit set on failure. Do NOT
    /// rely on `bounded_connect` alone to survive a hanging endpoint.
    ///
    /// Default `false` - gateways and graph runs keep zenoh's robust default
    /// retry semantics (`-1` = dead endpoints retry on a background connector).
    /// ONLY the EPHEMERAL CLI discovery sessions (`topic list` and the schema
    /// fallbacks) set it (that
    /// session is a one-shot bounded gather, so its connect phase must be
    /// hard-bounded - the 11 s stall fix).
    pub bounded_connect: bool,
    /// This machine's robot identity - the resolved hostname
    /// or `CERULION_ROBOT_IDENTITY` override, DECOUPLED from the graph prefix
    /// (identity is network-only, resolved at runtime). Rides as the first
    /// chunk of every ANNOUNCE key (`cerulion_ann/{robot}{canonical topic}`)
    /// and the bare
    /// identity token (`cerulion_ann/{robot}`), so `topic list` groups
    /// announced topics by PRODUCER (absolute mirror topics included) and the
    /// mDNS TXT `robot=` name matches by construction. REQUIRED for
    /// [`NetworkManager::announce_egress_topic`] /
    /// [`NetworkManager::announce_gateway_identity`] - announcing without it is
    /// a loud `Err` naming the fix. Must be a single clean key chunk (no `/`).
    /// `None` (the default) is fine for sessions that never announce
    /// (discovery queries, ingress-only bridges).
    pub robot_identity: Option<String>,
    /// Certificate files for `quic/` and `tls/` locators, set as zenoh's
    /// `transport/link/tls/*` keys by `NetworkManager::build_zenoh_config`.
    /// `None` (the default) sets none of them.
    pub tls: Option<NetworkTls>,
    /// How the session authenticates its links. `Some(NetworkAuth::Team)` opens
    /// a mutually authenticated team data session,
    /// `Some(NetworkAuth::TeamCrossGeneration)` the data session with the
    /// other live generation during a rotation, and
    /// `Some(NetworkAuth::TeamBundleLane)` the bundle session admitting only
    /// the bundle exchange; each uses `quic/` and
    /// `tls/` locators only (see [`crate::transport::team_auth`]) and cannot
    /// be combined with [`Self::tls`]. `None` (the default) sets no
    /// authentication of its own.
    pub auth: Option<NetworkAuth>,
    /// Per-topic egress put policy. A topic listed with
    /// [`EgressReliability::BestEffort`] is put with zenoh's best-effort marker
    /// by [`NetworkManager::publish_to_network`]; every other topic is put
    /// reliable. An entry's `send_queue` bounds the gateway's send queue for
    /// the topic ([`NetworkManager::egress_send_queue`]). Empty (the default)
    /// puts every topic reliable behind a queue as deep as its egress tap.
    pub egress_qos: Vec<EgressQos>,
}

impl Default for NetworkConfig {
    fn default() -> Self {
        Self {
            mode: ZenohMode::Peer,
            connect_endpoints: vec![],
            listen_endpoints: vec![],
            multicast_scouting: false,
            gossip_scouting: false,
            bounded_connect: false,
            robot_identity: None,
            tls: None,
            auth: None,
            egress_qos: Vec::new(),
        }
    }
}

/// Mutable state for the background network task.
struct TaskState {
    handle: Option<std::thread::JoinHandle<()>>,
    shutdown_tx: Option<tokio::sync::broadcast::Sender<()>>,
    subscriber_count: usize,
}

/// Mutable lifecycle state for one background helper thread - the
/// producer-side DEMAND-RECONCILER + expiry thread
/// ([`NetworkManager::start_demand_reconciler`]) AND the demander-side DEMAND-GET
/// loop ([`NetworkManager::start_demand_get_loop`]) each own one. Separate from
/// [`TaskState`] (the subscriber watch) because the threads have independent
/// lifecycles; each is stopped by [`NetworkManager::stop_bg_thread`] at Drop with
/// the SAME broadcast-channel-then-join pattern [`NetworkManager::stop_task`] uses.
#[derive(Default)]
struct BgThreadState {
    handle: Option<std::thread::JoinHandle<()>>,
    shutdown_tx: Option<tokio::sync::broadcast::Sender<()>>,
    /// Mid-pass shutdown: the demander DEMAND-GET loop runs a
    /// harvest + topics × selectors of SEQUENTIAL blocking GETs per pass, so a
    /// `Drop`-join could block for the whole pass (the SIGINT-reap path).
    /// [`NetworkManager::stop_bg_thread`] raises this flag BEFORE the shutdown
    /// broadcast; the pass polls it between GETs and returns early. Broadcast
    /// alone can only wake the ≤50 ms sleep, not interrupt a blocking GET —
    /// hence a separate `Fn`-pollable flag (`AtomicBool::load` needs no `&mut`,
    /// so the pass's `should_abort` stays a plain `Fn() -> bool`) that never
    /// touches the sleep receiver, keeping the loop's own shutdown detection
    /// untouched. `None` for the reconciler thread (its gather is one bounded
    /// window, not a sequential GET loop).
    abort: Option<Arc<AtomicBool>>,
}

/// A drop-guard that logs one loud `error!` if a demand helper
/// thread (the producer reconciler/expiry OR the demander GET loop) unwinds.
/// Armed (`clean = false`) at thread entry and disarmed (`clean = true`) only on
/// the clean shutdown-broadcast exit; a panic in a pass drops it with
/// `clean == false`, so the silent death of the belt (demand going
/// undiscovered with zero signal) becomes VISIBLE. No auto-restart machinery —
/// simple-is-better; the operator restarts the gateway. `msg` names the offender.
struct BgThreadDeathGuard {
    clean: bool,
    msg: &'static str,
}

impl Drop for BgThreadDeathGuard {
    fn drop(&mut self) {
        if !self.clean {
            tracing::error!(
                thread = self.msg,
                "a network background thread died unexpectedly: remote demand may no longer \
                 be discovered on links with broken liveliness propagation; restart \
                 the gateway"
            );
        }
    }
}

/// How often the demand reconciler runs one bounded liveliness gather.
///
/// WHY 1 s: the reconciler is a COARSE safety BELT, not the fast path. The
/// liveliness SUBSCRIBER ([`NetworkManager::start_task`]) stays the sub-ms
/// reaction to demand changes on a healthy link; the reconciler only matters
/// when subscriber-interest propagation FAILS (the strict connect-only
/// robot↔Mac link - bounded liveliness QUERIES still work there while the
/// subscriber never wakes). A 1 s cadence adds one lightweight bounded query
/// per second in steady state while bounding worst-case egress-start latency to
/// ~1 s when the subscriber path is broken.
const RECONCILE_INTERVAL: Duration = Duration::from_secs(1);

/// The bounded gather window for the reconciler's single liveliness
/// query per pass.
///
/// WHY 300 ms (and NEVER 0): this is a POSITIVE upper bound - zenoh 1.8 treats a
/// `0` timeout as inline-UNBOUNDED, which would let one pass block indefinitely.
/// The gather returns EARLY when the reply channel closes (query complete), so
/// on an established link a pass typically finishes in a few ms; 300 ms is the
/// generous ceiling sized for an already-connected connect-only link, not
/// initial discovery.
const RECONCILE_GATHER_WINDOW: Duration = Duration::from_millis(300);

/// Consecutive absences (missed gathers) before the reconciler DISABLES
/// a topic's egress flag.
///
/// WHY 3-pass hysteresis: it kills flapping AND makes REMOVAL robust. On the
/// broken link a consumer's departure `Delete` fails to propagate to the
/// producer's subscriber exactly as its `Put` did, so the reconciler is also the
/// removal authority; requiring 3 consecutive absences (~3 s) before disabling
/// avoids dropping live egress on a single transient query blip (a false
/// disable self-heals on the very next pass that re-sees the demand token).
const REMOVE_CONFIRM: u32 = 3;

/// Queryable inversion: how often the DEMANDER re-issues its demand
/// GETs. Each pass pulls every registered ingress topic's egress ON at the
/// producer (idempotent - a repeat GET re-affirms). A coarse pull, not a hot
/// path; it also serves as the producer's keepalive heartbeat (the last GET's
/// arrival time gates the producer expiry below).
const DEMAND_GET_INTERVAL: Duration = Duration::from_secs(2);

/// Bounded (POSITIVE - never 0) reply-gather window for ONE demand GET.
/// zenoh 1.8 treats a `0` timeout as inline-UNBOUNDED (which would let one dead
/// GET block a whole pass); 300 ms is a generous ceiling for an already-connected
/// link (the GET returns early when the reply channel closes).
const DEMAND_GET_TIMEOUT: Duration = Duration::from_millis(300);

/// Bounded window for the demander's per-pass identity harvest (a
/// `cerulion_ann/**` announce gather - a dialer→accepter query, the working
/// direction). POSITIVE, same rationale as [`DEMAND_GET_TIMEOUT`].
const DEMAND_IDENTITY_WINDOW: Duration = Duration::from_millis(300);

/// Producer-side GET-demand TTL. A GET-granted topic whose LAST demand
/// GET is older than this is EXPIRED; the producer's expiry sweep disables it
/// only when liveliness is ALSO absent (the composition rule). `3× DEMAND_GET_INTERVAL`
/// = hysteresis-equivalent (survives 2 missed GETs before releasing egress).
const DEMAND_TTL: Duration = Duration::from_secs(6);

/// The demand-queryable ACK payloads - the SYNCHRONOUS verdict a
/// producer returns to a demand GET (a tiny control ack, raw bytes, not a wire
/// message). The demander tallies these (Principle #3) and they are the
/// allow-list-refusal signal the demander sees directly.
///
/// The grant names the wire header version (`enabled/w2`). A producer from a
/// release older than the handshake grants with the bare [`LEGACY_ACK_ENABLED`],
/// which the demander counts as a wire header mismatch: that producer
/// publishes under another key namespace, so nothing would arrive.
const ACK_ENABLED: &[u8] = b"enabled/w2";
/// The grant a producer older than the wire header handshake returns.
const LEGACY_ACK_ENABLED: &[u8] = b"enabled";
/// See [`ACK_ENABLED`]. Returned for an allow-list miss / unregistered / a
/// suppressed producer.
const ACK_REFUSED: &[u8] = b"refused";
/// See [`ACK_ENABLED`]. Returned, without enabling egress, when the demand GET
/// states a [`WireHeader`] version other than this build's
/// [`WIRE_HEADER_VERSION`] (or a malformed one): the two sides would read each
/// other's frames at the wrong offsets.
const ACK_REFUSED_WIRE_HEADER: &[u8] = b"refused:wire-header";

/// The zenoh key namespace frames are published under (see
/// [`NetworkManager::data_key`]). It names the [`WIRE_HEADER_VERSION`]; a
/// const assertion below keeps the two from drifting apart.
pub const DATA_KEY_NAMESPACE: &str = "cerulion_w2";
const _: () = assert!(
    WIRE_HEADER_VERSION == 2,
    "bump DATA_KEY_NAMESPACE with the wire header"
);

/// The replying robot named by a demand reply key
/// (`cerulion_q/{robot}/demand{topic}`), or the whole key when it does not
/// have that shape.
fn demand_reply_peer(key: &str) -> &str {
    key.strip_prefix("cerulion_q/")
        .and_then(|rest| rest.split('/').next())
        .unwrap_or(key)
}

/// The demand GET payload: this build's [`WIRE_HEADER_VERSION`], two bytes
/// little-endian.
fn demand_get_payload() -> [u8; 2] {
    WIRE_HEADER_VERSION.to_le_bytes()
}

/// The wire header version a demand GET payload states. A GET with NO payload
/// comes from a demander that predates the handshake, which speaks version 1. A
/// payload that is not exactly two bytes states no version at all (`None`).
fn demand_payload_wire_header_version(payload: Option<&[u8]>) -> Option<u16> {
    match payload {
        None => Some(1),
        Some(&[lo, hi]) => Some(u16::from_le_bytes([lo, hi])),
        Some(_) => None,
    }
}

/// The synthetic RESOURCE label the `catalog` verb passes to the
/// [`DemandAuthorizer`] gate. The catalog enumerates the WHOLE machine (no single
/// topic), and an account gate authorizes on the SUBJECT (the demanding party's
/// account), not the topic - so this descriptor is informational (it names the
/// resource in a refusal log / a future per-resource policy), never a real topic.
const CATALOG_QUERY_RESOURCE: &str = "<catalog: all topics>";

/// The synthetic RESOURCE label the `runs` verb passes to the
/// [`DemandAuthorizer`] gate - the [`CATALOG_QUERY_RESOURCE`] precedent, and a
/// DISTINCT label for the same reason the two verbs are distinct: `runs` serves
/// the machine's live-run set plus each run's whole effective `graph.yaml`, which
/// is strictly more than the topic enumeration `catalog` serves. A future
/// per-resource policy must be able to tell them apart, and a refusal log must
/// name which one was refused.
const RUNS_QUERY_RESOURCE: &str = "<runs: live runs + graphs>";

/// The synthetic RESOURCE label the `fires` verb passes to the
/// [`DemandAuthorizer`] gate. Distinct from [`RUNS_QUERY_RESOURCE`], because a
/// `fires` GET reads when and how each node of a run ticks and arms the run's
/// recording, which a future per-resource policy must be able to refuse on its
/// own, and a refusal log must name.
const FIRES_QUERY_RESOURCE: &str = "<fires: node fire telemetry>";

/// Canonical Cerulion topic names carry a leading `/`
/// (`/{prefix}/{node}/{output}`). The NETWORK layer normalizes every name
/// to canonical form at its boundaries so the wire key-space has exactly
/// one name per topic - a raw no-slash name (tests, tooling) aliases its
/// canonical twin on the network, while locally the two remain distinct
/// iceoryx2 services (only canonical graph topics are bridged in
/// production).
pub(crate) fn canonical_topic(topic: &str) -> std::borrow::Cow<'_, str> {
    if topic.starts_with('/') {
        std::borrow::Cow::Borrowed(topic)
    } else {
        std::borrow::Cow::Owned(format!("/{topic}"))
    }
}

/// Run ONE bounded DEMAND gather - the reconciler's live-query half. A
/// query failure is a transient (returned as `Err`); the caller SKIPS the pass
/// leaving every flag untouched (never disable on a failed gather - that would
/// drop egress on a blip). The returned set is canonical-keyed to match the
/// announce flags.
fn gather_demand_set(
    session: &zenoh::Session,
    window: Duration,
) -> TransportResult<HashSet<String>> {
    let topics = query_live_topics_by_prefix(session, liveliness_prefix(), window)?;
    Ok(topics
        .into_iter()
        .map(|t| canonical_topic(&t).into_owned())
        .collect())
}

/// Apply a gathered DEMAND set to the announced topics with 3-pass
/// hysteresis - the reconciler's PURE decision half (no zenoh, deterministically
/// oracle-testable via [`apply_demand_reconcile_for_test`]).
///
/// For each announced topic: if it is demanded, RESET its absence counter (which
/// also begins TRACKING it) and idempotently [`enable`](TopicBridgeManager::enable_bridge)
/// it (the egress allow-list gate INSIDE `enable_bridge` still enforces posture —
/// the reconciler can never WIDEN egress past the graph's declared list). If it
/// is NOT demanded, increment its absence counter ONLY WHEN THE RECONCILER IS
/// ALREADY TRACKING IT (it enabled it earlier); at [`REMOVE_CONFIRM`] consecutive
/// absences, [`disable`](TopicBridgeManager::disable_bridge) it and stop tracking.
///
/// The tracking guard is load-bearing but PRECISELY scoped: it
/// protects a topic whose demand the reconciler has NEVER observed (a flag
/// flipped by some OTHER path - a direct `enable_bridge`, or the liveliness
/// subscriber - for a topic never in `absence`), leaving it untouched. Once the
/// reconciler OBSERVES a topic's demand it ADOPTS lifecycle ownership of that
/// topic (enable now, absence-disable later) even if another path enabled it
/// first - an observed topic is lifecycle-managed, not guarded.
fn apply_demand_reconcile(
    demand: &HashSet<String>,
    bridge_mgr: &TopicBridgeManager,
    announced: &[String],
    authorizer: &dyn DemandAuthorizer,
    absence: &mut HashMap<String, u32>,
    pass_counter: &AtomicU64,
    enabled_counter: &AtomicU64,
) {
    pass_counter.fetch_add(1, Ordering::Relaxed);
    for topic in announced {
        let canonical = canonical_topic(topic).into_owned();
        // The SAME demand-authorization gate the liveliness watch and the
        // queryable consult: a demand the gate refuses counts as absent, so the
        // belt can never enable egress those paths refused (the watch logs the
        // refusal loudly; repeating it every pass would flood).
        let authorized = demand.contains(&canonical)
            && authorizer
                .authorize_demand(&DemandSubject::Lan { locator: None }, &canonical)
                .is_allowed();
        if authorized {
            // Demand present: (re)start tracking + affirm egress. `enable_bridge`
            // is idempotent and the allow-list gate inside it may still refuse a
            // non-member (the flag stays down). The counter attributes a
            // flip to the RECONCILER only when THIS call genuinely transitioned
            // the flag false→true - a re-affirm of an already-on flag (or a
            // gate-refused non-member) returns `false` and is NOT counted, so on
            // a healthy link (where the subscriber flipped it first) the count
            // stays 0.
            absence.insert(canonical.clone(), 0);
            match bridge_mgr.enable_bridge(&canonical) {
                Ok(true) => {
                    enabled_counter.fetch_add(1, Ordering::Relaxed);
                }
                Ok(false) => {}
                Err(e) => tracing::error!(
                    topic = %canonical,
                    error = %e,
                    "reconciler: enable_bridge failed (bridge manager poisoned)"
                ),
            }
        } else if let Some(count) = absence.get_mut(&canonical) {
            // Only a TRACKED topic (one the reconciler previously enabled from
            // observed demand) is subject to absence-driven removal.
            *count += 1;
            if *count >= REMOVE_CONFIRM {
                match bridge_mgr.disable_bridge(&canonical) {
                    // Log the PRECISE mechanism at the call site —
                    // `disable_bridge` does not imply real-time subscriber
                    // knowledge; only the true→false edge is logged.
                    Ok(true) => tracing::info!(
                        topic = %canonical,
                        remove_confirm = REMOVE_CONFIRM,
                        "network bridge disabled: demand absent across REMOVE_CONFIRM \
                         consecutive reconcile passes"
                    ),
                    Ok(false) => {}
                    Err(e) => tracing::error!(
                        topic = %canonical,
                        error = %e,
                        "reconciler: disable_bridge failed (bridge manager poisoned)"
                    ),
                }
                // Stop tracking after removal - a fresh demand token re-tracks it.
                absence.remove(&canonical);
            }
        }
    }
}

/// The belt feed: refresh `topics` (the reconciler belt's
/// live iteration set) from the bridge manager's registered-topic snapshot (THE
/// source of truth for which topics may egress), re-snapshotting only when the
/// registered membership changed (see the cost discipline below).
///
/// # Why the belt needs this
///
/// The demand reconciler's ~1 s liveliness-query BELT re-affirms egress
/// (and absence-disables) for the topics it iterates. If that set were
/// FROZEN at the BOOT announce list, a topic REGISTERED AT RUNTIME (a
/// `cerulion ros2 attach` dds_bridge's raw route, fed via the control
/// channel or the permissive SHM probe) would ride the queryable + liveliness-
/// subscriber paths but NEVER be re-affirmed by the belt - on exactly the
/// broken-subscriber link the belt exists for, a runtime topic's demand would go
/// un-re-affirmed. Feeding the belt the LIVE registered set closes that: a
/// runtime topic is re-affirmed by the belt the moment it registers.
///
/// # Cost discipline
///
/// The per-pass steady-state cost is one
/// [`TopicBridgeManager::registered_set_is`] check (one mutex lock and one
/// hash lookup per topic, no allocation). Only a CHANGED membership takes the
/// full (locked, allocating) snapshot and rebuilds `topics`. A count check
/// alone is not enough: a host that restarts its gateway inside one process
/// (`TopicBridgeManager::unregister_topics_except`) can drop `/a` and then
/// register `/b`, and this thread outlives that gateway, so a same-count swap
/// must re-snapshot too. The seed at thread spawn IS the boot announce set
/// (canonical, deduplicated), so the check is stable from the first pass and
/// never re-snapshots spuriously.
///
/// Robust: a poisoned bridge mutex leaves `topics` UNCHANGED (the belt keeps its
/// last-known set + logs at `debug!` - never wedges, never silently drops a
/// topic). `registered_topics()` returns CANONICAL, SORTED names, so the refreshed
/// `topics` needs no re-canonicalization ([`apply_demand_reconcile`] canonicalizes
/// each entry again anyway, a no-op on an already-canonical name).
fn refresh_reconcile_topics(bridge_mgr: &TopicBridgeManager, topics: &mut Vec<String>) {
    match bridge_mgr.registered_set_is(topics) {
        // Unchanged (steady state) - the cheap path, no snapshot.
        Ok(true) => {}
        // The membership changed - a runtime registration, or a host restart
        // that retired the prior run's topics. Re-snapshot the live registered
        // set (canonical + sorted) into `topics`.
        Ok(false) => match bridge_mgr.registered_topics() {
            Ok(registered) => {
                topics.clear();
                topics.extend(registered.into_iter().map(|(topic, _)| topic));
            }
            Err(e) => tracing::debug!(
                error = %e,
                "reconciler belt: could not snapshot the registered egress set \
                 (bridge manager poisoned); the belt keeps its last-known iteration set this pass"
            ),
        },
        Err(e) => tracing::debug!(
            error = %e,
            "reconciler belt: could not read the registered egress set \
             (bridge manager poisoned); the belt keeps its last-known iteration set this pass"
        ),
    }
}

/// Once-per-regime latch for the reconciler's bounded demand
/// GATHER - the query half's belt-must-not-be-silent guard. A permanently broken
/// query session freezes every egress flag this regime (no gather ⇒ no
/// reconcile), and at the default log level a bare `debug!` made that
/// indistinguishable from healthy. Mirroring [`IngressWarnLatch`]'s discipline:
/// the FIRST failure of a regime `warn!`s (naming the consequence - flags
/// frozen), repeats downgrade to `debug!` carrying the running count (a
/// per-second failing gather must not flood), and the first SUCCESS after a
/// failure run logs a recovery `info!` with the suppressed count. Owned per
/// reconciler (the background thread and the sync seam each own one), mirroring
/// the `absence` map's lifecycle. `consecutive_failures == 0` is healthy;
/// `== 1` is the loud first, `> 1` the suppressed repeats.
#[derive(Default)]
struct GatherFailureLatch {
    consecutive_failures: u32,
}

/// Run ONE bounded demand gather, applying the gather-failure latch discipline —
/// the shared gather half of every reconcile path. On success (incl. an empty
/// result - the strict connect-only accepter-GET returns Ok(empty), NOT Err),
/// logs a recovery `info!` once if it ends a failure run and returns
/// `Some(demand)`. On failure, latches loud-once (first `warn!` naming the
/// frozen-flags consequence, repeats `debug!`) and returns `None` (the caller
/// leaves every flag untouched - never disable on a query blip).
fn gather_with_latch(
    session: &zenoh::Session,
    gather_latch: &mut GatherFailureLatch,
) -> Option<HashSet<String>> {
    match gather_demand_set(session, RECONCILE_GATHER_WINDOW) {
        Ok(demand) => {
            // Recovery: a success that ends a failure run logs `info!` once with
            // the suppressed count, then re-arms the latch (mirrors
            // `IngressWarnLatch::reset` / `DrainWarnLatch::on_success`).
            if gather_latch.consecutive_failures > 0 {
                tracing::info!(
                    suppressed = gather_latch.consecutive_failures,
                    "demand reconcile query recovered: the reconciler can query \
                     again; egress flags reconcile this pass"
                );
                gather_latch.consecutive_failures = 0;
            }
            Some(demand)
        }
        Err(e) => {
            gather_latch.consecutive_failures += 1;
            if gather_latch.consecutive_failures == 1 {
                tracing::warn!(
                    error = %e,
                    "demand reconcile query FAILED: the demand reconciler cannot \
                     query, so egress flags are FROZEN this regime (no topic can start or \
                     stop egressing until the query recovers); repeats log at debug"
                );
            } else {
                tracing::debug!(
                    error = %e,
                    consecutive_failures = gather_latch.consecutive_failures,
                    "demand reconcile query still failing: egress flags frozen \
                     (repeat; see the first warning for this regime)"
                );
            }
            None
        }
    }
}

/// THE shared reconcile-pass body - run by BOTH the production
/// background thread (see [`NetworkManager::start_demand_reconciler`]) and the
/// synchronous test seam (`reconcile_demand_pass`). One pass: refresh the belt's
/// iteration set from the LIVE registered set (the belt feed —
/// UNCONDITIONAL, so the set is fresh the moment a frozen query recovers), then
/// gather demand once and, on success, apply the liveliness reconcile AND - when
/// `get_state` is `Some` - the GET-expiry sweep against the SAME gathered
/// demand set (the composition rule needs the liveliness view to gate the expiry).
/// A gather failure skips the apply + expiry (flags untouched) and does NOT bump
/// `pass_counter`; it is latched via `gather_latch` so a broken query
/// session is LOUD once per regime instead of a silent `debug!` forever.
///
/// The production thread and the sync seam call
/// THIS ONE function instead of each inlining the pass body, so the belt's
/// `refresh_reconcile_topics` call has EXACTLY ONE call site reachable from both.
/// That unification IS the coverage guarantee - deleting the refresh line here
/// breaks the deterministic sync-seam test
/// (`belt_reaffirms_a_runtime_registered_topic_via_live_reconcile_seam`, which
/// drives this path and trips its 20 s deadline if the refresh is reverted), which
/// therefore covers the production thread BY CONSTRUCTION. There is no
/// second, separately inlined production refresh line a test can leave green while
/// deleting.
///
/// `get_state` is the only place the two callers diverge, and it does NOT fork the
/// shared body: the production thread passes `Some(get_state)` (it owns the
/// GET-keepalive map and runs the expiry sweep every pass); the sync reconcile
/// seam passes `None` (its GET-expiry sweep has a dedicated seam, `get_expiry_pass`,
/// so the reconcile seam must not disable a GET-granted topic as a side effect).
// The shared pass body legitimately threads the reconciler's whole per-pass state
// (session, bridge, iteration set, absence map, two observability counters, the
// gather latch, and the optional GET-keepalive state); bundling any subset would
// obscure the mirror to the production thread's locals rather than clarify it.
#[allow(clippy::too_many_arguments)]
fn run_reconcile_pass_on_session(
    session: &zenoh::Session,
    bridge_mgr: &TopicBridgeManager,
    topics: &mut Vec<String>,
    authorizer_slot: &Mutex<Arc<dyn DemandAuthorizer>>,
    absence: &mut HashMap<String, u32>,
    pass_counter: &AtomicU64,
    enabled_counter: &AtomicU64,
    gather_latch: &mut GatherFailureLatch,
    get_state: Option<&GetDemandState>,
) {
    // Refresh the belt's iteration set from the LIVE registered
    // set BEFORE gathering - UNCONDITIONAL (runs whether or not the gather
    // succeeds) so the set is fresh the moment a frozen query recovers. This is
    // the ONE refresh call site both production and the sync seam reach.
    refresh_reconcile_topics(bridge_mgr, topics);
    // Gather once; apply the liveliness reconcile AND (production only) the
    // GET-expiry sweep against the SAME demand set. A failed/frozen gather skips
    // BOTH (never disable on an unknown liveliness view - the conservative arm).
    if let Some(demand) = gather_with_latch(session, gather_latch) {
        // Re-read the authorizer AFTER the gather: a `set_lan_access` that
        // landed while the blocking gets ran must apply to the grants this
        // pass is about to make, not to the next one.
        let authorizer = authorizer_slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        apply_demand_reconcile(
            &demand,
            bridge_mgr,
            topics,
            authorizer.as_ref(),
            absence,
            pass_counter,
            enabled_counter,
        );
        if let Some(get_state) = get_state {
            run_get_expiry(bridge_mgr, get_state, &demand, Instant::now());
        }
    }
}

/// Sleep `dur`, waking early (returning `true`) if the reconciler's
/// broadcast shutdown signal arrives. Polls the signal every ≤50 ms so a Drop
/// join is prompt instead of waiting up to a full [`RECONCILE_INTERVAL`]. Sync
/// (the reconciler thread has no tokio runtime), so it polls `try_recv` rather
/// than `.await` - the sync-appropriate shape of `stop_task`'s broadcast pattern.
fn sleep_with_shutdown(rx: &mut tokio::sync::broadcast::Receiver<()>, dur: Duration) -> bool {
    use tokio::sync::broadcast::error::TryRecvError;
    let deadline = Instant::now() + dur;
    loop {
        match rx.try_recv() {
            // A send, a closed sender (manager dropped), or a lag (we only ever
            // send once, so this is unreachable) - all mean "shut down".
            Ok(()) | Err(TryRecvError::Closed) | Err(TryRecvError::Lagged(_)) => return true,
            Err(TryRecvError::Empty) => {}
        }
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return false;
        }
        std::thread::sleep(remaining.min(Duration::from_millis(50)));
    }
}

/// TEST SEAM: apply a HAND-BUILT demand set to the announced topics with
/// the production hysteresis logic - no zenoh, fully deterministic. Delegates to
/// the exact [`apply_demand_reconcile`] the background thread runs, so the
/// hysteresis + allow-list + tracking-guard oracle tests exercise the real code
/// path (not a re-implementation).
#[cfg(any(test, feature = "test-helpers"))]
pub fn apply_demand_reconcile_for_test(
    demand: &HashSet<String>,
    bridge_mgr: &TopicBridgeManager,
    announced: &[String],
    absence: &mut HashMap<String, u32>,
    pass_counter: &AtomicU64,
    enabled_counter: &AtomicU64,
) {
    apply_demand_reconcile(
        demand,
        bridge_mgr,
        announced,
        &AllowAllAuthorizer,
        absence,
        pass_counter,
        enabled_counter,
    );
}

/// TEST SEAM: refresh `topics` from the bridge manager's live
/// registered set via the EXACT production [`refresh_reconcile_topics`] the belt
/// runs - no zenoh, fully deterministic. The oracle-vector driver for the belt
/// feed's monotonic-count dirty-check (a runtime registration grows `topics`; an
/// unchanged count leaves it byte-identical).
#[cfg(any(test, feature = "test-helpers"))]
pub fn refresh_reconcile_topics_for_test(
    bridge_mgr: &TopicBridgeManager,
    topics: &mut Vec<String>,
) {
    refresh_reconcile_topics(bridge_mgr, topics);
}

/// TEST SEAM: run the refresh-then-apply CORE of one belt pass on a
/// HAND-BUILT demand set - refresh `topics` from the live registered set THEN apply
/// the reconcile. Fully deterministic, no zenoh: it exercises the same
/// `refresh_reconcile_topics` + `apply_demand_reconcile` steps the shared pass body
/// (`run_reconcile_pass_on_session`) runs, but WITHOUT the zenoh gather (the caller
/// supplies `demand` directly) so the belt feed is testable off-wire. This is the
/// belt-feed integration oracle: a topic registered AT RUNTIME (not in the seed
/// `topics`) is picked up by the refresh and re-affirmed by the apply - the mutation
/// kill is the refresh: without it `topics` stays frozen and a runtime topic is
/// never enabled. (The refresh call INSIDE the shared production pass body is
/// covered separately by the LIVE sync-seam test - see
/// `run_reconcile_pass_on_session`.)
#[cfg(any(test, feature = "test-helpers"))]
pub fn refresh_and_apply_demand_reconcile_for_test(
    demand: &HashSet<String>,
    bridge_mgr: &TopicBridgeManager,
    topics: &mut Vec<String>,
    absence: &mut HashMap<String, u32>,
    pass_counter: &AtomicU64,
    enabled_counter: &AtomicU64,
) {
    refresh_reconcile_topics(bridge_mgr, topics);
    apply_demand_reconcile(
        demand,
        bridge_mgr,
        topics,
        &AllowAllAuthorizer,
        absence,
        pass_counter,
        enabled_counter,
    );
}

// ===========================================================================
// Queryable inversion - the wire-proven demand path.
//
// A liveliness-token demand path uses the TWO BROKEN directions of a strict
// connect-only, listen-less, scouting-off zenoh 1.8 peer link (the dialer
// declares a `cerulion_lv` token; the accepter GETs `cerulion_lv/**`). This
// inverts onto the two WORKING directions: the PRODUCER (accepter) declares the
// verb-dispatched QUERYABLE at `cerulion_q/{robot}/**` (an accepter
// declaration - reaches the dialer), and the DEMANDER (dialer) GETs its `demand`
// verb (a dialer query - reaches the accepter) to pull egress ON with a
// synchronous ack. Each granted GET stamps a
// last-seen instant; the producer's reconciler thread expires a topic (disables
// egress) when its last GET aged past DEMAND_TTL AND liveliness is also absent
// (the composition rule - a topic disables only when BOTH paths release it).
// ===========================================================================

/// PRODUCER-side GET-demand tracking. The demand QUERYABLE's zenoh
/// callback records the last-GET instant per ALLOWED canonical topic here; the
/// reconciler thread's EXPIRY sweep reads it and disables a topic whose last GET
/// aged past `DEMAND_TTL` AND which liveliness is not holding. Shared (`Arc`)
/// between the queryable callback (writer) and the reconciler thread + the
/// gateway's Principle-#3 accessors (readers). All counters are `Relaxed` - a
/// monotone tally, never a synchronization point.
#[derive(Default)]
pub struct GetDemandState {
    /// canonical topic → last GET `Instant` (PRESENT ⇒ GET-granted / holding
    /// egress via the queryable path).
    last_get: Mutex<HashMap<String, Instant>>,
    /// cumulative ALLOWED grants applied by the queryable (enable + record).
    grants: AtomicU64,
    /// cumulative GET refusals (allow-list miss / unregistered / suppressed).
    refusals: AtomicU64,
    /// cumulative GET-expiry disables applied by the reconciler thread.
    expiries: AtomicU64,
    /// cumulative GETs refused because the demander's wire header version is
    /// not this build's.
    wire_header_refusals: AtomicU64,
    /// flood suppression for the wire header refusal, one latch per
    /// (stated version, topic), a key part at most [`LATCH_KEY_PART_MAX_LEN`]
    /// bytes: loud on the first refusal of each, counted repeats, decade
    /// re-announcements. A GET at this build's version comes from another
    /// peer, so it never re-arms a mismatched key.
    wire_header_latches: Mutex<KeyedLatches<(Option<u16>, String)>>,
    /// wire header refusals whose demanded topic was longer than
    /// [`LATCH_KEY_PART_MAX_LEN`], so no per-topic latch was stored: they were
    /// reported through the shared overflow latch.
    wire_header_latch_overlong: AtomicU64,
}

/// The most distinct keys a [`KeyedLatches`] tracks; past it every new key
/// shares one overflow latch, so a hostile or huge network cannot grow it.
const KEYED_LATCHES_CAP: usize = 256;

/// The most distinct replying peers a demander names in its ack peer set;
/// past it a new peer is counted as an overflow and not stored, so a hostile
/// or huge network cannot grow the set.
const ACK_PEERS_CAP: usize = KEYED_LATCHES_CAP;

/// The longest replying peer name (bytes) a demander stores in its ack peer
/// set. The name is the robot segment of the reply key, which the replier
/// chooses, so a longer one is counted as overlong and not stored.
const ACK_PEER_MAX_LEN: usize = super::mirror_registry::MAX_MIRROR_ROBOT_LEN;

/// The longest key part (bytes) either demand wire header latch table stores:
/// the replying peer name and the topic on the demander side, the demanded
/// topic on the producer side. The peer chooses the demander's peer name (the
/// robot segment of the reply key) and the producer's topic (from the demand
/// key); the demander's topic is its own ingress topic and shares the one rule
/// so a key has one bound. A longer part is counted as overlong and never
/// stored; its refusal is reported through the table's shared overflow latch
/// instead. The same limit as the ack peer set's. Every real canonical topic
/// is shorter (a local topic is at most 249 bytes), so no real key loses its
/// own latch.
const LATCH_KEY_PART_MAX_LEN: usize = ACK_PEER_MAX_LEN;

/// The most distinct producer identities a demander holds in its harvested
/// identity set; past it a new identity is counted as an overflow and not
/// stored, so a hostile or huge network cannot grow the set or the per-pass
/// GET fan-out.
const HARVESTED_IDENTITIES_CAP: usize = KEYED_LATCHES_CAP;

/// The longest producer identity (bytes) a demander stores in its harvested
/// identity set. The identity is the robot segment of an announce key, which
/// the announcing peer chooses, so a longer one is counted as overlong and
/// not stored.
const HARVESTED_IDENTITY_MAX_LEN: usize = ACK_PEER_MAX_LEN;

/// Consecutive successful harvests an identity may be absent before its slot
/// is reclaimed. Surviving 1-2 missed harvests avoids evicting healthy
/// producers on a partial or blipped announce query, while reclaiming departed
/// or withdrawn producers within a few demand passes so replacement producers
/// are never permanently blocked behind a full set.
const HARVESTED_IDENTITY_STALE_PASSES: u64 = 3;

/// Bounded harvested producer identity table with pass-based staleness expiry.
/// Each entry records the `harvest_pass` on which it was last announced.
#[derive(Default)]
struct HarvestedIdentities {
    entries: std::collections::BTreeMap<String, u64>,
    harvest_pass: u64,
}

impl HarvestedIdentities {
    fn clear(&mut self) {
        self.entries.clear();
        self.harvest_pass = 0;
    }

    fn key_set(&self) -> BTreeSet<String> {
        self.entries.keys().cloned().collect()
    }
}

/// Flood-suppression latches keyed per (stated version, topic) on the
/// producer side and per (replying peer, topic) on the demander side, bounded
/// at [`KEYED_LATCHES_CAP`] keys of parts at most [`LATCH_KEY_PART_MAX_LEN`]
/// bytes, plus one shared overflow latch for every key it will not store.
struct KeyedLatches<K: Ord> {
    by_key: std::collections::BTreeMap<K, FailureRegimeLatch>,
    overflow: FailureRegimeLatch,
}

impl<K: Ord> Default for KeyedLatches<K> {
    fn default() -> Self {
        Self {
            by_key: std::collections::BTreeMap::new(),
            overflow: FailureRegimeLatch::new(),
        }
    }
}

impl<K: Ord> KeyedLatches<K> {
    /// The latch for `key`, created on first use while under the cap.
    fn latch(&mut self, key: K) -> &mut FailureRegimeLatch {
        if self.by_key.contains_key(&key) || self.by_key.len() < KEYED_LATCHES_CAP {
            self.by_key.entry(key).or_default()
        } else {
            &mut self.overflow
        }
    }

    /// Re-arm `key`'s latch if it exists (a success from that key's peer).
    fn success(&mut self, key: &K) -> Option<u64> {
        self.by_key
            .get_mut(key)
            .and_then(FailureRegimeLatch::on_success)
    }

    /// The shared overflow latch, for a key this table will not store.
    fn overflow(&mut self) -> &mut FailureRegimeLatch {
        &mut self.overflow
    }
}

impl GetDemandState {
    /// Grant/expiry atomicity: record one ALLOWED grant under an
    /// ALREADY-HELD `last_get` guard - bump the grant tally and stamp the topic's
    /// last-GET instant (which BEGINS/refreshes its keepalive - the producer
    /// expiry sweep releases egress `DEMAND_TTL` after this). The queryable
    /// callback ([`handle_demand_verb`]) holds `last_get` across
    /// `enable_bridge` + `is_enabled` + this stamp so the expiry sweep - which
    /// holds `last_get` across its WHOLE sweep - cannot race a fresh grant into a
    /// spurious disable (enable → sweep-disable+remove → stamp would leave egress
    /// OFF but the ack lying ENABLED with a fresh stamp). Counter + stamp
    /// semantics are identical to the pre-split one-shot grant; only the lock is
    /// now the caller's to hold across the enable+ack+stamp critical section.
    fn record_grant_locked(&self, last: &mut HashMap<String, Instant>, canonical: &str) {
        self.grants.fetch_add(1, Ordering::Relaxed);
        last.insert(canonical.to_string(), Instant::now());
    }

    /// Record one refusal (no keepalive stamp - a refused topic is NOT holding
    /// egress, so it must not keep any GET-granted state alive).
    fn record_refusal(&self) {
        self.refusals.fetch_add(1, Ordering::Relaxed);
    }

    /// Observable state (Principle #3): cumulative allowed GET grants applied.
    pub fn grant_count(&self) -> u64 {
        self.grants.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): cumulative GET refusals.
    pub fn refusal_count(&self) -> u64 {
        self.refusals.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): cumulative GET-expiry disables.
    pub fn expiry_count(&self) -> u64 {
        self.expiries.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): cumulative GETs refused with
    /// `refused:wire-header` (the demander's wire header version differs from
    /// this build's, or its GET stated none this build can read).
    pub fn wire_header_refusal_count(&self) -> u64 {
        self.wire_header_refusals.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): wire header refusals whose demanded
    /// topic was longer than 256 bytes, so they share the overflow latch
    /// instead of their own. Not 0 means a peer sends demands for topics no
    /// build of this robot can carry.
    pub fn wire_header_refusal_latch_overlong_count(&self) -> u64 {
        self.wire_header_latch_overlong.load(Ordering::Relaxed)
    }

    /// The wire header gate of one demand GET, run before any grant decision:
    /// `Some(ack)` refuses it (counted, loud on the first of a run, egress
    /// untouched), `None` lets the grant decision run.
    fn wire_header_gate(&self, canonical: &str, payload: Option<&[u8]>) -> Option<&'static [u8]> {
        let peer = demand_payload_wire_header_version(payload);
        if peer == Some(WIRE_HEADER_VERSION) {
            return None;
        }
        self.wire_header_refusals.fetch_add(1, Ordering::Relaxed);
        let peer_text = match peer {
            Some(v) => v.to_string(),
            None => "unreadable".to_string(),
        };
        let mut latches = self
            .wire_header_latches
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let decision = if canonical.len() > LATCH_KEY_PART_MAX_LEN {
            self.wire_header_latch_overlong
                .fetch_add(1, Ordering::Relaxed);
            latches.overflow().on_failure()
        } else {
            // hot-path-alloc-ok: cold, a refused demand GET on the control plane.
            latches.latch((peer, canonical.to_string())).on_failure()
        };
        drop(latches);
        match decision {
            RegimeDecision::Loud => tracing::warn!(
                topic = %canonical,
                peer_wire_header = %peer_text,
                local_wire_header = WIRE_HEADER_VERSION,
                "demand REFUSED: the demanding machine runs a Cerulion build with a different \
                 wire header version, so neither side could read the other's frames; serving \
                 nothing. Install the same Cerulion release on both machines"
            ),
            RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                topic = %canonical,
                peer_wire_header = %peer_text,
                local_wire_header = WIRE_HEADER_VERSION,
                total_failures = total,
                suppressed,
                "demand GETs still refused for a wire header version mismatch"
            ),
            RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                topic = %canonical,
                peer_wire_header = %peer_text,
                suppressed,
                "demand GET refused for a wire header version mismatch (repeat)"
            ),
        }
        Some(ACK_REFUSED_WIRE_HEADER)
    }

    /// Observable state (Principle #3): the canonical topics currently GET-granted
    /// (holding egress via a fresh-enough GET), SORTED for deterministic
    /// assertions. Poison-recovering.
    pub fn granted_topics(&self) -> Vec<String> {
        let last = self
            .last_get
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut topics: Vec<String> = last.keys().cloned().collect();
        topics.sort();
        topics
    }
}

/// DEMANDER-side demand-GET tracking. The demand GET loop reads the
/// ingress topics to demand + the harvested producer identities and records the
/// acks it saw. Shared (`Arc`) between the GET loop thread + the gateway's
/// Principle-#3 accessors.
#[derive(Default)]
pub struct DemandGetState {
    /// canonical ingress topics to demand each pass.
    topics: Mutex<Vec<String>>,
    /// producer robot identities harvested from the announce space - targets the
    /// EXPLICIT GETs, at most [`HARVESTED_IDENTITIES_CAP`] identities of at most
    /// [`HARVESTED_IDENTITY_MAX_LEN`] bytes each, with stale entries reclaimed
    /// after [`HARVESTED_IDENTITY_STALE_PASSES`] consecutive missed harvests.
    /// Empty ⇒ the WILDCARD fallback (`cerulion_q/*/demand{topic}`, which
    /// intersects every producer's `cerulion_q/{robot}/**` queryable).
    identities: Mutex<HarvestedIdentities>,
    /// Bumped, under the `identities` lock, each time the last topic leaves
    /// and the identities are forgotten. A pass records it before its harvest
    /// query and stores what it harvested only if it is unchanged, so a pass
    /// of an earlier demand lifecycle cannot refill the forgotten set.
    identity_epoch: AtomicU64,
    /// harvested producer identities refused because the identity set was full.
    harvested_identity_overflow: AtomicU64,
    /// harvested producer identities refused because the identity was longer
    /// than [`HARVESTED_IDENTITY_MAX_LEN`].
    harvested_identity_overlong: AtomicU64,
    /// shared flood-suppression latch for harvested identities refused for
    /// exceeding the count cap or byte-length limit: loud on the first refusal,
    /// counted repeats at debug, decade re-announcements.
    harvested_identity_overflow_latch: Mutex<FailureRegimeLatch>,
    /// cumulative demand-GET passes run.
    passes: AtomicU64,
    /// cumulative replies acking "enabled".
    enabled_acks: AtomicU64,
    /// cumulative replies acking "refused".
    refused_acks: AtomicU64,
    /// cumulative replies acking "refused:wire-header" (the producer runs a
    /// build with a different wire header version).
    wire_header_refused_acks: AtomicU64,
    /// the replying peers whose acks the three counters above counted, at most
    /// [`ACK_PEERS_CAP`] names of at most [`ACK_PEER_MAX_LEN`] bytes each.
    ack_peers: Mutex<BTreeSet<String>>,
    /// counted acks whose new peer was not stored because the set was full.
    ack_peer_overflow: AtomicU64,
    /// counted acks whose peer was not stored because its name was too long.
    ack_peer_overlong: AtomicU64,
    /// flood suppression for the wire header refusals this demander receives,
    /// one latch per (replying peer, topic), a key part at most
    /// [`LATCH_KEY_PART_MAX_LEN`] bytes, re-armed by a grant from that peer.
    wire_header_latches: Mutex<KeyedLatches<(String, String)>>,
    /// wire header refusal acks whose peer name or topic was longer than
    /// [`LATCH_KEY_PART_MAX_LEN`], so no per-(peer, topic) latch was stored:
    /// they were reported through the shared overflow latch.
    wire_header_latch_overlong: AtomicU64,
    /// once-per-regime GET-failure latch (loud-once; a dead link must not flood).
    fail: Mutex<GatherFailureLatch>,
}

impl DemandGetState {
    /// Add a canonical ingress topic to the DYNAMIC demand set (idempotent -
    /// a duplicate is a no-op). The background demand-GET loop re-reads the topic
    /// set every pass, so a topic added while the loop runs is demanded on the very
    /// next pass. This is the seam that lets a PURE-INGRESS demander
    /// (`cerulion-netd`) grow its keepalive set as consumers demand new mirrors,
    /// and a gateway add its ingress topics at boot.
    pub fn add_topic(&self, canonical: String) {
        let mut topics = self
            .topics
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if !topics.contains(&canonical) {
            topics.push(canonical);
        }
    }

    /// Remove a canonical ingress topic from the DYNAMIC demand set (a
    /// mirror's last consumer left, the bridge is torn down). The loop stops
    /// GETting it on the next pass. A topic that was never present is a no-op.
    /// Removing the last topic also forgets the harvested producer
    /// identities: the next user of the set (a gateway started again on the
    /// same manager) starts from the wildcard GET and harvests its own peers,
    /// so a peer that left is never the only one asked.
    pub fn remove_topic(&self, canonical: &str) {
        let mut topics = self
            .topics
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        topics.retain(|t| t != canonical);
        if topics.is_empty() {
            let mut identities = self
                .identities
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            identities.clear();
            self.identity_epoch.fetch_add(1, Ordering::AcqRel);
        }
    }

    /// The identity epoch a pass records before its harvest query.
    fn identity_epoch(&self) -> u64 {
        self.identity_epoch.load(Ordering::Acquire)
    }

    /// Store the producer identities a harvest started at `epoch` learned,
    /// leaving out `self_identity` and refusing any identity over
    /// [`HARVESTED_IDENTITY_MAX_LEN`] bytes or past [`HARVESTED_IDENTITIES_CAP`].
    /// When `complete` is `true`, advances the staleness pass counter, refreshes
    /// currently announced identities, reclaims entries absent for
    /// [`HARVESTED_IDENTITY_STALE_PASSES`] consecutive complete harvests, and
    /// admits new identities up to the cap. When `complete` is `false` (an
    /// unfinished or error-spoiled window), neither advances the pass counter
    /// nor evicts entries, while still refreshing seen peers and admitting new
    /// ones up to the cap. Dropped whole when the identities were forgotten
    /// since `epoch`: they belong to an earlier demand lifecycle.
    // hot-path-alloc-ok-fn: cold, one announce harvest per demand GET pass on the control plane.
    fn record_harvest(
        &self,
        epoch: u64,
        robots: impl IntoIterator<Item = String>,
        self_identity: Option<&str>,
        complete: bool,
    ) {
        let (overlong, overflow) = {
            let mut state = self
                .identities
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if self.identity_epoch.load(Ordering::Acquire) != epoch {
                return;
            }
            if complete {
                state.harvest_pass = state.harvest_pass.saturating_add(1);
            }
            let pass = state.harvest_pass;

            // Belt and suspenders: NEVER demand from OURSELVES. A Strict gateway
            // announces its own identity, so the harvest would otherwise learn
            // self and emit a `cerulion_q/{self}/demand{...}` self-query every
            // pass - including for its own INGRESS topics, which the grant-side
            // self-ingress guard already refuses without warning. Dropping self
            // here avoids the wasted self round-trip entirely (the wildcard-`*`
            // fallback residual stays covered by that grant-side guard).
            let mut overlong = 0u64;
            let mut overflow = 0u64;
            // Bounded at HARVESTED_IDENTITIES_CAP distinct candidates: even if
            // every existing slot expires below, at most that many new
            // identities can ever be admitted in one pass.
            let mut new_candidates = BTreeSet::new();
            for robot in robots {
                if self_identity == Some(robot.as_str()) {
                    continue;
                }
                if robot.len() > HARVESTED_IDENTITY_MAX_LEN {
                    overlong += 1;
                } else if let Some(last_seen) = state.entries.get_mut(&robot) {
                    *last_seen = pass;
                } else if new_candidates.contains(&robot) {
                    continue;
                } else if new_candidates.len() < HARVESTED_IDENTITIES_CAP {
                    new_candidates.insert(robot);
                } else {
                    overflow += 1;
                }
            }

            // Only a complete harvest ages and reclaims absent identities; a
            // partial or timed-out window must never evict a healthy producer.
            if complete {
                state.entries.retain(|_, last_seen| {
                    pass.saturating_sub(*last_seen) < HARVESTED_IDENTITY_STALE_PASSES
                });
            }

            for robot in new_candidates {
                if state.entries.len() < HARVESTED_IDENTITIES_CAP {
                    state.entries.insert(robot, pass);
                } else {
                    overflow += 1;
                }
            }
            (overlong, overflow)
        };
        if overlong > 0 {
            self.harvested_identity_overlong
                .fetch_add(overlong, Ordering::Relaxed);
            for _ in 0..overlong {
                self.record_harvested_identity_refusal("overlong");
            }
        }
        if overflow > 0 {
            self.harvested_identity_overflow
                .fetch_add(overflow, Ordering::Relaxed);
            for _ in 0..overflow {
                self.record_harvested_identity_refusal("cap");
            }
        }
    }

    /// Refresh an already-harvested producer identity's last-seen pass when a
    /// demand GET to it succeeds, so a working stream is never evicted solely
    /// because announce harvests missed it. Never inserts an unknown peer.
    fn touch_harvested_identity(&self, peer: &str) {
        let mut state = self
            .identities
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let pass = state.harvest_pass;
        if let Some(last_seen) = state.entries.get_mut(peer) {
            *last_seen = pass;
        }
    }

    /// Report one refused harvested producer identity through the shared
    /// overflow latch: loud `warn!` on the first refusal, `debug!` repeats,
    /// and decade `warn!` re-announcements carrying `total_failures=`.
    fn record_harvested_identity_refusal(&self, kind: &'static str) {
        let decision = {
            let mut latch = self
                .harvested_identity_overflow_latch
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            latch.on_failure()
        };
        match decision {
            RegimeDecision::Loud => tracing::warn!(
                kind,
                cap = HARVESTED_IDENTITIES_CAP,
                max_len = HARVESTED_IDENTITY_MAX_LEN,
                "demand GET identity harvest REFUSED a peer identity over the bound; \
                 ignoring excess identities so per-pass GET fan-out stays bounded"
            ),
            RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                kind,
                cap = HARVESTED_IDENTITIES_CAP,
                max_len = HARVESTED_IDENTITY_MAX_LEN,
                total_failures = total,
                suppressed,
                "demand GET identity harvest still refusing peer identities over the bound"
            ),
            RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                kind,
                suppressed,
                "demand GET identity harvest refused a peer identity over the bound (repeat)"
            ),
        }
    }

    /// Observable state (Principle #3): the number of canonical topics currently demanded.
    pub fn topic_count(&self) -> usize {
        self.topics
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .len()
    }

    /// Observable state (Principle #3): cumulative demand-GET passes run.
    pub fn pass_count(&self) -> u64 {
        self.passes.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): cumulative replies acking "enabled".
    pub fn enabled_ack_count(&self) -> u64 {
        self.enabled_acks.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): cumulative replies acking "refused".
    pub fn refused_ack_count(&self) -> u64 {
        self.refused_acks.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): cumulative replies acking
    /// "refused:wire-header".
    pub fn wire_header_refused_ack_count(&self) -> u64 {
        self.wire_header_refused_acks.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): "refused:wire-header" (or legacy
    /// grant) acks whose peer name or topic was longer than 256 bytes, so
    /// they share the overflow latch instead of their own. Not 0 means one
    /// producer's refusals may be suppressed under another's.
    pub fn wire_header_refused_ack_latch_overlong_count(&self) -> u64 {
        self.wire_header_latch_overlong.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): counted acks from a new peer that was
    /// not stored because the peer set held its cap of 256 names. Not 0
    /// means [`Self::ack_peers`] is incomplete.
    pub fn ack_peer_overflow_count(&self) -> u64 {
        self.ack_peer_overflow.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): counted acks whose peer name was
    /// longer than 256 bytes, so it was not stored. Not 0
    /// means [`Self::ack_peers`] is incomplete.
    pub fn ack_peer_overlong_count(&self) -> u64 {
        self.ack_peer_overlong.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): the replying robots whose acks the
    /// ack counters counted, SORTED. An ack this build does not know names no
    /// peer, as it is in no counter. A peer past the cap or over the length
    /// limit is not named: see [`Self::ack_peer_overflow_count`] and
    /// [`Self::ack_peer_overlong_count`].
    pub fn ack_peers(&self) -> Vec<String> {
        self.ack_peers
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .iter()
            .cloned()
            .collect()
    }

    /// Tally one demand ack from `peer` (the replying robot). A grant re-arms
    /// that peer's wire header latch for the topic; a wire header refusal is
    /// counted and loud on the first of a run per (peer, topic); a refusal
    /// whose peer or topic is overlong shares the overflow latch instead.
    // hot-path-alloc-ok-fn: cold, one ack per demand GET reply on the control plane.
    fn record_ack(&self, peer: &str, topic: &str, ack: &[u8]) {
        if ack == ACK_ENABLED
            || ack == ACK_REFUSED
            || ack == ACK_REFUSED_WIRE_HEADER
            || ack == LEGACY_ACK_ENABLED
        {
            let mut peers = self
                .ack_peers
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if peer.len() > ACK_PEER_MAX_LEN {
                self.ack_peer_overlong.fetch_add(1, Ordering::Relaxed);
            } else if !peers.contains(peer) {
                if peers.len() < ACK_PEERS_CAP {
                    peers.insert(peer.to_string());
                } else {
                    self.ack_peer_overflow.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        if ack == ACK_ENABLED && !peer.is_empty() {
            self.touch_harvested_identity(peer);
        }
        let key_fits =
            peer.len() <= LATCH_KEY_PART_MAX_LEN && topic.len() <= LATCH_KEY_PART_MAX_LEN;
        let mut latches = self
            .wire_header_latches
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if ack == ACK_ENABLED {
            self.enabled_acks.fetch_add(1, Ordering::Relaxed);
            // An overlong key has no latch of its own to re-arm, and a grant
            // never re-arms the shared overflow latch.
            if key_fits {
                latches.success(&(peer.to_string(), topic.to_string()));
            }
        } else if ack == ACK_REFUSED {
            self.refused_acks.fetch_add(1, Ordering::Relaxed);
        } else if ack == ACK_REFUSED_WIRE_HEADER || ack == LEGACY_ACK_ENABLED {
            // A legacy grant comes from a producer that publishes under the
            // previous key namespace: as unreachable as an explicit refusal.
            self.wire_header_refused_acks
                .fetch_add(1, Ordering::Relaxed);
            let decision = if key_fits {
                latches
                    .latch((peer.to_string(), topic.to_string()))
                    .on_failure()
            } else {
                self.wire_header_latch_overlong
                    .fetch_add(1, Ordering::Relaxed);
                latches.overflow().on_failure()
            };
            match decision {
                RegimeDecision::Loud => tracing::warn!(
                    topic = %topic,
                    peer = %peer,
                    local_wire_header = WIRE_HEADER_VERSION,
                    "demand REFUSED by the producing machine: it runs a Cerulion build with a \
                     different wire header version, so this topic cannot be received from it. \
                     Install the same Cerulion release on both machines"
                ),
                RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                    topic = %topic,
                    total_failures = total,
                    suppressed,
                    "demand still refused by the producer for a wire header version mismatch"
                ),
                RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                    topic = %topic,
                    suppressed,
                    "demand refused by the producer for a wire header version mismatch (repeat)"
                ),
            }
        }
    }

    /// Observable state (Principle #3): the harvested producer identities, SORTED. Empty
    /// until the first announce harvest lands (until then GETs use the wildcard).
    /// An identity past the cap or over the byte-length limit is not stored: see
    /// [`Self::harvested_identity_overflow_count`] and
    /// [`Self::harvested_identity_overlong_count`].
    pub fn harvested_identities(&self) -> Vec<String> {
        let state = self
            .identities
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        state.entries.keys().cloned().collect()
    }

    /// Observable state (Principle #3): number of harvested producer identities.
    pub fn harvested_identity_count(&self) -> usize {
        self.identities
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .entries
            .len()
    }

    /// Observable state (Principle #3): harvested producer identities refused
    /// because the identity set held its cap of 256 names. Not 0 means
    /// [`Self::harvested_identities`] is incomplete.
    pub fn harvested_identity_overflow_count(&self) -> u64 {
        self.harvested_identity_overflow.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): harvested producer identities refused
    /// because the identity was longer than 256 bytes. Not 0 means
    /// [`Self::harvested_identities`] is incomplete.
    pub fn harvested_identity_overlong_count(&self) -> u64 {
        self.harvested_identity_overlong.load(Ordering::Relaxed)
    }

    /// A per-pass GET failure: latch loud-once (first `warn!`, repeats `debug!`).
    fn record_get_failure(&self, error: &TransportError) {
        let mut latch = self
            .fail
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        latch.consecutive_failures += 1;
        if latch.consecutive_failures == 1 {
            tracing::warn!(
                error = %error,
                "demand GET FAILED: the demander cannot query the producer's demand \
                 queryable, so its ingress topics may never start egressing on the remote; \
                 repeats log at debug"
            );
        } else {
            tracing::debug!(
                error = %error,
                consecutive_failures = latch.consecutive_failures,
                "demand GET still failing (repeat; see the first warning for this regime)"
            );
        }
    }

    /// A pass with no GET failures ends any failure run: recovery `info!` once.
    fn record_get_success(&self) {
        let mut latch = self
            .fail
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if latch.consecutive_failures > 0 {
            tracing::info!(
                suppressed = latch.consecutive_failures,
                "demand GET recovered: the demander can query the producer again"
            );
            latch.consecutive_failures = 0;
        }
    }
}

/// PURE: build the demand-GET selectors for ONE canonical ingress
/// topic under the `cerulion_q` query surface. With harvested identities, target
/// each EXPLICITLY (`cerulion_q/{robot}/demand{canonical}`) - precise, no wildcard
/// fan-out; otherwise fall back to the single-chunk WILDCARD
/// (`cerulion_q/*/demand{canonical}`), which intersects every producer's
/// `cerulion_q/{robot}/**` queryable. Deterministic order (the `BTreeSet` iterates
/// sorted). Oracle-tested (no zenoh).
fn demand_get_selectors(canonical_topic: &str, identities: &BTreeSet<String>) -> Vec<String> {
    if identities.is_empty() {
        vec![cerulion_q::demand_selector("*", canonical_topic)]
    } else {
        identities
            .iter()
            .map(|robot| cerulion_q::demand_selector(robot, canonical_topic))
            .collect()
    }
}

/// PURE: given the GET last-seen map, the liveliness demand set (topics
/// the subscriber/reconciler path is holding this pass), and `now`, return the
/// canonical topics whose GET-grant has EXPIRED (older than `ttl`) AND which
/// liveliness is NOT holding - the composition rule: a topic disables only when
/// BOTH paths have released it. SORTED (deterministic). Oracle-tested (no zenoh,
/// no clock - the caller passes `now`).
fn get_expired_topics(
    last_get: &HashMap<String, Instant>,
    liveliness_demand: &HashSet<String>,
    now: Instant,
    ttl: Duration,
) -> Vec<String> {
    let mut expired: Vec<String> = last_get
        .iter()
        .filter(|(topic, &stamped)| {
            now.saturating_duration_since(stamped) > ttl
                && !liveliness_demand.contains(topic.as_str())
        })
        .map(|(topic, _)| topic.clone())
        .collect();
    expired.sort();
    expired
}

/// The AllowAll-only permissive SHM PROBE - the automagic that closes
/// the runtime-raw-route demand gap for a `cerulion ros2 attach` robot.
///
/// # The problem it solves (decision: option 3's automagic)
///
/// A generic `ros2 attach` robot's dds_bridge creates ~90 SHM publishers at
/// RUNTIME (raw routes like `/utlidar/cloud`). None are in the boot
/// [`GatewayPlan`](super::gateway::GatewayPlan), so a remote DEMAND for one names
/// a topic the gateway has NOT registered → the demand paths refuse it
/// ("unregistered"). The control channel closes the gap when a worker PUSHES a
/// registration over it; this probe closes it for the automagic case where
/// no worker registered but the service is LIVE in local SHM: when a demand names
/// an UNregistered topic AND the egress posture is permissive (`AllowAll`), the
/// gateway probes local SHM for a live service of that name and, if found,
/// registers + announces it on the spot - the approved announce-on-first-serve
/// semantics - so the demand GRANTS exactly like a plan-declared producer.
///
/// # Safety by construction
///
/// - **AllowAll ONLY.** Under a Strict (explicit `network:` block → allow-list)
///   posture the probe never runs (by design - an explicit block is a
///   TIGHTENING, so unknown topics stay refused). [`Self::try_serve`] returns
///   [`ProbeVerdict::NotPermissive`] without touching a counter.
/// - **Open-only, TOCTOU-safe.** The SHM check is
///   [`TransportManager::create_data_only_subscriber`](super::TransportManager::create_data_only_subscriber),
///   which opens the data service `.open()` (never `open_or_create`) - a MISS
///   creates NOTHING (no phantom service), and the probe drops its subscriber
///   immediately (the real egress tap is attached later by the drive loop).
/// - **Loop-safe.** A topic this gateway INGRESSES (its local SHM service is the
///   gateway's OWN re-injection) is NEVER probe-served - serving it back out is
///   the echo loop the design refuses. Excluded with a loud refusal
///   ([`ProbeVerdict::LoopRefused`]), as is the reserved control-plane namespace.
/// - **Bounded state under a hostile flood.** A MISS keeps NO per-name state —
///   just one [`Self::misses`] tally + a single warn-once-per-regime latch
///   ([`Self::flood_warned`], re-armed by a HIT), so a flood of distinct missing
///   names cannot grow unbounded memory or flood the log (the `DrainWarnLatch`
///   discipline).
///
/// Both demand paths - the queryable ([`demand_grant_decision`]) AND the
/// liveliness watch ([`apply_live_put_demand`]) - funnel their unregistered case
/// through [`Self::try_serve`], so a probe-hit via either path converges to the
/// SAME registered + announced + grantable state (`try_serve` is idempotent, so
/// double-hits are safe). Held by the gateway (via the `Arc` it stores for the
/// Principle-#3 accessors) and by the [`NetworkManager`] (via
/// [`NetworkManager::set_permissive_probe`], read by the two demand threads).
pub(crate) struct PermissiveShmProbe {
    /// Weak back-ref to the owning manager - the SHM node ([`TransportManager::create_data_only_subscriber`](super::TransportManager::create_data_only_subscriber)),
    /// the bridge gate + registry, the ingress registry, and the egress announce.
    /// WEAK (never `Arc`) to break the cycle: the manager owns the
    /// [`NetworkManager`], which owns this probe's `Arc`; a strong ref back would
    /// leak the manager (Drop never runs → the demand threads never stop). The
    /// demand-thread callers `upgrade()` per call - a `None` (manager mid-Drop)
    /// degrades to a debug no-op, never UB.
    manager: Weak<TransportManager>,
    /// Principle #3: cumulative probe HITS (a live local service registered +
    /// announced on demand).
    hits: AtomicU64,
    /// Principle #3: cumulative probe MISSES (a demand for a topic with no live
    /// local SHM service - refused, nothing created).
    misses: AtomicU64,
    /// Principle #3: cumulative LOOP refusals (a demand for a topic this gateway
    /// ingresses, or a reserved control-plane name - never probe-served).
    loop_refusals: AtomicU64,
    /// Warn-once-per-regime latch for the MISS log: the first miss of a regime
    /// `warn!`s, repeats `debug!` (so a hostile flood of missing names logs ONCE,
    /// not per demand); a HIT re-arms it. ONE flag for ALL names (not a per-name
    /// map) so state stays O(1) under a flood.
    flood_warned: AtomicBool,
    /// Warn-once-per-regime latch for the LOOP-refusal log (ingress topic /
    /// reserved name) - the DrainWarnLatch sibling of `flood_warned`. The counter
    /// bumps every time (Principle #3), but the WARN fires once per regime so a
    /// hostile flood of distinct reserved/loop names (or a flappy peer re-demanding
    /// an ingress topic, or the gateway's OWN ingress-token history-replay
    /// self-Put) logs ONCE, not per demand; a HIT re-arms it. ONE flag for both
    /// classes (O(1) state under a flood).
    loop_flood_warned: AtomicBool,
    /// Cumulative probe HITS whose network announce FAILED
    /// (registered + demand-grantable but not yet discoverable - the flag is
    /// RETAINED). Mirrors the gateway's `reg_announce_deferred` semantics: a pure
    /// cumulative tally (never decremented). Bumped when a hit's initial announce
    /// fails AND when a later demand's deferred-announce RE-ATTEMPT
    /// ([`Self::heal_deferred_announce`]) fails again. A `> 0` value is a
    /// transient-blip signal, not a permanent refusal - the topic still egresses on
    /// demand and heals (announces) on the next demand. Read via
    /// [`Self::announce_deferred_count`].
    announce_deferred: AtomicU64,
    /// Boot TOCTOU close: the STATIC declared-ingress set (canonical
    /// names) handed at probe construction from the [`GatewayPlan`](super::gateway::GatewayPlan)
    /// `ingress` list - known BEFORE any ingress SHM service or the dynamic ingress
    /// map exists. The ingress SHM service goes live at `create_ingress_publisher`
    /// EARLIER in boot than the dynamic map is populated (at the END of
    /// `register_ingress`), so a demand in that window would otherwise probe-serve
    /// the gateway's OWN ingress topic → a permanent echo loop. `try_serve`
    /// refuses a topic in EITHER this static set OR the dynamic map (the latter still
    /// covers ingress ADDED at runtime).
    declared_ingress: HashSet<String>,
}

/// The outcome of one [`PermissiveShmProbe::try_serve`] - an observable
/// classification of what the probe did (or why it did nothing). The demand paths
/// ignore it (they proceed to `enable_bridge` regardless - a served topic has
/// a flag to flip, an unserved one still refuses); the deterministic test seams
/// read it. Only [`Self::Served`]/[`Self::Missing`]/[`Self::LoopRefused`] move a
/// counter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ProbeVerdict {
    /// Egress posture is NOT `AllowAll` - the probe never runs under Strict
    /// (by design). No counter touched.
    NotPermissive,
    /// The topic was ALREADY registered (a race, or the enable path already owns
    /// it) - the probe is a no-op. No counter touched.
    AlreadyRegistered,
    /// The topic is an INGRESS topic or a reserved control-plane name - refused
    /// for loop safety ([`PermissiveShmProbe::loop_refusals`] bumped).
    LoopRefused,
    /// A live local SHM service was found - the topic was registered + announced
    /// ([`PermissiveShmProbe::hits`] bumped). Now demand-grantable. NOTE: an
    /// announce failure on a hit does NOT downgrade to [`Self::Missing`] - the flag
    /// is retained (grantable) so it stays `Served`, and the deferred announce is
    /// counted separately ([`PermissiveShmProbe::announce_deferred`]).
    Served,
    /// Nothing was served ([`PermissiveShmProbe::misses`] bumped), for one of two
    /// reasons: (1) the common case - NO live local SHM service (the open-only
    /// probe found nothing and created nothing); or (2) the rare register-poison
    /// arm - a live service WAS found but registering its bridge flag failed (a
    /// poisoned bridge mutex), so the topic is neither registered nor announced.
    /// Both are counted as a miss because nothing was made grantable.
    Missing,
    /// The owning manager could not be upgraded (mid-Drop) - a debug no-op. No
    /// counter touched.
    ManagerGone,
}

impl ProbeVerdict {
    /// A STABLE classification label for the deterministic test seam
    /// ([`crate::transport::gateway::GatewayRuntime::probe_verdict_for_test`]) - a
    /// crisp per-case oracle without exposing the `pub(crate)` enum across the
    /// integration-test boundary. Test-gated (its only caller is the seam).
    #[cfg(any(test, feature = "test-helpers"))]
    pub(crate) fn label(&self) -> &'static str {
        match self {
            ProbeVerdict::NotPermissive => "not_permissive",
            ProbeVerdict::AlreadyRegistered => "already_registered",
            ProbeVerdict::LoopRefused => "loop_refused",
            ProbeVerdict::Served => "served",
            ProbeVerdict::Missing => "missing",
            ProbeVerdict::ManagerGone => "manager_gone",
        }
    }
}

impl PermissiveShmProbe {
    /// Create a probe for `manager` (held WEAK - see the field doc) with the
    /// STATIC `declared_ingress` set (canonical names - the boot-plan
    /// ingress topics known before any ingress SHM service or dynamic-map entry
    /// exists; see the `declared_ingress` field doc).
    pub(crate) fn new(manager: Weak<TransportManager>, declared_ingress: HashSet<String>) -> Self {
        Self {
            manager,
            hits: AtomicU64::new(0),
            misses: AtomicU64::new(0),
            loop_refusals: AtomicU64::new(0),
            flood_warned: AtomicBool::new(false),
            loop_flood_warned: AtomicBool::new(false),
            announce_deferred: AtomicU64::new(0),
            declared_ingress,
        }
    }

    /// Record + LOG one LOOP refusal (an ingress topic or a reserved control-plane
    /// name). The `loop_refusals` counter bumps UNCONDITIONALLY (Principle #3); the
    /// WARN fires once per regime (`loop_flood_warned`, re-armed by a HIT) so a
    /// hostile flood - or the gateway's own ingress-token history-replay self-Put -
    /// logs ONCE, then rides `debug!`. `detail` names the hazard and appears in
    /// BOTH the warn and the debug line.
    fn record_loop_refusal(&self, canonical: &str, detail: &str) {
        self.loop_refusals.fetch_add(1, Ordering::Relaxed);
        if self.loop_flood_warned.swap(true, Ordering::Relaxed) {
            tracing::debug!(
                topic = %canonical,
                detail = %detail,
                "permissive SHM probe REFUSED (repeat; see the first warning; \
                 loop_refusal_count keeps counting)"
            );
        } else {
            tracing::warn!(
                topic = %canonical,
                detail = %detail,
                "permissive SHM probe REFUSED: this gateway must never serve \
                 it to the network (repeats log at debug; loop_refusal_count keeps counting)"
            );
        }
    }

    /// Re-attempt the deferred announce for an ALREADY-REGISTERED
    /// probe-served `canonical` topic whose earlier announce FAILED
    /// (registered-but-unannounced). The `AlreadyRegistered` heal path a later
    /// demand reaches (`manager` upgraded, `canonical` known-registered). Behaviour:
    ///
    /// - Already announced ⇒ NO-OP (the normal idempotent re-demand - no deferred
    ///   state to heal).
    /// - Registered but NOT announced ⇒ re-attempt [`TransportManager::announce_egress_topic`]
    ///   (itself idempotent): success emits the loud recovery `info!` (the deferred
    ///   state clears - the topic is now discoverable); a repeat failure bumps
    ///   [`Self::announce_deferred`] and rides `debug!` (NO warn flood - the initial
    ///   serve already warned once about the retained-but-unannounced state, and the
    ///   flag is RETAINED / grantable throughout).
    ///
    /// A network-less manager (unreachable for a real gateway) is a silent no-op.
    fn heal_deferred_announce(&self, manager: &TransportManager, canonical: &str) {
        let Some(network) = manager.network() else {
            return;
        };
        if network.is_announced(canonical) {
            // Already announced - no deferred state, nothing to heal.
            return;
        }
        // Registered but NOT announced: an earlier hit's announce failed (deferred).
        match manager.announce_egress_topic(canonical) {
            Ok(()) => {
                tracing::info!(
                    topic = %canonical,
                    "permissive SHM probe: deferred announce HEALED; the network announce \
                     that failed on an earlier probe hit succeeded on this demand's re-attempt; \
                     remote discovery now lists this topic (the flag was grantable throughout)"
                );
            }
            Err(e) => {
                self.announce_deferred.fetch_add(1, Ordering::Relaxed);
                tracing::debug!(
                    topic = %canonical,
                    error = %e,
                    "permissive SHM probe: deferred announce re-attempt FAILED again \
                     (registered + demand-grantable; the flag is RETAINED and re-attempts on the \
                     next demand; see the first serve warning; announce_deferred keeps counting)"
                );
            }
        }
    }

    /// The probe body both demand paths funnel an unregistered-topic
    /// demand through. See the type doc for the full contract; the gates run in
    /// this order (cheapest / most-refusing first):
    ///
    /// 1. `upgrade()` the manager (→ [`ProbeVerdict::ManagerGone`] if mid-Drop).
    /// 2. Posture: `AllowAll` ONLY (→ [`ProbeVerdict::NotPermissive`] under Strict
    ///    - no probe, no counter; the "Strict never probes" decision).
    /// 3. Already registered? (→ [`ProbeVerdict::AlreadyRegistered`] - the enable
    ///    path owns it; makes double-demand idempotent). This arm is ALSO
    ///    the deferred-announce HEAL path - if the topic is registered but NOT yet
    ///    announced (an earlier hit's announce failed), it re-attempts the announce
    ///    idempotently ([`Self::heal_deferred_announce`]).
    /// 4. Reserved control-plane name OR ingress topic (STATIC declared set OR the
    ///    dynamic map)? (→ [`ProbeVerdict::LoopRefused`] - never serve
    ///    framework plumbing / an echo loop).
    /// 5. SHM open-only probe → [`ProbeVerdict::Served`] (register + announce) or
    ///    [`ProbeVerdict::Missing`] (refused, nothing created).
    ///
    /// Remote mirrors or unreadable source identity are refused before registration.
    ///
    /// Idempotent: a second call for an already-served topic returns
    /// `AlreadyRegistered` (step 3) - one registration, one announce (and, if the
    /// first announce failed, the heal happens here on the retry).
    pub(crate) fn try_serve(&self, topic: &str) -> ProbeVerdict {
        let Some(manager) = self.manager.upgrade() else {
            tracing::debug!(
                topic = %topic,
                "permissive SHM probe skipped: owning manager is gone (mid-Drop)"
            );
            return ProbeVerdict::ManagerGone;
        };
        let canonical = canonical_topic(topic).into_owned();

        // 2. Posture gate: AllowAll ONLY. Under a Strict (allow-list / deny-all)
        //    posture the probe NEVER runs - an explicit `network:` block is a
        //    tightening, so unknown topics stay refused (by design). A
        //    poisoned gate reads conservatively (do not probe).
        if !matches!(manager.bridge_manager().egress_is_allow_all(), Ok(true)) {
            return ProbeVerdict::NotPermissive;
        }

        // 2b. Loop safety for this gateway's OWN ingress topic (declared at boot
        //     or registered dynamically): check BEFORE the general foreign-mirror
        //     check so this gateway names the echo-loop hazard specifically.
        //
        //     Boot TOCTOU close: check the STATIC declared-ingress set
        //     (known at probe construction) FIRST, then the DYNAMIC ingress map.
        //     The dynamic map is populated only at the END of `register_ingress`,
        //     but the ingress SHM service goes live EARLIER at
        //     `create_ingress_publisher` - so a demand landing in that boot window
        //     would find a live service the dynamic check has not yet recorded and
        //     probe-serve the gateway's OWN ingress topic (a permanent echo loop).
        //     The static set closes that window structurally; the dynamic check
        //     stays to cover ingress ADDED at runtime.
        if self.declared_ingress.contains(&canonical)
            || manager
                .network()
                .map(|n| n.is_ingress_registered(&canonical))
                .unwrap_or(false)
        {
            // Its local SHM service is this gateway's OWN re-injection - serving it
            // back out would echo-loop.
            self.record_loop_refusal(&canonical, "network INGRESS topic (echo-loop)");
            return ProbeVerdict::LoopRefused;
        }

        // Runs inside the demand's session callback: never waits for a mirror
        // marker being torn down. Refuses any foreign network mirror (including
        // another process's run-gateway ingress) or unreadable marker.
        if !matches!(
            manager.is_network_mirror(&canonical, super::TeardownWait::Never),
            Ok(false)
        ) {
            self.record_loop_refusal(&canonical, "network mirror belongs to its source robot");
            return ProbeVerdict::LoopRefused;
        }

        // 3. Already registered (boot-plan, control channel, or an earlier
        //    probe) → the normal enable path owns it. No-op for the register - makes
        //    an idempotent double-demand register ONCE. This arm IS the
        //    deferred-announce HEAL path. An earlier probe hit whose announce FAILED
        //    left the topic registered (grantable) but UNannounced; the warn there
        //    promised it heals on the next demand - this is that demand, so
        //    re-attempt the announce idempotently. A topic already announced is a
        //    no-op (the normal re-demand); nothing else re-announces a probe-served
        //    topic, so without this the deferred state would be permanent.
        if manager
            .bridge_manager()
            .is_registered(&canonical)
            .unwrap_or(false)
        {
            self.heal_deferred_announce(&manager, &canonical);
            return ProbeVerdict::AlreadyRegistered;
        }

        // 4a. Reserved control-plane namespace: the `/__cerulion/*` services ARE
        //     live in local SHM (e.g. the runtime-registration control service),
        //     so an unguarded probe would find + serve one - leaking the control
        //     plane onto the network. Refuse it as a loop-class hazard (the same
        //     predicate `register_runtime_topic` / `register_dynamic_egress_topic`
        //     use - ONE source of truth).
        if is_reserved_topic(&canonical) {
            self.record_loop_refusal(&canonical, "reserved control-plane namespace");
            return ProbeVerdict::LoopRefused;
        }

        // 5. Probe local SHM open-only (`.open()`, never creates - TOCTOU-safe).
        //    A live service ⇒ HIT; any error ⇒ MISS (absent, or the rare
        //    slot-exhaustion false-miss - conservative: refuse now, heal on the
        //    next demand once a slot frees). The probe subscriber is DROPPED
        //    immediately (existence check only; the drive loop attaches the real
        //    egress tap).
        match manager.create_remote_data_only_subscriber(&canonical) {
            Ok(_probe_sub) => {
                drop(_probe_sub);
                // Register + announce = register_runtime_topic semantics (the
                // approved announce-on-first-serve). Both idempotent. The bridge
                // map is ADD-ONLY, so the register COMMITS the grantable state
                // before the (reachably-fallible) announce.
                if let Err(e) = manager.bridge_manager().register_topic(&canonical) {
                    // A poisoned bridge mutex - the topic is neither registered nor
                    // announced. Count as a miss (nothing served) and move on.
                    self.misses.fetch_add(1, Ordering::Relaxed);
                    tracing::warn!(
                        topic = %canonical,
                        error = %e,
                        "permissive SHM probe: live service found but registration FAILED \
                         (bridge manager poisoned): not served"
                    );
                    return ProbeVerdict::Missing;
                }
                if let Err(e) = manager.announce_egress_topic(&canonical) {
                    // The flag is COMMITTED (grantable), only DISCOVERY is
                    // degraded - the register_runtime_topic precedent: warn, RETAIN
                    // the flag (never roll back). Count the deferred announce
                    // (Principle #3) and warn ONCE (the loud first signal). It heals
                    // on the NEXT demand: that demand hits the AlreadyRegistered arm
                    // (step 3), which re-attempts the announce idempotently
                    // (`heal_deferred_announce`) - the ONLY path that re-announces a
                    // probe-served topic. Still a HIT (the topic IS served /
                    // grantable).
                    self.announce_deferred.fetch_add(1, Ordering::Relaxed);
                    tracing::warn!(
                        topic = %canonical,
                        error = %e,
                        "permissive SHM probe HIT registered + demand-grantable but its \
                         network announce FAILED: remote discovery will not list it yet (a demand \
                         token still grants egress; the flag is RETAINED). Heals on the next demand: \
                         its AlreadyRegistered arm re-attempts the announce idempotently"
                    );
                }
                self.hits.fetch_add(1, Ordering::Relaxed);
                // A genuine serve ends any refusal regime - re-arm BOTH latches.
                self.flood_warned.store(false, Ordering::Relaxed);
                self.loop_flood_warned.store(false, Ordering::Relaxed);
                tracing::info!(
                    topic = %canonical,
                    "permissive SHM probe HIT: live local service registered + announced \
                     on demand (announce-on-first-serve)"
                );
                ProbeVerdict::Served
            }
            Err(_e) => {
                self.misses.fetch_add(1, Ordering::Relaxed);
                // Warn ONCE per miss regime (a hostile flood of distinct missing
                // names logs once, not per demand); repeats ride debug. Re-armed by
                // a HIT above.
                if !self.flood_warned.swap(true, Ordering::Relaxed) {
                    tracing::warn!(
                        topic = %canonical,
                        "permissive SHM probe MISS: remote demand for a topic with no \
                         live local SHM service; refused (nothing created). Repeats log at debug; \
                         miss_count keeps counting"
                    );
                } else {
                    tracing::debug!(
                        topic = %canonical,
                        "permissive SHM probe MISS (repeat; see the first warning)"
                    );
                }
                ProbeVerdict::Missing
            }
        }
    }

    /// Principle #3: cumulative probe HITS (live services registered + announced).
    pub(crate) fn hit_count(&self) -> u64 {
        self.hits.load(Ordering::Relaxed)
    }

    /// Principle #3: cumulative probe MISSES (demands for absent local services).
    pub(crate) fn miss_count(&self) -> u64 {
        self.misses.load(Ordering::Relaxed)
    }

    /// Principle #3: cumulative LOOP refusals (ingress topic / reserved name).
    pub(crate) fn loop_refusal_count(&self) -> u64 {
        self.loop_refusals.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): cumulative probe HITS whose network announce
    /// FAILED (registered + demand-grantable but not yet discoverable - the flag is
    /// RETAINED). A pure cumulative tally (never decremented): a `> 0` value is a
    /// transient-blip signal, not a permanent refusal - the topic still egresses on
    /// demand and its announce re-attempts (heals) on the next demand's
    /// `AlreadyRegistered` arm.
    pub(crate) fn announce_deferred_count(&self) -> u64 {
        self.announce_deferred.load(Ordering::Relaxed)
    }
}

/// The gateway's SINGLE query-surface CALLBACK - verb dispatch. Runs on
/// the zenoh query thread for every GET landing on `cerulion_q/{robot}/**`. Parses
/// the verb ([`cerulion_q::parse_query_verb`]) and routes it: `demand{topic}` to
/// the demand path (behavior preserved), `catalog` to the catalog
/// path, `schema/{pkg}/{Type}` to the schema-serving path,
/// `runs` to the live-run path, and `fires/{run_id}/{after}` to the hosted
/// run's fire tap. An unrecognized/malformed key is a
/// `debug!` no-op (a future verb from a newer peer must not error).
///
/// The `authorizer` gate covers the WHOLE query surface - `demand`
/// (frame-serving), `catalog`, `schema` (the discovery plane), `runs` AND
/// `fires` all consult it before serving, so an unauthorized party can neither
/// pull frames nor ENUMERATE the robot's topic catalog / schemas / running graphs
/// / node fires.
/// The default [`AllowAllAuthorizer`]
/// admits everything (deny-nothing plumbing, byte-identical); an account-grant authorizer
/// installs the `is_allowed(account)` predicate once and the entire surface is gated.
#[allow(clippy::too_many_arguments)]
fn handle_query(
    query: &zenoh::query::Query,
    bridge_mgr: &TopicBridgeManager,
    get_state: &GetDemandState,
    suppress: &AtomicBool,
    robot: &str,
    probe: Option<&PermissiveShmProbe>,
    self_ingress: &Mutex<HashSet<String>>,
    authorizer: &dyn DemandAuthorizer,
    catalog: &CatalogSource,
    schema: &SchemaSource,
    runs: &RunSource,
) {
    match cerulion_q::parse_query_verb(query.key_expr().as_str()) {
        Some(QueryVerb::Demand { topic }) => handle_demand_verb(
            query,
            bridge_mgr,
            get_state,
            suppress,
            robot,
            probe,
            self_ingress,
            authorizer,
            &topic,
        ),
        Some(QueryVerb::Catalog) => {
            handle_catalog_verb(query, bridge_mgr, robot, catalog, authorizer)
        }
        Some(QueryVerb::Schema { requested }) => {
            handle_schema_verb(query, robot, schema, &requested, authorizer, catalog)
        }
        Some(QueryVerb::Runs) => handle_runs_verb(query, robot, runs, authorizer),
        Some(QueryVerb::Fires { run_id, after }) => {
            handle_fires_verb(query, robot, runs, authorizer, run_id, after)
        }
        None => {
            tracing::debug!(
                key = %query.key_expr().as_str(),
                "query surface: unrecognized or malformed key; ignored"
            );
        }
    }
}

/// The `demand` verb - enable + ack. Recovers the canonical topic from
/// the parsed key, enables its egress bridge (the allow-list gate INSIDE
/// `enable_bridge` still enforces posture - the queryable can never widen egress
/// past the declared list), records the grant (keepalive stamp) on success, and
/// replies the synchronous ack.
///
/// The non-suppress decision runs the permissive SHM probe FIRST (see
/// [`demand_grant_decision`]) so a demand for an unregistered-but-live topic is
/// served + granted, not refused.
///
/// When `suppress` is set (the `suppress_live_demand` test seam - see its field
/// doc), this is a NON-flipping demand path exactly like the suppressed liveliness
/// subscriber: it replies REFUSED without ever calling `enable_bridge`, stamping a
/// keepalive, OR probing, so a test can make the reconciler the sole flag-flipper.
#[allow(clippy::too_many_arguments)]
fn handle_demand_verb(
    query: &zenoh::query::Query,
    bridge_mgr: &TopicBridgeManager,
    get_state: &GetDemandState,
    suppress: &AtomicBool,
    robot: &str,
    probe: Option<&PermissiveShmProbe>,
    self_ingress: &Mutex<HashSet<String>>,
    authorizer: &dyn DemandAuthorizer,
    canonical: &str,
) {
    let payload = query.payload().map(|p| p.to_bytes());
    let ack: &[u8] = if suppress.load(Ordering::Relaxed) {
        // Suppress arm (test seam): a NON-flipping demand path - reply REFUSED
        // without `enable_bridge`, a keepalive stamp, OR the probe. It touches no
        // shared state, so it stays OUTSIDE the `last_get` lock.
        tracing::debug!(
            topic = %canonical,
            "demand GET received but queryable enable suppressed (test seam)"
        );
        get_state.record_refusal();
        ACK_REFUSED
    } else if let Some(refusal) = get_state.wire_header_gate(canonical, payload.as_deref()) {
        refusal
    } else {
        demand_grant_decision(
            bridge_mgr,
            get_state,
            probe,
            self_ingress,
            authorizer,
            canonical,
        )
    };
    // Reply on the CONCRETE key (our real identity + the recovered topic) - it
    // intersects both the wildcard and the explicit GET selector, so zenoh
    // accepts it either way, and the demander can attribute the replier.
    let reply_key = cerulion_q::demand_reply_key(robot, canonical);
    if let Err(e) = query.reply(reply_key.as_str(), ack.to_vec()).wait() {
        tracing::debug!(topic = %canonical, error = %e, "demand queryable: reply failed");
    }
}

/// The `catalog` verb - reply with the robot's full topic catalog
/// (every registered/announced topic + its schema hash the gateway holds). Reads
/// the live bridge manager + the shared [`CatalogSource`] (runtime hashes +
/// boot-topic provenance) and replies the versioned JSON payload on the concrete
/// `cerulion_q/{robot}/catalog` key. A reply failure is a `debug!` no-op - the
/// demander falls back to the announce listing.
///
/// Gated by the demand [`DemandAuthorizer`] BEFORE building the
/// catalog (see [`catalog_serve_decision`]) - an unauthorized party gets an
/// EXPLICIT refusal reply (empty entries + `error`), never the enumeration.
fn handle_catalog_verb(
    query: &zenoh::query::Query,
    bridge_mgr: &TopicBridgeManager,
    robot: &str,
    catalog: &CatalogSource,
    authorizer: &dyn DemandAuthorizer,
) {
    let reply = catalog_serve_decision(bridge_mgr, catalog, authorizer, robot);
    let entries = reply.entries.len();
    let refused = reply.error.is_some();
    let bytes = cerulion_q::encode_catalog_reply(&reply);
    let reply_key = cerulion_q::catalog_selector(robot);
    match query.reply(reply_key.as_str(), bytes).wait() {
        Ok(()) => {
            tracing::debug!(robot = %robot, entries, refused, "catalog reply served")
        }
        Err(e) => {
            tracing::debug!(robot = %robot, error = %e, "catalog queryable: reply failed")
        }
    }
}

/// Log a LAN `request` the authorization gate refused. With the
/// authorizer's refusal latches (the live [`LanAccessAuthorizer`] keeps
/// them; a paired machine refuses every LAN request) the first refusal of a
/// regime is a loud warn, repeats are counted at debug, and each decade of
/// the running total re-announces loudly. Without latches every refusal is
/// loud. `resource` is the topic or verb resource the request named.
fn log_lan_refusal(
    authorizer: &dyn DemandAuthorizer,
    request: &'static str,
    resource: &str,
    reason: &str,
) -> RegimeDecision {
    let decision = authorizer
        .lan_refusal_latches()
        .map_or(RegimeDecision::Loud, |latches| {
            latches.on_refusal(request, resource)
        });
    match decision {
        RegimeDecision::Loud => tracing::warn!(
            request,
            resource = %resource,
            plane = "zenoh-lan",
            reason = %reason,
            "LAN request REFUSED by the demand-authorization gate: the demanding party is \
             not authorized for this machine (account/pairing grant); serving nothing. \
             Repeated refusals are counted, not logged, until the refused resource is authorized"
        ),
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            request,
            resource = %resource,
            plane = "zenoh-lan",
            reason = %reason,
            total_failures = total,
            suppressed,
            "LAN requests are still refused by the demand-authorization gate"
        ),
        RegimeDecision::Suppressed { suppressed } => tracing::debug!(
            request,
            resource = %resource,
            reason = %reason,
            suppressed,
            "LAN request refused by the demand-authorization gate (repeat)"
        ),
    }
    decision
}

/// Record a LAN `request` for `resource` the gate authorized: closes an
/// open refusal regime of that kind when its latest refusal named the same
/// resource, logging one recovery line when it counted repeats. An
/// authorization for another resource leaves that regime open.
fn note_lan_authorized(authorizer: &dyn DemandAuthorizer, request: &'static str, resource: &str) {
    if let Some(suppressed) = authorizer
        .lan_refusal_latches()
        .and_then(|latches| latches.on_authorized(request, resource))
    {
        tracing::info!(
            request,
            resource = %resource,
            suppressed,
            "LAN requests are authorized again after refused requests"
        );
    }
}

/// The catalog-serve DECISION - the demand-authorization gate FIRST
/// (the access boundary), then the catalog build. An unauthorized
/// catalog GET serves NOTHING: a LOUD `warn!` plus an explicit
/// [`cerulion_q::CatalogReply::refused`] (empty entries + `error`), so a denied desk
/// cannot enumerate the robot's topics and gets an explicit refusal (never a silent
/// empty catalog). The LAN plane
/// carries no authenticated identity yet, so the subject is `Lan { locator: None }`
/// (no account yet). The DEFAULT authorizer admits everything (deny-nothing -
/// byte-identical to an un-gated plane); an account-grant authorizer swaps in
/// `is_allowed(account)`. Extracted so the
/// sync test seam runs the EXACT decision the real callback runs, minus the reply.
fn catalog_serve_decision(
    bridge_mgr: &TopicBridgeManager,
    catalog: &CatalogSource,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
) -> cerulion_q::CatalogReply {
    if let DemandDecision::Deny { reason } = authorizer.authorize_demand(
        &DemandSubject::Lan { locator: None },
        CATALOG_QUERY_RESOURCE,
    ) {
        log_lan_refusal(authorizer, "catalog GET", CATALOG_QUERY_RESOURCE, &reason);
        return cerulion_q::CatalogReply::refused(robot, reason);
    }
    note_lan_authorized(authorizer, "catalog GET", CATALOG_QUERY_RESOURCE);
    let mut reply = build_catalog_reply_from_bridge(bridge_mgr, catalog, robot);
    if let Some(probe) = &catalog.producer_probe {
        let Some(manager) = probe.upgrade() else {
            return cerulion_q::CatalogReply::refused(robot, "producer policy is unavailable");
        };
        // A catalog GET runs on the session's callback: a listing never waits
        // for a policy marker being torn down.
        reply.entries.retain(|entry| {
            manager
                .remote_topic_allowed(&entry.topic, super::TeardownWait::Never)
                .unwrap_or(false)
        });
    }
    reply
}

/// The `schema` verb - reply with the `.msg`/YAML TEXT of the
/// requested type plus its full nested-custom closure. `requested` is the
/// qualified `pkg/Type` OR a package-less bare `Name`,
/// keyed directly into the pre-built [`SchemaSource`] (handed to the gateway in
/// its plan). Computes the transitive closure ([`cerulion_q::collect_schema_closure`])
/// and replies the versioned JSON on the concrete `cerulion_q/{robot}/schema/{requested}`
/// key. An unknown type replies an EXPLICIT structured NOT-FOUND (never silence,
/// never empty-200); a reply-send failure is a `debug!` no-op (the desk falls
/// back to hash-only).
///
/// Gated by the demand [`DemandAuthorizer`] BEFORE resolving the
/// closure (see [`schema_serve_decision`]) - an unauthorized party gets an EXPLICIT
/// refusal reply (empty `docs` + `error`), never the served `.msg`/YAML text.
fn handle_schema_verb(
    query: &zenoh::query::Query,
    robot: &str,
    schema: &SchemaSource,
    requested: &str,
    authorizer: &dyn DemandAuthorizer,
    catalog: &CatalogSource,
) {
    let reply = schema_serve_decision(schema, authorizer, robot, requested, Some(catalog));
    let served = reply.docs.len();
    let bytes = cerulion_q::encode_schema_reply(&reply);
    let reply_key = cerulion_q::schema_selector(robot, requested);
    match query.reply(reply_key.as_str(), bytes).wait() {
        Ok(()) => tracing::debug!(
            robot = %robot, requested = %requested, docs = served,
            "schema reply served"
        ),
        Err(e) => tracing::debug!(
            robot = %robot, requested = %requested, error = %e,
            "schema queryable: reply failed"
        ),
    }
}

/// The schema-serve DECISION - the demand-authorization gate FIRST
/// (the same access boundary the `demand`/`catalog` verbs consult), then the
/// closure resolution. An unauthorized schema GET serves NO `docs`: a LOUD `warn!`
/// plus an explicit [`cerulion_q::SchemaReply::refused`] (`error` set), so a denied
/// desk cannot pull the robot's `.msg`/YAML text and gets an explicit refusal.
/// Subject `Lan { locator: None }` (no account yet); the `requested` type
/// name is the resource. The DEFAULT authorizer admits everything (deny-nothing —
/// byte-identical); an account-grant authorizer swaps in `is_allowed(account)`.
/// Extracted so the sync test seam runs the EXACT decision the real callback runs,
/// minus the reply.
fn schema_serve_decision(
    schema: &SchemaSource,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
    requested: &str,
    catalog: Option<&CatalogSource>,
) -> cerulion_q::SchemaReply {
    if let DemandDecision::Deny { reason } =
        authorizer.authorize_demand(&DemandSubject::Lan { locator: None }, requested)
    {
        log_lan_refusal(authorizer, "schema GET", requested, &reason);
        return cerulion_q::SchemaReply::refused(robot, requested, reason);
    }
    let producer_scope = match catalog.and_then(|catalog| catalog.producer_probe.as_ref()) {
        Some(probe) => match probe.upgrade() {
            Some(manager) => Some(manager),
            None => {
                return cerulion_q::SchemaReply::refused(
                    robot,
                    requested,
                    "producer policy is unavailable",
                );
            }
        },
        None => None,
    };
    note_lan_authorized(authorizer, "schema GET", requested);
    // Held for the WHOLE decision: `replace` swaps `docs` under this lock,
    // so a schema GET never mixes the old and new maps mid-closure.
    let _snapshot_guard = schema
        .snapshot_lock
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    // The docs map is merge-mutable now (the netd backfill seam) —
    // lock it for the closure walk (a control-plane GET, never the data plane).
    let docs = schema
        .docs
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some((catalog, manager)) = catalog.zip(producer_scope.as_ref()) {
        let mut bindings: Vec<_> = catalog
            .topic_schemas
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .iter()
            .map(|(topic, root)| (topic.clone(), root.clone()))
            .collect();
        let hashes = catalog
            .hashes
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let names = catalog
            .hash_names
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        bindings.extend(
            hashes.iter().filter_map(|(topic, hash)| {
                names.get(hash).map(|root| (topic.clone(), root.clone()))
            }),
        );
        bindings.sort();
        bindings.dedup();
        // A schema GET runs on the session's callback: never waits for a
        // policy marker being torn down.
        let visible = bindings.iter().any(|(topic, root)| {
            manager
                .remote_topic_allowed(topic, super::TeardownWait::Never)
                .unwrap_or(false)
                && (root == requested
                    || cerulion_q::collect_schema_closure(root, &docs).is_some_and(|closure| {
                        closure.iter().any(|doc| doc.qualified == requested)
                    }))
        });
        if !visible {
            let reason = "no remotely visible producing topic declares this schema";
            log_lan_refusal(authorizer, "schema GET", requested, reason);
            return cerulion_q::SchemaReply::refused(robot, requested, reason);
        }
    }
    match cerulion_q::collect_schema_closure(requested, &docs) {
        Some(docs) => cerulion_q::SchemaReply::found(robot, requested, docs),
        None => cerulion_q::SchemaReply::not_found(
            robot,
            requested,
            format!(
                "robot '{robot}' does not have schema '{requested}' (not a workspace .msg / \
                 YAML type it serves); it may be a built-in type your desk already has, or a \
                 type this robot does not produce"
            ),
        ),
    }
}

/// The `runs` verb: reply with the runs LIVE on this machine right
/// now, each carrying its effective `graph.yaml` + `run.json` VERBATIM. Replies
/// the versioned JSON payload on the concrete `cerulion_q/{robot}/runs` key. A
/// reply failure is a `debug!` no-op (the desk reports "no answer", which its
/// decode side already renders as "could not establish", never "no runs").
///
/// Gated by the demand [`DemandAuthorizer`] BEFORE any gather (see
/// [`runs_serve_decision`]) - an unauthorized party gets an EXPLICIT refusal
/// reply, never the machine's run set.
fn handle_runs_verb(
    query: &zenoh::query::Query,
    robot: &str,
    runs: &RunSource,
    authorizer: &dyn DemandAuthorizer,
) {
    let reply = runs_serve_decision(runs, authorizer, robot);
    let served = reply.runs.len();
    let refused = reply.error.is_some();
    let settled = reply.completeness.is_settled();
    let bytes = cerulion_q::encode_runs_reply(&reply);
    let reply_key = cerulion_q::runs_selector(robot);
    match query.reply(reply_key.as_str(), bytes).wait() {
        Ok(()) => tracing::debug!(
            robot = %robot, runs = served, refused, settled,
            "runs reply served"
        ),
        Err(e) => tracing::debug!(
            robot = %robot, error = %e,
            "runs queryable: reply failed"
        ),
    }
}

/// The runs-serve DECISION: the demand-authorization gate FIRST
/// (the same access boundary `demand`/`catalog`/`schema` consult), then the
/// serve-time gather + run-directory read, then the runs this host serves from
/// memory ([`RunSource::hosted`]). Extracted so the sync test seam runs the
/// EXACT decision the real callback runs, minus the reply.
///
/// # Three answers, and none of them is a confident empty
///
/// 1. **Refused** - [`cerulion_q::RunsReply::refused`]: no runs, an `error`
///    reason, and a NON-settled verdict, so a denied desk cannot read the empty
///    list as "this robot is running nothing". The hosted slot is never read.
/// 2. **Gather failed** - only the hosted runs +
///    [`cerulion_q::RunsCompleteness::not_established`] and NO `error`. A failed
///    gather is not a refusal (the `error` field means exactly "the robot refused
///    you"), so it is reported as the non-claim it is: the desk renders "could not
///    establish the running graph". A LOUD `warn!` carries the cause, because a
///    gateway that cannot reach its own machine's registry is a real fault. The
///    hosted runs are still served: they come from this process's memory, not
///    from the registry that failed.
/// 3. **Gathered** - whatever the registry established plus the hosted runs,
///    with a settled verdict or a non-claim without machine-wide writer counts. A
///    windowed LISTEN that expired with live writers unheard produces the SAME
///    empty list a genuinely idle machine produces, and only the verdict tells
///    them apart. Unknown writers may be private, so their counts stay local.
///
/// Runs whose directory could not be read are SKIPPED with a named reason (see
/// [`run_artifacts::collect_run_entries`]) rather than served as entries carrying
/// empty documents - and each skip is logged, because a run present in the
/// registry and absent from the answer is otherwise an unexplained hole. A hosted
/// entry that fails the served-entry checks is named the same way (see
/// [`HostedRuns::host`]), and either kind of withheld run demotes a settled
/// verdict, because the list is then a strict subset.
fn runs_serve_decision(
    runs: &RunSource,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
) -> cerulion_q::RunsReply {
    if let DemandDecision::Deny { reason } =
        authorizer.authorize_demand(&DemandSubject::Lan { locator: None }, RUNS_QUERY_RESOURCE)
    {
        log_lan_refusal(authorizer, "runs GET", RUNS_QUERY_RESOURCE, &reason);
        return cerulion_q::RunsReply::refused(robot, reason);
    }
    note_lan_authorized(authorizer, "runs GET", RUNS_QUERY_RESOURCE);
    let gathered = match run_registry::gather_runs_on_config(&runs.iox_config, runs.gather_window) {
        Ok(gather) => {
            let fold = run_artifacts::collect_remote_run_entries(&gather.records);
            for skip in &fold.skipped {
                tracing::warn!(
                    robot = %robot,
                    run_id = %cerulion_q::format_run_id(skip.run_id),
                    run_dir = %skip.run_dir,
                    reason = %skip.reason,
                    "runs GET: skipping a live run whose directory could not be read; \
                     an entry carrying an empty document would render desk-side as a graph \
                     with no nodes"
                );
            }
            // Unknown writers may be private. Preserve the non-claim without
            // disclosing machine-wide writer counts to the remote reader.
            let completeness: cerulion_q::RunsCompleteness = gather.completeness.into();
            let completeness = if completeness.is_settled() {
                completeness
            } else {
                cerulion_q::RunsCompleteness::not_established()
            };
            Some((fold, completeness))
        }
        Err(e) => {
            tracing::warn!(
                robot = %robot,
                error = %e,
                "runs GET: the run registry could not be gathered; answering \
                 'could not establish', never 'no runs'"
            );
            None
        }
    };
    assemble_runs_reply(robot, gathered, runs.hosted.served())
}

/// Build an authorized runs reply from the registry's answer (`None` when the
/// gather could not run) and what the host serves from memory, through the ONE
/// reply builder.
///
/// One run id carries one verdict, because a desk refuses the whole reply
/// otherwise. The builder's `run_id` dedup is the only dedup of entries, so a
/// hosted run that is also gathered is served once; on a tie the gathered entry,
/// supplied first, survives. A run that either side describes is served and is
/// not also named undescribable, and a run that both sides withhold is named
/// once, with the gathered reason.
fn assemble_runs_reply(
    robot: &str,
    gathered: Option<(run_artifacts::RunFold, cerulion_q::RunsCompleteness)>,
    hosted: HostedServe,
) -> cerulion_q::RunsReply {
    let (gathered_entries, gathered_withheld, completeness) = match gathered {
        Some((fold, completeness)) => (
            fold.entries,
            fold.skipped
                .iter()
                .map(run_artifacts::SkippedRun::to_wire)
                .collect(),
            completeness,
        ),
        None => (
            Vec::new(),
            Vec::new(),
            cerulion_q::RunsCompleteness::not_established(),
        ),
    };
    let entries: Vec<cerulion_q::RunEntry> = gathered_entries
        .into_iter()
        .chain(hosted.entries)
        .filter(run_artifacts::remote_visible)
        .collect();
    // hot-path-alloc-ok: cold, one set of run ids per remote runs GET on the
    // control plane.
    let mut named: BTreeSet<String> = entries.iter().map(|e| e.run_id.clone()).collect();
    let undescribable = gathered_withheld
        .into_iter()
        .chain(hosted.undescribable)
        .filter(|withheld| named.insert(withheld.run_id.clone()))
        .collect();
    cerulion_q::build_runs_reply(robot, entries, undescribable, completeness)
}

/// The `fires` verb: reply with the fires the hosted run `run_id` recorded
/// after the GET's cursor (see [`fires_serve_decision`]), on the concrete
/// [`cerulion_q::fires_selector`] key the GET asked on. A reply failure is a
/// `debug!` no-op: the desk sees no answer and asks again on its next poll.
///
/// A desk polls this verb (a few GETs a second while it shows the run), so a
/// served reply logs at `trace`.
fn handle_fires_verb(
    query: &zenoh::query::Query,
    robot: &str,
    runs: &RunSource,
    authorizer: &dyn DemandAuthorizer,
    run_id: u128,
    after: Option<u64>,
) {
    let reply = fires_serve_decision(&runs.hosted, authorizer, robot, run_id, after);
    let (outcome, rows) = match &reply.outcome {
        cerulion_q::FiresOutcome::Served { fires, .. } => ("served", fires.len()),
        cerulion_q::FiresOutcome::UnknownRun => ("unknown_run", 0),
        cerulion_q::FiresOutcome::NotServed => ("not_served", 0),
        cerulion_q::FiresOutcome::Refused { .. } => ("refused", 0),
    };
    let bytes = cerulion_q::encode_fires_reply(&reply);
    let reply_key = cerulion_q::fires_selector(robot, &reply.run_id, after);
    match query.reply(reply_key.as_str(), bytes).wait() {
        Ok(()) => tracing::trace!(
            robot = %robot, run_id = %reply.run_id, outcome, rows,
            "fires reply served"
        ),
        Err(e) => tracing::debug!(
            robot = %robot, run_id = %reply.run_id, error = %e,
            "fires queryable: reply failed"
        ),
    }
}

/// The fires-serve DECISION: the demand-authorization gate FIRST (the access
/// boundary every verb consults), then the hosted run's tap. Extracted so the
/// sync test seam runs the EXACT decision the real callback runs, minus the
/// reply.
///
/// - **Refused**: [`cerulion_q::FiresOutcome::Refused`] with the gate's
///   reason. The hosted slot is never read, so a refused GET neither learns
///   which runs are hosted nor arms any recording.
/// - **Unknown run**: no run is hosted under `run_id` (it ended, or the desk
///   holds a stale id).
/// - **Not served**: the run is hosted without a fire tap.
/// - **Served**: the rows after `after` (`None`: from now), and the tap's
///   lease extended from this GET. A tap records only while a desk keeps
///   asking.
fn fires_serve_decision(
    hosted: &HostedRuns,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
    run_id: u128,
    after: Option<u64>,
) -> cerulion_q::FiresReply {
    if let DemandDecision::Deny { reason } =
        authorizer.authorize_demand(&DemandSubject::Lan { locator: None }, FIRES_QUERY_RESOURCE)
    {
        log_lan_refusal(authorizer, "fires GET", FIRES_QUERY_RESOURCE, &reason);
        return cerulion_q::FiresReply::new(
            robot,
            run_id,
            cerulion_q::FiresOutcome::Refused { reason },
        );
    }
    note_lan_authorized(authorizer, "fires GET", FIRES_QUERY_RESOURCE);
    let cursor = after.map_or(Cursor::Now, Cursor::After);
    cerulion_q::FiresReply::new(robot, run_id, hosted.serve_fires(run_id, cursor))
}

/// The shared, thread-safe source the `catalog` verb reads to build a
/// [`cerulion_q::CatalogReply`]. The GATEWAY owns the writers - it drains the
/// runtime-registration control channel into `hashes`, and `boot_topics` is set
/// at boot (and by a host restart's `SchemaServingHandles::replace`) - while the query-surface callback (on the zenoh callback thread) reads
/// them + the live bridge manager to answer a catalog GET. Cheap to clone
/// (reference-counted handles only).
#[derive(Clone)]
pub struct CatalogSource {
    /// Canonical runtime-registered topic → the `schema_hash` the producing
    /// process advertised (shared with the gateway's reg-channel drain - the sole
    /// writer). A topic absent here (a boot-plan hashless announce) catalogs with
    /// `schema_hash: None`.
    pub hashes: Arc<Mutex<HashMap<String, u64>>>,
    /// Canonical boot-plan announce topics - provenance `Boot`; every other
    /// registered topic is provenance `Runtime`. A host restart's
    /// `SchemaServingHandles::replace` swaps it for the next run's set.
    pub boot_topics: Arc<Mutex<HashSet<String>>>,
    /// Canonical topic → its qualified schema NAME (`pkg/Type`),
    /// resolved by the CLI from the graph's node OUTPUTS and handed to the gateway
    /// in its plan. A topic absent here falls through to [`Self::hash_names`]
    /// (below); absent from both catalogs with `schema_name: None`. SEEDED at
    /// boot; a later registration's serving MERGES in through the
    /// gateway's `SchemaServingHandles` (the netd backfill seam), hence the
    /// `Mutex` - the same discipline as [`Self::hashes`] beside it.
    pub topic_schemas: Arc<Mutex<HashMap<String, String>>>,
    /// The hash→qualified-name REVERSE map - the CLI
    /// computes each served type's `schema_hash` (it holds the parsed IR
    /// for both `.msg` and YAML encodings) and hands the bindings to the gateway.
    /// A RUNTIME-registered topic (a `ros2 attach` raw route) arrives over the
    /// reg-channel carrying only a `(topic, schema_hash)` - NO name - so it is
    /// absent from [`Self::topic_schemas`]; the catalog builder names it by
    /// resolving ITS reg-channel hash through this map. A hash with no matching
    /// served doc stays `None` (never a guess). SEEDED at boot with the CLI-handed
    /// bindings (built-in corpus included); a later registration's
    /// serving MERGES in through the gateway's `SchemaServingHandles`.
    pub hash_names: Arc<Mutex<HashMap<u64, String>>>,
    /// The whole-operation mutex `merge`/`replace` hold (shared with the
    /// serving handles so the two can never interleave).
    pub snapshot_lock: Arc<Mutex<()>>,
    /// A WEAK handle to the gateway's [`TransportManager`], used to probe
    /// each catalogued topic's LIVE producer count
    /// ([`TransportManager::topic_publisher_count`](super::TransportManager::topic_publisher_count))
    /// at serve time - the per-row LIVENESS affordance the desk sidebar needs
    /// (`Some(0)` = a registered-but-dead route, the Go2 `/uslam/cloud_map`
    /// case, `Some(n)` = a live producer). WEAK to avoid a manager → NetworkManager →
    /// query-surface → `CatalogSource` → manager reference cycle (mirroring
    /// `PermissiveShmProbe`'s weak manager handle). `None` on a serve path with no
    /// transport handle (the test seams) - the catalog then serves `producer_count:
    /// None` (byte-identical to a wire without the field). The probe is a CHEAP no-wait
    /// `.open()` + dynamic-config read per topic, paid once per catalog GET (a
    /// control-plane op per sidebar refresh), never on the data plane.
    pub producer_probe: Option<Weak<TransportManager>>,
    /// The shared DATA-FLOW liveness table
    /// ([`TopicLivenessObserver::table`](super::liveness::TopicLivenessObserver::table))
    /// the running gateway's observer writes on its drive thread (a gateway
    /// rebuilt under this latched surface writes the same table) and this serve
    /// reads on the zenoh callback thread. Stamps each entry's
    /// [`CatalogEntry::liveness`](super::cerulion_q::CatalogEntry::liveness).
    ///
    /// This exists because [`Self::producer_probe`] answers the WRONG question
    /// for the desk affordance: it counts registered publisher ports, and a
    /// `ros2 attach` bridge registers one per discovered DDS topic at graph-build
    /// time whether or not the route ever carries a sample - so it reads
    /// `Some(1)` for a dead route and a streaming one alike. Frames must be
    /// OBSERVED, which requires a tap attached BEFORE the frame is published
    /// (a serve-time peek is provably empty on iceoryx2 - see the
    /// [`liveness`](super::liveness) module docs), hence a table fed by a
    /// long-lived observer rather than a probe called here.
    ///
    /// A plain (non-`Weak`) `Arc` is safe: the table holds only records, so it
    /// closes no cycle back to the manager. `None` on a serve path with no
    /// observer (the test seams) ⇒ every `liveness: None`, byte-identical to a
    /// wire without the field.
    pub liveness: Option<super::liveness::LivenessTable>,
    /// The clock the liveness AGES are computed against - the observer's
    /// own clock, so `last_frame_age_ms` is `robot_now - observed_at` with no
    /// cross-machine (or cross-clock) subtraction anywhere in the chain. Shares
    /// the gateway manager's clock handle. `None` ⇒ no liveness is stamped.
    pub liveness_clock: Option<Arc<dyn crate::clock::Clock>>,
}

/// The shared, thread-safe source the `schema` verb reads - the
/// pre-built map of served schema docs (qualified `pkg/Type` → [`SchemaDoc`]),
/// closure-complete over the robot's CUSTOM types (built-ins omitted - the desk
/// has them). The CLI builds it from the workspace and hands it to the gateway in
/// its plan; the callback thread reads it. SEEDED at boot; a later
/// registration's serving MERGES in through the gateway's
/// `SchemaServingHandles` (hence the `Mutex`). Cheap to clone (one `Arc`).
#[derive(Clone, Default)]
pub struct SchemaSource {
    /// Qualified `pkg/Type` → its served doc. Every doc's `deps` name OTHER keys
    /// in this map, so [`cerulion_q::collect_schema_closure`] never dangles
    /// (each merged serving is itself closure-complete, and the merge is
    /// key-additive - it removes nothing).
    pub docs: Arc<Mutex<std::collections::BTreeMap<String, SchemaDoc>>>,
    /// The whole-operation mutex `merge`/`replace` hold (shared with the
    /// catalog): held across the reply build so a schema GET never mixes
    /// a partially-replaced serving's old and new `docs`. `start_query_surface`
    /// re-wires it to the catalog's own lock.
    #[doc(hidden)]
    pub snapshot_lock: Arc<Mutex<()>>,
}

/// What the `runs` verb needs to answer: the gateway host's OWN
/// iceoryx2 namespace, plus the window a serve-time gather is allowed to spend.
///
/// # Why a config and not a pre-built answer
///
/// The run set is not pushed to the gateway and is not cached: it is GATHERED at
/// serve time, because that is what makes ABSENCE exact for free. A dead run has
/// no registry writer *and* `RunDescriptor::drop` removes its directory, so there
/// is no retraction protocol to get wrong, no staleness window to tune, and no
/// way for the gateway to keep serving a run that ended (the
/// defect that killed the `register_egress` piggyback, whose `release_egress`
/// LINGERS, is precisely a lingering-positive).
///
/// # Why the manager's config, never the global one
///
/// The registry is keyed by iceoryx2 NAMESPACE, so a gather threading the wrong
/// one answers a confident empty about a machine that is running something —
/// which is the one answer this verb must never give. Both
/// shipping shapes were measured: the netd-hosted shared gateway and the per-run gateway CHILD
/// both resolve the namespace the registry writer publishes on, and the arm that
/// discriminates a manager-config gather from a global-config one is a host on a
/// NON-global namespace - exactly the per-run-child-after-a-real-mismatch shape.
/// Threading [`TransportManager::iox_config`] is what makes this correct on both.
///
/// # Cost, stated
///
/// `gather_runs_on_config` builds a FRESH iceoryx2 reader node per call (its
/// documented contract), so a runs GET is not free - it is the same shape
/// `gather_mirror_provenance` pays, which was MEASURED at ~620 ms on an idle
/// desk, plus up to [`Self::gather_window`] when a live writer has to be heard
/// from. That is affordable only because the DAG is immutable for the life of a
/// `run_id` and the desk therefore fetches it ONCE per run, and it is why
/// this verb must never be folded into the ~2 s catalog poll. RESIDUAL, stated
/// rather than implied: the serve runs on the zenoh callback thread that also
/// serves `demand`, so a runs GET delays a concurrent demand GET by its own
/// duration.
///
/// Cheap to clone (two `Arc`s + a `Duration`), mirroring [`CatalogSource`].
#[derive(Clone)]
pub struct RunSource {
    /// The gateway host's own iceoryx2 namespace - the one its
    /// [`TransportManager`] was initialized with.
    pub iox_config: Arc<iceoryx2::config::Config>,
    /// The ceiling ONE serve-time gather may spend listening. A machine with no
    /// live run answers immediately regardless (the registry's zero-publisher
    /// fast path), so this is paid only when a writer is live and has not yet
    /// been heard from.
    pub gather_window: Duration,
    /// The runs this host serves from memory (an embedded runtime has no run
    /// registry record and no run directory). A gateway fills it with its
    /// [`NetworkManager::hosted_runs`], so the query surface serves what the
    /// host put there. Absence stays exact: a hosted run is listed only while
    /// its [`HostedRunGuard`](super::hosted_runs::HostedRunGuard) lives. The
    /// `fires` verb reads the same set: it serves only a hosted run's tap.
    pub hosted: HostedRuns,
}

/// Assemble a catalog reply from the LIVE gateway state - the bridge
/// manager's registered topics (the authoritative produced/announced set) joined
/// with the shared runtime hashes + boot-topic provenance. Pure sort/dedup +
/// version stamping is delegated to [`cerulion_q::build_catalog_reply`].
fn build_catalog_reply_from_bridge(
    bridge_mgr: &TopicBridgeManager,
    catalog: &CatalogSource,
    robot: &str,
) -> cerulion_q::CatalogReply {
    // Held for the WHOLE build: a `SchemaServingHandles::replace` in flight
    // must not interleave its new snapshot set with the old topic/hash maps.
    let _snapshot_guard = catalog
        .snapshot_lock
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    // The bridge registry is the one source of truth for the listed set: a
    // host restarting its gateway unregisters the prior run's topics
    // (`TopicBridgeManager::unregister_topics_except`), and a topic registered
    // later (a runtime registration, a probe serve) lists at once.
    let registered = bridge_mgr.registered_topics().unwrap_or_default();
    let hashes = catalog
        .hashes
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    // The name maps are merge-mutable now (the netd backfill seam) —
    // lock each ONCE for the whole sweep, exactly like `hashes` above.
    let topic_schemas = catalog
        .topic_schemas
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let hash_names = catalog
        .hash_names
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let boot_topics = catalog
        .boot_topics
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    // Upgrade the WEAK manager handle ONCE for the whole sweep (a live
    // gateway upgrade always succeeds - the manager owns this query surface). `None`
    // on a probe-less serve path (a test seam) ⇒ every `producer_count: None` (the
    // field-less wire).
    let producer_mgr = catalog.producer_probe.as_ref().and_then(Weak::upgrade);
    // Read the observer's clock ONCE for the whole sweep, so every entry
    // in one reply is aged against the same instant (two topics observed in the
    // same sweep must not disagree about "now").
    let liveness_now_ns = catalog.liveness_clock.as_ref().map(|c| c.now_ns());
    let entries = registered.into_iter().map(|(topic, _flag)| {
        let schema_hash = hashes.get(&topic).copied();
        // The topic's LIVE producer count - the desk's per-row liveness
        // affordance (`Some(0)` = a registered-but-dead route, `Some(n)` = live). A
        // cheap no-wait `.open()` + dynamic-config read. `None` when there is no manager
        // (a test seam) OR when the probe itself FAILS (a transient
        // iceoryx2 error, e.g. fd pressure): a failed probe reports UNKNOWN, never a
        // fabricated `Some(0)` that would dim a healthy topic (the user-visible
        // inverse bug). `topic_publisher_count_checked` owns that dead-vs-unknown split.
        let producer_count = producer_mgr
            .as_ref()
            .and_then(|mgr| mgr.topic_publisher_count_checked(&topic));
        // The qualified schema NAME the CLI resolved for this topic (so
        // the desk knows WHICH type to `schema`-fetch). Precedence: the explicit
        // CLI topic→name binding FIRST (a graph node OUTPUT), then
        // the hash→name reverse map for a RUNTIME-registered topic (a
        // `ros2 attach` raw route, absent from `topic_schemas`, whose reg-channel
        // hash names it). Absent from BOTH ⇒ `None` (never a guess).
        let schema_name = topic_schemas
            .get(&topic)
            .cloned()
            .or_else(|| schema_hash.and_then(|h| hash_names.get(&h).cloned()));
        let provenance = if boot_topics.contains(&topic) {
            CatalogProvenance::Boot
        } else {
            CatalogProvenance::Runtime
        };
        // The DATA-FLOW half. `None` whenever the robot genuinely
        // observed nothing (no observer wired, observation disabled, or a tap
        // that never attached) - a genuine UNKNOWN that the desk renders exactly
        // like an old robot's, NEVER as "dead".
        let liveness = match (&catalog.liveness, liveness_now_ns) {
            (Some(table), Some(now_ns)) => super::liveness::read_liveness(table, &topic, now_ns),
            _ => None,
        };
        CatalogEntry {
            egress_qos: None,
            topic,
            schema_hash,
            schema_name,
            provenance,
            producer_count,
            liveness,
        }
    });
    cerulion_q::build_catalog_reply(robot, entries)
}

/// The non-suppress demand-grant DECISION - the permissive SHM probe
/// (register-on-first-serve for a live unregistered AllowAll topic) followed by
/// the enable + ack. Extracted from [`handle_demand_verb`] so the sync
/// test seam ([`demand_grant_decision_for_test`]) exercises the EXACT queryable
/// decision (probe + enable + ack) the real zenoh callback runs, minus the reply.
/// Returns the ack bytes ([`ACK_ENABLED`] granted / [`ACK_REFUSED`]).
#[allow(clippy::too_many_arguments)]
fn demand_grant_decision(
    bridge_mgr: &TopicBridgeManager,
    get_state: &GetDemandState,
    probe: Option<&PermissiveShmProbe>,
    self_ingress: &Mutex<HashSet<String>>,
    authorizer: &dyn DemandAuthorizer,
    canonical: &str,
) -> &'static [u8] {
    // The demand-authorization gate - the access boundary, consulted
    // BEFORE any probe/enable so an unauthorized demand serves NOTHING (no SHM open, no
    // announce, no egress flag). The DEFAULT authorizer admits everything (deny-nothing
    // plumbing, byte-identical); an account-grant authorizer swaps in `is_allowed(account)`. The
    // LAN subject carries no authenticated identity yet (the zenoh demand callback does not
    // thread the querier's identity), so it is `Lan { locator: None }`.
    // A refusal is LOUD (never a silent drop) and counted as a refusal, exactly like an
    // allow-list miss.
    if let DemandDecision::Deny { reason } =
        authorizer.authorize_demand(&DemandSubject::Lan { locator: None }, canonical)
    {
        log_lan_refusal(authorizer, "demand", canonical, &reason);
        get_state.record_refusal();
        return ACK_REFUSED;
    }
    note_lan_authorized(authorizer, "demand", canonical);
    // Permissive SHM probe FIRST - OUTSIDE the `last_get` critical
    // section (the SHM open + zenoh announce must not extend the FINDING-1 lock
    // scope). A demand for an UNregistered topic under AllowAll egress that is LIVE
    // in local SHM is registered + announced here, so the enable below GRANTS it
    // exactly like a plan-declared producer. `try_serve` self-gates (AllowAll-only,
    // ingress-loop-safe, idempotent) - a no-op for a registered topic or a Strict
    // posture, so a healthy grant pays nothing new.
    if let Some(probe) = probe {
        probe.try_serve(canonical);
    }
    // A demand GET for a topic THIS gateway INGRESSES is never an egress
    // candidate - enabling its bridge would be the
    // re-inject→tap→egress→re-inject loop, and (the asymmetric-guard case) a
    // Strict gateway that declares BOTH egress and ingress topics runs its OWN
    // demand-GET loop over its ingress topics, self-querying this queryable every
    // pass; without this skip `enable_bridge` refuses the ingress topic
    // (GatewayPlan::validate guarantees ingress∩egress=∅) and emits the
    // wrong-audience WARN about the machine's OWN ingress. Refuse it BEFORE the
    // enable - AFTER the probe (whose loop-refusal accounting is a distinct,
    // still-exercised path) - using the SAME predicate the liveliness watch's Put
    // arm consults. The genuine egress refusal (a produced-but-unlisted topic) is
    // untouched: a produced topic never enters `self_ingress`.
    if demand_put_targets_self_ingress(self_ingress, canonical) {
        tracing::debug!(
            topic = %canonical,
            "demand GET for our own network-ingress topic: not an egress candidate (loop exclusion); refused without enable_bridge"
        );
        get_state.record_refusal();
        return ACK_REFUSED;
    }
    // Grant/expiry atomicity: hold `last_get` across `enable_bridge`
    // + `is_enabled` + the keepalive stamp so the expiry sweep - which holds
    // `last_get` across its WHOLE sweep - cannot race a fresh grant into a spurious
    // disable (enable → sweep disable+remove → stamp would leave egress OFF but the
    // ack lying ENABLED with a fresh stamp).
    //
    // LOCK ORDER: both this decision and `run_get_expiry` take `last_get` FIRST,
    // then `bridges` (inside `enable_bridge`/`is_enabled`/`disable_bridge`, each
    // its own scoped lock) - one consistent order, no deadlock.
    let mut last = get_state
        .last_get
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let enabled = match bridge_mgr.enable_bridge(canonical) {
        // `enable_bridge`'s bool is the TRANSITION, not the state - read
        // `is_enabled` for the ack so an already-egressing re-demand is not
        // mislabeled refused.
        Ok(_transitioned) => bridge_mgr.is_enabled(canonical).unwrap_or(false),
        Err(e) => {
            tracing::error!(
                topic = %canonical,
                error = %e,
                "demand queryable: enable_bridge failed (bridge manager poisoned)"
            );
            false
        }
    };
    if enabled {
        // Stamp under the SAME held guard - grant + keepalive are atomic with the
        // enable above (the FINDING-1 critical section).
        get_state.record_grant_locked(&mut last, canonical);
        ACK_ENABLED
    } else {
        // Refusal touches neither map, so release `last_get` before the bump (the
        // refusal path needs no lock - matches the suppress arm).
        drop(last);
        get_state.record_refusal();
        ACK_REFUSED
    }
}

/// The liveliness watch's Put-demand ACTION - the permissive SHM probe
/// (register-on-first-serve for a live unregistered AllowAll topic) followed by
/// the `enable_bridge`. Extracted so the liveliness watch loop AND the
/// sync test seam ([`apply_live_put_demand_for_test`]) run the SAME body - so a
/// probe-hit via the liveliness path converges to the same registered + announced
/// + enabled state as the queryable path. Returns the `enable_bridge` transition.
fn apply_live_put_demand(
    bridge_mgr: &TopicBridgeManager,
    probe: Option<&PermissiveShmProbe>,
    authorizer: &dyn DemandAuthorizer,
    topic: &str,
) -> TransportResult<bool> {
    // The SAME demand-authorization gate the queryable path consults, so
    // the liveliness Put-demand path cannot widen access past it. An unauthorized
    // demand serves NOTHING (no probe, no enable) - loud, never silent. The default
    // authorizer admits everything (byte-identical); an account-grant authorizer installs
    // `is_allowed(account)`.
    if let DemandDecision::Deny { reason } =
        authorizer.authorize_demand(&DemandSubject::Lan { locator: None }, topic)
    {
        log_lan_refusal(authorizer, "liveliness demand", topic, &reason);
        return Ok(false);
    }
    note_lan_authorized(authorizer, "liveliness demand", topic);
    // Same permissive SHM probe as the queryable path - a live unregistered
    // AllowAll topic is registered + announced here so the enable below flips its
    // (now-existing) egress flag. Self-gating (see `PermissiveShmProbe::try_serve`).
    if let Some(probe) = probe {
        probe.try_serve(topic);
    }
    bridge_mgr.enable_bridge(topic)
}

/// Whether a demand Put for `topic` targets a topic THIS manager
/// INGRESSES - i.e. our OWN network re-injection's demand echo. The liveliness
/// watch subscribes to the demand key-space and hears EVERY demand token,
/// including the one [`NetworkManager::register_ingress`] declared for a topic
/// this machine merely consumes (a `topic hz`/`echo` desk, or any ingress-only
/// peer). An ingressed topic is NEVER an egress candidate - enabling its bridge
/// would be the re-inject → tap → egress → re-inject loop - so the watch
/// SKIPS [`apply_live_put_demand`] for it. Without the skip, on a deny-all /
/// ingress-only manager `enable_bridge` refuses the topic (allow-list miss) and
/// emits the "bridge-enable refused: … egress allow-list …" WARN about the
/// machine's own demand token - wrong-audience noise on any
/// desk that only consumes. The load-bearing genuine refusal (a topic the machine PRODUCES
/// but did not egress-list under a Strict allow-list) is UNAFFECTED: a produced
/// topic never enters `self_ingress`, so it still reaches `enable_bridge` and
/// warns. Poison-recovering: a panic while some thread held the set must not
/// silently flip the verdict to "not ingress" and re-open the false warn.
fn demand_put_targets_self_ingress(self_ingress: &Mutex<HashSet<String>>, topic: &str) -> bool {
    self_ingress
        .lock()
        .map(|s| s.contains(topic))
        .unwrap_or_else(|poison| poison.into_inner().contains(topic))
}

/// SYNC SEAM (queryable path): run the EXACT queryable grant decision
/// ([`demand_grant_decision`], probe + enable + ack) inline and report whether it
/// GRANTED (ack == [`ACK_ENABLED`]) - the deterministic, zenoh-timing-free driver
/// the gateway's `demand_query_grants_for_test` delegates to.
#[cfg(any(test, feature = "test-helpers"))]
#[allow(clippy::too_many_arguments)]
pub(crate) fn demand_grant_decision_for_test(
    bridge_mgr: &TopicBridgeManager,
    get_state: &GetDemandState,
    probe: &PermissiveShmProbe,
    self_ingress: &Mutex<HashSet<String>>,
    authorizer: &dyn DemandAuthorizer,
    topic: &str,
) -> bool {
    let canonical = canonical_topic(topic).into_owned();
    demand_grant_decision(
        bridge_mgr,
        get_state,
        Some(probe),
        self_ingress,
        authorizer,
        &canonical,
    ) == ACK_ENABLED
}

/// SYNC SEAM (liveliness path): run the EXACT liveliness Put action
/// ([`apply_live_put_demand`], probe + `enable_bridge`) inline and report whether
/// the topic is now ENABLED (grantable) - the deterministic driver the gateway's
/// `liveliness_demand_grants_for_test` delegates to. Proves the liveliness path
/// converges to the same served + grantable state as the queryable path.
#[cfg(any(test, feature = "test-helpers"))]
pub(crate) fn apply_live_put_demand_for_test(
    bridge_mgr: &TopicBridgeManager,
    probe: &PermissiveShmProbe,
    authorizer: &dyn DemandAuthorizer,
    topic: &str,
) -> bool {
    let canonical = canonical_topic(topic).into_owned();
    let _ = apply_live_put_demand(bridge_mgr, Some(probe), authorizer, &canonical);
    bridge_mgr.is_enabled(&canonical).unwrap_or(false)
}

/// SYNC SEAM (catalog verb): run the EXACT catalog-serve DECISION
/// ([`catalog_serve_decision`], authorizer gate → build) inline and return the
/// reply - the deterministic, zenoh-timing-free driver the gateway's
/// `catalog_serve_for_test` delegates to. A REFUSED catalog carries `error: Some(..)`
/// + empty entries; an authorized one carries the live catalog.
#[cfg(any(test, feature = "test-helpers"))]
pub(crate) fn catalog_serve_decision_for_test(
    bridge_mgr: &TopicBridgeManager,
    catalog: &CatalogSource,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
) -> cerulion_q::CatalogReply {
    catalog_serve_decision(bridge_mgr, catalog, authorizer, robot)
}

/// SYNC SEAM (schema verb): run the EXACT schema-serve DECISION
/// ([`schema_serve_decision`], authorizer gate → closure) inline and return the
/// reply - the deterministic driver the gateway's `schema_serve_for_test`
/// delegates to. A REFUSED schema carries `error: Some(..)` + empty docs.
#[cfg(any(test, feature = "test-helpers"))]
pub(crate) fn schema_serve_decision_for_test(
    schema: &SchemaSource,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
    requested: &str,
) -> cerulion_q::SchemaReply {
    schema_serve_decision(schema, authorizer, robot, requested, None)
}

/// SYNC SEAM (runs verb): run the EXACT runs-serve DECISION
/// ([`runs_serve_decision`], authorizer gate → gather → run-directory fold)
/// inline and return the reply - the deterministic, zenoh-timing-free driver the
/// gateway's `runs_serve_for_test` delegates to. A REFUSED runs GET carries
/// `error: Some(..)` + no runs + a non-settled verdict.
#[cfg(any(test, feature = "test-helpers"))]
pub(crate) fn runs_serve_decision_for_test(
    runs: &RunSource,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
) -> cerulion_q::RunsReply {
    runs_serve_decision(runs, authorizer, robot)
}

/// SYNC SEAM (fires verb): run the EXACT fires-serve DECISION
/// ([`fires_serve_decision`], authorizer gate, then the hosted run's tap)
/// inline and return the reply, with no zenoh timing in the way.
#[cfg(test)]
pub(crate) fn fires_serve_decision_for_test(
    hosted: &HostedRuns,
    authorizer: &dyn DemandAuthorizer,
    robot: &str,
    run_id: u128,
    after: Option<u64>,
) -> cerulion_q::FiresReply {
    fires_serve_decision(hosted, authorizer, robot, run_id, after)
}

/// The producer EXPIRY sweep - disable GET-granted topics whose last GET
/// aged past `DEMAND_TTL` AND which liveliness is not holding this pass (the
/// composition rule). Holds the `last_get` lock across the WHOLE sweep
/// (`get_expired_topics` → `disable_bridge` → `remove`) so a fresh GET landing
/// mid-sweep cannot be raced into a spurious disable: the queryable callback
/// ([`handle_demand_verb`]) now ALSO holds `last_get` across its
/// `enable_bridge`/`is_enabled`/keepalive-stamp critical section, so
/// a grant either completes fully BEFORE this sweep reads the map (its fresh
/// stamp is then non-expired) or blocks until AFTER the sweep removed+disabled
/// the topic (then re-enables AND re-stamps atomically) - the "egress OFF but ack
/// ENABLED" interleave is gone. LOCK ORDER: both the callback and this sweep take
/// `last_get` FIRST, then `bridges` (inside `enable_bridge`/`is_enabled`/
/// `disable_bridge`, each its own scoped lock) - one consistent order, no
/// deadlock. A genuine true→false disable is logged (the caller-owned edge
/// log) + counted.
fn run_get_expiry(
    bridge_mgr: &TopicBridgeManager,
    get_state: &GetDemandState,
    liveliness_demand: &HashSet<String>,
    now: Instant,
) {
    let mut last_get = get_state
        .last_get
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let expired = get_expired_topics(&last_get, liveliness_demand, now, DEMAND_TTL);
    for topic in &expired {
        match bridge_mgr.disable_bridge(topic) {
            Ok(true) => {
                get_state.expiries.fetch_add(1, Ordering::Relaxed);
                tracing::info!(
                    topic = %topic,
                    ttl_secs = DEMAND_TTL.as_secs(),
                    "network bridge disabled: no demand GET within DEMAND_TTL and \
                     liveliness absent (both demand paths released this topic)"
                );
            }
            // Already off (another path lowered it first) - still stop tracking.
            Ok(false) => {}
            Err(e) => tracing::error!(
                topic = %topic,
                error = %e,
                "expiry: disable_bridge failed (bridge manager poisoned)"
            ),
        }
        last_get.remove(topic);
    }
}

/// One full demand-GET pass on an owned session (the DEMANDER side) —
/// the shared body of the background GET loop
/// ([`NetworkManager::start_demand_get_loop`]) and the sync seam
/// ([`NetworkManager::demand_get_pass`]). Harvests producer identities from the
/// announce space, then GETs every registered ingress topic (explicitly per
/// identity, else the wildcard) and tallies the acks. Per-pass failure latched
/// loud-once; a harvest failure is a debug (the wildcard still works without it).
///
/// Mid-pass shutdown: `should_abort` is polled BEFORE the pass starts
/// and BETWEEN selector GETs so a `Drop`-triggered teardown returns after the
/// current blocking GET rather than the whole harvest + topics × selectors sweep.
/// An aborted pass returns WITHOUT recording a pass failure - a teardown is NOT a
/// link failure, so it must not trip the loud-once GET-failure latch. The sync
/// seam passes a never-abort closure.
fn run_demand_get_pass_on_session(
    session: &zenoh::Session,
    demand_state: &DemandGetState,
    self_identity: Option<&str>,
    should_abort: &dyn Fn() -> bool,
) {
    // Abort before ANY work (incl. bumping the pass counter) so a Drop
    // landing at the very top of a pass is a clean no-op teardown, not a counted
    // partial pass.
    if should_abort() {
        return;
    }
    demand_state.passes.fetch_add(1, Ordering::Relaxed);

    // 1. Identity harvest from the ANNOUNCE space (a dialer→accepter query - the
    //    working direction). The producer announces its egress topics + a bare
    //    identity token, so this learns the producer's robot chunk. A failure is
    //    non-fatal - the wildcard fallback still reaches every producer.
    let epoch = demand_state.identity_epoch();
    match query_announce_entries_with_completeness(session, DEMAND_IDENTITY_WINDOW) {
        Ok((entries, complete)) => {
            demand_state.record_harvest(
                epoch,
                entries.into_iter().map(|(robot, _topic)| robot),
                self_identity,
                complete,
            );
        }
        Err(e) => tracing::debug!(
            error = %e,
            "demand GET: announce identity harvest failed; using the wildcard selector"
        ),
    }

    // 2. Snapshot the topics + identities, then GET each (explicit or wildcard).
    let topics: Vec<String> = demand_state
        .topics
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .clone();
    let identities: BTreeSet<String> = demand_state
        .identities
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .key_set();

    let mut pass_failure: Option<TransportError> = None;
    for topic in &topics {
        for selector in demand_get_selectors(topic, &identities) {
            // Abort between GETs - a mid-teardown pass returns after the
            // current blocking GET rather than the whole topics × selectors sweep.
            // Return WITHOUT recording a pass failure (shutdown is not a link
            // failure - it must not trip the loud-once GET-failure latch).
            if should_abort() {
                return;
            }
            match session
                .get(selector.as_str())
                .payload(demand_get_payload().to_vec())
                .timeout(DEMAND_GET_TIMEOUT)
                .wait()
            {
                Ok(replies) => {
                    // Bounded by the query timeout - the channel closes when the
                    // GET completes or the timeout elapses.
                    while let Ok(reply) = replies.recv() {
                        if let Ok(sample) = reply.into_result() {
                            let payload = sample.payload().to_bytes();
                            let peer = demand_reply_peer(sample.key_expr().as_str());
                            demand_state.record_ack(peer, topic, payload.as_ref());
                        }
                    }
                }
                Err(e) => {
                    pass_failure = Some(TransportError::Receive {
                        topic: selector.clone(),
                        reason: format!("demand GET failed: {e}"),
                    })
                }
            }
        }
    }

    match pass_failure {
        Some(e) => demand_state.record_get_failure(&e),
        None => demand_state.record_get_success(),
    }
}

/// Why an inbound network frame was rejected by
/// `validate_ingress_frame`. A frame is only re-injected into local
/// iceoryx2 once it passes ALL of these checks - a rejection is a loud,
/// COUNTED drop, never a crash and never a silent one (Principle #6).
///
/// The remote-plane work made this `pub` so the zenoh-free
/// [`IngressInjector::reinject_raw`] return value ([`ReinjectOutcome::Rejected`])
/// can carry the exact rejection class to a desk / `cerulion_remoted` caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IngressRejection {
    /// Fewer than `WireHeader::SIZE` (40) bytes: cannot contain a header.
    TooSmall,
    /// The 40 header bytes did not parse into a [`WireHeader`]. Defensive:
    /// `WireHeader::read_from_buf` fails only on a short buffer (already caught
    /// by `TooSmall`), so this arm is unreachable today, but it makes the
    /// header-parse failure an EXPLICIT rejection class if that contract ever
    /// changes.
    BadHeader,
    /// `header.total_size` disagrees with the received byte length - the frame
    /// is truncated or corrupt on the wire.
    SizeMismatch,
    /// `header.schema_hash` did not match the topic's expected schema hash —
    /// a publisher/subscriber schema skew (the most common cross-machine
    /// misconfiguration).
    SchemaMismatch,
}

impl std::fmt::Display for IngressRejection {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            IngressRejection::TooSmall => "frame smaller than the 40-byte wire header",
            IngressRejection::BadHeader => "wire header failed to parse",
            IngressRejection::SizeMismatch => "header total_size does not match the frame length",
            IngressRejection::SchemaMismatch => {
                "schema_hash does not match the topic's expected schema"
            }
        })
    }
}

/// Validate a raw network frame IN PLACE against the topic's expected
/// schema hash. STRONGER than the deleted prost envelope's implicit checks:
/// length ≥ header, header parses, `total_size == bytes.len()`, and
/// `schema_hash == expected_hash`. On success the parsed [`WireHeader`] is
/// returned (callers ignore it; unit tests inspect it). Pure - no transport,
/// no allocation - so it is exhaustively oracle-tested with hand-built frames.
fn validate_ingress_frame(
    expected_hash: u64,
    bytes: &[u8],
) -> Result<WireHeader, IngressRejection> {
    if bytes.len() < WireHeader::SIZE {
        return Err(IngressRejection::TooSmall);
    }
    let header = WireHeader::read_from_buf(bytes).ok_or(IngressRejection::BadHeader)?;
    if header.total_size as usize != bytes.len() {
        return Err(IngressRejection::SizeMismatch);
    }
    if header.schema_hash != expected_hash {
        return Err(IngressRejection::SchemaMismatch);
    }
    Ok(header)
}

/// Observable ingress counters for ONE bridged topic (Principle #3:
/// state observable independently of execution). Shared (`Arc`) between the
/// zenoh receive callback (writer) and [`NetworkManager::ingress_stats`]
/// (reader). All fields are `Relaxed` atomics - a monotone tally, never a
/// synchronization point.
#[derive(Debug, Default)]
struct IngressCounters {
    /// Frames validated AND re-injected into the local iceoryx2 publisher
    /// (the success count - a frame that validated but failed re-injection is
    /// NOT counted here; it lands in `reinject_failure_drops`).
    frames: AtomicU64,
    /// Frames dropped because the wire `schema_hash` did not match the topic's
    /// expected schema hash.
    schema_mismatch_drops: AtomicU64,
    /// Frames dropped because they were structurally undecodable as a Cerulion
    /// wire frame (too small / unparseable header / `total_size` ≠ byte length).
    decode_errors: AtomicU64,
    /// Frames that passed validation but were
    /// dropped because the local re-injection failed (`publish_raw` Err - e.g.
    /// loan-pool exhaustion - or a poisoned publisher mutex). Distinct from the
    /// two validation buckets: this is LOCAL transport pressure / a code bug,
    /// not a malformed or mis-schemed remote.
    reinject_failure_drops: AtomicU64,
    /// Frames the zenoh receive callback refused, unvalidated, because LAN
    /// access is [`LanAccess::Paired`].
    lan_refused_drops: AtomicU64,
}

/// Snapshot of a bridged topic's ingress counters (Principle #3).
/// Returned by [`NetworkManager::ingress_stats`]; `Copy` so callers can freely
/// pass it around and diff two snapshots.
///
/// # Accounting contract
///
/// `frames` counts frames validated AND re-injected (successes). The FOUR
/// drop buckets - `schema_mismatch_drops` + `decode_errors` +
/// `reinject_failure_drops` + `lan_refused_drops` - sum to the total loss:
/// every received frame lands in exactly one of the five counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IngressStats {
    /// Frames validated AND re-injected into local iceoryx2 (successes only).
    pub frames: u64,
    /// Frames dropped because the wire `schema_hash` did not match the topic's
    /// expected schema hash.
    pub schema_mismatch_drops: u64,
    /// Frames dropped because they were structurally undecodable as a Cerulion
    /// wire frame (too small / unparseable header / `total_size` ≠ byte length).
    pub decode_errors: u64,
    /// Frames that PASSED validation but were dropped because the local
    /// re-injection failed (`publish_raw` Err such as loan-pool exhaustion, or
    /// a poisoned publisher mutex). Local transport pressure / code-bug
    /// signal - investigate THIS machine, not the remote publisher.
    pub reinject_failure_drops: u64,
    /// Frames from the zenoh LAN plane refused, never validated or
    /// re-injected, because LAN access is [`LanAccess::Paired`]. Counts only
    /// frames that reached the receive callback: while paired the data
    /// subscriber is normally undeclared, so this covers the window around a
    /// close.
    pub lan_refused_drops: u64,
}

/// Independent failure regimes for one bridged topic.
#[derive(Debug, Default)]
struct IngressWarnLatch {
    validation: Mutex<IngressValidationFailures>,
    /// True once a re-injection failure (publish_raw Err / poisoned mutex)
    /// has warned since the last reset.
    reinject_failure_warned: AtomicBool,
}

#[derive(Debug, Default)]
struct IngressValidationFailures {
    schema_mismatch: FailureRegimeLatch,
    decode_error: FailureRegimeLatch,
}

impl IngressWarnLatch {
    /// Rearm all three classes on a successful re-injection. Report recovery
    /// once, even when the rejected run was a single frame.
    fn reset(&self) -> bool {
        let validation = {
            let mut state = self
                .validation
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let had_failure = state.schema_mismatch.is_failing() || state.decode_error.is_failing();
            state.schema_mismatch.on_success();
            state.decode_error.on_success();
            had_failure
        };
        let reinject = self.reinject_failure_warned.swap(false, Ordering::Relaxed);
        validation || reinject
    }
}

/// Bump the right counter for a rejected ingress frame and log it
/// with the shared first, repeat, and milestone discipline. Never
/// crashes, never silently drops. `SchemaMismatch` counts as a schema drop;
/// every other class is a structural decode error.
fn record_ingress_rejection(
    counters: &IngressCounters,
    warn: &IngressWarnLatch,
    topic: &str,
    rejection: IngressRejection,
) {
    let (decision, total_failures) = {
        let mut state = warn
            .validation
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let (counter, latch) = match rejection {
            IngressRejection::SchemaMismatch => {
                (&counters.schema_mismatch_drops, &mut state.schema_mismatch)
            }
            IngressRejection::TooSmall
            | IngressRejection::BadHeader
            | IngressRejection::SizeMismatch => (&counters.decode_errors, &mut state.decode_error),
        };
        counter.fetch_add(1, Ordering::Relaxed);
        (latch.on_failure(), latch.total_failures())
    };
    match decision {
        RegimeDecision::Loud => tracing::warn!(
            topic = %topic,
            reason = %rejection,
            total_failures,
            "ingress: dropped network frame"
        ),
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            topic = %topic,
            reason = %rejection,
            total_failures = total,
            suppressed,
            "ingress: still dropping network frames"
        ),
        RegimeDecision::Suppressed { suppressed } => tracing::debug!(
            topic = %topic,
            reason = %rejection,
            total_failures,
            suppressed,
            "ingress: dropped network frame (repeat; see the first warning for this class)"
        ),
    }
}

/// Count + rate-latch a re-injection failure:
/// a frame that PASSED [`validate_ingress_frame`] but could not be published
/// into local iceoryx2. Same latch discipline as [`record_ingress_rejection`]:
/// the first failure of the class logs loudly, sustained failures downgrade
/// to `debug` (a line-rate remote must not flood the log), and every failure
/// bumps `reinject_failure_drops` - never an uncounted drop.
///
/// `error` selects the loud level: `Some(e)` is a `publish_raw` failure
/// (transport pressure - first occurrence logs `warn!` with the error);
/// `None` is a poisoned publisher mutex (a code-bug signal - first occurrence
/// logs `error!`). Never panics on the zenoh
/// thread.
fn record_reinject_failure(
    counters: &IngressCounters,
    warn: &IngressWarnLatch,
    topic: &str,
    error: Option<&TransportError>,
) {
    counters
        .reinject_failure_drops
        .fetch_add(1, Ordering::Relaxed);
    let already_warned = warn.reinject_failure_warned.swap(true, Ordering::Relaxed);
    match (already_warned, error) {
        (true, Some(e)) => tracing::debug!(
            topic = %topic,
            error = %e,
            "ingress: re-injection into local iceoryx2 failed: validated frame dropped \
             (repeat; see the first warning for this class)"
        ),
        (true, None) => tracing::debug!(
            topic = %topic,
            "ingress: local publisher mutex poisoned: validated frame dropped \
             (repeat; see the first error for this class)"
        ),
        (false, Some(e)) => tracing::warn!(
            topic = %topic,
            error = %e,
            "ingress: re-injection into local iceoryx2 failed: validated frame dropped \
             (reinject_failure_drops counts these; repeats log at debug)"
        ),
        (false, None) => tracing::error!(
            topic = %topic,
            "ingress: local publisher mutex poisoned: validated frame dropped \
             (reinject_failure_drops counts these; repeats log at debug)"
        ),
    }
}

/// The outcome of an [`IngressInjector::reinject_raw`]
/// call. A rejected or reinject-failed frame is NOT an `Err` the caller must
/// handle - it is a normal, COUNTED drop (mirrored into [`IngressStats`]);
/// callers may branch on this for their own metrics, or ignore it and read the
/// stats snapshot. Never a panic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReinjectOutcome {
    /// The frame validated and was re-injected into local iceoryx2 SHM,
    /// delivered to `recipients` subscribers. Bumps `IngressStats::frames`.
    Injected {
        /// Number of local subscribers the frame was delivered to.
        recipients: usize,
    },
    /// The frame failed ingress validation (schema/size/decode). Bumps
    /// `IngressStats::schema_mismatch_drops` (for
    /// [`IngressRejection::SchemaMismatch`]) or `decode_errors` (structural).
    Rejected(IngressRejection),
    /// The frame validated but the local `publish_raw` failed (loan-pool
    /// exhaustion, or a poisoned injector mutex). Bumps
    /// `IngressStats::reinject_failure_drops`. Investigate THIS machine.
    ReinjectFailed,
}

/// A **zenoh-free** local-SHM re-injection handle -
/// the factored-out Step 2 of [`TransportManager::register_ingress_topic`],
/// usable on a `network: None` [`TransportManager`].
///
/// It owns the egress-suppressed injection publisher for ONE topic (created by
/// [`TransportManager::create_ingress_publisher`], so the same loop-exclusion +
/// single-writer safety checks apply - see
/// [`TransportManager::create_ingress_injector`]), plus the topic's expected
/// schema hash and the [`IngressStats`] counters. [`Self::reinject_raw`]
/// validates each raw wire frame's `total_size` + `schema_hash`
/// BEFORE `publish_raw`-ing it into local SHM - an invalid frame is refused,
/// COUNTED, and rate-latch-logged, never silently dropped and never a panic.
///
/// Two production consumers share this ONE implementation:
/// - the zenoh ingress bridge ([`NetworkManager::register_ingress`]) wraps an
///   injector in an `Arc` and calls `reinject_raw` from its receive callback —
///   so the full zenoh path stays byte-identical;
/// - the iroh-sourced desk re-inject client + `cerulion_remoted` (the
///   remote plane) hold an injector directly and call `reinject_raw` per frame
///   read off the tunnel - WITHOUT any zenoh session (Steps 1/3 skipped).
///
/// Interior-mutable (the publisher lives behind a `Mutex`) so `reinject_raw`
/// takes `&self` and one injector can be shared across tasks via `Arc`; it is
/// `Send + Sync`.
pub struct IngressInjector {
    /// Canonical topic name, used only for log identification and [`Self::topic`].
    topic: String,
    /// The topic's expected wire `schema_hash`; every frame must match.
    expected_schema_hash: u64,
    /// The egress-suppressed local injection publisher. Behind a `Mutex` for
    /// interior mutability (`publish_raw` needs `&mut`; the zenoh callback is
    /// `Fn`); a poisoned lock maps to [`ReinjectOutcome::ReinjectFailed`].
    publisher: Mutex<CerulionPublisher>,
    /// Shared ingress counters (Principle #3). `Arc` so the zenoh
    /// [`IngressEntry`] can read the SAME counters via [`Self::stats`] while the
    /// callback writes them.
    counters: Arc<IngressCounters>,
    /// First-of-regime warn latch (flood-suppression), shared with the
    /// rate-conscious rejection/re-inject-failure loggers.
    warn: IngressWarnLatch,
    /// The topic's data service. [`Self::subscriber_count`] reads its count
    /// against an iceoryx2 without the publisher's connected count, and
    /// otherwise only checks that it is held; held only by an injector from
    /// [`TransportManager::create_ingress_injector_with`].
    data_service: Option<super::DataServiceFactory>,
    // Identity and remote admission both outlive the injection publisher.
    // Run-owned ingress identity drops BEFORE the publisher (see the `Drop`
    // impl) so a replacement publisher cannot attach while the run-ingress
    // marker is still present, and `_origin` drops after the publisher, so no
    // serving plane ever sees an unmarked publisher.
    _run_ingress: Option<super::mirror_origin::RunIngressOrigin>,
    _origin: Option<super::mirror_origin::MirrorOrigin>,
    remote_lease: Option<super::egress_scope::RemoteTopicLease>,
}

impl Drop for IngressInjector {
    /// Drop the run-ingress marker BEFORE the injection publisher. A local
    /// CLI observer pins the publisher attached while the marker is present,
    /// so no replacement publisher may attach while the marker still says the
    /// run gateway owns the topic. The mirror-origin marker still outlives
    /// the publisher.
    fn drop(&mut self) {
        self._run_ingress = None;
    }
}

impl IngressInjector {
    /// Construct from a ready egress-suppressed publisher + the topic's expected
    /// schema hash. `topic` is used only for log lines and [`Self::topic`] - it
    /// should name the same topic `publisher` was created for.
    ///
    /// The public constructor is [`TransportManager::create_ingress_injector`],
    /// which creates `publisher` (with the loop-exclusion + single-writer safety
    /// checks) and calls this.
    pub(crate) fn new(
        topic: String,
        expected_schema_hash: u64,
        publisher: CerulionPublisher,
    ) -> Self {
        Self::new_with_origin(topic, expected_schema_hash, publisher, None)
    }

    pub(crate) fn new_with_origin(
        topic: String,
        expected_schema_hash: u64,
        publisher: CerulionPublisher,
        origin: Option<super::mirror_origin::MirrorOrigin>,
    ) -> Self {
        Self {
            topic,
            expected_schema_hash,
            publisher: Mutex::new(publisher),
            counters: Arc::new(IngressCounters::default()),
            warn: IngressWarnLatch::default(),
            data_service: None,
            _run_ingress: None,
            _origin: origin,
            remote_lease: None,
        }
    }

    pub(crate) fn with_run_ingress(
        mut self,
        run_ingress: super::mirror_origin::RunIngressOrigin,
    ) -> Self {
        self._run_ingress = Some(run_ingress);
        self
    }

    pub(crate) fn with_remote_lease(
        mut self,
        lease: super::egress_scope::RemoteTopicLease,
    ) -> Self {
        self.remote_lease = Some(lease);
        self
    }

    /// This injector holding `data_service`, the topic's data service, which
    /// marks it as one [`Self::subscriber_count`] answers for.
    pub(crate) fn with_data_service(mut self, data_service: super::DataServiceFactory) -> Self {
        self.data_service = Some(data_service);
        self
    }

    /// How many subscribers a frame re-injected now reaches, from every process
    /// on this host: those the topic's data service has attached AND the
    /// injection publisher is connected to. `None` for an injector that holds
    /// no data service (every constructor but
    /// [`TransportManager::create_ingress_injector_with`]).
    ///
    /// A subscriber is attached a moment before the publisher can send to it,
    /// so a caller that waits on the data service's own count and re-injects
    /// once can reach nobody. This reads the count a send goes by
    /// ([`CerulionPublisher::connected_subscribers`]), so a caller that waits on
    /// it reaches the subscriber it counted; a subscriber whose queue is full is
    /// still counted. A subscriber whose connection cannot be established is
    /// left out of the count (iceoryx2 logs the warning). Against an iceoryx2
    /// without that count it reads the data service's count, one shared-memory
    /// read.
    pub fn subscriber_count(&self) -> Option<usize> {
        #[cfg(iceoryx2_connected_subscribers)]
        {
            self.data_service.as_ref()?;
            // A poisoned lock is a publisher that panicked in a re-inject, which
            // reports `ReinjectFailed` itself: it reaches nobody.
            Some(
                self.publisher
                    .lock()
                    .map_or(0, |p| p.reachable_subscribers()),
            )
        }
        #[cfg(not(iceoryx2_connected_subscribers))]
        {
            use iceoryx2::service::port_factory::PortFactory as _;
            self.data_service
                .as_ref()
                .map(|service| service.dynamic_config().number_of_subscribers())
        }
    }

    /// The canonical topic this injector re-injects into.
    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// The wire `schema_hash` every re-injected frame must carry.
    pub fn expected_schema_hash(&self) -> u64 {
        self.expected_schema_hash
    }

    /// Validate `frame` against the topic's expected schema (checks:
    /// length ≥ header, header parses, `total_size == frame.len()`,
    /// `schema_hash == expected`) THEN re-inject it VERBATIM into local iceoryx2
    /// via `publish_raw`. This is the SAME validate → publish → count → warn
    /// logic the zenoh ingress callback runs, so the full zenoh path routes
    /// through here (one implementation).
    ///
    /// Never panics and never silently drops: an invalid frame is refused +
    /// counted ([`ReinjectOutcome::Rejected`]); a validated-but-unpublishable
    /// frame is counted ([`ReinjectOutcome::ReinjectFailed`]); a successful
    /// re-injection wakes the event-driven subscribers CURRENTLY attached,
    /// bumps `frames`, and - if it ends a failure regime - logs the recovery
    /// once. Observe the tallies with [`Self::stats`].
    ///
    /// NO late-joiner history is retained at this seam: the injection
    /// publisher is created with `history_size = 0` (see
    /// `TransportManager::create_ingress_publisher`), so `deliver_history`
    /// delivers ZERO frames. A subscriber that attaches AFTER a re-injection
    /// sees nothing until the NEXT frame is injected. Operational consequence:
    /// for a one-shot or static stream (e.g. a lone `/tf_static` frame), a
    /// subscriber that joins late never sees that frame - attach the subscriber
    /// before injecting, or re-inject on demand.
    pub fn reinject_raw(&self, frame: &[u8]) -> ReinjectOutcome {
        // The netd-ingest latency probe: the clock read happens ONLY when the probe
        // is enabled - one `OnceLock` load otherwise. The span it opens covers
        // validate + lock + SHM publish, i.e. everything this desk does between the
        // network handing the bytes over and the frame being visible to vizd's tap.
        // What it deliberately does NOT cover: the zenoh callback's own
        // `payload().to_bytes()` copy, which happens one frame up the stack.
        let probe_enter = crate::lat_probe::probe_enabled().then(std::time::Instant::now);
        match validate_ingress_frame(self.expected_schema_hash, frame) {
            Ok(header) => match self.publisher.lock() {
                Ok(mut pubr) => match pubr.publish_raw(frame) {
                    Ok(recipients) => {
                        // The SentSample wake is fired INSIDE
                        // `publish_raw` (ingress publishers are armed via
                        // `arm_publish_raw_notify`), so an explicit
                        // `notify_sent_sample()` here would be redundant - folding it in
                        // makes the wake structural for EVERY raw-ingress caller
                        // (a caller such as the DDS-bridge `RawIngressRoute`
                        // cannot forget it). Best-effort either way (data already in the SHM
                        // queue; a notify failure loses only the wake, Principle
                        // #6).
                        //
                        // `publish_raw` itself drains the publisher's own
                        // listener too, so this is not the only drain —
                        // but it is deliberately KEPT and is not a no-op.
                        // `publish_raw` drains BEFORE its notify, and iceoryx2
                        // self-delivers that notify to the notifying
                        // publisher's OWN listener, so without this call every
                        // publish would leave exactly one self-delivered
                        // `SentSample` queued until the NEXT publish's drain. It
                        // also keeps the drain unconditional here, independent
                        // of whether this publisher is
                        // `arm_publish_raw_notify`-armed. Either way the queue
                        // stays bounded at ≤1 event. (The late-joiner history
                        // drain is not the distinguishing reason for this call:
                        // `publish_raw` makes the same call.)
                        pubr.check_subscriber_events();
                        // A fully-successful re-injection ends any failure run:
                        // report the recovery at info EXACTLY once.
                        if self.warn.reset() {
                            tracing::info!(
                                topic = %self.topic,
                                "ingress: recovered; frames validating and re-injecting again"
                            );
                        }
                        self.counters.frames.fetch_add(1, Ordering::Relaxed);
                        // One line per SAMPLED frame. `t_shm_ns`
                        // is the cross-process join stamp vizd's drain line is
                        // subtracted from; `ingest_us` is this desk's own ingress
                        // cost. Keyed on the wire `sequence`, which both daemons
                        // sample identically without coordination.
                        if let Some(t0) = probe_enter {
                            if crate::lat_probe::should_sample(header.sequence) {
                                tracing::info!(
                                    stage = "s1_netd_ingest",
                                    topic = %self.topic,
                                    seq = header.sequence,
                                    bytes = frame.len(),
                                    ingest_us = t0.elapsed().as_micros() as u64,
                                    t_shm_ns = crate::lat_probe::wall_ns() as u64,
                                    "latency probe stage"
                                );
                            }
                        }
                        ReinjectOutcome::Injected { recipients }
                    }
                    Err(e) => {
                        record_reinject_failure(&self.counters, &self.warn, &self.topic, Some(&e));
                        ReinjectOutcome::ReinjectFailed
                    }
                },
                Err(_) => {
                    record_reinject_failure(&self.counters, &self.warn, &self.topic, None);
                    ReinjectOutcome::ReinjectFailed
                }
            },
            Err(rejection) => {
                record_ingress_rejection(&self.counters, &self.warn, &self.topic, rejection);
                ReinjectOutcome::Rejected(rejection)
            }
        }
    }

    /// Snapshot this injector's ingress counters (Principle #3) - the SINGLE
    /// implementation behind both this accessor and
    /// [`NetworkManager::ingress_stats`].
    pub fn stats(&self) -> IngressStats {
        IngressStats {
            frames: self.counters.frames.load(Ordering::Relaxed),
            schema_mismatch_drops: self.counters.schema_mismatch_drops.load(Ordering::Relaxed),
            decode_errors: self.counters.decode_errors.load(Ordering::Relaxed),
            reinject_failure_drops: self.counters.reinject_failure_drops.load(Ordering::Relaxed),
            lan_refused_drops: self.counters.lan_refused_drops.load(Ordering::Relaxed),
        }
    }

    /// Count a LAN frame refused because LAN access is paired. The frame is
    /// neither validated nor re-injected.
    fn record_lan_refusal(&self) {
        self.counters
            .lan_refused_drops
            .fetch_add(1, Ordering::Relaxed);
        tracing::trace!(
            topic = %self.topic,
            "ingress: LAN frame refused, LAN access is paired"
        );
    }

    /// Testing-only: arm the underlying publisher's fire-once `publish_raw`
    /// fault-injection seam (mirrors [`CerulionPublisher::fault_inject_publish_raw_after`])
    /// so the `network: None` seam's `ReinjectFailed` path can be exercised
    /// without real iceoryx2 pool exhaustion.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn fault_inject_publish_raw_after(&self, n: u32) {
        if let Ok(mut pubr) = self.publisher.lock() {
            pubr.fault_inject_publish_raw_after(n);
        }
    }
}

/// One active network→local ingress bridge. Holds the zenoh
/// subscriber (dropping it undeclares the subscription and stops the
/// callback), the liveliness token (declaring it flips the REMOTE egress
/// publisher's bridge flag on - [`crate::transport::discovery::TopicToken`]),
/// and the shared [`IngressInjector`] the callback re-injects through and
/// [`NetworkManager::ingress_stats`] reads counters from. The injector (and its
/// re-injection publisher) lives INSIDE the subscriber's callback closure via
/// an `Arc` clone (kept alive by `subscriber`); this entry holds the other `Arc`.
struct IngressEntry {
    /// Zenoh subscriber handle - its Drop undeclares the subscription. `None`
    /// while LAN access is paired (unless the test seam
    /// [`NetworkManager::set_retain_ingress_subscriber_for_test`] keeps it).
    subscriber: Option<zenoh::pubsub::Subscriber<()>>,
    /// Liveliness DEMAND token advertising a live subscriber for this topic to
    /// remote egress publishers (its Drop undeclares the token → remote bridge
    /// off on a healthy link). `None` only under the test seam
    /// [`NetworkManager::set_suppress_ingress_token_for_test`] (proving the
    /// queryable-inversion GET path alone drives egress). Production always
    /// declares it - it is the belt-and-suspenders healthy-link demand path
    /// alongside the demand GET. Also `None` while LAN access is paired.
    token: Option<TopicToken>,
    /// True while LAN access is paired: the demand token is withheld and the
    /// data subscriber undeclared. Reopening access redeclares both.
    suspended: bool,
    /// Shared with the receive callback; its [`IngressInjector::stats`] backs
    /// [`NetworkManager::ingress_stats`].
    injector: Arc<IngressInjector>,
}

/// Zenoh declarations taken out of an [`IngressEntry`] by a posture change,
/// dropped by the caller outside every lock. Field order is drop order: the
/// demand token is withdrawn before the data subscriber is undeclared.
struct IngressHandles {
    _token: Option<TopicToken>,
    _subscriber: Option<zenoh::pubsub::Subscriber<()>>,
}

struct DemandAuthorization {
    access: LanAccess,
    inner: Arc<dyn DemandAuthorizer>,
    scope: Option<Weak<TransportManager>>,
}

// Announced names are remote metadata too. Withdraw the token before releasing
// producer admission, so a private successor cannot inherit a stale announce.
struct ScopedTopicAnnouncement {
    _token: TopicToken,
    _scope: Option<super::egress_scope::RemoteTopicLease>,
}

/// Manages the zenoh session and background network task lifecycle.
///
/// The session is lazily created on first call to [`session()`](Self::session).
/// The network task is lazily started when the first network subscriber is
/// registered via [`add_network_subscriber()`](Self::add_network_subscriber)
/// and stopped when the last one is removed.
pub struct NetworkManager {
    config: NetworkConfig,
    scope: SessionScope,
    /// Canonical topics put with zenoh's best-effort marker, derived once from
    /// `config.egress_qos` so a put reads a set rather than the list.
    best_effort_topics: HashSet<String>,
    /// Canonical topic → its declared egress send-queue bound, derived once
    /// from `config.egress_qos`.
    send_queues: HashMap<String, std::num::NonZeroUsize>,
    session: OnceCell<zenoh::Session>,
    task: Mutex<TaskState>,
    /// Canonical-topic-keyed registry of active network→local ingress
    /// bridges. Each entry owns a zenoh subscriber whose callback validates and
    /// re-injects received wire frames into that topic's local iceoryx2
    /// publisher. Registered via [`Self::register_ingress`]; snapshotted via
    /// [`Self::ingress_stats`].
    ingress: Mutex<HashMap<String, IngressEntry>>,
    /// The canonical topics THIS manager network-INGRESSES (re-injects
    /// from the network into local SHM). Populated at the TOP of
    /// [`Self::register_ingress`] - BEFORE the demand token is declared - so the
    /// liveliness watch (which hears this manager's OWN demand token) can tell
    /// its own ingress topic from a produced-and-egressable one. An ingress topic
    /// is NEVER an egress candidate: enabling its bridge would be the
    /// re-inject → tap → egress → re-inject echo loop, and on an ingress-only
    /// desk (deny-all posture) `enable_bridge` would REFUSE + WARN about the
    /// machine's OWN demand - wrong-audience noise for the `topic hz`/`echo`
    /// user. Shared with the watch thread (an `Arc` clone),
    /// and DISTINCT from the late-populated `ingress` map above (populated only at
    /// the END of `register_ingress`, which the [`PermissiveShmProbe`]'s
    /// `is_ingress_registered` check reads at a different, TOCTOU-guarded seam):
    /// this set is the watch's RACE-FREE exclusion, populated before ANY zenoh
    /// declaration so the watch's Put arm never mis-fires the refusal.
    self_ingress: Arc<Mutex<HashSet<String>>>,
    /// Canonical-topic-keyed registry of retained
    /// EGRESS-ANNOUNCE liveliness tokens
    /// (`cerulion_ann/{robot}{canonical topic}` - discovery presence, distinct
    /// from the ingress DEMAND key-space; the robot chunk is
    /// `config.robot_identity`). One token per produced topic makes it visible
    /// to `topic list`. Registered via [`Self::announce_egress_topic`]
    /// (idempotent - a re-announce is a no-op, never a duplicate token);
    /// observable via [`Self::announced_topics`]. Dropping a token undeclares
    /// it (the topic goes off the network listing).
    announced: Mutex<HashMap<String, ScopedTopicAnnouncement>>,
    /// The retained BARE identity announce token
    /// (`cerulion_ann/{robot}` - robot presence with no topic suffix). At most
    /// ONE per gateway process; declared via [`Self::announce_gateway_identity`]
    /// (idempotent); observable via [`Self::has_identity_token`]. It keeps an
    /// ingress-only / zero-egress gateway visible in `topic list` ROBOTS even
    /// where mDNS cannot reach. Dropping it undeclares the presence.
    identity_token: Mutex<Option<TopicToken>>,
    /// The background DEMAND-RECONCILER + expiry thread's lifecycle
    /// state (the query-shaped belt to the subscriber watch; it also runs the
    /// queryable-inversion GET-expiry sweep). Started by
    /// [`Self::start_demand_reconciler`] (once, from
    /// [`crate::transport::gateway::GatewayRuntime::new`]); stopped by
    /// `stop_bg_thread` in [`Drop`].
    reconciler: Mutex<BgThreadState>,
    /// Queryable inversion: the DEMANDER-side background DEMAND-GET loop
    /// thread's lifecycle state - re-issues demand GETs every
    /// `DEMAND_GET_INTERVAL` for every topic of the demand set it was started
    /// over. Started by [`Self::start_demand_get_loop`] once per manager,
    /// through the first gateway boot with ingress or the first
    /// [`Self::ensure_ingress_demand_keepalive`]; stopped by `stop_bg_thread`
    /// in [`Drop`].
    demand_get: Mutex<BgThreadState>,
    /// The unified query surface: the PRODUCER-side retained verb-dispatched
    /// QUERYABLE (`cerulion_q/{robot}/**`) - serves both the `demand` verb
    /// and the `catalog` verb. At most one per gateway; declared by
    /// [`Self::start_query_surface`]. Its Drop undeclares the queryable.
    query_surface: Mutex<Option<zenoh::query::Queryable<()>>>,
    /// The schema-serving maps the LATCHED query surface's callback
    /// actually captured - recorded in the SAME critical section that commits
    /// the queryable, so they can never name a different construction's maps.
    /// The surface outlives the gateway construction that started it (a
    /// partial boot can start the surface and then fail; the retry's
    /// `start_query_surface` no-ops), so a caller that wants to MERGE serving
    /// into what the surface reads must take THESE handles
    /// ([`Self::query_surface_serving_handles`]), never the handles of whichever
    /// gateway object later succeeded.
    query_surface_serving: Mutex<Option<crate::transport::gateway::SchemaServingHandles>>,
    /// TEST SEAM: when `true`, the two LIVE demand-driven flag-flip paths
    /// on the PRODUCER - the liveliness SUBSCRIBER ([`Self::start_task`]) AND the
    /// demand QUERYABLE (`handle_demand_verb`) - still DRAIN / respond but SKIP
    /// flipping any egress flag, so the periodic RECONCILER is the sole flipper.
    /// Deterministically simulates the strict-link failure mode where live
    /// subscriber-interest propagation is broken while bounded liveliness QUERIES
    /// still work. Always present (an `Arc` so it threads into the `move`
    /// closures); in production it stays `false` - the only writer,
    /// [`Self::set_suppress_live_demand_for_test`], is test-gated. Reading it
    /// costs one relaxed load on the cold demand paths, so production behavior is
    /// byte-identical.
    suppress_live_demand: Arc<AtomicBool>,
    /// TEST SEAM: when `true`, [`Self::register_ingress`] SKIPS declaring
    /// its liveliness DEMAND token - so the producer's subscriber sees no `Put`
    /// and its reconciler gathers empty, isolating the queryable-inversion GET
    /// path as the sole enabler in the decisive e2e. Always present; the only
    /// writer, [`Self::set_suppress_ingress_token_for_test`], is test-gated.
    /// Reading it costs one relaxed load on the cold ingress-registration path.
    suppress_ingress_token: Arc<AtomicBool>,
    /// TEST SEAM (fire-once): when armed via
    /// [`Self::fault_inject_announce_egress_once`] (test-gated), the NEXT
    /// [`Self::announce_egress_topic`] call returns `TransportError::Publish`
    /// (the exact error a real liveliness-declare failure surfaces) instead of
    /// declaring the token, then disarms itself. Mirrors the
    /// `fault_inject_publish_raw_after` precedent (publisher.rs): an UNCONDITIONAL
    /// field (never cfg-gated - per the FFI struct-layout rule), read on the cold
    /// announce path, always `false` in production (the only writer is the
    /// test-gated setter). Lets the gateway's `register_runtime_topic`
    /// announce-failure path be pinned WITHOUT a broken zenoh session.
    fail_next_announce_egress: AtomicBool,
    /// TEST-SEAM fire-once flag: when set, the NEXT ingress demand token
    /// declaration fails. Written only by
    /// [`NetworkManager::fault_inject_ingress_token_once`].
    fail_next_ingress_token: AtomicBool,
    /// True while LAN access is [`LanAccess::Paired`]. Shared with every
    /// ingress receive callback, which refuses frames while it is set.
    lan_paired: Arc<AtomicBool>,
    /// Ingress receive callbacks hold a READ guard from their `lan_paired`
    /// check through re-injection; closing LAN access takes the WRITE guard
    /// after storing `lan_paired`, so no LAN frame is re-injected after
    /// [`Self::set_lan_access`] returns with [`LanAccess::Paired`].
    ingress_gate: Arc<std::sync::RwLock<()>>,
    /// Serializes an ingress registration's posture read and declarations
    /// against a posture change suspending or redeclaring the registered
    /// entries, so no entry keeps the declarations of a posture it missed.
    /// Taken after `announce_gate` on the posture path; never by a zenoh
    /// callback.
    ingress_posture: Mutex<()>,
    /// TEST SEAM: keep ingress data subscribers declared while paired (see
    /// [`Self::set_retain_ingress_subscriber_for_test`]). Always `false` in
    /// production.
    retain_ingress_subscriber: AtomicBool,
    /// Serializes egress-topic announces against a paired switch.
    /// [`Self::announce_egress_topic`] holds a READ guard from its posture
    /// check through token declaration and insertion into `announced`;
    /// [`Self::set_lan_access`] takes the WRITE guard around storing
    /// `lan_paired` and clearing `announced`. A close therefore waits out
    /// every in-flight announce, and an announce that begins after the
    /// close sees Paired and declares nothing. Before this gate the token
    /// was briefly visible to a LAN observer between `TopicToken::announce`
    /// and the post-declare re-check. Taken BEFORE
    /// `demand_authorizer_parts`, matching the announce path's read of the
    /// posture under its read guard.
    ///
    /// The LAN demand paths hold the READ guard too, but only the ones that
    /// never block on the network: the demand queryable callback (authorizer
    /// read through `handle_query`'s reply send) and the liveliness Put arm
    /// (authorizer read through `apply_live_put_demand`'s `enable_bridge`).
    /// A guarded region must not re-take this gate (directly or via
    /// `announce_egress_topic`/`set_lan_access`; a recursive read deadlocks
    /// with a queued writer) and must not block on a Zenoh get/wait or long
    /// I/O. The reconciler pass deliberately does NOT hold it: its blocking
    /// GETs (some answered by our own read-holding queryable) would deadlock
    /// a queued close, and `set_lan_closed` already covers its grants.
    announce_gate: Arc<std::sync::RwLock<()>>,
    /// TEST SEAM: callback after [`Self::announce_egress_topic`] passes its LAN
    /// posture check. Always present and unset in production; the test-gated
    /// setter lets a test switch posture at that exact point.
    after_announce_posture_check: Mutex<Option<Arc<dyn Fn() + Send + Sync>>>,
    /// TEST SEAM: callback fired inside [`Self::set_lan_access`] when its
    /// write lock on the announce gate is contended (another caller holds a
    /// read guard), just before it blocks. Always present and unset in
    /// production.
    on_announce_gate_contended: Mutex<Option<TestHook>>,
    /// TEST SEAM: callback after [`Self::announce_egress_topic`] retains its
    /// token, still inside the announce gate's read guard. Always present and
    /// unset in production.
    after_announce_insert: Mutex<Option<TestHook>>,
    /// TEST SEAM: callback in the demand queryable, right after the live
    /// authorizer is read (inside the gate's read guard). Lets a test
    /// serialize a posture switch against an in-flight query reply.
    after_demand_authorizer_read: Arc<Mutex<Option<TestHook>>>,
    /// The AllowAll-only permissive SHM probe (see [`PermissiveShmProbe`]),
    /// set ONCE at gateway boot via [`Self::set_permissive_probe`] BEFORE the
    /// liveliness watch / demand queryable start, and read by BOTH demand paths
    /// (the liveliness watch loop in [`Self::start_task`] + the queryable callback
    /// [`handle_demand_verb`]) to serve a live unregistered runtime topic on
    /// demand. `None` on a manager that is not a gateway (no probe installed) —
    /// both paths then serve registered topics only.
    permissive_probe: Mutex<Option<Arc<PermissiveShmProbe>>>,
    /// The manager's one DYNAMIC demand set, read by the single `demand_get`
    /// loop. A pure-ingress demander (`cerulion-netd`) adds each demanded
    /// topic through [`Self::ensure_ingress_demand_keepalive`]; a gateway adds
    /// its ingress topics the same way at boot, and whoever stops the gateway
    /// removes them with [`Self::remove_ingress_demand_keepalive`]. So a later
    /// gateway on the same manager is demanded its own topics. The demand GET
    /// is the dialer→accepter query (the wire direction that survives a strict
    /// connect-only link AND re-crosses after a restarted robot gateway
    /// reconnects).
    ingress_demand_state: Arc<DemandGetState>,
    /// The LAN posture and caller-installed inner demand authorizer, kept apart
    /// so replacing the inner authorizer cannot remove the posture.
    demand_authorizer_parts: Mutex<DemandAuthorization>,
    /// The bridge manager driven by LAN demand paths, recorded when a demand path
    /// starts so a posture change can revoke its egress.
    /// Lock order: parts -> slot (drop slot), or parts -> gate -> bridges; no
    /// path takes parts while holding the slot, gate, or bridges lock. The
    /// egress-pass wait (`wait_for_egress_passes`) runs only AFTER every one of
    /// these locks is released.
    lan_bridges: Mutex<Option<Weak<TopicBridgeManager>>>,
    /// The ONE demand-authorization seam (`is_allowed`-shaped) the LAN
    /// (zenoh) demand-grant consults before serving a topic - the access decision's
    /// gate on the LAN plane. A LIVE slot (an `Arc<Mutex<..>>` so
    /// the boot-captured demand callbacks re-read it per demand) always contains
    /// [`LanAccessAuthorizer`] in front of the inner authorizer. The default inner
    /// authorizer is [`AllowAllAuthorizer`]; the posture comes from
    /// [`LanAccess::from_env`].
    demand_authorizer: Arc<Mutex<Arc<dyn DemandAuthorizer>>>,
    /// The runs this process serves from memory through the `runs` verb.
    /// Created with the manager, so it exists before the latched query surface
    /// that reads it (the surface outlives the gateway construction that
    /// started it).
    hosted_runs: HostedRuns,
}

enum SessionScope {
    Standalone,
    Serving,
}

static SERVING_SESSION_OPEN: Mutex<bool> = Mutex::new(false);

fn close_serving_session(session: zenoh::Session) {
    if let Err(error) = session.close().wait() {
        tracing::warn!(%error, "serving session shutdown did not finish");
    }
    // Zenoh disables the session before waiting for its tasks. A shutdown
    // timeout must not keep an already closed session in the serving slot.
    let closed = session.is_closed();
    drop(session);
    if closed {
        *SERVING_SESSION_OPEN
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = false;
    }
}

impl NetworkManager {
    /// Create a standalone network manager for discovery or isolated tests.
    ///
    /// Does NOT open the zenoh session or start the network task - both
    /// happen lazily on demand.
    pub fn new(config: NetworkConfig) -> Self {
        Self::with_scope(config, SessionScope::Standalone)
    }

    pub(super) fn for_serving(config: NetworkConfig) -> Self {
        Self::with_scope(config, SessionScope::Serving)
    }

    fn with_scope(config: NetworkConfig, scope: SessionScope) -> Self {
        let lan_access = LanAccess::from_env();
        let inner_authorizer: Arc<dyn DemandAuthorizer> = Arc::new(AllowAllAuthorizer);
        let best_effort_topics = config
            .egress_qos
            .iter()
            .filter(|q| q.reliability == EgressReliability::BestEffort)
            .map(|q| canonical_topic(&q.topic).into_owned())
            .collect();
        let send_queues = config
            .egress_qos
            .iter()
            .filter_map(|q| {
                q.send_queue
                    .map(|n| (canonical_topic(&q.topic).into_owned(), n))
            })
            .collect();
        Self {
            config,
            scope,
            best_effort_topics,
            send_queues,
            session: OnceCell::new(),
            task: Mutex::new(TaskState {
                handle: None,
                shutdown_tx: None,
                subscriber_count: 0,
            }),
            ingress: Mutex::new(HashMap::new()),
            self_ingress: Arc::new(Mutex::new(HashSet::new())),
            announced: Mutex::new(HashMap::new()),
            identity_token: Mutex::new(None),
            reconciler: Mutex::new(BgThreadState::default()),
            demand_get: Mutex::new(BgThreadState::default()),
            query_surface: Mutex::new(None),
            query_surface_serving: Mutex::new(None),
            suppress_live_demand: Arc::new(AtomicBool::new(false)),
            suppress_ingress_token: Arc::new(AtomicBool::new(false)),
            fail_next_announce_egress: AtomicBool::new(false),
            fail_next_ingress_token: AtomicBool::new(false),
            lan_paired: Arc::new(AtomicBool::new(lan_access == LanAccess::Paired)),
            ingress_gate: Arc::new(std::sync::RwLock::new(())),
            ingress_posture: Mutex::new(()),
            retain_ingress_subscriber: AtomicBool::new(false),
            announce_gate: Arc::new(std::sync::RwLock::new(())),
            after_announce_posture_check: Mutex::new(None),
            on_announce_gate_contended: Mutex::new(None),
            after_announce_insert: Mutex::new(None),
            after_demand_authorizer_read: Arc::new(Mutex::new(None)),
            permissive_probe: Mutex::new(None),
            ingress_demand_state: Arc::new(DemandGetState::default()),
            demand_authorizer_parts: Mutex::new(DemandAuthorization {
                access: lan_access,
                inner: Arc::clone(&inner_authorizer),
                scope: None,
            }),
            lan_bridges: Mutex::new(None),
            demand_authorizer: Arc::new(Mutex::new(Arc::new(LanAccessAuthorizer::new(
                lan_access,
                inner_authorizer,
            )))),
            hosted_runs: HostedRuns::default(),
        }
    }

    /// The runs this process serves from memory through the `runs` verb. Every
    /// call returns a handle onto the same set; a run hosted through it is
    /// served by this manager's query surface until its guard drops.
    ///
    /// Only a declared query surface serves it ([`Self::has_query_surface`]). A
    /// gateway declares one when it has egress topics or an `AllowAll` policy; a
    /// deny-all, ingress-only gateway declares none, so a desk's `runs` GET to
    /// such a robot gets no reply, hosted runs included.
    pub fn hosted_runs(&self) -> HostedRuns {
        self.hosted_runs.clone()
    }

    /// Record the LAN demand bridge manager and apply the current posture.
    fn attach_lan_bridges(&self, bridges: &Arc<TopicBridgeManager>) {
        let parts = self
            .demand_authorizer_parts
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *self
            .lan_bridges
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Arc::downgrade(bridges));
        if let Err(e) = bridges.set_lan_closed(parts.access == LanAccess::Paired) {
            tracing::warn!(error = %e, "failed to apply LAN posture to bridge manager");
        }
    }

    /// Install the inner demand authorizer consulted by the LAN (zenoh) demand-grant.
    /// The configured [`LanAccess`] posture remains in front of it and can be changed
    /// with [`Self::set_lan_access`]. The default inner authorizer is the deny-nothing
    /// [`AllowAllAuthorizer`]. The live slot takes effect immediately, regardless of
    /// whether the demand paths have started. Poison-recovering.
    pub fn set_demand_authorizer(&self, authorizer: Arc<dyn DemandAuthorizer>) {
        let mut parts = self
            .demand_authorizer_parts
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        parts.inner = authorizer;
        let live = Arc::new(
            LanAccessAuthorizer::new(parts.access, Arc::clone(&parts.inner))
                .with_run_scope(parts.scope.clone()),
        );
        let mut slot = self
            .demand_authorizer
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *slot = live;
    }

    /// Mandatory producer scope stays in front of replaceable peer authorization.
    pub(crate) fn set_run_scope(&self, scope: Weak<TransportManager>) {
        let mut parts = self
            .demand_authorizer_parts
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        parts.scope = Some(scope);
        let live = LanAccessAuthorizer::new(parts.access, Arc::clone(&parts.inner))
            .with_run_scope(parts.scope.clone());
        *self
            .demand_authorizer
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Arc::new(live);
    }

    /// Set the LAN posture applied in front of the installed demand authorizer.
    /// Set it before the gateway boots: opening access later does not replay topic
    /// announces withheld while paired. A host that builds its gateway while
    /// paired and opens access afterwards replays those announces itself (the
    /// embedded Android runtime announces every registered topic when its start
    /// commits). Switching to [`LanAccess::Paired`] withdraws
    /// every retained egress-topic announce token and disables every LAN egress
    /// bridge. The bridge manager refuses LAN enables until access is opened again;
    /// reopening permits demands but does not replay withheld announces.
    /// Once this call returns with [`LanAccess::Paired`], no gateway puts another
    /// frame until access reopens: closing waits out every drive pass and egress
    /// put that started before it (after every lock here is released). After a
    /// reopen no gateway puts a frame it drained or queued before the close: the
    /// close advances the LAN access epoch, a sender drops a queued frame of an
    /// older epoch, and the next drive pass detaches every egress tap and empties
    /// every send queue. A topic whose publisher keeps history delivers that
    /// history to the fresh tap, as to any new demand. A drive pass that started
    /// before the close and drains after a reopen tags its frames with the older
    /// epoch, so they are dropped too.
    ///
    /// The posture gates ingress (LAN to local) too. Switching to
    /// [`LanAccess::Paired`] suspends every live ingress entry (see
    /// [`Self::register_ingress`]): it undeclares the entry's zenoh data
    /// subscriber and demand token and keeps its injector and counters. It then
    /// waits out every receive callback that already passed its posture check
    /// (each holds the ingress gate through re-injection), after every lock here
    /// is released. So once it returns, no frame from the zenoh LAN plane is
    /// re-injected into local iceoryx2 until access reopens. A receive callback
    /// that checks the posture after the switch, including one still in flight
    /// when this call returns, refuses its frame and counts it in
    /// [`IngressStats::lan_refused_drops`]. An entry registered while paired
    /// declares neither handle. Reopening declares both handles again for every
    /// suspended entry; a failed declaration logs a warning and the next open
    /// retries it.
    ///
    /// On the ingress side, two paths do not consult this posture. The demand
    /// GET loop ([`Self::start_demand_get_loop`]) keeps sending GETs while
    /// paired, and each GET's selector names one ingress topic it demands.
    /// [`IngressInjector::reinject_raw`] re-injects for any caller that holds an
    /// injector, the remote plane among them.
    pub fn set_lan_access(&self, access: LanAccess) {
        self.apply_lan_access(access);
    }

    fn apply_lan_access(&self, access: LanAccess) {
        let (bridges, released) = {
            // The WRITE guard wraps the flag store and the `announced`
            // clear: every in-flight announce holds a READ guard from its
            // posture check through its insert, so this waits out each one
            // before revoking; no token an announce declared can outlive
            // the close. Taken before `demand_authorizer_parts` to match
            // the announce path's lock order. A contended gate fires the
            // test hook before blocking, so a race test learns the close
            // really is waiting on the gate.
            let _announce_write = match self.announce_gate.try_write() {
                Ok(guard) => guard,
                Err(std::sync::TryLockError::Poisoned(poisoned)) => poisoned.into_inner(),
                Err(std::sync::TryLockError::WouldBlock) => {
                    let hook = self
                        .on_announce_gate_contended
                        .lock()
                        .unwrap_or_else(std::sync::PoisonError::into_inner)
                        .clone();
                    if let Some(hook) = hook {
                        hook();
                    }
                    self.announce_gate
                        .write()
                        .unwrap_or_else(std::sync::PoisonError::into_inner)
                }
            };
            let mut parts = self
                .demand_authorizer_parts
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            parts.access = access;
            self.lan_paired
                .store(access == LanAccess::Paired, Ordering::SeqCst);
            let live = Arc::new(
                LanAccessAuthorizer::new(access, Arc::clone(&parts.inner))
                    .with_run_scope(parts.scope.clone()),
            );
            {
                let mut slot = self
                    .demand_authorizer
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                *slot = live;
            }
            let bridges = self
                .lan_bridges
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .as_ref()
                .and_then(Weak::upgrade);
            if let Some(bridges) = &bridges {
                if let Err(e) = bridges.set_lan_closed(access == LanAccess::Paired) {
                    tracing::warn!(error = %e, "failed to apply LAN posture to bridge manager");
                }
            }
            if access == LanAccess::Paired {
                self.announced
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .clear();
            }
            // Ingress declarations change under the announce gate only, so a
            // zenoh declaration never runs under the authorizer parts lock.
            drop(parts);
            let released = self.apply_ingress_posture(access == LanAccess::Paired);
            (bridges, released)
        };
        drop(released);
        // Every lock above is released before these waits: a drive pass that
        // loaded `true` just before the close holds the shared guard until its
        // batch is queued, and an egress sender holds it until its put returns,
        // so the exclusive take blocks until both are done.
        // An ingress callback that read `lan_paired` before the store holds the
        // ingress gate until its frame is re-injected.
        if access == LanAccess::Paired {
            if let Some(bridges) = &bridges {
                bridges.wait_for_egress_passes();
            }
            drop(
                self.ingress_gate
                    .write()
                    .unwrap_or_else(std::sync::PoisonError::into_inner),
            );
        }
    }

    /// The LAN posture applied in front of the installed demand authorizer.
    /// Poison-recovering.
    pub fn lan_access(&self) -> LanAccess {
        self.demand_authorizer_parts
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .access
    }

    /// TEST SEAM: the current authorizer, read the SAME way the demand
    /// callbacks read it (lock + clone the live slot) - so the gateway test seams
    /// consult exactly what a [`Self::set_demand_authorizer`] installed.
    /// `#[cfg(test/test-helpers)]`.
    #[cfg(any(test, feature = "test-helpers"))]
    pub(crate) fn demand_authorizer_for_test(&self) -> Arc<dyn DemandAuthorizer> {
        self.demand_authorizer
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone()
    }

    /// Install the AllowAll-only permissive SHM probe (see
    /// [`PermissiveShmProbe`]). The gateway calls this ONCE at boot BEFORE
    /// starting the liveliness watch + demand queryable, so both demand paths
    /// capture the probe. Set-once (a repeat overwrites - one gateway per manager).
    pub(crate) fn set_permissive_probe(&self, probe: Arc<PermissiveShmProbe>) {
        let mut guard = self
            .permissive_probe
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *guard = Some(probe);
    }

    /// The installed permissive SHM probe, if any - an OWNED clone so it
    /// threads into the demand-path closures. `None` on a non-gateway manager.
    fn permissive_probe(&self) -> Option<Arc<PermissiveShmProbe>> {
        self.permissive_probe
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone()
    }

    /// Whether the PRODUCER query surface (the verb-dispatched queryable)
    /// is currently declared (Principle #3: observable state). `true` after
    /// [`Self::start_query_surface`] retains it. The gateway's
    /// `query_surface_active` reads this - the DETERMINISTIC observable that the
    /// empty-boot-plan gateway (Part B) started its demand/catalog surface (an
    /// empty deny-all/ingress-only gateway leaves it `false`).
    pub fn has_query_surface(&self) -> bool {
        self.query_surface
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .is_some()
    }

    /// Whether `topic` (canonical-keyed) has a registered network→local
    /// INGRESS bridge. The permissive SHM probe reads this for loop safety - a
    /// topic this gateway ingresses has a local SHM service that is the gateway's
    /// OWN re-injection, so serving it back out would echo-loop. Lean
    /// predicate (no stats clone); poison-recovering like [`Self::ingress_stats`].
    pub fn is_ingress_registered(&self, topic: &str) -> bool {
        let canonical = canonical_topic(topic).into_owned();
        self.ingress
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .contains_key(&canonical)
    }

    /// Whether `topic` (canonical-keyed) is in the race-free
    /// SELF-INGRESS exclusion set - the topics THIS manager network-ingresses and
    /// which the liveliness watch must therefore NEVER treat as egress candidates
    /// (the echo-loop / wrong-audience refusal). The public sibling of
    /// [`Self::is_ingress_registered`] over the `self_ingress` set (a DISTINCT set,
    /// populated at the TOP of `register_ingress` before any zenoh declaration and
    /// CLEARED on [`Self::unregister_ingress`]). Exposed
    /// (Principle #3) so a released topic's exit from the exclusion set is directly
    /// observable. Poison-recovering like [`Self::is_ingress_registered`].
    pub fn is_self_ingress(&self, topic: &str) -> bool {
        let canonical = canonical_topic(topic).into_owned();
        self.self_ingress
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .contains(&canonical)
    }

    /// TEST SEAM: the race-free self-ingress exclusion set (the topics
    /// this manager network-ingresses), for the gateway's
    /// `demand_query_grants_for_test` to feed the queryable grant decision - so a
    /// self-ingress demand GET is proven refused WITHOUT the wrong-audience
    /// `enable_bridge` warn. Production reads `self.self_ingress` directly.
    #[cfg(any(test, feature = "test-helpers"))]
    pub(crate) fn self_ingress_set_for_test(&self) -> &Arc<Mutex<HashSet<String>>> {
        &self.self_ingress
    }

    /// Get or lazily create the zenoh session.
    ///
    /// The first call opens the session (blocking). Subsequent calls return
    /// the same session. Thread-safe: concurrent callers will block until
    /// the first caller finishes initialization.
    pub fn session(&self) -> TransportResult<&zenoh::Session> {
        self.session.get_or_try_init(|| {
            let config = self.build_zenoh_config()?;
            let mut serving = match self.scope {
                SessionScope::Standalone => None,
                SessionScope::Serving => Some(
                    SERVING_SESSION_OPEN
                        .lock()
                        .unwrap_or_else(std::sync::PoisonError::into_inner),
                ),
            };
            if serving.as_deref() == Some(&true) {
                return Err(TransportError::SessionCreation {
                    reason: "this process already owns a serving session".to_owned(),
                });
            }
            let session =
                zenoh::open(config)
                    .wait()
                    .map_err(|e| TransportError::SessionCreation {
                        reason: format!("{e}"),
                    })?;
            if let Some(open) = serving.as_deref_mut() {
                *open = true;
            }
            drop(serving);
            // Operational plumbing, not an INFO lifecycle event: a plain
            // `topic list` opens/closes several ephemeral discovery + verify
            // sessions, so this rides at DEBUG (surfaced under `--verbose`) to
            // keep the `cerulion=info` default quiet. `graph run`'s genuine
            // lifecycle INFOs are unaffected.
            tracing::debug!("zenoh session opened");
            Ok(session)
        })
    }

    /// Check if the zenoh session has been created.
    pub fn is_active(&self) -> bool {
        self.session.get().is_some()
    }

    /// Orderly-close the zenoh session if one was opened.
    ///
    /// The SHORT-LIVED discovery sessions (`topic list`'s remote-topics gather
    /// and its verify-before-trust probes) drop their `NetworkManager` moments
    /// after a liveliness query - ORDERLY RESOURCE RELEASE: it tears down the
    /// session's background tasks + sockets deterministically at end of use
    /// rather than at an arbitrary `Drop` point.
    ///
    /// NOTE: this does NOT by itself silence the cosmetic `ERROR ... Unable to
    /// publish transport event: session closed` that `zenoh::api::admin` races
    /// out during teardown (verified: it still fires WITH an explicit close —
    /// it is emitted from inside zenoh's own close path). That line is
    /// suppressed at the log layer instead (the `zenoh::api::admin=off`
    /// directive in `crate::init_logging`).
    ///
    /// SCOPED TO EPHEMERAL DISCOVERY SESSIONS: the gateway's long-lived session
    /// must stay open for the whole run, so the gateway NEVER calls this - only
    /// the discovery callers do. A manager whose session was never opened is a
    /// no-op.
    pub fn close(&self) {
        if let Some(session) = self.session.get() {
            tracing::debug!("closing ephemeral discovery zenoh session (orderly teardown)");
            if let Err(e) = session.close().wait() {
                // A close error on teardown is not actionable - the session is
                // going away regardless; record it at debug and move on.
                tracing::debug!(error = %e, "zenoh session close returned an error (ignored)");
            }
        }
    }

    /// Check if the background network task is running.
    pub fn is_task_running(&self) -> bool {
        self.task.lock().unwrap().handle.is_some()
    }

    /// Number of registered network subscribers.
    pub fn network_subscriber_count(&self) -> usize {
        self.task.lock().unwrap().subscriber_count
    }

    /// Register a network subscriber. Starts the network task if this is the first.
    ///
    /// The zenoh session is lazily created if not already open.
    /// The bridge manager is passed to the network task so liveliness events
    /// can drive automatic bridge enable/disable.
    pub fn add_network_subscriber(
        &self,
        bridge_mgr: Arc<TopicBridgeManager>,
    ) -> TransportResult<()> {
        self.attach_lan_bridges(&bridge_mgr);
        // Ensure session exists before starting the task
        let session = self.session()?;

        let mut state = self.task.lock().unwrap();
        state.subscriber_count += 1;
        if state.subscriber_count == 1 && state.handle.is_none() {
            Self::start_task(
                &mut state,
                session.clone(),
                bridge_mgr,
                Arc::clone(&self.suppress_live_demand),
                // The permissive SHM probe (set at gateway boot BEFORE
                // this runs); the liveliness watch loop serves a live unregistered
                // topic through it. `None` on a non-gateway manager.
                self.permissive_probe(),
                // The self-ingress exclusion set - the watch skips
                // enable_bridge (and its refusal WARN) for a topic THIS manager
                // re-injects from the network (our own demand token echo).
                Arc::clone(&self.self_ingress),
                // The demand-authorization slot the Put arm consults.
                Arc::clone(&self.demand_authorizer),
                // The posture gate whose read guard serializes a Put arm's
                // authorizer read + bridge apply against a paired close.
                Arc::clone(&self.announce_gate),
            )?;
        }
        Ok(())
    }

    /// Unregister a network subscriber. Stops the network task if this was the last.
    pub fn remove_network_subscriber(&self) {
        let mut state = self.task.lock().unwrap();
        state.subscriber_count = state.subscriber_count.saturating_sub(1);
        if state.subscriber_count == 0 {
            Self::stop_task(&mut state);
        }
    }

    /// Access the network configuration.
    pub fn config(&self) -> &NetworkConfig {
        &self.config
    }

    /// Publish a raw Cerulion wire frame to the network via zenoh.
    ///
    /// The zenoh payload IS the wire frame VERBATIM, the 40-byte
    /// [`WireHeader`] (explicitly little-endian) already carries
    /// `schema_hash` / `sequence` / `timestamp_ns`, and the topic is the zenoh
    /// key expression (`cerulion{canonical topic}`, e.g. `/p/n/o` →
    /// `cerulion/p/n/o`). There is NO prost envelope; taking
    /// `frame` BY VALUE keeps the `Vec<u8>`→`ZBytes` hand-off zero-copy (zenoh
    /// 1.x moves an owned `Vec` into `ZBytes` without copying).
    ///
    /// This is called by publishers bridging local messages to remote
    /// subscribers, and by tests exercising the ingress path.
    ///
    /// The put's reliability is the topic's entry in
    /// [`NetworkConfig::egress_qos`] (reliable when absent); see
    /// [`Self::publish_to_network_with`].
    ///
    /// # Errors
    ///
    /// - `TransportError::Publish` if the frame is smaller than the 40-byte
    ///   wire header (cannot be a valid Cerulion frame) or the zenoh put fails
    /// - `TransportError::SessionCreation` if the session cannot be opened
    pub fn publish_to_network(&self, topic: &str, frame: Vec<u8>) -> TransportResult<()> {
        self.publish_to_network_with(topic, frame, self.egress_reliability(topic))
    }

    /// The topic's put reliability as [`Self::publish_to_network`] resolves it
    /// from [`NetworkConfig::egress_qos`].
    pub fn egress_reliability(&self, topic: &str) -> EgressReliability {
        if self
            .best_effort_topics
            .contains(canonical_topic(topic).as_ref())
        {
            EgressReliability::BestEffort
        } else {
            EgressReliability::Reliable
        }
    }

    /// The topic's declared egress send-queue bound from
    /// [`NetworkConfig::egress_qos`], or `None` when it declares none.
    pub fn egress_send_queue(&self, topic: &str) -> Option<std::num::NonZeroUsize> {
        self.send_queues
            .get(canonical_topic(topic).as_ref())
            .copied()
    }

    /// [`Self::publish_to_network`] with an explicit put reliability.
    ///
    /// `BestEffort` sets zenoh's best-effort marker on the put
    /// (`PublicationBuilder::reliability`, a zenoh `unstable` call). zenoh
    /// selects a best-effort link for the frame when the peer connection has
    /// one (a `mixed_rel` QUIC endpoint's datagram link) and the reliable link
    /// otherwise; the marker itself retransmits nothing.
    ///
    /// `Reliable` puts with zenoh's `CongestionControl::Block`, so a full zenoh
    /// transmit queue makes this call wait rather than discard the frame;
    /// `BestEffort` puts with `Drop`. A reliable call can wait as long as the
    /// link is congested, up to zenoh's `wait_before_close` (5 s by default).
    /// If the queue has not moved by then, zenoh discards the frame, closes
    /// its link to the peer, and this call still returns `Ok`. The gateway
    /// makes every put on a per-topic sender thread, so that wait does not
    /// reach its drive loop except while a LAN close waits for the put.
    ///
    /// # Errors
    ///
    /// As [`Self::publish_to_network`].
    pub fn publish_to_network_with(
        &self,
        topic: &str,
        frame: Vec<u8>,
        reliability: EgressReliability,
    ) -> TransportResult<()> {
        // Minimal outbound validation: a frame smaller than the wire header
        // cannot be a valid Cerulion frame. Matches the size shape the deleted
        // prost `from_wire_frame` enforced.
        if frame.len() < WireHeader::SIZE {
            return Err(TransportError::Publish {
                topic: topic.to_string(),
                reason: format!(
                    "wire data too small for header: {} bytes, need {}",
                    frame.len(),
                    WireHeader::SIZE
                ),
            });
        }
        let session = self.session()?;
        let key = Self::data_key(topic);
        let size_bytes = frame.len();

        let zenoh_reliability = match reliability {
            EgressReliability::Reliable => zenoh::qos::Reliability::Reliable,
            EgressReliability::BestEffort => zenoh::qos::Reliability::BestEffort,
        };
        session
            .put(&key, frame)
            .reliability(zenoh_reliability)
            .congestion_control(super::egress_send::congestion_control_for(reliability))
            .wait()
            .map_err(|e| TransportError::Publish {
                topic: topic.to_string(),
                reason: format!("zenoh put failed: {e}"),
            })?;

        tracing::trace!(
            topic = %topic,
            size_bytes,
            ?reliability,
            "published raw wire frame to network"
        );
        Ok(())
    }

    /// Register a network→local INGRESS bridge for `topic`.
    ///
    /// Declares a persistent zenoh subscriber on `data_key(topic)` whose
    /// callback validates every received raw wire frame against
    /// `expected_schema_hash` and (on success) re-injects it VERBATIM into
    /// `local_publisher` (preserving the wire `sequence` + `timestamp_ns`
    /// byte-identically - Principle #7). Also declares a liveliness token so a
    /// remote EGRESS publisher's bridge flag flips on (a live subscriber now
    /// exists for this topic - see [`crate::transport::discovery::TopicToken`]).
    ///
    /// The `local_publisher` should be minted via
    /// [`crate::transport::TransportManager::create_ingress_publisher`], which
    /// keeps it OUT of the egress bridge map (the structural loop exclusion —
    /// an ingress publisher must never itself bridge back out).
    /// This low-level compatibility seam does not create a mirror identity.
    /// Network re-injectors use [`crate::TransportManager::register_ingress_topic`]
    /// so local-scope observers can distinguish their source without attribution.
    ///
    /// # Errors
    ///
    /// - `TransportError::Internal` for an empty topic name, a poisoned
    ///   registry mutex, or a double registration (a topic already has an
    ///   ingress bridge - refused rather than leaving two silent subscribers)
    /// - `TransportError::Receive` if the zenoh subscriber cannot be declared
    /// - `TransportError::SessionCreation` if the session cannot be opened
    pub fn register_ingress(
        &self,
        topic: &str,
        expected_schema_hash: u64,
        local_publisher: CerulionPublisher,
    ) -> TransportResult<()> {
        let canonical = canonical_topic(topic).into_owned();
        let injector = IngressInjector::new(canonical, expected_schema_hash, local_publisher);
        self.register_ingress_injector(topic, injector)
    }

    pub(crate) fn register_ingress_injector(
        &self,
        topic: &str,
        injector: IngressInjector,
    ) -> TransportResult<()> {
        // Already bundled before every fallible check: data ports drop before
        // their mirror-origin marker and remote-topic lease.
        let injector = Arc::new(injector);
        let canonical = injector.topic().to_string();
        // Empty name would canonicalize to "/" - a bridge keyed by a malformed
        // name no data key can ever match (crib the bridge-registration guard).
        if topic.is_empty() {
            return Err(TransportError::Internal {
                reason: "ingress registration requires a non-empty topic name".to_string(),
            });
        }

        // Record this topic as one we INGRESS *before* declaring the
        // demand token below - so the liveliness watch (which hears our OWN
        // demand token) recognizes it as our re-injection and NEVER runs the
        // egress `enable_bridge` refusal on it (the wrong-audience WARN a
        // `topic hz`/`echo` desk would otherwise trigger). Race-free by
        // ordering: the insert is synchronous and precedes ANY zenoh
        // declaration, so the async Put the watch later hears always finds it
        // here. A stray entry on a later-failed registration is harmless (it can
        // only SUPPRESS an egress warn for a topic this machine does not
        // produce). Idempotent (HashSet) for a double-registration.
        self.self_ingress
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .insert(canonical.clone());

        // Reject a double-registration BEFORE opening the zenoh subscriber, so
        // a second call is a pure no-op on the transport (no half-registered
        // state - Principle #6).
        {
            let ingress = self.ingress.lock().map_err(|_| TransportError::Internal {
                reason: "ingress registry mutex poisoned".to_string(),
            })?;
            if ingress.contains_key(&canonical) {
                return Err(TransportError::Internal {
                    reason: format!(
                        "topic '{canonical}' already has a registered network ingress bridge"
                    ),
                });
            }
        }

        let session = self.session()?;

        // Held from the posture read through the insert: a concurrent posture
        // change either sees this entry and adjusts it, or finishes first and
        // its posture is the one read here.
        let _posture = self
            .ingress_posture
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let paired = self.lan_paired.load(Ordering::SeqCst);
        // Under `Paired` no LAN frame may reach local iceoryx2, so neither the
        // data subscriber nor the demand token is declared; opening access
        // declares both (`apply_ingress_posture`).
        let subscriber = if paired && !self.retain_ingress_subscriber.load(Ordering::Relaxed) {
            None
        } else {
            Some(self.declare_ingress_subscriber(session, &canonical, &injector)?)
        };
        let token = if paired {
            tracing::debug!(
                topic = %canonical,
                "ingress registered suspended: LAN access is paired"
            );
            None
        } else {
            self.declare_ingress_token(session, &canonical)?
        };

        let mut ingress = self.ingress.lock().map_err(|_| TransportError::Internal {
            reason: "ingress registry mutex poisoned".to_string(),
        })?;
        // Re-check under the lock (TOCTOU): if another thread registered the
        // same topic between the pre-check and here, refuse - the just-created
        // `subscriber` + `token` drop on this early return (undeclaring both),
        // so no orphaned zenoh state survives.
        if ingress.contains_key(&canonical) {
            return Err(TransportError::Internal {
                reason: format!(
                    "topic '{canonical}' already has a registered network ingress bridge"
                ),
            });
        }
        ingress.insert(
            canonical,
            IngressEntry {
                subscriber,
                token,
                suspended: paired,
                injector,
            },
        );
        Ok(())
    }

    /// Declare the zenoh data subscriber that feeds `injector`. The callback
    /// refuses and counts every frame while LAN access is paired.
    fn declare_ingress_subscriber(
        &self,
        session: &zenoh::Session,
        canonical: &str,
        injector: &Arc<IngressInjector>,
    ) -> TransportResult<zenoh::pubsub::Subscriber<()>> {
        // The validate → publish_raw → count → warn logic lives in
        // the shared `IngressInjector` (one implementation for the zenoh path
        // AND the zenoh-free desk / `cerulion_remoted` re-inject seam). The
        // injector owns the injection publisher (behind its own Mutex); an `Arc`
        // clone lives inside the callback (kept alive by the subscriber handle),
        // and the entry keeps the other `Arc` for `ingress_stats`.
        let cb_injector = Arc::clone(injector);
        let lan_paired = Arc::clone(&self.lan_paired);
        let gate = Arc::clone(&self.ingress_gate);
        session
            .declare_subscriber(Self::data_key(canonical))
            .callback(move |sample| {
                // Held through the re-injection, so closing LAN access (which
                // takes the write guard after storing `lan_paired`) waits out
                // a frame that passed the check below.
                let _pass = gate
                    .read()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                if lan_paired.load(Ordering::SeqCst) {
                    cb_injector.record_lan_refusal();
                    return;
                }
                // Re-inject VERBATIM into local iceoryx2 (Principle #7). The
                // return value is observed via `ingress_stats`; a rejected /
                // reinject-failed frame is counted + rate-latch-logged inside
                // `reinject_raw`, never a panic on the zenoh thread.
                let bytes = sample.payload().to_bytes();
                cb_injector.reinject_raw(&bytes);
            })
            .wait()
            .map_err(|e| TransportError::Receive {
                topic: canonical.to_string(),
                reason: format!("zenoh ingress subscriber creation failed: {e}"),
            })
    }

    /// Declare the liveliness DEMAND token for an ingress topic, AFTER its
    /// data subscriber (ordering is load-bearing): the token advertises "a
    /// live subscriber exists for this topic" to remote egress publishers
    /// (discovery.rs), and zenoh propagates declarations in order per session,
    /// so by the time a remote's bridge flag flips on, this side's
    /// data-subscriber interest has already propagated and the remote's FIRST
    /// bridged frame routes here (no first-frame loss window).
    ///
    /// Queryable inversion: this token is the healthy-link BELT alongside the
    /// demand GET (the gateway's [`Self::start_demand_get_loop`] pulls the same
    /// egress ON via the producer's queryable - the direction that survives a
    /// strict connect-only link where this DIALER declaration never forwards).
    /// It is SUPPRESSED only under the test seam (`suppress_ingress_token`),
    /// which isolates the GET path in the decisive e2e; production always
    /// declares it.
    fn declare_ingress_token(
        &self,
        session: &zenoh::Session,
        canonical: &str,
    ) -> TransportResult<Option<TopicToken>> {
        // TEST SEAM (fire-once): `fault_inject_ingress_token_once` fails the
        // NEXT declaration, as a broken liveliness declare would. One relaxed
        // load on the cold registration path, always `false` in production.
        if self.fail_next_ingress_token.swap(false, Ordering::Relaxed) {
            return Err(TransportError::Publish {
                topic: canonical.to_string(),
                reason: "test seam: injected ingress demand token failure \
                         (fault_inject_ingress_token_once)"
                    .to_string(),
            });
        }
        if self.suppress_ingress_token.load(Ordering::Relaxed) {
            tracing::debug!(
                topic = %canonical,
                "test seam: ingress demand token declaration suppressed"
            );
            return Ok(None);
        }
        TopicToken::declare(session, canonical).map(Some)
    }

    /// Suspend (`paired`) or redeclare every registered ingress entry's data
    /// subscriber and demand token. Runs under `ingress_posture`, so a
    /// concurrent registration either is adjusted here or reads the new
    /// posture itself. Redeclaration runs outside the registry lock (zenoh
    /// callbacks read it). Returns the handles taken out, for the caller to
    /// drop outside every lock.
    fn apply_ingress_posture(&self, paired: bool) -> Vec<IngressHandles> {
        let _posture = self
            .ingress_posture
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let retain_subscriber = self.retain_ingress_subscriber.load(Ordering::Relaxed);
        let mut released = Vec::new();
        let to_resume: Vec<(String, Arc<IngressInjector>, bool)> = {
            let mut ingress = self
                .ingress
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if paired {
                for entry in ingress.values_mut().filter(|entry| !entry.suspended) {
                    entry.suspended = true;
                    released.push(IngressHandles {
                        _token: entry.token.take(),
                        _subscriber: if retain_subscriber {
                            None
                        } else {
                            entry.subscriber.take()
                        },
                    });
                }
                return released;
            }
            // A suspended entry, or an open one whose demand token failed to
            // declare on an earlier open: declare only the missing parts.
            ingress
                .iter()
                .filter(|(_, entry)| entry.suspended || entry.token.is_none())
                .map(|(topic, entry)| {
                    (
                        topic.clone(),
                        Arc::clone(&entry.injector),
                        entry.subscriber.is_none(),
                    )
                })
                .collect()
        };
        let Some(session) = self.session.get() else {
            return released;
        };
        for (topic, injector, needs_subscriber) in to_resume {
            let subscriber = if needs_subscriber {
                match self.declare_ingress_subscriber(session, &topic, &injector) {
                    Ok(subscriber) => Some(subscriber),
                    Err(e) => {
                        tracing::warn!(
                            topic = %topic,
                            error = %e,
                            "ingress stays suspended after opening LAN access: \
                             data subscriber declaration failed"
                        );
                        continue;
                    }
                }
            } else {
                None
            };
            let token = match self.declare_ingress_token(session, &topic) {
                Ok(token) => token,
                Err(e) => {
                    tracing::warn!(
                        topic = %topic,
                        error = %e,
                        "ingress demand token declaration failed after opening LAN access; \
                         the demand GET path still requests the topic, and the next open \
                         retries the token"
                    );
                    None
                }
            };
            let mut ingress = self
                .ingress
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            match ingress.get_mut(&topic) {
                Some(entry) if Arc::ptr_eq(&entry.injector, &injector) => {
                    let mut unused = IngressHandles {
                        _token: None,
                        _subscriber: None,
                    };
                    if entry.subscriber.is_none() {
                        entry.subscriber = subscriber;
                    } else {
                        unused._subscriber = subscriber;
                    }
                    if entry.token.is_none() {
                        entry.token = token;
                    } else {
                        unused._token = token;
                    }
                    // Frames flow once the data subscriber exists; a missing
                    // token stays retryable (`token.is_none()` above).
                    if entry.subscriber.is_some() {
                        entry.suspended = false;
                    }
                    released.push(unused);
                }
                // Unregistered while the declarations ran: drop them.
                _ => released.push(IngressHandles {
                    _token: token,
                    _subscriber: subscriber,
                }),
            }
        }
        released
    }

    /// Tear down the network→local INGRESS bridge for
    /// `topic` - the inverse of [`Self::register_ingress`].
    ///
    /// Removes the topic's `IngressEntry` from the registry and drops it, which:
    ///
    /// - **undeclares the zenoh data subscriber** (`subscriber` Drop) - no more remote
    ///   frames re-inject for this topic;
    /// - **undeclares the liveliness DEMAND token** (`token` Drop) - a remote
    ///   egress publisher sees this side's subscriber-interest go away and (on a
    ///   healthy link) disables its bridge, so the frame stops crossing the network;
    /// - **releases the egress-suppressed local injection publisher** (the
    ///   `IngressInjector`'s `CerulionPublisher`, shared into the receive callback,
    ///   drops with the entry) - freeing the mirror topic's iceoryx2 publisher slot
    ///   so a later re-register can cleanly re-create the mirror.
    ///
    /// It ALSO removes the topic from the `self_ingress` exclusion
    /// set: the topic is no longer network-ingressed, so it is once again a
    /// legitimate egress candidate (a produced topic of the same name would
    /// otherwise be wrongly skipped by the liveliness watch's egress path).
    ///
    /// # NOT reversed here (the asymmetry vs `register_ingress_topic`)
    ///
    /// The manager's single liveliness WATCH task
    /// ([`crate::transport::TransportManager::start_network_bridge_watch`], started
    /// once as step 1 of `register_ingress_topic`) is deliberately **NOT** stopped:
    /// it is a latched, per-MANAGER task SHARED by every ingress topic AND the
    /// egress side (it flips remote bridge flags for produced topics too), so
    /// tearing it down on a single-topic unregister would break the machine's other
    /// bridges. The watch is stopped exactly once, by `NetworkManager::Drop`.
    ///
    /// The entry is `remove`d under the registry lock but DROPPED outside it (a
    /// zenoh undeclare can block briefly on the network thread - holding the lock
    /// across it would stall a concurrent `register_ingress` / `ingress_stats`).
    ///
    /// # Errors
    ///
    /// - [`TransportError::Internal`] for a poisoned registry mutex, or - LOUD, not
    ///   silent - if `topic` has NO registered ingress bridge (never registered, or
    ///   already unregistered): the caller asked to release something that does not
    ///   exist.
    #[must_use = "ingress unregistration result must be checked"]
    pub fn unregister_ingress(&self, topic: &str) -> TransportResult<()> {
        let canonical = canonical_topic(topic).into_owned();

        // Remove under the lock; drop the heavy entry (undeclare subscriber +
        // demand token, release the injection publisher) OUTSIDE the lock so a
        // blocking zenoh undeclare never stalls a concurrent register / stats call.
        let removed = {
            let mut ingress = self.ingress.lock().map_err(|_| TransportError::Internal {
                reason: "ingress registry mutex poisoned".to_string(),
            })?;
            ingress.remove(&canonical)
        };

        let Some(entry) = removed else {
            return Err(TransportError::Internal {
                reason: format!(
                    "topic '{canonical}' has no registered network ingress bridge to unregister: \
                     it was never registered, or it was already unregistered"
                ),
            });
        };

        // Drop OUTSIDE the ingress lock: undeclares the zenoh subscriber + demand
        // token and releases the local injection publisher (freeing the mirror
        // topic's single iceoryx2 publisher slot for a clean re-register).
        drop(entry);

        // The topic is no longer ingressed, so remove it from the
        // self-ingress exclusion set - a produced topic of this name is once again a
        // legitimate egress candidate (leaving a stale entry would wrongly suppress
        // its egress). Idempotent (HashSet::remove).
        self.self_ingress
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .remove(&canonical);

        tracing::info!(
            topic = %canonical,
            "network ingress bridge unregistered: subscriber + demand token undeclared, \
             injection publisher released"
        );
        Ok(())
    }

    /// Snapshot the ingress counters for a bridged topic (Principle
    /// #3: observable state). Returns `None` if `topic` has no registered
    /// ingress bridge. Poison-recovering: a panic while some thread held the
    /// registry lock must not turn every stats read into `None`.
    pub fn ingress_stats(&self, topic: &str) -> Option<IngressStats> {
        let canonical = canonical_topic(topic).into_owned();
        let ingress = self
            .ingress
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let entry = ingress.get(&canonical)?;
        // The counters live in the shared `IngressInjector` now - the
        // ONE `stats()` implementation backs both this and the seam's accessor.
        Some(entry.injector.stats())
    }

    /// This manager's configured robot identity, or a LOUD `Err`
    /// naming the fix - the shared gate for every announce path (a gateway
    /// announcing without an identity would mint unparseable keys, so it is
    /// refused up front, never silently degraded).
    fn require_robot_identity(&self) -> TransportResult<&str> {
        match self.config.robot_identity.as_deref() {
            Some(robot) => Ok(robot),
            None => Err(TransportError::InvalidTransportConfig {
                reason: "announcing on the network requires a robot identity, but this \
                         NetworkConfig has none; set `NetworkConfig.robot_identity` \
                         (both the gateway and `GraphConfig::network_transport_config` \
                         stamp it from the resolved hostname or the \
                         `CERULION_ROBOT_IDENTITY` override, never the graph prefix)"
                    .to_string(),
            }),
        }
    }

    /// ANNOUNCE `topic` on the network - declare + RETAIN a
    /// `cerulion_ann/{robot}{canonical topic}` liveliness token (the robot
    /// chunk is `config.robot_identity`) so a remote `topic list` query can
    /// list this machine's produced topic AND attribute it to this robot.
    /// Paired-only LAN access withholds topic tokens and returns `Ok(())`;
    /// robot-identity announcements remain available.
    ///
    /// IDEMPOTENT per canonical topic: a second call for the same topic is a
    /// no-op `Ok(())` (no duplicate token). The token is retained for the
    /// manager's lifetime and undeclared on drop (see the `announced` registry).
    /// Opens the zenoh session lazily (Principle #8) but does NOT start the
    /// network task - an announce is pure discovery presence, not a subscriber.
    ///
    /// # Errors
    ///
    /// - [`TransportError::Internal`] for an empty topic name or a poisoned
    ///   registry mutex.
    /// - [`TransportError::InvalidTransportConfig`] when `config.robot_identity`
    ///   is unset (the loud no-identity refusal - never a silent bad key).
    /// - [`TransportError::Publish`] for an invalid robot chunk (empty / `/`)
    ///   or if the liveliness token cannot be declared.
    /// - [`TransportError::SessionCreation`] if the zenoh session cannot open.
    pub fn announce_egress_topic(&self, topic: &str) -> TransportResult<()> {
        // Empty name would canonicalize to "/" - a token no query can match
        // (crib the ingress-registration guard).
        if topic.is_empty() {
            return Err(TransportError::Internal {
                reason: "egress announce requires a non-empty topic name".to_string(),
            });
        }
        // TEST SEAM (fire-once): when armed via
        // `fault_inject_announce_egress_once`, the NEXT announce fails - simulating
        // a broken zenoh session / liveliness declare so the gateway
        // runtime-topic announce-failure path is pinnable. Read-then-disarm
        // (mirrors the `fault_inject_publish_raw_after` shape): one relaxed load
        // on the cold announce path, always `false` in production.
        if self.fail_next_announce_egress.load(Ordering::Relaxed) {
            self.fail_next_announce_egress
                .store(false, Ordering::Relaxed);
            return Err(TransportError::Publish {
                topic: canonical_topic(topic).into_owned(),
                reason: "test seam: injected announce_egress_topic failure \
                         (fault_inject_announce_egress_once)"
                    .to_string(),
            });
        }
        // The announce gate's READ guard is held from the posture check
        // through the token declaration and the `announced` insert: a paired
        // switch (the WRITE side) waits for this call to finish, so a LAN
        // observer can never see a token `set_lan_access(Paired)` already
        // revoked.
        let _announce_read = lan_gate_read(&self.announce_gate);
        let canonical = canonical_topic(topic).into_owned();
        if self.lan_access() == LanAccess::Paired {
            tracing::debug!(
                topic = %canonical,
                "egress announce withheld: LAN access is paired-only"
            );
            return Ok(());
        }
        let after_posture_check = self
            .after_announce_posture_check
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        if let Some(hook) = after_posture_check {
            hook();
        }
        let robot = self.require_robot_identity()?.to_string();

        // Idempotent pre-check BEFORE opening the session / declaring a token —
        // a re-announce touches nothing on the transport.
        {
            let announced = self
                .announced
                .lock()
                .map_err(|_| TransportError::Internal {
                    reason: "announce registry mutex poisoned".to_string(),
                })?;
            if announced.contains_key(&canonical) {
                return Ok(());
            }
        }

        let producer_scope = self
            .demand_authorizer_parts
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .scope
            .clone();
        let scope = producer_scope
            .map(|weak| {
                weak.upgrade()
                    .ok_or_else(|| TransportError::Internal {
                        reason: "producer policy is unavailable".into(),
                    })?
                    .acquire_remote_topic_lease(&canonical)
            })
            .transpose()?;
        let session = self.session()?;
        let token = ScopedTopicAnnouncement {
            _token: TopicToken::announce(session, &robot, &canonical)?,
            _scope: scope,
        };

        let mut announced = self
            .announced
            .lock()
            .map_err(|_| TransportError::Internal {
                reason: "announce registry mutex poisoned".to_string(),
            })?;
        // Defense in depth under the announce gate's read guard: a paired
        // switch cannot interleave anymore, but a stale flag observed here
        // still withdraws the just-declared token rather than retaining it.
        // Reopening can never make this path remove a live token.
        if self.lan_paired.load(Ordering::SeqCst) {
            drop(announced);
            drop(token);
            tracing::debug!(
                topic = %canonical,
                "egress announce withdrawn: LAN access closed during announce"
            );
            return Ok(());
        }
        // Re-check under the lock: a competing announce may have retained a
        // token after our pre-check but before this insert.
        announced.entry(canonical).or_insert(token);
        drop(announced);
        let after_insert = self
            .after_announce_insert
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        if let Some(hook) = after_insert {
            hook();
        }
        Ok(())
    }

    /// Declare + RETAIN the BARE identity announce token
    /// (`cerulion_ann/{robot}` - robot presence, no topic suffix) so this
    /// gateway surfaces a `topic list` ROBOTS row even with ZERO egress topics
    /// (an ingress-only robot) and on mDNS-unreachable networks. Called once at
    /// gateway network boot ([`crate::transport::gateway::GatewayRuntime`]).
    ///
    /// IDEMPOTENT: at most ONE identity token per manager - a second call once
    /// a token is retained is a no-op `Ok(())` (mirrors
    /// [`Self::announce_egress_topic`]'s fast path, including the re-check
    /// under the lock). The token is retained for the manager's lifetime and
    /// undeclared on drop. Opens the zenoh session lazily; never starts the
    /// network task.
    ///
    /// # Errors
    ///
    /// - [`TransportError::Internal`] for a poisoned token mutex.
    /// - [`TransportError::InvalidTransportConfig`] when `config.robot_identity`
    ///   is unset.
    /// - [`TransportError::Publish`] for an invalid robot chunk (empty / `/`)
    ///   or if the liveliness token cannot be declared.
    /// - [`TransportError::SessionCreation`] if the zenoh session cannot open.
    pub fn announce_gateway_identity(&self) -> TransportResult<()> {
        let robot = self.require_robot_identity()?.to_string();

        // Idempotent pre-check BEFORE opening the session / declaring a token.
        {
            let identity = self
                .identity_token
                .lock()
                .map_err(|_| TransportError::Internal {
                    reason: "identity token mutex poisoned".to_string(),
                })?;
            if identity.is_some() {
                return Ok(());
            }
        }

        let session = self.session()?;
        let token = TopicToken::announce_identity(session, &robot)?;

        let mut identity = self
            .identity_token
            .lock()
            .map_err(|_| TransportError::Internal {
                reason: "identity token mutex poisoned".to_string(),
            })?;
        // Re-check under the lock (TOCTOU): a racing declarer keeps the
        // incumbent; the duplicate token drops (undeclares) at end of scope.
        if identity.is_none() {
            tracing::info!(robot = %robot, "gateway identity announce declared");
            *identity = Some(token);
        }
        Ok(())
    }

    /// Whether the bare identity announce token has been declared
    /// (Principle #3: observable state). Poison-recovering.
    pub fn has_identity_token(&self) -> bool {
        self.identity_token
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .is_some()
    }

    /// Number of retained egress-announce tokens (Principle #3:
    /// observable state). Poison-recovering. Used by the graph-build wiring
    /// pins to assert one announce per produced topic.
    pub fn announced_topic_count(&self) -> usize {
        self.announced
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .len()
    }

    /// Whether `topic` (canonical-keyed) currently has a retained
    /// egress-announce token (Principle #3). The permissive SHM probe reads this to
    /// detect a HIT whose announce previously FAILED (registered but not announced)
    /// so it can re-attempt the announce idempotently on the next demand (the probe's
    /// `heal_deferred_announce` deferred-announce heal path). Poison-recovering (crib
    /// [`Self::announced_topic_count`]).
    pub fn is_announced(&self, topic: &str) -> bool {
        let canonical = canonical_topic(topic).into_owned();
        self.announced
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .contains_key(&canonical)
    }

    /// Undeclare every retained egress-announce token whose topic is not in
    /// `keep` (topics are canonicalized before the compare), and return how
    /// many were withdrawn. The bare identity token stays.
    ///
    /// A host that restarts its gateway inside one process lifetime calls this
    /// once the next run's gateway is up: the manager outlives the gateway, so
    /// without it a remote `topic list` keeps listing the prior run's topics
    /// after they leave the new run's set. Poison-recovering.
    pub fn withdraw_announcements_except(&self, keep: &[String]) -> usize {
        // hot-path-alloc-ok: gateway restart, never per frame.
        let keep: HashSet<String> = keep
            .iter()
            .map(|topic| canonical_topic(topic).into_owned())
            .collect();
        let withdrawn: Vec<ScopedTopicAnnouncement> = {
            let mut announced = self
                .announced
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let stale: Vec<String> = announced
                .keys()
                .filter(|topic| !keep.contains(*topic))
                .cloned()
                .collect();
            stale
                .iter()
                .filter_map(|topic| announced.remove(topic))
                .collect()
        };
        // Dropped outside the lock: each drop undeclares its liveliness token.
        let count = withdrawn.len();
        drop(withdrawn);
        count
    }

    /// The canonical topic names currently announced on the network,
    /// SORTED for deterministic assertions (Principle #3). Poison-recovering.
    pub fn announced_topics(&self) -> Vec<String> {
        let announced = self
            .announced
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut topics: Vec<String> = announced.keys().cloned().collect();
        topics.sort();
        topics
    }

    /// Returns the zenoh key expression for topic data.
    ///
    /// Format: `cerulion_w2{canonical topic}`, e.g. `/p/n/o` →
    /// `cerulion_w2/p/n/o`. Canonical topic names carry a
    /// leading slash, which serves as the join separator (zenoh key
    /// expressions forbid EMPTY chunks, so the previous
    /// `format!("cerulion/data/{topic}")` shape would be an invalid key
    /// for canonical names). A raw no-slash topic is canonicalized first
    /// and therefore ALIASES its slashed twin on the wire - locally they
    /// remain distinct iceoryx2 services; only canonical graph topics are
    /// bridged in production.
    ///
    /// Wire-format version boundary: the key namespace IS the
    /// wire-frame-format version boundary. The zenoh payload is the raw
    /// Cerulion wire frame verbatim (40-byte little-endian [`WireHeader`] +
    /// payload, no envelope), so a BREAKING change to that frame format bumps
    /// this namespace: [`DATA_KEY_NAMESPACE`] carries the
    /// [`WIRE_HEADER_VERSION`] (`cerulion_w2`), and a release with the 32-byte
    /// header published under `cerulion`. The two never see each other's
    /// frames; the demand handshake (`refused:wire-header`) is what makes the
    /// mismatch loud. Additive, non-payload metadata (e.g. host/skew stamps)
    /// rides zenoh ATTACHMENTS, never the payload, so it does not touch this
    /// boundary.
    pub fn data_key(topic: &str) -> String {
        format!("{DATA_KEY_NAMESPACE}{}", canonical_topic(topic))
    }

    /// Start the background network task on a dedicated thread.
    ///
    /// The task subscribes to zenoh liveliness events on `cerulion_lv/**`
    /// and drives bridge enable/disable via the `TopicBridgeManager`:
    /// - `Put` event → `enable_bridge(topic)` (remote subscriber appeared)
    /// - `Delete` event → `disable_bridge(topic)` (remote subscriber left)
    ///
    /// Contract: demand tokens PRESENT at watch start are replayed via
    /// liveliness history (`.history(true)` on the subscriber - they arrive as
    /// the same `Put` samples), and tokens declared later arrive live. Without
    /// the history replay, a gateway (re)starting while a remote consumer's
    /// demand token is already routable would never see it - the topic would
    /// silently never egress.
    #[allow(clippy::too_many_arguments)]
    fn start_task(
        state: &mut TaskState,
        session: zenoh::Session,
        bridge_mgr: Arc<TopicBridgeManager>,
        suppress_live_demand: Arc<AtomicBool>,
        // The AllowAll-only permissive SHM probe (`None` on a non-gateway
        // manager) - the liveliness watch's Put arm serves a live unregistered
        // runtime topic through it (see `apply_live_put_demand`).
        probe: Option<Arc<PermissiveShmProbe>>,
        // Canonical topics THIS manager network-INGRESSES - a demand
        // Put for one of these is our OWN re-injection's echo, never an egress
        // candidate, so the Put arm SKIPS enable_bridge (whose deny-all/allow-list
        // refusal would otherwise WARN about the machine's own demand token).
        self_ingress: Arc<Mutex<HashSet<String>>>,
        // The demand-authorization SLOT the liveliness Put-demand arm
        // consults (locked + cloned per Put - a cold-path lock). Captured as the slot so
        // a later `set_demand_authorizer` (the account authorizer) is honored
        // live by this already-running watch. Default admits everything (byte-identical).
        demand_authorizer: Arc<Mutex<Arc<dyn DemandAuthorizer>>>,
        // The announce/LAN gate: a Put arm holds its READ guard from the
        // authorizer read through the bridge apply, so `set_lan_access(Paired)`
        // (which takes the write side) drains an in-flight Put before the
        // close returns.
        announce_gate: Arc<std::sync::RwLock<()>>,
    ) -> TransportResult<()> {
        let (tx, mut rx) = tokio::sync::broadcast::channel::<()>(1);
        state.shutdown_tx = Some(tx);

        let handle = std::thread::Builder::new()
            .name("cerulion-network".to_string())
            .spawn(move || {
                let rt = tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .expect("failed to create network runtime");

                rt.block_on(async move {
                    tracing::info!("network task started");

                    // Subscribe to liveliness events for topic discovery.
                    // `.history(true)`: replay demand tokens ALREADY live at
                    // declaration (the gateway-restart-with-a-live-viewer case)
                    // as ordinary Put samples; later tokens arrive live.
                    let liveliness_key =
                        format!("{}/**", crate::transport::discovery::liveliness_prefix());
                    let liveliness_sub = match session
                        .liveliness()
                        .declare_subscriber(&liveliness_key)
                        .history(true)
                        .await
                    {
                        Ok(sub) => sub,
                        Err(e) => {
                            tracing::error!(
                                error = %e,
                                "failed to create liveliness subscriber: bridge disabled"
                            );
                            // Fall back to just waiting for shutdown
                            let _ = rx.recv().await;
                            return;
                        }
                    };

                    tracing::debug!(
                        key = %liveliness_key,
                        "liveliness watcher active"
                    );

                    // Strip
                    // ONLY the namespace chunk - the remainder keeps its
                    // leading slash (canonical form). NOTE: `**` matches
                    // ZERO chunks, so the BARE `cerulion_lv` key (a
                    // foreign token at exactly the namespace name) DOES
                    // arrive - the starts_with('/') guard below rejects
                    // it loudly instead of feeding "" into the bridge.
                    let prefix = crate::transport::discovery::liveliness_prefix().to_string();

                    loop {
                        tokio::select! {
                            sample = liveliness_sub.recv_async() => {
                                match sample {
                                    Ok(sample) => {
                                        let key = sample.key_expr().as_str();
                                        let recovered = key
                                            .strip_prefix(&prefix)
                                            .filter(|t| t.starts_with('/'));
                                        if recovered.is_none() {
                                            tracing::warn!(
                                                key = %key,
                                                "liveliness key matched the namespace but is \
                                                 not a canonical topic; ignored"
                                            );
                                        }
                                        if let Some(topic) = recovered {
                                            // Test seam: when suppressed,
                                            // the sample is still DRAINED (received
                                            // above) but the flag flip is skipped —
                                            // simulating the strict-link failure
                                            // where subscriber interest never wakes
                                            // while the reconciler's query still
                                            // works. Production: always false.
                                            if suppress_live_demand.load(Ordering::Relaxed) {
                                                tracing::debug!(topic = %topic, kind = ?sample.kind(), "demand sample received but subscriber flip suppressed (test seam)");
                                            } else {
                                                match sample.kind() {
                                                    zenoh::sample::SampleKind::Put => {
                                                        // A demand Put for a topic THIS
                                                        // manager INGRESSES is our OWN re-injection's
                                                        // echo (register_ingress declared the demand
                                                        // token this same-session watch hears). It is
                                                        // never an egress candidate - enabling its
                                                        // bridge would be the
                                                        // re-inject→tap→egress→re-inject loop, and on a
                                                        // deny-all/ingress-only desk enable_bridge would
                                                        // REFUSE + WARN about the machine's OWN demand
                                                        // (the wrong-audience noise a `topic hz`/`echo` desk
                                                        // would otherwise trigger). Skip it. The
                                                        // load-bearing robot-side refusal - a topic the
                                                        // robot PRODUCES but did not egress-list under
                                                        // Strict - is untouched: a produced topic is
                                                        // never in this ingress set, so it still reaches
                                                        // enable_bridge and warns.
                                                        let is_self_ingress = demand_put_targets_self_ingress(&self_ingress, topic);
                                                        if is_self_ingress {
                                                            tracing::debug!(topic = %topic, "demand for our own network-ingress topic: not an egress candidate (loop exclusion); enable_bridge skipped");
                                                        } else {
                                                            let _lan_gate = lan_gate_read(&announce_gate);
                                                            let authorizer = demand_authorizer
                                                                .lock()
                                                                .unwrap_or_else(std::sync::PoisonError::into_inner)
                                                                .clone();
                                                            if let Err(e) = apply_live_put_demand(&bridge_mgr, probe.as_deref(), authorizer.as_ref(), topic) {
                                                                tracing::error!(topic = %topic, error = %e, "bridge manager poisoned; stopping liveliness watcher");
                                                                break;
                                                            }
                                                        }
                                                    }
                                                    zenoh::sample::SampleKind::Delete => {
                                                        match bridge_mgr.disable_bridge(topic) {
                                                            // Caller-owned log on the true→false edge:
                                                            // a `Delete` is a real-time subscriber departure.
                                                            Ok(true) => tracing::info!(topic = %topic, "network bridge disabled: remote subscriber left"),
                                                            Ok(false) => {}
                                                            Err(e) => {
                                                                tracing::error!(topic = %topic, error = %e, "bridge manager poisoned: stopping liveliness watcher");
                                                                break;
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                    Err(e) => {
                                        tracing::error!(error = %e, "liveliness subscriber channel closed unexpectedly: network bridge state is now frozen");
                                        break;
                                    }
                                }
                            }
                            _ = rx.recv() => {
                                tracing::info!("network task shutting down");
                                break;
                            }
                        }
                    }
                });
            })
            .map_err(|e| TransportError::SessionCreation {
                reason: format!("failed to spawn network thread: {e}"),
            })?;

        state.handle = Some(handle);
        tracing::info!("network task thread spawned");
        Ok(())
    }

    /// Stop the background network task and join the thread.
    fn stop_task(state: &mut TaskState) {
        if let Some(tx) = state.shutdown_tx.take() {
            let _ = tx.send(());
        }
        if let Some(handle) = state.handle.take() {
            let _ = handle.join();
            tracing::info!("network task stopped");
        }
    }

    /// Start the background DEMAND-RECONCILER thread - the query-shaped
    /// BELT to the liveliness subscriber's SUSPENDERS.
    ///
    /// The subscriber watch (`start_task`) is the fast path: it flips egress
    /// flags sub-ms on a healthy link. This reconciler is the BELT against a
    /// MISSED subscriber wake: it runs one bounded wildcard demand gather every
    /// `RECONCILE_INTERVAL` and reconciles the announced topics' flags against it
    /// (with `REMOVE_CONFIRM`-pass hysteresis), starting egress within ~1 s of
    /// demand on any link where the demand token crosses. It never widens egress
    /// past the allow-list (the gate lives inside
    /// [`TopicBridgeManager::enable_bridge`]).
    ///
    /// SCOPE (a property of the wire): its gather is an ACCEPTER→DIALER GET of
    /// `cerulion_lv/**` - one of the two directions that do NOT route on a strict
    /// connect-only, listen-less peer link (the real robot↔Mac case), so on THAT
    /// link the reconciler cannot observe demand and nothing egresses through it.
    /// The reconciler is therefore the belt for links where the demand token DOES
    /// cross (loopback, listener-ful peers, scouting-on meshes) plus the
    /// flap/absence-hysteresis + enable-flood guard everywhere; the strict
    /// connect-only real-link demand path is the QUERYABLE INVERSION
    /// (`start_query_surface` + `start_demand_get_loop`), which moves demand
    /// onto the two WORKING directions.
    ///
    /// The tracking guard in
    /// `apply_demand_reconcile` is PRECISELY scoped: it never touches a
    /// flag for a topic whose demand it has NEVER observed (a flag another path
    /// set stays untouched), but once it OBSERVES a topic's demand it ADOPTS
    /// lifecycle ownership of that topic - enabling it now and absence-disabling
    /// it later - even if another path enabled it first.
    ///
    /// Lifecycle mirrors `start_task`: it clones the (already-open, from the
    /// caller's prior `start_network_bridge_watch`) session into a dedicated
    /// `"cerulion-demand-reconciler"` thread and is stopped by `stop_reconciler`
    /// at [`Drop`]. IDEMPOTENT - a second call while a thread is running is a
    /// no-op `Ok(())` (one reconciler per gateway).
    ///
    /// The `pass_counter`/`enabled_counter` are the caller-owned (gateway-owned,
    /// Principle #3) observability counters the thread bumps; `announced` is the
    /// BOOT canonical announce list - the SEED of the belt's iteration set.
    ///
    /// The belt feed: the belt does not iterate a FROZEN
    /// `announced` list - each pass it refreshes that set from the bridge
    /// manager's LIVE registered set (`refresh_reconcile_topics`, monotonic-count
    /// dirty-checked), so a topic REGISTERED AT RUNTIME (the control channel
    /// / the SHM probe) is re-affirmed by the belt, not only the boot
    /// topics. `announced` is thus the SEED, not the whole story: an empty seed on
    /// a permissive gateway grows to the runtime-registered set as raw routes
    /// register.
    ///
    /// Queryable inversion: the thread ALSO runs the GET-EXPIRY sweep
    /// each pass (against `get_state`, shared with the demand queryable). After
    /// applying the liveliness reconcile it disables any GET-granted topic whose
    /// last demand GET aged past `DEMAND_TTL` AND which the liveliness gather
    /// this pass did NOT hold - the composition rule (a topic disables only when
    /// BOTH the GET path and the liveliness path release it). Expiry runs ONLY on
    /// a successful gather (a failed/frozen gather leaves the liveliness view
    /// unknown, so it never disables - the conservative arm).
    ///
    /// `start_when_empty`: when `false`, an EMPTY `announced` list skips
    /// the reconciler entirely (an ingress-only / zero-egress gateway).
    /// That is right for a NON-permissive empty gateway (it can never
    /// egress), and the gateway keeps that skip by passing `false`. But a
    /// PERMISSIVE (`AllowAll`) empty-boot-plan gateway (a generic `ros2 attach`
    /// robot whose ~90 topics are all runtime raw routes) fills its egress set at
    /// runtime and its runtime topics get demand-GET-granted through the queryable,
    /// so its GET-expiry sweep IS meaningful even with an empty announce list - the
    /// gateway passes `true` to start the thread anyway. When `true`, the thread
    /// starts with an empty `announced` SEED; the belt feed then
    /// GROWS the iteration set from the live registered set as raw routes register,
    /// so the liveliness reconcile re-affirms them too (not just the GET-expiry
    /// sweep) - the belt covers runtime topics on any link where the demand token
    /// crosses.
    ///
    /// # Errors
    ///
    /// - [`TransportError::SessionCreation`] if the session cannot open or the
    ///   reconciler thread cannot spawn.
    /// - [`TransportError::Internal`] if the reconciler state mutex is poisoned.
    pub fn start_demand_reconciler(
        &self,
        bridge_mgr: Arc<TopicBridgeManager>,
        announced: Vec<String>,
        pass_counter: Arc<AtomicU64>,
        enabled_counter: Arc<AtomicU64>,
        get_state: Arc<GetDemandState>,
        start_when_empty: bool,
    ) -> TransportResult<()> {
        self.attach_lan_bridges(&bridge_mgr);
        // Nothing to reconcile AND not permissive (an ingress-only / zero-egress
        // gateway that can never egress) - skip the thread AND its per-second query
        // entirely rather than spin a loop over an empty announce list.
        // A permissive empty-plan gateway (`start_when_empty`) starts it for
        // the GET-expiry sweep of its runtime-granted topics.
        if announced.is_empty() && !start_when_empty {
            tracing::debug!(
                "demand reconciler: no announced topics (non-permissive); reconciler \
                 not started"
            );
            return Ok(());
        }
        // Session must be reachable (the caller starts the watch first, opening
        // it); clone it into the thread like `add_network_subscriber` does.
        let session = self.session()?.clone();
        let demand_authorizer = Arc::clone(&self.demand_authorizer);

        let mut state = self
            .reconciler
            .lock()
            .map_err(|_| TransportError::Internal {
                reason: "demand reconciler state mutex poisoned".to_string(),
            })?;
        if state.handle.is_some() {
            // Already running - one reconciler per gateway (idempotent).
            return Ok(());
        }

        let (tx, mut rx) = tokio::sync::broadcast::channel::<()>(1);
        state.shutdown_tx = Some(tx);

        // Canonicalize once so the thread compares against canonical demand keys.
        // Deduplicated too, so the belt's membership check matches the
        // registered set from the first pass.
        let mut announced: Vec<String> = announced
            .iter()
            .map(|t| canonical_topic(t).into_owned())
            .collect();
        announced.sort();
        announced.dedup();
        let topic_count = announced.len();

        let handle = std::thread::Builder::new()
            .name("cerulion-demand-reconciler".to_string())
            .spawn(move || {
                // A panicking reconcile pass would kill this thread SILENTLY
                // - demand would go undiscovered on a broken-liveliness
                // link with zero signal. Arm a drop-guard at entry,
                // disarm on the clean shutdown path; on an unwind it logs one loud
                // `error!`. No auto-restart (simple-is-better) - the operator
                // restarts the gateway.
                let mut death_guard = BgThreadDeathGuard {
                    clean: false,
                    msg: "demand reconciler thread",
                };
                // Per-thread absence tracking (the sync seam owns its own).
                let mut absence: HashMap<String, u32> = HashMap::new();
                // Per-thread gather-failure latch.
                let mut gather_latch = GatherFailureLatch::default();
                // The belt's LIVE iteration set - SEEDED from the
                // boot announce list, then refreshed from the bridge manager's
                // registered set each pass (`refresh_reconcile_topics`) so a
                // RUNTIME-registered topic (control channel / SHM
                // probe) is re-affirmed by the belt, not only the boot topics.
                let mut topics: Vec<String> = announced;
                loop {
                    // Sleep FIRST (coarse belt cadence; the subscriber is the
                    // fast path), waking early on shutdown so Drop joins promptly.
                    if sleep_with_shutdown(&mut rx, RECONCILE_INTERVAL) {
                        break;
                    }
                    // Run the ONE shared pass body
                    // the sync seam also runs - refresh the belt's iteration set
                    // from the live registered set (dirty-checked), then gather +
                    // apply the liveliness reconcile + the GET-expiry sweep
                    // against the SAME demand set. Calling the shared fn rather than
                    // re-inlining the body is what makes the sync-seam
                    // tests cover THIS production line by construction (see
                    // `run_reconcile_pass_on_session`). The thread passes
                    // `Some(get_state)` so its expiry sweep runs each pass.
                    // The gate's READ guard is deliberately NOT held here:
                    // the pass blocks on Zenoh GETs (some answered by our own
                    // read-holding queryable), so holding it would deadlock
                    // against a queued write. Bridge grants are covered
                    // anyway: `set_lan_closed(true)` runs under the write
                    // guard and `enable_bridge` refuses while closed. The
                    // pass re-reads the authorizer slot AFTER its gather so a
                    // mid-gather posture change applies to this pass's grants.
                    run_reconcile_pass_on_session(
                        &session,
                        &bridge_mgr,
                        &mut topics,
                        &demand_authorizer,
                        &mut absence,
                        &pass_counter,
                        &enabled_counter,
                        &mut gather_latch,
                        Some(get_state.as_ref()),
                    );
                }
                death_guard.clean = true;
                tracing::debug!("demand reconciler thread exiting");
            })
            .map_err(|e| TransportError::SessionCreation {
                reason: format!("failed to spawn demand reconciler thread: {e}"),
            })?;

        state.handle = Some(handle);
        tracing::info!(topics = topic_count, "demand reconciler thread spawned");
        Ok(())
    }

    /// Stop one background helper thread (reconciler OR demand-get loop)
    /// and join it - the [`Self::stop_task`] shape (broadcast the shutdown, then
    /// join). The thread polls the signal every ≤50 ms, so the join is prompt.
    /// `label` names the thread in the stop breadcrumb.
    fn stop_bg_thread(state: &mut BgThreadState, label: &str) {
        // Raise the mid-pass abort BEFORE the broadcast send so a
        // thread stuck between the demand-GET pass's sequential blocking GETs
        // returns after the CURRENT GET (≤ DEMAND_GET_TIMEOUT) instead of running
        // the whole pass - the join below then completes promptly. No-op for the
        // reconciler (its `abort` is `None`).
        if let Some(flag) = &state.abort {
            flag.store(true, Ordering::Relaxed);
        }
        if let Some(tx) = state.shutdown_tx.take() {
            let _ = tx.send(());
        }
        if let Some(handle) = state.handle.take() {
            let _ = handle.join();
            tracing::debug!(thread = label, "background thread stopped");
        }
    }

    /// The unified query surface: declare + retain the gateway's SINGLE
    /// verb-dispatched QUERYABLE on `cerulion_q/{robot}/**`. A remote GET is routed
    /// by verb (`handle_query`): `demand{topic}` runs the demand path
    /// (enables the bridge - the allow-list gate INSIDE `enable_bridge` still
    /// enforces posture - records the grant, replies a synchronous ack;
    /// `get_state` is shared with the reconciler thread's expiry sweep),
    /// `catalog` replies the robot's full topic catalog built from `catalog` + the
    /// live bridge manager, `schema/{pkg}/{Type}` replies
    /// the requested type's `.msg`/YAML closure built from `schema`, `runs`
    /// replies the machine's live runs, each carrying its effective
    /// `graph.yaml` + `run.json`, gathered at serve time through `runs`, and
    /// `fires/{run_id}/{after}` replies the fires a run hosted in `runs.hosted`
    /// recorded after the cursor.
    ///
    /// IDEMPOTENT - at most ONE queryable per gateway (a second call once one is
    /// retained is a no-op `Ok(())`). Opens the session lazily. The demand verb's
    /// enable is gated by the SAME `suppress_live_demand` seam as the liveliness
    /// subscriber (both are LIVE demand paths - see the field doc).
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] when `robot_identity` is unset.
    /// - [`TransportError::Internal`] for a poisoned queryable mutex.
    /// - [`TransportError::Receive`] if the queryable cannot be declared.
    /// - [`TransportError::SessionCreation`] if the session cannot open.
    pub fn start_query_surface(
        &self,
        bridge_mgr: Arc<TopicBridgeManager>,
        get_state: Arc<GetDemandState>,
        catalog: CatalogSource,
        schema: SchemaSource,
        runs: RunSource,
    ) -> TransportResult<()> {
        self.attach_lan_bridges(&bridge_mgr);
        let robot = self.require_robot_identity()?.to_string();
        // Idempotent pre-check BEFORE opening the session / declaring.
        {
            let q = self
                .query_surface
                .lock()
                .map_err(|_| TransportError::Internal {
                    reason: "query surface mutex poisoned".to_string(),
                })?;
            if q.is_some() {
                return Ok(());
            }
        }

        let session = self.session()?;
        let key = cerulion_q::queryable_key(&robot);
        let suppress = Arc::clone(&self.suppress_live_demand);
        let cb_robot = robot.clone();
        // The permissive SHM probe (set at gateway boot before this runs);
        // the demand verb serves a live unregistered topic through it. `None` on a
        // non-gateway manager (the callback then serves registered topics only).
        let probe = self.permissive_probe();
        // The self-ingress exclusion set - the demand verb refuses a GET
        // for a topic THIS gateway ingresses (its own re-injection) WITHOUT
        // enable_bridge, so a Strict egress+ingress gateway self-querying its own
        // ingress topics never fires the wrong-audience refusal WARN. Same set the
        // liveliness watch consults.
        let self_ingress = Arc::clone(&self.self_ingress);
        // Capture the demand-authorization SLOT (not a snapshot) so a
        // later `set_demand_authorizer` - the account authorizer - is honored
        // LIVE by this already-declared queryable. The demand callback locks + clones
        // the current authorizer per GET (a cold-path lock, no cost to a healthy grant).
        let demand_authorizer = Arc::clone(&self.demand_authorizer);
        let announce_gate = Arc::clone(&self.announce_gate);
        let after_demand_authorizer_read = Arc::clone(&self.after_demand_authorizer_read);
        // Share the catalog's snapshot lock with the schema source: `replace`
        // swaps docs + snapshot under ONE critical section, so both verbs must
        // build replies under the same mutex.
        let mut schema = schema;
        schema.snapshot_lock = Arc::clone(&catalog.snapshot_lock);
        // The handles onto the EXACT maps the callback below captures —
        // cloned BEFORE the move, recorded (under the latch lock) iff THIS
        // declarer's queryable is the one kept, so `query_surface_serving_handles`
        // can never diverge from what the callback reads.
        let captured_serving = crate::transport::gateway::SchemaServingHandles::from_parts(
            Arc::clone(&catalog.topic_schemas),
            Arc::clone(&catalog.hash_names),
            Arc::clone(&schema.docs),
            Arc::clone(&catalog.snapshot_lock),
            Arc::clone(&catalog.hashes),
            Arc::clone(&catalog.boot_topics),
            // A surface started without a liveness table (a test seam)
            // serves no liveness, so a later gateway records into a table
            // nothing reads, matching what this surface serves.
            catalog.liveness.clone().unwrap_or_default(),
        );
        let queryable = session
            .declare_queryable(&key)
            .callback(move |query| {
                // Authorizer read + query reply under the gate's READ guard:
                // a query answered with the pre-close posture finishes before
                // `set_lan_access(Paired)` returns, and one that starts after
                // sees the new authorizer.
                let _lan_gate = lan_gate_read(&announce_gate);
                let authorizer = demand_authorizer
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .clone();
                if let Some(hook) = after_demand_authorizer_read
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .as_ref()
                {
                    hook();
                }
                handle_query(
                    &query,
                    &bridge_mgr,
                    &get_state,
                    &suppress,
                    &cb_robot,
                    probe.as_deref(),
                    &self_ingress,
                    authorizer.as_ref(),
                    &catalog,
                    &schema,
                    &runs,
                );
            })
            .wait()
            .map_err(|e| TransportError::Receive {
                topic: key.clone(),
                reason: format!("query surface declaration failed: {e}"),
            })?;

        let mut q = self
            .query_surface
            .lock()
            .map_err(|_| TransportError::Internal {
                reason: "query surface mutex poisoned".to_string(),
            })?;
        // Re-check under the lock (TOCTOU): a racing declarer keeps the incumbent;
        // the duplicate queryable drops (undeclares) at end of scope.
        if q.is_none() {
            tracing::info!(robot = %robot, key = %key, "query surface declared");
            *q = Some(queryable);
            // Record the kept queryable's serving captures in the SAME
            // critical section - an incumbent keeps ITS captures (this declarer's
            // duplicate drops, and so must its handles).
            *self
                .query_surface_serving
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(captured_serving);
        }
        Ok(())
    }

    /// The schema-serving handles the LATCHED query surface's callback
    /// actually reads - `None` until [`Self::start_query_surface`] commits a
    /// queryable. The surface outlives the gateway construction that started it
    /// (a partial boot can start it and then fail; a later construction's
    /// `start_query_surface` no-ops on the latch), so a caller merging serving
    /// into "what the catalog/schema verbs serve" MUST merge through these —
    /// handles taken from a later gateway object name maps the callback never
    /// reads. Cheap (`Arc`s only).
    pub fn query_surface_serving_handles(
        &self,
    ) -> Option<crate::transport::gateway::SchemaServingHandles> {
        self.query_surface_serving
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone()
    }

    /// Queryable inversion: start the DEMANDER's background demand-GET
    /// loop - every `DEMAND_GET_INTERVAL` it harvests producer identities from
    /// the announce space and GETs every registered ingress topic (explicitly per
    /// identity, else the wildcard) to pull that topic's egress ON at the
    /// producer. The GET (a dialer→accepter query) is the direction that survives
    /// a strict connect-only link where the ingress DEMAND token (a dialer
    /// declaration) never forwards.
    ///
    /// Lifecycle mirrors [`Self::start_demand_reconciler`]: a dedicated
    /// `"cerulion-demand-get"` thread stopped by `stop_bg_thread` at
    /// [`Drop`]. IDEMPOTENT - one loop per manager: a call while the loop
    /// runs leaves it on the state it started with and ignores
    /// `demand_state`. An empty `topics` set skips the thread (a pure-egress
    /// gateway has no ingress to demand).
    ///
    /// # Errors
    ///
    /// - [`TransportError::SessionCreation`] if the session cannot open or the
    ///   thread cannot spawn.
    /// - [`TransportError::Internal`] if the loop state mutex is poisoned.
    pub fn start_demand_get_loop(&self, demand_state: Arc<DemandGetState>) -> TransportResult<()> {
        // Nothing to demand (a pure-egress gateway) - skip the thread entirely.
        {
            let topics = demand_state
                .topics
                .lock()
                .map_err(|_| TransportError::Internal {
                    reason: "demand-get state topics mutex poisoned".to_string(),
                })?;
            if topics.is_empty() {
                tracing::debug!("demand-get loop: no ingress topics; loop not started");
                return Ok(());
            }
        }
        let session = self.session()?.clone();
        // Our own robot identity, so the harvest never self-demands.
        let self_identity = self.config.robot_identity.clone();

        let mut state = self
            .demand_get
            .lock()
            .map_err(|_| TransportError::Internal {
                reason: "demand-get loop state mutex poisoned".to_string(),
            })?;
        if state.handle.is_some() {
            // Already running - one loop per manager (idempotent).
            return Ok(());
        }

        let (tx, mut rx) = tokio::sync::broadcast::channel::<()>(1);
        state.shutdown_tx = Some(tx);
        // The mid-pass abort flag `stop_bg_thread` raises before the
        // broadcast, so a Drop mid-pass returns after the current blocking GET.
        let abort = Arc::new(AtomicBool::new(false));
        state.abort = Some(Arc::clone(&abort));

        let handle = std::thread::Builder::new()
            .name("cerulion-demand-get".to_string())
            .spawn(move || {
                let mut death_guard = BgThreadDeathGuard {
                    clean: false,
                    msg: "demand-get loop thread",
                };
                loop {
                    // Sleep FIRST (coarse pull cadence), waking early on shutdown.
                    if sleep_with_shutdown(&mut rx, DEMAND_GET_INTERVAL) {
                        break;
                    }
                    run_demand_get_pass_on_session(
                        &session,
                        &demand_state,
                        self_identity.as_deref(),
                        &|| abort.load(Ordering::Relaxed),
                    );
                }
                death_guard.clean = true;
                tracing::debug!("demand-get loop thread exiting");
            })
            .map_err(|e| TransportError::SessionCreation {
                reason: format!("failed to spawn demand-get loop thread: {e}"),
            })?;

        state.handle = Some(handle);
        tracing::info!("demand-get loop thread spawned");
        Ok(())
    }

    /// Register `topic` in the DYNAMIC demand-keepalive set and ensure the
    /// background demand-GET loop is running over it - the PURE-INGRESS demander's
    /// self-heal wiring (`cerulion-netd`), and a gateway's for its ingress
    /// topics at boot. A pure-ingress demander (which only ever calls
    /// [`crate::transport::TransportManager::register_ingress_topic`], never
    /// boots a gateway) calls THIS per demanded topic so the
    /// re-affirming GET keepalive runs - the dialer→accepter query that
    /// (a) crosses a strict connect-only link the demand-token declaration cannot,
    /// and (b) RE-AFFIRMS egress within one pass after a restarted robot gateway's
    /// transport reconnects (peer-mode default `connect/timeout_ms=-1` retries the
    /// endpoint forever), which is exactly the self-heal the silent black
    /// hole was missing.
    ///
    /// Idempotent: a repeat call for the same topic is a set no-op, and the loop
    /// start is start-once (a running loop reads the grown set on its next pass).
    /// The topic is canonicalized to match the demand key-space.
    ///
    /// # Errors
    ///
    /// [`TransportError::SessionCreation`] if the loop thread cannot spawn or the
    /// session cannot open (the first call opens the lazy session).
    #[must_use = "ingress demand keepalive result must be checked"]
    pub fn ensure_ingress_demand_keepalive(&self, topic: &str) -> TransportResult<()> {
        let canonical = canonical_topic(topic).into_owned();
        self.ingress_demand_state.add_topic(canonical);
        // Start-once over the SHARED dynamic set. `start_demand_get_loop` short-
        // circuits `Ok` when the loop is already running (one loop per manager),
        // and the running loop re-reads the grown topic set every pass - so the
        // newly-added topic is demanded on the very next pass without a restart.
        self.start_demand_get_loop(Arc::clone(&self.ingress_demand_state))
    }

    /// The DYNAMIC demand-keepalive set itself: the topics and counters the
    /// manager's one demand-GET loop reads once a keepalive or a gateway
    /// started it.
    pub(crate) fn ingress_demand_state(&self) -> Arc<DemandGetState> {
        Arc::clone(&self.ingress_demand_state)
    }

    /// Remove `topic` from the DYNAMIC demand-keepalive set (its mirror's
    /// last consumer left and the ingress bridge was torn down). The running loop
    /// stops GETting it on its next pass; the loop thread itself keeps running for
    /// the manager's lifetime (stopped once at Drop) so a later demand re-affirms
    /// cheaply. A topic that was never registered is a no-op.
    pub fn remove_ingress_demand_keepalive(&self, topic: &str) {
        let canonical = canonical_topic(topic).into_owned();
        self.ingress_demand_state.remove_topic(&canonical);
    }

    /// Run ONE demand-GET pass INLINE over the dynamic keepalive set - the
    /// synchronous belt the netd health watch drives when a mirror goes stale, so a
    /// restarted robot gateway is re-demanded PROMPTLY (as soon as the transport
    /// reconnects) rather than waiting up to `DEMAND_GET_INTERVAL` for the next
    /// background pass. Unlike the test-gated `demand_get_pass` seam this is a
    /// PRODUCTION seam: it delegates to the SAME pass body the background loop runs,
    /// over the SAME shared state. A no-topic set is a cheap no-op pass.
    ///
    /// `should_abort` is polled BEFORE the pass and BETWEEN GETs (the
    /// mid-pass-abort mechanism the background loop uses): the netd health watch
    /// passes its own shutdown flag so a plane drop DURING a belt pass returns after
    /// the current GET instead of blocking `HealthWatch::drop`'s join for the whole
    /// pass - a degraded regime is exactly when every GET times out FULLY (no
    /// producer answers), so an un-abortable pass would stall teardown for
    /// `≈ 300ms × topics × selectors`.
    ///
    /// # Errors
    ///
    /// [`TransportError::SessionCreation`] if the session cannot open.
    #[must_use = "ingress demand-get pass result must be checked"]
    pub fn run_ingress_demand_get_pass(
        &self,
        should_abort: &dyn Fn() -> bool,
    ) -> TransportResult<()> {
        let session = self.session()?;
        run_demand_get_pass_on_session(
            session,
            &self.ingress_demand_state,
            self.config.robot_identity.as_deref(),
            should_abort,
        );
        Ok(())
    }

    /// Observable state (Principle #3): the number of topics in the dynamic demand-keepalive
    /// set - observable state for tests + operators.
    pub fn ingress_demand_keepalive_topic_count(&self) -> usize {
        self.ingress_demand_state.topic_count()
    }

    /// SYNC SEAM: run exactly ONE reconcile pass inline (gather + apply)
    /// against caller-owned state - the deterministic, no-thread driver used by
    /// [`crate::transport::gateway::GatewayRuntime::reconcile_demand_once`]. Grabs
    /// the session and delegates to the SAME pass body the background thread runs.
    ///
    /// # Errors
    ///
    /// [`TransportError::SessionCreation`] if the session cannot open.
    #[cfg(any(test, feature = "test-helpers"))]
    pub(crate) fn reconcile_demand_pass(
        &self,
        bridge_mgr: &TopicBridgeManager,
        topics: &mut Vec<String>,
        absence: &mut HashMap<String, u32>,
        pass_counter: &AtomicU64,
        enabled_counter: &AtomicU64,
    ) -> TransportResult<()> {
        let session = self.session()?;
        // The sync seam is a deterministic single-pass test driver whose gather
        // succeeds against a live session, so it uses a per-call gather latch —
        // the persistent, regime-spanning latch
        // lives on the production background thread (`start_demand_reconciler`).
        // `run_reconcile_pass_on_session` refreshes `topics` from
        // the live registered set first (the belt feed), so this seam re-affirms a
        // runtime-registered topic exactly as the thread does.
        let mut gather_latch = GatherFailureLatch::default();
        // `None` get_state: the sync reconcile seam does NOT run the GET-expiry
        // sweep (its dedicated `get_expiry_pass` seam owns that), so it must not
        // disable a GET-granted topic as a side effect of a reconcile pass.
        run_reconcile_pass_on_session(
            session,
            bridge_mgr,
            topics,
            &self.demand_authorizer,
            absence,
            pass_counter,
            enabled_counter,
            &mut gather_latch,
            None,
        );
        Ok(())
    }

    /// TEST SEAM: set the suppress-live-demand flag (see
    /// [`Self::suppress_live_demand`]). When `true`, BOTH live producer demand
    /// paths - the liveliness subscriber AND the demand queryable - drain/respond
    /// but skip flipping flags, so a test can prove the reconciler is the sole
    /// flag-flipper on a link where live demand propagation is broken.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn set_suppress_live_demand_for_test(&self, suppress: bool) {
        self.suppress_live_demand.store(suppress, Ordering::Relaxed);
    }

    /// TEST SEAM: set the suppress-ingress-token flag (see
    /// [`Self::suppress_ingress_token`]). When `true`, [`Self::register_ingress`]
    /// skips declaring its liveliness DEMAND token, so the producer's subscriber
    /// sees no `Put` and its reconciler gathers empty - isolating the queryable-
    /// inversion GET path as the sole enabler in the decisive e2e.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn set_suppress_ingress_token_for_test(&self, suppress: bool) {
        self.suppress_ingress_token
            .store(suppress, Ordering::Relaxed);
    }

    /// TEST SEAM: keep each ingress entry's zenoh data subscriber declared
    /// while LAN access is paired (the demand token is still withheld), so a
    /// test can drive LAN frames into the receive callback and prove its
    /// posture check refuses and counts every one. Set it before registering
    /// ingress or changing the posture.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn set_retain_ingress_subscriber_for_test(&self, retain: bool) {
        self.retain_ingress_subscriber
            .store(retain, Ordering::Relaxed);
    }

    /// TEST SEAM: arm fire-once fault injection on
    /// [`Self::announce_egress_topic`] (see [`Self::fail_next_announce_egress`]).
    /// The NEXT announce call returns `TransportError::Publish` and disarms the
    /// flag. Mirrors the `fault_inject_publish_raw_after` precedent - lets the
    /// gateway `register_runtime_topic` announce-failure path be pinned WITHOUT a
    /// broken zenoh session.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn fault_inject_announce_egress_once(&self) {
        self.fail_next_announce_egress
            .store(true, Ordering::Relaxed);
    }

    /// TEST SEAM: arm fire-once fault injection on the ingress demand token
    /// declaration: the NEXT declaration fails, as a broken liveliness
    /// declare would, and disarms the flag.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn fault_inject_ingress_token_once(&self) {
        self.fail_next_ingress_token.store(true, Ordering::Relaxed);
    }

    /// TEST SEAM: whether `topic`'s ingress entry holds its demand token,
    /// or `None` when no ingress is registered for it.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn ingress_token_declared_for_test(&self, topic: &str) -> Option<bool> {
        self.ingress
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .get(canonical_topic(topic).as_ref())
            .map(|entry| entry.token.is_some())
    }

    /// TEST SEAM: install a callback after [`Self::announce_egress_topic`] passes
    /// its LAN posture check.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn set_after_announce_posture_check_for_test(
        &self,
        hook: Option<Arc<dyn Fn() + Send + Sync>>,
    ) {
        *self
            .after_announce_posture_check
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = hook;
    }

    /// TEST SEAM: install a callback fired inside [`Self::set_lan_access`]
    /// when its announce-gate write lock is contended, just before it blocks:
    /// a race test waits on it to know the close is parked on the gate.
    #[cfg(any(test, feature = "test-helpers"))]
    #[doc(hidden)]
    pub fn set_on_announce_gate_contended_for_test(
        &self,
        hook: Option<Arc<dyn Fn() + Send + Sync>>,
    ) {
        *self
            .on_announce_gate_contended
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = hook;
    }

    /// TEST SEAM: install a callback after [`Self::announce_egress_topic`]
    /// retains its token, while the announce gate's read guard is still held.
    #[cfg(any(test, feature = "test-helpers"))]
    #[doc(hidden)]
    pub fn set_after_announce_insert_for_test(&self, hook: Option<Arc<dyn Fn() + Send + Sync>>) {
        *self
            .after_announce_insert
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = hook;
    }

    /// TEST SEAM: install a callback fired inside the demand queryable right
    /// after the authorizer is read, under the announce gate's read guard.
    #[cfg(any(test, feature = "test-helpers"))]
    #[doc(hidden)]
    pub fn set_after_demand_authorizer_read_for_test(
        &self,
        hook: Option<Arc<dyn Fn() + Send + Sync>>,
    ) {
        *self
            .after_demand_authorizer_read
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = hook;
    }

    /// SYNC SEAM: run exactly ONE demand-GET pass inline (the DEMANDER
    /// side) - the deterministic, no-thread driver used by
    /// [`crate::transport::gateway::GatewayRuntime::demand_get_once`]. Delegates
    /// to the SAME pass body the background loop runs.
    ///
    /// # Errors
    ///
    /// [`TransportError::SessionCreation`] if the session cannot open.
    #[cfg(any(test, feature = "test-helpers"))]
    pub(crate) fn demand_get_pass(&self, demand_state: &DemandGetState) -> TransportResult<()> {
        let session = self.session()?;
        // The deterministic single-pass seam never aborts (no teardown
        // races a synchronous inline pass) - a never-abort closure.
        run_demand_get_pass_on_session(
            session,
            demand_state,
            self.config.robot_identity.as_deref(),
            &|| false,
        );
        Ok(())
    }

    /// SYNC SEAM: run exactly ONE GET-expiry sweep inline (the PRODUCER
    /// side) at `now` - the deterministic driver for the expiry test used by
    /// [`crate::transport::gateway::GatewayRuntime::run_get_expiry_once`]. Gathers
    /// the liveliness demand set once (like the background thread) so the
    /// composition rule can gate the expiry, then delegates to [`run_get_expiry`].
    /// A failed gather is treated as an EMPTY liveliness view (the demander is
    /// gone in the expiry scenario), so the expiry proceeds.
    ///
    /// # Errors
    ///
    /// [`TransportError::SessionCreation`] if the session cannot open.
    #[cfg(any(test, feature = "test-helpers"))]
    pub(crate) fn get_expiry_pass(
        &self,
        bridge_mgr: &TopicBridgeManager,
        get_state: &GetDemandState,
        now: Instant,
    ) -> TransportResult<()> {
        let session = self.session()?;
        let liveliness_demand =
            gather_demand_set(session, RECONCILE_GATHER_WINDOW).unwrap_or_default();
        run_get_expiry(bridge_mgr, get_state, &liveliness_demand, now);
        Ok(())
    }

    /// The zenoh `Config` this manager's session opens with.
    ///
    /// # Errors
    ///
    /// As [`Self::session`], for a config that cannot be built.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn zenoh_config_for_test(&self) -> TransportResult<zenoh::Config> {
        self.build_zenoh_config()
    }

    /// Build the zenoh `Config` from our `NetworkConfig`.
    fn build_zenoh_config(&self) -> TransportResult<zenoh::Config> {
        let mut config = zenoh::Config::default();
        let map_err = |key: &str, e: zenoh::Error| TransportError::SessionCreation {
            reason: format!("failed to set {key}: {e}"),
        };

        config
            .insert_json5("mode", self.config.mode.as_str())
            .map_err(|e| map_err("mode", e))?;
        config
            .insert_json5(
                "scouting/multicast/enabled",
                &self.config.multicast_scouting.to_string(),
            )
            .map_err(|e| map_err("scouting/multicast/enabled", e))?;
        config
            .insert_json5(
                "scouting/gossip/enabled",
                &self.config.gossip_scouting.to_string(),
            )
            .map_err(|e| map_err("scouting/gossip/enabled", e))?;

        // Explicitly set endpoints to prevent zenoh defaults from listening on random ports.
        let connect_json = serde_json::to_string(&self.config.connect_endpoints).map_err(|e| {
            TransportError::SessionCreation {
                reason: format!("failed to serialize connect endpoints: {e}"),
            }
        })?;
        config
            .insert_json5("connect/endpoints", &connect_json)
            .map_err(|e| map_err("connect/endpoints", e))?;

        // HARD-BOUND the connect phase at 1 s so a black-hole connect
        // locator never stalls an ephemeral discovery query (the 11 s `topic
        // list` stall fix). Mechanics (verified against zenoh 1.8's
        // `Runtime::connect_peers`): a POSITIVE `connect/timeout_ms` is the
        // real bound - it wraps the whole connect phase in
        // `tokio::time::timeout`; `0` would take the inline-unbounded branch
        // where each endpoint pays up to the 10 s transport open_timeout
        // SEQUENTIALLY (worse than the `-1` default, which retries dead
        // endpoints on a background connector). `connect/retry/period_init_ms:
        // 0` keeps the inline SINGLE-ATTEMPT branch per endpoint, so reachable
        // robots connect BEFORE the open returns and the gather cannot race
        // the TCP connect; `exit_on_failure: false` keeps an unreachable
        // endpoint from failing the open. Only set when the caller opted in
        // (the discovery query session); gateways/graph runs keep zenoh's
        // robust default retry semantics.
        if self.config.bounded_connect {
            config
                .insert_json5("connect/timeout_ms", "1000")
                .map_err(|e| map_err("connect/timeout_ms", e))?;
            // `connect/retry` defaults to a NONE Option, so set the whole
            // sub-object (unambiguously supported - deep-pathing into a None
            // Option is not) with `period_init_ms: 0`; the other retry fields
            // stay at their defaults.
            config
                .insert_json5("connect/retry", "{ period_init_ms: 0 }")
                .map_err(|e| map_err("connect/retry", e))?;
            config
                .insert_json5("connect/exit_on_failure", "false")
                .map_err(|e| map_err("connect/exit_on_failure", e))?;
        }

        let listen_json = serde_json::to_string(&self.config.listen_endpoints).map_err(|e| {
            TransportError::SessionCreation {
                reason: format!("failed to serialize listen endpoints: {e}"),
            }
        })?;
        config
            .insert_json5("listen/endpoints", &listen_json)
            .map_err(|e| map_err("listen/endpoints", e))?;

        match (&self.config.auth, &self.config.tls) {
            (
                Some(
                    NetworkAuth::Team(_)
                    | NetworkAuth::TeamCrossGeneration(_)
                    | NetworkAuth::TeamBundleLane(_),
                ),
                Some(_),
            ) => {
                return Err(TransportError::SessionCreation {
                    reason: "a team session takes its certificates from the team credentials, \
                             and certificate files are set as well; remove the graph tls: block \
                             or the CERULION_NETD_TLS_* settings"
                        .to_string(),
                });
            }
            (Some(NetworkAuth::Team(team)), None) => team.apply(
                &mut config,
                &self.config.listen_endpoints,
                &self.config.connect_endpoints,
                TeamSession::Data,
            )?,
            (Some(NetworkAuth::TeamCrossGeneration(team)), None) => team.apply(
                &mut config,
                &self.config.listen_endpoints,
                &self.config.connect_endpoints,
                TeamSession::Cross,
            )?,
            (Some(NetworkAuth::TeamBundleLane(team)), None) => team.apply(
                &mut config,
                &self.config.listen_endpoints,
                &self.config.connect_endpoints,
                TeamSession::BundleLane,
            )?,
            (None, Some(tls)) => apply_tls(&mut config, tls)?,
            (None, None) => {}
        }

        Ok(config)
    }
}

/// Set zenoh's `transport/link/tls/*` keys from `tls`, after
/// [`check_tls_files`](super::carrier::check_tls_files) has read each file: a
/// wrong, unreadable or non-PEM path, or a listener certificate marked
/// `CA:TRUE`, fails the session open naming the `tls.*` setting and the path,
/// rather than a `quic/` or `tls/` listener that fails inside zenoh or a
/// connect that zenoh retries in the background.
fn apply_tls(config: &mut zenoh::Config, tls: &NetworkTls) -> TransportResult<()> {
    super::carrier::check_tls_files(tls, &super::carrier::CarrierSettingNames::GRAPH)
        .map_err(|reason| TransportError::SessionCreation { reason })?;
    for (key, path) in tls.file_keys() {
        // `check_tls_files` has refused a path that is not UTF-8.
        let utf8 = path.to_string_lossy();
        let json = serde_json::to_string(&utf8).map_err(|e| TransportError::SessionCreation {
            reason: format!("failed to serialize {key}: {e}"),
        })?;
        config
            .insert_json5(key, &json)
            .map_err(|e| TransportError::SessionCreation {
                reason: format!("failed to set {key}: {e}"),
            })?;
    }
    // Pinned on rather than left to zenoh's default: the client also trusts the
    // public Web PKI roots, so without the name check any publicly issued
    // certificate for any name would be accepted.
    config
        .insert_json5("transport/link/tls/verify_name_on_connect", "true")
        .map_err(|e| TransportError::SessionCreation {
            reason: format!("failed to set transport/link/tls/verify_name_on_connect: {e}"),
        })?;
    Ok(())
}

impl Drop for NetworkManager {
    fn drop(&mut self) {
        // Tear down the ingress bridges FIRST, while the zenoh session
        // (a sibling field - it drops only after this body returns) is still
        // open: each entry's zenoh subscriber and liveliness token undeclare
        // against the live session, and the entry's LOCAL iceoryx2 injection
        // publisher drops here (releasing its ports/services) - never after
        // the session or (via `TransportManager`'s network-before-node field
        // order) the iceoryx2 node handle. Poison-recovering: a panicked
        // registrant must not abort teardown.
        {
            let ingress = self
                .ingress
                .get_mut()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let count = ingress.len();
            ingress.clear();
            if count > 0 {
                tracing::debug!(count, "network ingress bridges torn down");
            }
        }

        // Undeclare the egress-announce tokens against the live session
        // too (same ordering rationale as ingress above - the session field
        // drops only after this Drop body returns).
        {
            let announced = self
                .announced
                .get_mut()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let count = announced.len();
            announced.clear();
            if count > 0 {
                tracing::debug!(count, "network egress announces undeclared");
            }
        }

        // Undeclare the bare identity announce token against the live
        // session too (same ordering rationale as the announces above).
        {
            let identity = self
                .identity_token
                .get_mut()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if identity.take().is_some() {
                tracing::debug!("gateway identity announce undeclared");
            }
        }

        // Stop the demand reconciler + demand-get loop threads BEFORE
        // the session field drops (a leaked thread must not outlive teardown and
        // touch a closing session) - same join-before-session ordering as
        // `stop_task` below. Poison-recovering (a panicked pass must not abort
        // teardown).
        {
            let reconciler = self
                .reconciler
                .get_mut()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            Self::stop_bg_thread(reconciler, "demand-reconciler");
        }
        {
            let demand_get = self
                .demand_get
                .get_mut()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            Self::stop_bg_thread(demand_get, "demand-get");
        }

        // Undeclare the query surface against the live session (same
        // ordering rationale as the announces above).
        {
            let queryable = self
                .query_surface
                .get_mut()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if queryable.take().is_some() {
                tracing::debug!("query surface undeclared");
            }
        }

        // &mut self in Drop: access Mutex internals directly without locking
        let state = self.task.get_mut().unwrap();
        Self::stop_task(state);

        if self.session.get().is_some() {
            // Operational plumbing (see the open-side note): DEBUG, not INFO,
            // so an ephemeral discovery session's teardown is silent at the
            // `cerulion=info` CLI default.
            tracing::debug!("zenoh session closing (NetworkManager dropped)");
        }
        if !matches!(self.scope, SessionScope::Serving) {
            return;
        }
        let Some(session) = self.session.take() else {
            return;
        };
        // Zenoh's blocking close cannot run on Tokio's current-thread runtime.
        // Join the plain thread so replacement admission still follows teardown.
        if tokio::runtime::Handle::try_current().is_ok_and(|handle| {
            handle.runtime_flavor() == tokio::runtime::RuntimeFlavor::CurrentThread
        }) {
            std::thread::scope(|scope| {
                let _closer = scope.spawn(move || close_serving_session(session));
            });
        } else {
            close_serving_session(session);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct DenyLan;
    impl DemandAuthorizer for DenyLan {
        fn authorize_demand(&self, subject: &DemandSubject, _topic: &str) -> DemandDecision {
            match subject {
                DemandSubject::Lan { .. } => DemandDecision::deny("lan refused"),
                DemandSubject::Wan { .. } => DemandDecision::Allow,
            }
        }
    }

    #[test]
    fn lan_posture_stays_in_front_of_replaced_demand_authorizers() {
        struct DenyWan;

        impl DemandAuthorizer for DenyWan {
            fn authorize_demand(&self, subject: &DemandSubject, _topic: &str) -> DemandDecision {
                match subject {
                    DemandSubject::Wan { .. } => DemandDecision::deny("wan refused"),
                    DemandSubject::Lan { .. } => DemandDecision::Allow,
                }
            }
        }

        let manager = NetworkManager::new(NetworkConfig::default());
        let lan = DemandSubject::Lan { locator: None };
        let wan = DemandSubject::Wan {
            demander_key: [0; 32],
        };

        manager.set_lan_access(LanAccess::Paired);
        manager.set_demand_authorizer(Arc::new(AllowAllAuthorizer));
        let authorizer = manager.demand_authorizer_for_test();
        assert!(!authorizer.authorize_demand(&lan, "/topic").is_allowed());
        assert!(authorizer.authorize_demand(&wan, "/topic").is_allowed());

        manager.set_lan_access(LanAccess::Open);
        let authorizer = manager.demand_authorizer_for_test();
        assert!(authorizer.authorize_demand(&lan, "/topic").is_allowed());

        manager.set_lan_access(LanAccess::Paired);
        manager.set_demand_authorizer(Arc::new(DenyWan));
        let authorizer = manager.demand_authorizer_for_test();
        assert!(!authorizer.authorize_demand(&lan, "/topic").is_allowed());
        assert!(!authorizer.authorize_demand(&wan, "/topic").is_allowed());
    }

    #[test]
    fn paired_posture_revokes_live_egress_and_blocks_reenable() {
        let manager = NetworkManager::new(NetworkConfig::default());
        manager.set_lan_access(LanAccess::Open);
        let bridges = Arc::new(TopicBridgeManager::new());
        bridges.set_egress_allow_all().unwrap();
        bridges.register_topic("/topic").unwrap();
        manager.attach_lan_bridges(&bridges);

        assert!(bridges.enable_bridge("/topic").unwrap());
        manager.set_lan_access(LanAccess::Paired);
        assert!(!bridges.is_enabled("/topic").unwrap());
        assert!(!bridges.enable_bridge("/topic").unwrap());
        assert!(bridges.is_lan_closed().unwrap());

        manager.set_lan_access(LanAccess::Open);
        assert!(bridges.enable_bridge("/topic").unwrap());
        assert!(bridges.is_enabled("/topic").unwrap());
        assert!(!bridges.is_lan_closed().unwrap());
    }

    /// Closing LAN access waits out a receive callback that passed its posture
    /// check: once the paired flag is stored (so a callback that checks it now
    /// refuses its frame), the switch must NOT return while a callback holds
    /// the ingress gate's shared guard, and it must return once that drops.
    #[test]
    fn paired_switch_waits_out_a_receive_callback_holding_the_ingress_gate() {
        let manager = NetworkManager::new(NetworkConfig::default());
        manager.set_lan_access(LanAccess::Open);
        let (tx, rx) = std::sync::mpsc::channel::<()>();
        std::thread::scope(|scope| {
            // The held shared guard stands in for a callback mid re-injection.
            // It is a local of the scope closure, so a failed assert below
            // drops it while unwinding: the blocked switch then finishes, the
            // scope joins it, and the test fails instead of hanging.
            let callback = manager
                .ingress_gate
                .read()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            scope.spawn(|| {
                manager.set_lan_access(LanAccess::Paired);
                tx.send(()).unwrap();
            });
            let deadline = Instant::now() + Duration::from_secs(5);
            while !manager.lan_paired.load(Ordering::SeqCst) {
                assert!(
                    Instant::now() < deadline,
                    "the switch must store the paired flag before it waits"
                );
                std::thread::yield_now();
            }
            assert_eq!(
                rx.recv_timeout(Duration::from_millis(200)),
                Err(std::sync::mpsc::RecvTimeoutError::Timeout),
                "the switch must wait while a callback holds the ingress gate"
            );
            drop(callback);
            rx.recv_timeout(Duration::from_secs(5))
                .expect("the switch must return once the in-flight callback finishes");
        });
    }

    #[test]
    fn attach_under_paired_closes_the_bridges() {
        let manager = NetworkManager::new(NetworkConfig::default());
        manager.set_lan_access(LanAccess::Paired);
        let bridges = Arc::new(TopicBridgeManager::new());
        manager.attach_lan_bridges(&bridges);

        assert!(bridges.is_lan_closed().unwrap());
    }

    /// The reconcile belt consults the demand-authorization gate: a refused
    /// liveliness demand never enables egress, and a topic the belt enabled before
    /// the gate closed is absence-disabled after REMOVE_CONFIRM passes.
    #[test]
    fn demand_reconcile_never_enables_a_refused_demand() {
        let bridge = TopicBridgeManager::new();
        bridge.set_egress_allow_all().expect("posture");
        bridge.register_topic("/t").expect("register");
        let announced = vec!["/t".to_string()];
        let demand = HashSet::from(["/t".to_string()]);
        let mut absence = HashMap::new();
        let passes = AtomicU64::new(0);
        let enabled = AtomicU64::new(0);

        apply_demand_reconcile(
            &demand,
            &bridge,
            &announced,
            &DenyLan,
            &mut absence,
            &passes,
            &enabled,
        );
        assert!(
            !bridge.is_enabled("/t").expect("flag"),
            "a refused demand stays off"
        );
        assert_eq!(enabled.load(Ordering::Relaxed), 0);
        assert!(absence.is_empty(), "a refused demand is not tracked");

        apply_demand_reconcile(
            &demand,
            &bridge,
            &announced,
            &AllowAllAuthorizer,
            &mut absence,
            &passes,
            &enabled,
        );
        assert!(
            bridge.is_enabled("/t").expect("flag"),
            "an admitted demand enables"
        );
        assert_eq!(enabled.load(Ordering::Relaxed), 1);

        for pass in 1..=REMOVE_CONFIRM {
            assert!(
                bridge.is_enabled("/t").expect("flag"),
                "still on before pass {pass}"
            );
            apply_demand_reconcile(
                &demand,
                &bridge,
                &announced,
                &DenyLan,
                &mut absence,
                &passes,
                &enabled,
            );
        }
        assert!(
            !bridge.is_enabled("/t").expect("flag"),
            "a demand refused for REMOVE_CONFIRM passes disables egress"
        );
        assert_eq!(
            passes.load(Ordering::Relaxed),
            u64::from(REMOVE_CONFIRM) + 2
        );
    }

    /// Only `on` (trimmed, any ASCII case) enables multicast scouting; unset,
    /// empty and `off` disable it; every other value disables it and is flagged
    /// for the warning.
    #[test]
    fn classify_multicast_scouting_enables_only_on() {
        use MulticastScoutingSwitch::{Off, OffUnrecognized, On};
        assert_eq!(classify_multicast_scouting(None), Off);
        for off in ["", "   ", "off", "OFF", " Off "] {
            assert_eq!(classify_multicast_scouting(Some(off)), Off, "{off:?}");
        }
        for on in ["on", "ON", " On ", "on\n"] {
            assert_eq!(classify_multicast_scouting(Some(on)), On, "{on:?}");
        }
        for other in ["1", "true", "yes", "enabled", "onn", "o n"] {
            assert_eq!(
                classify_multicast_scouting(Some(other)),
                OffUnrecognized,
                "{other:?}"
            );
        }
    }

    /// The DYNAMIC demand-keepalive set (`DemandGetState::add_topic` /
    /// `remove_topic` / `topic_count`) grows + shrinks correctly and is idempotent.
    /// The demand-GET pass re-reads this set every pass, so this is the seam that
    /// lets a pure-ingress netd re-affirm demand for a live, growing set of mirrors.
    /// Hand oracle, no transport.
    #[test]
    fn demand_get_state_dynamic_topic_set_grows_shrinks_and_is_idempotent() {
        let state = DemandGetState::default();
        assert_eq!(state.topic_count(), 0, "fresh state is empty");

        state.add_topic("/a".to_string());
        state.add_topic("/b".to_string());
        assert_eq!(state.topic_count(), 2);

        // Idempotent add - a duplicate is a no-op (a re-demand of a live mirror).
        state.add_topic("/a".to_string());
        assert_eq!(state.topic_count(), 2, "duplicate add is a no-op");

        // Remove one; the sibling survives.
        state.remove_topic("/a");
        assert_eq!(state.topic_count(), 1);
        {
            let topics = state.topics.lock().unwrap();
            assert_eq!(&*topics, &vec!["/b".to_string()], "only /b remains");
        }

        // Removing a never-present topic is a no-op (teardown must never fail).
        state.remove_topic("/never");
        assert_eq!(state.topic_count(), 1);

        // Remove the last; empty again (a demand-GET pass over it is a cheap no-op).
        state.remove_topic("/b");
        assert_eq!(state.topic_count(), 0);
    }

    /// The netd health belt's inline
    /// demand-GET pass (`run_ingress_demand_get_pass`) THREADS its caller's abort
    /// closure through to `run_demand_get_pass_on_session` - so a plane drop
    /// mid-pass returns after the current GET instead of blocking the health
    /// thread's join for the whole (all-GETs-time-out-while-the-robot-is-down)
    /// pass. `run_demand_get_pass_on_session` checks `should_abort()` at the TOP
    /// (before the pass counter bump), so an
    /// abort-immediately closure short-circuits with ZERO passes run, while a
    /// never-abort closure runs the pass. Reverting `run_ingress_demand_get_pass`'s
    /// `should_abort` argument back to a hardcoded `&|| false`
    /// makes the abort=true case run the pass → this test FAILS.
    #[test]
    fn run_ingress_demand_get_pass_honors_the_abort_closure() {
        // Scouting-off, no-endpoint local session (hermetic, no peer). The pass's
        // top abort check runs before any GET, so no remote is needed.
        let mgr = NetworkManager::new(NetworkConfig::default());
        mgr.ingress_demand_state.add_topic("/abort".to_string());

        // Abort IMMEDIATELY → the pass body returns at its top, before the counter
        // bump. Zero passes run.
        mgr.run_ingress_demand_get_pass(&|| true)
            .expect("abort pass is Ok");
        assert_eq!(
            mgr.ingress_demand_state.pass_count(),
            0,
            "abort=true short-circuits the pass (no GETs, no counter bump)"
        );

        // Never abort → the pass runs (harvest + the topic GET; no peer ⇒ fast).
        mgr.run_ingress_demand_get_pass(&|| false)
            .expect("run pass is Ok");
        assert_eq!(
            mgr.ingress_demand_state.pass_count(),
            1,
            "abort=false runs the pass exactly once (anti-tautology: the closure is honored)"
        );
    }

    /// Oracle-vector for the liveliness-watch self-ingress skip
    /// decision ([`demand_put_targets_self_ingress`]). A demand Put for a topic
    /// THIS manager ingresses is our own re-injection's demand echo → SKIP
    /// enable_bridge (no wrong-audience refusal WARN); any other topic → do NOT
    /// skip (the genuine egress refusal path is untouched). Poison-recovering.
    /// Pure - no transport. Hand oracle, NOT a self-compare. What breaks this test:
    /// reverting the watch's `if is_self_ingress { skip }` to always calling
    /// `apply_live_put_demand` re-opens the false WARN (pinned e2e by
    /// `network_ingress_test::self_ingress_demand_is_not_refused_but_foreign_is`).
    #[test]
    fn self_ingress_skip_decision_oracle() {
        use std::collections::HashSet;
        use std::sync::Mutex;

        let set: Mutex<HashSet<String>> = Mutex::new(HashSet::new());

        // Fresh set: nothing is self-ingress (a produced topic demanded by a
        // remote must still reach enable_bridge → warn).
        assert!(
            !demand_put_targets_self_ingress(&set, "/mine"),
            "empty set: no topic is our ingress"
        );

        // After registering /mine as an ingress topic: a demand Put for /mine is
        // OUR echo → skip.
        set.lock().unwrap().insert("/mine".to_string());
        assert!(
            demand_put_targets_self_ingress(&set, "/mine"),
            "an ingressed topic's own demand echo is skipped"
        );
        // A DISTINCT foreign topic is NEVER skipped (the load-bearing genuine
        // refusal path stays live - a produced-but-unlisted topic warns).
        assert!(
            !demand_put_targets_self_ingress(&set, "/foreign"),
            "a topic we do not ingress is not skipped"
        );
        // Exact-name keyed (no prefix confusion): /mine/sub is not /mine.
        assert!(
            !demand_put_targets_self_ingress(&set, "/mine/sub"),
            "the check is exact-name, not prefix"
        );

        // Poison recovery: a poisoned set must NOT silently flip a real
        // self-ingress topic to "not ingress" (which would re-open the false
        // WARN). Poison the mutex, then re-assert the verdict survives.
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _guard = set.lock().unwrap();
            panic!("poison the self_ingress mutex");
        }));
        assert!(set.is_poisoned(), "the set is now poisoned");
        assert!(
            demand_put_targets_self_ingress(&set, "/mine"),
            "poison-recovering: an ingressed topic is STILL skipped after poison"
        );
    }

    /// The flagship gap: a RUNTIME-registered topic (a
    /// `ros2 attach` raw route) arrives over the reg-channel carrying only a
    /// `(topic, schema_hash)` - NO name - so it is absent from `topic_schemas`.
    /// The catalog must NAME it by resolving ITS hash through the `hash_names`
    /// reverse map; an unknown hash stays `None` (never a wrong name).
    /// Pure - no transport. Hand oracle.
    ///
    /// Reverting the `.or_else(|| schema_hash.and_then(..))` fold in
    /// `build_catalog_reply_from_bridge` (to a bare `topic_schemas.get(..)` lookup)
    /// leaves `/rt/widget` unnamed and fails the first assertion.
    #[test]
    fn catalog_names_runtime_topic_via_hash_reverse_map() {
        use std::collections::{HashMap, HashSet};
        use std::sync::{Arc, Mutex};

        const WIDGET_HASH: u64 = 0xC823_0001_ABCD_0001;
        let bridge = TopicBridgeManager::new();
        // Two registered topics: one runtime raw route (hash known, NO topic→name
        // binding), one whose hash is NOT in the reverse map.
        bridge
            .register_topic("/rt/widget")
            .expect("register widget");
        bridge
            .register_topic("/rt/unknown")
            .expect("register unknown");

        let catalog = CatalogSource {
            hashes: Arc::new(Mutex::new(HashMap::from([
                ("/rt/widget".to_string(), WIDGET_HASH),
                ("/rt/unknown".to_string(), 0xDEAD_BEEF_u64),
            ]))),
            boot_topics: Arc::new(Mutex::new(HashSet::new())),
            // No explicit topic→name binding for either runtime topic.
            topic_schemas: Arc::new(Mutex::new(HashMap::new())),
            // The reverse map names the widget hash; the unknown hash is absent.
            hash_names: Arc::new(Mutex::new(HashMap::from([(
                WIDGET_HASH,
                "probe_msgs/Widget".to_string(),
            )]))),
            // No transport handle in this pure serve-decision seam →
            // producer_count serves None (byte-identical to a wire without the field).
            producer_probe: None,
            liveness: None,
            liveness_clock: None,
            snapshot_lock: Arc::new(Mutex::new(())),
        };

        let reply = build_catalog_reply_from_bridge(&bridge, &catalog, "go2");
        let widget = reply
            .entries
            .iter()
            .find(|e| e.topic == "/rt/widget")
            .expect("widget entry");
        // Named via the hash reverse map (its reg-channel hash resolved).
        assert_eq!(widget.schema_name.as_deref(), Some("probe_msgs/Widget"));
        assert_eq!(widget.schema_hash, Some(WIDGET_HASH));
        assert_eq!(widget.provenance, CatalogProvenance::Runtime);
        // An unknown hash → still None (never a wrong name).
        let unknown = reply
            .entries
            .iter()
            .find(|e| e.topic == "/rt/unknown")
            .expect("unknown entry");
        assert_eq!(unknown.schema_name, None);
    }

    /// The EXPLICIT topic→name binding (a graph node
    /// OUTPUT) WINS over the hash reverse map - precedence pin. Pure. Hand oracle.
    #[test]
    fn catalog_explicit_topic_binding_wins_over_hash_reverse_map() {
        use std::collections::{HashMap, HashSet};
        use std::sync::{Arc, Mutex};

        const HASH: u64 = 0xC823_0002_0000_0002;
        let bridge = TopicBridgeManager::new();
        bridge.register_topic("/g/cam/image").expect("register");
        let catalog = CatalogSource {
            hashes: Arc::new(Mutex::new(HashMap::from([(
                "/g/cam/image".to_string(),
                HASH,
            )]))),
            boot_topics: Arc::new(Mutex::new(HashSet::new())),
            topic_schemas: Arc::new(Mutex::new(HashMap::from([(
                "/g/cam/image".to_string(),
                "sensor_msgs/Image".to_string(),
            )]))),
            // A (deliberately wrong) reverse-map entry the explicit binding must beat.
            hash_names: Arc::new(Mutex::new(HashMap::from([(
                HASH,
                "wrong/ByHash".to_string(),
            )]))),
            producer_probe: None,
            liveness: None,
            liveness_clock: None,
            snapshot_lock: Arc::new(Mutex::new(())),
        };
        let reply = build_catalog_reply_from_bridge(&bridge, &catalog, "go2");
        let entry = reply
            .entries
            .iter()
            .find(|e| e.topic == "/g/cam/image")
            .expect("image entry");
        assert_eq!(entry.schema_name.as_deref(), Some("sensor_msgs/Image"));
    }

    /// After a restart the catalog lists exactly the bridge registry: the
    /// host's `unregister_topics_except` drops the prior run's topic, and a
    /// topic registered AFTER `replace` (a runtime registration, which never
    /// passes through the serving) still lists. Pure. Hand oracle.
    #[test]
    fn a_restarted_catalog_lists_the_registry_including_later_registrations() {
        use std::collections::{BTreeMap, HashMap, HashSet};
        use std::sync::{Arc, Mutex};

        let bridge = TopicBridgeManager::new();
        bridge.register_topic("/run_one/cam").expect("register old");
        bridge.register_topic("/run_two/cam").expect("register new");

        let snapshot_lock = Arc::new(Mutex::new(()));
        let catalog = CatalogSource {
            hashes: Arc::new(Mutex::new(HashMap::new())),
            boot_topics: Arc::new(Mutex::new(HashSet::new())),
            topic_schemas: Arc::new(Mutex::new(HashMap::new())),
            hash_names: Arc::new(Mutex::new(HashMap::new())),
            producer_probe: None,
            liveness: None,
            liveness_clock: None,
            snapshot_lock: Arc::clone(&snapshot_lock),
        };
        let handles = crate::transport::gateway::SchemaServingHandles::from_parts(
            Arc::clone(&catalog.topic_schemas),
            Arc::clone(&catalog.hash_names),
            Arc::new(Mutex::new(BTreeMap::new())),
            snapshot_lock,
            Arc::clone(&catalog.hashes),
            Arc::clone(&catalog.boot_topics),
            Default::default(),
        );

        // The restart: the next run serves /run_two/cam only.
        handles.replace(&crate::transport::gateway::SchemaServing {
            served_topics: vec!["/run_two/cam".to_string()],
            ..Default::default()
        });
        bridge
            .unregister_topics_except(&["/run_two/cam".to_string()])
            .expect("unregister");
        let reply = build_catalog_reply_from_bridge(&bridge, &catalog, "go2");
        let topics: Vec<&str> = reply.entries.iter().map(|e| e.topic.as_str()).collect();
        assert_eq!(topics, ["/run_two/cam"]);
        // The restarted run's served topic is a boot topic of that run.
        assert_eq!(reply.entries[0].provenance, CatalogProvenance::Boot);

        // A runtime registration after the restart lists alongside it, and
        // only it is labelled `Runtime`.
        bridge.register_topic("/host/late").expect("register late");
        let reply = build_catalog_reply_from_bridge(&bridge, &catalog, "go2");
        let provenance: HashMap<&str, CatalogProvenance> = reply
            .entries
            .iter()
            .map(|e| (e.topic.as_str(), e.provenance))
            .collect();
        assert_eq!(
            provenance,
            HashMap::from([
                ("/run_two/cam", CatalogProvenance::Boot),
                ("/host/late", CatalogProvenance::Runtime),
            ])
        );
    }

    /// The belt's iteration set must follow a host restart that keeps the
    /// registered count: the reconciler thread outlives the prior gateway, so
    /// a run serving `/a` replaced by one serving `/b` must re-snapshot, or
    /// `/b` is never re-affirmed by the belt. Hand oracle: the set is `[/b]`
    /// after the swap, and an unchanged set in a different order is left as is.
    #[test]
    fn the_belt_set_follows_a_same_count_restart_swap() {
        let bridge = TopicBridgeManager::new();
        bridge.register_topic("/a").expect("register a");
        let mut topics = vec!["/a".to_string()];
        refresh_reconcile_topics(&bridge, &mut topics);
        assert_eq!(topics, ["/a"]);

        bridge
            .unregister_topics_except(&[])
            .expect("retire the prior run");
        bridge.register_topic("/b").expect("register b");
        refresh_reconcile_topics(&bridge, &mut topics);
        assert_eq!(topics, ["/b"]);

        bridge.register_topic("/c").expect("register c");
        let mut unsorted = vec!["/c".to_string(), "/b".to_string()];
        refresh_reconcile_topics(&bridge, &mut unsorted);
        assert_eq!(
            unsorted,
            ["/c", "/b"],
            "an unchanged set is not re-snapshotted"
        );
    }

    /// The catalog lists the bridge registry, not the served set: a
    /// schema-less topic registered before a later merge that names an
    /// explicit `served_topics` list stays listed (as `Runtime`, unnamed).
    /// Hand oracle: `/schemaless/a` registered first, then an explicit merge
    /// serving only `/explicit/b`.
    #[test]
    fn a_schema_less_topic_registered_earlier_stays_listed_after_an_explicit_merge() {
        use std::collections::{BTreeMap, HashMap, HashSet};
        use std::sync::{Arc, Mutex};

        let bridge = TopicBridgeManager::new();
        bridge
            .register_topic("/schemaless/a")
            .expect("register a schema-less topic");
        let catalog = CatalogSource {
            hashes: Arc::new(Mutex::new(HashMap::new())),
            boot_topics: Arc::new(Mutex::new(HashSet::new())),
            topic_schemas: Arc::new(Mutex::new(HashMap::new())),
            hash_names: Arc::new(Mutex::new(HashMap::new())),
            producer_probe: None,
            liveness: None,
            liveness_clock: None,
            snapshot_lock: Arc::new(Mutex::new(())),
        };
        let handles = crate::transport::gateway::SchemaServingHandles::from_parts(
            Arc::clone(&catalog.topic_schemas),
            Arc::clone(&catalog.hash_names),
            Arc::new(Mutex::new(BTreeMap::new())),
            Arc::clone(&catalog.snapshot_lock),
            Arc::clone(&catalog.hashes),
            Arc::clone(&catalog.boot_topics),
            Default::default(),
        );
        handles.merge(&crate::transport::gateway::SchemaServing {
            topic_schemas: vec![crate::transport::gateway::TopicSchema {
                topic: "/explicit/b".to_string(),
                schema_name: "std_msgs/String".to_string(),
            }],
            served_topics: vec!["/explicit/b".to_string()],
            ..Default::default()
        });
        bridge.register_topic("/explicit/b").expect("register b");

        let reply = build_catalog_reply_from_bridge(&bridge, &catalog, "go2");
        let listed: Vec<(&str, Option<&str>)> = reply
            .entries
            .iter()
            .map(|e| (e.topic.as_str(), e.schema_name.as_deref()))
            .collect();
        assert_eq!(
            listed,
            [
                ("/explicit/b", Some("std_msgs/String")),
                ("/schemaless/a", None)
            ]
        );
    }

    /// A paired machine refuses every LAN request: N refusals of one kind
    /// log ONE loud warn and count every refusal, the decade re-announces,
    /// a first refusal of another kind is loud again, and an authorized
    /// request closes the regime. Hand oracle: nine catalog refusals are one
    /// Loud and eight Suppressed (total 9); the tenth is StillFailing.
    #[test]
    fn repeated_lan_refusals_warn_once_and_count_every_refusal() {
        let paired = LanAccessAuthorizer::new(LanAccess::Paired, Arc::new(AllowAllAuthorizer));
        let decisions: Vec<RegimeDecision> = (0..9)
            .map(|_| log_lan_refusal(&paired, "catalog GET", "catalog", "paired"))
            .collect();
        let loud = decisions
            .iter()
            .filter(|d| matches!(d, RegimeDecision::Loud))
            .count();
        let suppressed = decisions
            .iter()
            .filter(|d| matches!(d, RegimeDecision::Suppressed { .. }))
            .count();
        assert_eq!((loud, suppressed), (1, 8));
        let latches = paired.lan_refusal_latches().expect("paired keeps latches");
        assert_eq!(latches.total_refusals("catalog GET"), 9);
        assert!(matches!(
            log_lan_refusal(&paired, "catalog GET", "catalog", "paired"),
            RegimeDecision::StillFailing { total: 10, .. }
        ));
        assert_eq!(
            log_lan_refusal(&paired, "schema GET", "std_msgs/String", "paired"),
            RegimeDecision::Loud
        );
        assert_eq!(latches.on_authorized("catalog GET", "catalog"), Some(8));
        // An authorizer without latches logs every refusal loudly.
        assert_eq!(
            log_lan_refusal(&AllowAllAuthorizer, "demand", "/t", "denied"),
            RegimeDecision::Loud
        );
    }

    /// Under an open posture a topic-selective inner authorizer denies one
    /// topic and allows another. An authorized demand for the allowed topic
    /// must not close the denied topic's regime: the next refusal stays a
    /// counted repeat and no recovery is reported. Only an authorized
    /// demand for the refused topic closes it. Hand oracle: refuse /denied
    /// (Loud), allow /allowed (None), refuse /denied (Suppressed 1), allow
    /// /denied (Some(1)), refuse /denied (Loud again).
    #[test]
    fn an_authorized_other_topic_does_not_close_a_denied_topics_refusal_regime() {
        struct DenyOne;
        impl DemandAuthorizer for DenyOne {
            fn authorize_demand(&self, _subject: &DemandSubject, topic: &str) -> DemandDecision {
                if topic == "/denied" {
                    DemandDecision::deny("not granted")
                } else {
                    DemandDecision::Allow
                }
            }
        }
        let open = LanAccessAuthorizer::new(LanAccess::Open, Arc::new(DenyOne));
        let lan = DemandSubject::Lan { locator: None };
        assert!(!open.authorize_demand(&lan, "/denied").is_allowed());
        assert!(open.authorize_demand(&lan, "/allowed").is_allowed());
        let latches = open.lan_refusal_latches().expect("open keeps latches");

        assert_eq!(
            log_lan_refusal(&open, "demand", "/denied", "not granted"),
            RegimeDecision::Loud
        );
        assert_eq!(latches.on_authorized("demand", "/allowed"), None);
        assert_eq!(
            log_lan_refusal(&open, "demand", "/denied", "not granted"),
            RegimeDecision::Suppressed { suppressed: 1 }
        );
        assert_eq!(latches.on_authorized("demand", "/allowed"), None);
        assert_eq!(latches.on_authorized("demand", "/denied"), Some(1));
        assert_eq!(
            log_lan_refusal(&open, "demand", "/denied", "not granted"),
            RegimeDecision::Loud
        );
        assert_eq!(latches.total_refusals("demand"), 3);
    }

    #[test]
    fn test_default_config_disables_scouting() {
        let config = NetworkConfig::default();
        assert!(!config.multicast_scouting);
        assert!(!config.gossip_scouting);
        assert!(config.connect_endpoints.is_empty());
        assert!(config.listen_endpoints.is_empty());
        assert_eq!(config.mode, ZenohMode::Peer);
        // Bounded-connect is OFF by default - only the ephemeral
        // discovery query session opts in - and no robot identity is assumed.
        assert!(!config.bounded_connect);
        assert!(config.robot_identity.is_none());
    }

    /// `bounded_connect: true` carries the
    /// THREE connect-bounding zenoh keys - `connect/timeout_ms == 1000` (the
    /// POSITIVE global timeout is the real tokio hard bound in zenoh 1.8; `0`
    /// would take the inline-unbounded branch), `connect/retry/period_init_ms
    /// == 0` (single inline attempt so reachable robots connect BEFORE the
    /// open returns), and `connect/exit_on_failure == false` - so an
    /// unroutable connect locator can never stall the session open past the
    /// bound; `false` carries NONE of them (zenoh's robust default retry).
    /// Asserted via the built zenoh `Config`'s `get_json` getters - hand
    /// oracles, never a self-compare.
    #[test]
    fn bounded_connect_sets_the_three_connect_keys_only_when_opted_in() {
        // Opted in: all three keys present with the exact bounded values (a
        // `ModeDependentValue::Unique(..)` serializes bare).
        let bounded = NetworkManager::new(NetworkConfig {
            bounded_connect: true,
            ..NetworkConfig::default()
        });
        let cfg = bounded
            .build_zenoh_config()
            .expect("bounded config must build");
        // `.ok().as_deref()` yields `Option<&str>` (the boxed zenoh error is not
        // `PartialEq`, so a bare `Result` compare would not compile).
        assert_eq!(
            cfg.get_json("connect/timeout_ms").ok().as_deref(),
            Some("1000"),
            "bounded_connect must set connect/timeout_ms=1000 (the POSITIVE \
             global timeout is the real hard bound; 0 is inline-unbounded)"
        );
        // zenoh's deep `get_json` cannot traverse into the `Option`-wrapped
        // mode-dependent retry struct (NoMatchingKey even when set) - read the
        // whole `connect/retry` object and assert on parsed JSON instead.
        let retry: serde_json::Value = serde_json::from_str(
            &cfg.get_json("connect/retry")
                .expect("bounded_connect must set the connect/retry object"),
        )
        .expect("connect/retry must be valid JSON");
        assert_eq!(
            retry["period_init_ms"],
            serde_json::json!(0),
            "bounded_connect must set connect/retry.period_init_ms=0 (single \
             inline attempt; reachable robots connect before the open returns)"
        );
        assert_eq!(
            cfg.get_json("connect/exit_on_failure").ok().as_deref(),
            Some("false"),
            "bounded_connect must set connect/exit_on_failure=false"
        );

        // Opted out (default): none of the keys is forced to the bounded value.
        // The fields are unset (schema default `null` or absent), so `get_json`
        // is Err (→ None) or `"null"` - in either case NOT the bounded value.
        let unbounded = NetworkManager::new(NetworkConfig::default());
        let cfg = unbounded
            .build_zenoh_config()
            .expect("unbounded config must build");
        assert_ne!(
            cfg.get_json("connect/timeout_ms").ok().as_deref(),
            Some("1000"),
            "the default (unbounded) config must NOT force connect/timeout_ms=1000"
        );
        // Same deep-path caveat: read the whole retry object (absent/None on
        // the default config) - it must not carry the forced zero.
        let default_retry_zeroed = cfg
            .get_json("connect/retry")
            .ok()
            .and_then(|j| serde_json::from_str::<serde_json::Value>(&j).ok())
            .is_some_and(|v| v["period_init_ms"] == serde_json::json!(0));
        assert!(
            !default_retry_zeroed,
            "the default (unbounded) config must NOT force connect/retry.period_init_ms=0"
        );
        assert_ne!(
            cfg.get_json("connect/exit_on_failure").ok().as_deref(),
            Some("false"),
            "the default (unbounded) config must NOT force connect/exit_on_failure=false"
        );
    }

    #[test]
    fn test_zenoh_mode_as_str() {
        assert_eq!(ZenohMode::Peer.as_str(), "\"peer\"");
        assert_eq!(ZenohMode::Client.as_str(), "\"client\"");
        assert_eq!(ZenohMode::Router.as_str(), "\"router\"");
    }

    #[test]
    fn test_build_zenoh_config_succeeds() {
        let mgr = NetworkManager::new(NetworkConfig::default());
        let config = mgr.build_zenoh_config();
        assert!(config.is_ok());
    }

    #[test]
    fn test_network_manager_not_active_before_session() {
        let mgr = NetworkManager::new(NetworkConfig::default());
        assert!(!mgr.is_active());
    }

    #[test]
    fn test_task_not_running_initially() {
        let mgr = NetworkManager::new(NetworkConfig::default());
        assert!(!mgr.is_task_running());
        assert_eq!(mgr.network_subscriber_count(), 0);
    }

    // -----------------------------------------------------------------------
    // Ingress-frame validation (pure oracle tests, no transport)
    // -----------------------------------------------------------------------

    /// Hand-build a raw wire frame (40-byte little-endian header + payload)
    /// exactly as an egress publisher would put it on the wire.
    fn make_frame(schema_hash: u64, seq: u32, timestamp_ns: u64, payload: &[u8]) -> Vec<u8> {
        let header = WireHeader {
            schema_hash,
            total_size: (WireHeader::SIZE + payload.len()) as u32,
            offset_table_offset: 0,
            offset_table_count: 0,
            sequence: seq,
            timestamp_ns,
            step_tag: crate::wire::StepTag::UNTAGGED,
        };
        let mut frame = vec![0u8; WireHeader::SIZE + payload.len()];
        header.write_to_buf(&mut frame[..WireHeader::SIZE]);
        frame[WireHeader::SIZE..].copy_from_slice(payload);
        frame
    }

    #[test]
    fn validate_ingress_frame_accepts_well_formed_frame() {
        let frame = make_frame(0xCAFE_BABE, 42, 5_000_000_000, &[1, 2, 3, 4]);
        let header = validate_ingress_frame(0xCAFE_BABE, &frame).expect("well-formed frame");
        // Hand oracle: the parsed header carries exactly what we stamped.
        assert_eq!(header.schema_hash, 0xCAFE_BABE);
        assert_eq!(header.sequence, 42);
        assert_eq!(header.timestamp_ns, 5_000_000_000);
        assert_eq!(header.total_size as usize, frame.len());
    }

    #[test]
    fn validate_ingress_frame_accepts_empty_payload_at_header_boundary() {
        // A header-only (40-byte) frame is valid, an empty-payload schema.
        let frame = make_frame(0x1234, 0, 0, &[]);
        assert_eq!(frame.len(), WireHeader::SIZE);
        assert!(validate_ingress_frame(0x1234, &frame).is_ok());
    }

    #[test]
    fn validate_ingress_frame_rejects_truncated_below_header() {
        assert_eq!(
            validate_ingress_frame(0x1, &[0u8; 10]),
            Err(IngressRejection::TooSmall)
        );
        // Exactly one byte short of the header is still TooSmall.
        assert_eq!(
            validate_ingress_frame(0x1, &[0u8; WireHeader::SIZE - 1]),
            Err(IngressRejection::TooSmall)
        );
    }

    #[test]
    fn validate_ingress_frame_rejects_total_size_mismatch() {
        let mut frame = make_frame(0xABCD, 7, 100, &[9, 9, 9]);
        // Corrupt total_size (header bytes 8..12) to disagree with the length.
        frame[8] = frame[8].wrapping_add(1);
        assert_eq!(
            validate_ingress_frame(0xABCD, &frame),
            Err(IngressRejection::SizeMismatch)
        );
    }

    #[test]
    fn validate_ingress_frame_rejects_schema_mismatch() {
        let frame = make_frame(0xAAAA_AAAA, 1, 1, &[5, 6, 7]);
        assert_eq!(
            validate_ingress_frame(0xBBBB_BBBB, &frame),
            Err(IngressRejection::SchemaMismatch)
        );
    }

    #[test]
    fn record_ingress_rejection_bumps_the_right_counter() {
        let counters = IngressCounters::default();
        let latch = IngressWarnLatch::default();
        // Schema mismatch → schema_mismatch_drops.
        record_ingress_rejection(&counters, &latch, "/t", IngressRejection::SchemaMismatch);
        // Every structural class → decode_errors.
        record_ingress_rejection(&counters, &latch, "/t", IngressRejection::TooSmall);
        record_ingress_rejection(&counters, &latch, "/t", IngressRejection::BadHeader);
        record_ingress_rejection(&counters, &latch, "/t", IngressRejection::SizeMismatch);
        assert_eq!(counters.schema_mismatch_drops.load(Ordering::Relaxed), 1);
        assert_eq!(counters.decode_errors.load(Ordering::Relaxed), 3);
        assert_eq!(counters.frames.load(Ordering::Relaxed), 0);
        assert_eq!(counters.reinject_failure_drops.load(Ordering::Relaxed), 0);
    }

    // -----------------------------------------------------------------------
    // Queryable inversion - pure oracle tests (no transport, no clock)
    // -----------------------------------------------------------------------

    #[test]
    fn demand_get_forgets_its_peers_once_its_last_topic_leaves() {
        // A later user of the manager's demand set (a gateway started again)
        // must not GET only the peers an earlier one learned: with no
        // identity the pass falls back to the wildcard that reaches any peer.
        let state = DemandGetState::default();
        state.add_topic("/run_one/a".to_string());
        state.add_topic("/run_one/b".to_string());
        state
            .identities
            .lock()
            .unwrap()
            .entries
            .insert("departed_desk".to_string(), 1);

        state.remove_topic("/run_one/a");
        assert_eq!(
            state.identities.lock().unwrap().entries.len(),
            1,
            "a topic is still demanded, so its peers stay"
        );

        // A pass that started its harvest before the reset finishes after it.
        let in_flight = state.identity_epoch();
        state.remove_topic("/run_one/b");
        assert!(state.identities.lock().unwrap().entries.is_empty());
        state.record_harvest(in_flight, ["departed_desk".to_string()], None, true);
        assert!(
            state.identities.lock().unwrap().entries.is_empty(),
            "a harvest of the earlier lifecycle does not refill the set"
        );
        state.add_topic("/run_two/c".to_string());
        assert_eq!(
            demand_get_selectors("/run_two/c", &state.identities.lock().unwrap().key_set()),
            vec![cerulion_q::demand_selector("*", "/run_two/c")]
        );
        // A harvest of the new lifecycle is stored, without our own name.
        state.record_harvest(
            state.identity_epoch(),
            ["new_desk".to_string(), "self".to_string()],
            Some("self"),
            true,
        );
        assert_eq!(
            state.identities.lock().unwrap().key_set(),
            BTreeSet::from(["new_desk".to_string()])
        );
    }

    /// `demand_get_selectors` - WILDCARD when no identity is
    /// harvested (reaches every producer's `cerulion_q/{robot}/**` queryable),
    /// EXPLICIT per identity once harvested (precise, deterministic sorted order),
    /// under the unified `cerulion_q/{robot}/demand{topic}` grammar. Hand oracles.
    #[test]
    fn demand_get_selectors_wildcard_then_explicit() {
        // No identities → the single-chunk wildcard fallback.
        let empty = BTreeSet::new();
        assert_eq!(
            demand_get_selectors("/utlidar/cloud", &empty),
            vec!["cerulion_q/*/demand/utlidar/cloud".to_string()]
        );
        // Harvested identities → one explicit selector each, SORTED.
        let ids: BTreeSet<String> = ["go2", "alpha"].iter().map(|s| s.to_string()).collect();
        assert_eq!(
            demand_get_selectors("/imu", &ids),
            vec![
                "cerulion_q/alpha/demand/imu".to_string(),
                "cerulion_q/go2/demand/imu".to_string(),
            ]
        );
        // A single harvested identity.
        let one: BTreeSet<String> = ["go2"].iter().map(|s| s.to_string()).collect();
        assert_eq!(
            demand_get_selectors("/t", &one),
            vec!["cerulion_q/go2/demand/t".to_string()]
        );
    }

    /// `get_expired_topics` - the composition rule. A GET-granted topic
    /// EXPIRES (is returned for disable) only when it aged past the TTL AND
    /// liveliness is NOT holding it. Fresh grants, and expired-but-liveliness-held
    /// grants, are NEVER returned. Deterministic sorted output. Hand oracle
    /// `Instant`s built by subtracting from a fixed `now`.
    #[test]
    fn get_expired_topics_composition_rule() {
        let ttl = Duration::from_secs(6);
        let now = Instant::now();
        let old = now.checked_sub(Duration::from_secs(10)).unwrap_or(now); // > ttl
        let fresh = now.checked_sub(Duration::from_secs(1)).unwrap_or(now); // < ttl

        let mut last_get: HashMap<String, Instant> = HashMap::new();
        last_get.insert("/expired_alone".to_string(), old); // expired + no liveliness → disable
        last_get.insert("/expired_held".to_string(), old); // expired BUT liveliness holds → keep
        last_get.insert("/fresh".to_string(), fresh); // within TTL → keep

        let mut liveliness: HashSet<String> = HashSet::new();
        liveliness.insert("/expired_held".to_string());

        // Only the expired-AND-liveliness-absent topic is released.
        assert_eq!(
            get_expired_topics(&last_get, &liveliness, now, ttl),
            vec!["/expired_alone".to_string()]
        );

        // With NO liveliness holding, BOTH expired topics release (sorted).
        assert_eq!(
            get_expired_topics(&last_get, &HashSet::new(), now, ttl),
            vec!["/expired_alone".to_string(), "/expired_held".to_string()]
        );

        // A wholly-fresh map releases nothing.
        let mut fresh_only: HashMap<String, Instant> = HashMap::new();
        fresh_only.insert("/a".to_string(), fresh);
        assert!(get_expired_topics(&fresh_only, &HashSet::new(), now, ttl).is_empty());
    }

    /// `GetDemandState` counters + keepalive map - a grant stamps the
    /// topic (granted_topics reflects it) and bumps the grant tally; a refusal
    /// bumps only the refusal tally (never a keepalive - a refused topic must not
    /// hold egress state).
    #[test]
    fn get_demand_state_records_grants_and_refusals() {
        let state = GetDemandState::default();
        assert_eq!(state.grant_count(), 0);
        assert!(state.granted_topics().is_empty());

        // Grants are stamped under a caller-held `last_get` guard via
        // `record_grant_locked`. Counter + keepalive semantics hold as for a
        // one-shot grant (3 grants, 2 distinct topics, re-grant
        // refreshes the stamp without adding a topic).
        {
            let mut last = state
                .last_get
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            state.record_grant_locked(&mut last, "/a");
            state.record_grant_locked(&mut last, "/b");
            state.record_grant_locked(&mut last, "/a"); // re-grant refreshes, no new topic
        }
        assert_eq!(state.grant_count(), 3);
        assert_eq!(
            state.granted_topics(),
            vec!["/a".to_string(), "/b".to_string()]
        );

        state.record_refusal();
        assert_eq!(state.refusal_count(), 1);
        // A refusal never adds a keepalive.
        assert_eq!(
            state.granted_topics(),
            vec!["/a".to_string(), "/b".to_string()]
        );
    }

    /// ACK payloads are the three distinct control tokens the demander
    /// distinguishes.
    #[test]
    fn demand_ack_constants_are_distinct() {
        assert_eq!(ACK_ENABLED, b"enabled/w2");
        assert_eq!(LEGACY_ACK_ENABLED, b"enabled");
        assert_eq!(ACK_REFUSED, b"refused");
        assert_eq!(ACK_REFUSED_WIRE_HEADER, b"refused:wire-header");
        assert_ne!(ACK_ENABLED, LEGACY_ACK_ENABLED);
        assert_ne!(ACK_ENABLED, ACK_REFUSED);
        assert_ne!(ACK_ENABLED, ACK_REFUSED_WIRE_HEADER);
        assert_ne!(ACK_REFUSED, ACK_REFUSED_WIRE_HEADER);
    }

    /// The demand GET payload is the wire header version as two little-endian
    /// bytes; no payload reads as version 1 (a demander older than the
    /// handshake); any other length reads as no version.
    #[test]
    fn demand_payload_states_the_wire_header_version_and_absence_means_version_1() {
        assert_eq!(demand_get_payload(), [0x02, 0x00]);
        assert_eq!(demand_payload_wire_header_version(None), Some(1));
        assert_eq!(
            demand_payload_wire_header_version(Some(&[0x01, 0x00])),
            Some(1)
        );
        assert_eq!(
            demand_payload_wire_header_version(Some(&[0x02, 0x00])),
            Some(2)
        );
        assert_eq!(
            demand_payload_wire_header_version(Some(&[0x34, 0x12])),
            Some(0x1234)
        );
        assert_eq!(demand_payload_wire_header_version(Some(&[])), None);
        assert_eq!(demand_payload_wire_header_version(Some(&[0x01])), None);
        assert_eq!(
            demand_payload_wire_header_version(Some(&[0x01, 0x00, 0x00])),
            None
        );
        // Our own payload always passes our own gate.
        assert_eq!(
            demand_payload_wire_header_version(Some(&demand_get_payload())),
            Some(WIRE_HEADER_VERSION)
        );
    }

    /// The producer's wire header gate: a matching version passes without
    /// counting; a different, absent (version 1) or unreadable version is
    /// refused with `refused:wire-header`, counted every time, and loud on the
    /// first refusal of each (stated version, topic). A passing GET comes from
    /// another peer and re-arms nothing. It never grants.
    #[tracing_test::traced_test]
    #[test]
    fn a_demand_from_a_different_wire_header_version_is_refused_counted_and_loud_once() {
        let state = GetDemandState::default();
        assert_eq!(state.wire_header_gate("/a", Some(&[0x02, 0x00])), None);
        assert_eq!(state.wire_header_refusal_count(), 0);

        // A demander older than the handshake sends no payload: version 1.
        assert_eq!(
            state.wire_header_gate("/a", None),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        for _ in 0..2 {
            assert_eq!(
                state.wire_header_gate("/a", Some(&[0x63, 0x00])),
                Some(ACK_REFUSED_WIRE_HEADER)
            );
        }
        assert_eq!(
            state.wire_header_gate("/a", Some(&[0x02])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(state.wire_header_refusal_count(), 4);
        assert!(state.granted_topics().is_empty(), "a refusal never grants");
        assert_eq!(state.grant_count(), 0);
        assert_eq!(
            state.refusal_count(),
            0,
            "a distinct counter from the allow list's"
        );

        // A passing GET (another peer) does not re-arm version 99 on `/a`; the
        // same version on another topic is its own key and loud.
        assert_eq!(state.wire_header_gate("/a", Some(&[0x02, 0x00])), None);
        assert_eq!(
            state.wire_header_gate("/a", Some(&[0x63, 0x00])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(
            state.wire_header_gate("/b", Some(&[0x63, 0x00])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(state.wire_header_refusal_count(), 6);
        logs_assert(|lines: &[&str]| {
            let loud = lines
                .iter()
                .filter(|l| {
                    l.contains("WARN") && l.contains("demand REFUSED: the demanding machine")
                })
                .count();
            // (1, /a), (99, /a), (unreadable, /a), (99, /b).
            match loud {
                4 => Ok(()),
                n => Err(format!("expected 4 loud refusals (one per key), got {n}")),
            }
        });
    }

    /// The producer's stored wire header latch keys, in table order.
    fn producer_latch_keys(state: &GetDemandState) -> Vec<(Option<u16>, String)> {
        state
            .wire_header_latches
            .lock()
            .unwrap()
            .by_key
            .keys()
            .cloned()
            .collect()
    }

    /// The topic oracles for the key-part length limit: 256 bytes is kept,
    /// 257 bytes is refused.
    fn latch_topic_at_and_over_the_limit() -> (String, String) {
        let topic_at = format!("/{}", "t".repeat(255));
        let topic_over = format!("/{}", "t".repeat(256));
        assert_eq!(topic_at.len(), 256);
        assert_eq!(topic_over.len(), 257);
        (topic_at, topic_over)
    }

    /// Steps 1 to 4 against the producer gate, each refusal arm once
    /// with an overlong topic and once at the limit.
    fn drive_producer_latch_bounds(state: &GetDemandState, topic_at: &str, topic_over: &str) {
        // Step 1: version 99 on an overlong topic is refused and counted,
        // and no key is stored.
        assert_eq!(
            state.wire_header_gate(topic_over, Some(&[0x63, 0x00])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(state.wire_header_refusal_count(), 1);
        assert_eq!(state.wire_header_refusal_latch_overlong_count(), 1);
        assert!(producer_latch_keys(state).is_empty());

        // Step 2: the same version on a topic at the limit keeps its own latch.
        assert_eq!(
            state.wire_header_gate(topic_at, Some(&[0x63, 0x00])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(state.wire_header_refusal_count(), 2);
        assert_eq!(state.wire_header_refusal_latch_overlong_count(), 1);
        assert_eq!(
            producer_latch_keys(state),
            vec![(Some(99), topic_at.to_string())]
        );

        // Step 3: the version 1 arm and the unreadable arm with an overlong
        // topic are each counted and store nothing.
        assert_eq!(
            state.wire_header_gate(topic_over, None),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(state.wire_header_refusal_count(), 3);
        assert_eq!(state.wire_header_refusal_latch_overlong_count(), 2);
        assert_eq!(
            state.wire_header_gate(topic_over, Some(&[0x02])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(state.wire_header_refusal_count(), 4);
        assert_eq!(state.wire_header_refusal_latch_overlong_count(), 3);
        assert_eq!(producer_latch_keys(state).len(), 1);

        // Step 4: a passing GET on an overlong topic counts and stores nothing.
        assert_eq!(
            state.wire_header_gate(topic_over, Some(&[0x02, 0x00])),
            None
        );
        assert_eq!(state.wire_header_refusal_count(), 4);
        assert_eq!(state.wire_header_refusal_latch_overlong_count(), 3);
        assert_eq!(producer_latch_keys(state).len(), 1);
        assert_eq!(state.grant_count(), 0);
        assert_eq!(state.refusal_count(), 0);
        assert!(state.granted_topics().is_empty());
    }

    /// The producer's wire header latch table stores no topic longer than
    /// 256 bytes: such a refusal is counted as overlong and reported through
    /// the shared overflow latch (loud once, then repeats), while a topic of
    /// 256 bytes keeps its own latch. The refusal ack is unchanged.
    #[tracing_test::traced_test]
    #[test]
    fn the_producer_wire_header_latch_refuses_an_overlong_topic_and_keeps_one_at_the_limit() {
        let (topic_at, topic_over) = latch_topic_at_and_over_the_limit();
        let state = GetDemandState::default();
        drive_producer_latch_bounds(&state, &topic_at, &topic_over);
        const REPEAT: &str = "demand GET refused for a wire header version mismatch (repeat)";
        logs_assert(|lines: &[&str]| {
            // The repeats are `debug!`, compiled out of a release build:
            // counted through the level gate, and pinned never loud.
            crate::testing::never_loud(lines, REPEAT)?;
            let loud = lines
                .iter()
                .filter(|l| {
                    l.contains("WARN") && l.contains("demand REFUSED: the demanding machine")
                })
                .count();
            let repeats = lines
                .iter()
                .filter(|l| l.contains("DEBUG") && l.contains(REPEAT))
                .count();
            // Loud: step 1 (overflow latch) and step 2 (own key). Repeats:
            // the two step 3 refusals on the shared overflow latch.
            let expected = (2, crate::testing::debug_lines_expected(2));
            if (loud, repeats) == expected {
                Ok(())
            } else {
                Err(format!(
                    "expected (loud, repeats) {expected:?}, got {:?}",
                    (loud, repeats)
                ))
            }
        });
    }

    /// Two fresh producer states driven by the same refusals read the same
    /// counters and the same stored keys, equal to the hand-written oracle.
    #[test]
    fn the_producer_wire_header_latch_bounds_read_the_same_on_two_runs() {
        let (topic_at, topic_over) = latch_topic_at_and_over_the_limit();
        let run = || {
            let state = GetDemandState::default();
            drive_producer_latch_bounds(&state, &topic_at, &topic_over);
            (
                state.wire_header_refusal_count(),
                state.wire_header_refusal_latch_overlong_count(),
                producer_latch_keys(&state),
            )
        };
        let first = run();
        let second = run();
        assert_eq!(first, second);
        assert_eq!(first, (4, 3, vec![(Some(99), topic_at.clone())]));
    }

    /// The topic length limit counts bytes, not characters: 128 two-byte
    /// characters (256 bytes) keep their own latch, and one more byte
    /// (257 bytes in 129 characters) is refused as overlong.
    #[test]
    fn the_producer_wire_header_latch_measures_a_multibyte_topic_in_bytes() {
        let topic_at = "\u{e9}".repeat(128);
        let topic_over = format!("/{}", "\u{e9}".repeat(128));
        assert_eq!((topic_at.len(), topic_at.chars().count()), (256, 128));
        assert_eq!((topic_over.len(), topic_over.chars().count()), (257, 129));
        let state = GetDemandState::default();
        assert_eq!(
            state.wire_header_gate(&topic_over, Some(&[0x63, 0x00])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(
            state.wire_header_gate(&topic_at, Some(&[0x63, 0x00])),
            Some(ACK_REFUSED_WIRE_HEADER)
        );
        assert_eq!(state.wire_header_refusal_count(), 2);
        assert_eq!(state.wire_header_refusal_latch_overlong_count(), 1);
        assert_eq!(producer_latch_keys(&state), vec![(Some(99), topic_at)]);
    }

    /// The demander tallies each ack class into its own counter.
    #[tracing_test::traced_test]
    #[test]
    fn the_demander_counts_each_ack_class_and_warns_once_on_a_wire_header_refusal() {
        let state = DemandGetState::default();
        state.record_ack("go2", "/a", ACK_ENABLED);
        state.record_ack("go2", "/a", ACK_REFUSED);
        state.record_ack("go2", "/a", ACK_REFUSED_WIRE_HEADER);
        state.record_ack("go2", "/a", ACK_REFUSED_WIRE_HEADER);
        // A producer older than the handshake grants with the bare token.
        state.record_ack("go2", "/a", LEGACY_ACK_ENABLED);
        state.record_ack("go2", "/a", b"something-newer");
        assert_eq!(state.enabled_ack_count(), 1);
        assert_eq!(state.refused_ack_count(), 1);
        assert_eq!(state.wire_header_refused_ack_count(), 3);
        logs_assert(|lines: &[&str]| {
            let loud = lines
                .iter()
                .filter(|l| {
                    l.contains("WARN") && l.contains("demand REFUSED by the producing machine")
                })
                .count();
            match loud {
                1 => Ok(()),
                n => Err(format!("expected 1 loud refusal, got {n}")),
            }
        });
    }

    /// The demander's stored wire header latch keys, in table order.
    fn demander_latch_keys(state: &DemandGetState) -> Vec<(String, String)> {
        state
            .wire_header_latches
            .lock()
            .unwrap()
            .by_key
            .keys()
            .cloned()
            .collect()
    }

    /// Steps 1 to 7 against the demander, every ack arm with an overlong
    /// peer or topic and one refusal with both parts at the limit.
    fn drive_demander_latch_bounds(
        state: &DemandGetState,
        peer_at: &str,
        peer_over: &str,
        topic_at: &str,
        topic_over: &str,
    ) {
        // Step 1: an overlong peer is counted on both limits, stores nothing.
        state.record_ack(peer_over, "/a", ACK_REFUSED_WIRE_HEADER);
        assert_eq!(state.wire_header_refused_ack_count(), 1);
        assert_eq!(state.ack_peer_overlong_count(), 1);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 1);
        assert!(demander_latch_keys(state).is_empty());
        assert!(state.ack_peers().is_empty());

        // Step 2: an overlong topic still names its peer, but stores no key.
        state.record_ack("go2", topic_over, ACK_REFUSED_WIRE_HEADER);
        assert_eq!(state.wire_header_refused_ack_count(), 2);
        assert_eq!(state.ack_peer_overlong_count(), 1);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 2);
        assert!(demander_latch_keys(state).is_empty());
        assert_eq!(state.ack_peers(), vec!["go2".to_string()]);

        // Step 3: both parts at the limit keep their own latch.
        state.record_ack(peer_at, topic_at, ACK_REFUSED_WIRE_HEADER);
        assert_eq!(state.wire_header_refused_ack_count(), 3);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 2);
        assert_eq!(
            demander_latch_keys(state),
            vec![(peer_at.to_string(), topic_at.to_string())]
        );
        assert_eq!(
            state.ack_peers(),
            vec!["go2".to_string(), peer_at.to_string()]
        );

        // Step 4: the legacy grant arm shares the refusal latch.
        state.record_ack(peer_over, "/a", LEGACY_ACK_ENABLED);
        assert_eq!(state.wire_header_refused_ack_count(), 4);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 3);

        // Step 5: a grant is counted, never counted as overlong, and stores
        // or re-arms nothing.
        state.record_ack(peer_over, "/a", ACK_ENABLED);
        assert_eq!(state.enabled_ack_count(), 1);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 3);
        assert_eq!(demander_latch_keys(state).len(), 1);

        // Step 6: a plain refusal never touches the latch table.
        state.record_ack(peer_over, "/a", ACK_REFUSED);
        assert_eq!(state.refused_ack_count(), 1);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 3);

        // Step 7: an ack this build does not know changes no counter.
        state.record_ack(peer_over, "/a", b"something-newer");
        assert_eq!(state.wire_header_refused_ack_count(), 4);
        assert_eq!(state.enabled_ack_count(), 1);
        assert_eq!(state.refused_ack_count(), 1);
        assert_eq!(state.ack_peer_overlong_count(), 4);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 3);
        assert_eq!(demander_latch_keys(state).len(), 1);
    }

    /// The peer oracles for the key-part length limit: 256 bytes is kept,
    /// 257 bytes is refused.
    fn latch_peer_at_and_over_the_limit() -> (String, String) {
        let peer_at = "r".repeat(256);
        let peer_over = "r".repeat(257);
        assert_eq!(peer_at.len(), 256);
        assert_eq!(peer_over.len(), 257);
        (peer_at, peer_over)
    }

    /// The demander's wire header latch table stores no peer name or topic
    /// longer than 256 bytes: such a refusal is counted as overlong and
    /// reported through the shared overflow latch, which a grant never
    /// re-arms. Both parts at 256 bytes keep their own latch.
    #[tracing_test::traced_test]
    #[test]
    fn the_demander_wire_header_latch_refuses_an_overlong_peer_or_topic_and_keeps_both_at_the_limit(
    ) {
        let (peer_at, peer_over) = latch_peer_at_and_over_the_limit();
        let (topic_at, topic_over) = latch_topic_at_and_over_the_limit();
        let state = DemandGetState::default();
        drive_demander_latch_bounds(&state, &peer_at, &peer_over, &topic_at, &topic_over);

        // Step 8: after the step 5 grant, an overlong refusal is still a
        // repeat on the shared latch.
        state.record_ack(&peer_over, "/a", ACK_REFUSED_WIRE_HEADER);
        assert_eq!(state.wire_header_refused_ack_count(), 5);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 4);
        assert_eq!(demander_latch_keys(&state).len(), 1);
        const REPEAT: &str =
            "demand refused by the producer for a wire header version mismatch (repeat)";
        logs_assert(|lines: &[&str]| {
            // The repeats are `debug!`, compiled out of a release build:
            // counted through the level gate, and pinned never loud.
            crate::testing::never_loud(lines, REPEAT)?;
            let loud = lines
                .iter()
                .filter(|l| {
                    l.contains("WARN") && l.contains("demand REFUSED by the producing machine")
                })
                .count();
            let repeats = lines
                .iter()
                .filter(|l| l.contains("DEBUG") && l.contains(REPEAT))
                .count();
            // Loud: step 1 (overflow latch) and step 3 (own key). Repeats on
            // the shared overflow latch: steps 2, 4 and 8.
            let expected = (2, crate::testing::debug_lines_expected(3));
            if (loud, repeats) == expected {
                Ok(())
            } else {
                Err(format!(
                    "expected (loud, repeats) {expected:?}, got {:?}",
                    (loud, repeats)
                ))
            }
        });
    }

    /// Two fresh demander states driven by the same acks read the same
    /// counters, stored keys and peers, equal to the hand-written oracle.
    #[test]
    fn the_demander_wire_header_latch_bounds_read_the_same_on_two_runs() {
        let (peer_at, peer_over) = latch_peer_at_and_over_the_limit();
        let (topic_at, topic_over) = latch_topic_at_and_over_the_limit();
        let run = || {
            let state = DemandGetState::default();
            drive_demander_latch_bounds(&state, &peer_at, &peer_over, &topic_at, &topic_over);
            (
                state.wire_header_refused_ack_count(),
                state.enabled_ack_count(),
                state.refused_ack_count(),
                state.ack_peer_overlong_count(),
                state.wire_header_refused_ack_latch_overlong_count(),
                demander_latch_keys(&state),
                state.ack_peers(),
            )
        };
        let first = run();
        let second = run();
        assert_eq!(first, second);
        assert_eq!(
            first,
            (
                4,
                1,
                1,
                4,
                3,
                vec![(peer_at.clone(), topic_at.clone())],
                vec!["go2".to_string(), peer_at.clone()],
            )
        );
    }

    /// The peer name and topic length limits count bytes, not characters:
    /// 128 two-byte characters (256 bytes) keep their own latch, and one more
    /// byte (257 bytes in 129 characters) is refused as overlong.
    #[test]
    fn the_demander_wire_header_latch_measures_a_multibyte_peer_and_topic_in_bytes() {
        let part_at = "\u{e9}".repeat(128);
        let part_over = format!("{}r", "\u{e9}".repeat(128));
        assert_eq!((part_at.len(), part_at.chars().count()), (256, 128));
        assert_eq!((part_over.len(), part_over.chars().count()), (257, 129));
        let state = DemandGetState::default();
        state.record_ack(&part_over, "/a", ACK_REFUSED_WIRE_HEADER);
        state.record_ack("go2", &part_over, ACK_REFUSED_WIRE_HEADER);
        state.record_ack(&part_at, &part_at, ACK_REFUSED_WIRE_HEADER);
        assert_eq!(state.wire_header_refused_ack_count(), 3);
        assert_eq!(state.wire_header_refused_ack_latch_overlong_count(), 2);
        assert_eq!(
            demander_latch_keys(&state),
            vec![(part_at.clone(), part_at.clone())]
        );
    }

    /// The demander names every peer whose ack it counted, once each and
    /// sorted. An ack it does not count names no peer.
    #[test]
    fn the_demander_names_each_peer_whose_ack_it_counted() {
        let state = DemandGetState::default();
        assert!(state.ack_peers().is_empty());
        state.record_ack("go2", "/a", ACK_REFUSED);
        state.record_ack("alpha", "/a", ACK_ENABLED);
        state.record_ack("go2", "/b", ACK_REFUSED);
        state.record_ack("beta", "/a", ACK_REFUSED_WIRE_HEADER);
        state.record_ack("gamma", "/a", LEGACY_ACK_ENABLED);
        state.record_ack("newer", "/a", b"something-newer");
        assert_eq!(
            state.ack_peers(),
            vec![
                "alpha".to_string(),
                "beta".to_string(),
                "gamma".to_string(),
                "go2".to_string(),
            ]
        );
    }

    /// The peer set stops at its cap: each new peer past it is counted as an
    /// overflow and not named, while a peer already named is re-counted with
    /// no overflow. A name over the length limit is counted and not named.
    #[test]
    fn the_demander_peer_set_is_bounded_in_count_and_name_length() {
        let state = DemandGetState::default();
        for i in 0..ACK_PEERS_CAP + 3 {
            state.record_ack(&format!("robot-{i:04}"), "/a", ACK_REFUSED);
        }
        assert_eq!(state.ack_peers().len(), 256);
        assert_eq!(state.ack_peer_overflow_count(), 3);
        // robot-0000 is named; robot-0258 is one of the three not stored.
        assert_eq!(state.ack_peers()[0], "robot-0000");
        assert!(!state.ack_peers().contains(&"robot-0258".to_string()));
        state.record_ack("robot-0000", "/a", ACK_ENABLED);
        assert_eq!(state.ack_peer_overflow_count(), 3);
        assert_eq!(state.refused_ack_count(), 259);
        assert_eq!(state.enabled_ack_count(), 1);
        assert_eq!(state.ack_peer_overlong_count(), 0);

        let fresh = DemandGetState::default();
        let at_limit = "r".repeat(256);
        let over_limit = "r".repeat(257);
        fresh.record_ack(&over_limit, "/a", ACK_REFUSED);
        fresh.record_ack(&at_limit, "/a", ACK_REFUSED);
        assert_eq!(fresh.ack_peer_overlong_count(), 1);
        assert_eq!(fresh.ack_peers(), vec![at_limit]);
        assert_eq!(fresh.refused_ack_count(), 2);
        assert_eq!(fresh.ack_peer_overflow_count(), 0);
    }

    /// The harvested identity set is bounded in count (256) and byte length
    /// (256 bytes): self-identity is filtered first (never consuming cap or
    /// counting as overflow/overlong), an identity already in the set is
    /// idempotent at cap, and every refusal is counted and reported through
    /// the shared overflow latch (loud first, debug repeats, decade loud).
    #[tracing_test::traced_test]
    #[test]
    fn the_demander_harvested_identity_set_bounds_count_and_length_and_warns_through_overflow_latch(
    ) {
        let state = DemandGetState::default();
        let epoch = state.identity_epoch();
        let self_id = "self-robot";

        // Happy path + self-identity filtering: self is dropped and never
        // consumes a slot or increments any refusal counter.
        let at_limit = "p".repeat(256);
        let over_limit = "p".repeat(257);
        state.record_harvest(
            epoch,
            [
                "alpha".to_string(),
                self_id.to_string(),
                at_limit.clone(),
                "alpha".to_string(),
            ],
            Some(self_id),
            true,
        );
        assert_eq!(state.harvested_identity_count(), 2);
        assert_eq!(
            state.harvested_identities(),
            vec!["alpha".to_string(), at_limit.clone()]
        );
        assert_eq!(state.harvested_identity_overflow_count(), 0);
        assert_eq!(state.harvested_identity_overlong_count(), 0);

        // Fill remaining slots up to the exact cap (256), refreshing the two
        // already-known identities so all 256 share the same last_seen pass.
        let mut active: Vec<String> = (0..HARVESTED_IDENTITIES_CAP - 2)
            .map(|i| format!("peer-{i:04}"))
            .collect();
        active.push("alpha".to_string());
        active.push(at_limit.clone());
        let mut fill = active.clone();
        fill.push(self_id.to_string());
        state.record_harvest(epoch, fill, Some(self_id), true);
        assert_eq!(state.harvested_identity_count(), 256);
        assert_eq!(state.harvested_identity_overflow_count(), 0);
        assert_eq!(state.harvested_identity_overlong_count(), 0);

        // At cap: re-inserting already-known identities or self-identity is
        // idempotent and causes no overflow. Even an overlong self-identity is
        // dropped first and never counted.
        state.record_harvest(
            epoch,
            [
                "alpha".to_string(),
                "peer-0000".to_string(),
                self_id.to_string(),
            ],
            Some(self_id),
            true,
        );
        state.record_harvest(epoch, [over_limit.clone()], Some(&over_limit), true);
        assert_eq!(state.harvested_identity_count(), 256);
        assert_eq!(state.harvested_identity_overflow_count(), 0);
        assert_eq!(state.harvested_identity_overlong_count(), 0);

        // Past cap while all 256 active peers remain announced: 3 new
        // identities overflow, and 1 overlong identity is refused as overlong
        // (total 4 refusals on the shared overflow latch: 1 loud + 3 repeats).
        let mut past_cap = active.clone();
        past_cap.extend([
            over_limit.clone(),
            "overflow-0".to_string(),
            "overflow-1".to_string(),
            "overflow-2".to_string(),
        ]);
        state.record_harvest(epoch, past_cap, Some(self_id), true);
        assert_eq!(state.harvested_identity_count(), 256);
        assert_eq!(state.harvested_identity_overlong_count(), 1);
        assert_eq!(state.harvested_identity_overflow_count(), 3);
        assert!(!state.harvested_identities().contains(&over_limit));
        assert!(!state
            .harvested_identities()
            .contains(&"overflow-0".to_string()));

        // 6 more refusals take the shared latch total to 10 -> decade
        // re-announcement (5 repeats + 1 loud StillFailing).
        let mut more_overflow = active;
        more_overflow.extend((3..9).map(|i| format!("overflow-{i}")));
        state.record_harvest(epoch, more_overflow, Some(self_id), true);
        assert_eq!(state.harvested_identity_overflow_count(), 9);
        assert_eq!(state.harvested_identity_overlong_count(), 1);

        const LOUD: &str = "demand GET identity harvest REFUSED a peer identity over the bound";
        const STILL_FAILING: &str =
            "demand GET identity harvest still refusing peer identities over the bound";
        const REPEAT: &str =
            "demand GET identity harvest refused a peer identity over the bound (repeat)";
        logs_assert(|lines: &[&str]| {
            crate::testing::never_loud(lines, REPEAT)?;
            let loud = lines
                .iter()
                .filter(|l| l.contains("WARN") && l.contains(LOUD))
                .count();
            let decade = lines
                .iter()
                .filter(|l| {
                    l.contains("WARN")
                        && l.contains(STILL_FAILING)
                        && l.contains("total_failures=10")
                })
                .count();
            let repeats = lines
                .iter()
                .filter(|l| l.contains("DEBUG") && l.contains(REPEAT))
                .count();
            let expected = (1, 1, crate::testing::debug_lines_expected(8));
            if (loud, decade, repeats) == expected {
                Ok(())
            } else {
                Err(format!(
                    "expected (loud, decade, repeats) {expected:?}, got {:?}",
                    (loud, decade, repeats)
                ))
            }
        });
    }

    /// The harvested identity byte-length limit counts bytes, not characters:
    /// 128 two-byte UTF-8 characters (256 bytes) are stored, while 128
    /// two-byte characters plus one ASCII byte (257 bytes, 129 chars) are
    /// refused as overlong.
    #[test]
    fn the_demander_harvested_identity_length_limit_counts_bytes_not_characters() {
        let id_at = "\u{e9}".repeat(128);
        let id_over = format!("{}r", "\u{e9}".repeat(128));
        assert_eq!((id_at.len(), id_at.chars().count()), (256, 128));
        assert_eq!((id_over.len(), id_over.chars().count()), (257, 129));

        let state = DemandGetState::default();
        let epoch = state.identity_epoch();
        state.record_harvest(epoch, [id_over.clone(), id_at.clone()], None, true);
        assert_eq!(state.harvested_identity_count(), 1);
        assert_eq!(state.harvested_identities(), vec![id_at]);
        assert_eq!(state.harvested_identity_overlong_count(), 1);
        assert_eq!(state.harvested_identity_overflow_count(), 0);
    }

    /// An obsolete harvest (from an earlier epoch before the last topic left)
    /// is dropped whole without bumping overflow or overlong counters, and
    /// clearing the last topic frees the identity set cap for the next
    /// lifecycle while preserving cumulative counters.
    #[test]
    fn an_obsolete_harvest_drops_excess_identities_without_bumping_counters_and_reset_clears_cap() {
        let state = DemandGetState::default();
        state.add_topic("/run_one/a".to_string());
        let epoch_one = state.identity_epoch();

        // Fill to cap and trigger 1 overflow + 1 overlong.
        let mut batch: Vec<String> = (0..HARVESTED_IDENTITIES_CAP + 1)
            .map(|i| format!("peer-{i:04}"))
            .collect();
        batch.push("x".repeat(257));
        state.record_harvest(epoch_one, batch, None, true);
        assert_eq!(state.harvested_identity_count(), 256);
        assert_eq!(state.harvested_identity_overflow_count(), 1);
        assert_eq!(state.harvested_identity_overlong_count(), 1);

        // Remove the last topic -> identities cleared, epoch bumped, cumulative
        // counters preserved.
        state.remove_topic("/run_one/a");
        assert_eq!(state.harvested_identity_count(), 0);
        assert_eq!(state.harvested_identity_overflow_count(), 1);
        assert_eq!(state.harvested_identity_overlong_count(), 1);

        // An in-flight harvest from epoch_one containing overlong and excess
        // identities is dropped whole without touching counters or storing
        // anything.
        state.record_harvest(
            epoch_one,
            ["x".repeat(257), "stale-peer".to_string()],
            None,
            true,
        );
        assert_eq!(state.harvested_identity_count(), 0);
        assert_eq!(state.harvested_identity_overflow_count(), 1);
        assert_eq!(state.harvested_identity_overlong_count(), 1);

        // New demand lifecycle can store fresh identities up to the cap again.
        state.add_topic("/run_two/b".to_string());
        let epoch_two = state.identity_epoch();
        state.record_harvest(epoch_two, ["fresh-peer".to_string()], None, true);
        assert_eq!(state.harvested_identities(), vec!["fresh-peer".to_string()]);
        assert_eq!(state.harvested_identity_overflow_count(), 1);
        assert_eq!(state.harvested_identity_overlong_count(), 1);
    }

    /// Two fresh demander states driven by the same sequence of harvests read
    /// identical counts and sorted identities, equal to the hand-written oracle.
    #[test]
    fn the_demander_harvested_identity_bounds_read_the_same_on_two_runs() {
        let id_at = "r".repeat(256);
        let id_over = "r".repeat(257);
        let run = || {
            let state = DemandGetState::default();
            let epoch = state.identity_epoch();
            let mut batch: Vec<String> = (0..HARVESTED_IDENTITIES_CAP - 1)
                .map(|i| format!("bot-{i:04}"))
                .collect();
            batch.push(id_at.clone());
            batch.push(id_over.clone());
            batch.push("self".to_string());
            batch.push("extra-a".to_string());
            batch.push("extra-b".to_string());
            batch.push("bot-0000".to_string());
            state.record_harvest(epoch, batch, Some("self"), true);
            (
                state.harvested_identity_count(),
                state.harvested_identity_overflow_count(),
                state.harvested_identity_overlong_count(),
                state.harvested_identities(),
            )
        };
        let first = run();
        let second = run();
        assert_eq!(first, second);
        let mut expected_ids: Vec<String> = (0..255).map(|i| format!("bot-{i:04}")).collect();
        expected_ids.push(id_at);
        expected_ids.sort();
        assert_eq!(first, (256, 2, 1, expected_ids));
    }

    /// With ingress still active and the identity set at cap, a departed
    /// producer is kept across the grace period (so partial harvests never
    /// evict healthy producers), then reclaimed once
    /// `HARVESTED_IDENTITY_STALE_PASSES` consecutive complete harvests omit it
    /// so the replacement producer is admitted and receives an explicit demand
    /// GET.
    #[test]
    fn departed_producer_slot_is_reclaimed_after_grace_period_and_replacement_gets_explicit_demand_get(
    ) {
        let state = DemandGetState::default();
        state.add_topic("/imu".to_string());
        let epoch = state.identity_epoch();

        // Fill all 256 slots.
        let initial: Vec<String> = (0..HARVESTED_IDENTITIES_CAP)
            .map(|i| format!("peer-{i:04}"))
            .collect();
        state.record_harvest(epoch, initial, None, true);
        assert_eq!(state.harvested_identity_count(), 256);
        assert_eq!(state.harvested_identity_overflow_count(), 0);

        // peer-0000 departs; peers 0001..0255 stay healthy and replacement-peer
        // announces. During the grace period (1..HARVESTED_IDENTITY_STALE_PASSES
        // missed harvests), peer-0000 is retained so a partial harvest never
        // drops a healthy producer.
        let mut with_replacement: Vec<String> = (1..HARVESTED_IDENTITIES_CAP)
            .map(|i| format!("peer-{i:04}"))
            .collect();
        with_replacement.push("replacement-peer".to_string());

        for miss in 1..HARVESTED_IDENTITY_STALE_PASSES {
            state.record_harvest(epoch, with_replacement.clone(), None, true);
            assert_eq!(state.harvested_identity_count(), 256);
            assert_eq!(state.harvested_identity_overflow_count(), miss);
            assert!(state
                .harvested_identities()
                .contains(&"peer-0000".to_string()));
            assert!(!state
                .harvested_identities()
                .contains(&"replacement-peer".to_string()));
        }

        // On the HARVESTED_IDENTITY_STALE_PASSES-th consecutive miss, peer-0000
        // is reclaimed before checking the cap and replacement-peer is admitted.
        state.record_harvest(epoch, with_replacement, None, true);
        assert_eq!(state.harvested_identity_count(), 256);
        assert_eq!(
            state.harvested_identity_overflow_count(),
            HARVESTED_IDENTITY_STALE_PASSES - 1
        );
        let ids = state.identities.lock().unwrap().key_set();
        assert!(!ids.contains("peer-0000"));
        assert!(ids.contains("replacement-peer"));

        let selectors = demand_get_selectors("/imu", &ids);
        assert!(selectors.contains(&"cerulion_q/replacement-peer/demand/imu".to_string()));
        assert!(!selectors.contains(&"cerulion_q/peer-0000/demand/imu".to_string()));
    }

    /// If every producer withdraws while ingress remains active, empty
    /// complete harvests reclaim all slots after the grace period so
    /// `demand_get_selectors` falls back to the wildcard selector.
    #[test]
    fn full_withdrawal_reclaims_all_identities_after_grace_period_and_falls_back_to_wildcard() {
        let state = DemandGetState::default();
        state.add_topic("/imu".to_string());
        let epoch = state.identity_epoch();

        state.record_harvest(epoch, ["alpha".to_string(), "beta".to_string()], None, true);
        assert_eq!(state.harvested_identity_count(), 2);

        for _ in 1..HARVESTED_IDENTITY_STALE_PASSES {
            state.record_harvest(epoch, std::iter::empty(), None, true);
            assert_eq!(state.harvested_identity_count(), 2);
        }

        state.record_harvest(epoch, std::iter::empty(), None, true);
        assert_eq!(state.harvested_identity_count(), 0);
        let selectors = demand_get_selectors("/imu", &state.identities.lock().unwrap().key_set());
        assert_eq!(selectors, vec!["cerulion_q/*/demand/imu".to_string()]);
    }

    /// Incomplete harvests (`complete = false`) never advance the staleness
    /// counter or evict absent producers even when repeated past
    /// `HARVESTED_IDENTITY_STALE_PASSES`, while still admitting new peers up
    /// to the cap and counting overlong/overflow refusals.
    #[test]
    fn incomplete_harvests_do_not_age_or_evict_identities_while_still_enforcing_bounds() {
        let state = DemandGetState::default();
        state.add_topic("/imu".to_string());
        let epoch = state.identity_epoch();

        state.record_harvest(
            epoch,
            ["working-a".to_string(), "working-b".to_string()],
            None,
            true,
        );
        assert_eq!(state.harvested_identity_count(), 2);

        // Repeat incomplete harvests that miss working-a more times than the
        // staleness grace period, while also learning a new peer and refusing
        // an overlong identity.
        for i in 0..(HARVESTED_IDENTITY_STALE_PASSES + 2) {
            let mut partial = vec!["working-b".to_string()];
            if i == 0 {
                partial.push("new-peer".to_string());
                partial.push("x".repeat(257));
            }
            state.record_harvest(epoch, partial, None, false);
        }

        assert_eq!(
            state.harvested_identities(),
            vec![
                "new-peer".to_string(),
                "working-a".to_string(),
                "working-b".to_string(),
            ]
        );
        assert_eq!(state.harvested_identity_overlong_count(), 1);
        assert_eq!(state.harvested_identity_overflow_count(), 0);
    }

    /// A producer missed by `>= HARVESTED_IDENTITY_STALE_PASSES` complete
    /// announce harvests whose demand GETs still succeed (`ACK_ENABLED`) is
    /// never evicted, while a truly departed producer (neither announcing nor
    /// acking) is evicted and replaced. An ack from an unknown peer never
    /// inserts into the harvested identity set.
    #[test]
    fn successful_demand_get_acks_preserve_working_producer_across_missed_complete_harvests() {
        let state = DemandGetState::default();
        state.add_topic("/imu".to_string());
        let epoch = state.identity_epoch();

        // Fill all 256 slots: peer-0000 (working stream missed by announces),
        // peer-0001 (truly departed), and peer-0002..peer-0255 (announcing).
        let initial: Vec<String> = (0..HARVESTED_IDENTITIES_CAP)
            .map(|i| format!("peer-{i:04}"))
            .collect();
        state.record_harvest(epoch, initial, None, true);
        assert_eq!(state.harvested_identity_count(), 256);

        // Unknown peer acking must not insert into harvested identities.
        state.record_ack("unannounced-peer", "/imu", ACK_ENABLED);
        assert!(!state
            .harvested_identities()
            .contains(&"unannounced-peer".to_string()));

        let mut announcing: Vec<String> = (2..HARVESTED_IDENTITIES_CAP)
            .map(|i| format!("peer-{i:04}"))
            .collect();
        announcing.push("replacement-peer".to_string());

        // Across HARVESTED_IDENTITY_STALE_PASSES + 1 complete harvests that
        // omit both peer-0000 and peer-0001, peer-0000 keeps acking demand
        // GETs with ACK_ENABLED while peer-0001 is silent.
        for _ in 0..=HARVESTED_IDENTITY_STALE_PASSES {
            state.record_ack("peer-0000", "/imu", ACK_ENABLED);
            state.record_harvest(epoch, announcing.clone(), None, true);
        }

        let ids = state.identities.lock().unwrap().key_set();
        assert_eq!(ids.len(), 256);
        assert!(
            ids.contains("peer-0000"),
            "working producer kept alive by ACK_ENABLED must not be evicted"
        );
        assert!(
            !ids.contains("peer-0001"),
            "departed producer with neither announce nor ack must be reclaimed"
        );
        assert!(
            ids.contains("replacement-peer"),
            "replacement producer must claim the departed producer's slot"
        );
    }

    /// Two producers on one topic each get their own latch: both refusals are
    /// loud, a grant from one re-arms only that one, and the other stays
    /// suppressed.
    #[tracing_test::traced_test]
    #[test]
    fn two_refusing_peers_on_one_topic_are_each_loud_and_rearm_independently() {
        let state = DemandGetState::default();
        state.record_ack("alpha", "/t", ACK_REFUSED_WIRE_HEADER); // loud (alpha)
        state.record_ack("beta", "/t", ACK_REFUSED_WIRE_HEADER); // loud (beta)
        state.record_ack("beta", "/t", ACK_REFUSED_WIRE_HEADER); // suppressed
        state.record_ack("alpha", "/t", ACK_ENABLED); // re-arms alpha only
        state.record_ack("alpha", "/t", ACK_REFUSED_WIRE_HEADER); // loud (alpha again)
        state.record_ack("beta", "/t", ACK_REFUSED_WIRE_HEADER); // suppressed
        assert_eq!(state.wire_header_refused_ack_count(), 5);
        logs_assert(|lines: &[&str]| {
            let loud: Vec<&&str> = lines
                .iter()
                .filter(|l| {
                    l.contains("WARN") && l.contains("demand REFUSED by the producing machine")
                })
                .collect();
            let alpha = loud.iter().filter(|l| l.contains("peer=alpha")).count();
            let beta = loud.iter().filter(|l| l.contains("peer=beta")).count();
            match (alpha, beta) {
                (2, 1) => Ok(()),
                other => Err(format!(
                    "expected (alpha 2, beta 1) loud refusals, got {other:?}"
                )),
            }
        });
        assert_eq!(demand_reply_peer("cerulion_q/go2/demand/imu"), "go2");
        assert_eq!(demand_reply_peer("other"), "other");
    }

    /// A validated frame whose local re-injection fails is
    /// a COUNTED, LATCHED drop - both the `publish_raw`-Err arm (`Some(e)`) and
    /// the poisoned-mutex arm (`None`) bump `reinject_failure_drops` and share
    /// ONE latch bit (first failure loud, repeats debug), reset on success.
    #[test]
    fn record_reinject_failure_counts_and_latches_once() {
        let counters = IngressCounters::default();
        let latch = IngressWarnLatch::default();
        let e = TransportError::LoanCapacity {
            topic: "/t".to_string(),
        };

        // First failure: counter 1, latch was fresh and is now set.
        record_reinject_failure(&counters, &latch, "/t", Some(&e));
        assert_eq!(counters.reinject_failure_drops.load(Ordering::Relaxed), 1);
        assert!(latch.reinject_failure_warned.load(Ordering::Relaxed));

        // Sustained failures (including the poisoned arm) keep counting under
        // the SAME already-latched bit - the debug-downgrade discipline.
        record_reinject_failure(&counters, &latch, "/t", Some(&e));
        record_reinject_failure(&counters, &latch, "/t", None);
        assert_eq!(counters.reinject_failure_drops.load(Ordering::Relaxed), 3);
        assert!(latch.reinject_failure_warned.load(Ordering::Relaxed));

        // The validation buckets are untouched - the four counters partition
        // received frames (the IngressStats accounting contract).
        assert_eq!(counters.schema_mismatch_drops.load(Ordering::Relaxed), 0);
        assert_eq!(counters.decode_errors.load(Ordering::Relaxed), 0);
        assert_eq!(counters.frames.load(Ordering::Relaxed), 0);

        // Recovery (a successful re-injection) ends the run: reported once,
        // and the NEXT failure re-latches from fresh (warns loudly again).
        assert!(latch.reset());
        record_reinject_failure(&counters, &latch, "/t", None);
        assert_eq!(counters.reinject_failure_drops.load(Ordering::Relaxed), 4);
        assert!(latch.reinject_failure_warned.load(Ordering::Relaxed));
    }
}

#[cfg(test)]
mod hosted_runs_serve_tests {
    use super::*;
    use crate::transport::cerulion_q::{
        decode_runs_reply, encode_runs_reply, RunEntry, RunEntryState, RunsCompleteness, RunsReply,
        UndescribableRun,
    };
    use crate::transport::hosted_runs::{HostedRun, HostedRunGuard};
    use crate::transport::run_artifacts::{RunFold, SkippedRun};
    use crate::transport::run_registry::{
        RunHandle, RunRecord, RunState, RunWatcher, RUN_GATHER_WINDOW, RUN_REGISTRY_MAX_READERS,
    };

    const ROBOT: &str = "temi";
    const RUN: u128 = 0x5d1c_0000_0000_0000_0000_0000_0000_9e02;
    const RUN_TEXT: &str = "0x5d1c0000000000000000000000009e02";
    const BAD_RUN: u128 = 0x0bad;
    const BAD_RUN_TEXT: &str = "0x00000000000000000000000000000bad";
    const STARTED_AT_NS: u64 = 1_762_264_931_000_000_000;
    const GRAPH_YAML: &str = "name: temi\nprefix: temi\n";
    const RUN_JSON: &str = "{\"version\":1,\"host\":\"embedded\"}\n";
    const IDLE_LEGACY_BYTES: &str =
        r#"{"version":1,"robot":"temi","runs":[],"completeness":{"kind":"settled"}}"#;
    const HEARD_CEILING: Duration = Duration::from_secs(10);
    /// Set to the parent test's process id in the child it spawns, so a value
    /// inherited from a shell never takes the child arm.
    const GATHERED_CHILD_ENV: &str = "CERULION_HOSTED_RUNS_GATHERED_CHILD";
    const GATHERED_CHILD_DONE: &str = "<<<gathered child done>>>";
    const GATHERED_YAML: &str = "# gathered\nname: perception\nprefix: /percep\n";
    const GATHERED_JSON: &str = "{\"version\":1,\"graph_name\":\"perception\"}\n";

    #[test]
    fn remote_run_lists_hide_local_only_and_inert_runs_without_hiding_networked_runs() {
        let entries = ["off", "inert", "strict", "permissive"]
            .into_iter()
            .enumerate()
            .map(|(index, posture)| {
                RunEntry::new(
                    index as u128 + 1,
                    "run",
                    1,
                    RunState::Live,
                    GRAPH_YAML,
                    format!("{{\"network\":\"{posture}\"}}"),
                )
                .unwrap()
            })
            .collect();
        let reply = assemble_runs_reply(
            ROBOT,
            Some((
                RunFold {
                    entries,
                    skipped: vec![],
                },
                RunsCompleteness::Settled,
            )),
            HostedServe::default(),
        );
        assert_eq!(
            reply
                .runs
                .iter()
                .map(|entry| entry.run_id.as_str())
                .collect::<Vec<_>>(),
            vec![
                "0x00000000000000000000000000000003",
                "0x00000000000000000000000000000004"
            ]
        );
    }

    struct DenyAll;
    impl DemandAuthorizer for DenyAll {
        fn authorize_demand(&self, _subject: &DemandSubject, resource: &str) -> DemandDecision {
            DemandDecision::deny(format!("test: no access to {resource}"))
        }
    }

    fn source_on(iox_config: iceoryx2::config::Config) -> RunSource {
        RunSource {
            iox_config: Arc::new(iox_config),
            gather_window: RUN_GATHER_WINDOW,
            hosted: HostedRuns::default(),
        }
    }

    fn idle_source() -> RunSource {
        source_on(crate::testing::iceoryx_test_config())
    }

    fn host(source: &RunSource, live: bool) -> (HostedRunGuard, Arc<AtomicBool>) {
        let flag = Arc::new(AtomicBool::new(live));
        let entry = RunEntry::new(
            RUN,
            "temi",
            STARTED_AT_NS,
            RunState::Live,
            GRAPH_YAML,
            RUN_JSON,
        )
        .expect("a well-formed entry");
        let guard = source.hosted.host(
            RUN,
            HostedRun {
                entry,
                live: Arc::clone(&flag),
                fires: None,
            },
        );
        (guard, flag)
    }

    fn bad_hosted_run() -> HostedRun {
        HostedRun {
            entry: RunEntry {
                run_id: BAD_RUN_TEXT.to_string(),
                graph_name: "temi".to_string(),
                run_started_at_ns: STARTED_AT_NS,
                state: RunEntryState::Live,
                graph_yaml: String::new(),
                run_json: RUN_JSON.to_string(),
            },
            live: Arc::new(AtomicBool::new(true)),
            fires: None,
        }
    }

    fn withheld(run_id_text: &str, reason: &str) -> UndescribableRun {
        UndescribableRun {
            run_id: run_id_text.to_string(),
            reason: reason.to_string(),
        }
    }

    /// Serve through the decision until `done` holds, or panic with the last
    /// reply once [`HEARD_CEILING`] passes.
    fn serve_until(source: &RunSource, done: impl Fn(&RunsReply) -> bool) -> RunsReply {
        let deadline = Instant::now() + HEARD_CEILING;
        loop {
            let reply = runs_serve_decision_for_test(source, &AllowAllAuthorizer, ROBOT);
            if done(&reply) {
                return reply;
            }
            assert!(
                Instant::now() < deadline,
                "no matching runs reply within {HEARD_CEILING:?}; last {reply:?}"
            );
            std::thread::sleep(Duration::from_millis(25));
        }
    }

    fn expected_hosted(state: RunEntryState) -> RunEntry {
        RunEntry {
            run_id: RUN_TEXT.to_string(),
            graph_name: "temi".to_string(),
            run_started_at_ns: STARTED_AT_NS,
            state,
            graph_yaml: GRAPH_YAML.to_string(),
            run_json: RUN_JSON.to_string(),
        }
    }

    fn served_reply(runs: Vec<RunEntry>, completeness: RunsCompleteness) -> RunsReply {
        RunsReply {
            version: 1,
            robot: ROBOT.to_string(),
            runs,
            completeness,
            undescribable: Vec::new(),
            error: None,
        }
    }

    fn entry_named(graph_name: &str, started_at_ns: u64) -> RunEntry {
        RunEntry::new(
            RUN,
            graph_name,
            started_at_ns,
            RunState::Live,
            GRAPH_YAML,
            RUN_JSON,
        )
        .expect("a well-formed entry")
    }

    fn hosted_entries(entries: Vec<RunEntry>) -> HostedServe {
        HostedServe {
            entries,
            undescribable: Vec::new(),
        }
    }

    fn bytes(reply: &RunsReply) -> String {
        String::from_utf8(encode_runs_reply(reply)).expect("runs replies are JSON text")
    }

    #[test]
    fn with_an_empty_slot_an_idle_machine_answers_the_legacy_bytes() {
        let reply = runs_serve_decision_for_test(&idle_source(), &AllowAllAuthorizer, ROBOT);
        assert_eq!(bytes(&reply), IDLE_LEGACY_BYTES);
    }

    #[test]
    fn with_an_empty_slot_a_gathered_fold_answers_the_legacy_bytes() {
        let fold = RunFold {
            entries: vec![RunEntry::new(
                0x2a,
                "perception",
                1_700_000_000_000_000_000,
                RunState::Live,
                "name: perception\n",
                "{\"k\":1}\n",
            )
            .expect("a well-formed entry")],
            skipped: vec![SkippedRun {
                run_id: 0x2b,
                run_dir: "/runs/perception-1".to_string(),
                reason: "run directory holds no readable graph.yaml".to_string(),
            }],
        };

        let reply = assemble_runs_reply(
            ROBOT,
            Some((fold, RunsCompleteness::Settled)),
            HostedServe::default(),
        );

        assert_eq!(
            bytes(&reply),
            concat!(
                r#"{"version":1,"robot":"temi","runs":[{"run_id":"0x0000000000000000000000000000002a","#,
                r#""graph_name":"perception","run_started_at_ns":1700000000000000000,"state":"live","#,
                r#""graph_yaml":"name: perception\n","run_json":"{\"k\":1}\n"}],"#,
                r#""completeness":{"kind":"incomplete","live_writers":0,"writers_heard":0},"#,
                r#""undescribable":[{"run_id":"0x0000000000000000000000000000002b","#,
                r#""reason":"run directory holds no readable graph.yaml"}]}"#,
            )
        );
    }

    #[test]
    fn a_hosted_run_is_served_beside_an_idle_registry() {
        let source = idle_source();
        let (_guard, _live) = host(&source, true);

        let reply = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);

        let expected = served_reply(
            vec![expected_hosted(RunEntryState::Live)],
            RunsCompleteness::Settled,
        );
        assert_eq!(reply, expected);
        assert_eq!(
            decode_runs_reply(&encode_runs_reply(&reply)),
            Ok(expected),
            "a desk decodes the hosted entry through the wire gate unchanged"
        );
    }

    #[test]
    fn a_hosted_run_whose_live_flag_cleared_is_served_as_ending() {
        let source = idle_source();
        let (_guard, live) = host(&source, true);
        live.store(false, Ordering::Release);

        let reply = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);

        assert_eq!(
            reply,
            served_reply(
                vec![expected_hosted(RunEntryState::Ending)],
                RunsCompleteness::Settled
            )
        );
    }

    #[test]
    fn dropping_the_guard_withdraws_the_hosted_run_and_the_legacy_bytes_return() {
        let source = idle_source();
        let (guard, _live) = host(&source, true);
        let before = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);
        assert_eq!(before.runs.len(), 1);

        drop(guard);

        let after = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);
        assert_eq!(bytes(&after), IDLE_LEGACY_BYTES);
    }

    #[test]
    fn a_failed_gather_still_serves_the_hosted_run_and_claims_nothing() {
        let namespace = crate::testing::iceoryx_test_config();
        let source = source_on(namespace.clone());
        let (_guard, _live) = host(&source, true);
        let _writer = RunHandle::publish_on_config(
            &namespace,
            RunRecord {
                remote_visible: true,
                run_id: 0x77,
                supervisor_pid: std::process::id(),
                run_started_at_ns: 1,
                state: RunState::Live,
                graph_name: "unreachable".to_string(),
                run_dir: "/nonexistent/unreachable".to_string(),
            },
        )
        .expect("publish a live registry writer");
        // The gather works while a reader slot is free: it hears the writer and
        // reports its run as undescribable (its directory does not exist).
        let deadline = Instant::now() + HEARD_CEILING;
        let mut heard = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);
        while heard.undescribable.is_empty() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(25));
            heard = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);
        }
        assert_eq!(
            heard
                .undescribable
                .iter()
                .map(|u| u.run_id.as_str())
                .collect::<Vec<_>>(),
            vec!["0x00000000000000000000000000000077"],
            "precondition: the gather hears the live writer"
        );
        let _hogs: Vec<RunWatcher> = (0..RUN_REGISTRY_MAX_READERS)
            .map(|i| {
                RunWatcher::open_on_config(&namespace, 0x77).unwrap_or_else(|e| {
                    panic!("reader slot {i} of {RUN_REGISTRY_MAX_READERS} must be claimable: {e}")
                })
            })
            .collect();

        let reply = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);

        assert_eq!(
            reply,
            served_reply(
                vec![expected_hosted(RunEntryState::Live)],
                RunsCompleteness::not_established()
            ),
            "a failed gather serves the runs this process knows from memory, and its \
             verdict claims nothing about the rest of the machine"
        );
        reply.validate().expect("a well-formed reply");
    }

    #[test]
    fn a_denied_runs_get_never_reads_the_hosted_slot() {
        let source = idle_source();
        let (_guard, _live) = host(&source, true);
        let held = source.hosted.hold_lock_for_test();
        let (tx, rx) = std::sync::mpsc::channel();
        let serving = source.clone();
        let server = std::thread::spawn(move || {
            let _ = tx.send(runs_serve_decision_for_test(&serving, &DenyAll, ROBOT));
        });

        let answer = rx.recv_timeout(HEARD_CEILING);
        drop(held);
        server.join().expect("the serve thread");

        let reply = answer.expect(
            "a denied runs GET completed while the hosted slot was locked, so it never read it",
        );
        assert_eq!(
            reply,
            RunsReply {
                version: 1,
                robot: ROBOT.to_string(),
                runs: Vec::new(),
                completeness: RunsCompleteness::not_established(),
                undescribable: Vec::new(),
                error: Some("test: no access to <runs: live runs + graphs>".to_string()),
            }
        );
    }

    #[test]
    fn a_hosted_run_and_its_gathered_twin_are_served_once() {
        let fold = |started_at_ns| RunFold {
            entries: vec![entry_named("gathered", started_at_ns)],
            skipped: Vec::new(),
        };
        let served_name = |gathered_at: u64, hosted_at: u64| {
            let reply = assemble_runs_reply(
                ROBOT,
                Some((fold(gathered_at), RunsCompleteness::Settled)),
                hosted_entries(vec![entry_named("hosted", hosted_at)]),
            );
            assert_eq!(reply.runs.len(), 1, "one run id, one served entry");
            reply.runs[0].graph_name.clone()
        };

        assert_eq!(served_name(10, 20), "hosted", "the later start survives");
        assert_eq!(served_name(20, 10), "gathered", "the later start survives");
        assert_eq!(
            served_name(10, 10),
            "gathered",
            "on a tie the gathered entry, supplied first, survives"
        );
    }

    #[test]
    fn a_reply_with_no_gather_serves_only_the_hosted_entries_as_not_established() {
        let reply = assemble_runs_reply(
            ROBOT,
            None,
            hosted_entries(vec![entry_named("temi", STARTED_AT_NS)]),
        );
        assert_eq!(
            reply,
            served_reply(
                vec![expected_hosted(RunEntryState::Live)],
                RunsCompleteness::not_established()
            )
        );
    }

    #[test]
    fn hosted_entries_do_not_lift_a_withheld_runs_demotion() {
        let fold = RunFold {
            entries: Vec::new(),
            skipped: vec![SkippedRun {
                run_id: 0x2b,
                run_dir: "/runs/perception-1".to_string(),
                reason: "run directory holds no readable graph.yaml".to_string(),
            }],
        };
        let reply = assemble_runs_reply(
            ROBOT,
            Some((fold, RunsCompleteness::Settled)),
            hosted_entries(vec![entry_named("temi", STARTED_AT_NS)]),
        );
        assert_eq!(
            reply,
            RunsReply {
                undescribable: vec![UndescribableRun {
                    run_id: "0x0000000000000000000000000000002b".to_string(),
                    reason: "run directory holds no readable graph.yaml".to_string(),
                }],
                ..served_reply(
                    vec![expected_hosted(RunEntryState::Live)],
                    RunsCompleteness::not_established()
                )
            }
        );
    }

    #[test]
    fn a_hosted_entry_new_would_refuse_is_named_undescribable_and_the_desk_still_decodes_the_reply()
    {
        let source = idle_source();
        let (_good_guard, _live_good) = host(&source, true);
        let _bad_guard = source.hosted.host(BAD_RUN, bad_hosted_run());

        let reply = runs_serve_decision_for_test(&source, &AllowAllAuthorizer, ROBOT);

        let expected = RunsReply {
            undescribable: vec![withheld(
                BAD_RUN_TEXT,
                "the hosted entry carries an empty graph.yaml",
            )],
            ..served_reply(
                vec![expected_hosted(RunEntryState::Live)],
                RunsCompleteness::not_established(),
            )
        };
        assert_eq!(reply, expected);
        assert_eq!(
            decode_runs_reply(&encode_runs_reply(&reply)),
            Ok(expected),
            "one bad hosted entry must not make the desk refuse the whole reply"
        );
    }

    #[test]
    fn every_hosted_runs_handle_of_a_manager_is_the_same_set() {
        let manager = NetworkManager::new(NetworkConfig::default());
        let source = RunSource {
            hosted: manager.hosted_runs(),
            ..idle_source()
        };
        let (guard, _live) = host(&source, true);
        assert_eq!(
            manager.hosted_runs().served().entries,
            vec![expected_hosted(RunEntryState::Live)]
        );
        drop(guard);
        assert!(manager.hosted_runs().served().entries.is_empty());
    }

    #[test]
    fn a_hosted_run_whose_gathered_twin_is_withheld_is_served_once_as_the_hosted_entry() {
        let namespace = crate::testing::iceoryx_test_config();
        let source = source_on(namespace.clone());
        let (_guard, _live) = host(&source, true);
        let _writer = RunHandle::publish_on_config(
            &namespace,
            RunRecord {
                remote_visible: true,
                run_id: RUN,
                supervisor_pid: std::process::id(),
                run_started_at_ns: 1,
                state: RunState::Live,
                graph_name: "temi".to_string(),
                run_dir: "/nonexistent/unreachable".to_string(),
            },
        )
        .expect("publish a live registry writer");

        // Settled only once the gather heard the writer; an unheard live writer
        // answers incomplete.
        let reply = serve_until(&source, |reply| reply.completeness.is_settled());

        let expected = served_reply(
            vec![expected_hosted(RunEntryState::Live)],
            RunsCompleteness::Settled,
        );
        assert_eq!(reply, expected);
        assert_eq!(decode_runs_reply(&encode_runs_reply(&reply)), Ok(expected));
    }

    #[test]
    fn a_run_both_sides_withhold_is_named_once_with_the_gathered_reason() {
        let fold = RunFold {
            entries: Vec::new(),
            skipped: vec![SkippedRun {
                run_id: RUN,
                run_dir: "/runs/temi".to_string(),
                reason: "run directory holds no readable graph.yaml".to_string(),
            }],
        };
        let reply = assemble_runs_reply(
            ROBOT,
            Some((fold, RunsCompleteness::Settled)),
            HostedServe {
                entries: Vec::new(),
                undescribable: vec![withheld(
                    RUN_TEXT,
                    "the hosted entry carries an empty graph.yaml",
                )],
            },
        );
        let expected = RunsReply {
            undescribable: vec![withheld(
                RUN_TEXT,
                "run directory holds no readable graph.yaml",
            )],
            ..served_reply(Vec::new(), RunsCompleteness::not_established())
        };
        assert_eq!(reply, expected);
        assert_eq!(decode_runs_reply(&encode_runs_reply(&reply)), Ok(expected));
    }

    #[test]
    fn a_withheld_hosted_run_whose_gathered_twin_is_described_is_served_as_the_gathered_entry() {
        let gathered = entry_named("gathered", STARTED_AT_NS);
        let reply = assemble_runs_reply(
            ROBOT,
            Some((
                RunFold {
                    entries: vec![gathered.clone()],
                    skipped: Vec::new(),
                },
                RunsCompleteness::Settled,
            )),
            HostedServe {
                entries: Vec::new(),
                undescribable: vec![withheld(
                    RUN_TEXT,
                    "the hosted entry carries an empty graph.yaml",
                )],
            },
        );
        let expected = served_reply(vec![gathered], RunsCompleteness::Settled);
        assert_eq!(reply, expected);
        assert_eq!(decode_runs_reply(&encode_runs_reply(&reply)), Ok(expected));
    }

    /// The fold reads `CERULION_HOME` at serve time, so the arm that needs a
    /// readable run directory runs in a child process with its own environment;
    /// setting the variable here would race every other test in this binary.
    #[cfg(unix)]
    #[test]
    fn through_the_decision_a_gathered_run_is_served_beside_the_hosted_runs_and_deduped_once() {
        let parent = std::os::unix::process::parent_id().to_string();
        if std::env::var_os(GATHERED_CHILD_ENV).is_some_and(|v| v == parent.as_str()) {
            gathered_beside_hosted_in_this_process();
            println!("{GATHERED_CHILD_DONE}");
            return;
        }
        let home_dir = tempfile::tempdir().expect("a temp CERULION_HOME");
        let home = std::fs::canonicalize(home_dir.path()).expect("canonicalize CERULION_HOME");
        std::fs::create_dir_all(home.join("runs")).expect("the runs root");
        let out = std::process::Command::new(std::env::current_exe().expect("the test binary"))
            .args([
                "--exact",
                "transport::network::hosted_runs_serve_tests::\
                 through_the_decision_a_gathered_run_is_served_beside_the_hosted_runs_and_deduped_once",
                "--nocapture",
                "--test-threads=1",
            ])
            .env(GATHERED_CHILD_ENV, std::process::id().to_string())
            .env("CERULION_HOME", &home)
            .output()
            .expect("spawn the child test");
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            out.status.success() && stdout.contains(GATHERED_CHILD_DONE),
            "the child failed or never ran its arm ({}):\n{stdout}\n{}",
            out.status,
            String::from_utf8_lossy(&out.stderr)
        );
    }

    fn gathered_beside_hosted_in_this_process() {
        let run_dir = run_registry::run_dir_root()
            .expect("the child's CERULION_HOME")
            .join("perception");
        std::fs::create_dir_all(&run_dir).expect("the run directory");
        std::fs::write(run_dir.join(run_artifacts::GRAPH_YAML_FILE), GATHERED_YAML)
            .expect("write graph.yaml");
        std::fs::write(run_dir.join(run_artifacts::RUN_JSON_FILE), GATHERED_JSON)
            .expect("write run.json");
        let namespace = crate::testing::iceoryx_test_config();
        let source = source_on(namespace.clone());
        let _writer = RunHandle::publish_on_config(
            &namespace,
            RunRecord {
                remote_visible: true,
                run_id: RUN,
                supervisor_pid: std::process::id(),
                run_started_at_ns: 20,
                state: RunState::Live,
                graph_name: "perception".to_string(),
                run_dir: run_dir.to_string_lossy().into_owned(),
            },
        )
        .expect("publish a live registry writer");
        let host_twin = |started_at_ns| {
            source.hosted.host(
                RUN,
                HostedRun {
                    entry: entry_named("hosted", started_at_ns),
                    live: Arc::new(AtomicBool::new(true)),
                    fires: None,
                },
            )
        };
        let gathered = RunEntry {
            run_id: RUN_TEXT.to_string(),
            graph_name: "perception".to_string(),
            run_started_at_ns: 20,
            state: RunEntryState::Live,
            graph_yaml: GATHERED_YAML.to_string(),
            run_json: GATHERED_JSON.to_string(),
        };

        let bad = source.hosted.host(BAD_RUN, bad_hosted_run());
        let _earlier_twin = host_twin(10);
        let reply = serve_until(&source, |reply| {
            reply.runs.iter().any(|e| e.graph_name == "perception")
        });
        let expected = RunsReply {
            undescribable: vec![withheld(
                BAD_RUN_TEXT,
                "the hosted entry carries an empty graph.yaml",
            )],
            ..served_reply(vec![gathered], RunsCompleteness::not_established())
        };
        assert_eq!(
            reply, expected,
            "the gathered run started later, so it survives its hosted twin, and the bad \
             hosted entry hides nothing"
        );
        assert_eq!(decode_runs_reply(&encode_runs_reply(&reply)), Ok(expected));

        drop(bad);
        let _later_twin = host_twin(30);
        let reply = serve_until(&source, |reply| reply.completeness.is_settled());
        assert_eq!(
            reply,
            served_reply(vec![entry_named("hosted", 30)], RunsCompleteness::Settled),
            "the hosted twin started later, so it survives the gathered run"
        );
    }
}

#[cfg(test)]
mod fires_serve_tests {
    use super::*;
    use crate::clock::VirtualClock;
    use crate::fire_tap::{FireBody, FireCause, FireFlags, FireRecord, FireTap, FireTapConfig};
    use crate::transport::cerulion_q::{
        decode_fires_reply, encode_fires_reply, format_run_id, FiresOutcome, FiresReply, RunEntry,
    };
    use crate::transport::hosted_runs::{HostedRun, HostedRunGuard};
    use crate::transport::run_registry::RunState;

    const ROBOT: &str = "temi";
    const RUN: u128 = 0x5d1c_0000_0000_0000_0000_0000_0000_9e02;
    const RUN_TEXT: &str = "0x5d1c0000000000000000000000009e02";
    const CAPACITY: usize = 64;
    const ANSWER_CEILING: Duration = Duration::from_secs(10);

    struct DenyAll;
    impl DemandAuthorizer for DenyAll {
        fn authorize_demand(&self, _subject: &DemandSubject, resource: &str) -> DemandDecision {
            DemandDecision::deny(format!("test: no access to {resource}"))
        }
    }

    struct Tapped {
        hosted: HostedRuns,
        tap: Arc<FireTap>,
        clock: Arc<VirtualClock>,
        in_tick: Vec<Arc<AtomicU64>>,
        _guard: HostedRunGuard,
    }

    fn host(hosted: &HostedRuns, fires: Option<Arc<FireTap>>) -> HostedRunGuard {
        hosted.host(
            RUN,
            HostedRun {
                entry: RunEntry::new(RUN, "temi", 1, RunState::Live, "name: temi\n", "{}\n")
                    .expect("a well-formed entry"),
                live: Arc::new(AtomicBool::new(true)),
                fires,
            },
        )
    }

    fn tapped() -> Tapped {
        let clock = Arc::new(VirtualClock::new());
        clock.set(88_100_000_000);
        let in_tick: Vec<Arc<AtomicU64>> = (0..3).map(|_| Arc::new(AtomicU64::new(0))).collect();
        let tap = Arc::new(FireTap::new(
            FireTapConfig {
                capacity: CAPACITY,
                lease: Duration::from_secs(5),
            },
            3,
            in_tick.clone(),
            clock.clone(),
        ));
        let hosted = HostedRuns::default();
        let guard = host(&hosted, Some(Arc::clone(&tap)));
        Tapped {
            hosted,
            tap,
            clock,
            in_tick,
            _guard: guard,
        }
    }

    fn body(at_ns: u64, node: u16, cause: FireCause, wrote: u64) -> FireBody {
        FireBody {
            at_ns,
            dur_ns: 38_211,
            node,
            cause,
            flags: FireFlags(0),
            wrote,
        }
    }

    fn decide(hosted: &HostedRuns, after: Option<u64>) -> FiresReply {
        fires_serve_decision_for_test(hosted, &AllowAllAuthorizer, ROBOT, RUN, after)
    }

    #[test]
    fn a_get_for_a_run_this_host_does_not_host_answers_unknown_run() {
        let hosted = HostedRuns::default();
        assert_eq!(
            decide(&hosted, None),
            FiresReply {
                version: 1,
                robot: ROBOT.to_string(),
                run_id: RUN_TEXT.to_string(),
                outcome: FiresOutcome::UnknownRun,
            }
        );
        let other =
            fires_serve_decision_for_test(&hosted, &AllowAllAuthorizer, ROBOT, 0x2a, Some(9));
        assert_eq!(
            other.run_id,
            format_run_id(0x2a),
            "the reply names the run the GET asked for"
        );
        assert_eq!(other.outcome, FiresOutcome::UnknownRun);
    }

    #[test]
    fn a_run_hosted_without_a_tap_answers_not_served() {
        let hosted = HostedRuns::default();
        let _guard = host(&hosted, None);
        assert_eq!(
            decide(&hosted, Some(0)),
            FiresReply {
                version: 1,
                robot: ROBOT.to_string(),
                run_id: RUN_TEXT.to_string(),
                outcome: FiresOutcome::NotServed,
            }
        );
    }

    /// A refused GET completes while the hosted slot is locked, so it never
    /// read it, and the tap stays disarmed: a denied party cannot switch the
    /// recording on.
    #[test]
    fn a_denied_get_is_refused_without_reading_the_slot_or_arming_the_tap() {
        let run = tapped();
        let held = run.hosted.hold_lock_for_test();
        let (tx, rx) = std::sync::mpsc::channel();
        let serving = run.hosted.clone();
        let server = std::thread::spawn(move || {
            let _ = tx.send(fires_serve_decision_for_test(
                &serving, &DenyAll, ROBOT, RUN, None,
            ));
        });
        let answer = rx.recv_timeout(ANSWER_CEILING);
        drop(held);
        server.join().expect("the serve thread");

        assert_eq!(
            answer.expect("a denied fires GET completed while the hosted slot was locked"),
            FiresReply {
                version: 1,
                robot: ROBOT.to_string(),
                run_id: RUN_TEXT.to_string(),
                outcome: FiresOutcome::Refused {
                    reason: "test: no access to <fires: node fire telemetry>".to_string(),
                },
            }
        );
        assert!(!run.tap.stats().armed, "a refused GET arms nothing");
        run.tap.push(body(1, 0, FireCause::Period, 1));
        assert_eq!(run.tap.stats().recorded, 0);
    }

    #[test]
    fn the_first_get_arms_the_tap_from_now_and_the_next_reads_the_rows_after_it() {
        let run = tapped();
        run.tap.push(body(1, 0, FireCause::Period, 1));
        assert_eq!(
            decide(&run.hosted, None).outcome,
            FiresOutcome::Served {
                now_ns: 88_100_000_000,
                armed_since_ns: 88_100_000_000,
                next: 0,
                lost: 0,
                in_tick: Vec::new(),
                fires: Vec::new(),
            },
            "a fire before the first GET was not recorded"
        );

        run.tap
            .push(body(88_111_000_000, 0, FireCause::Period, 0b1));
        run.tap.push(body(88_112_000_000, 1, FireCause::Data, 0b10));
        run.clock.set(88_123_456_789);
        let reply = decide(&run.hosted, Some(0));
        assert_eq!(
            reply.outcome,
            FiresOutcome::Served {
                now_ns: 88_123_456_789,
                armed_since_ns: 88_100_000_000,
                next: 2,
                lost: 0,
                in_tick: Vec::new(),
                fires: vec![
                    FireRecord {
                        seq: 1,
                        at_ns: 88_111_000_000,
                        dur_ns: 38_211,
                        node: 0,
                        cause: FireCause::Period,
                        flags: FireFlags(0),
                        wrote: 0b1,
                    },
                    FireRecord {
                        seq: 2,
                        at_ns: 88_112_000_000,
                        dur_ns: 38_211,
                        node: 1,
                        cause: FireCause::Data,
                        flags: FireFlags(0),
                        wrote: 0b10,
                    },
                ],
            }
        );
        assert_eq!(
            decode_fires_reply(&encode_fires_reply(&reply)),
            Ok(reply),
            "the bytes a GET carries decode to the reply the decision built"
        );
    }

    /// `-` reads from now: rows recorded before a `-` GET belong to an earlier
    /// lease or another desk, and a GET after 0 would return them.
    #[test]
    fn a_from_now_get_skips_the_rows_recorded_before_it() {
        let run = tapped();
        decide(&run.hosted, None);
        run.tap.push(body(1, 0, FireCause::Period, 0));
        run.tap.push(body(2, 1, FireCause::Data, 0));
        let FiresOutcome::Served {
            next, lost, fires, ..
        } = decide(&run.hosted, None).outcome
        else {
            panic!("a hosted tap is served");
        };
        assert_eq!((next, lost, fires.len()), (2, 0, 0));
    }

    #[test]
    fn records_the_ring_overwrote_before_the_read_are_counted_lost() {
        let run = tapped();
        decide(&run.hosted, None);
        for at_ns in 1..=100 {
            run.tap.push(body(at_ns, 2, FireCause::Data, 0));
        }
        let FiresOutcome::Served {
            next, lost, fires, ..
        } = decide(&run.hosted, Some(0)).outcome
        else {
            panic!("a hosted tap is served");
        };
        assert_eq!((next, lost, fires.len()), (100, 36, CAPACITY));
        assert_eq!(
            fires.iter().map(|f| f.seq).collect::<Vec<_>>(),
            (37..=100).collect::<Vec<_>>()
        );
        assert_eq!(fires[0].at_ns, 37);

        let FiresOutcome::Served {
            next, lost, fires, ..
        } = decide(&run.hosted, Some(next)).outcome
        else {
            panic!("a hosted tap is served");
        };
        assert_eq!((next, lost, fires.len()), (100, 0, 0));
    }

    #[test]
    fn a_page_holds_at_most_the_reply_cap_and_the_next_get_reads_on() {
        let clock = Arc::new(VirtualClock::new());
        let tap = Arc::new(FireTap::new(
            FireTapConfig {
                capacity: 1024,
                lease: Duration::from_secs(5),
            },
            1,
            vec![Arc::new(AtomicU64::new(0))],
            clock,
        ));
        let hosted = HostedRuns::default();
        let _guard = host(&hosted, Some(Arc::clone(&tap)));
        decide(&hosted, None);
        for at_ns in 1..=600 {
            tap.push(body(at_ns, 0, FireCause::Data, 0));
        }
        let first = decide(&hosted, Some(0));
        let FiresOutcome::Served { next, fires, .. } = &first.outcome else {
            panic!("a hosted tap is served");
        };
        assert_eq!((*next, fires.len()), (512, cerulion_q::MAX_FIRES_PER_REPLY));
        assert_eq!(
            decode_fires_reply(&encode_fires_reply(&first)),
            Ok(first.clone())
        );

        let FiresOutcome::Served { next, fires, .. } = decide(&hosted, Some(*next)).outcome else {
            panic!("a hosted tap is served");
        };
        assert_eq!((next, fires.len()), (600, 88));
        assert_eq!(fires[0].seq, 513);
    }

    #[test]
    fn in_tick_names_each_node_inside_a_tick_with_its_start() {
        let run = tapped();
        run.in_tick[2].store(88_123_100_000, Ordering::Release);
        let FiresOutcome::Served { in_tick, .. } = decide(&run.hosted, None).outcome else {
            panic!("a hosted tap is served");
        };
        assert_eq!(in_tick, vec![(2, 88_123_100_000)]);

        run.in_tick[2].store(0, Ordering::Release);
        run.in_tick[0].store(5, Ordering::Release);
        let FiresOutcome::Served { in_tick, .. } = decide(&run.hosted, Some(0)).outcome else {
            panic!("a hosted tap is served");
        };
        assert_eq!(in_tick, vec![(0, 5)]);
    }

    #[test]
    fn each_get_extends_the_lease_and_the_tap_disarms_once_gets_stop() {
        let run = tapped();
        decide(&run.hosted, None);
        run.clock.set(92_100_000_000);
        decide(&run.hosted, Some(0));
        run.clock.set(93_100_000_000);
        assert!(
            run.tap.stats().armed,
            "the second GET moved the lease to 5 s after it"
        );
        run.clock.set(97_099_999_999);
        assert!(run.tap.stats().armed);
        run.clock.set(97_100_000_000);
        assert!(!run.tap.stats().armed, "no GET for 5 s disarms the tap");
    }
}
