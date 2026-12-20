// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cerulion_bagd::{run_bagd, BagdConfig, BagdSummary, RecordedTopic, RECORDED_TOPIC_FORMAT};
use cerulion_cli_engine::graph_cmd::{cdylib_name, resolve_recorded_topics};
use cerulion_cli_engine::run_dir::{
    render_hosted_run_manifest, EndpointPort, FireTelemetryDecl, HostedRunSpec, RunEndpoint,
};
use cerulion_cli_engine::schema_cmd::parse_builtin_schemas;
use cerulion_core::clock::{Clock, RealClock};
use cerulion_core::dynamic::{FrameWalker, SchemaSet, WireLayout};
use cerulion_core::fire_tap::{
    FireTap, FireTapConfig, FireTapStats, FIRE_TAP_DEFAULT_CAPACITY, FIRE_TAP_DEFAULT_LEASE,
};
use cerulion_core::graph::{
    parse_graph, resolve_ingress_schema_hash, resolve_output_topic, DylibNodeEntry, GraphConfig,
    GraphTopology, NodeDef, NodeEntry, NodeInfo, NodeTickPanicRecords, RunTopology,
};
use cerulion_core::transport::cerulion_q::{RunEntry, RunEntryError, FIRES_WIRE_VERSION};
use cerulion_core::transport::gateway::{
    GatewayEgressPolicy, GatewayIngressEntry, GatewayPlan, GatewayRuntime, SchemaServing,
    TopicSchema,
};
use cerulion_core::transport::hosted_runs::{HostedRun, HostedRunGuard, HostedRuns};
use cerulion_core::transport::network::{NetworkConfig, NetworkManager};
use cerulion_core::transport::run_registry::{mint_run_id, RunState};
use cerulion_core::transport::{
    recording_tap_buffer_depth, TopicServiceConfig, TransportConfig, TransportKind,
    TransportManager, RECORDING_SUBSCRIBER_MAX_BORROWED, SUBSCRIBER_MAX_BORROWED_HELD,
    TRANSPORT_KIND,
};
use cerulion_core::wire::{MaxSliceLen, WireHeader};
use cerulion_core::{CerulionPublisher, GraphRuntime, LanAccess};
use cerulion_mdns::MdnsAdvertiseGuard;
use iceoryx2::config::Config as IoxConfig;
use iceoryx2::prelude::{FilePath, SemanticString};
use serde::Serialize;

use crate::config::{validate_robot_name, EmbeddedConfig, RemoteRelay};
use crate::encode::encode_json;
use crate::error::{codes, EmbedError};
use crate::remote::{Bound, HostedPlane, RemoteStart};
use crate::subscribe::{Subscription, SubscriptionCounts};

/// The listen endpoints, connect locators and robot name the first start
/// fixed for the process.
struct ProcessTransportIdentity {
    listen: Vec<String>,
    connect: Vec<String>,
    robot: String,
}

static PROCESS_TRANSPORT_IDENTITY: OnceLock<Mutex<Option<ProcessTransportIdentity>>> =
    OnceLock::new();

/// Set while one [`EmbeddedRuntime`] in this process owns the network
/// gateway. See [`GatewayLease`].
static GATEWAY_OWNED: AtomicBool = AtomicBool::new(false);

/// Exclusive ownership of the gateway on the process-wide transport manager.
///
/// Every runtime with the same identity shares one manager, and its
/// announcements and bridge flags carry no owner. A gateway start resets
/// all of them to the quiescent baseline (see [`quiesce`]), which is correct
/// only when no other runtime has a live gateway on that manager, so a
/// second runtime with listen endpoints or connect locators is refused while
/// one holds this lease.
struct GatewayLease(());

impl GatewayLease {
    fn acquire() -> Result<Self, EmbedError> {
        GATEWAY_OWNED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .map(|_| Self(()))
            .map_err(|_| {
                EmbedError::BadState(
                    "another embedded runtime in this process owns the network gateway; stop it before starting a runtime with listen endpoints or connect locators".to_string(),
                )
            })
    }
}

impl Drop for GatewayLease {
    fn drop(&mut self) {
        GATEWAY_OWNED.store(false, Ordering::Release);
    }
}

/// TEST SEAM: whether a runtime in this process holds the gateway lease.
#[cfg(any(test, feature = "test-helpers"))]
#[doc(hidden)]
pub fn gateway_owned_for_test() -> bool {
    GATEWAY_OWNED.load(Ordering::Acquire)
}

/// A gateway runtime's hold on the shared manager. Taking it claims the
/// [`GatewayLease`] and then resets the manager to the quiescent baseline;
/// dropping it resets the manager again and only then frees the lease, so
/// no other runtime can start a gateway before the reset is done.
struct GatewayOwnership {
    manager: Arc<TransportManager>,
    /// The ingress topics this run's gateway bridges. The gateway leaves
    /// each bridge registered on the manager when it stops, so the release
    /// unregisters them before a later start registers its own. A topic
    /// another user of the manager bridged before the lease is left out: the
    /// gateway cannot register it, and the release must not take it away.
    ingress: Vec<String>,
    // Declared last: fields drop in declaration order, so the lease is
    // released after everything else this hold owns.
    _lease: GatewayLease,
}

impl GatewayOwnership {
    fn acquire(manager: &Arc<TransportManager>, ingress: Vec<String>) -> Result<Self, EmbedError> {
        let lease = GatewayLease::acquire()?;
        quiesce(manager);
        let ingress = match manager.network() {
            Some(network) => ingress
                .into_iter()
                .filter(|topic| !network.is_ingress_registered(topic))
                .collect(),
            None => ingress,
        };
        Ok(Self {
            manager: Arc::clone(manager),
            ingress,
            _lease: lease,
        })
    }
}

impl Drop for GatewayOwnership {
    fn drop(&mut self) {
        quiesce(&self.manager);
        release_ingress(&self.manager, &self.ingress);
    }
}

/// Unregister each ingress bridge in `topics` and take the topic out of the
/// manager's demand GETs. A topic with no bridge (a build that failed before
/// the gateway registered it) is skipped. Logs a failure and never returns
/// one, so it can run on every teardown path.
fn release_ingress(manager: &TransportManager, topics: &[String]) {
    let Some(network) = manager.network() else {
        return;
    };
    for topic in topics {
        network.remove_ingress_demand_keepalive(topic);
        if network.is_ingress_registered(topic) {
            if let Err(error) = manager.unregister_ingress_topic(topic) {
                tracing::warn!(topic = %topic, error = %error, "could not release an ingress bridge");
            }
        }
    }
}

/// Reset the manager-wide gateway state to the quiescent baseline: LAN
/// access paired, no egress topic announced (the bare robot-identity token
/// stays), no bridge flag registered and the latched catalog serving empty
/// (schemas, hashes, boot topics and observed frames).
/// Idempotent; it logs a failure and never returns one, so it can run on
/// every teardown path. Call it only while no gateway drives the manager.
fn quiesce(manager: &TransportManager) {
    if let Some(network) = manager.network() {
        network.set_lan_access(LanAccess::Paired);
        // Paired already withdraws every announce; this repairs a teardown
        // that stopped part-way.
        network.withdraw_announcements_except(&[]);
    }
    if let Err(error) = manager.bridge_manager().unregister_topics_except(&[]) {
        tracing::warn!(error = %error, "could not drop the gateway's bridge flags");
    }
    if let Some(live) = manager
        .network()
        .and_then(|network| network.query_surface_serving_handles())
    {
        live.serve_nothing();
    }
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
/// Runtime lifecycle state.
pub enum RuntimeState {
    /// No runtime has been started.
    Idle,
    /// Runtime startup is in progress.
    Starting,
    /// Runtime is accepting publishes.
    Running,
    /// Runtime shutdown is in progress.
    Stopping,
    /// Runtime has stopped.
    Stopped,
    /// A graph finished on its own after a node requested shutdown. The
    /// gateway, recorder, and app publishers keep their resources until
    /// `stop`, which finalizes the recording; `publish` is refused.
    Finished,
    /// Startup or a runtime component failed.
    Failed,
}

#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
/// The remote plane a start hosts, or a plane in this process that did not
/// stop.
pub struct RemoteStatus {
    /// The endpoint id desks dial and authenticate.
    pub endpoint_id: String,
    /// The local sockets the endpoint is bound to. An unspecified address
    /// (`0.0.0.0` or `[::]`) means every interface.
    pub bound_sockets: Vec<String>,
    /// Why the plane did not stop, when a stop, a restart or a teardown in an
    /// unwind failed to close it. The plane may still answer, and no plane
    /// binds again in this process. Left out of the status JSON while the
    /// plane serves.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stop_error: Option<String>,
    /// Why remote is off for this run: the start had `remote.enabled`, but
    /// an earlier plane did not stop, so the graph starts without a plane.
    /// Left out of the status JSON otherwise.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub off_reason: Option<String>,
}

#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
/// The last error exposed in runtime status.
pub struct LastError {
    /// Stable error code.
    pub code: i32,
    /// Human-readable error message.
    pub message: String,
}

#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
/// A graph node whose tick panicked. The graph runtime contains the panic:
/// the node does not run again, and the rest of the graph keeps running.
pub struct NodeFailure {
    /// The node's graph id.
    pub node_id: String,
    /// The node's first panic message.
    pub message: String,
}

/// The nodes of the current graph whose tick panicked, in graph order.
///
/// Read while the graph runs: [`Self::list`] and the status JSON read the
/// graph runtime's records at the time of the read. A clone keeps the list
/// as it was when cloned, so a cloned [`Status`] is a snapshot. The records
/// stay readable after `stop`; the next start whose config parses and
/// passes its path checks clears them, also when that start then fails.
#[derive(Default)]
pub struct NodeFailures {
    source: FailureSource,
}

enum FailureSource {
    /// The records the graph's tick callbacks write.
    Live(NodeTickPanicRecords),
    /// A fixed list: empty before a graph is built, or the list a clone read.
    Snapshot(Vec<NodeFailure>),
}

impl Default for FailureSource {
    fn default() -> Self {
        Self::Snapshot(Vec::new())
    }
}

impl NodeFailures {
    fn live(records: NodeTickPanicRecords) -> Self {
        Self {
            source: FailureSource::Live(records),
        }
    }

    /// The failed nodes, in graph order.
    pub fn list(&self) -> Vec<NodeFailure> {
        match &self.source {
            FailureSource::Live(records) => records
                .snapshot()
                .into_iter()
                .map(|(node_id, message)| NodeFailure { node_id, message })
                .collect(),
            FailureSource::Snapshot(list) => list.clone(),
        }
    }
}

impl Clone for NodeFailures {
    fn clone(&self) -> Self {
        Self {
            source: FailureSource::Snapshot(self.list()),
        }
    }
}

impl PartialEq for NodeFailures {
    fn eq(&self, other: &Self) -> bool {
        // Two reads of one live view could straddle a new panic.
        std::ptr::eq(self, other) || self.list() == other.list()
    }
}

impl Eq for NodeFailures {}

impl std::fmt::Debug for NodeFailures {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.debug_list().entries(self.list()).finish()
    }
}

impl Serialize for NodeFailures {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.list().serialize(serializer)
    }
}

/// The node fire telemetry of the run this runtime describes to desks.
///
/// Read while the run is hosted: [`Self::stats`] and the status JSON read the
/// run's fire tap at the time of the read, so `armed` turns false once the
/// lease of the last desk read runs out. A clone keeps the stats as they were
/// when cloned, so a cloned [`Status`] is a snapshot. `None` while no run
/// serves fires: before a start, after `stop`, for a start with no graph or
/// with no `listen` endpoint and no `connect` locator, for a start whose
/// gateway answers no request, and for a run the `runs` verb names
/// undescribable.
#[derive(Default)]
pub struct FireTelemetry {
    source: TelemetrySource,
}

enum TelemetrySource {
    /// The tap the graph's tick callbacks write.
    Live(Arc<FireTap>),
    /// Fixed stats: none while no run is hosted, or the stats a clone read.
    Snapshot(Option<FireTapStats>),
}

impl Default for TelemetrySource {
    fn default() -> Self {
        Self::Snapshot(None)
    }
}

impl FireTelemetry {
    fn live(tap: Arc<FireTap>) -> Self {
        Self {
            source: TelemetrySource::Live(tap),
        }
    }

    /// Whether a desk's `fires` lease is live, how many fires the tap
    /// recorded while armed (lost ones included) and how many it holds.
    pub fn stats(&self) -> Option<FireTapStats> {
        match &self.source {
            TelemetrySource::Live(tap) => Some(tap.stats()),
            TelemetrySource::Snapshot(stats) => *stats,
        }
    }
}

impl Clone for FireTelemetry {
    fn clone(&self) -> Self {
        Self {
            source: TelemetrySource::Snapshot(self.stats()),
        }
    }
}

impl PartialEq for FireTelemetry {
    fn eq(&self, other: &Self) -> bool {
        // Two reads of one live view could straddle a lease expiry.
        std::ptr::eq(self, other) || self.stats() == other.stats()
    }
}

impl Eq for FireTelemetry {}

impl std::fmt::Debug for FireTelemetry {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.stats().fmt(formatter)
    }
}

impl Serialize for FireTelemetry {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.stats().serialize(serializer)
    }
}

#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
/// The recorder totals written by a completed runtime.
pub struct RecorderSummary {
    /// Total user messages written.
    pub messages: u64,
    /// Number of topics with recorded messages.
    pub channels: usize,
    /// Total wire-frame bytes written.
    pub bytes: u64,
    /// Recorded message count by topic.
    pub per_topic: BTreeMap<String, u64>,
    /// Bag files produced by the recorder, in order.
    pub bag_paths: Vec<String>,
    /// First output path, when a bag was written.
    pub out_path: Option<String>,
}

#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
/// Deterministic runtime status snapshot.
pub struct Status {
    /// Lifecycle state.
    pub state: RuntimeState,
    /// Robot identity.
    pub robot: String,
    /// Parsed graph name, if configured.
    pub graph: Option<String>,
    /// Number of graph nodes.
    pub nodes: usize,
    /// Node types linked into the app library, sorted.
    pub linked_nodes: Vec<String>,
    /// Network listen endpoints.
    pub listen: Vec<String>,
    /// LAN access posture of the running gateway (`paired` or `open`).
    pub lan_access: Option<String>,
    /// Whether the `_cerulion._tcp` mDNS beacon is registered.
    pub mdns_advertised: bool,
    /// Configured recording path.
    pub record_path: Option<String>,
    /// Successful publish count by topic.
    pub published: BTreeMap<String, u64>,
    /// Poll counts by subscribed topic.
    pub subscribed: BTreeMap<String, SubscriptionCounts>,
    /// Recorder totals, available after stop.
    pub recorder: Option<RecorderSummary>,
    /// Most recent runtime error.
    pub last_error: Option<LastError>,
    /// Graph nodes whose tick panicked, in graph order. The state stays
    /// `running`: the graph keeps running without them.
    pub node_failures: NodeFailures,
    /// The remote plane this start serves; `None` when it hosts none or the
    /// plane stopped. After a plane in this process did not stop, this names
    /// it with its `stop_error` for the life of the process: the failed
    /// teardown writes it, and every later start of any runtime in the
    /// process writes it again from the process record, also a start that
    /// its config refuses. A start with `remote.enabled` then runs with
    /// remote off and adds `off_reason`. Remote off applies once a stop has
    /// failed: a start while the stop of another runtime still runs fails
    /// with code 18 and can retry. A teardown in an unwind writes no
    /// status, so this handle names that plane from the next start; the
    /// status an app reads names it at once.
    pub remote: Option<RemoteStatus>,
    /// The node fire telemetry of the run this start describes to desks;
    /// `null` in the JSON when it describes none.
    pub fire_telemetry: FireTelemetry,
}

impl Status {
    fn new(robot: String) -> Self {
        Self {
            state: RuntimeState::Idle,
            robot,
            graph: None,
            nodes: 0,
            linked_nodes: crate::nodes::linked_node_types(),
            listen: Vec::new(),
            lan_access: None,
            mdns_advertised: false,
            record_path: None,
            published: BTreeMap::new(),
            subscribed: BTreeMap::new(),
            recorder: None,
            last_error: None,
            node_failures: NodeFailures::default(),
            remote: None,
            fire_telemetry: FireTelemetry::default(),
        }
    }
}

/// A hook a test runs between a start's build and its commit.
#[cfg(any(test, feature = "test-helpers"))]
type BeforeCommitHook = Box<dyn FnOnce(&TransportManager) + Send>;

/// A hook a test runs on the graph thread, with the execution trace the
/// run kept, once the graph loop has returned.
#[cfg(any(test, feature = "test-helpers"))]
type GraphExitHook = Box<dyn FnOnce(&[cerulion_core::TraceEntry]) + Send>;

/// How far ahead of the runtime clock a caller stamp may be, in
/// nanoseconds (one second). [`EmbeddedRuntime::publish_stamped`] refuses a
/// stamp further ahead.
pub const MAX_PUBLISH_STAMP_LEAD_NS: u64 = 1_000_000_000;

/// The wire stamp of an app frame published at clock time `now_ns`: the
/// caller's `stamp_ns` when it is given, else `now_ns`. A caller stamp more
/// than [`MAX_PUBLISH_STAMP_LEAD_NS`] ahead of `now_ns` is refused.
fn frame_stamp(now_ns: u64, stamp_ns: Option<u64>) -> Result<u64, EmbedError> {
    match stamp_ns {
        None => Ok(now_ns),
        Some(stamp) if stamp <= now_ns.saturating_add(MAX_PUBLISH_STAMP_LEAD_NS) => Ok(stamp),
        Some(stamp) => Err(EmbedError::InvalidArgument(format!(
            "publish stamp {stamp} ns is more than {MAX_PUBLISH_STAMP_LEAD_NS} ns ahead of the runtime clock ({now_ns} ns)"
        ))),
    }
}

/// Synchronous owner of embedded graph, gateway, recorder, and publisher resources.
/// Dropping it stops and joins whatever is still running.
pub struct EmbeddedRuntime {
    files_dir: PathBuf,
    robot_name: String,
    status: Arc<Mutex<Status>>,
    /// The clock a start gives the process transport manager when it
    /// creates it. Every frame published in this process, by a graph node
    /// or by the app, takes its wire stamp from the manager's clock, and the
    /// graph runs on it. A frame from a LAN peer keeps its sender's stamp.
    clock: Arc<dyn Clock>,
    /// The committed run. A start builds its run off to the side and stores
    /// it here only once the commit succeeds.
    run: Option<Run>,
    #[cfg(any(test, feature = "test-helpers"))]
    before_commit: Option<BeforeCommitHook>,
    #[cfg(any(test, feature = "test-helpers"))]
    graph_exit: Option<GraphExitHook>,
}

/// Every component one start owns. A start fills it step by step; the
/// teardown in [`Run::shutdown`] (also run by `Drop`, so a panic mid-build
/// tears down too) stops whatever was filled in a safe order.
struct Run {
    /// The run as desks read it: hosted by the commit, withdrawn first by
    /// the teardown, so the run stops being described before anything it
    /// describes goes down.
    hosted: Option<HostedRunHold>,
    /// What the commit hosts, made with the graph.
    hosted_plan: Option<HostedRunPlan>,
    /// The remote plane: bound by the build, served by the commit, stopped
    /// first by the teardown.
    remote: Option<HostedPlane>,
    graph: Option<GraphWorker>,
    gateway: Option<GatewayWorker>,
    recorder: Option<RecorderWorker>,
    publishers: BTreeMap<String, PublisherState>,
    subscriptions: BTreeMap<String, Subscription>,
    /// Only `ownership` must drop after the workers: `shutdown` takes it
    /// last, and its own fields release the lease after the reset.
    ownership: Option<GatewayOwnership>,
    manager: Arc<TransportManager>,
    /// Orders a worker's failure against the commit. A worker records
    /// Failed while holding it, and the commit holds it from its failure
    /// check until the run is Running, so a failure lands wholly before
    /// the commit opens LAN access or wholly after the run started. It is
    /// separate from the status lock, so status reads never wait out the
    /// commit's network steps.
    commit_gate: Arc<Mutex<()>>,
}

struct GraphWorker {
    running: Arc<AtomicBool>,
    ready: Arc<AtomicBool>,
    thread: JoinHandle<Result<(), String>>,
}

/// The fire tap of a hosted run: the newest fires it holds, and how long
/// one desk read keeps it recording.
const FIRE_TAP_CONFIG: FireTapConfig = FireTapConfig {
    capacity: FIRE_TAP_DEFAULT_CAPACITY,
    lease: FIRE_TAP_DEFAULT_LEASE,
};

/// The endpoint id of the app that embeds the runtime, in a hosted run's
/// `run.json`.
const APP_ENDPOINT: &str = "app";

/// A built graph's run, as the commit hosts it. Only a start that owns the
/// gateway makes one: the gateway's query surface serves it.
struct HostedRunPlan {
    run_id: u128,
    /// Read after the fire tap went in, which sets each node's
    /// `reports_writes`.
    topology: RunTopology,
    fire_tap: Arc<FireTap>,
    /// Cleared by the graph thread when it exits for any reason.
    live: Arc<AtomicBool>,
}

/// A run the commit hosted. Dropping it withdraws the run.
struct HostedRunHold {
    _guard: HostedRunGuard,
    /// The tap the `fires` verb serves; `None` for a run the `runs` verb
    /// names undescribable, which serves no fires.
    fires: Option<Arc<FireTap>>,
}

/// Held by the graph thread: on any exit of the thread, an unwind included,
/// it clears the hosted run's `live` flag, so desks read the run as ending.
struct ClearOnExit(Arc<AtomicBool>);

impl Drop for ClearOnExit {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

struct GatewayWorker {
    exit: Arc<AtomicBool>,
    ready: Arc<AtomicBool>,
    thread: JoinHandle<Result<(), String>>,
    beacon: Arc<Mutex<BeaconSlot<MdnsAdvertiseGuard>>>,
}

struct RecorderWorker {
    shutdown: Arc<AtomicBool>,
    thread: JoinHandle<Result<BagdSummary, String>>,
}

/// The mDNS beacon of a gateway thread. The commit raises the beacon and
/// stores it here unless the thread already exited (`closed`); the thread's
/// exit closes the slot and withdraws whatever beacon it holds.
struct BeaconSlot<G> {
    closed: bool,
    guard: Option<G>,
}

/// Held by the gateway thread: on a normal return or an unwind it closes the
/// beacon slot, withdraws the beacon and clears `mdns_advertised`.
struct BeaconRelease<G> {
    slot: Arc<Mutex<BeaconSlot<G>>>,
    status: Arc<Mutex<Status>>,
}

impl<G> Drop for BeaconRelease<G> {
    fn drop(&mut self) {
        // Lock order: slot, then status (the commit's beacon step uses the
        // same order).
        let mut slot = lock_slot(&self.slot);
        slot.closed = true;
        drop(slot.guard.take());
        lock_status(&self.status).mdns_advertised = false;
    }
}

/// Store a beacon the commit raised, unless the gateway thread already
/// closed the slot. Returns the beacon when it was not stored, for the
/// caller to drop outside the lock.
fn install_beacon<G>(
    slot: &Mutex<BeaconSlot<G>>,
    status: &Arc<Mutex<Status>>,
    beacon: Option<G>,
) -> Option<G> {
    let mut slot = lock_slot(slot);
    if slot.closed {
        return beacon;
    }
    let advertised = beacon.is_some();
    slot.guard = beacon;
    lock_status(status).mdns_advertised = advertised;
    None
}

fn lock_slot<G>(slot: &Mutex<BeaconSlot<G>>) -> MutexGuard<'_, BeaconSlot<G>> {
    slot.lock().unwrap_or_else(|error| error.into_inner())
}

/// The recording file a start created. Dropping the reservation removes the
/// file while it is still armed, so a start that fails before bagd owns the
/// file leaves the name free; `disarm` hands the file to bagd.
struct RecordingReservation {
    path: PathBuf,
    armed: bool,
}

impl RecordingReservation {
    fn reserve(path: &Path, file: &str) -> Result<Self, EmbedError> {
        reserve_recording_path(path, file)?;
        Ok(Self {
            path: path.to_path_buf(),
            armed: true,
        })
    }

    fn disarm(&mut self) {
        self.armed = false;
    }
}

impl Drop for RecordingReservation {
    fn drop(&mut self) {
        if self.armed {
            // Best-effort cleanup of an already-failing start.
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

struct PublisherState {
    publisher: CerulionPublisher,
    /// The transport clock, which stamps graph node frames too: each app
    /// frame takes its wire stamp from it.
    clock: Arc<dyn Clock>,
    /// The schemas of the start, shared by its publishers: publish reads
    /// the JSON against `schema` in them.
    walker: Arc<FrameWalker>,
    schema: String,
    max_payload_bytes: usize,
    sequence: u32,
}

struct ResolvedPublish {
    topic: String,
    schema: String,
    schema_hash: u64,
    wire_fixed_size: u32,
    max_payload_bytes: usize,
    /// The deepest queue a graph input that reads this topic declares; 0
    /// when no graph input reads it.
    input_depth: usize,
}

struct ResolvedSubscribe {
    topic: String,
    schema: String,
    layout: WireLayout,
    depth: usize,
    /// An app publisher or a graph output of this run produces the topic.
    produced_in_run: bool,
}

struct GraphInputs {
    config: GraphConfig,
    factories: indexmap::IndexMap<String, Box<dyn NodeEntry>>,
    infos: indexmap::IndexMap<String, cerulion_core::graph::NodeInfo>,
}

/// Everything a start needs, resolved before it touches any shared state.
struct StartPlan {
    graph: Option<GraphInputs>,
    graph_name: Option<String>,
    nodes: usize,
    schemas: SchemaSet,
    publishes: Vec<ResolvedPublish>,
    subscribes: Vec<ResolvedSubscribe>,
    recorded_topics: Option<HashSet<String>>,
    recorded_graph_topics: Option<HashSet<String>>,
    listen: Vec<String>,
    connect: Vec<String>,
    /// `egress` is set but `listen` and `connect` are empty, so no gateway
    /// reads the list.
    inert_egress: bool,
    /// `ingress` is set, but the start builds no gateway or the gateway is
    /// paired, so no LAN frame reaches the listed topics.
    inert_ingress: Option<InertIngress>,
    /// Number of `ingress` topics, for the inert-ingress warning.
    ingress_topics: usize,
    gateway: Option<GatewayStartPlan>,
    remote: Option<RemotePlan>,
    recorder: Option<RecorderPlan>,
    #[cfg(any(test, feature = "test-helpers"))]
    graph_exit: Option<GraphExitHook>,
}

struct RemotePlan {
    state_root: PathBuf,
    relay: RemoteRelay,
    serving: SchemaServing,
    lan_access: LanAccess,
    teleop_allowed_topics: Vec<String>,
}

/// Why the `ingress` list of a start lets no LAN frame in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum InertIngress {
    /// `listen` and `connect` are empty: the start builds no gateway.
    NoGateway,
    /// `lan_access` is `paired`: the gateway opens no ingress bridge.
    Paired,
}

struct GatewayStartPlan {
    plan: GatewayPlan,
    /// The schema serving, with `served_topics` naming every served topic
    /// (graph outputs and publish topics, schema-less ones included).
    serving: SchemaServing,
    lan_access: LanAccess,
    mdns: bool,
}

struct RecorderPlan {
    config: BagdConfig,
    file: String,
    record_path: PathBuf,
    ready_file: PathBuf,
}

/// A failed build: the error, and the recorder totals its teardown wrote.
struct StartFailure {
    error: EmbedError,
    summary: Option<RecorderSummary>,
}

impl EmbeddedRuntime {
    /// Create an idle runtime for an existing absolute app files directory.
    pub fn new(files_dir: PathBuf, robot_name: String) -> Result<Self, EmbedError> {
        validate_robot_name(&robot_name)?;
        if !files_dir.is_absolute() || !files_dir.is_dir() {
            return Err(EmbedError::InvalidArgument(
                "files_dir must be an existing absolute directory".to_string(),
            ));
        }
        Ok(Self {
            files_dir,
            status: Arc::new(Mutex::new(Status::new(robot_name.clone()))),
            robot_name,
            clock: Arc::new(RealClock),
            run: None,
            #[cfg(any(test, feature = "test-helpers"))]
            before_commit: None,
            #[cfg(any(test, feature = "test-helpers"))]
            graph_exit: None,
        })
    }

    /// Start configured components and return after they are ready.
    pub fn start(&mut self, config_json: &str) -> Result<(), EmbedError> {
        if matches!(
            lock_status(&self.status).state,
            RuntimeState::Starting | RuntimeState::Running | RuntimeState::Stopping
        ) {
            return Err(EmbedError::BadState(
                "runtime is already starting or running".to_string(),
            ));
        }
        self.start_accepted(config_json)
    }

    /// TEST SEAM: give `clock`, in place of the real monotonic clock, to the
    /// process transport manager when a later start of this runtime creates
    /// it. The manager is process wide and keeps its first clock, so every
    /// runtime of a test binary shares one clock.
    #[cfg(any(test, feature = "test-helpers"))]
    #[doc(hidden)]
    pub fn set_clock_for_test(&mut self, clock: Arc<dyn Clock>) {
        self.clock = clock;
    }

    /// TEST SEAM: run `hook` once, on the next start, after every component
    /// is built and ready and before the start commits (opens LAN access,
    /// replays announces, raises the beacon and reports Running).
    #[cfg(any(test, feature = "test-helpers"))]
    #[doc(hidden)]
    pub fn set_before_commit_hook_for_test(
        &mut self,
        hook: impl FnOnce(&TransportManager) + Send + 'static,
    ) {
        self.before_commit = Some(Box::new(hook));
    }

    /// TEST SEAM: run `hook` once, for the next start's graph, on the graph
    /// thread after its loop returns and its exit is recorded, with the
    /// execution trace that run kept. `stop()` joins the graph thread, so the
    /// hook has run when it returns. The first start that gets past its plan
    /// takes the hook; when that start spawns no graph thread (no graph, or a
    /// failure before the spawn), the hook is dropped unrun. A start refused
    /// before its plan leaves the hook for the next start.
    #[cfg(any(test, feature = "test-helpers"))]
    #[doc(hidden)]
    pub fn set_graph_exit_hook_for_test(
        &mut self,
        hook: impl FnOnce(&[cerulion_core::TraceEntry]) + Send + 'static,
    ) {
        self.graph_exit = Some(Box::new(hook));
    }

    /// TEST SEAM: the id of the run this runtime hosts for desks, as the
    /// `runs` verb serves it, listed or named undescribable; `None` while it
    /// hosts none.
    #[cfg(any(test, feature = "test-helpers"))]
    #[doc(hidden)]
    pub fn hosted_run_id_for_test(&self) -> Option<String> {
        let run = self.run.as_ref()?;
        run.hosted.as_ref()?;
        run.hosted_plan
            .as_ref()
            .map(|hosted| cerulion_core::transport::cerulion_q::format_run_id(hosted.run_id))
    }

    pub(crate) fn start_accepted(&mut self, config_json: &str) -> Result<(), EmbedError> {
        // A component of a failed run or a finished graph may have left
        // siblings running; tear them down BEFORE the new config is
        // validated, so a rejected retry cannot leave the old gateway or
        // recorder active behind the refusal.
        if let Some(mut run) = self.run.take() {
            let (_summary, teardown_error) = run.shutdown();
            // The plane is stopped and the run withdrawn, even when the new
            // config is refused below.
            record_remote_teardown(&self.status);
            if let Some(error) = teardown_error {
                tracing::warn!(error = %error, "stopping components left by a previous run before restart");
            }
        }
        // Before the new config is checked, `status.remote` names only a
        // plane in this process that did not stop, from the process record:
        // the plane of the run above, or of any other runtime. A start that
        // the config refuses below also names it, and the restart goes on.
        record_remote_teardown(&self.status);
        let config = match EmbeddedConfig::parse(config_json) {
            Ok(config) => config,
            Err(error) => {
                set_error(&self.status, &error);
                return Err(error);
            }
        };
        if let Err(error) = config.validate_paths(&self.files_dir) {
            set_error(&self.status, &error);
            return Err(error);
        }
        let log_level = config.log_level;
        {
            let mut status = lock_status(&self.status);
            status.state = RuntimeState::Starting;
            status.graph = None;
            status.nodes = 0;
            // `nodes::register` may have run after this runtime was made.
            status.linked_nodes = crate::nodes::linked_node_types();
            status.listen = config.listen.clone();
            status.lan_access = None;
            status.mdns_advertised = false;
            status.record_path = None;
            status.published.clear();
            status.subscribed.clear();
            status.recorder = None;
            status.last_error = None;
            status.node_failures = NodeFailures::default();
            // A plane in this process that did not stop may still answer,
            // also when another runtime hosted it: every start names it
            // from the process record. The build below adds why remote is
            // off only when this start asks for remote.
            status.remote = None;
            status.fire_telemetry = FireTelemetry::default();
            name_unstopped_plane(&mut status);
        }
        let planned = install_iceoryx_config(&self.files_dir)
            .and_then(|()| self.plan_start(config))
            .and_then(|plan| Ok((self.transport_manager(&plan.listen, &plan.connect)?, plan)));
        let (manager, mut plan) = match planned {
            Ok(planned) => planned,
            Err(error) => {
                set_error(&self.status, &error);
                return Err(error);
            }
        };
        #[cfg(any(test, feature = "test-helpers"))]
        {
            plan.graph_exit = self.graph_exit.take();
        }
        // Set just before the build, so the build's lines use it. A start
        // refused before this point never touches the process-wide level; a
        // later failure (another runtime owns the gateway, a recording file
        // exists) drops `level`, which returns to the last kept level. A
        // restart without the key returns to `info`.
        let level = crate::log::set_level(log_level);
        let mut run = match build(&mut plan, manager, &self.status, &self.robot_name) {
            Ok(run) => run,
            Err(failure) => {
                let StartFailure { error, summary } = *failure;
                // The recorder thread is joined, so a later `stop()` cannot
                // recover its totals: keep them in status.
                lock_status(&self.status).recorder = summary;
                set_error(&self.status, &error);
                return Err(error);
            }
        };
        #[cfg(any(test, feature = "test-helpers"))]
        if let Some(hook) = self.before_commit.take() {
            hook(&run.manager);
        }
        if let Err(error) = commit(&mut run, &plan, &self.status, &self.robot_name) {
            let (summary, teardown_error) = run.shutdown();
            record_remote_teardown(&self.status);
            if let Some(teardown_error) = teardown_error {
                tracing::warn!(error = %teardown_error, "tearing down a start whose commit failed");
            }
            lock_status(&self.status).recorder = summary;
            set_error(&self.status, &error);
            return Err(error);
        }
        self.run = Some(run);
        if let Some(level) = level {
            level.keep();
        }
        Ok(())
    }

    /// The publish-JSON length limit for `topic`, the bound `encode_json`
    /// enforces after decoding. The JNI layer checks a Java string's UTF-16
    /// length against this before converting, since every UTF-16 unit costs
    /// at least one UTF-8 byte.
    pub fn publish_json_limit(&self, topic: &str) -> Result<usize, EmbedError> {
        if !matches!(lock_status(&self.status).state, RuntimeState::Running) {
            return Err(EmbedError::BadState(
                "publish requires a running runtime".to_string(),
            ));
        }
        let state = self
            .run
            .as_ref()
            .and_then(|run| run.publishers.get(topic))
            .ok_or_else(|| EmbedError::UnknownTopic(format!("unknown publish topic '{topic}'")))?;
        Ok(crate::encode::max_publish_json_len(state.max_payload_bytes))
    }

    /// Refuse `stamp_ns` for a publish on `topic` when it is more than
    /// [`MAX_PUBLISH_STAMP_LEAD_NS`] ahead of the clock, the same check
    /// [`publish_stamped`](Self::publish_stamped) makes. The JNI layer runs it
    /// after [`publish_json_limit`](Self::publish_json_limit) and before it
    /// reads the message, so a stamped publish checks the state, the topic,
    /// the stamp and then the message.
    pub(crate) fn check_publish_stamp(&self, topic: &str, stamp_ns: u64) -> Result<(), EmbedError> {
        let state = self
            .run
            .as_ref()
            .and_then(|run| run.publishers.get(topic))
            .ok_or_else(|| EmbedError::UnknownTopic(format!("unknown publish topic '{topic}'")))?;
        frame_stamp(state.clock.now_ns(), Some(stamp_ns)).map(drop)
    }

    /// Test seam: the publish-decision test needs a running status without a
    /// live transport.
    #[cfg(test)]
    pub(crate) fn mark_running_for_test(&mut self) {
        set_state(&self.status, RuntimeState::Running);
    }

    /// Publish a JSON object and return its wire sequence number. The frame
    /// is stamped with the runtime clock's time.
    pub fn publish(&mut self, topic: &str, json: &str) -> Result<u32, EmbedError> {
        self.publish_with_stamp(topic, json, None)
    }

    /// Publish a JSON object stamped `stamp_ns` and return its wire sequence
    /// number. `stamp_ns` is in nanoseconds on the runtime clock's base, the
    /// base of the stamp [`publish`](Self::publish) takes. A stamp in the
    /// past is taken as is; one more than [`MAX_PUBLISH_STAMP_LEAD_NS`] ahead
    /// of the clock is refused with [`EmbedError::InvalidArgument`] and
    /// sends nothing.
    pub fn publish_stamped(
        &mut self,
        topic: &str,
        json: &str,
        stamp_ns: u64,
    ) -> Result<u32, EmbedError> {
        self.publish_with_stamp(topic, json, Some(stamp_ns))
    }

    /// Publish a JSON object stamped with `stamp_ns`, or with the runtime
    /// clock's time when it is `None`.
    pub(crate) fn publish_with_stamp(
        &mut self,
        topic: &str,
        json: &str,
        stamp_ns: Option<u64>,
    ) -> Result<u32, EmbedError> {
        if !matches!(lock_status(&self.status).state, RuntimeState::Running) {
            return Err(EmbedError::BadState(
                "publish requires a running runtime".to_string(),
            ));
        }
        let state = self
            .run
            .as_mut()
            .and_then(|run| run.publishers.get_mut(topic))
            .ok_or_else(|| EmbedError::UnknownTopic(format!("unknown publish topic '{topic}'")))?;
        let timestamp = frame_stamp(state.clock.now_ns(), stamp_ns)?;
        let sequence = state.sequence;
        let frame = encode_json(
            &state.walker,
            &state.schema,
            json,
            state.max_payload_bytes,
            timestamp,
            sequence,
        )?;
        let mut loan = state
            .publisher
            .loan_raw_uninit(frame.len())
            .map_err(|error| EmbedError::Publish(error.to_string()))?;
        for (destination, source) in loan.bytes_uninit_mut().iter_mut().zip(frame.iter()) {
            destination.write(*source);
        }
        // SAFETY: the loop copies every byte of the complete frame into the loan.
        let loan = unsafe { loan.assume_init() };
        state
            .publisher
            .send_raw_loan(loan)
            .map_err(|error| EmbedError::Publish(error.to_string()))?;
        state.publisher.check_subscriber_events();
        state.sequence = state.sequence.wrapping_add(1);
        if let Err(error) = state.publisher.notify_sent_sample() {
            tracing::debug!(topic, error = %error, "notify failed after embedded publish");
        }
        let mut status = lock_status(&self.status);
        *status.published.entry(topic.to_string()).or_default() += 1;
        Ok(sequence)
    }

    /// Take the next message of the subscription on `topic` and return it
    /// as JSON object text, or `None` when its queue is empty. A message that
    /// does not decode is still taken: the error is DECODE and the next poll
    /// reads the message after it. A graph that finished keeps the run's
    /// subscriptions until `stop`, so its last messages can still be read.
    pub fn poll(&mut self, topic: &str) -> Result<Option<&str>, EmbedError> {
        let readable = matches!(
            lock_status(&self.status).state,
            RuntimeState::Running | RuntimeState::Finished
        );
        let Some(run) = self.run.as_mut().filter(|_| readable) else {
            return Err(EmbedError::BadState(
                "poll requires a running or finished runtime".to_string(),
            ));
        };
        let subscription = run.subscriptions.get_mut(topic).ok_or_else(|| {
            EmbedError::UnknownTopic(format!("unknown subscribe topic '{topic}'"))
        })?;
        let (counts, result) = subscription.poll();
        if let Some(total) = lock_status(&self.status).subscribed.get_mut(topic) {
            *total = counts;
        }
        result
    }

    /// Return the shared runtime status handle.
    ///
    /// Do not hold a guard from this handle across `stop()` or while dropping this runtime.
    /// Both operations lock the same status mutex and join threads that update it.
    pub fn status_handle(&self) -> Arc<Mutex<Status>> {
        Arc::clone(&self.status)
    }

    /// Stop all started components and join their threads.
    pub fn stop(&mut self) -> Result<Option<RecorderSummary>, EmbedError> {
        if !matches!(
            lock_status(&self.status).state,
            RuntimeState::Running | RuntimeState::Failed | RuntimeState::Finished
        ) {
            return Err(EmbedError::BadState(
                "stop requires a started runtime".to_string(),
            ));
        }
        set_state(&self.status, RuntimeState::Stopping);
        let Some(mut run) = self.run.take() else {
            // A failed start already tore its run down and kept its recorder
            // totals in status; leave them visible.
            set_state(&self.status, RuntimeState::Stopped);
            return Ok(None);
        };
        let (summary, error) = run.shutdown();
        record_remote_teardown(&self.status);
        // A teardown error keeps Failed: the stopped state must mean every
        // resource actually released, not that the teardown was attempted.
        match &error {
            Some(error) => set_error(&self.status, error),
            None => set_state(&self.status, RuntimeState::Stopped),
        }
        // The summary is observable state (Principle #3): it is recorded even
        // when teardown itself reports an error.
        lock_status(&self.status).recorder = summary.clone();
        if let Some(error) = error {
            return Err(error);
        }
        Ok(summary)
    }

    /// Resolve the config into a [`StartPlan`]. Touches no shared state:
    /// the only thing it creates is the app-local `bags/` directory.
    fn plan_start(&self, config: EmbeddedConfig) -> Result<StartPlan, EmbedError> {
        let graph = config
            .graph_yaml
            .as_deref()
            .map(parse_graph)
            .transpose()
            .map_err(|error| EmbedError::Graph(error.to_string()))?;
        let schema_dir = self.files_dir.join("schemas");
        let builtins = parse_builtin_schemas();
        // `from_workspace_with_builtins` looks for `schemas/` under the given
        // workspace root itself, so it takes `files_dir`, not `schema_dir`.
        let (schemas, _) = if schema_dir.is_dir() {
            SchemaSet::from_workspace_with_builtins(&self.files_dir, builtins)
        } else {
            SchemaSet::from_schemas(builtins)
        }
        .map_err(|error| EmbedError::InvalidArgument(error.to_string()))?;

        let graph_inputs = graph
            .map(|graph| self.load_graph(graph, &config))
            .transpose()?;
        let input_depths = graph_inputs
            .as_ref()
            .map(input_depths_by_topic)
            .transpose()?
            .unwrap_or_default();
        let publishes = config
            .publish
            .iter()
            .map(|publish| {
                let layout = schemas.layout(&publish.schema).ok_or_else(|| {
                    EmbedError::InvalidArgument(format!(
                        "unknown publish schema '{}'",
                        publish.schema
                    ))
                })?;
                let wire_fixed_size = u32::try_from(layout.fixed_size).map_err(|_| {
                    EmbedError::InvalidArgument(format!(
                        "schema '{}' fixed wire size exceeds u32",
                        publish.schema
                    ))
                })?;
                Ok(ResolvedPublish {
                    topic: publish.topic.clone(),
                    schema: publish.schema.clone(),
                    schema_hash: layout.schema_hash,
                    wire_fixed_size,
                    max_payload_bytes: publish.max_payload_bytes,
                    input_depth: input_depths.get(&publish.topic).copied().unwrap_or(0),
                })
            })
            .collect::<Result<Vec<_>, EmbedError>>()?;

        let subscribes = config
            .subscribe
            .iter()
            .map(|subscribe| resolve_subscribe(subscribe, &schemas, &config, graph_inputs.as_ref()))
            .collect::<Result<Vec<_>, EmbedError>>()?;

        let graph_topics = graph_inputs
            .as_ref()
            .map(|inputs| output_topics(&inputs.config))
            .unwrap_or_default();
        let graph_topic_set: HashSet<&str> = graph_topics.iter().map(String::as_str).collect();
        if let Some(topic) = publishes
            .iter()
            .map(|publish| publish.topic.as_str())
            .find(|topic| graph_topic_set.contains(topic))
        {
            return Err(EmbedError::InvalidArgument(format!(
                "publish topic '{topic}' is a graph output; graph topics are single-writer"
            )));
        }
        let known: HashSet<&str> = graph_topics
            .iter()
            .map(String::as_str)
            .chain(publishes.iter().map(|item| item.topic.as_str()))
            .collect();
        if let Some(topics) = config
            .record
            .as_ref()
            .and_then(|record| record.topics.as_ref())
        {
            if let Some(topic) = topics.iter().find(|topic| !known.contains(topic.as_str())) {
                return Err(EmbedError::InvalidArgument(format!(
                    "record topic '{topic}' is neither a graph output nor a publish topic"
                )));
            }
        }
        if let Some(egress) = &config.egress {
            // A misspelled name would leave the topic it meant unsent with no
            // sign, so every listed topic must be one this start serves.
            if let Some(topic) = egress.iter().find(|topic| !known.contains(topic.as_str())) {
                return Err(EmbedError::InvalidArgument(format!(
                    "egress topic '{topic}' is neither a graph output nor a publish topic"
                )));
            }
        }
        // Resolved under every posture, so a misdeclared topic fails the
        // first start and not only the first `open` one.
        let ingress = config
            .ingress
            .iter()
            .map(|topic| {
                resolve_ingress(
                    topic,
                    &publishes,
                    &graph_topic_set,
                    &input_depths,
                    graph_inputs.as_ref(),
                )
            })
            .collect::<Result<Vec<_>, EmbedError>>()?;

        // The recorded-topic set is resolved BEFORE the graph
        // build so the runtime can provision the tap raise at service
        // creation (graph outputs via the build ctor, app publishers via
        // `recorded_publisher_config`). `record.topics` narrows the union;
        // no `record` means no raise.
        let recorded_topics: Option<HashSet<String>> = config.record.as_ref().map(|record| {
            let selected: Option<HashSet<&str>> = record
                .topics
                .as_ref()
                .map(|topics| topics.iter().map(String::as_str).collect());
            graph_topics
                .iter()
                .cloned()
                .chain(publishes.iter().map(|item| item.topic.clone()))
                .filter(|topic| {
                    selected
                        .as_ref()
                        .is_none_or(|set| set.contains(topic.as_str()))
                })
                .collect()
        });
        let recorded_graph_topics: Option<HashSet<String>> = recorded_topics.as_ref().map(|set| {
            set.iter()
                .filter(|topic| graph_topic_set.contains(topic.as_str()))
                .cloned()
                .collect()
        });

        // Only a start with listen endpoints or connect locators builds the
        // gateway and changes manager-wide LAN state; a start with neither
        // leaves both alone.
        let networked = !config.listen.is_empty() || !config.connect.is_empty();
        let lan_access = LanAccess::from(config.lan_access);
        let inert_ingress = inert_ingress(!ingress.is_empty(), networked, lan_access);
        validate_ingress_path(inert_ingress)?;
        let ingress_topics = ingress.len();
        let remote = config.remote.as_ref().filter(|remote| remote.enabled);
        // The served set names EVERY served topic, including schema-less
        // outputs, which carry no topic_schemas binding.
        let mut announce = graph_topics.clone();
        for publish in &publishes {
            if !announce.contains(&publish.topic) {
                announce.push(publish.topic.clone());
            }
        }
        // The gateway and the remote plane serve the same schemas.
        let serving = (networked || remote.is_some()).then(|| {
            let extra = publishes
                .iter()
                .map(|publish| TopicSchema {
                    topic: publish.topic.clone(),
                    schema_name: publish.schema.clone(),
                })
                .collect::<Vec<_>>();
            let mut serving = cerulion_cli_engine::schema_serve::build_app_schema_serving(
                graph_inputs.as_ref().map(|inputs| &inputs.config),
                &schema_dir,
                &extra,
            );
            serving.served_topics = announce.clone();
            serving
        });
        let teleop_allowed_topics: Vec<String> = remote
            .as_ref()
            .and_then(|r| r.teleop.as_ref())
            .filter(|t| t.enabled)
            .map(|t| t.allowed_topics.clone())
            .unwrap_or_default();
        let remote = remote
            .zip(serving.clone())
            .map(|(remote, serving)| RemotePlan {
                state_root: self.files_dir.join(&remote.state_dir),
                relay: remote.relay.clone(),
                serving,
                lan_access,
                teleop_allowed_topics: teleop_allowed_topics.clone(),
            });
        let gateway = serving.filter(|_| networked).map(|serving| {
            // Allowlisted remote-teleop command topics are ingress topics written
            // by paired remote operators, never LAN egress topics. Excluding them
            // from the LAN gateway's egress announce list prevents the gateway
            // from registering bridge flags on them (which would collide with
            // paired remote ingress injectors when a LAN listener is also active).
            let gateway_announce: Vec<String> = announce
                .iter()
                .filter(|topic| !teleop_allowed_topics.contains(topic))
                .cloned()
                .collect();
            GatewayStartPlan {
                plan: GatewayPlan {
                    // The catalog still names every served topic; the list
                    // decides which of them a LAN peer may receive.
                    egress_policy: config.egress.clone().map_or(
                        GatewayEgressPolicy::AllowAll,
                        GatewayEgressPolicy::AllowList,
                    ),
                    announce: gateway_announce,
                    // Under `paired` the gateway opens no ingress bridge at
                    // all: no LAN subscriber, no demand token and no demand
                    // GET exists for a topic, so no frame can reach it.
                    ingress: if lan_access == LanAccess::Open {
                        ingress
                    } else {
                        Vec::new()
                    },
                },
                serving,
                lan_access,
                mdns: config.mdns,
            }
        });
        let recorder =
            Self::plan_recorder(&self.files_dir, &config, graph_inputs.as_ref(), &publishes)?;
        Ok(StartPlan {
            graph_name: graph_inputs
                .as_ref()
                .map(|inputs| inputs.config.identity().to_string()),
            nodes: graph_inputs
                .as_ref()
                .map_or(0, |inputs| inputs.config.nodes.len()),
            graph: graph_inputs,
            schemas,
            publishes,
            subscribes,
            recorded_topics,
            recorded_graph_topics,
            inert_egress: config.egress.is_some() && !networked,
            inert_ingress,
            ingress_topics,
            listen: config.listen,
            connect: config.connect,
            gateway,
            remote,
            recorder,
            #[cfg(any(test, feature = "test-helpers"))]
            graph_exit: None,
        })
    }

    fn load_graph(
        &self,
        config: GraphConfig,
        embedded: &EmbeddedConfig,
    ) -> Result<GraphInputs, EmbedError> {
        let native_nodes = config.native_nodes().count();
        if native_nodes != config.nodes.len() {
            return Err(EmbedError::Graph(
                "embedded runtime supports only native graph nodes".to_string(),
            ));
        }
        // `validate_paths` already checked that a set directory exists.
        let node_lib_dir = embedded.node_lib_dir.as_deref();
        refuse_node_lib_dir_in_process(TRANSPORT_KIND, native_nodes, node_lib_dir.is_some())?;
        if native_nodes > 0 {
            crate::nodes::check()?;
        }
        let mut factories = indexmap::IndexMap::new();
        let mut infos = indexmap::IndexMap::new();
        for node in &config.nodes {
            // A linked node type wins; a separate library is the host-side
            // fallback for the cross-process transport only.
            let entry = match (crate::nodes::make(&node.node_type), node_lib_dir) {
                (Some(entry), _) => entry,
                (None, Some(dir)) => {
                    let path = dir.join(cdylib_name(&node.node_type));
                    Box::new(
                        DylibNodeEntry::load(&path)
                            .map_err(|error| EmbedError::Graph(error.to_string()))?,
                    ) as Box<dyn NodeEntry>
                }
                (None, None) => return Err(crate::nodes::unlinked(&node.node_type)),
            };
            let info = entry
                .info()
                .map_err(|error| EmbedError::Graph(error.to_string()))?;
            check_declared_outputs_listed(node, &info)?;
            infos.insert(node.id.clone(), info);
            factories.insert(node.id.clone(), entry);
        }
        Ok(GraphInputs {
            config,
            factories,
            infos,
        })
    }

    fn transport_manager(
        &self,
        listen: &[String],
        connect: &[String],
    ) -> Result<Arc<TransportManager>, EmbedError> {
        let identity = PROCESS_TRANSPORT_IDENTITY.get_or_init(|| Mutex::new(None));
        let mut identity = identity.lock().unwrap_or_else(|error| error.into_inner());
        let fixed = || ProcessTransportIdentity {
            listen: listen.to_vec(),
            connect: connect.to_vec(),
            robot: self.robot_name.clone(),
        };
        if let Some(existing) = identity.as_ref() {
            if existing.listen != listen {
                return Err(EmbedError::BadState(
                    "network listen endpoints are fixed for the process lifetime by the first start; restart the app process to change them".to_string(),
                ));
            }
            if existing.connect != connect {
                return Err(EmbedError::BadState(
                    "network connect locators are fixed for the process lifetime by the first start; restart the app process to change them".to_string(),
                ));
            }
            if existing.robot != self.robot_name {
                return Err(EmbedError::BadState(
                    "the transport identity (robot name) is fixed for the process lifetime by the first start; restart the app process to change it".to_string(),
                ));
            }
            return TransportManager::get().map_err(|error| EmbedError::Network(error.to_string()));
        }
        // Another party may have initialized the process manager first
        // (before any runtime start); it carries no runtime identity yet.
        // Reusing it silently would drop this start's network config, so
        // only a start with no listen endpoints and no connect locators may
        // share it.
        if let Ok(existing) = TransportManager::get() {
            if !listen.is_empty() || !connect.is_empty() {
                return Err(EmbedError::Network(
                    "the process transport manager is already initialized without this start's network listen endpoints or connect locators; initialize it through the embedded runtime or restart the app process".to_string(),
                ));
            }
            *identity = Some(fixed());
            return Ok(existing);
        }
        // A peer that is not up yet does not fail the start: the session
        // dials each connect locator again in the background until it answers.
        let network = (!listen.is_empty() || !connect.is_empty()).then(|| NetworkConfig {
            listen_endpoints: listen.to_vec(),
            connect_endpoints: connect.to_vec(),
            robot_identity: Some(self.robot_name.clone()),
            ..NetworkConfig::default()
        });
        let manager = TransportManager::init(TransportConfig {
            node_name: format!("{}_app", self.robot_name),
            clock: Arc::clone(&self.clock),
            network,
            ..TransportConfig::default()
        })
        .map_err(|error| EmbedError::Network(error.to_string()))?;
        // The manager takes its first posture from the environment (open
        // on a desktop host, or when `CERULION_LAN_ACCESS=open` is set).
        // Start it paired: LAN access opens only when a start commits.
        if let Some(network) = manager.network() {
            network.set_lan_access(LanAccess::Paired);
        }
        *identity = Some(fixed());
        Ok(manager)
    }

    fn plan_recorder(
        files_dir: &Path,
        embedded: &EmbeddedConfig,
        graph: Option<&GraphInputs>,
        publishes: &[ResolvedPublish],
    ) -> Result<Option<RecorderPlan>, EmbedError> {
        let Some(record) = &embedded.record else {
            return Ok(None);
        };
        let bags_dir = files_dir.join("bags");
        std::fs::create_dir_all(&bags_dir)
            .map_err(|error| EmbedError::Recorder(error.to_string()))?;
        let record_path = bags_dir.join(&record.file);
        let ready_file = bags_dir.join(format!("{}.ready", record.file));
        let mut recorded = Vec::new();
        if let Some(graph) = graph {
            // Apply the record selection inside the resolution so a
            // names-only output that is NOT selected cannot fail startup.
            let selected: Option<std::collections::HashSet<String>> = record
                .topics
                .as_ref()
                .map(|topics| topics.iter().cloned().collect());
            recorded =
                resolve_recorded_topics(files_dir, &graph.config, &graph.infos, selected.as_ref())
                    .map_err(|error| EmbedError::Recorder(error.to_string()))?;
        }
        for publish in publishes {
            recorded.push(RecordedTopic {
                format: RECORDED_TOPIC_FORMAT,
                topic: publish.topic.clone(),
                schema_name: publish.schema.clone(),
                schema_hash: publish.schema_hash,
                wire_fixed_size: publish.wire_fixed_size,
                multi_publisher: false,
            });
        }
        if let Some(selected) = &record.topics {
            let selected: HashSet<&str> = selected.iter().map(String::as_str).collect();
            recorded.retain(|topic| selected.contains(topic.topic.as_str()));
        }
        if recorded.is_empty() {
            return Err(EmbedError::InvalidArgument(
                "recording requires at least one graph output or publish topic".to_string(),
            ));
        }
        let taps = recorded
            .into_iter()
            .map(RecordedTopic::into_tap_spec)
            .collect();
        let mut config = BagdConfig::new(&record_path, taps);
        // Startup waits for the recorder before the graph and app publishers
        // produce, so the same first-frame accounting `graph run --record`
        // gets applies here.
        config.armed_before_producers = true;
        config.ready_file = Some(ready_file.clone());
        // The same schema catalog the CLI record verbs
        // build: built-in hash bindings always, custom type text when the app
        // ships a `files/schemas/` store, so the bag names and decodes its
        // own channels.
        let schema_dir = files_dir.join("schemas");
        config.schema_catalog = cerulion_cli_engine::bag_cmd::build_record_schema_catalog(
            schema_dir.is_dir().then_some(schema_dir.as_path()),
            None,
        );
        Ok(Some(RecorderPlan {
            config,
            file: record.file.clone(),
            record_path,
            ready_file,
        }))
    }
}

impl Drop for EmbeddedRuntime {
    fn drop(&mut self) {
        let Some(mut run) = self.run.take() else {
            return;
        };
        set_state(&self.status, RuntimeState::Stopping);
        let (summary, error) = run.shutdown();
        record_remote_teardown(&self.status);
        match error {
            None => {
                set_state(&self.status, RuntimeState::Stopped);
                lock_status(&self.status).recorder = summary;
            }
            Some(error) => {
                set_error(&self.status, &error);
                tracing::warn!(error = %error, "embedded runtime: stop on drop failed");
            }
        }
    }
}

impl Run {
    fn empty(manager: Arc<TransportManager>) -> Self {
        Self {
            hosted: None,
            hosted_plan: None,
            remote: None,
            graph: None,
            gateway: None,
            recorder: None,
            publishers: BTreeMap::new(),
            subscriptions: BTreeMap::new(),
            ownership: None,
            manager,
            commit_gate: Arc::new(Mutex::new(())),
        }
    }

    /// Stop every component and join its thread. Returns the recorder
    /// summary (if any) and the first teardown error separately, so the
    /// caller can store the summary in status BEFORE propagating the error.
    /// Idempotent: each step empties what it stopped.
    fn shutdown(&mut self) -> (Option<RecorderSummary>, Option<EmbedError>) {
        // Withdraw the run first: no desk reads a run that is going down.
        drop(self.hosted.take());
        // Close LAN access before any join: a join that blocks must not
        // leave an open gateway serving LAN peers. Only the gateway owner
        // may: a runtime with no gateway sharing the manager leaves the owner's
        // posture alone.
        if self.ownership.is_some() {
            if let Some(network) = self.manager.network() {
                network.set_lan_access(LanAccess::Paired);
            }
        }
        let mut first_error = None;
        // The remote plane stops first, so no desk reads a run that is
        // going down.
        if let Some(remote) = self.remote.take() {
            if let Err(error) = remote.stop() {
                first_error.get_or_insert(EmbedError::Remote(error));
            }
        }
        if let Some(graph) = self.graph.take() {
            graph.running.store(false, Ordering::Relaxed);
            match graph.thread.join() {
                Ok(Ok(())) => {}
                Ok(Err(error)) => {
                    first_error.get_or_insert(EmbedError::Graph(error));
                }
                Err(error) => {
                    first_error.get_or_insert_with(|| {
                        EmbedError::Graph(format!("graph thread panicked: {error:?}"))
                    });
                }
            }
        }
        if let Some(gateway) = self.gateway.take() {
            gateway.exit.store(true, Ordering::Relaxed);
            self.manager.bridge_manager().demand_signal().signal();
            // The beacon is withdrawn on the gateway thread as it exits.
            match gateway.thread.join() {
                Ok(Ok(())) => {}
                Ok(Err(error)) => {
                    first_error.get_or_insert(EmbedError::Network(error));
                }
                Err(error) => {
                    first_error.get_or_insert_with(|| {
                        EmbedError::Network(format!("gateway thread panicked: {error:?}"))
                    });
                }
            }
        }
        // The recorder joins BEFORE the ownership drops: once the lease is
        // free another gateway runtime may start publishing, and a live tap
        // of this run must not record its frames.
        let summary = self
            .recorder
            .take()
            .and_then(|recorder| recorder.stop(&mut first_error));
        self.publishers.clear();
        self.subscriptions.clear();
        // Resets the manager to the quiescent baseline, then frees the lease.
        drop(self.ownership.take());
        (summary, first_error)
    }
}

impl Drop for Run {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}

impl RecorderWorker {
    fn stop(self, first_error: &mut Option<EmbedError>) -> Option<RecorderSummary> {
        self.shutdown.store(true, Ordering::Relaxed);
        match self.thread.join() {
            Ok(Ok(summary)) => {
                let bag_paths = summary
                    .bag_paths
                    .into_iter()
                    .map(|path| path.to_string_lossy().into_owned())
                    .collect::<Vec<_>>();
                Some(RecorderSummary {
                    messages: summary.messages,
                    channels: summary.per_topic.len(),
                    bytes: summary.bytes,
                    per_topic: summary.per_topic,
                    out_path: bag_paths.first().cloned(),
                    bag_paths,
                })
            }
            Ok(Err(error)) => {
                first_error.get_or_insert_with(|| EmbedError::Recorder(error));
                None
            }
            Err(error) => {
                first_error.get_or_insert_with(|| {
                    EmbedError::Recorder(format!("bagd thread panicked: {error:?}"))
                });
                None
            }
        }
    }
}

/// Build every component of `plan` into one owned [`Run`] while LAN access
/// stays paired. On an error the partial run is shut down, which returns
/// the manager to the quiescent baseline; a panic does the same through
/// `Drop for Run`.
fn build(
    plan: &mut StartPlan,
    manager: Arc<TransportManager>,
    status: &Arc<Mutex<Status>>,
    robot: &str,
) -> Result<Run, Box<StartFailure>> {
    let mut run = Run::empty(manager);
    match build_into(&mut run, plan, status, robot) {
        Ok(()) => Ok(run),
        Err(error) => {
            let (summary, teardown_error) = run.shutdown();
            record_remote_teardown(status);
            if let Some(teardown_error) = teardown_error {
                tracing::warn!(error = %teardown_error, "tearing down a start whose build failed");
            }
            Err(Box::new(StartFailure { error, summary }))
        }
    }
}

fn build_into(
    run: &mut Run,
    plan: &mut StartPlan,
    status: &Arc<Mutex<Status>>,
    robot: &str,
) -> Result<(), EmbedError> {
    let manager = Arc::clone(&run.manager);
    // 0. The remote plane loads its keys and trust state and binds, before
    //    any other component exists: a plane that is not provisioned fails
    //    the start with nothing built. It serves nothing until the commit.
    //    After a plane in this process did not stop, the start goes on
    //    with remote off: the old plane may still answer under the device
    //    key, so none binds, and status names the stuck plane. The bind
    //    reads the process record when the lease is not free, so a stop in
    //    another runtime that has failed during this start also gives
    //    remote off, not an error. A stop there that still runs holds the
    //    lease with its plane up: the start fails with code 18 and can
    //    retry.
    if let Some(remote) = &plan.remote {
        match crate::remote::bind(RemoteStart {
            state_root: remote.state_root.clone(),
            robot: robot.to_string(),
            relay: remote.relay.clone(),
            manager: Arc::clone(&manager),
            serving: remote.serving.clone(),
            lan_access: remote.lan_access,
            teleop_allowed_topics: remote.teleop_allowed_topics.clone(),
        })? {
            Bound::Hosted(plane) => run.remote = Some(plane),
            Bound::Stuck(mut stuck) => {
                tracing::warn!("{REMOTE_OFF_REASON}");
                stuck.off_reason = Some(REMOTE_OFF_REASON.to_string());
                lock_status(status).remote = Some(stuck);
            }
        }
    }
    // 1. Own the gateway: the manager is now at the baseline and paired.
    //    A latched query surface (an earlier start created it) gets this
    //    run's serving before the constructor records any runtime hash;
    //    a first start seeds the surface through the constructor.
    if let Some(gateway) = &plan.gateway {
        let ingress = gateway
            .plan
            .ingress
            .iter()
            .map(|entry| entry.topic.clone())
            .collect();
        run.ownership = Some(GatewayOwnership::acquire(&manager, ingress)?);
        if let Some(live) = manager
            .network()
            .and_then(|network| network.query_surface_serving_handles())
        {
            live.replace(&gateway.serving);
        }
    }

    // 2. App publishers.
    create_publishers(
        &plan.publishes,
        &plan.schemas,
        &manager,
        plan.recorded_topics.as_ref(),
        &mut run.publishers,
    )?;

    // 3. The graph, built but not yet running.
    let graph_runtime = if let Some(inputs) = plan.graph.as_mut() {
        // The graph runs on the transport clock, the clock that stamps its
        // nodes' frames and the app's.
        let clock = manager.clock_arc();
        let schema_hashes = schema_hash_map(&plan.schemas);
        let mut graph_runtime = GraphRuntime::build_live_with_schema_hashes_policy_and_recorded(
            inputs.config.clone(),
            std::mem::take(&mut inputs.factories),
            &manager,
            Arc::clone(&clock),
            Some(&schema_hashes),
            cerulion_cli_engine::graph_cmd::embedded_live_monitor_wait_policy(),
            plan.recorded_graph_topics.as_ref(),
        )
        .map_err(|error| EmbedError::Graph(error.to_string()))?;
        // This process owns the run: it reports what its one build left out
        // of the nodes' environment.
        graph_runtime.node_env_left_out().warn();
        // The trace keeps the newest fires up to `graph run`'s default
        // `--trace-limit`, so the trace of a graph that runs for days stops
        // growing.
        graph_runtime.set_trace_limit(cerulion_cli_engine::graph_cmd::PRODUCTION_TRACE_LIMIT);
        // A start that owns the gateway describes its run to desks. The tap
        // goes in before the topology is read: installing it sets each
        // node's `reports_writes`.
        if plan.gateway.is_some() {
            let fire_tap = graph_runtime.install_fire_tap(FIRE_TAP_CONFIG);
            run.hosted_plan = Some(HostedRunPlan {
                run_id: mint_run_id(),
                topology: graph_runtime.run_topology(),
                fire_tap,
                live: Arc::new(AtomicBool::new(true)),
            });
        }
        graph_runtime.set_live_transport(Arc::clone(&manager));
        // The graph thread takes the runtime: status keeps this reader.
        lock_status(status).node_failures =
            NodeFailures::live(graph_runtime.node_tick_panic_records());
        Some(graph_runtime)
    } else {
        None
    };

    // 3b. App subscriptions. They attach after the graph build, which ran
    //     every node's `init`, and before the graph thread starts, so a
    //     subscription holds every frame a node sends from `tick`. A frame
    //     a node sends from `init` reaches it only through the output's
    //     `history_size`, which the node's publisher delivers at the live
    //     loop's history pump while the node keeps that publisher. A frame
    //     outlives the drop of the publisher that sent it only over an
    //     established connection: one the subscriber opened while that
    //     publisher was alive. iceoryx2 keeps such a connection while it
    //     holds undelivered data, which is what lets `poll` read a run that
    //     finished. A subscriber opens a connection to each publisher that
    //     exists when it is created, which here includes every app publisher and
    //     every publisher the graph build made. It opens a connection to a
    //     later publisher only when `poll` reads. A frame from a publisher
    //     that is created and dropped between two reads can be lost, even
    //     though the subscriber exists.
    create_subscriptions(&plan.subscribes, &manager, &mut run.subscriptions)?;

    // 4. The recorder runs before any producer, as `armed_before_producers`
    //    requires.
    if let Some(recorder) = &plan.recorder {
        let mut reservation = RecordingReservation::reserve(&recorder.record_path, &recorder.file)?;
        clear_ready_marker(&recorder.ready_file)?;
        let shutdown = Arc::new(AtomicBool::new(false));
        let thread_shutdown = Arc::clone(&shutdown);
        let recorder_manager = Arc::clone(&manager);
        let bagd_config = recorder.config.clone();
        let thread_status = Arc::clone(status);
        let thread_gate = Arc::clone(&run.commit_gate);
        let thread = thread::Builder::new()
            .name("cerulion-bagd".to_string())
            .spawn(move || {
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    run_bagd(recorder_manager, bagd_config, thread_shutdown)
                        .map_err(|error| error.to_string())
                }))
                .unwrap_or_else(|_| Err("recorder worker panicked".to_string()));
                if let Err(error) = &result {
                    record_worker_failure(&thread_gate, &thread_status, codes::RECORDER, error);
                }
                result
            })
            .map_err(|error| EmbedError::Recorder(error.to_string()))?;
        run.recorder = Some(RecorderWorker { shutdown, thread });
        // bagd owns the file now: a failure from here on keeps the bag.
        reservation.disarm();
        wait_recorder_ready(&recorder.ready_file, &mut run.recorder)?;
    }

    // 5. The gateway. Under the paired posture its constructor registers
    //    the bridge flags, installs egress, starts the watch, latches the
    //    query surface and declares the identity token, and withholds every
    //    topic announce.
    if let Some(gateway) = &plan.gateway {
        let runtime = GatewayRuntime::new_with_schema_serving(
            Arc::clone(&manager),
            gateway.plan.clone(),
            gateway.serving.clone(),
        )
        .map_err(|error| EmbedError::Network(error.to_string()))?;
        let exit = Arc::new(AtomicBool::new(false));
        let thread_exit = Arc::clone(&exit);
        let ready = Arc::new(AtomicBool::new(false));
        let thread_ready = Arc::clone(&ready);
        let beacon = Arc::new(Mutex::new(BeaconSlot {
            closed: false,
            guard: None,
        }));
        let release = BeaconRelease {
            slot: Arc::clone(&beacon),
            status: Arc::clone(status),
        };
        let thread_status = Arc::clone(status);
        let thread_gate = Arc::clone(&run.commit_gate);
        let thread = thread::Builder::new()
            .name("cerulion-gateway".to_string())
            .spawn(move || {
                // The gateway's fallible setup ran in its synchronous
                // constructor above; `run` is the drive loop, so entering it
                // is ready.
                thread_ready.store(true, Ordering::Release);
                let mut runtime = runtime;
                // A panic must not leave the status reporting Running:
                // record it as a worker failure the same way a returned
                // error is recorded.
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    runtime.run(&thread_exit).map_err(|error| error.to_string())
                }))
                .unwrap_or_else(|_| Err("gateway worker panicked".to_string()));
                drop(release);
                if let Err(error) = &result {
                    record_worker_failure(&thread_gate, &thread_status, codes::NETWORK, error);
                }
                result
            })
            .map_err(|error| EmbedError::Network(error.to_string()))?;
        run.gateway = Some(GatewayWorker {
            exit,
            ready,
            thread,
            beacon,
        });
    }

    // 6. The graph thread.
    if let Some(mut graph_runtime) = graph_runtime {
        let running = Arc::new(AtomicBool::new(true));
        let thread_running = Arc::clone(&running);
        let ready = Arc::new(AtomicBool::new(false));
        let thread_ready = Arc::clone(&ready);
        let thread_status = Arc::clone(status);
        let thread_gate = Arc::clone(&run.commit_gate);
        #[cfg(any(test, feature = "test-helpers"))]
        let graph_exit = plan.graph_exit.take();
        let live = run
            .hosted_plan
            .as_ref()
            .map(|hosted| ClearOnExit(Arc::clone(&hosted.live)));
        let thread = thread::Builder::new()
            .name("cerulion-graph".to_string())
            .spawn(move || {
                // A panic unwinds past `run_live`'s own exit bookkeeping, so
                // surface it as a worker error: `record_graph_exit` then
                // marks the runtime Failed instead of leaving it Running.
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    // The launch checks (external sources, the inert-node
                    // refusal) run on this thread BEFORE it reports ready,
                    // so a refusal fails the start instead of landing after
                    // start returned Ok.
                    graph_runtime.prepare_live()?;
                    thread_ready.store(true, Ordering::Release);
                    graph_runtime.run_live(&thread_running)
                }))
                .map(|result| result.map_err(|error| error.to_string()))
                .unwrap_or_else(|_| Err("graph worker panicked".to_string()));
                drop(live);
                {
                    let _commit = lock_gate(&thread_gate);
                    record_graph_exit(&thread_status, &thread_running, &result);
                }
                #[cfg(any(test, feature = "test-helpers"))]
                if let Some(hook) = graph_exit {
                    hook(graph_runtime.trace());
                }
                result
            })
            .map_err(|error| EmbedError::Graph(error.to_string()))?;
        run.graph = Some(GraphWorker {
            running,
            ready,
            thread,
        });
    }

    // 7. The startup barrier runs WITHOUT the status lock held: a worker's
    //    error path takes that same lock, and waiting here while holding it
    //    would deadlock the failure we are waiting to see. Every spawned
    //    worker must be ready (past its startup checks) or have exited. The
    //    recorder needs no flag: `wait_recorder_ready` already waited for
    //    its ready marker.
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let gateway_settled = run
            .gateway
            .as_ref()
            .is_none_or(|worker| worker_settled(&worker.ready, &worker.thread));
        let graph_settled = run
            .graph
            .as_ref()
            .is_none_or(|worker| worker_settled(&worker.ready, &worker.thread));
        if gateway_settled && graph_settled {
            break;
        }
        if Instant::now() >= deadline {
            set_thread_error(
                status,
                codes::SPAWN,
                "a worker did not finish its startup checks within the startup barrier",
            );
            return Err(recorded_failure(&lock_status(status)));
        }
        thread::sleep(Duration::from_millis(2));
    }
    // A worker that failed during startup already recorded Failed.
    let status = lock_status(status);
    if matches!(status.state, RuntimeState::Failed) {
        return Err(recorded_failure(&status));
    }
    Ok(())
}

/// Make a built run visible: start the bound remote plane serving, open LAN
/// access to the configured posture, replay the announces the paired build
/// withheld, report the run and raise the beacon. The only step of a
/// start that does so. On an error the caller shuts the run down, which
/// stops the remote plane and closes LAN access first.
///
/// The run's commit gate is held from the last worker-failure check through
/// the remote plane's serve, the posture write, the announce replay and the
/// switch to Running; a plane that ends on its own records its failure under
/// the same gate, so its exit never runs inside `serve`. A
/// worker records its failure under that same gate, so a failure either
/// lands first (the commit refuses and LAN access never opens) or lands
/// after the run is Running (a failure of a started run). A failed start
/// never authorizes a LAN demand, even briefly. The status lock is taken
/// only briefly, never across the network steps, so a status read during
/// the commit returns at once.
fn commit(
    run: &mut Run,
    plan: &StartPlan,
    status: &Arc<Mutex<Status>>,
    robot: &str,
) -> Result<(), EmbedError> {
    validate_ingress_path(plan.inert_ingress)?;
    tracing::debug!(
        ingress_topics = plan.ingress_topics,
        "validated embedded ingress path"
    );
    let gate = Arc::clone(&run.commit_gate);
    {
        let _commit = lock_gate(&gate);
        {
            let status = lock_status(status);
            if matches!(status.state, RuntimeState::Failed) {
                return Err(recorded_failure(&status));
            }
        }
        // The paired plane serves before LAN access opens: a plane that
        // refuses to serve fails the start while the LAN is still paired.
        let remote = match run.remote.as_mut().map(HostedPlane::plane) {
            Some(remote) => {
                let thread_status = Arc::clone(status);
                let thread_gate = Arc::clone(&gate);
                remote
                    .serve(Box::new(move |reason| {
                        let _commit = lock_gate(&thread_gate);
                        lock_status(&thread_status).remote = None;
                        set_thread_error(
                            &thread_status,
                            codes::REMOTE,
                            &format!("the remote plane stopped serving: {reason}"),
                        );
                    }))
                    .map_err(EmbedError::Remote)?;
                Some(RemoteStatus {
                    endpoint_id: remote.endpoint_id(),
                    bound_sockets: remote
                        .bound_sockets()
                        .iter()
                        .map(ToString::to_string)
                        .collect(),
                    stop_error: None,
                    off_reason: None,
                })
            }
            None => None,
        };
        if let Some(gateway) = &plan.gateway {
            let network = run.manager.network().ok_or_else(|| {
                EmbedError::Network("the gateway's transport manager has no network".to_string())
            })?;
            // Hosted before LAN access opens, so the first desk the posture
            // lets in reads the run.
            if let (Some(hosted), Some(graph)) = (&run.hosted_plan, &plan.graph) {
                run.hosted = host_run(network, plan, &graph.config, gateway, hosted);
            }
            network.set_lan_access(gateway.lan_access);
            if gateway.lan_access == LanAccess::Open {
                // Read AFTER the posture opened: a topic registered before
                // this read is replayed here, and one registered after it
                // announces itself. A second announce of a topic is a no-op.
                let registered = run
                    .manager
                    .bridge_manager()
                    .registered_topics()
                    .map_err(|error| EmbedError::Network(error.to_string()))?;
                for (topic, _flag) in registered {
                    run.manager
                        .announce_egress_topic(&topic)
                        .map_err(|error| EmbedError::Network(error.to_string()))?;
                }
            }
        }
        let mut status = lock_status(status);
        // A graph that already finished on its own keeps Finished.
        if !matches!(status.state, RuntimeState::Finished) {
            status.state = RuntimeState::Running;
            status.last_error = None;
        }
        status.graph = plan.graph_name.clone();
        status.nodes = plan.nodes;
        status.subscribed = plan
            .subscribes
            .iter()
            .map(|subscribe| (subscribe.topic.clone(), SubscriptionCounts::default()))
            .collect();
        status.listen = plan.listen.clone();
        status.lan_access = plan
            .gateway
            .as_ref()
            .map(|gateway| gateway.lan_access.as_str().to_string());
        status.record_path = plan
            .recorder
            .as_ref()
            .map(|recorder| recorder.record_path.to_string_lossy().into_owned());
        // A plane that serves replaces a stuck plane from an earlier run.
        if remote.is_some() {
            status.remote = remote;
        }
        status.fire_telemetry = served_fire_telemetry(run.hosted.as_ref());
    }
    // Another publisher in the process may send such a topic, so it is
    // allowed; a misspelled topic would otherwise poll EMPTY with no sign.
    // Logged once the start goes ahead, at its own level.
    for subscribe in plan.subscribes.iter().filter(|item| !item.produced_in_run) {
        tracing::warn!(
            topic = %subscribe.topic,
            schema = %subscribe.schema,
            "subscribe topic is neither an app publish topic nor a graph output"
        );
    }
    if plan.inert_egress {
        tracing::warn!(
            "egress is set but listen and connect are empty: this start builds no gateway, so \
             the list has no effect"
        );
    }
    // mDNS registration does I/O: raise it with no lock held. The beacon
    // names only the device, never a topic, and a gateway that stops
    // closes its slot, so a beacon raised after it stopped is dropped. A
    // gateway that only dials has no port to announce.
    if let Some(gateway) = &plan.gateway {
        if gateway.mdns && !plan.listen.is_empty() {
            let beacon = advertise_beacon(robot, &plan.listen);
            if let Some(worker) = &run.gateway {
                drop(install_beacon(&worker.beacon, status, beacon));
            }
        }
    }
    Ok(())
}

/// Host `hosted` on `network`, whose query surface serves it to desks under
/// the gateway's posture. A run that cannot be described keeps running
/// undescribed: the description serves desks and never stops the app's
/// graph.
fn host_run(
    network: &NetworkManager,
    plan: &StartPlan,
    graph: &GraphConfig,
    gateway: &GatewayStartPlan,
    hosted: &HostedRunPlan,
) -> Option<HostedRunHold> {
    // Only a declared query surface serves a hosted run. A gateway with no
    // topic to serve and an egress list declares none, so unless an earlier
    // gateway of the process declared it, no desk could read the run.
    if !network.has_query_surface() {
        tracing::warn!(
            "the run is not described to desks: the gateway answers no request, as a first \
             gateway with no graph output, no publish topic and an egress list does"
        );
        return None;
    }
    let entry = match hosted_run_entry(plan, graph, gateway, hosted, wall_clock_ns()) {
        Ok(entry) => entry,
        Err(error) => {
            tracing::warn!(
                error = %error,
                "the run is not described to desks: the runs verb does not list it and it \
                 serves no fires"
            );
            return None;
        }
    };
    Some(host_on(&network.hosted_runs(), hosted.run_id, entry))
}

/// Host `run` on `hosted_runs` under `run_id`. An `Err` is hosted as
/// undescribable with that reason (`host_undescribable` logs it): a desk
/// reads fires by the topology in the run's `run.json`, so that run serves
/// none.
fn host_on(
    hosted_runs: &HostedRuns,
    run_id: u128,
    run: Result<HostedRun, RunEntryError>,
) -> HostedRunHold {
    match run {
        Ok(run) => {
            let fires = run.fires.clone();
            HostedRunHold {
                _guard: hosted_runs.host(run_id, run),
                fires,
            }
        }
        Err(error) => HostedRunHold {
            _guard: hosted_runs.host_undescribable(run_id, error),
            fires: None,
        },
    }
}

/// The fire telemetry `status` reports for the run `hosted` holds: live only
/// while the run serves fires.
fn served_fire_telemetry(hosted: Option<&HostedRunHold>) -> FireTelemetry {
    hosted
        .and_then(|hosted| hosted.fires.clone())
        .map_or_else(FireTelemetry::default, FireTelemetry::live)
}

/// The run the `runs` verb serves for `hosted`: the graph's name and its
/// effective `graph.yaml`, and a `run.json` with the app's endpoint, the
/// built topology and the fire telemetry the run serves.
///
/// The run serves the fire tap only when its `run.json` kept `topology` and
/// `telemetry`: a `run.json` above the served cap drops both, and a fire
/// record without the topology names no node.
///
/// The inner `Err` is a run that fails the served-entry checks, for example a
/// `run.json` above the served cap with only its base keys. The host still
/// serves it, as undescribable with that reason, so a desk learns why the run
/// has no description. The outer `Err` is a graph whose `graph.yaml` does not
/// render.
fn hosted_run_entry(
    plan: &StartPlan,
    graph: &GraphConfig,
    gateway: &GatewayStartPlan,
    hosted: &HostedRunPlan,
    started_at_ns: u64,
) -> Result<Result<HostedRun, RunEntryError>, EmbedError> {
    let graph_yaml = effective_graph_yaml(graph)?;
    let endpoints = [RunEndpoint {
        id: APP_ENDPOINT.to_string(),
        publishes: plan
            .publishes
            .iter()
            .map(|publish| EndpointPort {
                topic: publish.topic.clone(),
                schema: publish.schema.clone(),
            })
            .collect(),
        subscribes: plan
            .subscribes
            .iter()
            .map(|subscribe| EndpointPort {
                topic: subscribe.topic.clone(),
                schema: subscribe.schema.clone(),
            })
            .collect(),
    }];
    let manifest = match render_hosted_run_manifest(&HostedRunSpec {
        run_id: hosted.run_id,
        graph_name: graph.identity(),
        run_started_at_ns: started_at_ns,
        pid: std::process::id(),
        lan_access: gateway.lan_access.as_str(),
        endpoints: &endpoints,
        topology: &hosted.topology,
        fires: Some(FireTelemetryDecl {
            version: FIRES_WIRE_VERSION,
            capacity: hosted.fire_tap.stats().capacity,
            lease_ms: u64::try_from(FIRE_TAP_CONFIG.lease.as_millis()).unwrap_or(u64::MAX),
        }),
    }) {
        Ok(manifest) => manifest,
        Err(too_large) => return Ok(Err(too_large.into())),
    };
    let fires = if manifest.declares_fires {
        Some(Arc::clone(&hosted.fire_tap))
    } else {
        tracing::warn!(
            "the run.json is above the served cap with its topology, so it omits the topology \
             and the fire telemetry: the run serves no fires"
        );
        None
    };
    Ok(RunEntry::new(
        hosted.run_id,
        graph.identity(),
        started_at_ns,
        RunState::Live,
        graph_yaml,
        String::from_utf8_lossy(&manifest.bytes).into_owned(),
    )
    .map(|entry| HostedRun {
        entry,
        live: Arc::clone(&hosted.live),
        fires,
    }))
}

/// The graph config the runtime built from, as the `graph.yaml` a hosted
/// run serves: the render a `graph run --record` bag embeds.
fn effective_graph_yaml(graph: &GraphConfig) -> Result<String, EmbedError> {
    cerulion_cli_engine::graph_cmd::render_effective_graph_yaml(graph)
        .map_err(|error| EmbedError::Graph(error.to_string()))
}

/// Wall-clock ns since the Unix epoch, the base a run's start time is
/// served in; 0 for a clock set before the epoch.
fn wall_clock_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |since| {
            u64::try_from(since.as_nanos()).unwrap_or(u64::MAX)
        })
}

fn create_publishers(
    config: &[ResolvedPublish],
    schemas: &SchemaSet,
    manager: &TransportManager,
    recorded_topics: Option<&HashSet<String>>,
    publishers: &mut BTreeMap<String, PublisherState>,
) -> Result<(), EmbedError> {
    let walker = Arc::new(schemas.walker().clone());
    for item in config {
        let slot_len = WireHeader::SIZE
            .checked_add(item.max_payload_bytes)
            .and_then(|length| u32::try_from(length).ok())
            .and_then(MaxSliceLen::try_new)
            .ok_or_else(|| {
                EmbedError::InvalidArgument(
                    "publisher slot size exceeds the wire transport limit".to_string(),
                )
            })?;
        // The app creates its topics before the graph builds, and a topic's
        // limits are fixed when it is created, so each one is created with
        // what the graph inputs that read it (an absolute `source:`) need to
        // open it: the borrow floor a graph output gets, for a node that holds
        // the topic as a latest-value input, and a queue limit as deep as the
        // deepest input, the rule the graph applies to the topics it creates.
        // A RECORDED app topic also gets the tap provisioning the graph build
        // applies to recorded graph outputs.
        let mut topic_config = manager.default_topic_config();
        topic_config.create_borrow_floor = Some(SUBSCRIBER_MAX_BORROWED_HELD);
        topic_config.subscriber_max_buffer_size = topic_config
            .subscriber_max_buffer_size
            .max(item.input_depth);
        if recorded_topics.is_some_and(|set| set.contains(&item.topic)) {
            topic_config = recorded_publisher_config(topic_config, slot_len);
        }
        let publisher = manager
            .create_publisher_with_topic_config(&item.topic, slot_len, 0, topic_config)
            .map_err(|error| EmbedError::Publish(error.to_string()))?;
        publishers.insert(
            item.topic.clone(),
            PublisherState {
                publisher,
                clock: manager.clock_arc(),
                walker: Arc::clone(&walker),
                schema: item.schema.clone(),
                max_payload_bytes: item.max_payload_bytes,
                sequence: 0,
            },
        );
    }
    Ok(())
}

fn create_subscriptions(
    config: &[ResolvedSubscribe],
    manager: &TransportManager,
    subscriptions: &mut BTreeMap<String, Subscription>,
) -> Result<(), EmbedError> {
    let topic_config = manager.default_topic_config();
    for item in config {
        if item.depth > topic_config.subscriber_max_buffer_size {
            return Err(EmbedError::InvalidArgument(format!(
                "depth {} for '{}' exceeds the subscription queue limit {}",
                item.depth, item.topic, topic_config.subscriber_max_buffer_size
            )));
        }
        let subscriber = manager
            .create_subscriber_with_buffers(&item.topic, topic_config, item.depth)
            .map_err(|error| EmbedError::Receive(error.to_string()))?;
        subscriptions.insert(
            item.topic.clone(),
            Subscription::new(subscriber, item.layout.clone()),
        );
    }
    Ok(())
}

/// Resolve a `subscribe` entry against the schemas, and refuse one that
/// could never decode: a schema with a field poll cannot read, or a topic
/// the app or the graph produces under another schema.
fn resolve_subscribe(
    subscribe: &crate::config::SubscribeConfig,
    schemas: &SchemaSet,
    config: &EmbeddedConfig,
    graph: Option<&GraphInputs>,
) -> Result<ResolvedSubscribe, EmbedError> {
    let layout = schemas.layout(&subscribe.schema).ok_or_else(|| {
        EmbedError::InvalidArgument(format!("unknown subscribe schema '{}'", subscribe.schema))
    })?;
    if let Some((name, field_type)) = crate::decode::unsupported_field(layout) {
        return Err(EmbedError::InvalidArgument(format!(
            "subscribe schema '{}' field {name} has type {field_type:?}, which poll does not support",
            subscribe.schema
        )));
    }
    let published = config
        .publish
        .iter()
        .filter(|publish| publish.topic == subscribe.topic)
        .map(|publish| ("the app publishes", publish.schema.as_str()));
    let produced = graph.into_iter().flat_map(|graph| {
        graph.config.nodes.iter().flat_map(|node| {
            node.outputs
                .iter()
                .filter(|output| {
                    resolve_output_topic(&graph.config.prefix, &node.id, output) == subscribe.topic
                })
                .map(|output| ("a graph output declares", output.schema.as_str()))
        })
    });
    let producers = published.chain(produced).collect::<Vec<_>>();
    if let Some((producer, schema)) = producers
        .iter()
        .find(|(_, schema)| !schema.is_empty() && *schema != subscribe.schema)
    {
        return Err(EmbedError::InvalidArgument(format!(
            "subscribe topic '{}' has schema '{}', but {producer} '{schema}'",
            subscribe.topic, subscribe.schema
        )));
    }
    // The graph text can name one schema while the node sends another (the
    // build only warns), so check the hash the node itself reports too.
    if let Some(graph) = graph {
        for node in &graph.config.nodes {
            let Some(info) = graph.infos.get(&node.id) else {
                continue;
            };
            for output in node.outputs.iter().filter(|output| {
                resolve_output_topic(&graph.config.prefix, &node.id, output) == subscribe.topic
            }) {
                let sent = info
                    .output_meta()
                    .iter()
                    .find(|meta| meta.name == output.name)
                    .map(|meta| meta.schema_hash);
                // 0 is a node that reports no hash for the output.
                if sent.is_some_and(|hash| hash != 0 && hash != layout.schema_hash) {
                    return Err(EmbedError::InvalidArgument(format!(
                        "subscribe topic '{}' has schema '{}', but node '{}' sends output '{}' with another schema",
                        subscribe.topic, subscribe.schema, node.id, output.name
                    )));
                }
            }
        }
    }
    Ok(ResolvedSubscribe {
        topic: subscribe.topic.clone(),
        schema: subscribe.schema.clone(),
        layout: layout.clone(),
        depth: subscribe.depth,
        produced_in_run: !producers.is_empty(),
    })
}

/// Why a start's `ingress` list lets no LAN frame in, or `None` when it
/// does: the gateway takes LAN frames only when the start builds one (a
/// `listen` endpoint or a `connect` locator) and its posture is `open`.
fn inert_ingress(
    has_ingress: bool,
    networked: bool,
    lan_access: LanAccess,
) -> Option<InertIngress> {
    match (has_ingress, networked, lan_access) {
        (false, _, _) | (true, true, LanAccess::Open) => None,
        (true, false, _) => Some(InertIngress::NoGateway),
        (true, true, LanAccess::Paired) => Some(InertIngress::Paired),
    }
}

/// Refuse an ingress that this embedded host cannot deliver before setup.
fn validate_ingress_path(reason: Option<InertIngress>) -> Result<(), EmbedError> {
    match reason {
        None => Ok(()),
        Some(InertIngress::NoGateway) => Err(EmbedError::InvalidArgument(
            "ingress requires a supported network path; configure listen or connect with open LAN access".into(),
        )),
        Some(InertIngress::Paired) => Err(EmbedError::InvalidArgument(
            "authenticated graph ingress is unavailable in this embedded host; use the explicit open LAN compatibility path".into(),
        )),
    }
}

/// Resolve one `ingress` topic to the schema hash its frames are checked
/// against: the hash the graph inputs that read it declare. A topic with
/// another writer in the run, or one no graph input reads, fails the start.
fn resolve_ingress(
    topic: &str,
    publishes: &[ResolvedPublish],
    graph_topics: &HashSet<&str>,
    input_depths: &BTreeMap<String, usize>,
    graph: Option<&GraphInputs>,
) -> Result<GatewayIngressEntry, EmbedError> {
    if publishes.iter().any(|publish| publish.topic == topic) {
        return Err(EmbedError::InvalidArgument(format!(
            "ingress topic '{topic}' is a publish topic; a topic has one writer"
        )));
    }
    if graph_topics.contains(topic) {
        return Err(EmbedError::InvalidArgument(format!(
            "ingress topic '{topic}' is a graph output; graph topics are single-writer"
        )));
    }
    let Some(graph) = graph.filter(|_| input_depths.contains_key(topic)) else {
        return Err(EmbedError::InvalidArgument(format!(
            "ingress topic '{topic}' is not read by any graph input"
        )));
    };
    let schema_hash = resolve_ingress_schema_hash(topic, &graph.config, &graph.infos)
        .map_err(|error| EmbedError::Graph(error.to_string()))?;
    Ok(GatewayIngressEntry {
        topic: topic.to_string(),
        schema_hash,
    })
}

/// Fail the start when `node` declares an output its graph entry does not
/// list.
///
/// The rule and its words are the core graph build's
/// (`cerulion_core::graph::check_declared_outputs_listed`). The app applies
/// it to every node; the core graph build applies it only to a
/// `#[cerulion_node]` node. For such a node, the app and `graph run` refuse
/// the same graphs with the same message.
fn check_declared_outputs_listed(node: &NodeDef, info: &NodeInfo) -> Result<(), EmbedError> {
    cerulion_core::graph::check_declared_outputs_listed(node, info).map_err(EmbedError::Graph)
}

/// The deepest queue the graph's inputs declare on each topic they read.
///
/// The graph's own topology check runs here, before the app creates a
/// topic, so a depth above `MAX_CONSUMER_DEPTH` (64) fails the start with
/// the error the graph build gives and no topic is created at that depth.
fn input_depths_by_topic(graph: &GraphInputs) -> Result<BTreeMap<String, usize>, EmbedError> {
    let topology = GraphTopology::build(&graph.config, &graph.infos)
        .and_then(|topology| topology.validate().map(|()| topology))
        .map_err(|error| EmbedError::Graph(error.to_string()))?;
    Ok(topology
        .topics()
        .filter_map(|flow| {
            let depth = flow.consumers.iter().map(|edge| edge.depth).max()?;
            Some((flow.topic.clone(), depth))
        })
        .collect())
}

/// Wait for bagd's ready marker. A recorder that exits first is joined here
/// and its error returned.
fn wait_recorder_ready(
    ready_file: &Path,
    recorder: &mut Option<RecorderWorker>,
) -> Result<(), EmbedError> {
    let deadline = Instant::now() + Duration::from_secs(10);
    while Instant::now() < deadline {
        if ready_file.exists() {
            return Ok(());
        }
        if recorder
            .as_ref()
            .is_some_and(|worker| worker.thread.is_finished())
        {
            let Some(worker) = recorder.take() else {
                return Err(EmbedError::Recorder(
                    "bagd exited before signaling readiness".to_string(),
                ));
            };
            return match worker.thread.join() {
                Ok(Err(error)) => Err(EmbedError::Recorder(error)),
                Ok(Ok(_)) => Err(EmbedError::Recorder(
                    "bagd exited before signaling readiness".to_string(),
                )),
                Err(error) => Err(EmbedError::Recorder(format!(
                    "bagd thread panicked before signaling readiness: {error:?}"
                ))),
            };
        }
        thread::sleep(Duration::from_millis(10));
    }
    Err(EmbedError::Recorder(
        "bagd did not signal readiness within 10 seconds".to_string(),
    ))
}

/// The topic service config an app publisher on a
/// RECORDED topic creates the service with: the graph build's recorded-topic
/// raise applied to `base` (the caller passes the default config with the
/// app topics' borrow floor set), so the bagd tap gets the same
/// borrow headroom (`RECORDING_SUBSCRIBER_MAX_BORROWED`) and receive-queue
/// depth (`recording_tap_buffer_depth`) a recorded graph output gets.
fn recorded_publisher_config(
    base: TopicServiceConfig,
    slot_len: MaxSliceLen,
) -> TopicServiceConfig {
    let mut config = base;
    config.subscriber_max_borrowed_samples = Some(
        config
            .subscriber_max_borrowed_samples
            .map_or(RECORDING_SUBSCRIBER_MAX_BORROWED, |cur| {
                cur.max(RECORDING_SUBSCRIBER_MAX_BORROWED)
            }),
    );
    config.subscriber_max_buffer_size = config
        .subscriber_max_buffer_size
        .max(recording_tap_buffer_depth(slot_len.get() as usize));
    config
}

/// The failure a component worker recorded in status
/// (`set_thread_error`), rebuilt as the `EmbedError` `start` returns when the
/// final state check finds it, keeping the same code and text the worker stored.
fn recorded_failure(status: &Status) -> EmbedError {
    let message = status.last_error.as_ref().map_or_else(
        || "a runtime component failed during startup".to_string(),
        |error| error.message.clone(),
    );
    match status.last_error.as_ref().map(|error| error.code) {
        Some(codes::GRAPH) => EmbedError::Graph(message),
        Some(codes::NETWORK) => EmbedError::Network(message),
        Some(codes::RECORDER) => EmbedError::Recorder(message),
        Some(codes::SPAWN) => EmbedError::Spawn(message),
        Some(codes::REMOTE_NOT_PROVISIONED) => EmbedError::RemoteNotProvisioned(message),
        Some(codes::REMOTE) => EmbedError::Remote(message),
        Some(code) => EmbedError::Panic(format!("component failure (code {code}): {message}")),
        None => EmbedError::Panic(message),
    }
}

/// Claim the recording path atomically so no second runtime can pass the
/// same `record.file` and have bagd truncate the first bag: `create_new`
/// refuses an existing path, and `BagWriter::create` later truncates only
/// the empty file reserved here.
fn reserve_recording_path(path: &Path, file: &str) -> Result<(), EmbedError> {
    match std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
    {
        Ok(_) => Ok(()),
        Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {
            Err(EmbedError::Recorder(format!(
                "recording file {file} already exists in files/bags; choose a new record.file"
            )))
        }
        Err(error) => Err(EmbedError::Recorder(format!(
            "cannot create recording file {file}: {error}"
        ))),
    }
}

fn clear_ready_marker(path: &Path) -> Result<(), EmbedError> {
    match std::fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(error) => Err(EmbedError::Recorder(format!(
            "failed to clear recorder readiness marker: {error}"
        ))),
    }
}

fn install_iceoryx_config(files_dir: &Path) -> Result<(), EmbedError> {
    let config_path = files_dir.join("iceoryx2.toml");
    let mut iox_config = IoxConfig::default();
    // The stock root lands under /data/local/tmp, which an app process
    // cannot write; root the node/service state inside the app sandbox.
    let root = files_dir.join("iceoryx2");
    iox_config.global.set_root_path(
        &iceoryx2::prelude::Path::new(root.as_os_str().as_encoded_bytes())
            .map_err(|error| EmbedError::Network(format!("invalid iceoryx2 root path: {error}")))?,
    );
    let config_toml = toml::to_string(&iox_config)
        .map_err(|error| EmbedError::Network(format!("serialize iceoryx2 config: {error}")))?;
    fs::write(&config_path, config_toml)
        .map_err(|error| EmbedError::Network(format!("write iceoryx2 config: {error}")))?;
    let config_file = FilePath::new(config_path.as_os_str().as_encoded_bytes())
        .map_err(|error| EmbedError::Network(format!("invalid iceoryx2 config path: {error}")))?;
    IoxConfig::setup_global_config_from_file(&config_file)
        .map_err(|error| EmbedError::Network(format!("load iceoryx2 config: {error}")))?;
    Ok(())
}

/// The in-process transport an app runs on cannot deliver frames to or from
/// a node loaded from a separate library, so a graph with native nodes must
/// take them from the node registry there.
fn refuse_node_lib_dir_in_process(
    kind: TransportKind,
    native_nodes: usize,
    has_node_lib_dir: bool,
) -> Result<(), EmbedError> {
    if kind == TransportKind::InProcess && native_nodes > 0 && has_node_lib_dir {
        return Err(EmbedError::Graph(
            "node_lib_dir is not supported by the in-process app runtime; link the nodes into the app library with cerulion_android::embed_nodes!".to_string(),
        ));
    }
    Ok(())
}

fn output_topics(config: &GraphConfig) -> Vec<String> {
    let mut topics = Vec::new();
    for node in &config.nodes {
        for output in &node.outputs {
            let topic = resolve_output_topic(&config.prefix, &node.id, output);
            if !topics.contains(&topic) {
                topics.push(topic);
            }
        }
    }
    topics
}

fn schema_hash_map(schemas: &SchemaSet) -> HashMap<String, u64> {
    schemas
        .schemas()
        .iter()
        .filter_map(|schema| {
            let name = schema.qualified_name();
            schemas.schema_hash(&name).map(|hash| (name, hash))
        })
        .collect()
}

/// Register the mDNS beacon for the first TCP listen endpoint. A failure is logged
/// and leaves the gateway reachable by address, matching the daemon beacon.
fn advertise_beacon(robot: &str, listen: &[String]) -> Option<MdnsAdvertiseGuard> {
    let Some(port) = cerulion_mdns::srv_port_from_listen_endpoints(listen) else {
        tracing::info!(
            "mDNS beacon not raised: no LAN-dialable nonzero TCP listen port; port 0 and loopback hosts are not advertised"
        );
        return None;
    };
    match cerulion_mdns::advertise_gateway(robot, port) {
        Ok(guard) => {
            tracing::info!(port, "mDNS beacon registered");
            Some(guard)
        }
        Err(error) => {
            tracing::warn!(
                port,
                error = %error,
                "mDNS beacon not raised; desks reach this device by address only"
            );
            None
        }
    }
}

/// Whether a spawned worker is past the startup barrier: it reported ready
/// (its startup checks passed) or it already exited (so any failure is
/// recorded).
fn worker_settled(ready: &AtomicBool, thread: &JoinHandle<Result<(), String>>) -> bool {
    ready.load(Ordering::Acquire) || thread.is_finished()
}

fn lock_status(status: &Arc<Mutex<Status>>) -> MutexGuard<'_, Status> {
    status.lock().unwrap_or_else(|error| error.into_inner())
}

/// Clear what a run that went down no longer serves: its remote plane and
/// its fire telemetry.
fn set_state(status: &Arc<Mutex<Status>>, state: RuntimeState) {
    lock_status(status).state = state;
}

/// `status.remote.off_reason` for a start with `remote.enabled` after a
/// plane in this process did not stop.
const REMOTE_OFF_REASON: &str = "remote is off for this run: an earlier remote plane in this \
     process did not stop and may still answer under this device key; restart the app \
     process to host the plane again";

/// Name in `status.remote` the plane in this process that did not stop,
/// from the process record. The record is written as the stop fails, also
/// in an unwind that writes no status, so every start and every status read
/// of the app take the stuck plane from it. An `off_reason` that `status`
/// has stays.
pub(crate) fn name_unstopped_plane(status: &mut Status) {
    if let Some(stuck) = crate::remote::unstopped_plane() {
        let off_reason = status.remote.take().and_then(|remote| remote.off_reason);
        status.remote = Some(RemoteStatus {
            off_reason,
            ..stuck
        });
    }
}

/// After a teardown, `status.remote` names only a plane in this process that
/// did not stop, from the process record: the plane of this run or of an
/// earlier run. The `off_reason` of the run that ended goes, and so does
/// the fire telemetry of that run.
fn record_remote_teardown(status: &Arc<Mutex<Status>>) {
    let mut status = lock_status(status);
    status.remote = None;
    status.fire_telemetry = FireTelemetry::default();
    name_unstopped_plane(&mut status);
}

fn set_error(status: &Arc<Mutex<Status>>, error: &EmbedError) {
    let mut status = lock_status(status);
    status.state = RuntimeState::Failed;
    status.last_error = Some(LastError {
        code: error.code(),
        message: error.to_string(),
    });
}

fn lock_gate(gate: &Mutex<()>) -> MutexGuard<'_, ()> {
    gate.lock().unwrap_or_else(|error| error.into_inner())
}

/// Record a worker's failure under the run's commit gate, so it is ordered
/// against the commit (see [`commit`]).
fn record_worker_failure(gate: &Mutex<()>, status: &Arc<Mutex<Status>>, code: i32, message: &str) {
    let _commit = lock_gate(gate);
    set_thread_error(status, code, message);
}

fn set_thread_error(status: &Arc<Mutex<Status>>, code: i32, message: &str) {
    let mut status = lock_status(status);
    status.state = RuntimeState::Failed;
    status.last_error = Some(LastError {
        code,
        message: message.to_string(),
    });
}

fn record_graph_exit(
    status: &Arc<Mutex<Status>>,
    running: &AtomicBool,
    result: &Result<(), String>,
) {
    if let Err(error) = result {
        set_thread_error(status, codes::GRAPH, error);
        return;
    }

    let mut status = lock_status(status);
    if running.load(Ordering::Relaxed)
        && matches!(status.state, RuntimeState::Starting | RuntimeState::Running)
    {
        status.state = RuntimeState::Finished;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A process-global transport manager another party initialized (no
    /// runtime identity latched) must not be silently reused by a start that
    /// asked for network listen endpoints or connect locators - that start's
    /// network config would be dropped. Assert the clear error for each, then
    /// that a start with neither MAY share it (which latches the identity for
    /// the rest of the binary).
    #[test]
    fn an_existing_transport_manager_without_network_refuses_a_listen_or_connect_start() {
        let temp = tempfile::tempdir().expect("temporary files directory");
        let runtime =
            EmbeddedRuntime::new(temp.path().to_path_buf(), "tm_reuse_test".into()).unwrap();
        // Another party initialized the process manager with no network.
        let _ = TransportManager::init(TransportConfig {
            node_name: "tm_reuse_test".into(),
            network: None,
            ..TransportConfig::default()
        });
        // If some earlier test latched an identity this still exercises the
        // same contract: an existing manager the start cannot configure.
        let locator = ["tcp/127.0.0.1:7447".to_string()];
        for (listen, connect) in [(&locator[..], &[][..]), (&[][..], &locator[..])] {
            let error = match runtime.transport_manager(listen, connect) {
                Ok(_) => panic!("a networked start cannot reuse an unconfigured manager"),
                Err(error) => error,
            };
            assert!(
                matches!(error, EmbedError::Network(_) | EmbedError::BadState(_)),
                "expected a clear failure, got {error}"
            );
        }
        // A start with neither may share it (latches identity last).
        if TransportManager::get().is_ok() && PROCESS_TRANSPORT_IDENTITY.get().is_none() {
            runtime
                .transport_manager(&[], &[])
                .expect("a start with no listen and no connect shares the existing manager");
        }
    }

    /// Serializes the tests that take the process-wide gateway lease.
    static GATEWAY_TEST_LOCK: Mutex<()> = Mutex::new(());

    fn gateway_test_lock() -> MutexGuard<'static, ()> {
        GATEWAY_TEST_LOCK
            .lock()
            .unwrap_or_else(|error| error.into_inner())
    }

    /// A private manager (not the process singleton) with a network plane
    /// and a robot identity, so announces and the query surface work.
    fn network_manager(name: &str) -> Arc<TransportManager> {
        TransportManager::init_for_test(
            TransportConfig {
                node_name: format!("{name}_{}", std::process::id()),
                network: Some(NetworkConfig {
                    robot_identity: Some(name.to_string()),
                    ..NetworkConfig::default()
                }),
                ..TransportConfig::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("init test manager")
    }

    fn local_manager(name: &str) -> Arc<TransportManager> {
        TransportManager::init_for_test(
            TransportConfig {
                node_name: format!("{name}_{}", std::process::id()),
                network: None,
                ..TransportConfig::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("init test manager")
    }

    /// The quiescent baseline: paired, nothing announced, no bridge flag,
    /// the latched serving empty and the gateway lease free.
    fn assert_baseline(manager: &TransportManager) {
        let network = manager.network().expect("network");
        assert_eq!(network.lan_access(), LanAccess::Paired);
        assert!(
            network.announced_topics().is_empty(),
            "announced: {:?}",
            network.announced_topics()
        );
        assert_eq!(
            manager
                .bridge_manager()
                .registered_topic_count()
                .expect("count"),
            0
        );
        if let Some(live) = network.query_surface_serving_handles() {
            assert!(live.is_serving_nothing_for_test());
        }
        assert!(!GATEWAY_OWNED.load(Ordering::Acquire));
    }

    fn bagd_summary(messages: u64) -> BagdSummary {
        BagdSummary {
            bag_paths: vec![std::path::PathBuf::from("first.mcap")],
            messages,
            bytes: 0,
            chunks: 0,
            per_topic: BTreeMap::new(),
            ring_records: 0,
            rings_unavailable: vec![],
            frozen_burst_markers: 0,
            dropped_unwritten: 0,
            headerless: 0,
            status_unavailable: false,
            frames_lost: 0,
            record_health: cerulion_bagd::RecordHealth {
                version: cerulion_bagd::RECORD_HEALTH_VERSION,
                dropped_unwritten: 0,
                drive_passes: 0,
                max_pass_duration_us: 0,
                drive_span_us: 0,
                drain_gaps: cerulion_bagd::DrainGapHistogram::default(),
                loss_counting_basis: None,
                topics: BTreeMap::new(),
            },
            record_coverage: cerulion_bagd::RecordCoverage::default(),
            channel_set_closed_after: None,
            drive_passes: 0,
            max_pass_duration: std::time::Duration::ZERO,
            drive_span: std::time::Duration::ZERO,
            drain_gaps: cerulion_bagd::DrainGapHistogram::default(),
            run_ended: None,
            run_vanished_captures_lost: 0,
            state_records: 0,
            state_coverage: None,
            shm_pinned_bytes: 0,
            unpriced_taps: 0,
            capture_close_max: std::time::Duration::ZERO,
            captures_closed: 0,
        }
    }

    /// A gateway plan with nothing to announce: the build takes the
    /// ownership (step 1) and the test fails a later step.
    fn recorder_only_gateway_plan(recorder: RecorderPlan) -> StartPlan {
        gateway_plan(Some(recorder))
    }

    /// A gateway plan with nothing to announce, and `recorder`.
    fn gateway_plan(recorder: Option<RecorderPlan>) -> StartPlan {
        let (schemas, _) = SchemaSet::from_schemas(Vec::new()).expect("empty schema set");
        StartPlan {
            graph: None,
            graph_name: None,
            nodes: 0,
            schemas,
            publishes: Vec::new(),
            subscribes: Vec::new(),
            recorded_topics: None,
            recorded_graph_topics: None,
            listen: Vec::new(),
            connect: Vec::new(),
            inert_egress: false,
            inert_ingress: None,
            ingress_topics: 0,
            gateway: Some(GatewayStartPlan {
                plan: GatewayPlan {
                    egress_policy: GatewayEgressPolicy::AllowAll,
                    announce: Vec::new(),
                    ingress: Vec::new(),
                },
                serving: SchemaServing::default(),
                lan_access: LanAccess::Open,
                mdns: false,
            }),
            remote: None,
            recorder,
            graph_exit: None,
        }
    }

    /// Put stray gateway state on `manager`: an open posture, an enabled
    /// bridge flag and an announce for `topic`.
    fn leave_stray_state(manager: &TransportManager, topic: &str) {
        let network = manager.network().expect("network");
        network.set_lan_access(LanAccess::Open);
        let flag = manager
            .bridge_manager()
            .register_topic(topic)
            .expect("register stray flag");
        flag.store(true, Ordering::Relaxed);
        manager.announce_egress_topic(topic).expect("announce");
        assert!(network.announced_topics().contains(&topic.to_string()));
    }

    /// The teardown releases the lease only after the recorder joined: a
    /// second gateway runtime that starts once the lease is free must never
    /// share the manager with a live tap of the stopped run. Oracle: the
    /// stub recorder sees the lease still held when it is told to stop.
    #[test]
    fn shutdown_releases_the_lease_only_after_the_recorder_joins() {
        let _serial = gateway_test_lock();
        let manager = local_manager("lease_order");
        let mut run = Run::empty(Arc::clone(&manager));
        run.ownership = Some(GatewayOwnership::acquire(&manager, Vec::new()).expect("lease"));
        let shutdown = Arc::new(AtomicBool::new(false));
        let thread_shutdown = Arc::clone(&shutdown);
        run.recorder = Some(RecorderWorker {
            shutdown,
            thread: std::thread::spawn(move || {
                while !thread_shutdown.load(Ordering::Relaxed) {
                    std::thread::yield_now();
                }
                if GATEWAY_OWNED.load(Ordering::Acquire) {
                    Ok(bagd_summary(1))
                } else {
                    Err("the lease was released before the recorder joined".to_string())
                }
            }),
        });

        let (summary, error) = run.shutdown();

        assert!(error.is_none(), "{error:?}");
        assert_eq!(summary.expect("recorder summary").messages, 1);
        assert!(!GATEWAY_OWNED.load(Ordering::Acquire));
    }

    /// The ready marker cannot be cleared (it is a non-empty directory):
    /// the build fails after the recording file was reserved, so the file
    /// is removed and the manager is back at the baseline.
    #[test]
    fn a_failed_ready_marker_clear_releases_the_reserved_file_and_restores_baseline() {
        let _serial = gateway_test_lock();
        let manager = network_manager("readyclear");
        leave_stray_state(&manager, "/ready_clear/stray");
        let temp = tempfile::tempdir().expect("temporary files directory");
        let record_path = temp.path().join("blocked.mcap");
        let ready_file = temp.path().join("blocked.mcap.ready");
        std::fs::create_dir(&ready_file).expect("create marker directory");
        std::fs::write(ready_file.join("child"), b"content").expect("make directory non-empty");
        let mut plan = recorder_only_gateway_plan(RecorderPlan {
            config: BagdConfig::new(&record_path, Vec::new()),
            file: "blocked.mcap".to_string(),
            record_path: record_path.clone(),
            ready_file,
        });
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));

        let failure = match build(&mut plan, Arc::clone(&manager), &status, "robot") {
            Ok(_) => panic!("a ready marker that cannot be cleared fails the build"),
            Err(failure) => failure,
        };

        assert!(
            failure
                .error
                .to_string()
                .starts_with("failed to clear recorder readiness marker:"),
            "{}",
            failure.error
        );
        assert!(!record_path.exists(), "the reserved file must be released");
        assert_baseline(&manager);
    }

    /// bagd exits before it reports ready (it refuses a tap-less config):
    /// the file was handed to bagd at spawn, so it stays, and the manager
    /// is back at the baseline.
    #[test]
    fn a_recorder_that_exits_before_ready_keeps_its_bag_and_restores_baseline() {
        let _serial = gateway_test_lock();
        let manager = network_manager("earlyexit");
        leave_stray_state(&manager, "/early_exit/stray");
        let temp = tempfile::tempdir().expect("temporary files directory");
        let record_path = temp.path().join("early.mcap");
        let ready_file = temp.path().join("early.mcap.ready");
        let mut config = BagdConfig::new(&record_path, Vec::new());
        config.ready_file = Some(ready_file.clone());
        let mut plan = recorder_only_gateway_plan(RecorderPlan {
            config,
            file: "early.mcap".to_string(),
            record_path: record_path.clone(),
            ready_file,
        });
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));

        let failure = match build(&mut plan, Arc::clone(&manager), &status, "robot") {
            Ok(_) => panic!("a recorder that exits before ready fails the build"),
            Err(failure) => failure,
        };

        assert!(
            matches!(failure.error, EmbedError::Recorder(_)),
            "{}",
            failure.error
        );
        assert!(record_path.exists(), "bagd owned the file once it spawned");
        assert_baseline(&manager);
    }

    /// `quiesce` brings a manager with a stopped gateway's leftovers (an
    /// open posture, flags, announces and a latched serving) to the
    /// baseline, and a second call changes nothing.
    #[test]
    fn quiesce_is_idempotent_and_repairs_a_partial_teardown() {
        let _serial = gateway_test_lock();
        let manager = network_manager("quiescetest");
        let served = format!("/quiesce/served/{}", std::process::id());
        let gateway = GatewayRuntime::new_with_schema_serving(
            Arc::clone(&manager),
            GatewayPlan {
                egress_policy: GatewayEgressPolicy::AllowAll,
                announce: vec![served.clone()],
                ingress: Vec::new(),
            },
            SchemaServing {
                topic_schemas: vec![TopicSchema {
                    topic: served.clone(),
                    schema_name: "std_msgs/String".to_string(),
                }],
                served_topics: vec![served.clone()],
                ..SchemaServing::default()
            },
        )
        .expect("gateway boot latches the query surface");
        drop(gateway);
        leave_stray_state(&manager, "/quiesce/stray");
        let network = manager.network().expect("network");
        let live = network
            .query_surface_serving_handles()
            .expect("the gateway latched the query surface");
        assert!(!live.is_serving_nothing_for_test());

        quiesce(&manager);
        assert_baseline(&manager);
        quiesce(&manager);
        assert_baseline(&manager);
    }

    /// The commit raises the beacon with no lock held; when the gateway
    /// thread exited in between, the beacon is handed back for dropping and
    /// the status keeps reporting no beacon.
    #[test]
    fn a_beacon_raised_after_the_gateway_exited_is_dropped_and_not_reported() {
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));
        let closed = Mutex::new(BeaconSlot::<()> {
            closed: true,
            guard: None,
        });
        assert_eq!(install_beacon(&closed, &status, Some(())), Some(()));
        assert!(lock_slot(&closed).guard.is_none());
        assert!(!lock_status(&status).mdns_advertised);

        let open = Mutex::new(BeaconSlot::<()> {
            closed: false,
            guard: None,
        });
        assert_eq!(install_beacon(&open, &status, Some(())), None);
        assert!(lock_slot(&open).guard.is_some());
        assert!(lock_status(&status).mdns_advertised);
    }

    #[test]
    fn a_panicking_gateway_thread_clears_mdns_advertised() {
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));
        lock_status(&status).mdns_advertised = true;
        let slot = Arc::new(Mutex::new(BeaconSlot {
            closed: false,
            guard: Some(()),
        }));
        let release = BeaconRelease {
            slot: Arc::clone(&slot),
            status: Arc::clone(&status),
        };

        let result = std::thread::spawn(move || {
            let _held = release;
            panic!("gateway unwound");
        })
        .join();

        assert!(result.is_err());
        assert!(!lock_status(&status).mdns_advertised);
        let slot = lock_slot(&slot);
        assert!(slot.closed);
        assert!(slot.guard.is_none());
    }

    #[test]
    fn clearing_a_missing_ready_marker_succeeds() {
        let temp = tempfile::tempdir().expect("temporary files directory");
        clear_ready_marker(&temp.path().join("missing.ready"))
            .expect("a missing marker is already clear");
    }

    #[test]
    fn clearing_a_non_file_ready_marker_returns_a_recorder_error() {
        let temp = tempfile::tempdir().expect("temporary files directory");
        let marker = temp.path().join("ready.marker");
        std::fs::create_dir(&marker).expect("create marker directory");
        std::fs::write(marker.join("child"), b"content").expect("make directory non-empty");

        let error = clear_ready_marker(&marker).expect_err("directory cannot be removed as a file");

        assert!(matches!(error, EmbedError::Recorder(_)));
        assert!(error
            .to_string()
            .starts_with("failed to clear recorder readiness marker:"));
    }

    #[test]
    fn the_first_reserve_creates_an_empty_recording_file() {
        let temp = tempfile::tempdir().expect("temporary files directory");
        let path = temp.path().join("first.mcap");

        reserve_recording_path(&path, "first.mcap").expect("reserve a fresh path");

        assert_eq!(
            std::fs::read(&path).expect("reserved file"),
            Vec::<u8>::new()
        );
    }

    #[test]
    fn a_second_reserve_refuses_the_same_recording_file() {
        let temp = tempfile::tempdir().expect("temporary files directory");
        let path = temp.path().join("taken.mcap");
        reserve_recording_path(&path, "taken.mcap").expect("first reserve");

        let error = reserve_recording_path(&path, "taken.mcap").expect_err("second reserve");

        assert!(matches!(error, EmbedError::Recorder(_)));
        assert!(error
            .to_string()
            .contains("recording file taken.mcap already exists"));
    }

    #[test]
    fn a_reserve_refuses_and_preserves_a_written_recording_file() {
        let temp = tempfile::tempdir().expect("temporary files directory");
        let path = temp.path().join("kept.mcap");
        let original = b"sentinel bytes that must survive";
        std::fs::write(&path, original).expect("seed existing recording");

        assert!(matches!(
            reserve_recording_path(&path, "kept.mcap"),
            Err(EmbedError::Recorder(_))
        ));
        assert_eq!(std::fs::read(&path).expect("existing file"), original);
    }

    #[test]
    fn install_iceoryx_config_roots_the_state_inside_the_app_sandbox() {
        let files_dir = tempfile::tempdir().expect("temporary files directory");
        install_iceoryx_config(files_dir.path()).expect("install iceoryx2 config");

        let path = files_dir.path().join("iceoryx2.toml");
        assert!(path.is_file());
        let file_path =
            FilePath::new(path.as_os_str().as_encoded_bytes()).expect("iceoryx2 config path");
        let mut expected = IoxConfig::default();
        let root_path = iceoryx2::prelude::Path::new(
            files_dir
                .path()
                .join("iceoryx2")
                .as_os_str()
                .as_encoded_bytes(),
        )
        .expect("sandbox root path");
        expected.global.set_root_path(&root_path);
        assert_eq!(
            IoxConfig::from_file(&file_path).expect("read iceoryx2 config"),
            expected
        );
    }

    const NODE_LIB_DIR_IN_PROCESS: &str = "node_lib_dir is not supported by the in-process app runtime; link the nodes into the app library with cerulion_android::embed_nodes!";

    #[test]
    fn in_process_transport_refuses_node_lib_dir_with_native_nodes() {
        let error = refuse_node_lib_dir_in_process(TransportKind::InProcess, 1, true)
            .expect_err("node_lib_dir with a native node must be refused");
        assert_eq!(error.code(), codes::GRAPH);
        assert_eq!(error.to_string(), NODE_LIB_DIR_IN_PROCESS);
    }

    #[test]
    fn in_process_transport_accepts_node_lib_dir_without_native_nodes() {
        assert!(refuse_node_lib_dir_in_process(TransportKind::InProcess, 0, true).is_ok());
    }

    #[test]
    fn in_process_transport_accepts_native_nodes_without_node_lib_dir() {
        assert!(refuse_node_lib_dir_in_process(TransportKind::InProcess, 1, false).is_ok());
    }

    #[test]
    fn cross_process_transport_accepts_node_lib_dir_with_native_nodes() {
        assert!(refuse_node_lib_dir_in_process(TransportKind::CrossProcess, 1, true).is_ok());
    }

    #[test]
    fn status_json_lists_linked_nodes() {
        let mut status = Status::new("robot".to_string());
        status.linked_nodes = vec!["printer".to_string(), "relay".to_string()];
        let json = serde_json::to_value(&status).expect("status JSON");
        assert_eq!(
            json["linked_nodes"],
            serde_json::json!(["printer", "relay"])
        );
    }

    #[test]
    fn status_json_lists_no_node_failures_before_a_graph_runs() {
        let status = Status::new("robot".to_string());
        assert!(status.node_failures.list().is_empty());
        let json = serde_json::to_value(&status).expect("status JSON");
        assert_eq!(json["node_failures"], serde_json::json!([]));
    }

    /// A graph whose one node `wheel` is the panic fixture: it panics on its
    /// third 50 ms tick.
    fn panic_fixture_graph() -> GraphRuntime {
        let config = parse_graph(
            "prefix: status_unit
nodes:
  - id: wheel
    type: test_node_macro_period_panic_cdylib
    outputs:
      - name: cmd
        schema: geometry_msgs/Vector3
",
        )
        .expect("parse the panic graph");
        let mut factories: indexmap::IndexMap<String, Box<dyn NodeEntry>> =
            indexmap::IndexMap::new();
        factories.insert(
            "wheel".to_string(),
            Box::new(test_node_macro_period_panic_cdylib::PeriodNodeEntry::new()),
        );
        let clock = Arc::new(cerulion_core::clock::VirtualClock::new());
        GraphRuntime::build_for_test(config, factories, clock, 4096).expect("build the panic graph")
    }

    #[test]
    fn node_failures_read_live_and_a_clone_keeps_what_it_read() {
        let mut graph = panic_fixture_graph();
        let live = NodeFailures::live(graph.node_tick_panic_records());
        let before = live.clone();
        // Ticks 1 and 2 publish; tick 3 panics.
        for _ in 0..3 {
            graph.step(Duration::from_millis(50));
        }
        let expected = vec![NodeFailure {
            node_id: "wheel".to_string(),
            message: "injected candidate crash at tick 3 (exit-3 twin)".to_string(),
        }];
        assert_eq!(live.list(), expected);
        assert!(before.list().is_empty(), "a clone is a snapshot");
        assert_ne!(live, before);
        assert_eq!(live.clone(), live);
        assert_eq!(
            format!("{live:?}"),
            "[NodeFailure { node_id: \"wheel\", message: \"injected candidate crash at tick 3 (exit-3 twin)\" }]"
        );
    }

    /// The app's `status` call serializes a clone of the status, so the
    /// clone must carry the fire telemetry it read.
    #[test]
    fn fire_telemetry_reads_the_tap_live_and_a_cloned_status_keeps_what_it_read() {
        let mut graph = panic_fixture_graph();
        let tap = graph.install_fire_tap(FIRE_TAP_CONFIG);
        let mut status = Status::new("fire_unit".to_string());
        assert_eq!(status.fire_telemetry.stats(), None);
        assert_eq!(
            serde_json::to_value(status.clone()).expect("status JSON")["fire_telemetry"],
            serde_json::Value::Null
        );
        status.fire_telemetry = FireTelemetry::live(Arc::clone(&tap));
        let unarmed = FireTapStats {
            armed: false,
            recorded: 0,
            capacity: 4096,
        };
        let before = status.clone();
        assert_eq!(before.fire_telemetry.stats(), Some(unarmed));

        tap.serve(cerulion_core::fire_tap::Cursor::Now, 0);
        graph.step(Duration::from_millis(50));
        let armed = FireTapStats {
            armed: true,
            recorded: 1,
            capacity: 4096,
        };
        assert_eq!(status.fire_telemetry.stats(), Some(armed));
        let read = status.clone();
        assert_eq!(read.fire_telemetry.stats(), Some(armed));
        assert_eq!(
            serde_json::to_value(&read).expect("status JSON")["fire_telemetry"],
            serde_json::json!({"armed": true, "recorded": 1, "capacity": 4096})
        );
        assert_eq!(
            before.fire_telemetry.stats(),
            Some(unarmed),
            "a clone is a snapshot"
        );
        assert_ne!(before.fire_telemetry, status.fire_telemetry);
        assert_eq!(read.fire_telemetry, status.fire_telemetry);
    }

    /// The hosted run of the panic graph, with `topology` in place of the
    /// built one.
    fn hosted_panic_run(topology: Option<RunTopology>) -> (GraphRuntime, HostedRunPlan) {
        let mut graph = panic_fixture_graph();
        let fire_tap = graph.install_fire_tap(FIRE_TAP_CONFIG);
        let hosted = HostedRunPlan {
            run_id: 0x718,
            topology: topology.unwrap_or_else(|| graph.run_topology()),
            fire_tap,
            live: Arc::new(AtomicBool::new(true)),
        };
        (graph, hosted)
    }

    /// A topology whose `run.json` is above the served cap.
    fn oversized_topology() -> RunTopology {
        let node = |i: usize| cerulion_core::graph::TopologyNode {
            id: format!("node_{i}"),
            node_type: "wide".into(),
            trigger: cerulion_core::graph::TopologyTrigger::Period {
                interval_ns: 1_000_000,
            },
            inputs: vec![],
            outputs: vec![cerulion_core::graph::TopologyPort {
                name: "out".into(),
                topic: format!("/wide/node_{i}/out"),
            }],
            reports_writes: true,
        };
        RunTopology {
            version: 1,
            nodes: (0..20_000).map(node).collect(),
        }
    }

    /// A `run.json` that drops its topology to fit the served cap names no
    /// node of a fire record, so the run is hosted without the fire tap:
    /// `fires` is not served, `status` reports no fire telemetry and the tap
    /// is never armed. The same graph with its own topology serves both.
    #[test]
    fn a_hosted_run_whose_run_json_omits_the_topology_serves_no_fires() {
        let plan = gateway_plan(None);
        let gateway = plan.gateway.as_ref().expect("a gateway plan");
        let hosted_runs = HostedRuns::default();

        let (mut graph, hosted) = hosted_panic_run(Some(oversized_topology()));
        let run = hosted_run_entry(&plan, graph.config(), gateway, &hosted, 1)
            .expect("the graph.yaml renders")
            .expect("the slim run.json is a served entry");
        let doc: serde_json::Value =
            serde_json::from_str(&run.entry.run_json).expect("run.json parses");
        assert!(doc.get("topology").is_none(), "{doc}");
        assert!(doc.get("telemetry").is_none(), "{doc}");
        assert!(run.fires.is_none(), "the run must not serve the fire tap");
        let hold = host_on(&hosted_runs, hosted.run_id, Ok(run));
        assert!(hold.fires.is_none());
        let telemetry = served_fire_telemetry(Some(&hold));
        assert_eq!(telemetry.stats(), None);
        assert_eq!(telemetry, FireTelemetry::default());
        graph.step(Duration::from_millis(50));
        assert!(!hosted.fire_tap.stats().armed, "nothing armed the tap");
        assert_eq!(hosted.fire_tap.stats().recorded, 0);

        let (served_graph, hosted) = hosted_panic_run(None);
        let run = hosted_run_entry(&plan, served_graph.config(), gateway, &hosted, 1)
            .expect("the graph.yaml renders")
            .expect("the run.json is a served entry");
        let doc: serde_json::Value =
            serde_json::from_str(&run.entry.run_json).expect("run.json parses");
        assert!(doc.get("topology").is_some(), "{doc}");
        assert!(doc.get("telemetry").is_some(), "{doc}");
        let hold = host_on(&hosted_runs, hosted.run_id, Ok(run));
        let fires = hold.fires.as_ref().expect("the run serves the fire tap");
        assert!(Arc::ptr_eq(fires, &hosted.fire_tap));
        assert_eq!(
            served_fire_telemetry(Some(&hold)).stats(),
            Some(hosted.fire_tap.stats())
        );
    }

    /// A graph whose nodes `a` and `b` read `/app/cmd` on input `cmd` with
    /// the given depths, and whose node `c` reads `/app/other` on input `cmd`
    /// with no input metadata.
    fn depth_graph(depth_a: usize, depth_b: usize) -> GraphInputs {
        let config = parse_graph(
            "prefix: depths
nodes:
  - id: a
    type: relay
    inputs:
      - name: cmd
        source: /app/cmd
  - id: b
    type: relay
    inputs:
      - name: cmd
        source: /app/cmd
  - id: c
    type: relay
    inputs:
      - name: cmd
        source: /app/other
",
        )
        .expect("parse the depth graph");
        let input = |depth| cerulion_core::graph::node::InputMeta {
            name: "cmd".to_string(),
            schema_hash: 0,
            trigger: true,
            depth,
            backpressure: Default::default(),
            expect_within_ms: None,
            consume: Default::default(),
            accumulate: false,
        };
        let infos = [("a", Some(depth_a)), ("b", Some(depth_b)), ("c", None)]
            .into_iter()
            .map(|(id, depth)| {
                let inputs = depth.map(input).into_iter().collect();
                (
                    id.to_string(),
                    cerulion_core::graph::NodeInfo::with_meta(inputs, Vec::new()),
                )
            })
            .collect();
        GraphInputs {
            config,
            factories: indexmap::IndexMap::new(),
            infos,
        }
    }

    #[test]
    fn an_app_topic_takes_the_deepest_input_that_reads_it() {
        let depths = input_depths_by_topic(&depth_graph(32, 64)).expect("depths");
        // An input with no metadata gets the default depth, 10.
        let expected =
            BTreeMap::from([("/app/cmd".to_string(), 64), ("/app/other".to_string(), 10)]);
        assert_eq!(depths, expected);
        // The deepest input wins whichever node declares it.
        let swapped = input_depths_by_topic(&depth_graph(64, 32)).expect("depths");
        assert_eq!(swapped, expected);
    }

    #[test]
    fn an_input_deeper_than_64_is_refused_with_the_limit_named() {
        let error =
            input_depths_by_topic(&depth_graph(32, 65)).expect_err("a depth above 64 is refused");
        let EmbedError::Graph(message) = &error else {
            panic!("expected a graph error, got: {error}");
        };
        assert!(
            message.contains(
                "input 'b.cmd' on topic '/app/cmd' declares depth = 65; the maximum queue \
                 depth is 64"
            ),
            "{message}"
        );
        // 64 itself is the limit, not past it.
        assert!(input_depths_by_topic(&depth_graph(64, 64)).is_ok());
    }

    /// The one node of a graph whose entry lists `outputs` (YAML text).
    fn node_listing(outputs: &str) -> NodeDef {
        let config = parse_graph(&format!(
            "prefix: outputs
nodes:
  - id: logic
    type: relay
{outputs}"
        ))
        .expect("parse the outputs graph");
        config.nodes.into_iter().next().expect("one node")
    }

    fn declaring(outputs: &[&str]) -> NodeInfo {
        NodeInfo::from_names(
            Vec::new(),
            outputs.iter().map(|name| name.to_string()).collect(),
        )
    }

    #[test]
    fn a_node_whose_declared_outputs_are_all_listed_starts() {
        let both = node_listing(
            "    outputs:
      - name: echo
        schema: geometry_msgs/Vector3
      - name: state
        schema: geometry_msgs/Vector3
        topic: /app/state
",
        );
        // Listed in another order, and with a topic of its own: the name is
        // what binds an output.
        assert!(check_declared_outputs_listed(&both, &declaring(&["state", "echo"])).is_ok());
        // A node that declares no output needs no `outputs:`.
        assert!(check_declared_outputs_listed(&node_listing(""), &declaring(&[])).is_ok());
    }

    #[test]
    fn a_declared_output_the_graph_does_not_list_is_refused_by_node_and_output() {
        let error = check_declared_outputs_listed(&node_listing(""), &declaring(&["echo"]))
            .expect_err("an unlisted output is refused");
        let EmbedError::Graph(message) = &error else {
            panic!("expected a graph error, got: {error}");
        };
        assert_eq!(
            message,
            "node 'logic' output 'echo': the node declares this output and the graph does not \
             list it, so the node has no publisher for it; add `- name: echo` with its \
             `schema:` under the node's `outputs:`"
        );
    }

    #[test]
    fn the_first_unlisted_output_in_declaration_order_is_named() {
        let listed = node_listing(
            "    outputs:
      - name: b
        schema: geometry_msgs/Vector3
",
        );
        // Two runs on the same input name the same output in the same words.
        for _ in 0..2 {
            let error = check_declared_outputs_listed(&listed, &declaring(&["c", "b", "a"]))
                .expect_err("two unlisted outputs are refused");
            assert_eq!(
                error.to_string(),
                "node 'logic' output 'c': the node declares this output and the graph does \
                 not list it, so the node has no publisher for it; add `- name: c` with its \
                 `schema:` under the node's `outputs:`"
            );
        }
    }

    #[test]
    fn only_a_listed_name_that_matches_exactly_lists_an_output() {
        // A different case, a longer name and a shorter name each leave
        // `echo` unlisted.
        for listed in ["Echo", "echo_raw", "ech"] {
            let node = node_listing(&format!(
                "    outputs:
      - name: {listed}
        schema: geometry_msgs/Vector3
"
            ));
            let error = check_declared_outputs_listed(&node, &declaring(&["echo"]))
                .expect_err("names match exactly");
            assert!(
                error
                    .to_string()
                    .starts_with("node 'logic' output 'echo': "),
                "listed {listed}: {error}"
            );
        }
    }

    #[test]
    fn a_listed_output_the_node_does_not_declare_is_not_refused_here() {
        // An extra listed output only creates a publisher the node never
        // writes, so it is accepted.
        let extra = node_listing(
            "    outputs:
      - name: echo
        schema: geometry_msgs/Vector3
      - name: spare
        schema: geometry_msgs/Vector3
",
        );
        assert!(check_declared_outputs_listed(&extra, &declaring(&["echo"])).is_ok());
    }

    #[test]
    fn recorded_publisher_config_raises_default_base_to_tap_depths() {
        let transport = cerulion_core::testing::TestTransport::default();
        let base = transport.default_topic_config();
        let slot_len = MaxSliceLen::try_new(WireHeader::SIZE as u32 + 4096).unwrap();

        let raised = recorded_publisher_config(base, slot_len);

        assert_eq!(
            raised.subscriber_max_borrowed_samples,
            Some(RECORDING_SUBSCRIBER_MAX_BORROWED)
        );
        assert_eq!(
            raised.subscriber_max_buffer_size,
            recording_tap_buffer_depth(slot_len.get() as usize)
        );
    }

    #[test]
    fn recorded_publisher_config_keeps_a_base_already_above_the_raise() {
        let transport = cerulion_core::testing::TestTransport::default();
        let mut base = transport.default_topic_config();
        base.subscriber_max_borrowed_samples = Some(RECORDING_SUBSCRIBER_MAX_BORROWED + 10);
        let slot_len = MaxSliceLen::try_new(WireHeader::SIZE as u32 + 4096).unwrap();
        base.subscriber_max_buffer_size = recording_tap_buffer_depth(slot_len.get() as usize) + 10;

        let raised = recorded_publisher_config(base, slot_len);

        assert_eq!(raised, base);
    }

    #[test]
    fn recorded_failure_rebuilds_the_component_code_and_message() {
        for (code, expect) in [
            (codes::GRAPH, codes::GRAPH),
            (codes::NETWORK, codes::NETWORK),
            (codes::RECORDER, codes::RECORDER),
            (codes::SPAWN, codes::SPAWN),
            (codes::REMOTE_NOT_PROVISIONED, codes::REMOTE_NOT_PROVISIONED),
            (codes::REMOTE, codes::REMOTE),
            (codes::PANIC, codes::PANIC),
        ] {
            let mut status = Status::new("t".to_string());
            status.state = RuntimeState::Failed;
            status.last_error = Some(LastError {
                code,
                message: "boom".to_string(),
            });
            let error = recorded_failure(&status);
            assert_eq!(error.code(), expect);
            assert!(error.to_string().contains("boom"));
        }
        let mut status = Status::new("t".to_string());
        status.state = RuntimeState::Failed;
        let error = recorded_failure(&status);
        assert_eq!(error.code(), codes::PANIC);
        assert_eq!(
            error.to_string(),
            "a runtime component failed during startup"
        );
    }

    /// What a gateway constructor leaves when it fails after registering its
    /// announce topics: an enabled flag, an open posture and no thread. The
    /// teardown closes the posture and drops the flag.
    #[test]
    fn a_half_built_gateway_teardown_revokes_its_bridges_and_posture() {
        let _serial = gateway_test_lock();
        let manager = network_manager("halfbuilt");
        let mut run = Run::empty(Arc::clone(&manager));
        run.ownership = Some(GatewayOwnership::acquire(&manager, Vec::new()).expect("lease"));
        let network = manager.network().expect("network");
        network.set_lan_access(LanAccess::Open);
        let flag = manager
            .bridge_manager()
            .register_topic("/half_built/topic")
            .expect("register bridge");
        flag.store(true, Ordering::Relaxed);

        let (_, error) = run.shutdown();

        assert!(error.is_none(), "{error:?}");
        assert!(
            !flag.load(Ordering::Relaxed),
            "a failed gateway construction must not leave its bridge enabled"
        );
        assert_baseline(&manager);
    }

    /// Hand oracle over every input: only a start with ingress topics, a
    /// gateway and the `open` posture takes LAN frames.
    #[test]
    fn ingress_takes_lan_frames_only_with_a_gateway_that_is_open() {
        for (has_ingress, networked, lan_access, expected) in [
            (false, false, LanAccess::Paired, None),
            (false, false, LanAccess::Open, None),
            (false, true, LanAccess::Paired, None),
            (false, true, LanAccess::Open, None),
            (
                true,
                false,
                LanAccess::Paired,
                Some(InertIngress::NoGateway),
            ),
            (true, false, LanAccess::Open, Some(InertIngress::NoGateway)),
            (true, true, LanAccess::Paired, Some(InertIngress::Paired)),
            (true, true, LanAccess::Open, None),
        ] {
            assert_eq!(
                inert_ingress(has_ingress, networked, lan_access),
                expected,
                "ingress={has_ingress} networked={networked} {lan_access:?}"
            );
            assert_eq!(validate_ingress_path(expected).is_ok(), expected.is_none());
        }
    }

    /// A gateway that failed after it registered an ingress bridge and its
    /// demand GET leaves both on the manager. The teardown releases each
    /// topic of the run's ingress list, and skips one the gateway never
    /// registered.
    #[test]
    fn a_half_built_gateway_teardown_releases_its_ingress_bridges() {
        let _serial = gateway_test_lock();
        let manager = network_manager("halfingress");
        let registered = "/half_built/ingress";
        let never_registered = "/half_built/unregistered";
        let mut run = Run::empty(Arc::clone(&manager));
        run.ownership = Some(
            GatewayOwnership::acquire(
                &manager,
                vec![registered.to_string(), never_registered.to_string()],
            )
            .expect("lease"),
        );
        let network = manager.network().expect("network");
        manager
            .register_run_ingress_topic(registered, 0x1234, MaxSliceLen::const_new(4096))
            .expect("register an ingress bridge");
        network
            .ensure_ingress_demand_keepalive(registered)
            .expect("demand the ingress topic");
        assert!(network.is_ingress_registered(registered));
        assert_eq!(network.ingress_demand_keepalive_topic_count(), 1);

        let (_, error) = run.shutdown();

        assert!(error.is_none(), "{error:?}");
        assert!(!network.is_ingress_registered(registered));
        assert!(!network.is_ingress_registered(never_registered));
        assert_eq!(network.ingress_demand_keepalive_topic_count(), 0);
        assert_baseline(&manager);
        // A topic another user bridged before the lease keeps its bridge
        // and its demand GET through this run's teardown.
        let foreign = "/half_built/foreign";
        manager
            .register_run_ingress_topic(foreign, 0x1234, MaxSliceLen::const_new(4096))
            .expect("another user's ingress bridge");
        network
            .ensure_ingress_demand_keepalive(foreign)
            .expect("another user's demand GET");
        let mut run = Run::empty(Arc::clone(&manager));
        run.ownership =
            Some(GatewayOwnership::acquire(&manager, vec![foreign.to_string()]).expect("lease"));
        let (_, error) = run.shutdown();
        assert!(error.is_none(), "{error:?}");
        assert!(network.is_ingress_registered(foreign));
        assert_eq!(network.ingress_demand_keepalive_topic_count(), 1);
        network.remove_ingress_demand_keepalive(foreign);
        manager
            .unregister_ingress_topic(foreign)
            .expect("release the other user's bridge");
        // The released topic registers again, as the next start does.
        manager
            .register_run_ingress_topic(registered, 0x1234, MaxSliceLen::const_new(4096))
            .expect("register the released topic again");
        manager
            .unregister_ingress_topic(registered)
            .expect("release it");
    }

    /// The commit holds the run's commit gate, not the status lock, from its
    /// last failure check through opening LAN access and replaying
    /// announces, so a worker failure cannot land between the check and the
    /// open while a status read still returns at once. Hand oracle: during
    /// the replay (the after-insert hook) the gate is held and the status
    /// lock is free; a worker failure raised there waits on the gate and
    /// lands only after the run is Running, so the commit succeeds and the
    /// failure is a started run's failure.
    #[test]
    fn a_worker_failure_cannot_land_between_the_commit_check_and_the_open() {
        let _serial = gateway_test_lock();
        let manager = network_manager("commitrace");
        let network = manager.network().expect("network");
        network.set_lan_access(LanAccess::Paired);
        manager
            .bridge_manager()
            .register_topic("/commit_race/topic")
            .expect("register bridge");
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));
        let mut run = Run::empty(Arc::clone(&manager));
        let gate_held = Arc::new(AtomicBool::new(false));
        let status_free = Arc::new(AtomicBool::new(false));
        let failer: Arc<Mutex<Option<JoinHandle<()>>>> = Arc::new(Mutex::new(None));
        {
            let status = Arc::clone(&status);
            let gate = Arc::clone(&run.commit_gate);
            let gate_held = Arc::clone(&gate_held);
            let status_free = Arc::clone(&status_free);
            let failer = Arc::clone(&failer);
            network.set_after_announce_insert_for_test(Some(Arc::new(move || {
                gate_held.store(gate.try_lock().is_err(), Ordering::SeqCst);
                status_free.store(status.try_lock().is_ok(), Ordering::SeqCst);
                let status = Arc::clone(&status);
                let gate = Arc::clone(&gate);
                *failer.lock().unwrap() = Some(thread::spawn(move || {
                    record_worker_failure(&gate, &status, codes::NETWORK, "late worker failure");
                }));
            })));
        }
        let (schemas, _) = SchemaSet::from_schemas(Vec::new()).expect("empty schema set");
        let plan = StartPlan {
            graph: None,
            graph_name: None,
            nodes: 0,
            schemas,
            publishes: Vec::new(),
            subscribes: Vec::new(),
            recorded_topics: None,
            recorded_graph_topics: None,
            listen: Vec::new(),
            connect: Vec::new(),
            inert_egress: false,
            inert_ingress: None,
            ingress_topics: 0,
            gateway: Some(GatewayStartPlan {
                plan: GatewayPlan {
                    egress_policy: GatewayEgressPolicy::AllowAll,
                    announce: Vec::new(),
                    ingress: Vec::new(),
                },
                serving: SchemaServing::default(),
                lan_access: LanAccess::Open,
                mdns: false,
            }),
            remote: None,
            recorder: None,
            graph_exit: None,
        };

        let result = commit(&mut run, &plan, &status, "t");
        network.set_after_announce_insert_for_test(None);
        let failer = failer.lock().unwrap().take().expect("the replay announced");
        failer.join().expect("failer thread");

        assert!(result.is_ok(), "{result:?}");
        assert!(
            gate_held.load(Ordering::SeqCst),
            "the commit gate must be held while LAN access opens"
        );
        assert!(
            status_free.load(Ordering::SeqCst),
            "a status read must not wait out the commit's network steps"
        );
        assert_eq!(network.lan_access(), LanAccess::Open);
        assert_eq!(lock_status(&status).state, RuntimeState::Failed);
        let (_, error) = run.shutdown();
        assert!(error.is_none(), "{error:?}");
    }

    /// A worker that failed before the commit keeps LAN access paired: the
    /// commit refuses before it writes the posture.
    #[test]
    fn a_worker_failure_before_the_commit_keeps_lan_access_paired() {
        let _serial = gateway_test_lock();
        let manager = network_manager("commitfailed");
        let network = manager.network().expect("network");
        network.set_lan_access(LanAccess::Paired);
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));
        set_thread_error(&status, codes::GRAPH, "early worker failure");
        let (schemas, _) = SchemaSet::from_schemas(Vec::new()).expect("empty schema set");
        let plan = StartPlan {
            graph: None,
            graph_name: None,
            nodes: 0,
            schemas,
            publishes: Vec::new(),
            subscribes: Vec::new(),
            recorded_topics: None,
            recorded_graph_topics: None,
            listen: Vec::new(),
            connect: Vec::new(),
            inert_egress: false,
            inert_ingress: None,
            ingress_topics: 0,
            gateway: Some(GatewayStartPlan {
                plan: GatewayPlan {
                    egress_policy: GatewayEgressPolicy::AllowAll,
                    announce: Vec::new(),
                    ingress: Vec::new(),
                },
                serving: SchemaServing::default(),
                lan_access: LanAccess::Open,
                mdns: false,
            }),
            remote: None,
            recorder: None,
            graph_exit: None,
        };
        let mut run = Run::empty(Arc::clone(&manager));

        let result = commit(&mut run, &plan, &status, "t");

        assert!(matches!(result, Err(EmbedError::Graph(_))), "{result:?}");
        assert_eq!(network.lan_access(), LanAccess::Paired);
        let (_, error) = run.shutdown();
        assert!(error.is_none(), "{error:?}");
    }

    /// A remote plane that refuses to serve fails the commit while LAN access
    /// is still paired: the plane serves before the posture opens.
    #[test]
    fn a_remote_plane_that_cannot_serve_fails_the_commit_before_lan_access_opens() {
        struct Refusing {
            manager: Arc<TransportManager>,
            seen: Arc<Mutex<Option<LanAccess>>>,
        }
        impl crate::remote::BoundRemote for Refusing {
            fn endpoint_id(&self) -> String {
                "refusing".to_string()
            }
            fn bound_sockets(&self) -> Vec<std::net::SocketAddr> {
                Vec::new()
            }
            fn serve(&mut self, _exit: crate::remote::RemoteExit) -> Result<(), String> {
                *self.seen.lock().unwrap() = self.manager.network().map(|n| n.lan_access());
                Err("the plane refused to serve".to_string())
            }
            fn stop(self: Box<Self>) -> Result<(), String> {
                Ok(())
            }
        }
        let _serial = gateway_test_lock();
        let manager = network_manager("commitremote");
        let network = manager.network().expect("network");
        network.set_lan_access(LanAccess::Paired);
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));
        let (schemas, _) = SchemaSet::from_schemas(Vec::new()).expect("empty schema set");
        let plan = StartPlan {
            graph: None,
            graph_name: None,
            nodes: 0,
            schemas,
            publishes: Vec::new(),
            subscribes: Vec::new(),
            recorded_topics: None,
            recorded_graph_topics: None,
            listen: Vec::new(),
            connect: Vec::new(),
            inert_egress: false,
            inert_ingress: None,
            ingress_topics: 0,
            gateway: Some(GatewayStartPlan {
                plan: GatewayPlan {
                    egress_policy: GatewayEgressPolicy::AllowAll,
                    announce: Vec::new(),
                    ingress: Vec::new(),
                },
                serving: SchemaServing::default(),
                lan_access: LanAccess::Open,
                mdns: false,
            }),
            remote: None,
            recorder: None,
            graph_exit: None,
        };
        let seen = Arc::new(Mutex::new(None));
        let mut run = Run::empty(Arc::clone(&manager));
        run.remote = Some(
            crate::remote::hosted_for_test(Box::new(Refusing {
                manager: Arc::clone(&manager),
                seen: Arc::clone(&seen),
            }))
            .expect("the remote plane lease"),
        );

        let result = commit(&mut run, &plan, &status, "t");

        assert!(matches!(result, Err(EmbedError::Remote(_))), "{result:?}");
        assert_eq!(*seen.lock().unwrap(), Some(LanAccess::Paired));
        assert_eq!(network.lan_access(), LanAccess::Paired);
        let (_, error) = run.shutdown();
        assert!(error.is_none(), "{error:?}");
    }

    /// A plane that does not stop fails the stop, and `status.remote` names
    /// it with its stop error. The stuck state stays until a later plane
    /// serves.
    #[test]
    fn a_plane_that_does_not_stop_stays_in_status_until_a_plane_serves() {
        struct Plane {
            id: &'static str,
            stops: bool,
        }
        impl crate::remote::BoundRemote for Plane {
            fn endpoint_id(&self) -> String {
                self.id.to_string()
            }
            fn bound_sockets(&self) -> Vec<std::net::SocketAddr> {
                vec!["127.0.0.1:4433".parse().unwrap()]
            }
            fn serve(&mut self, _exit: crate::remote::RemoteExit) -> Result<(), String> {
                Ok(())
            }
            fn stop(self: Box<Self>) -> Result<(), String> {
                if self.stops {
                    Ok(())
                } else {
                    Err("the endpoint did not close".to_string())
                }
            }
        }
        let _serial = gateway_test_lock();
        let temp = tempfile::tempdir().expect("temporary files directory");
        let mut runtime =
            EmbeddedRuntime::new(temp.path().to_path_buf(), "stuck_plane_test".into()).unwrap();
        let mut run = Run::empty(local_manager("stuck_plane"));
        run.remote = Some(
            crate::remote::hosted_for_test(Box::new(Plane {
                id: "stuck",
                stops: false,
            }))
            .expect("the remote plane lease"),
        );
        runtime.run = Some(run);
        set_state(&runtime.status, RuntimeState::Running);

        let error = runtime.stop().expect_err("the plane did not stop");

        assert!(matches!(error, EmbedError::Remote(_)), "{error:?}");
        let stuck = Some(RemoteStatus {
            endpoint_id: "stuck".to_string(),
            bound_sockets: vec!["127.0.0.1:4433".to_string()],
            stop_error: Some("the endpoint did not close".to_string()),
            off_reason: None,
        });
        assert_eq!(lock_status(&runtime.status).remote, stuck);

        // A later plane that serves replaces the stuck state.
        crate::remote::free_lease_for_test();
        set_state(&runtime.status, RuntimeState::Starting);
        let (schemas, _) = SchemaSet::from_schemas(Vec::new()).expect("empty schema set");
        let plan = StartPlan {
            graph: None,
            graph_name: None,
            nodes: 0,
            schemas,
            publishes: Vec::new(),
            subscribes: Vec::new(),
            recorded_topics: None,
            recorded_graph_topics: None,
            listen: Vec::new(),
            connect: Vec::new(),
            inert_egress: false,
            inert_ingress: None,
            ingress_topics: 0,
            gateway: None,
            remote: None,
            recorder: None,
            graph_exit: None,
        };
        let mut run = Run::empty(local_manager("served_plane"));
        run.remote = Some(
            crate::remote::hosted_for_test(Box::new(Plane {
                id: "served",
                stops: true,
            }))
            .expect("the lease is free again"),
        );
        commit(&mut run, &plan, &runtime.status, "t").expect("the plane serves");
        assert_eq!(
            lock_status(&runtime.status).remote,
            Some(RemoteStatus {
                endpoint_id: "served".to_string(),
                bound_sockets: vec!["127.0.0.1:4433".to_string()],
                stop_error: None,
                off_reason: None,
            })
        );
        let (_, error) = run.shutdown();
        assert!(error.is_none(), "{error:?}");
    }

    /// An unwind that drops a run whose plane does not stop writes no
    /// status, but the process record still names the plane: a status read
    /// shows it, and a later bind gives the start remote off, not an error.
    /// A stop that fails between a start's checks and its bind lands here
    /// too, since the bind reads the lease and the record in one step.
    #[test]
    fn a_plane_stuck_in_an_unwind_stays_named_and_a_later_bind_is_off() {
        struct Stuck;
        impl crate::remote::BoundRemote for Stuck {
            fn endpoint_id(&self) -> String {
                "unwound".to_string()
            }
            fn bound_sockets(&self) -> Vec<std::net::SocketAddr> {
                vec!["127.0.0.1:4433".parse().unwrap()]
            }
            fn serve(&mut self, _exit: crate::remote::RemoteExit) -> Result<(), String> {
                Ok(())
            }
            fn stop(self: Box<Self>) -> Result<(), String> {
                Err("the endpoint did not close".to_string())
            }
        }
        let _serial = gateway_test_lock();
        crate::remote::free_lease_for_test();
        let temp = tempfile::tempdir().expect("temporary files directory");
        let mut runtime =
            EmbeddedRuntime::new(temp.path().to_path_buf(), "unwound_plane_test".into()).unwrap();
        let mut run = Run::empty(local_manager("unwound_plane"));
        run.remote =
            Some(crate::remote::hosted_for_test(Box::new(Stuck)).expect("the remote plane lease"));
        runtime.run = Some(run);

        let unwound = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _run = runtime.run.take();
            panic!("a start panicked with its plane bound");
        }));

        assert!(unwound.is_err());
        let stuck = Some(RemoteStatus {
            endpoint_id: "unwound".to_string(),
            bound_sockets: vec!["127.0.0.1:4433".to_string()],
            stop_error: Some("the endpoint did not close".to_string()),
            off_reason: None,
        });
        let mut read = lock_status(&runtime.status).clone();
        assert_eq!(read.remote, None, "the unwind wrote no status");
        name_unstopped_plane(&mut read);
        assert_eq!(read.remote, stuck, "a status read names the stuck plane");
        let bound = crate::remote::bind(RemoteStart {
            state_root: temp.path().join("remote"),
            robot: "t".to_string(),
            relay: RemoteRelay::Disabled,
            manager: local_manager("unwound_bind"),
            serving: SchemaServing::default(),
            lan_access: LanAccess::Paired,
            teleop_allowed_topics: Vec::new(),
        });
        let outcome = match bound {
            Ok(Bound::Stuck(plane)) => Ok(Some(plane)),
            Ok(Bound::Hosted(_)) => Ok(None),
            Err(error) => Err(error.code()),
        };
        crate::remote::free_lease_for_test();
        assert_eq!(outcome, Ok(stuck), "the bind gives remote off");
    }

    /// A stop in another runtime that failed has written the process
    /// record but has not yet marked the lease unstopped: the lease still
    /// reads held. A bind in that step gives remote off, not code 18.
    #[test]
    fn a_bind_sees_a_failed_stop_before_the_lease_is_marked() {
        struct Plane;
        impl crate::remote::BoundRemote for Plane {
            fn endpoint_id(&self) -> String {
                "held".to_string()
            }
            fn bound_sockets(&self) -> Vec<std::net::SocketAddr> {
                vec!["127.0.0.1:4433".parse().unwrap()]
            }
            fn serve(&mut self, _exit: crate::remote::RemoteExit) -> Result<(), String> {
                Ok(())
            }
            fn stop(self: Box<Self>) -> Result<(), String> {
                Ok(())
            }
        }
        let _serial = gateway_test_lock();
        crate::remote::free_lease_for_test();
        let temp = tempfile::tempdir().expect("temporary files directory");
        let held = crate::remote::hosted_for_test(Box::new(Plane)).expect("the remote plane lease");
        let stuck = RemoteStatus {
            endpoint_id: "held".to_string(),
            bound_sockets: vec!["127.0.0.1:4433".to_string()],
            stop_error: Some("the endpoint did not close".to_string()),
            off_reason: None,
        };
        crate::remote::record_unstopped_for_test(stuck.clone());

        let bound = crate::remote::bind(RemoteStart {
            state_root: temp.path().join("remote"),
            robot: "t".to_string(),
            relay: RemoteRelay::Disabled,
            manager: local_manager("held_bind"),
            serving: SchemaServing::default(),
            lan_access: LanAccess::Paired,
            teleop_allowed_topics: Vec::new(),
        });
        let outcome = match bound {
            Ok(Bound::Stuck(plane)) => Ok(Some(plane)),
            Ok(Bound::Hosted(_)) => Ok(None),
            Err(error) => Err(error.code()),
        };
        drop(held);
        crate::remote::free_lease_for_test();
        assert_eq!(outcome, Ok(Some(stuck)), "the bind gives remote off");
    }

    /// A start that its config refuses still names a plane in this process
    /// that did not stop, from the process record.
    #[test]
    fn a_refused_start_names_a_plane_that_did_not_stop() {
        let _serial = gateway_test_lock();
        crate::remote::free_lease_for_test();
        let temp = tempfile::tempdir().expect("temporary files directory");
        let mut runtime =
            EmbeddedRuntime::new(temp.path().to_path_buf(), "refused_start_test".into()).unwrap();
        let stuck = RemoteStatus {
            endpoint_id: "refused".to_string(),
            bound_sockets: vec!["127.0.0.1:4433".to_string()],
            stop_error: Some("the endpoint did not close".to_string()),
            off_reason: None,
        };
        crate::remote::record_unstopped_for_test(stuck.clone());

        let result = runtime.start_accepted("not json");

        let remote = lock_status(&runtime.status).remote.clone();
        crate::remote::free_lease_for_test();
        assert!(result.is_err(), "{result:?}");
        assert_eq!(remote, Some(stuck), "the refused start names the plane");
    }

    #[test]
    fn a_panicked_worker_still_yields_the_recorder_summary() {
        let mut run = Run::empty(local_manager("panicked_worker"));
        run.graph = Some(GraphWorker {
            running: Arc::new(AtomicBool::new(true)),
            ready: Arc::new(AtomicBool::new(true)),
            thread: std::thread::spawn(|| -> Result<(), String> {
                panic!("graph worker unwound");
            }),
        });
        run.recorder = Some(RecorderWorker {
            shutdown: Arc::new(AtomicBool::new(false)),
            thread: std::thread::spawn(|| Ok(bagd_summary(3))),
        });

        let (summary, error) = run.shutdown();

        let summary = summary.expect("a worker panic must not lose the recorder summary");
        assert_eq!(summary.messages, 3);
        assert!(matches!(error, Some(EmbedError::Graph(_))));
    }

    #[test]
    fn graph_exit_records_errors_as_graph_failures() {
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));
        let running = AtomicBool::new(true);

        record_graph_exit(&status, &running, &Err("graph error".to_string()));

        let status = lock_status(&status);
        assert_eq!(status.state, RuntimeState::Failed);
        assert_eq!(
            status.last_error,
            Some(LastError {
                code: codes::GRAPH,
                message: "graph error".to_string(),
            })
        );
    }

    #[test]
    fn graph_exit_finishes_running_and_starting_graphs() {
        for state in [RuntimeState::Running, RuntimeState::Starting] {
            let status = Arc::new(Mutex::new(Status::new("t".to_string())));
            lock_status(&status).state = state;
            let running = AtomicBool::new(true);

            record_graph_exit(&status, &running, &Ok(()));

            assert_eq!(lock_status(&status).state, RuntimeState::Finished);
        }
    }

    #[test]
    fn graph_exit_preserves_status_when_shutdown_is_in_progress_or_failed() {
        let status = Arc::new(Mutex::new(Status::new("t".to_string())));
        lock_status(&status).state = RuntimeState::Running;
        let running = AtomicBool::new(false);

        record_graph_exit(&status, &running, &Ok(()));

        assert_eq!(lock_status(&status).state, RuntimeState::Running);

        lock_status(&status).state = RuntimeState::Stopping;
        running.store(true, Ordering::Relaxed);
        record_graph_exit(&status, &running, &Ok(()));
        assert_eq!(lock_status(&status).state, RuntimeState::Stopping);

        let failure = LastError {
            code: codes::NETWORK,
            message: "existing failure".to_string(),
        };
        {
            let mut status = lock_status(&status);
            status.state = RuntimeState::Failed;
            status.last_error = Some(failure.clone());
        }
        record_graph_exit(&status, &running, &Ok(()));
        let status = lock_status(&status);
        assert_eq!(status.state, RuntimeState::Failed);
        assert_eq!(status.last_error, Some(failure));
    }

    #[test]
    fn a_frame_without_a_caller_stamp_takes_the_clock_time() {
        assert_eq!(frame_stamp(42, None).unwrap(), 42);
    }

    #[test]
    fn a_caller_stamp_up_to_one_second_ahead_is_taken_as_is() {
        assert_eq!(frame_stamp(5_000_000_000, Some(0)).unwrap(), 0);
        assert_eq!(
            frame_stamp(5_000_000_000, Some(4_999_999_999)).unwrap(),
            4_999_999_999
        );
        assert_eq!(
            frame_stamp(5_000_000_000, Some(6_000_000_000)).unwrap(),
            6_000_000_000
        );
    }

    #[test]
    fn a_caller_stamp_more_than_one_second_ahead_is_refused() {
        let error = frame_stamp(5_000_000_000, Some(6_000_000_001)).unwrap_err();
        assert!(matches!(error, EmbedError::InvalidArgument(_)), "{error:?}");
        assert_eq!(
            error.to_string(),
            "publish stamp 6000000001 ns is more than 1000000000 ns ahead of the runtime clock (5000000000 ns)"
        );
        assert!(frame_stamp(0, Some(1_000_000_001)).is_err());
        assert!(frame_stamp(0, Some(u64::MAX)).is_err());
    }

    #[test]
    fn the_lead_bound_saturates_at_the_end_of_the_clock() {
        // Near u64::MAX the bound would overflow; it saturates, so every
        // stamp is within it.
        assert_eq!(
            frame_stamp(u64::MAX - 10, Some(u64::MAX)).unwrap(),
            u64::MAX
        );
    }
}
