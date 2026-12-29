// SPDX-License-Identifier: AGPL-3.0-only
//! The iroh WAN [`MirrorPlane`] — the WAN half of the
//! dual-plane, one-endpoint model, folding cerulion_connectd's re-inject engine into
//! netd.
//!
//! A robot is ONE identity reachable over two transports (zenoh on the LAN, iroh over
//! the WAN), and netd owns THE one mirror publisher per `(robot, topic)` for BOTH.
//! Where the zenoh [`GatewayMirrorPlane`](crate::mirror::GatewayMirrorPlane) ensures a
//! mirror via `register_ingress_topic` (a zenoh subscriber + the SHM mirror
//! publisher), this plane ensures the SAME kind of mirror over iroh: it dials the
//! robot's `cerulion/wire/2` ALPN, demands the topic over the shared `cerulion_q`
//! control vocabulary, and re-injects each per-topic uni-stream frame into desk SHM
//! through the SHARED validated re-inject primitive
//! [`IngressInjector::reinject_raw`](cerulion_core::transport::network::IngressInjector::reinject_raw)
//! (the `total_size` + `schema_hash` gate — the SAME primitive
//! `cerulion connect`'s `run_topic_reader` drives, so there is ONE validated re-inject
//! implementation, never a fork).
//!
//! Canonical ingress and isolated observers share the desk endpoint. Observer
//! injectors use `TopicKey::local_topic`, preserving the canonical topic in wire/2
//! requests and reader bookkeeping while keeping a local producer's slot separate.
//!
//! # LAN parity: the injector is created SYNCHRONOUSLY (no phantom mirror)
//!
//! The zenoh plane's `register_ingress_topic` fails SYNCHRONOUSLY + loudly when the
//! desk-local single-writer mirror slot is already taken (a local producer / a second
//! mirror). This plane matches that: `ensure_mirror` creates the desk-local
//! [`IngressInjector`] SYNCHRONOUSLY — the injector's existence IS the mirror's
//! readiness — BEFORE spawning the background reader. A slot-taken failure fails the
//! demand with NO mirror state left behind, so the daemon never commits a refcount +
//! presence on a dead mirror (the phantom-mirror class).
//!
//! # Bounded everywhere (no admit-then-stall wedge)
//!
//! netd's daemon calls [`MirrorPlane::ensure_mirror`] / [`MirrorPlane::release_mirror`]
//! WHILE holding the registry lock. iroh is async, so this plane owns a dedicated
//! multi-thread tokio [`Runtime`] and each `MirrorPlane` method `block_on`s a bounded
//! op: EVERY await in the dial/demand path (endpoint bind, dial, open control stream,
//! each control write + read, uni-stream accept, preamble read) is wrapped in a
//! `bounded` timeout so an admit-then-stall peer fails FAST + LOUD rather than pinning
//! the control lock indefinitely. Moving that network I/O off the lock entirely (a
//! per-key background ensure) would be a broader daemon refactor; it is not done here.
//!
//! # Connection health (no orphaned / poisoned connections)
//!
//! A control-stream error/timeout desyncs the (cancel-unsafe) framing, so a
//! per-robot connection whose control round-trip failed is marked `control_poisoned`
//! and DROPPED (the next demand re-dials a fresh connection). A demand that fails after
//! the dial (e.g. a slot-taken injector) also drops a now-readerless connection, so a
//! failed demand never leaves an orphaned connection wedging the robot.
//!
//! # Reader-death observability (mid-stream disconnect)
//!
//! Each per-topic reader runs to completion in a supervising task. On an INTENTIONAL
//! release the task is aborted (the death handler is cancelled before it runs); on a
//! NATURAL exit (the robot dropped the connection / tap) the death handler fires a
//! LOUD `error!`, drops the SHM injector (frees the slot), removes the reader + its
//! provenance, and drops the connection if it was the last — so the plane never keeps
//! a zombie mirror. Clearing the DAEMON's refcount/presence so a re-demand
//! auto-re-creates (rather than short-circuiting to `AlreadyMirrored`) needs a
//! plane→daemon death-notification seam that does not exist yet.
//!
//! # Pairing / trust preserved
//!
//! The dial uses the robot's PINNED [`EndpointId`](cerulion_link::EndpointId) (from
//! the WAN registry) + the desk's device seed — so the QUIC/TLS device-key
//! authentication is unchanged: a mis-keyed robot fails the peer-identity check, and
//! an unpaired desk key is REFUSED by the robot's `PairingAuthorizer` (surfaced here
//! as a loud [`MirrorError::Iroh`] at the catalog gate). netd folds in the re-inject
//! engine; it does NOT touch the robot's accept gate.
//!
//! Whole module `#[cfg(feature = "wan")]` — `wan` is DEFAULT-ON (the shipped netd
//! includes the iroh WAN plane; `--no-default-features` is the lean opt-out). netd is
//! kept out of `default-members` so a plain `cargo build` stays iroh-free.

use std::collections::{HashMap, HashSet};
use std::future::Future;
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use cerulion_core::transport::cerulion_q::{
    CatalogReply, SchemaReply, CATALOG_WIRE_VERSION, SCHEMA_WIRE_VERSION,
};
use cerulion_core::transport::demand_authorizer::{
    AllowAllAuthorizer, DemandAuthorizer, DemandDecision, DemandSubject,
};
use cerulion_core::transport::network::{IngressInjector, ReinjectOutcome};
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::TransportManager;
use cerulion_link::{
    accept_uni_frame_stream, alpn, build_endpoint, dial, direct_addr, open_frame_stream,
    read_frame, write_frame, Connection, Endpoint, EndpointAddr, EndpointConfig, QuicOpsStream,
    RecvStream, SendStream, DEFAULT_MAX_FRAME_LEN,
};
use cerulion_pairing::client::DeviceIdentity;
// The SHARED epoch-push substrate — the SAME decisions the `cerulion connect`
// verb makes on ITS dial (one implementation, never a fork).
use cerulion_wireclient::epoch::{
    classify_epoch_reply, note_transport_failure, prepare_epoch_push, sanitize_peer_text,
    EpochPushPlan,
};
pub use cerulion_wireclient::epoch::{EpochPushOutcome, EpochPushSeverity};
use cerulion_wireclient::protocol::{
    decode_first_reply, is_unpaired_refusal, StreamPreamble, WireRequest, WireResponse,
};
use tokio::runtime::{Handle, Runtime};
use tokio::sync::watch;
use tokio::sync::Mutex as AsyncMutex;
use tokio::task::JoinHandle;

use crate::mirror::{MirrorError, MirrorPlane, MirrorRelease};
use crate::registry::TopicKey;
use crate::wan::{WanRegistry, WanRobot};

/// The default bound on a WAN dial + each control/stream await. Held under the
/// daemon's registry lock (see the module docs), so it is SHORTER than
/// `cerulion connect`'s 30 s default: a slow/unreachable WAN robot must fail fast +
/// loud rather than pin every other control op. Overridable via
/// [`IrohMirrorPlane::with_dial_timeout`] (tests shorten it).
pub const DEFAULT_WAN_DIAL_TIMEOUT: Duration = Duration::from_secs(15);

/// How long a release's undemand may still run once its outbound server stops.
/// The undemand is one control round trip on an established connection, so a
/// live robot answers within a round-trip time, well under this; a robot that
/// died without closing never does, and the server's drop then waits at most
/// this long for each release in flight instead of the 15 s dial timeout.
const RELEASE_STOP_ALLOWANCE: Duration = Duration::from_secs(1);

enum PlaneRuntime {
    Owned(Runtime),
    Shared(Handle),
}

impl PlaneRuntime {
    fn block_on<F: Future>(&self, future: F) -> F::Output {
        match self {
            Self::Owned(runtime) => runtime.block_on(future),
            Self::Shared(runtime) => runtime.block_on(future),
        }
    }

    fn spawn<F>(&self, future: F) -> JoinHandle<F::Output>
    where
        F: Future + Send + 'static,
        F::Output: Send + 'static,
    {
        match self {
            Self::Owned(runtime) => runtime.spawn(future),
            Self::Shared(runtime) => runtime.spawn(future),
        }
    }
}

/// TLS reachability of a registered endpoint, without requesting access or data.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RobotProbeOutcome {
    /// The endpoint completed TLS with the expected robot key.
    Online,
    /// The endpoint was not reached within the caller's budget.
    /// This is not evidence that the robot is powered off.
    NotReached { reason: String },
}

/// Close a transient connection even when a total deadline cancels its future.
struct CloseOnDrop(Option<Connection>);

impl CloseOnDrop {
    fn new(connection: &Connection) -> Self {
        Self(Some(connection.clone()))
    }

    fn disarm(mut self) {
        self.0 = None;
    }
}

impl Drop for CloseOnDrop {
    fn drop(&mut self) {
        if let Some(connection) = self.0.take() {
            connection.close(0u32.into(), b"transient operation finished");
        }
    }
}

/// The per-mirror ingress buffer ceiling — DERIVED from cerulion_core's
/// `graph::config::DEFAULT_MAX_SLICE_LEN` (128 MiB), the SAME value netd's zenoh plane
/// (`register_ingress_topic`) and the graph build use, so BOTH planes provision the
/// mirror identically (a topic behaves the same regardless of which plane serves it).
/// A frame larger than the wire read cap ([`DEFAULT_MAX_FRAME_LEN`], 16 MiB) is
/// refused before it reaches the injector, and iceoryx2 Static pools are lazy, so an
/// oversized ceiling costs nothing until used.
const MIRROR_MAX_SLICE_LEN: MaxSliceLen =
    MaxSliceLen::const_new(cerulion_core::graph::config::DEFAULT_MAX_SLICE_LEN as u32);

/// One live iroh connection to a WAN robot: its QUIC connection, the ONE bidi control
/// stream (reused for every demand/undemand), the per-topic reader tasks, and a
/// poison flag set when a control round-trip desyncs the (cancel-unsafe) framing.
struct RobotConn {
    connection: Connection,
    control_send: SendStream,
    control_recv: RecvStream,
    /// topic → the supervising reader task. Aborting it on release cancels BEFORE the
    /// death handler runs; a natural exit (robot disconnect) runs the death handler.
    readers: HashMap<String, JoinHandle<()>>,
    /// Set when a control round-trip errors/times out — the framing is desynced, so
    /// this connection is fatal for future demands and must be re-dialed.
    control_poisoned: bool,
}

struct DemandGuard<'a> {
    connection: &'a mut RobotConn,
    completed: bool,
}

impl Drop for DemandGuard<'_> {
    fn drop(&mut self) {
        if !self.completed {
            // Cancellation can leave framed control or a new tap half consumed.
            self.connection.control_poisoned = true;
            self.connection
                .connection
                .close(0u32.into(), b"mirror demand cancelled");
            for reader in self.connection.readers.values() {
                reader.abort();
            }
        }
    }
}

struct CatalogFailure {
    unpaired: bool,
    reason: String,
}

impl From<String> for CatalogFailure {
    fn from(reason: String) -> Self {
        Self {
            unpaired: false,
            reason,
        }
    }
}

/// The plane's mutable async state (behind a tokio [`AsyncMutex`] so it can be held
/// across `.await`s — the daemon serializes calls anyway, so contention is nil): the
/// LAZY desk iroh endpoint (built on the first ensure) + the per-robot connections.
struct IrohState {
    /// The desk's iroh endpoint (wire ALPN only — the desk never accepts). Built
    /// lazily on the first `ensure_mirror`.
    endpoint: Option<Endpoint>,
    /// robot name → its live connection.
    robots: HashMap<(String, bool), RobotConn>,
    account_invalidated: bool,
    /// Shared endpoints belong to the serving host and must never be closed here.
    shared_endpoint: bool,
}

/// The iroh WAN mirror plane. Owns the desk's iroh endpoint, the per-robot
/// connections, and a dedicated tokio runtime, and re-injects each demanded topic
/// into `manager`'s desk SHM. `Send + Sync` (shared across the daemon threads behind
/// the trait object).
pub struct IrohMirrorPlane {
    /// The desk's local SHM transport (SHARED with the zenoh plane — the ONE mirror
    /// per topic lives here). `create_ingress_injector` is zenoh-free.
    manager: Arc<TransportManager>,
    /// The WAN robot registry (dial params + the desk seed + relay posture).
    registry: Arc<WanRegistry>,
    /// The dedicated tokio runtime the async iroh world runs on.
    rt: PlaneRuntime,
    /// The lazy endpoint + per-robot connections.
    inner: Arc<AsyncMutex<IrohState>>,
    /// The bound on a dial + each control/stream await.
    dial_timeout: Duration,
    /// Netd's OWN desk device key (the public half of the WAN registry's desk
    /// seed) — the DEMANDER identity threaded onto the pre-flight
    /// [`DemandSubject::Wan`]. netd is the party asking the robot for the topic, so its
    /// own desk key (the key the robot TLS-authenticates + access-lists) is the true
    /// demander — NEVER the dial target. Derived once at construction.
    desk_key: [u8; 32],
    /// The WAN half of the ONE demand-authorization seam — consulted
    /// BEFORE dialing so an unauthorized WAN demand never opens a connection. This
    /// COMPOSES WITH (never replaces) the robot's own `PairingAuthorizer` accept at the
    /// `cerulion/wire/2` ALPN (which still refuses an unpaired desk key on the wire); it
    /// is netd's desk-side pre-flight gate. It STAYS the deny-nothing
    /// [`AllowAllAuthorizer`] (byte-identical): the robot is the authoritative
    /// per-demand enforcement point — the `is_allowed`-backed
    /// `PairingAuthorizer` is installed on the ROBOT serving plane, NOT here
    /// (netd holds no robot access list). A desk-side authorizer that ever DID resolve
    /// this subject would resolve netd's OWN desk account (`desk_key`), not the dial
    /// target's — the true client-side identity.
    authorizer: Arc<dyn DemandAuthorizer>,
    /// Robot → the outcome of its LAST revocation-epoch push, so a
    /// non-delivery is observable state rather than log-only (Principle #3). Read via
    /// [`Self::last_push_outcome`].
    epoch_pushes: Arc<AsyncMutex<HashMap<String, EpochPushOutcome>>>,
    /// Robots whose missing epoch cache has already been logged, so the
    /// no-cached-epoch `info!` fires once per (robot, process) instead of on every
    /// reconnect. A plain `std` mutex (no `.await` is ever held across it) so the
    /// shared push substrate can consult it as a synchronous gate.
    missing_cache_noted: Arc<std::sync::Mutex<HashSet<String>>>,
    shared_control: Option<crate::shared_endpoint::SharedMirrorPlane>,
    /// On a plane serving an outbound control client: turns true, or loses its
    /// sender, when that server stops. An in-flight demand, probe, catalog or
    /// schema query is then abandoned.
    owner_stop: Option<watch::Receiver<bool>>,
}

impl IrohMirrorPlane {
    #[cfg(test)]
    pub(crate) fn poison_membership_cleanup_for_test(&self) {
        let diagnostics = self.missing_cache_noted.clone();
        assert!(std::thread::spawn(move || {
            let _guard = diagnostics.lock().unwrap();
            panic!("poison the retired-membership diagnostics lock");
        })
        .join()
        .is_err());
    }

    /// Build the iroh WAN plane over the desk's `manager` (its SHM mirror target) and
    /// `registry` (the WAN dial params). Builds the dedicated tokio runtime; binds NO
    /// iroh endpoint yet (the endpoint is lazy — bound on the first ensure).
    ///
    /// # Errors
    ///
    /// If the tokio runtime cannot be built.
    pub fn new(manager: Arc<TransportManager>, registry: Arc<WanRegistry>) -> Result<Self, String> {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .thread_name("netd-iroh")
            .build()
            .map_err(|e| format!("failed to build the cerulion-netd iroh runtime: {e}"))?;
        Ok(Self::from_runtime(
            manager,
            registry,
            PlaneRuntime::Owned(rt),
        ))
    }

    fn from_runtime(
        manager: Arc<TransportManager>,
        registry: Arc<WanRegistry>,
        rt: PlaneRuntime,
    ) -> Self {
        // Derive netd's OWN desk device key (the demander identity) from the
        // WAN registry's desk seed — the SAME ed25519 public half the endpoint's iroh
        // id would carry, computed here without binding the (lazy) endpoint so the
        // pre-flight gate can run before a dial.
        let desk_key = DeviceIdentity::from_seed(&registry.desk_seed())
            .public_key()
            .0;
        Self {
            manager,
            registry,
            rt,
            inner: Arc::new(AsyncMutex::new(IrohState {
                endpoint: None,
                robots: HashMap::new(),
                account_invalidated: false,
                shared_endpoint: false,
            })),
            dial_timeout: DEFAULT_WAN_DIAL_TIMEOUT,
            desk_key,
            authorizer: Arc::new(AllowAllAuthorizer),
            epoch_pushes: Arc::new(AsyncMutex::new(HashMap::new())),
            missing_cache_noted: Arc::new(std::sync::Mutex::new(HashSet::new())),
            shared_control: None,
            owner_stop: None,
        }
    }

    /// Build directly on the owner's runtime without starting per-client
    /// runtime threads. The endpoint must match the current device identity.
    pub(crate) fn on_owned_endpoint(
        manager: Arc<TransportManager>,
        registry: Arc<WanRegistry>,
        endpoint: Endpoint,
        runtime: Handle,
    ) -> Result<Self, String> {
        let plane = Self::from_runtime(manager, registry, PlaneRuntime::Shared(runtime));
        if endpoint.id().as_bytes() != &plane.desk_key || endpoint.is_closed() {
            return Err("shared endpoint does not match the current live device key".into());
        }
        let mut state = plane
            .inner
            .try_lock()
            .map_err(|_| "new shared plane is busy")?;
        state.endpoint = Some(endpoint);
        state.shared_endpoint = true;
        drop(state);
        Ok(plane)
    }

    /// Abandon an in-flight demand, probe, catalog or schema query as soon as
    /// `stop` turns true or its sender drops: the outbound server that owns
    /// this plane is shutting down.
    pub(crate) fn with_owner_stop(mut self, stop: watch::Receiver<bool>) -> Self {
        self.owner_stop = Some(stop);
        self
    }

    /// Consume through the serving host's endpoint without binding another one.
    /// The registry must carry the same device identity as the endpoint.
    /// `runtime` is the endpoint owner's runtime and must outlive the endpoint.
    pub fn with_endpoint(mut self, endpoint: Endpoint, runtime: Handle) -> Result<Self, String> {
        if endpoint.id().as_bytes() != &self.desk_key {
            return Err("shared endpoint does not match the current device key".into());
        }
        self.rt.block_on(async {
            let mut state = self.inner.lock().await;
            if state.endpoint.is_some() || !state.robots.is_empty() {
                return Err::<(), String>(
                    "shared endpoint must be installed before any outgoing operation".into(),
                );
            }
            state.endpoint = Some(endpoint);
            state.shared_endpoint = true;
            Ok(())
        })?;
        // Iroh connection drivers must survive local control/mirror retirement.
        // A separate mirror runtime would strand their endpoint close events.
        self.rt = PlaneRuntime::Shared(runtime);
        Ok(self)
    }

    /// Delegate outbound mirrors to the serving process's owned endpoint.
    /// This constructor never binds an endpoint in the consumer process.
    pub fn new_shared(
        manager: Arc<TransportManager>,
        registry: Arc<WanRegistry>,
        socket: std::path::PathBuf,
    ) -> Result<Self, String> {
        let shared_control = crate::shared_endpoint::SharedMirrorPlane::new(
            socket,
            manager.clone(),
            registry.clone(),
        );
        let mut plane = Self::new(manager, registry)?;
        plane.shared_control = Some(shared_control);
        Ok(plane)
    }

    pub(crate) fn registry_owner(
        &self,
        proof: Option<Arc<cerulion_pairing::verify::OwnerCertificatePresentationWire>>,
    ) -> Result<(), String> {
        self.registry.replace_owner_certificate(proof)
    }

    /// Consume a persistent shared-control transport loss for registry retirement.
    pub(crate) fn take_shared_transport_loss(&self) -> bool {
        self.shared_control
            .as_ref()
            .is_some_and(|control| control.take_transport_loss())
    }

    pub(crate) fn shares_owned_endpoint(&self) -> bool {
        self.shared_control.is_some()
    }

    pub(crate) fn synchronize_shared_endpoint(&self) -> Result<Vec<TopicKey>, String> {
        self.synchronize_shared_endpoint_until(
            Instant::now() + crate::shared_endpoint::CONTROL_TIMEOUT,
        )
    }

    pub(crate) fn synchronize_shared_endpoint_until(
        &self,
        deadline: Instant,
    ) -> Result<Vec<TopicKey>, String> {
        self.shared_control
            .as_ref()
            .ok_or_else(|| "mirror plane does not share an owned endpoint".to_owned())?
            .sync_until(deadline)
    }

    pub(crate) fn ensure_shared_mirror_until(
        &self,
        key: &TopicKey,
        schema_hash: u64,
        deadline: Instant,
    ) -> Result<(), String> {
        let control = self
            .shared_control
            .as_ref()
            .ok_or_else(|| "mirror plane does not share an owned endpoint".to_owned())?;
        if let DemandDecision::Deny { reason } = self.authorizer.authorize_demand(
            &DemandSubject::Wan {
                demander_key: self.desk_key,
            },
            &key.topic,
        ) {
            return Err(reason.to_string());
        }
        control.ensure_until(key, schema_hash, deadline)
    }

    pub(crate) fn ensure_mirror_until(
        &self,
        key: &TopicKey,
        schema_hash: u64,
        deadline: Instant,
    ) -> Result<(), String> {
        if self.shares_owned_endpoint() {
            return self.ensure_shared_mirror_until(key, schema_hash, deadline);
        }
        if Instant::now() >= deadline {
            return Err("WAN mirror restoration deadline expired".into());
        }
        self.rt.block_on(async {
            tokio::time::timeout_at(
                tokio::time::Instant::from_std(deadline),
                self.ensure_async(key, schema_hash),
            )
            .await
            .map_err(|_| "WAN mirror restoration deadline expired".to_owned())?
        })
    }

    /// Override the dial / await timeout (tests shorten it to catch a stalling /
    /// unreachable robot fast).
    pub fn with_dial_timeout(mut self, dial_timeout: Duration) -> Self {
        self.dial_timeout = dial_timeout;
        self
    }

    /// Install the WAN demand-authorization pre-flight gate. In production
    /// this STAYS the deny-nothing [`AllowAllAuthorizer`] — the robot's serving-side
    /// `PairingAuthorizer` (installed on the robot) is the authoritative
    /// per-demand enforcement point; netd's desk-side gate is a pre-dial hook that holds
    /// no robot access list. Tests inject a stub deny-authorizer to prove the WAN
    /// pre-dial refusal short-circuits ahead of any endpoint bind / dial.
    pub fn with_authorizer(mut self, authorizer: Arc<dyn DemandAuthorizer>) -> Self {
        self.authorizer = authorizer;
        self
    }

    /// Retire this account's WAN sessions and prevent new demands on this plane.
    ///
    /// Account/key changes require a new plane and registry. The caller must also
    /// retire its mirror bookkeeping before installing that replacement.
    pub fn invalidate_account(&self) -> Result<(), String> {
        if let Some(control) = &self.shared_control {
            let cleanup_result = control.invalidate();
            return self
                .registry
                .replace_owner_certificate(None)
                .and(cleanup_result);
        }
        let proof_result = self.registry.replace_owner_certificate(None);
        let cleanup_result = self.rt.block_on(async {
            let mut state = self.inner.lock().await;
            state.account_invalidated = true;
            let mut retired = Vec::new();
            for (robot, connection) in state.robots.drain() {
                connection
                    .connection
                    .close(0u32.into(), b"account invalidated");
                for (topic, reader) in connection.readers {
                    reader.abort();
                    let _ = reader.await;
                    retired.push(if robot.1 {
                        TopicKey::observed(&robot.0, &topic)
                    } else {
                        TopicKey::new(&robot.0, &topic)
                    });
                }
            }
            retired.sort();
            let mut cleanup_error = None;
            for key in retired {
                if let Err(error) = self
                    .manager
                    .unregister_mirror_provenance(&key.local_topic())
                {
                    cleanup_error.get_or_insert_with(|| {
                        format!("could not remove retired WAN mirror provenance: {error}")
                    });
                }
            }
            self.epoch_pushes.lock().await.clear();
            match self.missing_cache_noted.lock() {
                Ok(mut noted) => noted.clear(),
                Err(_) => {
                    cleanup_error.get_or_insert_with(|| {
                        "could not clear retired WAN epoch diagnostics".into()
                    });
                }
            }
            if let Some(endpoint) = state.endpoint.take() {
                if !state.shared_endpoint {
                    endpoint.close().await;
                }
            }
            cleanup_error.map_or(Ok(()), Err)
        });
        proof_result.and(cleanup_result)
    }

    /// Replace membership within the same account and reuse its existing endpoint.
    /// Unchanged peers keep their readers. Removed or changed peers are retired;
    /// the returned keys must also be removed from daemon assignment bookkeeping.
    ///
    /// The account controller must serialize this call with its pinned assignments.
    /// On any cleanup error it must invalidate the whole plane and retire all of
    /// its assignments: transport teardown cannot be rolled back.
    pub fn update_membership(
        &self,
        robots: HashMap<String, WanRobot>,
    ) -> Result<Vec<TopicKey>, String> {
        if self.shares_owned_endpoint() {
            self.registry.replace_membership(robots)?;
            return self.synchronize_shared_endpoint();
        }
        if robots
            .keys()
            .any(|robot| robot.is_empty() || robot.trim() != robot)
        {
            return Err("WAN robot membership requires nonempty canonical identifiers".into());
        }
        self.rt.block_on(async {
            let mut state = self.inner.lock().await;
            if state.account_invalidated {
                return Err(
                    "WAN account changed; recreate the account plane before dialing".into(),
                );
            }
            let previous = self.registry.membership_snapshot()?;
            let mut changed: Vec<_> = previous
                .iter()
                .filter(|(robot, peer)| robots.get(*robot).is_none_or(|next| next.eid != peer.eid))
                .map(|(robot, _)| robot.clone())
                .collect();
            changed.sort();
            let mut retired = Vec::new();
            for robot in &changed {
                for observer in [false, true] {
                    if let Some(connection) = state.robots.remove(&(robot.clone(), observer)) {
                        connection
                            .connection
                            .close(0u32.into(), b"robot membership changed");
                        for (topic, reader) in connection.readers {
                            reader.abort();
                            let _ = reader.await;
                            retired.push(if observer {
                                TopicKey::observed(robot, &topic)
                            } else {
                                TopicKey::new(robot, &topic)
                            });
                        }
                    }
                }
            }
            retired.sort();
            let mut cleanup_error = None;
            for key in &retired {
                if let Err(error) = self
                    .manager
                    .unregister_mirror_provenance(&key.local_topic())
                {
                    cleanup_error.get_or_insert_with(|| {
                        format!("could not remove retired WAN mirror provenance: {error}")
                    });
                }
            }
            {
                let mut epochs = self.epoch_pushes.lock().await;
                for robot in &changed {
                    epochs.remove(robot);
                }
            }
            match self.missing_cache_noted.lock() {
                Ok(mut noted) => {
                    for robot in &changed {
                        noted.remove(robot);
                    }
                }
                Err(_) => {
                    cleanup_error.get_or_insert_with(|| {
                        "could not clear retired WAN epoch diagnostics".into()
                    });
                }
            }
            if let Some(error) = cleanup_error {
                state.account_invalidated = true;
                return Err(error);
            }
            if let Err(error) = self.registry.replace_membership(robots) {
                state.account_invalidated = true;
                return Err(error);
            }
            Ok(retired)
        })
    }

    /// Check TLS reachability only. No control request, enrollment or demand is
    /// sent. The total budget includes waiting for the plane and endpoint setup.
    pub fn probe_robot(&self, robot: &str, timeout: Duration) -> Result<RobotProbeOutcome, String> {
        if let Some(control) = &self.shared_control {
            return control.probe(robot, timeout);
        }
        let probe = async {
            match tokio::time::timeout(timeout, async {
                let mut state = self.inner.lock().await;
                let wan = self
                    .registry
                    .get(robot)?
                    .ok_or_else(|| format!("robot '{robot}' has no WAN endpoint configured"))?;
                let endpoint = self.query_endpoint(&mut state).await?;
                let peer = if wan.direct_addrs.is_empty() {
                    EndpointAddr::new(wan.eid)
                } else {
                    direct_addr(wan.eid, wan.direct_addrs.iter().copied())
                };
                match dial(&endpoint, peer, alpn::WIRE).await {
                    Ok(connection) => {
                        let _close = CloseOnDrop::new(&connection);
                        if connection.remote_id() != wan.eid {
                            return Err("robot TLS identity did not match the registry".into());
                        }
                        Ok(RobotProbeOutcome::Online)
                    }
                    Err(error) => Ok(RobotProbeOutcome::NotReached {
                        reason: sanitize_peer_text(&error.to_string()),
                    }),
                }
            })
            .await
            {
                Ok(result) => result,
                Err(_) => Ok(RobotProbeOutcome::NotReached {
                    reason: "robot reachability check exceeded its time budget".into(),
                }),
            }
        };
        self.rt
            .block_on(self.until_owner_stops("probe", robot, None, probe))
            .unwrap_or_else(|| Err(crate::shared_endpoint::OWNER_STOPPING.to_owned()))
    }

    /// Fetch fresh authorized metadata after enrollment and the cached epoch push.
    /// The total budget covers every phase, including waiting for the plane.
    /// Active topic readers keep their existing connection.
    pub fn query_catalog(&self, robot: &str, timeout: Duration) -> Result<CatalogReply, String> {
        self.query_catalog_with_path(robot, timeout)
            .map(|(catalog, _, _)| catalog)
    }

    /// Authorized catalog and the selected path that actually carried its reply.
    pub fn query_catalog_with_path(
        &self,
        robot: &str,
        timeout: Duration,
    ) -> Result<
        (
            CatalogReply,
            crate::account_access::RobotPath,
            Option<std::net::SocketAddr>,
        ),
        String,
    > {
        if let Some(control) = &self.shared_control {
            return control.catalog(robot, timeout);
        }
        let catalog = async {
            tokio::time::timeout(timeout, async {
                let mut state = self.inner.lock().await;
                let endpoint = self.query_endpoint(&mut state).await?;
                drop(state);
                let mut connection = self.dial_robot(&endpoint, robot).await?;
                let _close = CloseOnDrop::new(&connection.connection);
                let catalog = self
                    .fetch_catalog(
                        &mut connection.control_send,
                        &mut connection.control_recv,
                        robot,
                    )
                    .await
                    .map_err(|failure| failure.reason)?;
                // Reachability and the persisted direct route must describe the
                // same authenticated path snapshot, even while iroh migrates.
                let paths = connection.connection.paths();
                let (path, direct) = paths.iter().find(|path| path.is_selected()).map_or(
                    (crate::account_access::RobotPath::Unknown, None),
                    |path| {
                        let route = if path.is_ip() {
                            crate::account_access::RobotPath::Direct
                        } else if path.is_relay() {
                            crate::account_access::RobotPath::Relayed
                        } else {
                            crate::account_access::RobotPath::Unknown
                        };
                        let direct = match path.remote_addr() {
                            cerulion_link::TransportAddr::Ip(address) => Some(*address),
                            _ => None,
                        };
                        (route, direct)
                    },
                );
                Ok((catalog, path, direct))
            })
            .await
            .map_err(|_| "robot catalog query exceeded its time budget".to_owned())?
        };
        self.rt
            .block_on(self.until_owner_stops("catalog", robot, None, catalog))
            .unwrap_or_else(|| Err(crate::shared_endpoint::OWNER_STOPPING.to_owned()))
    }

    /// Fetch the schema for a topic after enrollment and the cached epoch push.
    /// A robot without a schema provider returns its structured not-found reply.
    /// The total budget covers every phase; no topic is demanded by this query.
    pub fn query_schema(
        &self,
        robot: &str,
        topic: &str,
        timeout: Duration,
    ) -> Result<SchemaReply, String> {
        if let Some(control) = &self.shared_control {
            return control.schema(robot, topic, timeout);
        }
        let schema = async {
            tokio::time::timeout(timeout, async {
                let mut state = self.inner.lock().await;
                let endpoint = self.query_endpoint(&mut state).await?;
                let mut connection = self.dial_robot(&endpoint, robot).await?;
                let _close = CloseOnDrop::new(&connection.connection);
                let bytes = self
                    .control_round_trip(
                        &mut connection.control_send,
                        &mut connection.control_recv,
                        &WireRequest::Schema {
                            topic: topic.into(),
                        },
                    )
                    .await?;
                match decode_first_reply(&bytes) {
                    Ok(WireResponse::Schema(mut reply)) => {
                        if reply.version != SCHEMA_WIRE_VERSION || reply.requested != topic {
                            return Err("robot returned an incompatible schema reply".into());
                        }
                        if reply.error.is_some() != reply.docs.is_empty() {
                            return Err("robot returned an inconsistent schema result".into());
                        }
                        reply.robot = robot.into();
                        reply.error = reply.error.map(|error| sanitize_peer_text(&error));
                        Ok(reply)
                    }
                    Ok(WireResponse::Error { message, .. }) => Err(sanitize_peer_text(&message)),
                    Err(Some(reason)) => Err(sanitize_peer_text(&reason)),
                    _ => Err("robot returned an unexpected schema reply".into()),
                }
            })
            .await
            .map_err(|_| "robot schema query exceeded its time budget".to_owned())?
        };
        self.rt
            .block_on(self.until_owner_stops("schema", robot, Some(topic), schema))
            .unwrap_or_else(|| Err(crate::shared_endpoint::OWNER_STOPPING.to_owned()))
    }

    async fn query_endpoint(&self, state: &mut IrohState) -> Result<Endpoint, String> {
        if state.account_invalidated {
            return Err("WAN account changed; recreate the account plane before dialing".into());
        }
        if let Some(endpoint) = &state.endpoint {
            return Ok(endpoint.clone());
        }
        let endpoint = self.build_desk_endpoint().await?;
        state.endpoint = Some(endpoint.clone());
        Ok(endpoint)
    }

    /// The number of live WAN robot connections (diagnostics / tests).
    pub fn connection_count(&self) -> usize {
        self.rt
            .block_on(async { self.inner.lock().await.robots.len() })
    }

    /// The number of live per-topic readers across all robots (diagnostics / tests).
    pub fn reader_count(&self) -> usize {
        self.rt.block_on(async {
            self.inner
                .lock()
                .await
                .robots
                .values()
                .map(|r| r.readers.len())
                .sum()
        })
    }

    /// Whether this plane's WAN registry has RESOLVED the desk's logged-in account yet.
    /// A straight delegation to
    /// [`WanRegistry::account_resolved`], i.e. the state of the `OnceLock` that HOLDS
    /// the deferred work (the device-cert read + I1 ed25519 key match).
    ///
    /// It reads the REGISTRY cell deliberately, not a plane-side "we called it" flag: a
    /// flag set inside the plane's own `resolve_dial_account` would stay `false` when the
    /// resolution moved back to boot and `true` when it never happened at all, so it
    /// could not distinguish resolved-at-dial from resolved-at-boot — the exact contract
    /// this observable exists to pin. `false` on a plane whose registry has never been
    /// asked IS the contract: no dial ⇒ no cert read, no ed25519 derivation, no
    /// boot cost.
    pub fn desk_account_resolved(&self) -> bool {
        self.registry.account_resolved()
    }

    /// Resolve (once per process, via the registry's `OnceLock`) the logged-in account
    /// this desk's WAN dials carry, and record this dial's posture.
    ///
    /// This is the PRODUCTION first-use point for [`WanRegistry::account`]. That
    /// resolution was deferred off netd's boot path to "first use", but the only
    /// callers were tests, so "first use" was really "never" and the device-cert
    /// diagnostics inside `resolve_account_from` (notably the WARN for a stale/foreign
    /// cert, or a `CERULION_NETD_DESK_KEY` pointing at a different key than the one that
    /// logged in) were unreachable in production. Those diagnostics matter most at
    /// exactly this moment: a misconfigured cert means the robot refuses this dial at
    /// the catalog gate, and the operator needs the CAUSE named.
    ///
    /// Placed at the TOP of [`Self::dial_robot`], before the DIAL's network I/O, so the
    /// classification lands ABOVE the catalog-gate refusal it explains. (Not before ALL
    /// network I/O: `ensure_async` binds the desk endpoint — UDP sockets, and the relay
    /// handshake unless relays are disabled — before it calls `dial_robot`. An endpoint
    /// bind failure is its own loud, self-explaining error and needs no account
    /// classification above it.) A netd that never dials still pays nothing: the deferral's
    /// whole point is preserved, it is now genuinely "first dial" rather than "never".
    ///
    /// This account is diagnostic state. The injected owner certificate is
    /// presented separately, and only after a machine-readable unpaired refusal.
    /// [`Self::desk_account_resolved`] observes this lazy resolution.
    fn resolve_dial_account(&self, robot: &str) {
        let account = self.registry.account();
        // The classifying info/warn lines fire once per process inside the registry;
        // this per-dial line says which posture THIS dial ran under.
        tracing::debug!(
            robot = %robot,
            account_present = account.is_some(),
            "cerulion-netd: WAN dial account posture resolved"
        );
    }

    /// Wrap an await in the dial/control timeout budget — the single seam that makes
    /// EVERY step of the demand/dial path bounded. `phase` names the step
    /// in the loud timeout error.
    async fn bounded<F: Future>(&self, phase: &str, fut: F) -> Result<F::Output, String> {
        tokio::time::timeout(self.dial_timeout, fut)
            .await
            .map_err(|_| {
                format!(
                    "iroh {phase} timed out after {}ms (an admit-then-stall / unreachable peer)",
                    self.dial_timeout.as_millis()
                )
            })
    }

    /// Build the desk iroh endpoint (wire ALPN only, the registry's desk seed +
    /// relay). Bounded.
    async fn build_desk_endpoint(&self) -> Result<Endpoint, String> {
        self.bounded(
            "endpoint bind",
            build_endpoint(
                EndpointConfig::new(self.registry.desk_seed())
                    .with_alpns(vec![alpn::WIRE.to_vec()])
                    .with_relay(self.registry.relay().clone()),
            ),
        )
        .await?
        .map_err(|e| format!("desk iroh endpoint bind failed: {e}"))
    }

    /// Dial a WAN robot, open its control stream, and gate on the catalog fetch (which
    /// surfaces an unpaired/unclaimed REFUSAL). Every await is bounded. Returns a fresh
    /// [`RobotConn`] with no readers.
    async fn dial_robot(&self, endpoint: &Endpoint, robot: &str) -> Result<RobotConn, String> {
        let wan = self.registry.get(robot)?.ok_or_else(|| {
            format!(
                "robot '{robot}' has no WAN endpoint configured (not in the WAN registry) — \
                 cannot dial it over iroh"
            )
        })?;
        // The production FIRST-USE point for the desk account, placed
        // before this dial's network I/O, so a device-cert misconfiguration is
        // classified ABOVE the catalog-gate refusal it causes. See
        // `resolve_dial_account`.
        self.resolve_dial_account(robot);
        let peer: EndpointAddr = if wan.direct_addrs.is_empty() {
            EndpointAddr::new(wan.eid)
        } else {
            direct_addr(wan.eid, wan.direct_addrs.iter().copied())
        };
        let mut connection = match self.dial_wire_once(endpoint, peer.clone(), robot).await {
            Ok(connection) => connection,
            Err(failure) => {
                if !failure.unpaired {
                    return Err(failure.reason);
                }
                let Some(proof) = self.registry.owner_certificate()? else {
                    return Err(failure.reason);
                };
                self.present_owner_certificate(endpoint, peer.clone(), proof)
                    .await?;
                // One fresh catalog attempt only. A second refusal is terminal,
                // including a second unpaired marker or a newly revoked device.
                self.dial_wire_once(endpoint, peer, robot)
                    .await
                    .map_err(|failure| failure.reason)?
            }
        };
        let close = CloseOnDrop::new(&connection.connection);
        // Now that we are ADMITTED, deliver the robot's latest revocation
        // epoch. Ordered AFTER the catalog gate so an unpaired/unclaimed refusal keeps
        // its own precise message; ordered BEFORE the connection is handed out so the
        // robot's ACL is current for everything that follows.
        //
        // Epoch-POLICY failures (no cache, corrupt cache, robot refusal, an older robot
        // that does not know the verb) are logged and IGNORED — "never block the
        // connection on epoch freshness". Only a control-stream TRANSPORT failure
        // propagates, because it leaves the framing desynced and every later demand on
        // this connection would fail anyway (see `push_epoch`'s docs).
        if let Err(error) = self
            .push_epoch(
                &mut connection.control_send,
                &mut connection.control_recv,
                robot,
            )
            .await
        {
            connection
                .connection
                .close(0u32.into(), b"epoch exchange failed");
            return Err(error);
        }
        tracing::info!(
            robot = %robot,
            "cerulion-netd: iroh WAN connection established (admitted)"
        );
        close.disarm();
        Ok(connection)
    }

    async fn dial_wire_once(
        &self,
        endpoint: &Endpoint,
        peer: EndpointAddr,
        robot: &str,
    ) -> Result<RobotConn, CatalogFailure> {
        let connection = self
            .bounded("dial", dial(endpoint, peer, alpn::WIRE))
            .await?
            .map_err(|e| {
                format!(
                    "dial robot '{robot}' over iroh: {}",
                    sanitize_peer_text(&e.to_string())
                )
            })?;
        let close = CloseOnDrop::new(&connection);
        let opened = self
            .bounded("open control stream", open_frame_stream(&connection))
            .await
            .and_then(|result| {
                result.map_err(|e| {
                    format!(
                        "open control stream: {}",
                        sanitize_peer_text(&e.to_string())
                    )
                })
            });
        let (mut control_send, mut control_recv) = match opened {
            Ok(streams) => streams,
            Err(error) => {
                connection.close(0u32.into(), b"control stream failed");
                return Err(error.into());
            }
        };
        if let Err(failure) = self
            .fetch_catalog(&mut control_send, &mut control_recv, robot)
            .await
        {
            connection.close(0u32.into(), b"catalog admission failed");
            return Err(failure);
        }
        close.disarm();
        Ok(RobotConn {
            connection,
            control_send,
            control_recv,
            readers: HashMap::new(),
            control_poisoned: false,
        })
    }

    async fn present_owner_certificate(
        &self,
        endpoint: &Endpoint,
        peer: EndpointAddr,
        proof: Arc<cerulion_pairing::verify::OwnerCertificatePresentationWire>,
    ) -> Result<(), String> {
        let connection = self
            .bounded("owner certificate dial", dial(endpoint, peer, alpn::OPS))
            .await?
            .map_err(|e| {
                format!(
                    "owner certificate dial: {}",
                    sanitize_peer_text(&e.to_string())
                )
            })?;
        let _close = CloseOnDrop::new(&connection);
        let opened = self
            .bounded("owner certificate stream", open_frame_stream(&connection))
            .await
            .and_then(|result| {
                result.map_err(|e| {
                    format!(
                        "owner certificate stream: {}",
                        sanitize_peer_text(&e.to_string())
                    )
                })
            });
        let (send, recv) = match opened {
            Ok(streams) => streams,
            Err(error) => {
                connection.close(0u32.into(), b"owner certificate stream failed");
                return Err(error);
            }
        };
        let mut stream = QuicOpsStream::new(send, recv);
        let mut exchange = tokio::task::spawn_blocking(move || {
            cerulion_wireclient::owner_pair::present_owner_certificate(&mut stream, &proof)
        });
        let result = tokio::time::timeout(self.dial_timeout, &mut exchange).await;
        // Closing the connection also wakes the synchronous adapter on timeout.
        // Never return a partially consumed ops stream to the wire connection.
        connection.close(0u32.into(), b"owner certificate exchange finished");
        match result {
            Ok(joined) => joined
                .map_err(|e| format!("owner certificate task: {e}"))?
                .map_err(|e| e.to_string()),
            Err(_) => {
                let _ = exchange.await;
                Err(format!(
                    "owner certificate exchange timed out after {:?}",
                    self.dial_timeout
                ))
            }
        }
    }

    /// One control round-trip on a raw stream pair (write a request, read its reply) —
    /// BOTH awaits bounded. Used at dial time (before a [`RobotConn`] exists).
    async fn control_round_trip(
        &self,
        send: &mut SendStream,
        recv: &mut RecvStream,
        request: &WireRequest,
    ) -> Result<Vec<u8>, String> {
        let bytes =
            serde_json::to_vec(request).map_err(|e| format!("encode control request: {e}"))?;
        self.control_round_trip_encoded(send, recv, &bytes).await
    }

    /// The same round-trip over a PRE-ENCODED request frame — the seam the
    /// epoch push uses, because the shared substrate encodes the frame itself in order
    /// to size-check it against the peer's frame cap BEFORE anything is written.
    async fn control_round_trip_encoded(
        &self,
        send: &mut SendStream,
        recv: &mut RecvStream,
        frame: &[u8],
    ) -> Result<Vec<u8>, String> {
        self.bounded("control write", write_frame(send, frame))
            .await?
            .map_err(|e| format!("control write: {}", sanitize_peer_text(&e.to_string())))?;
        self.bounded("control read", read_frame(recv, DEFAULT_MAX_FRAME_LEN))
            .await?
            .map_err(|e| format!("control read: {}", sanitize_peer_text(&e.to_string())))
    }

    /// A control round-trip on a [`RobotConn`] — POISONS the connection on any
    /// error/timeout (the cancel-unsafe framing is desynced, so the connection is
    /// fatal for future demands and must be re-dialed).
    async fn robot_round_trip(
        &self,
        rc: &mut RobotConn,
        request: &WireRequest,
    ) -> Result<Vec<u8>, String> {
        let res = self
            .control_round_trip(&mut rc.control_send, &mut rc.control_recv, request)
            .await;
        if res.is_err() {
            rc.control_poisoned = true;
        }
        res
    }

    /// Fetch the catalog — the admission gate. A refusal (`AcceptDecision`) becomes a
    /// loud reason. Metadata queries fetch again after pushing the cached epoch.
    async fn fetch_catalog(
        &self,
        send: &mut SendStream,
        recv: &mut RecvStream,
        robot: &str,
    ) -> Result<CatalogReply, CatalogFailure> {
        let bytes = self
            .control_round_trip(send, recv, &WireRequest::Catalog)
            .await?;
        match decode_first_reply(&bytes) {
            Ok(WireResponse::Catalog(mut reply)) => {
                if reply.version != CATALOG_WIRE_VERSION {
                    return Err("robot returned an incompatible catalog version"
                        .to_owned()
                        .into());
                }
                if let Some(error) = reply.error {
                    return Err(sanitize_peer_text(&error).into());
                }
                reply.robot = robot.into();
                Ok(reply)
            }
            Ok(WireResponse::Error { message, .. }) => Err(sanitize_peer_text(&message).into()),
            Ok(other) => Err(format!(
                "robot '{robot}' answered the catalog request with an unexpected reply: {}",
                sanitize_peer_text(&format!("{other:?}"))
            )
            .into()),
            Err(Some(reason)) => Err(CatalogFailure {
                unpaired: is_unpaired_refusal(&bytes),
                reason: format!(
                    "robot '{robot}' refused the wire plane: {}",
                    sanitize_peer_text(&reason)
                ),
            }),
            Err(None) => Err(format!(
                "robot '{robot}' reply decoded as neither a wire response nor an accept decision \
                 (an incompatible robot or a corrupt stream)"
            )
            .into()),
        }
    }

    /// PUSH this desk's cached revocation epoch to `robot` — the mechanism by
    /// which an owner's revocation reaches the robot at all (by design:
    /// desk-push on connect).
    ///
    /// Two failure classes, deliberately treated differently:
    ///
    /// - **Epoch-POLICY failures never block the connection** (issue point 3): no
    ///   cache, a corrupt cache, an older robot that answers `Error` for the unknown
    ///   verb, or a robot that REJECTS the epoch. Each is LOGGED at a level matching
    ///   how much an operator should care, RECORDED in [`Self::last_push_outcome`], and
    ///   the dial proceeds — a desk that cannot deliver a revocation must still reach
    ///   its robot (never-bricks-offline). The one thing these must never be is SILENT.
    /// - **A control round-trip TRANSPORT failure is fatal to the dial** (`Err`). The
    ///   framing is cancel-unsafe, so a timeout/desync mid-push leaves the control
    ///   stream unusable; handing that connection out would surface later as a
    ///   mysterious demand failure. Failing here is symmetric with `fetch_catalog`
    ///   (which fails the dial on the same class) and the caller re-dials cleanly. It is
    ///   not a NEW failure class — a peer that stalls mid-catalog already fails the dial.
    ///
    /// The push deliberately rides the SHARED control stream rather than a dedicated
    /// one: the robot's `serve_wire_connection` accepts EXACTLY ONE bidi stream, so a
    /// second stream would never be answered and every push would silently time out.
    /// (Giving the epoch its own stream — which would demote a stall to a mere policy
    /// failure — requires a robot-side accept loop, so it is not a
    /// desk-side choice.)
    ///
    /// Back-compat is safe: a robot that predates this verb fails to deserialize the
    /// request and answers `WireResponse::Error` carrying the shared
    /// `UNDECODABLE_REQUEST_NEEDLE` — classified as
    /// [`EpochPushOutcome::NoSink`] ("upgrade the robot"), a POLICY failure, not a
    /// framing break. Pinned by `cerulion_connectd/tests/protocol_parity_test.rs`.
    ///
    /// Every decision here (what to send, the size guard, what the answer meant) is the
    /// SHARED [`cerulion_wireclient::epoch`] substrate — the exact code the
    /// `cerulion connect` verb runs on its own dial, so the two desk paths can never
    /// diverge in what a revocation push does or reports.
    async fn push_epoch(
        &self,
        send: &mut SendStream,
        recv: &mut RecvStream,
        robot: &str,
    ) -> Result<(), String> {
        let result = self.push_epoch_inner(send, recv, robot).await;
        // Record the outcome for BOTH classes — including the fatal transport one, so
        // `last_push_outcome` can never read stale-successful after a failed push
        // (Principle #3: the observable must reflect the LAST attempt).
        let outcome = match &result {
            Ok(o) => *o,
            Err(_) => EpochPushOutcome::TransportFailed,
        };
        self.epoch_pushes
            .lock()
            .await
            .insert(robot.to_string(), outcome);
        result.map(|_| ())
    }

    /// The push body — returns the classified outcome its caller records, or `Err` only
    /// for the one fatal class (a control round-trip transport failure).
    async fn push_epoch_inner(
        &self,
        send: &mut SendStream,
        recv: &mut RecvStream,
        robot: &str,
    ) -> Result<EpochPushOutcome, String> {
        let cache_path = self.registry.epoch_cache_path(robot);
        // netd re-dials, so the "no cached epoch" line is deduped to once per
        // (robot, process). The gate is consulted ONLY on the missing branch, so a
        // cache that DISAPPEARS after a healthy dial still gets its line.
        let frame = match prepare_epoch_push(robot, cache_path.as_deref(), &|| {
            self.note_missing_cache(robot)
        }) {
            EpochPushPlan::Skip(outcome) => return Ok(outcome),
            EpochPushPlan::Send { frame } => frame,
        };
        // A transport/framing failure here leaves the control stream desynced — fatal
        // to the dial (see the fn docs), never a connection we hand out.
        let bytes = match self.control_round_trip_encoded(send, recv, &frame).await {
            Ok(b) => b,
            Err(e) => {
                note_transport_failure(robot, &e);
                return Err(format!("revocation-epoch push to robot '{robot}': {e}"));
            }
        };
        Ok(classify_epoch_reply(robot, &bytes))
    }

    /// Record that `robot` had no cached epoch; `true` the FIRST time per process so the
    /// caller logs once instead of on every reconnect.
    ///
    /// SYNCHRONOUS (a `std::sync::Mutex` over a tiny, uncontended set with no `.await`
    /// inside) so it can be handed to the shared substrate as a plain `Fn() -> bool`
    /// gate that is consulted ONLY when there is genuinely no cached artifact.
    fn note_missing_cache(&self, robot: &str) -> bool {
        match self.missing_cache_noted.lock() {
            Ok(mut set) => set.insert(robot.to_string()),
            Err(poisoned) => {
                // A poisoned lock must never SUPPRESS a delivery-visibility line, and
                // must never be swallowed either: recover the set (the data is a plain
                // string set — a panic mid-insert cannot leave it inconsistent) and say
                // so, since a poisoned mutex means some other thread panicked.
                tracing::warn!(
                    robot = %robot,
                    "cerulion-netd: the revocation-epoch missing-cache dedup lock was POISONED \
                     (a thread panicked while holding it) — recovering it and continuing; the \
                     no-cached-epoch line may repeat"
                );
                poisoned.into_inner().insert(robot.to_string())
            }
        }
    }

    /// Principle #3: the last recorded epoch-push outcome for `robot`, so
    /// "did this desk actually deliver the revocation?" is answerable as STATE, not only
    /// by grepping logs. `None` until a dial has run.
    pub fn last_push_outcome(&self, robot: &str) -> Option<EpochPushOutcome> {
        self.rt
            .block_on(async { self.epoch_push_outcome_async(robot).await })
    }

    /// Demand ONE topic on an existing connection: send `Demand`, await
    /// `DemandAccepted`, accept + correlate the uni data stream, create the desk-local
    /// injector SYNCHRONOUSLY (LAN parity — the mirror's readiness), register C0
    /// provenance, then spawn the supervising re-inject reader. Called ONCE per live
    /// mirror (the refcount plane guarantees single-ensure).
    async fn demand_topic(
        &self,
        robot_conn: &mut RobotConn,
        key: &TopicKey,
        schema_hash: u64,
    ) -> Result<(), String> {
        // 1. Demand (control round-trip — poisons the conn on a control error).
        let bytes = self
            .robot_round_trip(
                robot_conn,
                &WireRequest::Demand {
                    graph_ingress: !key.observer,
                    topic: key.topic.clone(),
                },
            )
            .await?;
        let resp: WireResponse = serde_json::from_slice(&bytes).map_err(|e| {
            format!(
                "decode demand reply: {}",
                sanitize_peer_text(&e.to_string())
            )
        })?;
        match resp {
            WireResponse::DemandAccepted { topic } if topic == key.topic => {}
            WireResponse::Error { message, .. } => {
                return Err(format!(
                    "robot rejected the demand for '{}': {}",
                    key.topic,
                    sanitize_peer_text(&message)
                ))
            }
            other => {
                return Err(format!(
                    "expected DemandAccepted for '{}', got {}",
                    key.topic,
                    sanitize_peer_text(&format!("{other:?}"))
                ))
            }
        }

        // 2. Accept the robot's uni data stream (opened BEFORE the DemandAccepted, so
        //    it is already in flight) + read/verify its preamble. Both bounded.
        let mut ustream = self
            .bounded(
                "uni-stream accept",
                accept_uni_frame_stream(&robot_conn.connection),
            )
            .await?
            .map_err(|e| {
                format!(
                    "accept uni stream for '{}': {}",
                    key.topic,
                    sanitize_peer_text(&e.to_string())
                )
            })?;
        let preamble_bytes = self
            .bounded(
                "uni-stream preamble",
                read_frame(&mut ustream, DEFAULT_MAX_FRAME_LEN),
            )
            .await?
            .map_err(|e| {
                format!(
                    "read preamble for '{}': {}",
                    key.topic,
                    sanitize_peer_text(&e.to_string())
                )
            })?;
        let preamble: StreamPreamble = serde_json::from_slice(&preamble_bytes).map_err(|e| {
            format!(
                "decode uni-stream preamble for '{}': {}",
                key.topic,
                sanitize_peer_text(&e.to_string())
            )
        })?;
        // Refuse a stream whose preamble names a DIFFERENT topic than we demanded.
        if preamble.topic != key.topic {
            return Err(format!(
                "robot opened a uni stream for '{}' but we demanded '{}' — refusing to mirror it",
                sanitize_peer_text(&preamble.topic),
                key.topic
            ));
        }

        // 3. Create the desk-local ingress injector SYNCHRONOUSLY (LAN parity): a
        //    slot-taken failure (a local producer / a second mirror owns the
        //    single-writer slot) fails the demand HERE with NO mirror state left — so
        //    the daemon never commits refcount+presence on a phantom mirror.
        //    The injector's existence IS the mirror's readiness.
        let injector = match self.manager.create_remote_ingress_injector(
            &key.local_topic(),
            schema_hash,
            MIRROR_MAX_SLICE_LEN,
        ) {
            Ok(inj) => inj,
            Err(e) => {
                // The robot already opened a tap for this topic (we sent Demand + got
                // DemandAccepted + accepted its uni stream). Cancel it so the robot
                // tears the tap down — CRITICAL when this connection has OTHER live
                // readers and so is NOT dropped by `ensure_async`'s readerless guard,
                // else the robot keeps forwarding a stream nobody will read. Best-effort
                // — the injector error is what we propagate.
                if let Err(ue) = self.undemand_topic(robot_conn, &key.topic).await {
                    tracing::warn!(
                        robot = %key.robot, topic = %key.topic, error = %ue,
                        "cerulion-netd: could not undemand after a failed injector create — the \
                         robot may keep the tap until the connection closes"
                    );
                }
                return Err(format!(
                    "desk ingress publisher for '{}' could not be created: {e} (is the topic \
                     already produced locally, or already mirrored?)",
                    key.topic
                ));
            }
        };

        // 4. Register C0 provenance at the re-injection point (best-effort — a failure
        //    only loses origin attribution; the required marker keeps it REMOTE).
        if let Err(e) = self
            .manager
            .register_mirror_provenance(&key.local_topic(), &key.robot)
        {
            tracing::warn!(
                robot = %key.robot, topic = %key.topic, error = %e,
                "cerulion-netd: could not register iroh mirror provenance — the mirror still \
                 streams, but `topic list` keeps it REMOTE with origin unavailable"
            );
        }

        // 5. Spawn the supervising re-inject reader (owns the uni stream + injector).
        //    On an intentional release the task is aborted (the death handler is
        //    cancelled before it runs); on a natural exit it fires the death handler.
        let handle = self.rt.spawn(run_reinject_reader(
            ustream,
            injector,
            Arc::downgrade(&self.inner),
            self.manager.clone(),
            key.robot.clone(),
            key.topic.clone(),
            key.observer,
        ));
        robot_conn.readers.insert(key.topic.clone(), handle);
        tracing::info!(
            robot = %key.robot,
            topic = %key.topic,
            "cerulion-netd: iroh WAN mirror registered (first demand) — re-injecting into desk SHM"
        );
        Ok(())
    }

    /// Best-effort `Undemand` on the robot's tap (bounded; poisons the conn on error).
    async fn undemand_topic(&self, robot_conn: &mut RobotConn, topic: &str) -> Result<(), String> {
        let bytes = self
            .robot_round_trip(
                robot_conn,
                &WireRequest::Undemand {
                    topic: topic.to_string(),
                },
            )
            .await?;
        let resp: WireResponse = serde_json::from_slice(&bytes).map_err(|e| {
            format!(
                "decode undemand reply: {}",
                sanitize_peer_text(&e.to_string())
            )
        })?;
        match resp {
            WireResponse::Undemanded { .. } => Ok(()),
            WireResponse::Error { message, .. } => Err(sanitize_peer_text(&message)),
            other => Err(format!(
                "expected Undemanded for '{topic}', got {}",
                sanitize_peer_text(&format!("{other:?}"))
            )),
        }
    }

    /// The async body of `ensure_mirror`: lazily bind the endpoint, get-or-dial the
    /// robot connection (dropping a POISONED cached one first), then demand the topic.
    /// On failure, drop a now-readerless / poisoned connection so the next demand
    /// re-dials — no orphaned/poisoned connection wedges the robot.
    async fn ensure_async(&self, key: &TopicKey, schema_hash: u64) -> Result<(), String> {
        // The WAN demand-authorization pre-flight gate — consulted BEFORE
        // binding the endpoint / dialing, so an unauthorized WAN demand never opens a
        // connection. COMPOSES WITH (never replaces) the robot's own PairingAuthorizer
        // accept at the wire ALPN. The subject carries netd's OWN desk key (the
        // DEMANDER — netd is the party asking the robot for the topic), NOT the dial
        // target's pinned EndpointId, so a desk-side authorizer would resolve the RIGHT
        // (client) identity. This gate STAYS deny-nothing (`AllowAllAuthorizer`): the
        // robot is the authoritative per-demand enforcement point (the robot installs the
        // `is_allowed` predicate on the ROBOT serving plane). A robot ABSENT from the WAN
        // registry falls through to `dial_robot`'s "not configured" error unchanged (it
        // never dials anyway), so the gate is scoped to registered robots.
        //
        // Once the owning outbound server stops, only the waits that change nothing
        // yet are abandoned: the lock, the endpoint bind, the dial and the demand. A
        // retirement always runs to its end, also one that starts after the stop, so
        // a removed connection never leaves its readers' provenance behind.
        let stopping = || crate::shared_endpoint::OWNER_STOPPING.to_owned();
        let Some(mut st) = self
            .until_owner_stops("demand", &key.robot, Some(&key.topic), self.inner.lock())
            .await
        else {
            return Err(stopping());
        };
        if st.account_invalidated {
            return Err("WAN account changed; recreate the account plane before dialing".into());
        }
        if self.registry.is_wan_robot(&key.robot)? {
            let subject = DemandSubject::Wan {
                demander_key: self.desk_key,
            };
            if let DemandDecision::Deny { reason } =
                self.authorizer.authorize_demand(&subject, &key.topic)
            {
                tracing::warn!(
                    robot = %key.robot,
                    topic = %key.topic,
                    plane = "iroh-wan",
                    reason = %reason,
                    "WAN demand REFUSED by the demand-authorization gate — this \
                     desk is not authorized for the robot (account/pairing grant); \
                     not dialing"
                );
                return Err(format!(
                    "WAN demand for '{}' on robot '{}' refused by the demand-authorization \
                     gate: {reason}",
                    key.topic, key.robot
                ));
            }
        }

        // Drop a cached POISONED connection before reuse (a prior control error
        // desynced its framing — re-dial a fresh one).
        if st
            .robots
            .get(&(key.robot.clone(), key.observer))
            .is_some_and(|rc| rc.control_poisoned)
        {
            tracing::warn!(
                robot = %key.robot,
                "cerulion-netd: dropping a poisoned iroh connection before re-dial"
            );
            self.retire_robot_connection(&mut st, &key.robot, Some(key.observer))
                .await?;
        }

        // Endpoint is Clone (Arc-backed); clone it out so the borrow of `st.endpoint`
        // does not conflict with the later `st.robots` mutation.
        let endpoint = match &st.endpoint {
            Some(e) => e.clone(),
            None => {
                let e = self
                    .until_owner_stops(
                        "demand",
                        &key.robot,
                        Some(&key.topic),
                        self.build_desk_endpoint(),
                    )
                    .await
                    .unwrap_or_else(|| Err(stopping()))?;
                st.endpoint = Some(e.clone());
                e
            }
        };
        if let std::collections::hash_map::Entry::Vacant(entry) =
            st.robots.entry((key.robot.clone(), key.observer))
        {
            let robot_conn = self
                .until_owner_stops(
                    "demand",
                    &key.robot,
                    Some(&key.topic),
                    self.dial_robot(&endpoint, &key.robot),
                )
                .await
                .unwrap_or_else(|| Err(stopping()))?;
            entry.insert(robot_conn);
        }

        let result = {
            let robot_conn = st
                .robots
                .get_mut(&(key.robot.clone(), key.observer))
                .expect("robot connection just inserted / already present");
            let mut guard = DemandGuard {
                connection: robot_conn,
                completed: false,
            };
            // An abandoned demand leaves the guard incomplete: it poisons and closes
            // the connection, which the failure arm below then retires in full.
            let demanded = self
                .until_owner_stops(
                    "demand",
                    &key.robot,
                    Some(&key.topic),
                    self.demand_topic(guard.connection, key, schema_hash),
                )
                .await;
            match demanded {
                Some(result) => {
                    guard.completed = true;
                    result
                }
                None => Err(stopping()),
            }
        };
        if result.is_err() {
            // A failed demand must leave NO orphaned connection: drop it when it is
            // poisoned (control desync) OR now-readerless (nothing to keep alive), so
            // the next demand re-dials cleanly rather than reusing a broken conn.
            if let Some(rc) = st.robots.get(&(key.robot.clone(), key.observer)) {
                if rc.control_poisoned || rc.readers.is_empty() {
                    self.retire_robot_connection(&mut st, &key.robot, Some(key.observer))
                        .await?;
                }
            }
        } else {
            // SURFACE the robot's revocation-epoch state on the DEMAND path
            // (Principle #3 — the recorded outcome exists so an operator learns a
            // revocation did not land). Not redundant with the dial's own logging: a
            // demand that reuses an EXISTING connection performs no push, so this is
            // the only place the current carriage state is reported at demand time.
            // (Lock order is always inner → epoch_pushes, the same order `dial_robot`
            // takes, so this can never deadlock.)
            //
            // THREE levels, not two: netd is a long-lived daemon and this
            // line fires on EVERY demand, so a desk that holds NOTHING for the robot
            // (never synced, or a guest desk — the account service's access endpoint is
            // owner-only) must not warn. It has no revocation it failed to carry, and
            // warning per demand forever is a false alarm that trains an operator to
            // ignore the real one. `warn` is reserved for a revocation this desk was (or
            // may have been) holding that did NOT reach the robot.
            if let Some(outcome) = self.epoch_push_outcome_async(&key.robot).await {
                match outcome.severity() {
                    EpochPushSeverity::Current => tracing::info!(
                        robot = %key.robot, topic = %key.topic, outcome = %outcome,
                        "cerulion-netd: revocation epoch"
                    ),
                    EpochPushSeverity::NothingToCarry => tracing::debug!(
                        robot = %key.robot, topic = %key.topic, outcome = %outcome,
                        "cerulion-netd: revocation epoch — nothing to carry"
                    ),
                    EpochPushSeverity::NotCarried => tracing::warn!(
                        robot = %key.robot, topic = %key.topic, outcome = %outcome,
                        "cerulion-netd: mirroring a robot whose revocation epoch is NOT \
                         confirmed current"
                    ),
                }
            }
        }
        result
    }

    /// `work`, abandoned the moment the owning outbound server stops: `None`
    /// then, logged at info. Dropping `work` drops its dial or closes the
    /// connection it holds (`CloseOnDrop`, `DemandGuard`) at once instead of
    /// after its timeout, so a peer that died without closing cannot hold the
    /// shutdown. A plane with no owner runs `work` to its end. Never wrap a
    /// retirement in it: a retirement dropped between removing a connection and
    /// unregistering its readers' provenance leaves that provenance behind.
    async fn until_owner_stops<T>(
        &self,
        operation: &'static str,
        robot: &str,
        topic: Option<&str>,
        work: impl Future<Output = T>,
    ) -> Option<T> {
        let Some(mut stop) = self.owner_stop.clone() else {
            return Some(work.await);
        };
        tokio::select! {
            biased;
            // A dropped sender also ends the wait: the server is gone.
            _ = stop.wait_for(|stopping| *stopping) => {
                tracing::info!(
                    robot = %robot,
                    topic = topic.unwrap_or_default(),
                    operation,
                    "cerulion-netd: outbound call cancelled by shutdown"
                );
                None
            }
            result = work => Some(result),
        }
    }

    /// [`Self::undemand_topic`], held to [`RELEASE_STOP_ALLOWANCE`] once the
    /// owning outbound server stops: an undemand that can still finish gets that
    /// long, and `None` means it was dropped mid round trip. A plane with no
    /// owner waits for the undemand's own bound.
    async fn undemand_until_owner_stops(
        &self,
        robot_conn: &mut RobotConn,
        topic: &str,
    ) -> Option<Result<(), String>> {
        let Some(mut stop) = self.owner_stop.clone() else {
            return Some(self.undemand_topic(robot_conn, topic).await);
        };
        let undemand = self.undemand_topic(robot_conn, topic);
        tokio::pin!(undemand);
        tokio::select! {
            biased;
            result = &mut undemand => return Some(result),
            // A dropped sender also starts the allowance: the server is gone.
            _ = stop.wait_for(|stopping| *stopping) => {}
        }
        tokio::time::timeout(RELEASE_STOP_ALLOWANCE, undemand)
            .await
            .ok()
    }

    /// Check a pinned demand without waiting behind another WAN operation.
    /// A busy state is an error, never evidence that its reader is absent.
    pub fn has_reader(&self, key: &TopicKey) -> Result<bool, String> {
        if let Some(control) = &self.shared_control {
            return control.has_reader(key);
        }
        let state = self
            .inner
            .try_lock()
            .map_err(|_| "WAN reader state is busy; retry the demand".to_string())?;
        if state.account_invalidated {
            return Err("WAN account changed; recreate the account plane before dialing".into());
        }
        Ok(state
            .robots
            .get(&(key.robot.clone(), key.observer))
            .is_some_and(|connection| {
                !connection.control_poisoned
                    && connection.connection.close_reason().is_none()
                    && connection
                        .readers
                        .get(&key.topic)
                        .is_some_and(|reader| !reader.is_finished())
            }))
    }

    /// Retire one robot's current readers while preserving account membership.
    ///
    /// The caller must retire every pinned daemon assignment for this robot,
    /// including readers that already died. Other robots and the shared endpoint
    /// remain live. On cleanup failure, invalidate the whole account plane before
    /// creating a replacement; partial teardown cannot be rolled back.
    pub fn retire_robot(&self, robot: &str) -> Result<(), String> {
        if let Some(control) = &self.shared_control {
            return control.retire(robot);
        }
        if robot.is_empty() || robot.trim() != robot {
            return Err("WAN retirement requires a nonempty canonical identifier".into());
        }
        self.rt.block_on(async {
            let mut state = self.inner.lock().await;
            self.retire_robot_connection(&mut state, robot, None).await
        })
    }

    /// Keep exclusive state ownership through connection and reader cleanup.
    /// Dropping JoinHandles detaches them: a late death callback could otherwise
    /// remove the replacement connection's reader for the same robot and topic.
    async fn retire_robot_connection(
        &self,
        state: &mut IrohState,
        robot: &str,
        only_observer: Option<bool>,
    ) -> Result<(), String> {
        let mut cleanup_error = None;
        for observer in [false, true] {
            if only_observer.is_some_and(|mode| mode != observer) {
                continue;
            }
            if let Some(connection) = state.robots.remove(&(robot.into(), observer)) {
                connection
                    .connection
                    .close(0u32.into(), b"robot connection retired");
                let mut readers: Vec<_> = connection.readers.into_iter().collect();
                readers.sort_by(|a, b| a.0.cmp(&b.0));
                for (topic, reader) in readers {
                    reader.abort();
                    let _ = reader.await;
                    let key = if observer {
                        TopicKey::observed(robot, &topic)
                    } else {
                        TopicKey::new(robot, &topic)
                    };
                    if let Err(error) = self
                        .manager
                        .unregister_mirror_provenance(&key.local_topic())
                    {
                        cleanup_error.get_or_insert_with(|| {
                            format!("could not remove retired WAN mirror provenance: {error}")
                        });
                    }
                }
            }
        }
        // A metadata-only query can leave diagnostics without a cached connection.
        self.epoch_pushes.lock().await.remove(robot);
        match self.missing_cache_noted.lock() {
            Ok(mut noted) => {
                noted.remove(robot);
            }
            Err(_) => {
                cleanup_error
                    .get_or_insert_with(|| "could not clear retired WAN epoch diagnostics".into());
            }
        }
        if let Some(error) = cleanup_error {
            state.account_invalidated = true;
            return Err(error);
        }
        Ok(())
    }

    /// The async read behind [`Self::last_push_outcome`] — usable from INSIDE the
    /// plane's runtime (the public accessor `block_on`s, which would panic here).
    async fn epoch_push_outcome_async(&self, robot: &str) -> Option<EpochPushOutcome> {
        self.epoch_pushes.lock().await.get(robot).copied()
    }

    /// The async body of `release_mirror`: abort the topic's reader (releasing its SHM
    /// slot), `Undemand` it on the robot, and drop the whole connection when the robot
    /// has no more demanded topics. Best-effort C0 provenance cleanup. Returns
    /// [`MirrorRelease::Retired`] when removed or already absent. A missing reader
    /// owns no local mirror; a shared release still refuses uncertain cleanup.
    async fn release_async(&self, key: &TopicKey) -> MirrorRelease {
        let mut st = self.inner.lock().await;
        if !st.robots.contains_key(&(key.robot.clone(), key.observer)) {
            drop(st);
            tracing::debug!(
                robot = %key.robot,
                topic = %key.topic,
                "iroh reader already retired: no live robot connection"
            );
            return MirrorRelease::Retired;
        }

        if !st
            .robots
            .get(&(key.robot.clone(), key.observer))
            .is_some_and(|connection| connection.readers.contains_key(&key.topic))
        {
            tracing::debug!(robot = %key.robot, topic = %key.topic, "iroh reader already retired: topic absent on live connection");
            return MirrorRelease::Retired;
        }

        // 1. Remove the reader from the map FIRST (so the reader task's death handler,
        //    if it races a natural exit, no-ops), then abort + await it so its injector
        //    Drop RUNS before we return (the SHM mirror slot is genuinely freed).
        let handle = st
            .robots
            .get_mut(&(key.robot.clone(), key.observer))
            .and_then(|rc| rc.readers.remove(&key.topic));
        if let Some(h) = handle {
            h.abort();
            let _ = h.await; // Err(Cancelled) once the task's injector has dropped.
        }

        // 2. Best-effort `Undemand` (the robot drops its tap) + close the connection
        //    when this robot has no more demanded topics.
        let robot_conn = st
            .robots
            .get_mut(&(key.robot.clone(), key.observer))
            .expect("connection present (checked above)");
        match self
            .undemand_until_owner_stops(robot_conn, &key.topic)
            .await
        {
            Some(Ok(())) => {}
            Some(Err(e)) => tracing::warn!(
                robot = %key.robot, topic = %key.topic, error = %e,
                "cerulion-netd: iroh undemand failed (the robot may drop its tap on connection \
                 close) — continuing teardown"
            ),
            None => {
                // The abandoned round trip leaves the control framing desynced.
                robot_conn.control_poisoned = true;
                tracing::info!(
                    robot = %key.robot,
                    topic = %key.topic,
                    allowance_ms = RELEASE_STOP_ALLOWANCE.as_millis() as u64,
                    "cerulion-netd: outbound undemand abandoned by shutdown; \
                     the robot drops its tap when the connection closes"
                );
            }
        }
        if robot_conn.readers.is_empty() {
            let _ = robot_conn.control_send.finish();
            st.robots.remove(&(key.robot.clone(), key.observer));
            tracing::info!(
                robot = %key.robot,
                "cerulion-netd: iroh WAN connection closed (no more demanded topics)"
            );
        }
        // 3. Best-effort C0 provenance cleanup so `topic list` stops folding the
        //    torn-down mirror into REMOTE. Keep ownership until cleanup finishes:
        //    a replacement may register the same topic after this guard drops.
        finish_retirement(st, || {
            if let Err(e) = self
                .manager
                .unregister_mirror_provenance(&key.local_topic())
            {
                tracing::warn!(
                    robot = %key.robot, topic = %key.topic, error = %e,
                    "cerulion-netd: iroh mirror torn down but could not remove its provenance"
                );
            }
        });
        tracing::info!(
            robot = %key.robot,
            topic = %key.topic,
            "cerulion-netd: iroh WAN mirror torn down (last demand released)"
        );
        MirrorRelease::Retired
    }
}

impl Drop for IrohMirrorPlane {
    fn drop(&mut self) {
        // Owned runtime drop aborts its tasks. Shared handles do not: explicitly
        // retire readers so their injection slots cannot outlive this plane.
        if self.shares_owned_endpoint() || matches!(&self.rt, PlaneRuntime::Shared(_)) {
            if let Err(error) = self.invalidate_account() {
                tracing::warn!(error = %error, "outbound mirror shutdown could not acknowledge retirement");
            }
        }
    }
}

/// The supervising per-topic reader: drive the SHARED validated re-inject primitive
/// ([`IngressInjector::reinject_raw`]) until the uni stream ends, then — ONLY on a
/// natural exit (a release-abort cancels this future before this point) — fire the
/// reader-death teardown.
async fn run_reinject_reader(
    mut recv: RecvStream,
    injector: IngressInjector,
    inner: Weak<AsyncMutex<IrohState>>,
    manager: Arc<TransportManager>,
    robot: String,
    topic: String,
    observer: bool,
) {
    loop {
        let frame = match read_frame(&mut recv, DEFAULT_MAX_FRAME_LEN).await {
            Ok(f) => f,
            Err(e) => {
                tracing::debug!(robot = %robot, topic = %topic, error = %e, "cerulion-netd: iroh uni stream ended");
                break;
            }
        };
        match injector.reinject_raw(&frame) {
            ReinjectOutcome::Injected { .. } => {}
            ReinjectOutcome::Rejected(_) => {
                tracing::debug!(robot = %robot, topic = %topic, "cerulion-netd: iroh frame REJECTED by wire-frame validation");
            }
            ReinjectOutcome::ReinjectFailed => {
                tracing::debug!(robot = %robot, topic = %topic, "cerulion-netd: iroh frame validated but the local publish failed");
            }
        }
    }
    // Reaching here means the loop ended NATURALLY (the uni stream died) — a
    // release-abort would have cancelled this future inside the loop above, before
    // this point. So this is an UNEXPECTED reader death. Free the SHM slot first, then
    // tear down the plane's state for this topic.
    drop(injector);
    on_reader_death(inner, manager, robot, topic, observer).await;
}

/// Tear down the plane's state after an UNEXPECTED reader death (robot disconnect /
/// tap dropped): LOUDLY error, remove the reader, drop the connection if it was the
/// last, and remove the mirror's C0 provenance — so a later demand re-creates cleanly.
/// A no-op if the reader was already removed (the release-race guard) or the plane has
/// been dropped.
async fn on_reader_death(
    inner: Weak<AsyncMutex<IrohState>>,
    manager: Arc<TransportManager>,
    robot: String,
    topic: String,
    observer: bool,
) {
    let Some(inner) = inner.upgrade() else {
        return; // the plane was dropped — nothing to tear down.
    };
    let mut st = inner.lock().await;
    let Some(rc) = st.robots.get_mut(&(robot.clone(), observer)) else {
        return;
    };
    // If release already removed this reader (the intentional-teardown race), no-op.
    if rc.readers.remove(&topic).is_none() {
        return;
    }
    tracing::error!(
        robot = %robot,
        topic = %topic,
        "cerulion-netd: iroh WAN reader exited UNEXPECTEDLY (robot disconnect / tap dropped) — the \
         mirror stopped streaming; tearing down its plane state so a re-demand re-creates it \
         (the daemon registry is not healed automatically)"
    );
    if rc.readers.is_empty() {
        st.robots.remove(&(robot.clone(), observer)); // drop closes the QUIC connection.
    }
    finish_retirement(st, || {
        if let Err(e) = manager.unregister_mirror_provenance(&if observer {
            TopicKey::observed(&robot, &topic).local_topic()
        } else {
            topic.clone()
        }) {
            tracing::warn!(
                robot = %robot, topic = %topic, error = %e,
                "cerulion-netd: could not remove provenance after an iroh reader death"
            );
        }
    });
}

/// Keep removed state exclusively owned until its observable cleanup is complete.
/// Otherwise a replacement can register provenance that the old cleanup deletes.
fn finish_retirement(state: tokio::sync::MutexGuard<'_, IrohState>, cleanup: impl FnOnce()) {
    cleanup();
    drop(state);
}

#[cfg(test)]
#[path = "iroh_cleanup_tests.rs"]
mod cleanup_tests;

impl MirrorPlane for IrohMirrorPlane {
    fn local_channel(&self, key: &TopicKey) -> String {
        key.local_topic()
    }

    /// This plane has exactly one transport, so every key it serves crossed the
    /// internet plane.
    fn serving_plane(&self, _key: &TopicKey) -> Option<crate::protocol::ServingPlane> {
        Some(crate::protocol::ServingPlane::Iroh)
    }

    fn ensure_mirror(&self, key: &TopicKey, schema_hash: u64) -> Result<(), MirrorError> {
        if self.shares_owned_endpoint() {
            return self
                .ensure_mirror_until(
                    key,
                    schema_hash,
                    Instant::now() + crate::shared_endpoint::CONTROL_TIMEOUT,
                )
                .map_err(|reason| MirrorError::Iroh {
                    key: key.clone(),
                    reason,
                });
        }
        // `ensure_async` abandons its own waits once the owner stops and always
        // finishes a retirement it started.
        self.rt
            .block_on(self.ensure_async(key, schema_hash))
            .map_err(|reason| MirrorError::Iroh {
                key: key.clone(),
                reason,
            })
    }

    fn release_mirror(&self, key: &TopicKey) -> MirrorRelease {
        if let Some(control) = &self.shared_control {
            return control.release(key);
        }
        self.rt.block_on(self.release_async(key))
    }
}
