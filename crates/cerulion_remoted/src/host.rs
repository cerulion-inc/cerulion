// SPDX-License-Identifier: AGPL-3.0-only
//! The remote plane as a library: one entry that any process can host.
//!
//! [`RemotePlane`] is the serving entry the `cerulion-remoted` binary calls and
//! a host process embeds. Three things are injected:
//!
//! - the **state root**: the trust store, the device side map, the receipt log,
//!   the `log-tail` root and the beacon facts live under `<root>/remoted/`, the
//!   same layout as [`RemotedConfig::from_state_root`];
//! - the **keys**: a [`KeyProvider`] supplies the device key and the trust-store
//!   MAC key. The daemon reads them from files ([`KeyFiles`]); a host can hold
//!   them anywhere;
//! - the **schema source**: where the `catalog` and `schema` replies read the
//!   served topics' schemas. [`RemotePlane::new`] reads the local network
//!   daemon's control socket, each read bounded by its own deadline;
//!   [`RemotePlane::in_process`] calls a [`SchemaSource`] the host supplies, for
//!   a host that serves its own topics and runs no network daemon.
//!
//! [`RemotePlane::bind`] loads the trust state and binds the ONE endpoint;
//! [`BoundPlane::serve`] runs the accept loop until shutdown. The two steps let a
//! host learn the endpoint id and bound sockets before it serves.
//!
//! ## Daemon-only verbs
//!
//! Seven ops verbs act on things only the daemon has, so a host built with
//! [`RemotePlane::new`] refuses them by name with a clear `unsupported_host`
//! error, after the authorizer has classified the caller as usual:
//!
//! - `restart` restarts a graph's systemd unit;
//! - `engage-estop` engages the daemon's control lease, persists `estop.latch`,
//!   sends an `estop` to the robot's `cerulion-rcpd` and asks for an incident
//!   capture. A host that served it would report an e-stop that stops nothing;
//! - `clear-estop` clears the daemon's persisted e-stop latch and syncs the
//!   clear to `cerulion-rcpd`;
//! - `topic-publish` and `service-call` send through the process's transport
//!   singleton only while the daemon's e-stop is clear, and a host serves no
//!   e-stop that could stop them;
//! - `topic-snapshot` and `topic-echo-once` read through that singleton and the
//!   daemon's schema directory, not the host's transport and schemas. A desk
//!   reads a host's topics over the wire plane.
//!
//! The rcp plane (`cerulion/rcp/1`, [`crate::rcp`]) is daemon only as well: a
//! library host serves none, so a desk's rcp session there is answered with
//! the accept decision instead of a session.
//!
//! ## What a host takes on
//!
//! - **No kill switch.** The library entry does not read `--network` or
//!   `CERULION_NETWORK`; that switch belongs to the daemon's
//!   [`run`](crate::daemon::run). A host that wants the same switch resolves it
//!   with [`resolve_network_disabled_loud`](crate::resolve_network_disabled_loud)
//!   and does not call [`RemotePlane::bind`] when it is off.
//! - **Files under the state root.** Besides the trust state, the plane appends
//!   the ops receipt log, writes the public beacon facts at bind, and polls for
//!   revocation epochs that a sync worker leaves next to the trust store
//!   (`epoch.pending`), asking for one early (`epoch.request`) when a key it has
//!   not seen recently connects. `CERULION_REMOTED_EPOCH_RECHECK_S` sets how long
//!   a key counts as recently seen, as on the daemon.

use std::collections::BTreeSet;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};

use cerud::lease::ControlLease;
use cerulion_core::{LanAccess, TransportManager};
use cerulion_link::{build_endpoint, Endpoint, EndpointConfig, EndpointId, RelayConfig};
use cerulion_pairing::verify::TrustStore;

use crate::clock::RemotedClock;
use crate::config::RemotedConfig;
use crate::device_index::DeviceAccountIndex;
use crate::error::RemotedError;
use crate::estop_lease::EstopLease;
use crate::local_schema::{LocalSchemaSource, SchemaSource};
use crate::rcp::{RcpLink, RcpdEstop};
use crate::trust::SharedTrust;
use crate::wire::WirePlane;

/// The ops handshake name the daemon announces.
pub(crate) const DAEMON_SERVER_NAME: &str = "cerulion-remoted";
/// The ops handshake name a library host announces: it is not the daemon.
const EMBEDDED_SERVER_NAME: &str = "cerulion-remote-plane";

/// Where a remote plane's two secrets come from.
pub trait KeyProvider: Send + Sync {
    /// The 32-byte ed25519 device secret. Its public half is the endpoint id and
    /// must equal the trust store's recorded transport key.
    fn device_key(&self) -> Result<[u8; 32], RemotedError>;

    /// The key that authenticates the trust store and the device side map.
    ///
    /// An error is returned to the caller of [`RemotePlane::bind`] as is, so it
    /// must never carry key bytes.
    ///
    /// `required` is `true` when a trust store or a side map already exists under
    /// the state root, so the key is needed to verify them; an empty key is then
    /// refused with [`RemotedError::MacKey`]; [`KeyFiles`] refuses an empty file
    /// itself and names its path. When it is `false` and the provider
    /// has no key, it may return an empty key: it verifies nothing, and the
    /// absent trust store reports its own provisioning gap.
    fn store_mac_key(&self, required: bool) -> Result<Vec<u8>, RemotedError>;
}

/// The daemon's key provider: the two key files under the state root, or the
/// files the `--key-file` and `--store-mac-key-file` flags name.
#[derive(Debug, Clone)]
pub struct KeyFiles {
    /// The 32-byte device secret file.
    pub key_file: PathBuf,
    /// The trust-store MAC key file.
    pub store_mac_key_file: PathBuf,
}

impl KeyProvider for KeyFiles {
    fn device_key(&self) -> Result<[u8; 32], RemotedError> {
        crate::daemon::load_device_key(&self.key_file)
    }

    fn store_mac_key(&self, required: bool) -> Result<Vec<u8>, RemotedError> {
        crate::daemon::load_mac_key(&self.store_mac_key_file, required)
    }
}

/// Callback invoked when the embedded teleop profile's OpsHost engages (`true`)
/// or clears (`false`) the e-stop latch.
pub type EmbeddedEstopHook = Arc<dyn Fn(bool) + Send + Sync>;

/// Serializes embedded e-stop hook deliveries against the live [`EstopLease`]
/// state so a delayed `clear-estop` thread can never overwrite a newer
/// `engage-estop` transition with `false`.
pub(crate) struct EmbeddedEstopNotifier {
    lease: EstopLease,
    hook: EmbeddedEstopHook,
    delivery_lock: Mutex<()>,
}

impl EmbeddedEstopNotifier {
    pub(crate) fn new(lease: EstopLease, hook: EmbeddedEstopHook) -> Self {
        Self {
            lease,
            hook,
            delivery_lock: Mutex::new(()),
        }
    }

    /// Synchronize the host hook to the current live e-stop latch state.
    pub(crate) fn sync(&self) {
        let _guard = self.delivery_lock.lock().unwrap_or_else(|e| e.into_inner());
        let engaged = self.lease.holds();
        (self.hook)(engaged);
    }
}

/// Explicit opt-in embedded teleop + e-stop OpsHost profile for a library-hosted
/// [`RemotePlane`].
///
/// Allowlists ONLY `engage-estop`, `clear-estop`, and `topic-publish`
/// restricted to `allowed_publish_topics`. Refuses `restart`, `service-call`,
/// control-lease verbs, and read act verbs, and explicitly forbids
/// `lan_access: open`.
#[derive(Clone)]
pub struct EmbeddedTeleopProfile {
    allowed_publish_topics: BTreeSet<String>,
    estop_hook: Option<EmbeddedEstopHook>,
    shutdown: Option<Arc<AtomicBool>>,
}

impl std::fmt::Debug for EmbeddedTeleopProfile {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EmbeddedTeleopProfile")
            .field("allowed_publish_topics", &self.allowed_publish_topics)
            .field("has_estop_hook", &self.estop_hook.is_some())
            .field("has_shutdown_flag", &self.shutdown.is_some())
            .finish()
    }
}

impl EmbeddedTeleopProfile {
    /// Construct an embedded teleop profile allowlisting `allowed_publish_topics`.
    ///
    /// Rejects an empty list, non-canonical topics, or topics under `/__cerulion`.
    pub fn new(
        allowed_publish_topics: impl IntoIterator<Item = impl Into<String>>,
    ) -> Result<Self, RemotedError> {
        let mut set = BTreeSet::new();
        for raw in allowed_publish_topics {
            let topic = raw.into();
            if !topic.starts_with('/')
                || cerulion_core::graph::malformed_absolute_name(&topic).is_some()
            {
                return Err(RemotedError::Config(format!(
                    "embedded teleop allowlist topic '{topic}' must be canonical and start with '/'"
                )));
            }
            if topic == "/__cerulion" || topic.starts_with("/__cerulion/") {
                return Err(RemotedError::Config(format!(
                    "embedded teleop allowlist topic '{topic}' is under the reserved /__cerulion prefix"
                )));
            }
            set.insert(topic);
        }
        if set.is_empty() {
            return Err(RemotedError::Config(
                "embedded teleop profile requires at least one allowlisted publish topic".into(),
            ));
        }
        Ok(Self {
            allowed_publish_topics: set,
            estop_hook: None,
            shutdown: None,
        })
    }

    /// Attach a callback notified immediately on `engage-estop` (`true`) and
    /// `clear-estop` (`false`), as well as on startup if a persisted latch is
    /// already engaged.
    pub fn with_estop_hook(mut self, hook: EmbeddedEstopHook) -> Self {
        self.estop_hook = Some(hook);
        self
    }

    /// Attach a host shutdown flag; when set to `true`, any in-flight embedded
    /// `topic-publish` waits and repeated sends abort immediately.
    pub fn with_shutdown_flag(mut self, shutdown: Arc<AtomicBool>) -> Self {
        self.shutdown = Some(shutdown);
        self
    }

    /// The canonical topics permitted for `topic-publish`.
    pub fn allowed_publish_topics(&self) -> &BTreeSet<String> {
        &self.allowed_publish_topics
    }

    /// The configured e-stop callback, if any.
    pub fn estop_hook(&self) -> Option<EmbeddedEstopHook> {
        self.estop_hook.clone()
    }

    /// The configured host shutdown flag, if any.
    pub fn shutdown_flag(&self) -> Option<Arc<AtomicBool>> {
        self.shutdown.clone()
    }

    /// Reject `lan_access: open`: the embedded teleop profile requires
    /// authenticated paired transport only.
    pub fn validate_lan_access(lan_access: LanAccess) -> Result<(), RemotedError> {
        match lan_access {
            LanAccess::Paired => Ok(()),
            LanAccess::Open => Err(RemotedError::Config(
                "embedded teleop profile forbids lan_access: open; use authenticated paired transport only"
                    .into(),
            )),
        }
    }
}

/// Which ops verb set a plane serves, with what each set needs.
pub(crate) enum OpsHost {
    /// The `cerulion-remoted` daemon: every verb. `engage-estop` engages
    /// `lease`, the act verbs check it, `restart` checks it before its stop and
    /// again before its start, and the rcp plane engages and checks a clone of
    /// it, so all of them share one latch and one engage count.
    /// With `rcpd`, each `engage-estop` also sends an `estop` to the robot's
    /// rcpd until rcpd answers ([`crate::rcp`]).
    Daemon {
        lease: EstopLease,
        rcpd: Option<Arc<RcpdEstop>>,
        shutdown: Option<Arc<AtomicBool>>,
    },
    /// A library host: `restart`, `engage-estop` and the act verbs are refused
    /// by name, so it has no lease to engage and no rcpd to send to.
    Embedded,
    /// Opt-in embedded teleop + e-stop host: allowlists ONLY `engage-estop`,
    /// `clear-estop`, and `topic-publish` restricted to `allowed_publish_topics`.
    /// Continues to refuse `restart`, `service-call`, control-lease verbs, and
    /// read act verbs.
    EmbeddedTeleop {
        lease: EstopLease,
        allowed_publish_topics: BTreeSet<String>,
        transport: Option<Arc<TransportManager>>,
        estop_notifier: Option<Arc<EmbeddedEstopNotifier>>,
        shutdown: Option<Arc<AtomicBool>>,
    },
}

impl OpsHost {
    /// The daemon's verb set over a fresh in-memory control lease (no latch
    /// file), sending nothing to rcpd until [`OpsHost::with_rcpd_estop`] gives
    /// it a link.
    #[cfg(test)]
    pub(crate) fn daemon() -> Self {
        OpsHost::Daemon {
            lease: EstopLease::new(Arc::new(Mutex::new(ControlLease::with_default_window()))),
            rcpd: None,
            shutdown: None,
        }
    }

    /// The daemon's verb set backed by the persisted e-stop latch at
    /// `latch_file`, failing closed if the file exists on startup.
    pub(crate) fn daemon_with_latch(latch_file: PathBuf, clock: RemotedClock) -> Self {
        OpsHost::Daemon {
            lease: EstopLease::open(
                Arc::new(Mutex::new(ControlLease::with_default_window())),
                latch_file,
                clock,
            ),
            rcpd: None,
            shutdown: None,
        }
    }

    /// Attach a host shutdown flag to a daemon ops host so in-flight repeating
    /// `topic-publish` loops abort and new `topic-publish`/`service-call`
    /// requests are refused immediately once stop is requested.
    pub(crate) fn with_shutdown_flag(self, flag: Arc<AtomicBool>) -> Self {
        match self {
            OpsHost::Daemon { lease, rcpd, .. } => OpsHost::Daemon {
                lease,
                rcpd,
                shutdown: Some(flag),
            },
            other => other,
        }
    }

    /// A clone of the daemon's or embedded teleop host's e-stop lease, sharing
    /// its latch and its engage count; `None` on a default library host, which
    /// has none.
    pub(crate) fn estop_lease(&self) -> Option<EstopLease> {
        match self {
            OpsHost::Daemon { lease, .. } | OpsHost::EmbeddedTeleop { lease, .. } => {
                Some(lease.clone())
            }
            OpsHost::Embedded => None,
        }
    }

    /// The daemon's verb set whose `engage-estop` also sends an `estop` to
    /// the rcpd of `link`, until rcpd answers, naming the engager's account
    /// from `shared`, on the current tokio runtime. A library host, or a
    /// daemon with no `link`, is returned as it is.
    ///
    /// # Panics
    ///
    /// When the daemon is given a `link` outside a tokio runtime.
    pub(crate) fn with_rcpd_estop(self, link: Option<&RcpLink>, shared: &SharedTrust) -> Self {
        match (self, link) {
            (
                OpsHost::Daemon {
                    lease, shutdown, ..
                },
                Some(link),
            ) => {
                let epoch = lease.epoch();
                OpsHost::Daemon {
                    lease,
                    rcpd: Some(Arc::new(RcpdEstop::new_with_epoch(
                        link,
                        shared.clone(),
                        tokio::runtime::Handle::current(),
                        epoch,
                    ))),
                    shutdown,
                }
            }
            (host, _) => host,
        }
    }

    /// The daemon's rcpd e-stop sender, which [`RcpdEstop::shut_down`] ends
    /// when the daemon stops; `None` on a library host and on a daemon with
    /// no rcp link.
    pub(crate) fn rcpd_estop(&self) -> Option<Arc<RcpdEstop>> {
        match self {
            OpsHost::Daemon { rcpd, .. } => rcpd.clone(),
            OpsHost::Embedded | OpsHost::EmbeddedTeleop { .. } => None,
        }
    }
}

/// The kind of host a plane is bound for; the daemon's lease is made at serve.
#[derive(Debug, Clone)]
enum HostKind {
    /// The daemon, which also serves the rcp plane to `rcp`'s rcpd.
    Daemon {
        rcp: RcpLink,
    },
    Embedded,
    EmbeddedTeleop(EmbeddedTeleopProfile),
}

/// The state files a plane reads and writes.
#[derive(Debug, Clone)]
pub(crate) struct PlaneFiles {
    pub(crate) store_file: PathBuf,
    pub(crate) index_file: PathBuf,
    pub(crate) receipt_file: PathBuf,
    pub(crate) log_root: PathBuf,
    pub(crate) beacon_facts_file: PathBuf,
    pub(crate) estop_latch_file: PathBuf,
}

impl PlaneFiles {
    pub(crate) fn of(config: &RemotedConfig) -> Self {
        PlaneFiles {
            store_file: config.store_file.clone(),
            index_file: config.index_file.clone(),
            receipt_file: config.receipt_file.clone(),
            log_root: config.log_root.clone(),
            beacon_facts_file: config.beacon_facts_file.clone(),
            estop_latch_file: config.estop_latch_file.clone(),
        }
    }
}

/// The remote plane, ready to bind: what the `cerulion-remoted` daemon serves,
/// hosted in any process. See the [module docs](self).
pub struct RemotePlane {
    files: PlaneFiles,
    relay: RelayConfig,
    robot: String,
    schemas: LocalSchemaSource,
    transport: Option<Arc<TransportManager>>,
    host: HostKind,
}

impl RemotePlane {
    /// A library host's plane over `state_root` (files under
    /// `<state_root>/remoted/`). `robot` is the identity every wire reply names;
    /// `control_socket` is the local network daemon's control socket the
    /// `catalog` and `schema` replies read; `relay` is the endpoint's relay
    /// posture. `restart`, `engage-estop` and the act verbs are refused, and the
    /// kill switch is not read (see the module docs).
    pub fn new(
        state_root: impl AsRef<Path>,
        robot: impl Into<String>,
        control_socket: impl Into<PathBuf>,
        relay: RelayConfig,
    ) -> Self {
        Self::embedded(
            state_root,
            robot.into(),
            relay,
            LocalSchemaSource::Socket(control_socket.into()),
        )
    }

    /// A library host's plane that reads the served topics' schemas from
    /// `schemas` in this process instead of a network daemon's control socket.
    /// Everything else is as [`RemotePlane::new`]: files under
    /// `<state_root>/remoted/`, `restart`, `engage-estop` and the act verbs
    /// refused, no kill switch read. The `catalog` still lists the live topics of the plane's
    /// transport; `schemas` names their schemas and serves the `schema` verb.
    pub fn in_process(
        state_root: impl AsRef<Path>,
        robot: impl Into<String>,
        relay: RelayConfig,
        schemas: SchemaSource,
    ) -> Self {
        Self::embedded(
            state_root,
            robot.into(),
            relay,
            LocalSchemaSource::InProcess(schemas),
        )
    }

    fn embedded(
        state_root: impl AsRef<Path>,
        robot: String,
        relay: RelayConfig,
        schemas: LocalSchemaSource,
    ) -> Self {
        let layout = RemotedConfig::from_state_root(state_root, relay, false);
        RemotePlane {
            files: PlaneFiles::of(&layout),
            relay: layout.relay,
            robot,
            schemas,
            transport: None,
            host: HostKind::Embedded,
        }
    }

    /// The daemon's plane: the configured (possibly overridden) state files and
    /// relay, the robot identity from the environment, the default control
    /// socket and every ops verb.
    pub(crate) fn daemon(config: &RemotedConfig) -> Self {
        RemotePlane {
            files: PlaneFiles::of(config),
            relay: config.relay.clone(),
            robot: cerulion_core::graph::robot_identity_from_env(),
            schemas: LocalSchemaSource::Socket(cerulion_netd::hygiene::default_socket_path()),
            transport: None,
            host: HostKind::Daemon {
                rcp: config.rcp.clone(),
            },
        }
    }

    /// Tap topics through `manager` instead of the process's transport
    /// singleton, which the plane otherwise starts with the default
    /// configuration on the first wire request. A host that already runs its own
    /// manager passes it here, so the process keeps one iceoryx2 node. A control
    /// socket's daemon must serve the same shared-memory namespace, or each
    /// metadata reply refuses.
    pub fn with_transport(mut self, manager: Arc<TransportManager>) -> Self {
        self.transport = Some(manager);
        self
    }

    /// Opt this library-hosted plane into the allowlisted embedded teleop +
    /// e-stop profile (`engage-estop`, `clear-estop`, and `topic-publish`
    /// restricted to `profile.allowed_publish_topics()`).
    ///
    /// Default [`RemotePlane::new`] / [`RemotePlane::in_process`] callers that
    /// do not invoke this method keep the read-only embedded verb set unchanged.
    pub fn with_embedded_teleop_profile(mut self, profile: EmbeddedTeleopProfile) -> Self {
        if !matches!(self.host, HostKind::Daemon { .. }) {
            self.host = HostKind::EmbeddedTeleop(profile);
        }
        self
    }

    /// Load the trust state through `keys` and bind the endpoint.
    ///
    /// The device key is read first, then the MAC key (required when a trust
    /// store or side map exists), then the store and the side map. A store whose
    /// recorded transport key is not this device's public key is refused with
    /// [`RemotedError::ProvisioningMismatch`] before anything is served. On
    /// success the public beacon facts (`<root>/remoted/beacon_facts.json`: the
    /// endpoint id, the bound port and whether the device is claimable, for a
    /// local gateway's discovery record) are written, best effort.
    pub async fn bind(self, keys: &dyn KeyProvider) -> Result<BoundPlane, RemotedError> {
        let device_key = keys.device_key()?;
        // The MAC key authenticates both the store and the side map, so it is
        // required as soon as either exists. On a fresh install neither does, and
        // the absent store reports its own provisioning gap below.
        let mac_required = self.files.store_file.exists() || self.files.index_file.exists();
        let mac_key = keys.store_mac_key(mac_required)?;
        // An empty key authenticates nothing, and the live trust state cannot
        // persist a claim or pair with it, so existing trust state is never
        // served under one.
        if mac_required && mac_key.is_empty() {
            return Err(RemotedError::MacKey(
                "the key provider returned an empty trust-store MAC key (this provider has \
                 no key file to name), but a trust store or device index exists and must \
                 be verified with it. An empty key is only a fresh install's placeholder; \
                 provide this device's MAC key"
                    .into(),
            ));
        }
        let trust_store =
            TrustStore::load(&self.files.store_file, &mac_key).map_err(RemotedError::Store)?;
        let device_index = DeviceAccountIndex::load(&self.files.index_file, &mac_key)?;
        tracing::info!(
            claimed = trust_store.is_claimed(),
            bound_devices = device_index.len(),
            "cerulion_remoted: state loaded"
        );
        if let HostKind::Daemon { rcp } = &self.host {
            crate::rcp::prepare(rcp).map_err(RemotedError::Config)?;
        }

        let endpoint =
            build_endpoint(EndpointConfig::new(device_key).with_relay(self.relay.clone())).await?;
        // A transplanted, restored or misprovisioned store would otherwise serve
        // this device under another device's owner and access list.
        if let Err(e) = crate::daemon::check_store_device_binding(
            endpoint.id().as_bytes(),
            &trust_store.robot_transport_key(),
        ) {
            tracing::error!(error = %e, "cerulion_remoted: refusing to serve; the trust store is not bound to this device");
            endpoint.close().await;
            return Err(e);
        }
        // Best effort: a failed write warns and never fails the plane.
        crate::beacon_facts::write_at_startup(
            &self.files.beacon_facts_file,
            &endpoint,
            trust_store.ownership(),
        );
        Ok(BoundPlane {
            plane: self,
            endpoint,
            trust_store,
            device_index,
            mac_key,
            device_key,
        })
    }
}

/// A plane whose trust state is loaded and whose endpoint is bound. Dropping it
/// without [`BoundPlane::serve`] drops the endpoint; the beacon facts written at
/// bind stay on disk.
pub struct BoundPlane {
    plane: RemotePlane,
    endpoint: Endpoint,
    trust_store: TrustStore,
    device_index: DeviceAccountIndex,
    mac_key: Vec<u8>,
    device_key: [u8; 32],
}

impl BoundPlane {
    /// The endpoint id peers dial and authenticate: the device key's public half.
    pub fn endpoint_id(&self) -> EndpointId {
        self.endpoint.id()
    }

    /// The local sockets the endpoint is bound to. An unspecified address
    /// (`0.0.0.0` or `[::]`) means every interface.
    pub fn bound_sockets(&self) -> Vec<SocketAddr> {
        self.endpoint.bound_sockets()
    }

    /// Serve the wire and ops planes (and the rcp plane, on the daemon) until
    /// `shutdown` resolves or the endpoint closes, then close the endpoint, on
    /// an error too. Access checks read the wall clock. `shutdown` is dropped
    /// as soon as the accept loop stops, before the shutdown stage runs.
    pub async fn serve(
        self,
        shutdown: impl std::future::Future<Output = ()>,
    ) -> Result<(), RemotedError> {
        let BoundPlane {
            plane,
            endpoint,
            trust_store,
            device_index,
            mac_key,
            device_key,
        } = self;
        // Principle #8: serving and outbound mirrors use the same iceoryx2 node
        // and the same device endpoint.
        let outbound = if matches!(&plane.host, HostKind::Daemon { .. }) {
            let manager = match &plane.transport {
                Some(manager) => manager.clone(),
                None => TransportManager::init(cerulion_core::TransportConfig::default())
                    .map_err(|error| RemotedError::Config(error.to_string()))?,
            };
            let socket = plane
                .files
                .store_file
                .parent()
                .ok_or_else(|| {
                    RemotedError::Config("remote state directory is unavailable".into())
                })?
                .join("outbound.sock");
            Some(
                cerulion_netd::shared_endpoint::OutboundServer::start_with_holds(
                    socket,
                    endpoint.clone(),
                    tokio::runtime::Handle::current(),
                    device_key,
                    manager,
                    cerulion_netd::serving_hold::ServingHolds::open(
                        &cerulion_netd::serving_hold::fence_path(
                            plane
                                .files
                                .store_file
                                .parent()
                                .and_then(Path::parent)
                                .ok_or_else(|| {
                                    RemotedError::Config("remote state root is unavailable".into())
                                })?,
                        ),
                    )
                    .map_err(|error| RemotedError::Config(error.to_string()))?,
                )
                .map_err(RemotedError::Config)?,
            )
        } else {
            None
        };
        let transport_for_ops = plane.transport.clone();
        let base = match plane.transport {
            Some(manager) => WirePlane::with_manager(plane.robot, manager),
            None => WirePlane::lazy(plane.robot),
        };
        let base = match plane.schemas {
            LocalSchemaSource::Socket(socket) => base.with_local_schema_provider(socket),
            LocalSchemaSource::InProcess(source) => base.with_in_process_schema_provider(source),
        };
        let (ops_host, server_name, rcp, daemon_shutdown) = match plane.host {
            HostKind::Daemon { rcp } => {
                let shutdown_flag = Arc::new(AtomicBool::new(false));
                (
                    OpsHost::daemon_with_latch(
                        plane.files.estop_latch_file.clone(),
                        RemotedClock::wall(),
                    )
                    .with_shutdown_flag(shutdown_flag.clone()),
                    DAEMON_SERVER_NAME,
                    Some(rcp),
                    Some(shutdown_flag),
                )
            }
            HostKind::Embedded => {
                tracing::info!(
                    "cerulion_remoted: serving as a library host; restart, engage-estop, \
                     clear-estop and the act verbs are refused and no rcp plane is served \
                     (daemon only)"
                );
                (OpsHost::Embedded, EMBEDDED_SERVER_NAME, None, None)
            }
            HostKind::EmbeddedTeleop(profile) => {
                let lease = EstopLease::open(
                    Arc::new(Mutex::new(ControlLease::with_default_window())),
                    plane.files.estop_latch_file.clone(),
                    RemotedClock::wall(),
                );
                let estop_notifier = profile
                    .estop_hook()
                    .map(|hook| Arc::new(EmbeddedEstopNotifier::new(lease.clone(), hook)));
                if lease.holds() {
                    if let Some(ref notifier) = estop_notifier {
                        notifier.sync();
                    }
                }
                tracing::info!(
                    allowed_topics = profile.allowed_publish_topics().len(),
                    "cerulion_remoted: serving as an embedded teleop library host; \
                     engage-estop, clear-estop and allowlisted topic-publish are enabled; \
                     restart and service-call remain refused"
                );
                (
                    OpsHost::EmbeddedTeleop {
                        lease,
                        allowed_publish_topics: profile.allowed_publish_topics().clone(),
                        transport: transport_for_ops,
                        estop_notifier,
                        shutdown: profile.shutdown_flag(),
                    },
                    EMBEDDED_SERVER_NAME,
                    None,
                    None,
                )
            }
        };
        let shutdown_signal = daemon_shutdown.clone();
        let shutdown = async move {
            shutdown.await;
            if let Some(flag) = shutdown_signal {
                flag.store(true, std::sync::atomic::Ordering::Release);
            }
        };
        let result = crate::daemon::serve_core(
            &plane.files,
            ops_host,
            server_name,
            trust_store,
            device_index,
            mac_key,
            &endpoint,
            RemotedClock::wall(),
            None,
            base,
            rcp,
            shutdown,
        )
        .await;
        if let Some(flag) = daemon_shutdown {
            flag.store(true, std::sync::atomic::Ordering::Release);
        }
        // Local readers settle on this runtime; keep its drivers running while
        // the blocking control threads join, including current-thread hosts.
        tokio::task::spawn_blocking(move || drop(outbound))
            .await
            .map_err(|_| RemotedError::Config("outbound control shutdown failed".into()))?;
        close_endpoint_bounded(endpoint, crate::shutdown::ENDPOINT_CLOSE_ALLOWANCE).await;
        result
    }
}

/// Close `endpoint` with an upper bound on waiting for peer drain timers.
///
/// `Endpoint::close` sends `CONNECTION_CLOSE` frames synchronously before
/// awaiting `wait_all_draining()`, whose `3 * PTO` timer has no upper bound
/// when a peer vanishes after RTT/jitter inflation. In iroh 1.0.2, cancelling
/// `Endpoint::close()` mid-drain leaves `is_closing() == true`, which causes
/// `EndpointInner::abort()` on drop to return early and leak the UDP socket
/// and actor task until the runtime exits. Running `close()` in a spawned task
/// and bounding only the caller's wait lets shutdown return within `budget`
/// while still allowing iroh to finish teardown and release the socket once
/// draining completes.
async fn close_endpoint_bounded(endpoint: cerulion_link::Endpoint, budget: std::time::Duration) {
    let (done_tx, done_rx) = tokio::sync::oneshot::channel();
    tokio::spawn(async move {
        endpoint.close().await;
        let _ = done_tx.send(());
    });
    if tokio::time::timeout(budget, done_rx).await.is_err() {
        tracing::warn!(
            timeout_ms = budget.as_millis() as u64,
            "cerulion_remoted: endpoint close timed out waiting for peers to drain; continuing shutdown while close finishes in background"
        );
    }
}

impl RemotedConfig {
    /// The `cerulion-remoted` daemon's plane over this configuration.
    ///
    /// It uses the configured state files and relay, the robot identity from the
    /// environment (`CERULION_ROBOT_IDENTITY`, else the hostname), the default
    /// control socket, and every ops verb including `restart`, `engage-estop`
    /// and the act verbs.
    /// [`run`](crate::daemon::run) serves it with [`RemotedConfig::key_files`].
    /// A host embeds [`RemotePlane::new`] instead.
    #[doc(hidden)]
    pub fn daemon_plane(&self) -> RemotePlane {
        RemotePlane::daemon(self)
    }

    /// The daemon's key provider: this configuration's two key files.
    #[doc(hidden)]
    pub fn key_files(&self) -> KeyFiles {
        KeyFiles {
            key_file: self.key_file.clone(),
            store_mac_key_file: self.store_mac_key_file.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    #[test]
    fn the_daemon_lends_its_estop_lease_and_a_library_host_has_none() {
        assert!(OpsHost::Embedded.estop_lease().is_none());
        let host = OpsHost::daemon();
        let lent = host.estop_lease().expect("the daemon has an e-stop lease");
        let OpsHost::Daemon { lease, .. } = &host else {
            unreachable!("OpsHost::daemon is the daemon")
        };
        // An engage through the lent clone, as the rcp plane makes, waits for
        // the lock this test holds; the daemon's own lease, which the act
        // verbs read, must count it.
        let held = lease.lock().unwrap();
        let engaging = std::thread::spawn(move || {
            lent.engage("iroh:ab");
        });
        let until = Instant::now() + Duration::from_secs(10);
        while !lease.engage_pending() && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(1));
        }
        let counted = lease.engage_pending();
        drop(held);
        engaging.join().unwrap();
        assert!(
            counted,
            "an engage through the lent lease is not counted on the daemon's"
        );
        assert!(!matches!(
            lease.lock().unwrap().estop(),
            cerud::lease::EstopState::Clear
        ));
    }

    #[test]
    fn embedded_teleop_profile_validates_topics_and_forbids_open_lan_access() {
        assert!(EmbeddedTeleopProfile::new(Vec::<String>::new()).is_err());
        assert!(EmbeddedTeleopProfile::new(["relative/topic"]).is_err());
        assert!(EmbeddedTeleopProfile::new(["/__cerulion/internal"]).is_err());

        let profile = EmbeddedTeleopProfile::new(["/teleop/cmd_requested"]).unwrap();
        assert!(profile
            .allowed_publish_topics()
            .contains("/teleop/cmd_requested"));
        assert!(EmbeddedTeleopProfile::validate_lan_access(LanAccess::Paired).is_ok());
        assert!(EmbeddedTeleopProfile::validate_lan_access(LanAccess::Open).is_err());
    }

    #[test]
    fn stale_clear_estop_notification_cannot_overwrite_newer_engage() {
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::with_default_window())));
        let observed = Arc::new(Mutex::new(Vec::<bool>::new()));
        let seen = Arc::clone(&observed);
        let notifier = Arc::new(EmbeddedEstopNotifier::new(
            lease.clone(),
            Arc::new(move |engaged| seen.lock().unwrap().push(engaged)),
        ));

        // 1. Engage, then clear (simulate Thread A clearing and stalling before sync).
        let _ = lease.engage_in_memory("desk-a");
        notifier.sync();
        let _ = lease.clear().unwrap();
        // Before Thread A calls notifier.sync(), Thread B engages again and syncs.
        let _ = lease.engage_in_memory("desk-b");
        notifier.sync();
        // Now stale Thread A resumes and calls notifier.sync().
        notifier.sync();

        let history = observed.lock().unwrap().clone();
        assert_eq!(history, vec![true, true, true]);
        assert!(lease.holds());
    }

    fn loopback_addr(
        id: cerulion_link::EndpointId,
        sockets: &[SocketAddr],
    ) -> cerulion_link::EndpointAddr {
        let dialable = sockets.iter().map(|s| match s {
            SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
                SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, v4.port()))
            }
            SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
                SocketAddr::from((std::net::Ipv6Addr::LOCALHOST, v6.port()))
            }
            other => *other,
        });
        cerulion_link::direct_addr(id, dialable)
    }

    #[tokio::test(flavor = "current_thread")]
    #[tracing_test::traced_test]
    async fn close_endpoint_bounded_returns_after_budget_and_releases_udp_port_after_drain() {
        let server =
            build_endpoint(EndpointConfig::new([211; 32]).with_relay(RelayConfig::Disabled))
                .await
                .expect("server binds");
        let server_sockets = server.bound_sockets();
        assert!(!server_sockets.is_empty());
        let server_addr = loopback_addr(server.id(), &server_sockets);

        let peer = build_endpoint(EndpointConfig::new([212; 32]).with_relay(RelayConfig::Disabled))
            .await
            .expect("peer binds");

        let accept_task = tokio::spawn({
            let server = server.clone();
            async move { cerulion_link::accept_one(&server).await.unwrap().unwrap() }
        });
        let peer_conn = cerulion_link::dial(&peer, server_addr, cerulion_link::alpn::OPS)
            .await
            .expect("peer dials server");
        let (peer_send, peer_recv) = cerulion_link::open_frame_stream(&peer_conn)
            .await
            .expect("peer opens stream");
        let accepted = accept_task.await.unwrap();

        // Peer vanishes without sending CONNECTION_CLOSE so server.close()
        // waits on QUIC's 3 * PTO draining timer.
        drop((peer_send, peer_recv, peer_conn, peer));
        drop(accepted);

        let budget = std::time::Duration::from_millis(20);
        let started = std::time::Instant::now();
        close_endpoint_bounded(server, budget).await;
        let elapsed = started.elapsed();

        assert!(
            elapsed < std::time::Duration::from_secs(2),
            "bounded close should return near {budget:?}, took {elapsed:?}"
        );
        assert!(logs_contain(
            "endpoint close timed out waiting for peers to drain"
        ));

        // The spawned close task finishes once the loopback 3 * PTO drain timer
        // expires and releases every bound UDP port (no permanent socket leak).
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        for addr in &server_sockets {
            loop {
                match std::net::UdpSocket::bind(addr) {
                    Ok(_) => break,
                    Err(_) if std::time::Instant::now() < deadline => {
                        tokio::time::sleep(std::time::Duration::from_millis(25)).await;
                    }
                    Err(err) => panic!(
                        "UDP socket {addr} was not released within 5s after bounded close: {err}"
                    ),
                }
            }
        }
    }

    #[tokio::test(flavor = "current_thread")]
    #[tracing_test::traced_test]
    async fn close_endpoint_bounded_with_healthy_peer_closes_cleanly_without_warning() {
        let server =
            build_endpoint(EndpointConfig::new([213; 32]).with_relay(RelayConfig::Disabled))
                .await
                .expect("server binds");
        let server_sockets = server.bound_sockets();
        assert!(!server_sockets.is_empty());
        let server_addr = loopback_addr(server.id(), &server_sockets);

        let peer = build_endpoint(EndpointConfig::new([214; 32]).with_relay(RelayConfig::Disabled))
            .await
            .expect("peer binds");

        let accept_task = tokio::spawn({
            let server = server.clone();
            async move { cerulion_link::accept_one(&server).await.unwrap().unwrap() }
        });
        let peer_conn = cerulion_link::dial(&peer, server_addr, cerulion_link::alpn::OPS)
            .await
            .expect("peer dials server");
        let accepted = accept_task.await.unwrap();
        drop(accepted);

        // Healthy peer closes cleanly before/as server stops -> no drain timeout, no warning.
        peer_conn.close(0u32.into(), b"done");
        peer.close().await;

        close_endpoint_bounded(server, crate::shutdown::ENDPOINT_CLOSE_ALLOWANCE).await;
        assert!(
            !logs_contain("endpoint close timed out"),
            "healthy stop must not emit an endpoint close timeout warning"
        );

        for addr in &server_sockets {
            let rebound = std::net::UdpSocket::bind(addr);
            assert!(
                rebound.is_ok(),
                "expected UDP socket {addr} to be rebindable after healthy close, got: {rebound:?}"
            );
        }
    }
}
