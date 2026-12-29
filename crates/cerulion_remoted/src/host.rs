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
use std::sync::atomic::{AtomicU64, Ordering};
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

    /// Synchronize the host hook unless `shutdown` is set once `delivery_lock`
    /// is held, returning `false` without invoking the hook if refused. Used
    /// for downstream-only `clear-estop` retries so a retry that waited on
    /// `delivery_lock` cannot deliver `false` after shutdown is requested.
    pub(crate) fn sync_unless_shutting_down(&self, shutdown: Option<&ShutdownFlag>) -> bool {
        let _guard = self.delivery_lock.lock().unwrap_or_else(|e| e.into_inner());
        if crate::act_verbs::is_shutting_down(shutdown) {
            return false;
        }
        let engaged = self.lease.holds();
        (self.hook)(engaged);
        true
    }
}

/// Shared host shutdown, `clear-estop` admission, and `restart` spawn-ordering
/// word.
///
/// Packs the host shutdown bit (bit 63), an active `restart` subprocess-spawn
/// counter (bits 48..62), and a 48-bit `clear-estop` admission generation
/// counter (bits 0..47) into one `AtomicU64` so shutdown (`fetch_or`),
/// `clear-estop` admission (`compare_exchange_weak`), and `restart` spawn
/// admission (`compare_exchange_weak`) are totally ordered in a single
/// wait-free atomic step without holding any lock across disk I/O or waiting on
/// a running child process.
///
/// Shutdown is latched one-way: create a fresh `Arc::new(ShutdownFlag::new())`
/// for each new serving lifecycle, call [`ShutdownFlag::request`] when
/// stopping, and inspect it with [`ShutdownFlag::is_requested`].
#[derive(Debug, Default)]
pub struct ShutdownFlag(AtomicU64);

/// Guard returned by [`ShutdownFlag::try_begin_restart_spawn`], held ONLY
/// across `Command::spawn()` and dropped before waiting on the child process.
pub struct RestartSpawnGuard {
    flag: Arc<ShutdownFlag>,
}

impl Drop for RestartSpawnGuard {
    fn drop(&mut self) {
        self.flag
            .0
            .fetch_sub(ShutdownFlag::SPAWN_UNIT, Ordering::SeqCst);
    }
}

impl ShutdownFlag {
    const SHUTDOWN_BIT: u64 = 1u64 << 63;
    const SPAWN_SHIFT: u32 = 48;
    const SPAWN_UNIT: u64 = 1u64 << Self::SPAWN_SHIFT;
    const SPAWN_MASK: u64 = 0x7FFF_u64 << Self::SPAWN_SHIFT;
    const CLEAR_GEN_MASK: u64 = (1u64 << Self::SPAWN_SHIFT) - 1;

    /// Create a new shutdown flag with shutdown not requested.
    pub const fn new() -> Self {
        Self(AtomicU64::new(0))
    }

    /// Mark host shutdown as requested. Wait-free and idempotent.
    pub fn request(&self) {
        self.0.fetch_or(Self::SHUTDOWN_BIT, Ordering::SeqCst);
    }

    /// Return whether host shutdown has been requested.
    pub fn is_requested(&self) -> bool {
        (self.0.load(Ordering::Acquire) & Self::SHUTDOWN_BIT) != 0
    }

    /// Atomically order a `clear-estop` commit ahead of host shutdown.
    ///
    /// Returns `true` if the clear won the atomic step (shutdown bit was clear
    /// and the admission generation counter was incremented), or `false` if
    /// shutdown was already requested. Repeated clears each increment the lower
    /// 48-bit generation counter without leaving any sticky committing state.
    pub(crate) fn try_admit_clear(&self) -> bool {
        let mut cur = self.0.load(Ordering::SeqCst);
        loop {
            if (cur & Self::SHUTDOWN_BIT) != 0 {
                return false;
            }
            let next_gen = (cur & Self::CLEAR_GEN_MASK).wrapping_add(1) & Self::CLEAR_GEN_MASK;
            let next = (cur & Self::SPAWN_MASK) | next_gen;
            match self
                .0
                .compare_exchange_weak(cur, next, Ordering::SeqCst, Ordering::SeqCst)
            {
                Ok(_) => return true,
                Err(observed) => cur = observed,
            }
        }
    }

    /// Atomically admit a `restart` subprocess spawn ahead of host shutdown.
    ///
    /// Returns a [`RestartSpawnGuard`] held ONLY across `Command::spawn()`
    /// (dropped before waiting on the child) if shutdown was not yet requested,
    /// or `None` if shutdown has already been requested. Wait-free.
    pub fn try_begin_restart_spawn(self: &Arc<Self>) -> Option<RestartSpawnGuard> {
        let mut cur = self.0.load(Ordering::SeqCst);
        loop {
            if (cur & Self::SHUTDOWN_BIT) != 0 {
                return None;
            }
            if (cur & Self::SPAWN_MASK) == Self::SPAWN_MASK {
                return None;
            }
            let next = cur + Self::SPAWN_UNIT;
            match self
                .0
                .compare_exchange_weak(cur, next, Ordering::SeqCst, Ordering::SeqCst)
            {
                Ok(_) => {
                    return Some(RestartSpawnGuard {
                        flag: Arc::clone(self),
                    });
                }
                Err(observed) => cur = observed,
            }
        }
    }

    /// Number of `restart` subprocess spawns currently inside `Command::spawn()`.
    pub fn active_restart_spawns(&self) -> u64 {
        (self.0.load(Ordering::Acquire) & Self::SPAWN_MASK) >> Self::SPAWN_SHIFT
    }

    /// Wait up to `max_wait` for any `restart` subprocess spawn already
    /// admitted before [`Self::request`] to return from `Command::spawn()`.
    /// Never waits on a running child process; returns immediately when zero
    /// spawns are active.
    pub async fn wait_for_restart_spawns(&self, max_wait: std::time::Duration) -> bool {
        if self.active_restart_spawns() == 0 {
            return true;
        }
        let deadline = tokio::time::Instant::now() + max_wait;
        loop {
            if self.active_restart_spawns() == 0 {
                return true;
            }
            if tokio::time::Instant::now() >= deadline {
                return self.active_restart_spawns() == 0;
            }
            tokio::time::sleep(std::time::Duration::from_millis(1)).await;
        }
    }

    /// Current clear-admission generation counter (test inspection).
    #[cfg(test)]
    pub(crate) fn clear_generation(&self) -> u64 {
        self.0.load(Ordering::SeqCst) & Self::CLEAR_GEN_MASK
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
    shutdown: Option<Arc<ShutdownFlag>>,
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

    /// Attach a host shutdown flag; once requested via [`ShutdownFlag::request`],
    /// any in-flight embedded `topic-publish` waits and repeated sends abort
    /// immediately, and `clear-estop` admission races shutdown on the same
    /// atomic word. Allocate a fresh [`ShutdownFlag`] for each new serving
    /// lifecycle.
    pub fn with_shutdown_flag(mut self, shutdown: Arc<ShutdownFlag>) -> Self {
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
    pub fn shutdown_flag(&self) -> Option<Arc<ShutdownFlag>> {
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
        shutdown: Option<Arc<ShutdownFlag>>,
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
        shutdown: Option<Arc<ShutdownFlag>>,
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
    pub(crate) fn with_shutdown_flag(self, flag: Arc<ShutdownFlag>) -> Self {
        match self {
            OpsHost::Daemon { lease, rcpd, .. } => OpsHost::Daemon {
                lease,
                rcpd,
                shutdown: Some(flag),
            },
            other => other,
        }
    }

    /// A clone of the daemon's or embedded teleop host's shutdown flag, if any.
    pub(crate) fn shutdown_flag(&self) -> Option<Arc<ShutdownFlag>> {
        match self {
            OpsHost::Daemon { shutdown, .. } | OpsHost::EmbeddedTeleop { shutdown, .. } => {
                shutdown.clone()
            }
            OpsHost::Embedded => None,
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
            #[cfg(any(test, feature = "test-seam"))]
            before_outbound_drop_for_test: None,
            #[cfg(any(test, feature = "test-seam"))]
            on_rcpd_drain_start_for_test: None,
            #[cfg(any(test, feature = "test-seam"))]
            hold_engage_authz_for_test: None,
            #[cfg(any(test, feature = "test-seam"))]
            before_decode_for_test: None,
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
    #[cfg(any(test, feature = "test-seam"))]
    before_outbound_drop_for_test: Option<(
        tokio::sync::oneshot::Sender<()>,
        tokio::sync::oneshot::Receiver<()>,
    )>,
    #[cfg(any(test, feature = "test-seam"))]
    on_rcpd_drain_start_for_test: Option<tokio::sync::oneshot::Sender<()>>,
    #[cfg(any(test, feature = "test-seam"))]
    hold_engage_authz_for_test: Option<crate::authorizer::EngageAuthzHoldForTest>,
    #[cfg(any(test, feature = "test-seam"))]
    before_decode_for_test: Option<Arc<dyn Fn() + Send + Sync>>,
}

impl BoundPlane {
    /// Notify `started` once `RcpdEstop::shut_down` has published its drain
    /// cutoff and entered the shutdown drain loop.
    #[cfg(any(test, feature = "test-seam"))]
    pub fn with_on_rcpd_drain_start_for_test(
        mut self,
        started: tokio::sync::oneshot::Sender<()>,
    ) -> Self {
        self.on_rcpd_drain_start_for_test = Some(started);
        self
    }

    /// Hold the next `engage-estop` request inside `PairingAuthorizer::authorize`
    /// (before entering `EngageEstopVerb::execute_with_caller`), notifying
    /// `entered` and waiting on `release`.
    #[cfg(any(test, feature = "test-seam"))]
    pub fn with_hold_engage_authz_for_test(
        mut self,
        entered: tokio::sync::oneshot::Sender<()>,
        release: std::sync::mpsc::Receiver<()>,
    ) -> Self {
        self.hold_engage_authz_for_test = Some(Arc::new(Mutex::new(Some((entered, release)))));
        self
    }

    /// Invoke `hook` on the ops session worker immediately after
    /// `protocol::read_frame` returns and before decoding the request frame
    /// (where per-frame admission previously ran).
    #[cfg(any(test, feature = "test-seam"))]
    pub fn with_before_decode_for_test(mut self, hook: Arc<dyn Fn() + Send + Sync>) -> Self {
        self.before_decode_for_test = Some(hook);
        self
    }

    /// Pause `serve()` right after `serve_core` returns, before `drop(outbound)`
    /// and `endpoint.close()`, so tests can observe post-stop act-verb refusal
    /// and working `engage-estop` on already-open connections before QUIC close.
    #[cfg(any(test, feature = "test-seam"))]
    pub fn with_before_outbound_drop_gate_for_test(
        mut self,
        entered: tokio::sync::oneshot::Sender<()>,
        release: tokio::sync::oneshot::Receiver<()>,
    ) -> Self {
        self.before_outbound_drop_for_test = Some((entered, release));
        self
    }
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
    /// an error too. The daemon first cancels its outbound demands still in
    /// flight. The serve drives the close itself for at most 3 s. Access
    /// checks read the wall clock. `shutdown` is dropped as soon as the accept
    /// loop stops, before the shutdown stage runs.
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
            #[cfg(any(test, feature = "test-seam"))]
            before_outbound_drop_for_test,
            #[cfg(any(test, feature = "test-seam"))]
            on_rcpd_drain_start_for_test,
            #[cfg(any(test, feature = "test-seam"))]
            hold_engage_authz_for_test,
            #[cfg(any(test, feature = "test-seam"))]
            before_decode_for_test,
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
                let ops_host = OpsHost::daemon_with_latch(
                    plane.files.estop_latch_file.clone(),
                    RemotedClock::wall(),
                );
                let shutdown_gate = ops_host
                    .estop_lease()
                    .map(crate::act_verbs::DaemonShutdownGate::new)
                    .expect("OpsHost::Daemon always carries an EstopLease");
                let ops_host = ops_host.with_shutdown_flag(shutdown_gate.flag());
                (ops_host, DAEMON_SERVER_NAME, Some(rcp), Some(shutdown_gate))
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
        struct SetShutdownOnDrop(Option<crate::act_verbs::DaemonShutdownGate>);
        impl Drop for SetShutdownOnDrop {
            fn drop(&mut self) {
                if let Some(gate) = &self.0 {
                    gate.try_signal_nonblocking();
                }
            }
        }
        let _outer_shutdown_guard = SetShutdownOnDrop(daemon_shutdown.clone());
        let shutdown_signal = daemon_shutdown.clone();
        let shutdown = async move {
            let _guard = SetShutdownOnDrop(shutdown_signal.clone());
            shutdown.await;
            if let Some(gate) = shutdown_signal {
                let _ = signal_daemon_shutdown(gate).await;
            }
        };
        let (result, teardown) = crate::daemon::serve_core(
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
            #[cfg(any(test, feature = "test-seam"))]
            hold_engage_authz_for_test,
            #[cfg(any(test, feature = "test-seam"))]
            before_decode_for_test,
            shutdown,
        )
        .await;
        if let Some(gate) = daemon_shutdown {
            let _ = signal_daemon_shutdown(gate).await;
        }
        #[cfg(any(test, feature = "test-seam"))]
        if let Some((entered, release)) = before_outbound_drop_for_test {
            let _ = entered.send(());
            let _ = release.await;
        }
        // Local readers settle on this runtime; keep its drivers running while
        // the blocking control threads join, including current-thread hosts.
        let outbound_res = tokio::task::spawn_blocking(move || drop(outbound))
            .await
            .map_err(|_| RemotedError::Config("outbound control shutdown failed".into()));
        // Close the endpoint BEFORE draining `rcpd_estop` so no new
        // `engage-estop` can be accepted on any open connection after the
        // drain begins, while any `engage-estop` accepted during the shutdown
        // stage or before `endpoint.close()` is covered by the drain.
        //
        // The close's first poll, here on the serve task, sends CONNECTION_CLOSE
        // on every connection; the rest waits for peers to acknowledge it. The
        // serve keeps driving that one close until it finishes or the allowance
        // ends, so the daemon, which drops its runtime as soon as the serve
        // returns, never cuts it short sooner. Past the allowance (a peer that
        // died without closing never acknowledges) the same close moves to a
        // task of its own, so a host whose runtime outlives the serve still
        // finishes it; a runtime dropped first ends it and says so.
        let teardown_start = tokio::time::Instant::now();
        let allowance = crate::shutdown::ENDPOINT_CLOSE_ALLOWANCE;
        let finished = close_within(async move { endpoint.close().await }, allowance, || {
            tracing::warn!(
                "cerulion_remoted: endpoint close ended before it finished; its runtime stopped first"
            );
        })
        .await;
        if !finished {
            tracing::warn!(
                allowance_ms = allowance.as_millis() as u64,
                "cerulion_remoted: endpoint close did not finish within its allowance; \
                 returning while it continues on its own task until the runtime stops"
            );
        }
        if let Some(teardown) = teardown {
            #[cfg(any(test, feature = "test-seam"))]
            if let Some(started) = on_rcpd_drain_start_for_test {
                teardown.set_on_rcpd_drain_start_for_test(started);
            }
            // Embedded hosts (e.g. Android `Hosted::stop`) carry a 5 s total
            // stop budget; cap `endpoint.close() + EngageInFlight::drain` at
            // 4 s so 1 s headroom remains for poller stop, ops drop, and
            // runtime teardown without shortening the daemon's 5 s rcpd budget.
            const EMBEDDED_TEARDOWN_BUDGET: std::time::Duration = std::time::Duration::from_secs(4);
            let embedded_drain_bound = EMBEDDED_TEARDOWN_BUDGET
                .saturating_sub(teardown_start.elapsed())
                .min(crate::rcp::OPS_ESTOP_SHUTDOWN_DRAIN);
            teardown
                .finish_with_embedded_drain_bound(embedded_drain_bound)
                .await;
        }
        outbound_res?;
        result
    }
}

/// Set the daemon shutdown flag synchronously and wait asynchronously for any
/// single in-flight send holding the lease lock (up to `SHUTDOWN_LOCK_BOUND`)
/// and any admitted `restart` `Command::spawn()` guard (up to
/// `RESTART_SPAWN_SETTLE_BOUND`, 2 s), without touching Tokio's blocking pool.
///
/// Callers (`BoundPlane::serve`) do not abort teardown when this returns
/// `false`: if a spawn guard remains held past 2 s, the single
/// `tracing::error!` emitted by `DaemonShutdownGate` is the runtime record
/// that spawn-before-teardown ordering could not be guaranteed, and teardown
/// continues inside `DEFAULT_HARD_EXIT`.
async fn signal_daemon_shutdown(gate: crate::act_verbs::DaemonShutdownGate) -> bool {
    gate.signal_async().await
}

/// Drive `close` on the calling task for at most `allowance`; true when it
/// finished in time. Past the allowance the same close, with the progress it
/// made, moves to a task of its own and keeps running for as long as the
/// runtime does; `unfinished` runs if the runtime drops that task first.
pub(crate) async fn close_within(
    close: impl std::future::Future<Output = ()> + Send + 'static,
    allowance: std::time::Duration,
    unfinished: impl FnOnce() + Send + 'static,
) -> bool {
    // hot-path-alloc-ok: one pinned close at shutdown, so the timeout below
    // borrows it and can hand the same future on.
    let mut close = Box::pin(close);
    if tokio::time::timeout(allowance, &mut close).await.is_ok() {
        return true;
    }
    let notice = UnlessFinished(Some(unfinished));
    drop(tokio::spawn(async move {
        close.await;
        notice.finished();
    }));
    false
}

/// Runs its callback when dropped before the work it watches cleared it.
struct UnlessFinished<F: FnOnce()>(Option<F>);

impl<F: FnOnce()> UnlessFinished<F> {
    fn finished(mut self) {
        self.0 = None;
    }
}

impl<F: FnOnce()> Drop for UnlessFinished<F> {
    fn drop(&mut self) {
        if let Some(unfinished) = self.0.take() {
            unfinished();
        }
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

    /// A close that ends within its allowance finishes on the calling task and
    /// never runs its notice, whether it is ready at once or after it waited.
    #[tokio::test]
    async fn a_close_that_ends_in_time_finishes_on_the_calling_task() {
        const ALLOWANCE: Duration = Duration::from_secs(10);
        let (noticed_tx, noticed) = std::sync::mpsc::channel::<&str>();
        let notice = |what: &'static str| {
            let noticed = noticed_tx.clone();
            move || noticed.send(what).unwrap()
        };
        assert!(close_within(async {}, ALLOWANCE, notice("ready")).await);
        let (release, released) = tokio::sync::oneshot::channel::<()>();
        let waited = async move {
            let _ = released.await;
        };
        let waiting = tokio::spawn(close_within(waited, ALLOWANCE, notice("waited")));
        release.send(()).unwrap();
        assert!(
            waiting.await.unwrap(),
            "the close finished within its allowance"
        );
        drop(noticed_tx);
        assert!(
            noticed.iter().next().is_none(),
            "no notice for a finished close"
        );
    }

    /// Past its allowance the close returns false at the allowance and the same
    /// close, not a new one, runs on to its end on a task of its own.
    #[tokio::test]
    async fn a_close_past_its_allowance_moves_on_and_keeps_its_progress() {
        const ALLOWANCE: Duration = Duration::from_millis(50);
        const STEP: Duration = Duration::from_secs(10);
        let (noticed_tx, noticed) = std::sync::mpsc::channel::<&str>();
        let (started_tx, started) = std::sync::mpsc::channel();
        let (release, released) = tokio::sync::oneshot::channel::<()>();
        let (ended_tx, ended) = tokio::sync::oneshot::channel();
        let close = async move {
            // Runs once per close future: a restarted close would start twice.
            started_tx.send(()).unwrap();
            let _ = released.await;
            let _ = ended_tx.send(());
        };
        let finished = tokio::time::timeout(
            STEP,
            close_within(close, ALLOWANCE, move || noticed_tx.send("late").unwrap()),
        )
        .await
        .expect("the wait returns at its allowance");
        assert!(!finished, "an unfinished close reports false");
        release.send(()).unwrap();
        tokio::time::timeout(STEP, ended)
            .await
            .expect("the close kept running past its allowance")
            .expect("the close ran to its end");
        assert_eq!(started.try_iter().count(), 1, "the same close ran on");
        assert!(
            noticed.recv_timeout(STEP).is_err(),
            "a finished close runs no notice"
        );
    }

    /// A close still running past its allowance keeps running while its
    /// runtime does; dropping the runtime, as the daemon does as soon as the
    /// serve returns, ends it and runs its notice.
    #[test]
    fn dropping_the_runtime_ends_a_handed_on_close_and_runs_its_notice() {
        const ALLOWANCE: Duration = Duration::from_millis(50);
        const STEP: Duration = Duration::from_secs(10);
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap();
        let (noticed_tx, noticed) = std::sync::mpsc::channel::<&str>();
        let (beat_tx, beats) = std::sync::mpsc::channel();
        let stalled = async move {
            loop {
                if beat_tx.send(()).is_err() {
                    break;
                }
                tokio::time::sleep(ALLOWANCE).await;
            }
        };
        let notice = noticed_tx.clone();
        assert!(!runtime.block_on(close_within(stalled, ALLOWANCE, move || {
            notice.send("stalled").unwrap()
        })));
        let notice = noticed_tx.clone();
        assert!(runtime.block_on(close_within(async {}, ALLOWANCE, move || {
            notice.send("finished").unwrap()
        })));
        let beaten = beats.try_iter().count();
        beats
            .recv_timeout(STEP)
            .expect("the stalled close keeps running after the wait returned");
        assert!(
            beaten >= 1,
            "the stalled close ran on the calling task first"
        );
        assert!(noticed.try_recv().is_err(), "nothing ended yet");

        drop(runtime);
        drop(noticed_tx);
        assert_eq!(
            noticed.recv_timeout(STEP),
            Ok("stalled"),
            "dropping the runtime ends the stalled close and runs its notice"
        );
        assert!(
            noticed.recv_timeout(STEP).is_err(),
            "a finished close runs no notice"
        );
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

    #[tokio::test]
    async fn ops_host_daemon_preserves_shutdown_flag_through_with_rcpd_estop() {
        let dir = tempfile::tempdir().unwrap();
        let flag = Arc::new(ShutdownFlag::new());
        let link = RcpLink::under(dir.path());
        let store = TrustStore::provision(
            cerulion_pairing::format::RobotId([5u8; 32]),
            cerulion_pairing::format::PublicKey([1u8; 32]),
            cerulion_pairing::format::RootSet::new(
                vec![cerulion_pairing::format::PublicKey([2u8; 32])],
                1,
            )
            .unwrap(),
            &[3u8; 16],
            0,
        )
        .unwrap();
        let shared = SharedTrust::new(store, DeviceAccountIndex::new(), vec![4u8; 32]);
        let host = OpsHost::daemon()
            .with_shutdown_flag(Arc::clone(&flag))
            .with_rcpd_estop(Some(&link), &shared);
        let OpsHost::Daemon {
            shutdown: Some(wired),
            ..
        } = host
        else {
            panic!("OpsHost::Daemon must retain its shutdown flag after with_rcpd_estop");
        };
        assert!(Arc::ptr_eq(&wired, &flag));
    }

    #[test]
    fn signal_daemon_shutdown_finishes_within_bound_without_blocking_pool_or_second_wait() {
        use std::future::Future as _;

        use cerud::verbs::VerbHandler as _;

        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .max_blocking_threads(1)
            .build()
            .unwrap();
        runtime.block_on(async {
            // Saturate the single blocking worker so any task queued on the
            // blocking pool cannot run until the test explicitly releases it.
            let (blocker_started_tx, blocker_started_rx) = tokio::sync::oneshot::channel();
            let (release_blocker_tx, release_blocker_rx) = std::sync::mpsc::channel::<()>();
            let blocker = tokio::task::spawn_blocking(move || {
                let _ = blocker_started_tx.send(());
                let _ = release_blocker_rx.recv();
            });
            blocker_started_rx.await.unwrap();

            let waker = std::task::Waker::noop();
            let mut cx = std::task::Context::from_waker(waker);

            // 1. Uncontended lease lock + saturated blocking pool: commits
            // inline on the first poll without touching the blocking pool.
            let uncontended_lease =
                EstopLease::new(Arc::new(Mutex::new(ControlLease::with_default_window())));
            let uncontended_gate = crate::act_verbs::DaemonShutdownGate::new(uncontended_lease);
            let uncontended_flag = uncontended_gate.flag();
            let mut fast_fut = std::pin::pin!(signal_daemon_shutdown(uncontended_gate.clone()));
            assert!(
                matches!(
                    fast_fut.as_mut().poll(&mut cx),
                    std::task::Poll::Ready(true)
                ),
                "uncontended shutdown must commit synchronously without the blocking pool"
            );
            assert!(uncontended_flag.is_requested());
            assert!(uncontended_gate.is_committed());

            // 2. In-flight send releases lease.lock() while the blocking pool
            // stays saturated: flag is set synchronously on first poll, new
            // act verbs refuse immediately, and the shutdown future commits
            // cleanly while the blocking worker is still occupied.
            let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::with_default_window())));
            let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());
            let flag = gate.flag();
            let held = lease.lock().unwrap();

            let mut signal_fut = std::pin::pin!(signal_daemon_shutdown(gate.clone()));
            assert!(
                signal_fut.as_mut().poll(&mut cx).is_pending(),
                "commit must wait while an in-flight send holds lease.lock()"
            );
            assert!(
                flag.is_requested(),
                "shutdown flag must be set synchronously on first poll"
            );
            assert!(
                !gate.is_committed(),
                "commit must not finish while the in-flight send still holds lease.lock()"
            );

            drop(held);
            let committed = tokio::time::timeout(Duration::from_secs(2), signal_fut)
                .await
                .expect("shutdown future must finish while the blocking pool is still saturated");
            assert!(committed);
            assert!(gate.is_committed());

            let pub_verb = crate::act_verbs::TopicPublishVerb::new(lease.clone())
                .with_shutdown_flag(Arc::clone(&flag));
            let pub_err = pub_verb
                .execute(&serde_json::json!({
                    "topic": "/saturated_pool/pub",
                    "type": "std_msgs/msg/String",
                    "message": "{\"data\": \"blocked\"}",
                }))
                .expect_err("topic-publish must refuse once shutdown is requested");
            assert!(
                pub_err
                    .to_string()
                    .contains("the host is shutting down; refusing topic-publish"),
                "unexpected error: {pub_err}"
            );
            let svc_verb = crate::act_verbs::ServiceCallVerb::new(lease.clone())
                .with_shutdown_flag(Arc::clone(&flag));
            let svc_err = svc_verb
                .execute(&serde_json::json!({
                    "service": "/saturated_pool/srv",
                    "type": "std_srvs/srv/Trigger",
                    "request": "{}",
                }))
                .expect_err("service-call must refuse once shutdown is requested");
            assert!(
                svc_err
                    .to_string()
                    .contains("the host is shutting down; refusing service-call"),
                "unexpected error: {svc_err}"
            );

            // 3. Lease lock held past the 250 ms bound by a simulated in-flight
            // send thread while the blocking pool stays saturated: first call
            // finishes within the bound (never stalling on the blocking pool),
            // and the exit-path second call shares the same deadline without
            // adding a second full wait.
            let stalled_lease =
                EstopLease::new(Arc::new(Mutex::new(ControlLease::with_default_window())));
            let stalled_gate = crate::act_verbs::DaemonShutdownGate::new(stalled_lease.clone());
            let stalled_flag = stalled_gate.flag();
            let (locked_tx, locked_rx) = tokio::sync::oneshot::channel();
            let (release_lock_tx, release_lock_rx) = std::sync::mpsc::channel::<()>();
            let lock_holder = {
                let stalled_lease = stalled_lease.clone();
                std::thread::spawn(move || {
                    let _held = stalled_lease.lock().unwrap();
                    let _ = locked_tx.send(());
                    let _ = release_lock_rx.recv();
                })
            };
            locked_rx.await.unwrap();

            let first_started = Instant::now();
            let first_committed = tokio::time::timeout(
                Duration::from_secs(2),
                signal_daemon_shutdown(stalled_gate.clone()),
            )
            .await
            .expect(
                "first shutdown wait must finish within bound while blocking pool is saturated",
            );
            let first_elapsed = first_started.elapsed();
            assert!(!first_committed);
            assert!(stalled_flag.is_requested());
            assert!(!stalled_gate.is_committed());
            assert!(
                first_elapsed >= Duration::from_millis(200),
                "first wait should respect the 250 ms bound before giving up, got {first_elapsed:?}"
            );
            assert!(
                first_elapsed < Duration::from_secs(1),
                "first wait must stay bounded, took {first_elapsed:?}"
            );

            // Exit path after serve_core returns must NOT start a second 250 ms wait.
            let exit_started = Instant::now();
            let exit_committed = tokio::time::timeout(
                Duration::from_secs(2),
                signal_daemon_shutdown(stalled_gate.clone()),
            )
            .await
            .expect("exit path must return immediately once the shared deadline elapsed");
            let exit_elapsed = exit_started.elapsed();
            assert!(!exit_committed);
            assert!(
                exit_elapsed < Duration::from_millis(100),
                "exit path must not add a second full wait, took {exit_elapsed:?}"
            );

            // Once the stalled lock frees, a subsequent signal commits and e-stop works.
            release_lock_tx.send(()).unwrap();
            lock_holder.join().unwrap();
            assert!(signal_daemon_shutdown(stalled_gate.clone()).await);
            assert!(stalled_gate.is_committed());
            let _ = stalled_lease.engage_in_memory("operator-during-shutdown");
            assert!(stalled_lease.holds());

            // Release the blocking worker only after every shutdown wait finished.
            release_blocker_tx.send(()).unwrap();
            blocker.await.unwrap();
        });
    }
}
