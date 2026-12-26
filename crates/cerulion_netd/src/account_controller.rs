// SPDX-License-Identifier: AGPL-3.0-only
//! One account-bound WAN plane alongside the existing LAN mirror manager.
//!
//! Membership is installed locally; listing never opens an endpoint. Every WAN
//! operation checks the current login transaction, and replies are fenced again
//! after I/O. Route pins live separately from the query mutex so a slow robot
//! cannot block LAN routing. Pins survive until daemon registry retirement.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, TryLockError};
use std::time::{Duration, Instant};

use cerulion_core::transport::cerulion_q::{CatalogReply, SchemaReply};
use cerulion_core::transport::demand_authorizer::DemandAuthorizer;
use cerulion_core::transport::TransportManager;
use cerulion_link::EndpointId;

use crate::account_access::{self, AccountSnapshot};
use crate::identity_snapshot::{self, IdentitySnapshot, SnapshotError};
use crate::iroh_plane::IrohMirrorPlane;
use crate::mirror::{GatewayMirrorPlane, MirrorPlane};
use crate::registry::{DemandRegistry, TopicKey};
use crate::wan::{WanRegistry, WanRobot};

mod discovery;
mod operations;

use crate::account_access::{CONTROLLER_BUSY as BUSY, IDENTITY_BUSY};
const NEED_INSTALL: &str = "account robot identity changed; refresh the account robot list";
const NETWORK_OFF: &str = "WAN access is disabled by CERULION_NETD_NETWORK=off";
const QUERY_BUDGET: Duration = Duration::from_millis(account_access::MAX_PROBE_BUDGET_MS);
const BUSY_GRACE: Duration = Duration::from_secs(5);
// A first-use caller waits a transient refusal out rather than passing it on, so
// its patience must cover however long this daemon is willing to stay busy.
// Raising the grace without raising the wait would put a caller back in the
// position of being told to retry a condition this daemon still calls normal.
const _: () = assert!(
    crate::account_access::TRANSIENT_BUSY_WAIT.as_millis() >= BUSY_GRACE.as_millis(),
    "the client's transient-busy wait must cover this daemon's busy grace"
);

/// Resolved production posture, with explicit paths and optional trusted direct
/// evidence for controlled deployments. No hostname supplies identity evidence.
pub struct AccountControllerConfig {
    /// Existing login configuration home; absence refuses account installation.
    pub config_home: Option<PathBuf>,
    /// Resolved network configuration; false prevents every WAN network operation.
    pub network_enabled: bool,
    /// A machine serving LISTEN owns its endpoint in remoted, not another client.
    pub serving_gateway: bool,
    /// Shared revocation cache directory for the current login identity.
    pub epoch_dir: Option<PathBuf>,
    /// Addresses are valid only for this exact robot id and endpoint key pair.
    pub trusted_direct: HashMap<([u8; 32], [u8; 32]), Vec<SocketAddr>>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Route {
    Lan,
    Wan,
}

#[derive(Clone, Copy)]
struct Pin {
    route: Route,
    schema_hash: u64,
    live: bool,
}

const RESTORATION_BUDGET: Duration = Duration::from_secs(5);
/// How long a serving start waits for a controller state held by another
/// operation before it cancels its live WAN pins. It covers the short holders
/// (demand admission, a release, an identity refresh apply) and stops well short
/// of the metadata I/O that holds the state for seconds, so the new child is
/// supervised promptly either way.
const RESTORATION_LOCK_GRACE: Duration = Duration::from_millis(250);
/// The first pause between attempts on a held state; each later pause doubles up
/// to [`RESTORATION_LOCK_MAX_PAUSE`], so a short holder is met within about a
/// millisecond and a holder that outlasts the grace costs a few wakes.
const RESTORATION_LOCK_FIRST_PAUSE: Duration = Duration::from_millis(1);
const RESTORATION_LOCK_MAX_PAUSE: Duration = Duration::from_millis(64);
const _: () = assert!(
    RESTORATION_LOCK_GRACE.as_millis() < RESTORATION_BUDGET.as_millis(),
    "the wait for the state is spent from the restoration budget"
);

fn restoration_time_left(deadline: Instant, now: Instant) -> Option<Duration> {
    deadline
        .checked_duration_since(now)
        .filter(|left| !left.is_zero())
}

/// A local Sync owns no readers. Leave time to reconnect if it never answers,
/// but give a slow responder longer after an attempt spends its allowance.
struct RestorationSyncBudget {
    deadline: Instant,
    allowance: Duration,
}

impl RestorationSyncBudget {
    fn new(deadline: Instant) -> Self {
        Self {
            deadline,
            allowance: Duration::from_secs(1),
        }
    }

    fn attempt_deadline(&self, now: Instant) -> Instant {
        self.deadline.min(now + self.allowance)
    }

    fn retry_after(&mut self, attempt_deadline: Instant, now: Instant) -> bool {
        if now >= self.deadline {
            return false;
        }
        if now >= attempt_deadline {
            self.allowance = (self.allowance * 2).min(RESTORATION_BUDGET);
        }
        true
    }
}

struct State {
    serving_gateway: bool,
    registry: Arc<WanRegistry>,
    plane: Option<IrohMirrorPlane>,
    account_mode: bool,
    identity: Option<IdentitySnapshot>,
    /// Advances on every write of `identity`, so a load taken with the state
    /// unlocked can tell that the installed identity was replaced meanwhile,
    /// even when it was replaced back to the same content.
    identity_generation: u64,
    snapshot: Option<AccountSnapshot>,
    catalogs: HashMap<[u8; 32], CatalogReply>,
    pending_all: bool,
    pending_robots: BTreeSet<String>,
    pending_restores: BTreeSet<TopicKey>,
    handover: Option<Vec<(TopicKey, u64)>>,
    busy_since: Option<Instant>,
}

/// Owns at most one outgoing endpoint. This type never exposes its device seed.
pub struct AccountWanController {
    lan: GatewayMirrorPlane,
    manager: Arc<TransportManager>,
    authorizer: Arc<dyn DemandAuthorizer>,
    config: AccountControllerConfig,
    manual: HashMap<String, WanRobot>,
    paired: Mutex<HashMap<String, WanRobot>>,
    pins: Mutex<BTreeMap<TopicKey, Pin>>,
    state: Mutex<State>,
    restoration_contentions: AtomicU64,
    restoration_busy_cancellations: AtomicU64,
}

impl AccountWanController {
    /// Construct without an Iroh runtime, endpoint, login read or network request.
    pub fn new(
        manager: Arc<TransportManager>,
        manual: WanRegistry,
        authorizer: Arc<dyn DemandAuthorizer>,
        config: AccountControllerConfig,
    ) -> Result<Self, String> {
        let robots = manual.membership_snapshot()?;
        if robots
            .keys()
            .any(|name| name.is_empty() || name.trim() != name)
        {
            return Err("manual WAN robot names must be nonempty canonical identifiers".into());
        }
        if robots.keys().any(|name| {
            name.trim()
                .starts_with(account_access::ACCOUNT_ROUTE_PREFIX)
        }) {
            return Err("manual WAN robot names cannot use the reserved account: prefix".into());
        }
        let serving_gateway = config.serving_gateway;
        Ok(Self {
            lan: GatewayMirrorPlane::new(Arc::clone(&manager)),
            manager,
            authorizer,
            config,
            manual: robots,
            paired: Mutex::new(HashMap::new()),
            pins: Mutex::new(BTreeMap::new()),
            state: Mutex::new(State {
                serving_gateway,
                registry: Arc::new(manual),
                plane: None,
                account_mode: false,
                identity: None,
                identity_generation: 0,
                snapshot: None,
                catalogs: HashMap::new(),
                pending_all: false,
                pending_robots: BTreeSet::new(),
                pending_restores: BTreeSet::new(),
                handover: None,
                busy_since: None,
            }),
            restoration_contentions: AtomicU64::new(0),
            restoration_busy_cancellations: AtomicU64::new(0),
        })
    }

    /// Observable state (Principle #3): serving starts that found the controller
    /// state held by another operation when they came to restore outbound readers.
    pub fn restoration_contentions(&self) -> u64 {
        self.restoration_contentions.load(Ordering::Relaxed)
    }

    /// Observable state (Principle #3): serving starts that cancelled their live
    /// outbound WAN pins, and returned an error naming the first, because the
    /// controller state stayed held by another operation.
    pub fn restoration_busy_cancellations(&self) -> u64 {
        self.restoration_busy_cancellations.load(Ordering::Relaxed)
    }

    fn state(&self) -> Result<MutexGuard<'_, State>, String> {
        self.state.try_lock().map_err(|error| match error {
            TryLockError::WouldBlock => BUSY.into(),
            TryLockError::Poisoned(_) => "account robot controller state is poisoned".into(),
        })
    }

    fn pins(&self) -> Result<MutexGuard<'_, BTreeMap<TopicKey, Pin>>, String> {
        self.pins
            .lock()
            .map_err(|_| "account robot route state is poisoned".into())
    }

    fn route(&self, key: &TopicKey) -> Result<Route, String> {
        // Parse before looking up a pin: malformed reserved identities never fall
        // through to LAN, including before an account snapshot has been installed.
        let account = account_access::parse_robot_route(&key.robot)?.is_some();
        if let Some(route) = self.pins()?.get(key) {
            return Ok(route.route);
        }
        Ok(
            if account
                || self.manual.contains_key(&key.robot)
                || self
                    .paired
                    .lock()
                    .map_err(|_| "paired robot state is poisoned")?
                    .contains_key(&key.robot)
            {
                Route::Wan
            } else {
                Route::Lan
            },
        )
    }

    fn network_allowed(&self) -> Result<(), String> {
        if !self.config.network_enabled {
            return Err(NETWORK_OFF.into());
        }
        Ok(())
    }

    fn read_identity(&self) -> Result<IdentitySnapshot, SnapshotError> {
        let home = self
            .config
            .config_home
            .as_deref()
            .ok_or(SnapshotError::NoConfigHome)?;
        identity_snapshot::load_at(home)
    }

    fn ensure_plane<'a>(&self, state: &'a mut State) -> Result<&'a IrohMirrorPlane, String> {
        self.ensure_plane_inner(state, false)
    }

    /// Like [`Self::ensure_plane`], for read-only queries (discovery, paired
    /// metadata) that never register a demand mirror. They may open the plane
    /// while pinned WAN mirrors still await daemon registry retirement: the
    /// pending keys and `pending_all` stay set, so the next demand or refresh,
    /// which holds the registry, still retires them before any mirror is reused.
    fn ensure_query_plane<'a>(&self, state: &'a mut State) -> Result<&'a IrohMirrorPlane, String> {
        self.ensure_plane_inner(state, true)
    }

    fn ensure_plane_inner<'a>(
        &self,
        state: &'a mut State,
        query_only: bool,
    ) -> Result<&'a IrohMirrorPlane, String> {
        self.network_allowed()?;
        if state.pending_all
            || !state.pending_robots.is_empty()
            || !state.pending_restores.is_empty()
        {
            // Retirement only touches the daemon registry for keys that have a
            // WAN pin. With no such pin there is nothing to retire, so a path
            // that has no registry (discovery, metadata, mirror ensure) can
            // finish it here instead of failing until the next demand.
            if !self.pending_keys(state)?.is_empty() {
                if !query_only {
                    return Err("previous WAN mirrors are awaiting registry retirement".into());
                }
            } else {
                state.pending_all = false;
                state.pending_robots.clear();
                state.pending_restores.clear();
            }
        }
        if state.account_mode && state.identity.is_none() {
            return Err(NEED_INSTALL.into());
        }
        if state.plane.is_none() {
            let plane = if state.serving_gateway {
                let root = cerulion_discovery::robot_state::resolve()
                    .ok_or("owned remote endpoint state root is unavailable")?;
                IrohMirrorPlane::new_shared(
                    Arc::clone(&self.manager),
                    Arc::clone(&state.registry),
                    crate::shared_endpoint::socket_path(&root),
                )?
            } else {
                IrohMirrorPlane::new(Arc::clone(&self.manager), Arc::clone(&state.registry))?
            };
            state.plane = Some(plane.with_authorizer(Arc::clone(&self.authorizer)));
        }
        state
            .plane
            .as_ref()
            .ok_or_else(|| "WAN plane was not constructed".into())
    }

    fn invalidate(state: &mut State) -> Result<(), String> {
        state.pending_all = true;
        state.pending_robots.clear();
        state.pending_restores.clear();
        state.handover = None;
        Self::set_identity(state, None);
        state.snapshot = None;
        state.catalogs.clear();
        match state.plane.take() {
            Some(plane) => plane.invalidate_account(),
            None => state.registry.replace_owner_certificate(None),
        }
    }

    fn pending_keys(&self, state: &State) -> Result<BTreeSet<TopicKey>, String> {
        Ok(self
            .pins()?
            .iter()
            .filter(|(key, route)| {
                route.route == Route::Wan
                    && (state.pending_all
                        || state.pending_robots.contains(&key.robot)
                        || state.pending_restores.contains(*key)
                        || !route.live)
            })
            .map(|(key, _)| key.clone())
            .collect())
    }

    fn retire_pending(
        &self,
        state: &mut State,
        registry: &mut DemandRegistry,
    ) -> Result<(), String> {
        if state
            .plane
            .as_ref()
            .is_some_and(|plane| plane.take_shared_transport_loss())
        {
            state.pending_all = true;
        }
        let mut keys = self.pending_keys(state)?;
        if keys.iter().any(|key| registry.is_tearing(key)) {
            return Err("previous WAN mirrors are still being retired; retry the operation".into());
        }
        // Failed restorations own no reader. Full transport loss already closed
        // readers; neither case needs a Release ack before notifying holders.
        if !state.pending_all {
            if let Some(plane) = &state.plane {
                for key in &keys {
                    if state.pending_robots.contains(&key.robot)
                        || state.pending_restores.contains(key)
                        || state
                            .handover
                            .as_ref()
                            .is_some_and(|readers| readers.iter().any(|(reader, _)| reader == key))
                    {
                        // Failed or unattempted restorations have no admitted reader.
                        // A transport failure instead fences the complete connection.
                        continue;
                    }
                    if plane.release_mirror(key) == crate::mirror::MirrorRelease::Lingering {
                        if plane.take_shared_transport_loss() {
                            state.pending_all = true;
                            break;
                        }
                        return Err(
                            "previous WAN reader could not be retired; retry the operation".into(),
                        );
                    }
                }
            }
        }
        if state.pending_all {
            keys = self.pending_keys(state)?;
        }
        registry.invalidate_mirrors(&keys).map_err(|_| {
            "previous WAN mirrors are still being retired; retry the operation".to_owned()
        })?;
        let mut pins = self.pins()?;
        for key in keys {
            pins.remove(&key);
        }
        if state.handover.as_ref().is_some_and(|readers| {
            readers
                .iter()
                .all(|(key, _)| !pins.get(key).is_some_and(|pin| pin.live))
        }) {
            // A canceled transition must not leave future re-demands busy forever.
            state.handover = None;
        }
        state.pending_all = false;
        state.pending_robots.clear();
        state.pending_restores.clear();
        Ok(())
    }

    /// Whether the config dir holding the machine key at KEY_FILE has a rotation
    /// journal in the replaced phase and no publishing marker, so login can still
    /// roll the rotation back to the old key.
    fn replaced_rotation_can_roll_back(key_file: &std::path::Path) -> Result<bool, String> {
        let Some(parent) = key_file.parent() else {
            return Ok(false);
        };
        let identity_dir = if parent.file_name().is_some_and(|n| n == "identity") {
            parent.to_path_buf()
        } else {
            parent.join("identity")
        };
        // Same bounded, nonblocking, no-follow read the desk seed reader uses
        // for rotation markers, so a FIFO journal cannot block the daemon.
        let state = match cerulion_wireclient::config::read_rotation_marker_bytes(
            &identity_dir.join("device.key.rotation"),
        ) {
            Ok(Some(bytes)) => bytes,
            Ok(None) => return Ok(false),
            Err(error) => {
                return Err(format!(
                    "checking machine key rotation state ({}): {error}",
                    identity_dir.join("device.key.rotation").display()
                ))
            }
        };
        if state.trim_ascii() != b"replaced" {
            return Ok(false);
        }
        Ok(std::fs::symlink_metadata(identity_dir.join("device.key.rotation.publishing")).is_err())
    }

    fn sync_identity(&self, state: &mut State) -> Result<(), String> {
        if !state.account_mode {
            if let Some(key_file) = state
                .registry
                .desk_paths()
                .and_then(|inputs| inputs.key_file.as_deref())
            {
                let seed = cerulion_wireclient::config::resolve_desk_seed(Some(key_file))
                    .map_err(|error| format!("desk identity unavailable: {error}"))?;
                // A replaced rotation can still roll back until login records
                // that it is publishing. Keep the installed key until then.
                if state.registry.desk_seed() != seed
                    && Self::replaced_rotation_can_roll_back(key_file)?
                {
                    return Ok(());
                }
                if state.registry.desk_seed() != seed {
                    Self::invalidate(state)?;
                    state.registry = Arc::new(state.registry.with_reloaded_seed(seed)?);
                }
            }
            return Ok(());
        }
        let current = self.read_identity();
        Self::apply_identity(state, current)
    }

    /// Compare a loaded identity with the installed one and apply it: a changed
    /// account or device key invalidates, a renewed proof replaces the owner
    /// certificate, and an unchanged stamp is a no-op.
    fn apply_identity(
        state: &mut State,
        current: Result<IdentitySnapshot, SnapshotError>,
    ) -> Result<(), String> {
        let current = match current {
            Ok(current) => current,
            Err(SnapshotError::Busy) => return Err(IDENTITY_BUSY.into()),
            Err(_) => {
                Self::invalidate(state)?;
                return Err(NEED_INSTALL.into());
            }
        };
        let Some(previous) = state.identity.as_ref() else {
            return Err(NEED_INSTALL.into());
        };
        if !same_identity(previous, &current) {
            Self::invalidate(state)?;
            return Err(NEED_INSTALL.into());
        }
        if previous.stamp() != current.stamp() {
            state
                .registry
                .replace_owner_certificate(current.owner_chain().cloned().map(Arc::new))?;
            Self::set_identity(state, Some(current));
            state.catalogs.clear();
        }
        Ok(())
    }

    /// Write the installed identity and advance its generation.
    fn set_identity(state: &mut State, identity: Option<IdentitySnapshot>) {
        state.identity = identity;
        state.identity_generation = state.identity_generation.wrapping_add(1);
    }

    fn fence_reply(
        &self,
        state: &mut State,
        before: &crate::identity_snapshot::IdentityStamp,
    ) -> Result<(), String> {
        self.sync_identity(state)?;
        if state
            .identity
            .as_ref()
            .is_none_or(|identity| identity.stamp() != before)
        {
            return Err("login proof changed during the operation; retry the operation".into());
        }
        Ok(())
    }

    fn membership(&self, snapshot: &AccountSnapshot) -> Result<HashMap<String, WanRobot>, String> {
        let mut robots = self.manual.clone();
        robots.extend(
            self.paired
                .lock()
                .map_err(|_| "paired robot state is poisoned")?
                .clone(),
        );
        for robot in &snapshot.robots {
            if let Some(key) = robot.endpoint_key {
                let eid = EndpointId::from_bytes(&key)
                    .map_err(|_| "account robot has an invalid endpoint key".to_owned())?;
                let direct_addrs = self
                    .config
                    .trusted_direct
                    .get(&(robot.robot_id, key))
                    .cloned()
                    .unwrap_or_default();
                robots.insert(
                    account_access::robot_route(&robot.robot_id),
                    WanRobot { eid, direct_addrs },
                );
            }
        }
        Ok(robots)
    }

    fn install(
        &self,
        snapshot: &AccountSnapshot,
        registry: &mut DemandRegistry,
    ) -> Result<(), String> {
        snapshot.validate()?;
        let identity = self.read_identity().map_err(|error| {
            if error == SnapshotError::Busy {
                IDENTITY_BUSY
            } else {
                NEED_INSTALL
            }
            .to_owned()
        })?;
        if snapshot.auth_account_id != identity.auth_account_id()
            || snapshot.pairing_account_id != identity.account().0
            || snapshot.device_key != identity.device_key().0
            || snapshot.owner_chain.as_deref() != identity.owner_chain_wire()
        {
            return Err("account robot snapshot does not match the current local login".into());
        }
        let robots = self.membership(snapshot)?;
        let mut state = self.state()?;
        self.retire_pending(&mut state, registry)?;
        let unchanged_identity = state
            .identity
            .as_ref()
            .is_some_and(|old| same_identity(old, &identity));
        if !unchanged_identity {
            state.account_mode = true;
            Self::invalidate(&mut state)?;
            self.retire_pending(&mut state, registry)?;
            state.registry = Arc::new(identity.wan_registry(
                robots,
                state.registry.relay().clone(),
                self.config.epoch_dir.clone(),
            )?);
        } else {
            let old = state.registry.membership_snapshot()?;
            let changed: BTreeSet<_> = old
                .iter()
                .filter(|(name, peer)| robots.get(*name).is_none_or(|next| next.eid != peer.eid))
                .map(|(name, _)| name.clone())
                .collect();
            let keys: BTreeSet<_> = self
                .pins()?
                .iter()
                .filter(|(key, route)| route.route == Route::Wan && changed.contains(&key.robot))
                .map(|(key, _)| key.clone())
                .collect();
            if keys.iter().any(|key| registry.is_tearing(key)) {
                return Err(
                    "affected WAN mirrors are still being retired; retry the account refresh"
                        .into(),
                );
            }
            let updated = if let Some(plane) = state.plane.as_ref() {
                plane.update_membership(robots).map(|_| ())
            } else {
                state.registry.replace_membership(robots)
            };
            if let Err(error) = updated {
                let _cleanup = Self::invalidate(&mut state);
                let _retirement = self.retire_pending(&mut state, registry);
                return Err(error);
            }
            registry
                .invalidate_mirrors(&keys)
                .map_err(|_| "WAN retirement changed during account refresh".to_owned())?;
            {
                let mut pins = self.pins()?;
                for key in keys {
                    pins.remove(&key);
                }
            }
            state
                .registry
                .replace_owner_certificate(identity.owner_chain().cloned().map(Arc::new))?;
        }
        state.account_mode = true;
        Self::set_identity(&mut state, Some(identity));
        state.snapshot = Some(snapshot.clone());
        state.catalogs.clear();
        state.busy_since = None;
        // The local transaction may have changed while old mirrors were closed.
        // Refuse publication and close this plane if that happened.
        let stamp = state.identity.as_ref().ok_or(NEED_INSTALL)?.stamp().clone();
        self.fence_reply(&mut state, &stamp)
    }

    /// The periodic identity check. The identity files are read and decoded with
    /// the state unlocked; the state is held only to retire pending keys and to
    /// compare and apply the loaded identity.
    fn refresh(&self, registry: &mut DemandRegistry) -> Result<(), String> {
        let Some(loaded_at) = self.refresh_start(registry)? else {
            return Ok(());
        };
        let current = self.read_identity();
        self.refresh_apply(registry, loaded_at, current)
    }

    /// Retire pending keys and return the installed identity's generation, or
    /// `None` outside account mode.
    fn refresh_start(&self, registry: &mut DemandRegistry) -> Result<Option<u64>, String> {
        let mut state = self.state()?;
        self.retire_pending(&mut state, registry)?;
        if !state.account_mode {
            return Ok(None);
        }
        if state.identity.is_none() {
            return Err(NEED_INSTALL.into());
        }
        Ok(Some(state.identity_generation))
    }

    /// Apply an identity loaded at generation `loaded_at`. An identity written
    /// during the load (an install, a renewed proof or a clear) supersedes it, so
    /// this older load is dropped and the next refresh reads again; a cleared
    /// identity still reports that it needs an install.
    fn refresh_apply(
        &self,
        registry: &mut DemandRegistry,
        loaded_at: u64,
        current: Result<IdentitySnapshot, SnapshotError>,
    ) -> Result<(), String> {
        let mut state = self.state()?;
        if state.identity_generation != loaded_at {
            self.retire_pending(&mut state, registry)?;
            if state.identity.is_none() {
                return Err(NEED_INSTALL.into());
            }
            return Ok(());
        }
        match current {
            Err(SnapshotError::Busy) => {
                let now = Instant::now();
                let since = *state.busy_since.get_or_insert(now);
                if busy_grace_elapsed(since, now) {
                    Self::invalidate(&mut state)?;
                    self.retire_pending(&mut state, registry)?;
                }
                Err(IDENTITY_BUSY.into())
            }
            current => {
                state.busy_since = None;
                let result = Self::apply_identity(&mut state, current);
                self.retire_pending(&mut state, registry)?;
                result
            }
        }
    }
}

fn same_identity(left: &IdentitySnapshot, right: &IdentitySnapshot) -> bool {
    left.account() == right.account() && left.device_key() == right.device_key()
}

fn busy_grace_elapsed(since: Instant, now: Instant) -> bool {
    now.saturating_duration_since(since) >= BUSY_GRACE
}

fn remaining(deadline: Instant) -> Result<Duration, String> {
    deadline
        .checked_duration_since(Instant::now())
        .filter(|value| !value.is_zero())
        .ok_or_else(|| "account robot operation exceeded its time budget".into())
}

#[cfg(test)]
mod tests;
