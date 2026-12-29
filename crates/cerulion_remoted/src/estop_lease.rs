// SPDX-License-Identifier: AGPL-3.0-only
//! [`EstopLease`]: the robot's control lease shared with a count of the
//! e-stop engages that wait for its lock, plus durable `<data_dir>/estop.latch`
//! persistence so an engaged e-stop survives daemon restarts and crashes.
//!
//! The lease is a [`std::sync::Mutex`], which does not queue its waiters in
//! order: a thread that unlocks it and locks it again at once can take it
//! ahead of a thread that is already waiting. The `topic-publish` and
//! `service-call` act verbs send under that lock ([`crate::act_verbs`]).
//! [`EstopLease::engage_in_memory`] counts the engage in before it waits for
//! the lock and out after it has engaged the latch, and the act verbs send
//! only when they read the count at zero under the lock, so an engage waits
//! for at most the one send that holds the lock when it starts waiting.
//!
//! [`EstopLease::holds`] is the e-stop read that the act verbs' refusal,
//! `restart`'s gate and the rcp plane's Act check share; the act verbs'
//! watcher and send path read the latch themselves. Its lock wait is
//! bounded by the same one send.
//!
//! In-memory engagement ([`EstopLease::engage_in_memory`]) performs no disk
//! I/O so downstream e-stop delivery to `cerulion-rcpd` is never delayed by a
//! slow or stalled disk. Persistence ([`EstopLease::persist_engaged`]) writes
//! a versioned JSON [`EstopLatchRecord`] atomically (`0600` temp file, fsync,
//! rename, parent-dir fsync). On startup, any present `estop.latch` or
//! `estop.latch.clearing` marker initializes the lease engaged, failing closed
//! if the file is corrupt, truncated, unreadable, oversized, or not a regular
//! file. [`EstopLease::clear`] runs a two-phase move (`estop.latch` to
//! `estop.latch.clearing`), unlinks and fsyncs the parent directory, and
//! restores `estop.latch` if directory sync fails or a concurrent engage
//! overtakes the clear so a failed clear never leaves the latch absent on disk.

use std::fs::OpenOptions;
use std::io::{self, Read as _};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, LockResult, Mutex, MutexGuard, PoisonError, TryLockResult};

use cerud::error::CerudError;
use cerud::lease::{AcquireOutcome, ControlLease, EstopState, LeaseHolder, LeaseRole, SafeFrame};
use serde::{Deserialize, Serialize};

use crate::clock::{MonotonicClock, RemotedClock};
use crate::config::LEASE_FENCING_FILENAME;
use crate::error::RemotedError;
use crate::private_file;

/// Schema version written into and accepted from `estop.latch`.
pub const ESTOP_LATCH_SCHEMA_VERSION: u32 = 1;

/// Schema version written into and accepted from `lease.fencing`.
pub const LEASE_FENCING_SCHEMA_VERSION: u32 = 1;

/// Maximum serialized size of `lease.fencing` accepted on load.
const MAX_LEASE_FENCING_BYTES: usize = 1024;

/// Maximum serialized size of `estop.latch` accepted on load.
const MAX_ESTOP_LATCH_BYTES: usize = 4096;

/// Maximum byte length of the persisted `actor` field.
const MAX_LATCH_ACTOR_BYTES: usize = 256;

/// Maximum byte length of the persisted `reason` field.
const MAX_LATCH_REASON_BYTES: usize = 512;

/// Fallback actor stored in memory when startup finds a corrupt or unreadable
/// latch file and fails closed.
const CORRUPT_LATCH_ACTOR: &str = "persisted-latch:corrupt";

/// Default reason persisted when `engage` is called without an explicit reason.
const DEFAULT_ENGAGE_REASON: &str = "ops e-stop engaged";

/// Fallback actor if a caller passes an empty or control-only actor string.
const UNKNOWN_ACTOR: &str = "unknown-actor";

/// Fallback counter if OS entropy is unavailable when minting a lease epoch.
static FALLBACK_EPOCH: AtomicU64 = AtomicU64::new(1);

fn generate_epoch() -> u64 {
    let mut bytes = [0u8; 8];
    if getrandom::fill(&mut bytes).is_ok() {
        let value = u64::from_le_bytes(bytes);
        if value != 0 {
            return value;
        }
    }
    let next = FALLBACK_EPOCH.fetch_add(1, Ordering::Relaxed);
    if next == 0 {
        1
    } else {
        next
    }
}

/// Sibling marker path used during two-phase `clear` (`<latch_file>.clearing`).
pub(crate) fn clearing_marker_path(latch_file: &Path) -> PathBuf {
    let mut name = latch_file.as_os_str().to_owned();
    name.push(".clearing");
    PathBuf::from(name)
}

/// Structured, versioned metadata persisted in `<data_dir>/estop.latch`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EstopLatchRecord {
    /// Format version; must equal [`ESTOP_LATCH_SCHEMA_VERSION`].
    pub schema_version: u32,
    /// Trusted robot wall-clock timestamp when the latch was engaged (ms since Unix epoch).
    pub engaged_at_unix_ms: u64,
    /// Human-readable reason for the engage.
    pub reason: String,
    /// Identity of the actor that engaged the e-stop.
    pub actor: String,
}

impl EstopLatchRecord {
    /// Parse and strictly validate serialized `estop.latch` bytes.
    pub fn parse_strict(bytes: &[u8]) -> Result<Self, String> {
        if bytes.is_empty() {
            return Err("latch file is empty".to_string());
        }
        if bytes.len() > MAX_ESTOP_LATCH_BYTES {
            return Err(format!(
                "latch file exceeds {MAX_ESTOP_LATCH_BYTES} byte limit ({} bytes)",
                bytes.len()
            ));
        }
        let record: Self = serde_json::from_slice(bytes)
            .map_err(|err| format!("latch file is not valid JSON record: {err}"))?;
        if record.schema_version != ESTOP_LATCH_SCHEMA_VERSION {
            return Err(format!(
                "unsupported latch schema_version {} (expected {ESTOP_LATCH_SCHEMA_VERSION})",
                record.schema_version
            ));
        }
        if record.actor.trim().is_empty() {
            return Err("latch record actor is empty".to_string());
        }
        if record.actor.len() > MAX_LATCH_ACTOR_BYTES {
            return Err(format!(
                "latch record actor exceeds {MAX_LATCH_ACTOR_BYTES} bytes"
            ));
        }
        if record.actor.chars().any(char::is_control) {
            return Err("latch record actor contains control characters".to_string());
        }
        if record.reason.len() > MAX_LATCH_REASON_BYTES {
            return Err(format!(
                "latch record reason exceeds {MAX_LATCH_REASON_BYTES} bytes"
            ));
        }
        if record.reason.chars().any(char::is_control) {
            return Err("latch record reason contains control characters".to_string());
        }
        Ok(record)
    }
}

/// Outcome of loading `<data_dir>/estop.latch` (and any incomplete clear
/// transaction marker) at startup.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum LatchLoadState {
    /// Neither latch file nor incomplete clear marker exists; e-stop starts clear.
    Clear,
    /// A valid latch record exists; e-stop starts engaged.
    Engaged(EstopLatchRecord),
    /// A latch path or incomplete clear marker exists (or could not be
    /// inspected) and failed validation; e-stop starts engaged (fail closed).
    EngagedCorrupt { detail: String },
}

/// Inspect and strictly validate `path` and its sibling `.clearing` transaction
/// marker at startup, failing closed on any present corrupt, unreadable,
/// oversized, symlinked, non-regular, or incomplete-clear entry.
pub(crate) fn load_latch_file(path: &Path) -> LatchLoadState {
    match inspect_single_latch_path(path) {
        LatchLoadState::Clear => {}
        engaged => return engaged,
    }
    let clearing = clearing_marker_path(path);
    match inspect_single_latch_path(&clearing) {
        LatchLoadState::Clear => LatchLoadState::Clear,
        LatchLoadState::Engaged(record) => {
            tracing::warn!(
                path = %clearing.display(),
                actor = %record.actor,
                "cerulion_remoted: incomplete clear-estop transaction marker found on startup; failing closed with e-stop ENGAGED"
            );
            LatchLoadState::Engaged(record)
        }
        LatchLoadState::EngagedCorrupt { detail } => LatchLoadState::EngagedCorrupt {
            detail: format!("incomplete clear marker invalid: {detail}"),
        },
    }
}

fn inspect_single_latch_path(path: &Path) -> LatchLoadState {
    let meta = match std::fs::symlink_metadata(path) {
        Ok(meta) => meta,
        Err(err) if err.kind() == io::ErrorKind::NotFound => return LatchLoadState::Clear,
        Err(err) => {
            return LatchLoadState::EngagedCorrupt {
                detail: format!("could not inspect latch path metadata: {err}"),
            };
        }
    };
    if meta.file_type().is_symlink() {
        return LatchLoadState::EngagedCorrupt {
            detail: "latch path is a symbolic link".to_string(),
        };
    }
    if !meta.is_file() {
        return LatchLoadState::EngagedCorrupt {
            detail: "latch path is not a regular file".to_string(),
        };
    }
    if meta.len() > MAX_ESTOP_LATCH_BYTES as u64 {
        return LatchLoadState::EngagedCorrupt {
            detail: format!(
                "latch file exceeds {MAX_ESTOP_LATCH_BYTES} byte limit ({} bytes)",
                meta.len()
            ),
        };
    }
    let mut options = OpenOptions::new();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK);
    }
    let file = match options.open(path) {
        Ok(file) => file,
        Err(err) => {
            return LatchLoadState::EngagedCorrupt {
                detail: format!("could not open latch file: {err}"),
            };
        }
    };
    let opened = match file.metadata() {
        Ok(opened) => opened,
        Err(err) => {
            return LatchLoadState::EngagedCorrupt {
                detail: format!("could not stat open latch descriptor: {err}"),
            };
        }
    };
    if !opened.is_file() {
        return LatchLoadState::EngagedCorrupt {
            detail: "opened latch descriptor is not a regular file".to_string(),
        };
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::{MetadataExt as _, PermissionsExt as _};
        if (meta.dev(), meta.ino()) != (opened.dev(), opened.ino()) {
            return LatchLoadState::EngagedCorrupt {
                detail: "latch file changed while opening".to_string(),
            };
        }
        let mode = opened.permissions().mode() & 0o777;
        if mode & 0o077 != 0 {
            tracing::warn!(
                path = %path.display(),
                mode = format_args!("{mode:o}"),
                "cerulion_remoted: e-stop latch file is accessible to other users; keeping e-stop engaged"
            );
        }
    }
    let mut bytes = Vec::new();
    if let Err(err) = file
        .take((MAX_ESTOP_LATCH_BYTES + 1) as u64)
        .read_to_end(&mut bytes)
    {
        return LatchLoadState::EngagedCorrupt {
            detail: format!("could not read latch file: {err}"),
        };
    }
    match EstopLatchRecord::parse_strict(&bytes) {
        Ok(record) => LatchLoadState::Engaged(record),
        Err(detail) => LatchLoadState::EngagedCorrupt { detail },
    }
}

/// Read up to `max_bytes` from `path` only if it is a verified non-symlink
/// regular file, using `O_NOFOLLOW | O_NONBLOCK` on Unix so a FIFO, symlink,
/// or oversized corrupt latch file can never hang or exhaust memory during
/// `clear-estop`.
fn read_bounded_regular_file(path: &Path, max_bytes: usize) -> Option<Vec<u8>> {
    let meta = std::fs::symlink_metadata(path).ok()?;
    if meta.file_type().is_symlink() || !meta.is_file() || meta.len() > max_bytes as u64 {
        return None;
    }
    let mut options = OpenOptions::new();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK);
    }
    let file = options.open(path).ok()?;
    let opened = file.metadata().ok()?;
    if !opened.is_file() || opened.len() > max_bytes as u64 {
        return None;
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt as _;
        if (meta.dev(), meta.ino()) != (opened.dev(), opened.ino()) {
            return None;
        }
    }
    let mut bytes = Vec::with_capacity(opened.len() as usize);
    file.take((max_bytes + 1) as u64)
        .read_to_end(&mut bytes)
        .ok()?;
    if bytes.is_empty() || bytes.len() > max_bytes {
        return None;
    }
    Some(bytes)
}

/// Outcome of a successful [`EstopLease::clear`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ClearOutcome {
    /// True when the e-stop was engaged prior to this clear.
    pub was_engaged: bool,
    /// Previous engager identity when the latch was engaged.
    pub previous_by: Option<String>,
    /// Monotonic engage sequence observed when the clear succeeded.
    pub seen_seq: u64,
    /// True when this clear unlinked a durable `estop.latch` or orphan
    /// `estop.latch.clearing` marker from disk.
    pub removed_durable_latch: bool,
}

#[cfg(any(test, feature = "test-seam"))]
type PersistHook = Arc<dyn Fn() + Send + Sync>;

#[derive(Default)]
struct PersistCoalescerState {
    pending: Option<(u64, String, String)>,
    completed_gen: u64,
    last_ok_gen: u64,
    last_error: Option<(u64, String)>,
    worker_running: bool,
    worker_spawns: u64,
}

struct PersistCoalescer {
    state: Mutex<PersistCoalescerState>,
    progress: tokio::sync::watch::Sender<u64>,
}

impl PersistCoalescer {
    fn new() -> Self {
        let (progress, _rx) = tokio::sync::watch::channel(0u64);
        Self {
            state: Mutex::new(PersistCoalescerState::default()),
            progress,
        }
    }
}

struct PersistWorkerGuard {
    lease: EstopLease,
    started: bool,
    owns_flag: bool,
    active_gen: Option<u64>,
}

impl Drop for PersistWorkerGuard {
    fn drop(&mut self) {
        if !self.owns_flag {
            return;
        }
        let (spawn_fallback, completed) = {
            let mut state = self
                .lease
                .persister
                .state
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            self.owns_flag = false;
            if !self.started && state.pending.is_some() {
                // `spawn_blocking` dropped the closure without running it.
                // Keep `worker_running = true` while handing off ownership to a
                // fallback OS thread so the pending write still runs.
                (true, state.completed_gen)
            } else {
                if let Some(failed_gen) = self.active_gen.take() {
                    state.completed_gen = state.completed_gen.max(failed_gen);
                    state.last_error = Some((
                        failed_gen,
                        "e-stop latch persistence worker aborted".to_string(),
                    ));
                }
                state.worker_running = false;
                (false, state.completed_gen)
            }
        };
        if spawn_fallback {
            spawn_fallback_persist_thread(self.lease.clone());
        } else {
            self.lease
                .persister
                .progress
                .send_modify(|v| *v = (*v).max(completed));
        }
    }
}

fn spawn_fallback_persist_thread(lease: EstopLease) {
    let fallback_lease = lease.clone();
    let res = std::thread::Builder::new()
        .name("estop-persist".into())
        .spawn(move || {
            let mut guard = PersistWorkerGuard {
                lease: fallback_lease,
                started: true,
                owns_flag: true,
                active_gen: None,
            };
            run_persist_worker(&mut guard);
        });
    if res.is_err() {
        let completed = {
            let mut state = lease
                .persister
                .state
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if let Some((failed_gen, _, _)) = state.pending.take() {
                state.completed_gen = state.completed_gen.max(failed_gen);
                state.last_error = Some((
                    failed_gen,
                    "e-stop latch persistence worker could not start".to_string(),
                ));
            }
            state.worker_running = false;
            state.completed_gen
        };
        lease
            .persister
            .progress
            .send_modify(|v| *v = (*v).max(completed));
    }
}

fn run_persist_worker(guard: &mut PersistWorkerGuard) {
    let lease = &guard.lease;
    loop {
        let (next, exit_completed) = {
            let mut state = lease
                .persister
                .state
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            match state.pending.take() {
                Some(item) => (Some(item), 0),
                None => {
                    state.worker_running = false;
                    guard.owns_flag = false;
                    (None, state.completed_gen)
                }
            }
        };
        let Some((target_gen, actor, reason)) = next else {
            guard.active_gen = None;
            lease
                .persister
                .progress
                .send_modify(|v| *v = (*v).max(exit_completed));
            return;
        };
        guard.active_gen = Some(target_gen);
        let result = lease.persist_engaged_result(&actor, &reason, target_gen);
        guard.active_gen = None;
        let completed = {
            let mut state = lease
                .persister
                .state
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            state.completed_gen = state.completed_gen.max(target_gen);
            match result {
                Ok(()) => {
                    state.last_ok_gen = state.last_ok_gen.max(target_gen);
                }
                Err(err) => {
                    state.last_error = Some((target_gen, err.to_string()));
                }
            }
            state.completed_gen
        };
        lease.persister.progress.send_modify(|v| *v = completed);
    }
}

/// Structured, versioned metadata persisted in `<data_dir>/lease.fencing`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FencingCounterRecord {
    /// Format version; must equal [`LEASE_FENCING_SCHEMA_VERSION`].
    pub schema_version: u32,
    /// Highest monotonic fencing token reserved or granted so far.
    pub fencing_token: u64,
}

impl FencingCounterRecord {
    /// Parse and strictly validate serialized `lease.fencing` bytes.
    pub fn parse_strict(bytes: &[u8]) -> Result<Self, String> {
        if bytes.is_empty() {
            return Err("fencing file is empty".to_string());
        }
        if bytes.len() > MAX_LEASE_FENCING_BYTES {
            return Err(format!(
                "fencing file exceeds {MAX_LEASE_FENCING_BYTES} byte limit ({} bytes)",
                bytes.len()
            ));
        }
        let record: Self = serde_json::from_slice(bytes)
            .map_err(|err| format!("fencing file is not valid JSON record: {err}"))?;
        if record.schema_version != LEASE_FENCING_SCHEMA_VERSION {
            return Err(format!(
                "unsupported fencing schema_version {} (expected {LEASE_FENCING_SCHEMA_VERSION})",
                record.schema_version
            ));
        }
        Ok(record)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum FencingLoadState {
    Absent,
    Loaded(u64),
    Corrupt { detail: String },
}

fn load_fencing_file(path: &Path) -> FencingLoadState {
    let meta = match std::fs::symlink_metadata(path) {
        Ok(meta) => meta,
        Err(err) if err.kind() == io::ErrorKind::NotFound => return FencingLoadState::Absent,
        Err(err) => {
            return FencingLoadState::Corrupt {
                detail: format!("could not inspect fencing path metadata: {err}"),
            };
        }
    };
    if meta.file_type().is_symlink() {
        return FencingLoadState::Corrupt {
            detail: "fencing path is a symbolic link".to_string(),
        };
    }
    if !meta.is_file() {
        return FencingLoadState::Corrupt {
            detail: "fencing path is not a regular file".to_string(),
        };
    }
    if meta.len() > MAX_LEASE_FENCING_BYTES as u64 {
        return FencingLoadState::Corrupt {
            detail: format!(
                "fencing file exceeds {MAX_LEASE_FENCING_BYTES} byte limit ({} bytes)",
                meta.len()
            ),
        };
    }
    let mut options = OpenOptions::new();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK);
    }
    let file = match options.open(path) {
        Ok(file) => file,
        Err(err) => {
            return FencingLoadState::Corrupt {
                detail: format!("could not open fencing file: {err}"),
            };
        }
    };
    let opened = match file.metadata() {
        Ok(opened) => opened,
        Err(err) => {
            return FencingLoadState::Corrupt {
                detail: format!("could not stat open fencing descriptor: {err}"),
            };
        }
    };
    if !opened.is_file() {
        return FencingLoadState::Corrupt {
            detail: "opened fencing descriptor is not a regular file".to_string(),
        };
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt as _;
        if (meta.dev(), meta.ino()) != (opened.dev(), opened.ino()) {
            return FencingLoadState::Corrupt {
                detail: "fencing file changed while opening".to_string(),
            };
        }
    }
    let mut bytes = Vec::new();
    if let Err(err) = file
        .take((MAX_LEASE_FENCING_BYTES + 1) as u64)
        .read_to_end(&mut bytes)
    {
        return FencingLoadState::Corrupt {
            detail: format!("could not read fencing file: {err}"),
        };
    }
    match FencingCounterRecord::parse_strict(&bytes) {
        Ok(record) => FencingLoadState::Loaded(record.fencing_token),
        Err(detail) => FencingLoadState::Corrupt { detail },
    }
}

fn serialize_fencing_record(fencing_token: u64) -> io::Result<Vec<u8>> {
    let record = FencingCounterRecord {
        schema_version: LEASE_FENCING_SCHEMA_VERSION,
        fencing_token,
    };
    let mut bytes = serde_json::to_vec(&record)
        .map_err(|err| io::Error::other(format!("serialize lease fencing record: {err}")))?;
    bytes.push(b'\n');
    Ok(bytes)
}

/// Control-lease state evaluated at send time for a forwarded `RcpClass::Act`
/// HTTP request to `cerulion-rcpd`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RcpLeaseHeaders {
    /// Caller holds the active control lease at send time.
    Active {
        lease_id: String,
        fencing_token: u64,
        remaining_ms: u64,
    },
    /// No control lease is active and strict `require_lease` mode is off;
    /// `high_water_token` is the daemon's monotonic fencing counter authorizing
    /// lease-free admission at this generation.
    Clear { high_water_token: u64 },
    /// Caller is blocked from running mutating tools (another desk holds the
    /// lease, strict `require_lease` mode requires a lease, or the lease lock
    /// is poisoned). `ToolHost` still permits read-only manifest tools and
    /// refuses mutating tools with `reason`.
    Blocked { reason: String },
}

fn sanitize_blocked_holder(holder: &str) -> String {
    let cleaned: String = holder
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || matches!(c, ':' | '.' | '_' | '@' | '-'))
        .take(160)
        .collect();
    if cleaned.is_empty() {
        "unknown".to_string()
    } else {
        cleaned
    }
}

/// The robot's control lease and the count of e-stop engages waiting for its
/// lock or holding it, optionally backed by `<data_dir>/estop.latch` and
/// `<data_dir>/lease.fencing`. Clones share all state, so the e-stop verbs,
/// control-lease verbs, act verbs, `restart` gate, and rcp plane are built
/// from clones of one `EstopLease`.
#[derive(Clone)]
pub struct EstopLease {
    lease: Arc<Mutex<ControlLease>>,
    engaging: Arc<AtomicUsize>,
    epoch: u64,
    engage_seq: Arc<AtomicU64>,
    cleared_through_seq: Arc<AtomicU64>,
    latch_io: Arc<Mutex<()>>,
    fencing_io: Arc<Mutex<()>>,
    persister: Arc<PersistCoalescer>,
    latch_file: Option<PathBuf>,
    fencing_file: Option<PathBuf>,
    fencing_corrupt: Arc<AtomicBool>,
    clock: RemotedClock,
    mono_clock: MonotonicClock,
    require_lease: Arc<AtomicBool>,
    #[cfg(any(test, feature = "test-seam"))]
    on_persist_for_test: Option<PersistHook>,
}

impl std::fmt::Debug for EstopLease {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EstopLease")
            .field("epoch", &self.epoch)
            .field("engage_seq", &self.engage_seq.load(Ordering::Relaxed))
            .field(
                "cleared_through_seq",
                &self.cleared_through_seq.load(Ordering::Relaxed),
            )
            .field("latch_file", &self.latch_file)
            .field("fencing_file", &self.fencing_file)
            .finish()
    }
}

impl EstopLease {
    /// `lease` with a count of its own, at zero, with no on-disk latch file.
    /// An engage through another `EstopLease` over the same lease is not
    /// counted on this one.
    pub fn new(lease: Arc<Mutex<ControlLease>>) -> Self {
        EstopLease {
            lease,
            engaging: Arc::new(AtomicUsize::new(0)),
            epoch: generate_epoch(),
            engage_seq: Arc::new(AtomicU64::new(0)),
            cleared_through_seq: Arc::new(AtomicU64::new(0)),
            latch_io: Arc::new(Mutex::new(())),
            fencing_io: Arc::new(Mutex::new(())),
            persister: Arc::new(PersistCoalescer::new()),
            latch_file: None,
            fencing_file: None,
            fencing_corrupt: Arc::new(AtomicBool::new(false)),
            clock: RemotedClock::wall(),
            mono_clock: MonotonicClock::system(),
            require_lease: Arc::new(AtomicBool::new(false)),
            #[cfg(any(test, feature = "test-seam"))]
            on_persist_for_test: None,
        }
    }

    /// Open a persisted `EstopLease` backed by `latch_file` and its sibling
    /// `<data_dir>/lease.fencing` monotonic counter file.
    ///
    /// On startup, if `latch_file` (or its incomplete `.clearing` marker)
    /// exists, the lease initializes with e-stop ENGAGED and `engage_seq = 1`.
    /// Any corrupt, truncated, unreadable, oversized, symlinked, or non-regular
    /// entry fails closed (engages the latch) and logs a warning.
    ///
    /// If `<data_dir>/lease.fencing` exists and is valid, the control lease's
    /// monotonic fencing-token floor is initialized to the persisted value so a
    /// restarted `cerulion-remoted` never regresses below tokens already
    /// accepted by `cerulion-rcpd`. If `lease.fencing` exists and is corrupt,
    /// unreadable, symlinked, or non-regular, new control-lease grants fail
    /// closed until the operator repairs or removes the corrupt file.
    pub fn open(lease: Arc<Mutex<ControlLease>>, latch_file: PathBuf, clock: RemotedClock) -> Self {
        let mut initial_seq = 0u64;
        match load_latch_file(&latch_file) {
            LatchLoadState::Clear => {}
            LatchLoadState::Engaged(record) => {
                tracing::warn!(
                    path = %latch_file.display(),
                    actor = %record.actor,
                    reason = %record.reason,
                    engaged_at_unix_ms = record.engaged_at_unix_ms,
                    "cerulion_remoted: persisted e-stop latch found on startup; starting with e-stop ENGAGED"
                );
                let mut guard = lease.lock().unwrap_or_else(PoisonError::into_inner);
                guard.engage_estop(&record.actor);
                initial_seq = 1;
            }
            LatchLoadState::EngagedCorrupt { detail } => {
                tracing::warn!(
                    path = %latch_file.display(),
                    error = %detail,
                    "cerulion_remoted: corrupt or unreadable e-stop latch file on startup; failing closed with e-stop ENGAGED"
                );
                let mut guard = lease.lock().unwrap_or_else(PoisonError::into_inner);
                guard.engage_estop(CORRUPT_LATCH_ACTOR);
                initial_seq = 1;
            }
        }
        let fencing_file = latch_file.with_file_name(LEASE_FENCING_FILENAME);
        let mut fencing_corrupt = false;
        match load_fencing_file(&fencing_file) {
            FencingLoadState::Absent => {}
            FencingLoadState::Loaded(token) => {
                let mut guard = lease.lock().unwrap_or_else(PoisonError::into_inner);
                guard.set_fencing_token_floor(token);
            }
            FencingLoadState::Corrupt { detail } => {
                tracing::error!(
                    path = %fencing_file.display(),
                    error = %detail,
                    "cerulion_remoted: corrupt or unreadable lease.fencing on startup; failing closed on new control-lease grants"
                );
                fencing_corrupt = true;
            }
        }
        EstopLease {
            lease,
            engaging: Arc::new(AtomicUsize::new(0)),
            epoch: generate_epoch(),
            engage_seq: Arc::new(AtomicU64::new(initial_seq)),
            cleared_through_seq: Arc::new(AtomicU64::new(0)),
            latch_io: Arc::new(Mutex::new(())),
            fencing_io: Arc::new(Mutex::new(())),
            persister: Arc::new(PersistCoalescer::new()),
            latch_file: Some(latch_file),
            fencing_file: Some(fencing_file),
            fencing_corrupt: Arc::new(AtomicBool::new(fencing_corrupt)),
            clock,
            mono_clock: MonotonicClock::system(),
            require_lease: Arc::new(AtomicBool::new(false)),
            #[cfg(any(test, feature = "test-seam"))]
            on_persist_for_test: None,
        }
    }

    /// Replace the trusted wall clock used for latch and diagnostic timestamps.
    pub fn with_clock(mut self, clock: RemotedClock) -> Self {
        self.clock = clock;
        self
    }

    /// Replace the trusted monotonic clock used for control-lease age,
    /// renewal, and deadman expiry.
    pub fn with_monotonic_clock(mut self, mono_clock: MonotonicClock) -> Self {
        self.mono_clock = mono_clock;
        self
    }

    /// The trusted wall clock attached to this lease handle.
    pub fn clock(&self) -> &RemotedClock {
        &self.clock
    }

    /// The trusted monotonic clock attached to this lease handle.
    pub fn monotonic_clock(&self) -> &MonotonicClock {
        &self.mono_clock
    }

    /// Current trusted wall-clock timestamp in nanoseconds since the Unix epoch.
    pub fn now_ns(&self) -> u64 {
        self.clock.now_ns()
    }

    /// Current trusted monotonic timestamp in nanoseconds.
    pub fn mono_now_ns(&self) -> u64 {
        self.mono_clock.now_ns()
    }

    /// The persisted fencing counter file path, if configured.
    pub fn fencing_file(&self) -> Option<&Path> {
        self.fencing_file.as_deref()
    }

    /// Enable or disable strict lease-required mode. When enabled, mutating
    /// act verbs and RCP tool calls are refused unless the caller holds an
    /// active control lease even when no other operator holds one.
    pub fn with_require_lease(self, required: bool) -> Self {
        self.require_lease.store(required, Ordering::SeqCst);
        self
    }

    /// Whether strict lease-required mode is active.
    pub fn require_lease(&self) -> bool {
        self.require_lease.load(Ordering::SeqCst)
    }

    /// Acquire, renew in place, or preempt the control lease using monotonic
    /// time. Whenever a new grant or preemption would mint a strictly higher
    /// `fencing_token`, the new counter is durably persisted (`0600` + fsync)
    /// to `<data_dir>/lease.fencing` BEFORE the grant is committed or returned
    /// (without holding the fast e-stop `lease` mutex across disk I/O).
    pub fn acquire_control_lease(
        &self,
        session: &str,
        role: LeaseRole,
        ttl_ns: u64,
        allow_preempt: bool,
    ) -> Result<(AcquireOutcome, Option<LeaseHolder>, u64), CerudError> {
        self.acquire_control_lease_with_shutdown(session, role, ttl_ns, allow_preempt, None)
    }

    /// [`Self::acquire_control_lease`] with an optional host shutdown flag
    /// checked before disk persistence and again under the lease lock before
    /// committing the grant, renewal, or preemption.
    pub(crate) fn acquire_control_lease_with_shutdown(
        &self,
        session: &str,
        role: LeaseRole,
        ttl_ns: u64,
        allow_preempt: bool,
        shutdown: Option<&crate::host::ShutdownFlag>,
    ) -> Result<(AcquireOutcome, Option<LeaseHolder>, u64), CerudError> {
        if crate::act_verbs::is_shutting_down(shutdown) {
            return Err(crate::act_verbs::shutdown_refusal(
                crate::verbs::ACQUIRE_LEASE,
            ));
        }
        let _io = self.fencing_io.lock().map_err(|_| {
            CerudError::Lease("lease_error: fencing persistence lock is poisoned".to_string())
        })?;
        if crate::act_verbs::is_shutting_down(shutdown) {
            return Err(crate::act_verbs::shutdown_refusal(
                crate::verbs::ACQUIRE_LEASE,
            ));
        }
        if self.fencing_corrupt.load(Ordering::SeqCst) {
            return Err(CerudError::Lease(
                "lease_error: persisted lease.fencing is corrupt or unreadable; refusing new \
                 control-lease grants"
                    .to_string(),
            ));
        }

        loop {
            let next_token = {
                let mut guard = self.lease.lock().map_err(|_| {
                    CerudError::Lease("lease_error: control lease lock is poisoned".to_string())
                })?;
                if crate::act_verbs::is_shutting_down(shutdown) {
                    return Err(crate::act_verbs::shutdown_refusal(
                        crate::verbs::ACQUIRE_LEASE,
                    ));
                }
                let mono_now = self.mono_now_ns();
                let _ = guard.poll_deadman(mono_now);
                let will_mint = match guard.active_holder(mono_now) {
                    None => true,
                    Some(h) if h.session == session => false,
                    Some(h) => allow_preempt && role.rank() > h.role.rank(),
                };
                if !will_mint {
                    let outcome = guard.acquire_with_ttl(
                        session,
                        role,
                        mono_now,
                        Some(ttl_ns),
                        allow_preempt,
                    );
                    let holder = guard.holder().cloned();
                    return Ok((outcome, holder, mono_now));
                }
                guard.fencing_token().saturating_add(1)
            };

            if crate::act_verbs::is_shutting_down(shutdown) {
                return Err(crate::act_verbs::shutdown_refusal(
                    crate::verbs::ACQUIRE_LEASE,
                ));
            }
            if let Some(path) = &self.fencing_file {
                let bytes = serialize_fencing_record(next_token).map_err(|err| {
                    CerudError::Lease(format!(
                        "lease_error: failed to encode lease.fencing: {err}"
                    ))
                })?;
                if let Err(err) = private_file::write_private_atomic(path, &bytes) {
                    tracing::error!(
                        path = %path.display(),
                        fencing_token = next_token,
                        error = %err,
                        "cerulion_remoted: failed to persist lease.fencing; refusing control-lease grant"
                    );
                    return Err(CerudError::Lease(format!(
                        "lease_error: failed to persist lease.fencing: {err}"
                    )));
                }
            }

            let mut guard = self.lease.lock().map_err(|_| {
                CerudError::Lease("lease_error: control lease lock is poisoned".to_string())
            })?;
            if crate::act_verbs::is_shutting_down(shutdown) {
                return Err(crate::act_verbs::shutdown_refusal(
                    crate::verbs::ACQUIRE_LEASE,
                ));
            }
            let mono_now = self.mono_now_ns();
            let _ = guard.poll_deadman(mono_now);
            let will_mint = match guard.active_holder(mono_now) {
                None => true,
                Some(h) if h.session == session => false,
                Some(h) => allow_preempt && role.rank() > h.role.rank(),
            };
            if will_mint && guard.fencing_token().saturating_add(1) > next_token {
                // External mutation bumped the floor while we wrote; persist the newer value.
                continue;
            }
            let outcome =
                guard.acquire_with_ttl(session, role, mono_now, Some(ttl_ns), allow_preempt);
            let holder = guard.holder().cloned();
            return Ok((outcome, holder, mono_now));
        }
    }

    /// Evaluate live control-lease headers at send time for a forwarded
    /// `RcpClass::Act` request to `cerulion-rcpd`, using monotonic time and
    /// lazily expiring any lapsed holder.
    pub fn evaluate_rcp_lease_headers(&self, caller_session: &str) -> RcpLeaseHeaders {
        let Ok(mut guard) = self.lease.lock() else {
            return RcpLeaseHeaders::Blocked {
                reason: "lease_error:poisoned".to_string(),
            };
        };
        let mono_now = self.mono_now_ns();
        let _ = guard.poll_deadman(mono_now);
        match guard.active_holder(mono_now) {
            Some(holder) if holder.session == caller_session => {
                let remaining_ns = holder.expires_at_ns().saturating_sub(mono_now);
                RcpLeaseHeaders::Active {
                    lease_id: holder.lease_id.clone(),
                    fencing_token: holder.fencing_token,
                    remaining_ms: remaining_ns / 1_000_000,
                }
            }
            Some(holder) => RcpLeaseHeaders::Blocked {
                reason: format!("lease_held:{}", sanitize_blocked_holder(&holder.session)),
            },
            None if self.require_lease() => RcpLeaseHeaders::Blocked {
                reason: "lease_required".to_string(),
            },
            None => RcpLeaseHeaders::Clear {
                high_water_token: guard.fencing_token(),
            },
        }
    }

    /// Check whether `caller_session` may perform a mutating operation at
    /// monotonic timestamp `mono_now_ns` under the shared control lease
    /// (callers MUST check e-stop first!).
    ///
    /// Returns `Ok(Some((lease_id, fencing_token)))` when the caller holds the
    /// active lease, `Ok(None)` when no lease is active and strict
    /// `require_lease` mode is off (and no explicit token/lease_id was
    /// supplied), or `Err(reason)` carrying a machine-readable prefix
    /// (`lease_held:`, `stale_fencing_token:`, or `lease_required:`).
    pub fn check_control_lease(
        &self,
        caller_session: Option<&str>,
        provided_token: Option<u64>,
        provided_lease_id: Option<&str>,
        mono_now_ns: u64,
    ) -> Result<Option<(String, u64)>, String> {
        let mut guard = self
            .lease
            .lock()
            .map_err(|_| "lease_error: control lease lock is poisoned".to_string())?;
        let _ = guard.poll_deadman(mono_now_ns);
        let active = guard.active_holder(mono_now_ns);
        let explicit = provided_token.is_some() || provided_lease_id.is_some();
        match active {
            Some(holder) => {
                if let Some(tok) = provided_token {
                    if tok != holder.fencing_token {
                        return Err(format!(
                            "stale_fencing_token: fencing token {tok} is stale (current fencing token is {})",
                            holder.fencing_token
                        ));
                    }
                }
                if let Some(lid) = provided_lease_id {
                    if lid != holder.lease_id {
                        return Err(format!(
                            "stale_fencing_token: lease_id '{lid}' does not match active lease '{}' (fencing_token {})",
                            holder.lease_id, holder.fencing_token
                        ));
                    }
                }
                if caller_session != Some(holder.session.as_str()) {
                    return Err(format!(
                        "lease_held: control lease is held by '{}' (role {}, fencing_token {})",
                        holder.session,
                        holder.role.as_str(),
                        holder.fencing_token
                    ));
                }
                Ok(Some((holder.lease_id.clone(), holder.fencing_token)))
            }
            None => {
                if explicit {
                    return Err(format!(
                        "stale_fencing_token: no active control lease (current fencing token is {})",
                        guard.fencing_token()
                    ));
                }
                if self.require_lease() {
                    return Err(
                        "lease_required: no active control lease; call acquire-lease first"
                            .to_string(),
                    );
                }
                Ok(None)
            }
        }
    }

    /// Test-only hook invoked right before writing `estop.latch` inside
    /// [`EstopLease::persist_engaged`], so tests can stall disk persistence
    /// while verifying immediate stop delivery to rcpd.
    #[doc(hidden)]
    #[cfg(any(test, feature = "test-seam"))]
    pub fn with_on_persist_for_test(mut self, hook: impl Fn() + Send + Sync + 'static) -> Self {
        self.on_persist_for_test = Some(Arc::new(hook));
        self
    }

    /// The control lease.
    pub fn lease(&self) -> &Arc<Mutex<ControlLease>> {
        &self.lease
    }

    /// The persisted latch file path, if configured.
    pub fn latch_file(&self) -> Option<&Path> {
        self.latch_file.as_deref()
    }

    /// Non-zero per-instance random epoch distinguishing daemon restarts when
    /// ordering remote e-stop and clear calls to `cerulion-rcpd`.
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    /// Monotonic counter bumped on every engage call.
    pub fn engage_seq(&self) -> u64 {
        self.engage_seq.load(Ordering::SeqCst)
    }

    /// True if an authorized clear has already committed at or past
    /// `engage_gen`, so any delayed persistence or downstream send for
    /// `engage_gen` is stale and must not re-latch state.
    pub fn is_generation_cleared(&self, engage_gen: u64) -> bool {
        self.cleared_through_seq.load(Ordering::SeqCst) >= engage_gen
    }

    /// The actor that currently holds the e-stop latch, or `None` if clear.
    /// A poisoned lease lock reports a fail-closed actor string.
    pub fn latched_actor(&self) -> Option<String> {
        match self.lease.lock() {
            Ok(guard) => match guard.estop() {
                EstopState::Clear => None,
                EstopState::Engaged { by } => Some(by.clone()),
            },
            Err(_) => Some(CORRUPT_LATCH_ACTOR.to_string()),
        }
    }

    /// Lock the control lease. An engage through this lock is not counted;
    /// [`EstopLease::engage_in_memory`] / [`EstopLease::engage`] is.
    pub fn lock(&self) -> LockResult<MutexGuard<'_, ControlLease>> {
        self.lease.lock()
    }

    /// Lock the control lease if no other thread holds it.
    pub fn try_lock(&self) -> TryLockResult<MutexGuard<'_, ControlLease>> {
        self.lease.try_lock()
    }

    /// Engage the in-memory e-stop latch immediately with zero disk I/O and
    /// return `(SafeFrame, engage_gen)`. Callers that forward the stop to
    /// `cerulion-rcpd` call this first, dispatch to rcpd immediately using
    /// `engage_gen`, and then call [`EstopLease::persist_engaged`] without
    /// delaying stop delivery.
    pub fn engage_in_memory(&self, session: &str) -> (SafeFrame, u64) {
        let _counted = CountedIn::new(&self.engaging);
        let engage_gen = self.engage_seq.fetch_add(1, Ordering::SeqCst) + 1;
        let safe = {
            let mut lease = self.lease.lock().unwrap_or_else(PoisonError::into_inner);
            lease.engage_estop(session)
        };
        (safe, engage_gen)
    }

    /// Durably persist `<data_dir>/estop.latch` for an engage admitted at
    /// `engage_gen`, returning any I/O error after logging it loudly. If an
    /// authorized clear has already committed at or past `engage_gen`, this is
    /// a no-op returning `Ok(())` so a delayed write never resurrects a
    /// superseded stop. Disk failures never clear the in-memory e-stop.
    pub fn persist_engaged_result(
        &self,
        session: &str,
        reason: &str,
        engage_gen: u64,
    ) -> io::Result<()> {
        let Some(path) = &self.latch_file else {
            return Ok(());
        };
        #[cfg(any(test, feature = "test-seam"))]
        if let Some(hook) = &self.on_persist_for_test {
            hook();
        }
        let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
        if self.is_generation_cleared(engage_gen) {
            return Ok(());
        }
        // Re-assert engagement under latch_io so memory and disk stay aligned,
        // and read the effective engager identity (idempotent engage preserves
        // the first engager).
        let effective_actor = {
            let mut lease = self.lease.lock().unwrap_or_else(PoisonError::into_inner);
            if self.is_generation_cleared(engage_gen) {
                return Ok(());
            }
            lease.engage_estop(session);
            match lease.estop() {
                EstopState::Engaged { by } => by.clone(),
                EstopState::Clear => session.to_string(),
            }
        };
        let record = EstopLatchRecord {
            schema_version: ESTOP_LATCH_SCHEMA_VERSION,
            engaged_at_unix_ms: self.clock.now_ns() / 1_000_000,
            reason: sanitize_latch_field(reason, MAX_LATCH_REASON_BYTES),
            actor: sanitize_actor(&effective_actor),
        };
        match serialize_latch_record(&record)
            .and_then(|bytes| restore_latch_with_fallback(path, &bytes))
        {
            Ok(()) => {
                // Clean up any leftover `.clearing` marker once the active
                // latch is durably written.
                let clearing = clearing_marker_path(path);
                let _ = private_file::remove_file_durable(&clearing);
                Ok(())
            }
            Err(err) => {
                tracing::error!(
                    path = %path.display(),
                    actor = %record.actor,
                    error = %err,
                    "cerulion_remoted: failed to persist e-stop latch file; in-memory e-stop remains ENGAGED"
                );
                Err(err)
            }
        }
    }

    /// Durably persist `<data_dir>/estop.latch` for an engage admitted at
    /// `engage_gen`. Any disk error is logged loudly and never clears the
    /// in-memory e-stop.
    pub fn persist_engaged(&self, session: &str, reason: &str, engage_gen: u64) {
        let _ = self.persist_engaged_result(session, reason, engage_gen);
    }

    /// Coalesce background persistence of `<data_dir>/estop.latch` for
    /// `engage_gen` onto a single blocking worker per `EstopLease`, so repeated
    /// stops never build an unbounded queue on Tokio's blocking pool while
    /// downstream delivery to `cerulion-rcpd` proceeds immediately.
    pub(crate) fn schedule_persist(
        &self,
        session: &str,
        reason: &str,
        engage_gen: u64,
        runtime: &tokio::runtime::Handle,
    ) {
        if self.latch_file.is_none() {
            return;
        }
        let should_spawn = {
            let mut state = self
                .persister
                .state
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if state.completed_gen >= engage_gen && state.last_ok_gen >= engage_gen {
                return;
            }
            if state
                .pending
                .as_ref()
                .is_none_or(|(pending_gen, _, _)| engage_gen >= *pending_gen)
            {
                state.pending = Some((engage_gen, session.to_string(), reason.to_string()));
            }
            if state.worker_running {
                false
            } else {
                state.worker_running = true;
                state.worker_spawns = state.worker_spawns.saturating_add(1);
                true
            }
        };
        if !should_spawn {
            return;
        }
        // Construct the guard before `spawn_blocking` so if the runtime drops
        // the closure without running it (for example during shutdown), `Drop`
        // recovers the pending write on a fallback OS thread and wakes waiters.
        let mut guard = PersistWorkerGuard {
            lease: self.clone(),
            started: false,
            owns_flag: true,
            active_gen: None,
        };
        runtime.spawn_blocking(move || {
            guard.started = true;
            run_persist_worker(&mut guard);
        });
    }

    /// Whether `target_gen` is already durably persisted (or this lease has no
    /// latch file on disk). Never blocks.
    pub(crate) fn is_persisted_sync(&self, target_gen: u64) -> bool {
        if self.latch_file.is_none() {
            return true;
        }
        let state = self
            .persister
            .state
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        state.completed_gen >= target_gen && state.last_ok_gen >= target_gen
    }

    /// Wait up to `bound` for any scheduled or running `<data_dir>/estop.latch`
    /// write to finish. Returns at once when no write is pending or running.
    pub(crate) async fn drain_persist(&self, bound: std::time::Duration) {
        if self.latch_file.is_none() {
            return;
        }
        let mut rx = self.persister.progress.subscribe();
        let drain = async {
            loop {
                let (idle, needs_recovery) = {
                    let mut state = self
                        .persister
                        .state
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner);
                    if !state.worker_running && state.pending.is_none() {
                        (true, false)
                    } else if !state.worker_running && state.pending.is_some() {
                        state.worker_running = true;
                        (false, true)
                    } else {
                        (false, false)
                    }
                };
                if idle {
                    return;
                }
                if needs_recovery {
                    spawn_fallback_persist_thread(self.clone());
                }
                if rx.changed().await.is_err() {
                    return;
                }
            }
        };
        let _ = tokio::time::timeout(bound, drain).await;
    }

    /// Wait until the coalesced persistence worker has finished covering
    /// `target_gen`. Returns `Ok(())` when `estop.latch` was durably written
    /// (or cleanly superseded by an authorized `clear-estop`), or `Err` if
    /// persisting the latch failed.
    pub(crate) async fn wait_for_persist(&self, target_gen: u64) -> Result<(), String> {
        if self.latch_file.is_none() {
            return Ok(());
        }
        let mut rx = self.persister.progress.subscribe();
        loop {
            let needs_recovery = {
                let mut state = self
                    .persister
                    .state
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                if state.completed_gen >= target_gen {
                    if state.last_ok_gen >= target_gen || self.is_generation_cleared(target_gen) {
                        return Ok(());
                    }
                    let msg = state
                        .last_error
                        .as_ref()
                        .map(|(_, e)| e.clone())
                        .unwrap_or_else(|| "e-stop latch persistence failed".to_string());
                    return Err(msg);
                }
                if !state.worker_running {
                    if state.pending.is_some() {
                        state.worker_running = true;
                        true
                    } else {
                        if self.is_generation_cleared(target_gen) {
                            return Ok(());
                        }
                        return Err("e-stop latch persistence worker stopped".to_string());
                    }
                } else {
                    false
                }
            };
            if needs_recovery {
                spawn_fallback_persist_thread(self.clone());
            }
            if rx.changed().await.is_err() {
                return Err("e-stop latch persistence notifier closed".to_string());
            }
        }
    }

    /// Total number of coalesced persistence workers spawned for this lease.
    #[doc(hidden)]
    #[cfg(any(test, feature = "test-seam"))]
    pub fn persist_worker_spawns_for_test(&self) -> u64 {
        self.persister
            .state
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .worker_spawns
    }

    /// Engage the e-stop for `session` using the default reason and persist
    /// `<data_dir>/estop.latch` when configured.
    pub fn engage(&self, session: &str) -> SafeFrame {
        self.engage_with_reason(session, DEFAULT_ENGAGE_REASON)
    }

    /// Engage the e-stop for `session` with `reason` in memory and persist
    /// `<data_dir>/estop.latch` when configured.
    pub fn engage_with_reason(&self, session: &str, reason: &str) -> SafeFrame {
        let (safe, engage_gen) = self.engage_in_memory(session);
        self.persist_engaged(session, reason, engage_gen);
        safe
    }

    /// Clear the e-stop latch using a two-phase marker move
    /// (`estop.latch` -> `estop.latch.clearing`), unlinking and fsyncing the
    /// parent directory before clearing in-memory state. If unlink or parent
    /// directory sync fails, or if a concurrent engage overtakes the clear,
    /// `estop.latch` is preserved/restored on disk and in-memory state remains
    /// engaged.
    pub fn clear(&self) -> Result<ClearOutcome, RemotedError> {
        self.clear_with_shutdown(None)
    }

    /// [`Self::clear`] with an optional host shutdown flag.
    ///
    /// When a durable latch file is configured and a clearing marker is present
    /// on disk, the atomic admission step (`ShutdownFlag::try_admit_clear`)
    /// immediately before unlinking `estop.latch.clearing` is the commit point
    /// that orders the clear against host shutdown. Once admitted, shutdown
    /// does not roll back the clear. When no durable marker is removed (either
    /// no latch file is configured, or an in-memory engage has not yet reached
    /// disk), the same atomic admission step runs under `self.lease`
    /// immediately before clearing in-memory state.
    pub(crate) fn clear_with_shutdown(
        &self,
        shutdown: Option<&crate::host::ShutdownFlag>,
    ) -> Result<ClearOutcome, RemotedError> {
        self.clear_with_all_hooks_and_shutdown(
            || {},
            |_| {},
            || {},
            private_file::sync_parent_dir,
            shutdown,
        )
    }

    #[cfg(test)]
    fn clear_with_hooks(
        &self,
        before_unlink: impl FnOnce(&Path),
        sync_dir: impl FnOnce(&Path) -> io::Result<()>,
    ) -> Result<ClearOutcome, RemotedError> {
        self.clear_with_all_hooks_and_shutdown(|| {}, before_unlink, || {}, sync_dir, None)
    }

    #[cfg(test)]
    fn clear_with_hooks_and_shutdown(
        &self,
        before_latch_io: impl FnOnce(),
        before_unlink: impl FnOnce(&Path),
        sync_dir: impl FnOnce(&Path) -> io::Result<()>,
        shutdown: Option<&crate::host::ShutdownFlag>,
    ) -> Result<ClearOutcome, RemotedError> {
        self.clear_with_all_hooks_and_shutdown(
            before_latch_io,
            before_unlink,
            || {},
            sync_dir,
            shutdown,
        )
    }

    fn clear_with_all_hooks_and_shutdown(
        &self,
        before_latch_io: impl FnOnce(),
        before_unlink: impl FnOnce(&Path),
        after_admit: impl FnOnce(),
        sync_dir: impl FnOnce(&Path) -> io::Result<()>,
        shutdown: Option<&crate::host::ShutdownFlag>,
    ) -> Result<ClearOutcome, RemotedError> {
        if crate::act_verbs::is_shutting_down(shutdown) {
            return Err(RemotedError::EstopClearShuttingDown);
        }
        before_latch_io();
        let seen_seq = self.engage_seq.load(Ordering::SeqCst);
        let _io = self
            .latch_io
            .lock()
            .map_err(|_| RemotedError::EstopLatchPoisoned)?;
        if crate::act_verbs::is_shutting_down(shutdown) {
            return Err(RemotedError::EstopClearShuttingDown);
        }
        if self.engage_pending() || self.engage_seq.load(Ordering::SeqCst) != seen_seq {
            return Err(RemotedError::EstopClearOvertaken);
        }
        if self.lease.is_poisoned() {
            return Err(RemotedError::EstopLatchPoisoned);
        }

        let mut recovery_bytes: Option<Vec<u8>> = None;
        let mut removed_durable_latch = false;
        let mut after_admit = Some(after_admit);
        if let Some(path) = &self.latch_file {
            let clearing = clearing_marker_path(path);
            let mut has_clearing_marker = false;
            let current_actor = self
                .latched_actor()
                .unwrap_or_else(|| CORRUPT_LATCH_ACTOR.to_string());
            let record = EstopLatchRecord {
                schema_version: ESTOP_LATCH_SCHEMA_VERSION,
                engaged_at_unix_ms: self.clock.now_ns() / 1_000_000,
                reason: DEFAULT_ENGAGE_REASON.to_string(),
                actor: sanitize_actor(&current_actor),
            };
            let fallback = serialize_latch_record(&record).map_err(RemotedError::EstopLatchIo)?;

            // First check that `path` is not a directory and move it to
            // `<latch>.clearing`. Both paths fail closed on startup.
            match std::fs::symlink_metadata(path) {
                Ok(meta) if meta.is_dir() => {
                    return Err(RemotedError::EstopLatchIo(io::Error::other(
                        "e-stop latch path is a directory",
                    )));
                }
                Ok(_) => {
                    // Preserve original bytes only when it is a verified small
                    // regular file (bounded non-blocking no-follow read); fall
                    // back to a structured record for FIFOs, symlinks, or
                    // oversized corrupt entries.
                    let preserved =
                        read_bounded_regular_file(path, MAX_ESTOP_LATCH_BYTES).unwrap_or(fallback);
                    std::fs::rename(path, &clearing).map_err(RemotedError::EstopLatchIo)?;
                    recovery_bytes = Some(preserved);
                    has_clearing_marker = true;
                }
                Err(err) if err.kind() == io::ErrorKind::NotFound => {
                    if std::fs::symlink_metadata(&clearing).is_ok() {
                        let preserved = read_bounded_regular_file(&clearing, MAX_ESTOP_LATCH_BYTES)
                            .unwrap_or(fallback);
                        recovery_bytes = Some(preserved);
                        has_clearing_marker = true;
                    }
                }
                Err(err) => return Err(RemotedError::EstopLatchIo(err)),
            }

            // Test seam / pre-unlink overtake and atomic shutdown admission:
            // when a clearing marker is present on disk, `try_admit_clear()`
            // immediately before `remove_file(&clearing)` is the single atomic
            // step that orders this clear against host shutdown.
            before_unlink(&clearing);
            if self.engage_pending() || self.engage_seq.load(Ordering::SeqCst) != seen_seq {
                if std::fs::symlink_metadata(&clearing).is_ok() {
                    let _ = std::fs::rename(&clearing, path);
                }
                return Err(RemotedError::EstopClearOvertaken);
            }
            if has_clearing_marker {
                if let Some(flag) = shutdown {
                    if !flag.try_admit_clear() {
                        if std::fs::symlink_metadata(&clearing).is_ok() {
                            if let Err(rename_err) = std::fs::rename(&clearing, path) {
                                tracing::error!(
                                    path = %path.display(),
                                    clearing = %clearing.display(),
                                    error = %rename_err,
                                    "cerulion_remoted: failed to rename clearing marker back to e-stop latch on shutdown; marker remains fail-closed on disk"
                                );
                                return Err(RemotedError::EstopLatchIo(rename_err));
                            }
                        }
                        return Err(RemotedError::EstopClearShuttingDown);
                    }
                    if let Some(hook) = after_admit.take() {
                        hook();
                    }
                }
            } else if crate::act_verbs::is_shutting_down(shutdown) {
                return Err(RemotedError::EstopClearShuttingDown);
            }

            // Remove the clearing marker and sync the parent directory.
            // Winning the atomic step above only ordered the clear ahead of
            // shutdown; unlink/sync failures and concurrent engages keep their
            // existing error and overtake handling.
            match std::fs::remove_file(&clearing) {
                Ok(()) => {
                    removed_durable_latch = true;
                }
                Err(err) if err.kind() == io::ErrorKind::NotFound => {}
                Err(err) => {
                    // Marker still on disk (fail-closed); best-effort restore active name.
                    let _ = std::fs::rename(&clearing, path);
                    return Err(RemotedError::EstopLatchIo(err));
                }
            }
            if let Some(parent) = path.parent().filter(|dir| !dir.as_os_str().is_empty()) {
                if parent.exists() {
                    if let Err(err) = sync_dir(parent) {
                        // Directory sync failed after unlink: restore `estop.latch`
                        // on disk so a daemon restart never sees an absent latch.
                        if let Some(bytes) = &recovery_bytes {
                            if let Err(restore_err) =
                                private_file::write_private_atomic_no_dir_sync(path, bytes)
                            {
                                tracing::error!(
                                    path = %path.display(),
                                    error = %restore_err,
                                    "cerulion_remoted: failed to restore e-stop latch after directory sync error"
                                );
                            }
                        }
                        return Err(RemotedError::EstopLatchIo(err));
                    }
                }
            }
        }

        let mut lease = match self.lease.lock() {
            Ok(guard) => guard,
            Err(_) => {
                if let (Some(path), Some(bytes)) = (&self.latch_file, &recovery_bytes) {
                    let _ = private_file::write_private_atomic(path, bytes);
                }
                return Err(RemotedError::EstopLatchPoisoned);
            }
        };
        if self.engage_pending() || self.engage_seq.load(Ordering::SeqCst) != seen_seq {
            drop(lease);
            // An engage arrived during unlink/sync: restore `estop.latch` while
            // still holding `latch_io` before reporting `EstopClearOvertaken`.
            if let (Some(path), Some(bytes)) = (&self.latch_file, &recovery_bytes) {
                if let Err(restore_err) = private_file::write_private_atomic(path, bytes) {
                    tracing::error!(
                        path = %path.display(),
                        error = %restore_err,
                        "cerulion_remoted: failed to restore e-stop latch after overtaken clear"
                    );
                }
            }
            return Err(RemotedError::EstopClearOvertaken);
        }
        // When no durable latch/marker was unlinked (either no latch file is
        // configured, or an in-memory engage had not yet reached disk), the
        // atomic admission step under `self.lease` immediately before clearing
        // memory is the commit point. When a durable marker was unlinked above,
        // the pre-unlink atomic step already committed and we do not roll back.
        if !removed_durable_latch {
            if let Some(flag) = shutdown {
                if !flag.try_admit_clear() {
                    return Err(RemotedError::EstopClearShuttingDown);
                }
                if let Some(hook) = after_admit.take() {
                    hook();
                }
            }
        }
        let (was_engaged, previous_by) = match lease.estop() {
            EstopState::Clear => (false, None),
            EstopState::Engaged { by } => (true, Some(by.clone())),
        };
        self.cleared_through_seq
            .fetch_max(seen_seq, Ordering::SeqCst);
        lease.clear_estop();
        Ok(ClearOutcome {
            was_engaged,
            previous_by,
            seen_seq,
            removed_durable_latch,
        })
    }

    /// True from when an engage counts itself in until it counts itself out,
    /// after it has engaged the latch and released the lease's lock.
    pub fn engage_pending(&self) -> bool {
        self.engaging.load(Ordering::SeqCst) > 0
    }

    /// Whether the e-stop holds: an engage is counted ([`EstopLease::engage_pending`],
    /// read without the lease's lock and again under it), or the latch reads
    /// engaged under the lock, which is held for those reads only. A poisoned
    /// lock reads engaged.
    pub fn holds(&self) -> bool {
        self.engage_pending() || self.holds_under_lock()
    }

    /// [`EstopLease::holds`] past its lock-free read: under the lease's lock,
    /// an engage is counted or the latch reads engaged. A poisoned lock reads
    /// engaged.
    fn holds_under_lock(&self) -> bool {
        match self.lease.lock() {
            Ok(latch) => self.engage_pending() || !matches!(latch.estop(), EstopState::Clear),
            Err(_) => true,
        }
    }
}

impl From<Arc<Mutex<ControlLease>>> for EstopLease {
    fn from(lease: Arc<Mutex<ControlLease>>) -> Self {
        EstopLease::new(lease)
    }
}

fn restore_latch_with_fallback(path: &Path, bytes: &[u8]) -> io::Result<()> {
    match private_file::write_private_atomic(path, bytes) {
        Ok(()) => Ok(()),
        Err(err) => {
            // Best-effort fail-closed durable marker: startup (`load_latch_file`)
            // treats either `estop.latch` or `estop.latch.clearing` as engaged.
            let clearing = clearing_marker_path(path);
            let _ = private_file::write_private_atomic_no_dir_sync(&clearing, bytes);
            Err(err)
        }
    }
}

fn serialize_latch_record(record: &EstopLatchRecord) -> io::Result<Vec<u8>> {
    let mut bytes = serde_json::to_vec(record)
        .map_err(|err| io::Error::other(format!("serialize e-stop latch record: {err}")))?;
    bytes.push(b'\n');
    Ok(bytes)
}

fn sanitize_latch_field(raw: &str, max_bytes: usize) -> String {
    let cleaned: String = raw
        .chars()
        .map(|ch| if ch.is_control() { ' ' } else { ch })
        .collect();
    let trimmed = cleaned.trim();
    if trimmed.len() <= max_bytes {
        return trimmed.to_string();
    }
    let mut end = max_bytes;
    while end > 0 && !trimmed.is_char_boundary(end) {
        end -= 1;
    }
    trimmed[..end].to_string()
}

fn sanitize_actor(raw: &str) -> String {
    let cleaned = sanitize_latch_field(raw, MAX_LATCH_ACTOR_BYTES);
    if cleaned.is_empty() {
        UNKNOWN_ACTOR.to_string()
    } else {
        cleaned
    }
}

/// Adds one to a count when made and takes it off when dropped.
struct CountedIn<'a>(&'a AtomicUsize);

impl<'a> CountedIn<'a> {
    fn new(count: &'a AtomicUsize) -> Self {
        count.fetch_add(1, Ordering::SeqCst);
        CountedIn(count)
    }
}

impl Drop for CountedIn<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::SeqCst);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc;
    use std::time::{Duration, Instant};

    fn lease() -> EstopLease {
        EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))))
    }

    fn persisted_lease(path: PathBuf, now_ns: u64) -> EstopLease {
        EstopLease::open(
            Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
            path,
            RemotedClock::fixed(now_ns),
        )
    }

    #[test]
    fn a_clear_latch_with_no_engage_counted_does_not_hold() {
        assert!(!lease().holds());
    }

    #[test]
    fn an_engaged_latch_holds() {
        let l = lease();
        l.lock().unwrap().engage_estop("test");
        assert!(!l.engage_pending());
        assert!(l.holds());
    }

    #[test]
    fn a_poisoned_lock_holds() {
        let l = lease();
        let poisoning = l.clone();
        let _ = std::thread::spawn(move || {
            let _held = poisoning.lock().unwrap();
            panic!("poison the lease's lock");
        })
        .join();
        assert!(l.lock().is_err(), "the lock is not poisoned");
        assert!(!l.engage_pending());
        assert!(l.holds());
    }

    #[test]
    fn a_counted_engage_holds_without_the_lease_lock() {
        let l = lease();
        let held = l.lock().unwrap();
        let engaging = l.clone();
        let engager = std::thread::spawn(move || {
            let _ = engaging.engage("test");
        });
        let until = Instant::now() + Duration::from_secs(10);
        while !l.engage_pending() && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(1));
        }
        let counted = l.engage_pending();
        let (tx, rx) = mpsc::channel();
        let reading = l.clone();
        let reader = std::thread::spawn(move || {
            let _ = tx.send(reading.holds());
        });
        let read = rx.recv_timeout(Duration::from_secs(10));
        let latch_clear = matches!(held.estop(), EstopState::Clear);
        drop(held);
        engager.join().unwrap();
        reader.join().unwrap();
        assert!(counted, "the engage was not counted while it waited");
        assert!(
            latch_clear,
            "the latch engaged while the test held its lock"
        );
        assert_eq!(
            read,
            Ok(true),
            "holds() waited for the lease's lock instead of reading the counted engage"
        );
        assert!(l.holds(), "the engage did not engage the latch");
    }

    #[test]
    fn an_engage_counted_while_holds_waits_for_the_lease_lock_holds() {
        let l = lease();
        let held = l.lock().unwrap();
        let started = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();
        let reader = {
            let (l, started) = (l.clone(), started.clone());
            std::thread::spawn(move || {
                started.store(true, Ordering::SeqCst);
                let _ = tx.send(l.holds_under_lock());
            })
        };
        let until = Instant::now() + Duration::from_secs(10);
        while !started.load(Ordering::SeqCst) && Instant::now() < until {
            std::thread::yield_now();
        }
        let reached = started.load(Ordering::SeqCst);
        let early = rx.try_recv().is_ok();
        let counted = CountedIn::new(&l.engaging);
        drop(held);
        let read = rx.recv_timeout(Duration::from_secs(10));
        drop(counted);
        reader.join().unwrap();
        assert!(reached, "the reader thread did not start");
        assert!(!early, "the reader returned while the test held the lock");
        assert_eq!(
            read,
            Ok(true),
            "an engage counted while holds() waited for the lock was missed"
        );
    }

    #[test]
    fn clear_with_shutdown_preserves_latch_at_every_in_flight_point() {
        // 1. Shutdown signaled after rename and before unlink -> rename rolled back.
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let lease = persisted_lease(path.clone(), 1_700_000_000_000_000_000);
        lease.engage_with_reason("operator-01", "before unlink");
        let original = std::fs::read(&path).unwrap();
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());
        let gate_hook = gate.clone();
        let err = lease
            .clear_with_hooks_and_shutdown(
                || {},
                move |_| gate_hook.request(),
                private_file::sync_parent_dir,
                Some(&gate.flag()),
            )
            .unwrap_err();
        assert!(
            matches!(err, RemotedError::EstopClearShuttingDown),
            "{err:?}"
        );
        assert!(lease.holds());
        assert_eq!(std::fs::read(&path).unwrap(), original);
        assert!(!clearing_marker_path(&path).exists());

        // 2. Shutdown signaled during parent-dir sync (after unlink commit, before
        //    lease.lock()) -> durable clear already committed; completes and clears
        //    in-memory latch without rolling back.
        let dir2 = tempfile::tempdir().unwrap();
        let path2 = dir2.path().join("estop.latch");
        let lease2 = persisted_lease(path2.clone(), 1_700_000_000_000_000_000);
        lease2.engage_with_reason("operator-02", "during sync");
        let gate2 = crate::act_verbs::DaemonShutdownGate::new(lease2.clone());
        let gate2_hook = gate2.clone();
        let outcome2 = lease2
            .clear_with_hooks_and_shutdown(
                || {},
                |_| {},
                move |parent| {
                    gate2_hook.request();
                    private_file::sync_parent_dir(parent)
                },
                Some(&gate2.flag()),
            )
            .unwrap();
        assert!(outcome2.was_engaged);
        assert!(outcome2.removed_durable_latch);
        assert!(!lease2.holds());
        assert!(!path2.exists());
        assert!(!clearing_marker_path(&path2).exists());

        // 3. Admitted before shutdown (past entry check), parked waiting on latch_io
        //    -> aborts immediately when latch_io releases after shutdown is requested.
        let dir3 = tempfile::tempdir().unwrap();
        let path3 = dir3.path().join("estop.latch");
        let lease3 = persisted_lease(path3.clone(), 1_700_000_000_000_000_000);
        lease3.engage_with_reason("operator-03", "parked on latch_io");
        let gate3 = crate::act_verbs::DaemonShutdownGate::new(lease3.clone());
        let flag3 = gate3.flag();
        let held_io = lease3.latch_io.lock().unwrap();
        let (entered_tx, entered_rx) = mpsc::channel();
        let lease3_bg = lease3.clone();
        let flag3_bg = Arc::clone(&flag3);
        let handle = std::thread::spawn(move || {
            lease3_bg.clear_with_hooks_and_shutdown(
                move || {
                    let _ = entered_tx.send(());
                },
                |_| {},
                private_file::sync_parent_dir,
                Some(&flag3_bg),
            )
        });
        // Deterministic barrier: worker has passed the entry shutdown check and
        // is entering `self.latch_io.lock()` which we hold.
        entered_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        gate3.request();
        drop(held_io);
        let err3 = handle.join().unwrap().unwrap_err();
        assert!(
            matches!(err3, RemotedError::EstopClearShuttingDown),
            "{err3:?}"
        );
        assert!(lease3.holds());
        assert!(path3.exists());
    }

    #[test]
    fn engage_persists_0600_latch_survives_restart_and_clear_removes_it() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let now_ms = 1_700_000_123_456u64;

        let first = persisted_lease(path.clone(), now_ms * 1_000_000);
        assert!(!first.holds());
        assert!(!path.exists());

        first.engage_with_reason("operator-key-01", "belt jam");
        assert!(first.holds());
        assert!(path.exists());

        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt as _;
            let mode = std::fs::metadata(&path).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode, 0o600, "latch file must be mode 0600");
        }

        let raw = std::fs::read(&path).unwrap();
        let record = EstopLatchRecord::parse_strict(&raw).unwrap();
        assert_eq!(
            record,
            EstopLatchRecord {
                schema_version: ESTOP_LATCH_SCHEMA_VERSION,
                engaged_at_unix_ms: now_ms,
                reason: "belt jam".to_string(),
                actor: "operator-key-01".to_string(),
            }
        );

        // Simulated restart from the same data directory starts engaged.
        let restarted = persisted_lease(path.clone(), (now_ms + 5000) * 1_000_000);
        assert!(restarted.holds());
        assert_eq!(
            restarted.latched_actor().as_deref(),
            Some("operator-key-01")
        );
        assert_eq!(restarted.engage_seq(), 1);

        // Authorized clear removes the file and clears in-memory state.
        let cleared = restarted.clear().unwrap();
        assert!(cleared.was_engaged);
        assert_eq!(cleared.previous_by.as_deref(), Some("operator-key-01"));
        assert!(!restarted.holds());
        assert!(!path.exists());
        assert!(!clearing_marker_path(&path).exists());

        // Restarting again after clear starts clear.
        let after_clear = persisted_lease(path, (now_ms + 10_000) * 1_000_000);
        assert!(!after_clear.holds());
    }

    #[test]
    fn corrupt_truncated_wrong_schema_and_wrong_type_latch_files_fail_closed() {
        let bad_payloads: &[&[u8]] = &[
            b"",
            b"{",
            b"not json at all",
            br#"{"schema_version":2,"engaged_at_unix_ms":1,"reason":"x","actor":"a"}"#,
            br#"{"schema_version":1,"engaged_at_unix_ms":1,"reason":"x","actor":""}"#,
            br#"{"schema_version":1,"engaged_at_unix_ms":1,"reason":"x","actor":"a","extra":true}"#,
            br#"{"schema_version":1,"engaged_at_unix_ms":1,"reason":"bad\nline","actor":"a"}"#,
        ];

        for payload in bad_payloads {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("estop.latch");
            std::fs::write(&path, payload).unwrap();
            let loaded = persisted_lease(path.clone(), 0);
            assert!(
                loaded.holds(),
                "corrupt payload {:?} must fail closed",
                String::from_utf8_lossy(payload)
            );
            assert_eq!(loaded.latched_actor().as_deref(), Some(CORRUPT_LATCH_ACTOR));
            // Clearing a corrupt regular file still removes it and clears the latch.
            let cleared = loaded.clear().unwrap();
            assert!(cleared.was_engaged);
            assert!(!loaded.holds());
            assert!(!path.exists());
        }

        // Oversized latch file fails closed.
        {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("estop.latch");
            std::fs::write(&path, vec![b' '; MAX_ESTOP_LATCH_BYTES + 1]).unwrap();
            let loaded = persisted_lease(path, 0);
            assert!(loaded.holds(), "oversized latch file must fail closed");
        }

        // Wrong-type entry (directory at latch path) fails closed on load AND
        // refuses to clear because unlink fails.
        {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("estop.latch");
            std::fs::create_dir(&path).unwrap();
            let loaded = persisted_lease(path.clone(), 0);
            assert!(loaded.holds(), "directory at latch path must fail closed");
            assert!(
                matches!(loaded.clear(), Err(RemotedError::EstopLatchIo(_))),
                "clear must fail when latch path cannot be unlinked"
            );
            assert!(
                loaded.holds(),
                "failed unlink must leave e-stop engaged in memory"
            );
            assert!(path.is_dir());
        }

        // Symlink at latch path fails closed on load.
        #[cfg(unix)]
        {
            let dir = tempfile::tempdir().unwrap();
            let target = dir.path().join("target");
            let valid = serialize_latch_record(&EstopLatchRecord {
                schema_version: ESTOP_LATCH_SCHEMA_VERSION,
                engaged_at_unix_ms: 42,
                reason: "ok".into(),
                actor: "actor".into(),
            })
            .unwrap();
            std::fs::write(&target, valid).unwrap();
            let link = dir.path().join("estop.latch");
            std::os::unix::fs::symlink(&target, &link).unwrap();
            let loaded = persisted_lease(link, 0);
            assert!(loaded.holds(), "symlink at latch path must fail closed");
            assert_eq!(loaded.latched_actor().as_deref(), Some(CORRUPT_LATCH_ACTOR));
        }
    }

    #[test]
    fn incomplete_clear_marker_on_startup_fails_closed() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let clearing = clearing_marker_path(&path);
        let record = serialize_latch_record(&EstopLatchRecord {
            schema_version: ESTOP_LATCH_SCHEMA_VERSION,
            engaged_at_unix_ms: 99,
            reason: "prior stop".into(),
            actor: "operator-1".into(),
        })
        .unwrap();
        std::fs::write(&clearing, record).unwrap();
        assert!(!path.exists());
        let loaded = persisted_lease(path, 0);
        assert!(loaded.holds(), "incomplete clear marker must fail closed");
        assert_eq!(loaded.latched_actor().as_deref(), Some("operator-1"));
    }

    #[test]
    fn dir_sync_failure_after_unlink_restores_latch_so_restart_stays_engaged() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let l = persisted_lease(path.clone(), 1_000_000);
        l.engage_with_reason("operator-1", "halt");
        assert!(path.exists());

        let err = l
            .clear_with_hooks(
                |_| {},
                |_| Err(io::Error::other("injected parent dir sync failure")),
            )
            .unwrap_err();
        assert!(matches!(err, RemotedError::EstopLatchIo(_)));
        assert!(l.holds(), "in-memory latch stays engaged");
        assert!(
            path.exists(),
            "latch file must be restored on disk after dir sync failure"
        );

        let restarted = persisted_lease(path, 2_000_000);
        assert!(
            restarted.holds(),
            "daemon restart after failed dir-sync clear must still start engaged"
        );
    }

    #[test]
    fn concurrent_engage_between_clear_check_and_unlink_preserves_latch_on_disk() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let l = persisted_lease(path.clone(), 1_000_000);
        l.engage_with_reason("operator-1", "first");
        assert!(path.exists());

        let concurrent = l.clone();
        let err = l
            .clear_with_hooks(
                |clearing| {
                    // During the two-phase clear window, the clearing marker is
                    // on disk (so a crash fails closed) and a new engage lands.
                    assert!(
                        clearing.exists(),
                        "clearing marker must exist before unlink"
                    );
                    let _ = concurrent.engage_in_memory("operator-2");
                },
                private_file::sync_parent_dir,
            )
            .unwrap_err();
        assert!(matches!(err, RemotedError::EstopClearOvertaken));
        assert!(l.holds());
        assert!(
            path.exists(),
            "overtaken clear must roll back clearing marker to estop.latch"
        );
        assert!(!clearing_marker_path(&path).exists());

        let restarted = persisted_lease(path, 2_000_000);
        assert!(
            restarted.holds(),
            "daemon restart after overtaken clear must still start engaged"
        );
    }

    #[test]
    fn delayed_persist_after_authorized_clear_does_not_resurrect_latch() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let l = persisted_lease(path.clone(), 1_000_000);
        let (_, seq1) = l.engage_in_memory("operator-1");
        let cleared = l.clear().unwrap();
        assert!(cleared.was_engaged);
        assert_eq!(cleared.seen_seq, seq1);
        assert!(!l.holds());
        assert!(!path.exists());

        // Delayed persistence for seq1 must see cleared_through_seq >= seq1 and no-op.
        l.persist_engaged("operator-1", "late write", seq1);
        assert!(!l.holds());
        assert!(
            !path.exists(),
            "late persist must not resurrect cleared latch"
        );
    }

    #[test]
    fn clear_refuses_when_an_engage_is_in_flight() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let l = persisted_lease(path.clone(), 1_000_000);
        l.engage("first");
        let _pending = CountedIn::new(&l.engaging);
        assert!(matches!(l.clear(), Err(RemotedError::EstopClearOvertaken)));
        assert!(l.holds());
        assert!(
            path.exists(),
            "overtaken clear must leave latch file intact"
        );
    }

    #[test]
    fn clear_handles_fifo_symlink_and_oversized_corrupt_latch_without_hanging() {
        // Oversized corrupt file: fails closed on startup, clears cleanly, and
        // on simulated dir-sync error restores a small structured fallback record.
        let dir = tempfile::tempdir().unwrap();
        let oversized = dir.path().join("estop.latch");
        std::fs::write(&oversized, vec![b'x'; MAX_ESTOP_LATCH_BYTES + 65_536]).unwrap();
        let lease = persisted_lease(oversized.clone(), 1_000_000);
        assert!(lease.holds(), "oversized latch must fail closed on startup");
        let err = lease
            .clear_with_hooks(
                |_| {},
                |_| Err(io::Error::other("simulated dir sync error")),
            )
            .unwrap_err();
        assert!(matches!(err, RemotedError::EstopLatchIo(_)));
        let restored_len = std::fs::metadata(&oversized).unwrap().len();
        assert!(
            restored_len <= MAX_ESTOP_LATCH_BYTES as u64,
            "oversized file must be replaced by bounded fallback record, got {restored_len} bytes"
        );
        lease.clear().expect("authorized clear succeeds");
        assert!(!lease.holds());
        assert!(!oversized.exists());

        // Unix FIFO and symlink: neither blocks nor follows target during clear.
        #[cfg(unix)]
        {
            use std::ffi::CString;
            use std::os::unix::ffi::OsStrExt as _;

            let fifo_dir = tempfile::tempdir().unwrap();
            let fifo_path = fifo_dir.path().join("estop.latch");
            let c_path = CString::new(fifo_path.as_os_str().as_bytes()).unwrap();
            let rc = unsafe { libc::mkfifo(c_path.as_ptr(), 0o600) };
            assert_eq!(rc, 0, "mkfifo failed: {}", io::Error::last_os_error());

            let fifo_lease = persisted_lease(fifo_path.clone(), 2_000_000);
            assert!(fifo_lease.holds(), "FIFO latch must fail closed on startup");
            let cleared = fifo_lease
                .clear()
                .expect("clearing FIFO latch must not hang");
            assert!(cleared.was_engaged);
            assert!(!fifo_lease.holds());
            assert!(std::fs::symlink_metadata(&fifo_path).is_err());

            let sym_dir = tempfile::tempdir().unwrap();
            let target = sym_dir.path().join("target.txt");
            std::fs::write(&target, b"do-not-follow").unwrap();
            let sym_path = sym_dir.path().join("estop.latch");
            std::os::unix::fs::symlink(&target, &sym_path).unwrap();
            let sym_lease = persisted_lease(sym_path.clone(), 3_000_000);
            assert!(
                sym_lease.holds(),
                "symlink latch must fail closed on startup"
            );
            sym_lease.clear().expect("clearing symlink latch succeeds");
            assert!(!sym_lease.holds());
            assert!(std::fs::symlink_metadata(&sym_path).is_err());
            assert_eq!(
                std::fs::read(&target).unwrap(),
                b"do-not-follow",
                "clearing symlink must not alter its target"
            );
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn coalesced_persist_bounds_blocking_workers_under_repeated_stops() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let entered = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let release = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
        let lease = persisted_lease(path.clone(), 1_000_000).with_on_persist_for_test({
            let (entered, release) = (entered.clone(), release.clone());
            move || {
                entered.store(true, Ordering::SeqCst);
                let (lock, wake) = &*release;
                let guard = lock.lock().unwrap();
                let _ = wake
                    .wait_timeout_while(guard, std::time::Duration::from_secs(30), |done| !*done)
                    .unwrap();
            }
        });
        let handle = tokio::runtime::Handle::current();

        // First stop starts the single worker and stalls inside the hook.
        let (_, seq1) = lease.engage_in_memory("actor-1");
        lease.schedule_persist("actor-1", "rcp estop", seq1, &handle);
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !entered.load(Ordering::SeqCst) {
            assert!(std::time::Instant::now() < deadline);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }

        // Flood 50 more stops while the single worker is stalled: all coalesce
        // into one pending slot with ZERO additional blocking tasks spawned.
        let mut last_seq = seq1;
        for i in 0..50 {
            let (_, seq) = lease.engage_in_memory(&format!("actor-{i}"));
            lease.schedule_persist(&format!("actor-{i}"), "rcp estop", seq, &handle);
            last_seq = seq;
        }
        assert_eq!(
            lease.persist_worker_spawns_for_test(),
            1,
            "repeated stops must coalesce onto a single blocking worker"
        );

        // Release the hook and verify waiters for every generation resolve Ok.
        {
            let (lock, wake) = &*release;
            *lock.lock().unwrap() = true;
            wake.notify_all();
        }
        tokio::time::timeout(
            std::time::Duration::from_secs(5),
            lease.wait_for_persist(last_seq),
        )
        .await
        .expect("wait_for_persist finishes")
        .expect("coalesced persist succeeds");
        assert!(path.exists());
    }

    #[test]
    fn persisted_fencing_counter_survives_restart_and_fails_closed_when_corrupt() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let fencing_path = dir.path().join(LEASE_FENCING_FILENAME);

        let mono1 = MonotonicClock::fixed(1_000_000_000);
        let first =
            persisted_lease(latch_path.clone(), 10_000_000_000).with_monotonic_clock(mono1.clone());
        assert_eq!(first.fencing_file(), Some(fencing_path.as_path()));
        assert!(!fencing_path.exists());

        // Grant token 1, renew (no token bump), preempt to token 2.
        let (out1, _, _) = first
            .acquire_control_lease("op-a", LeaseRole::Operator, 5_000_000_000, false)
            .unwrap();
        assert_eq!(
            out1,
            AcquireOutcome::Granted {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
            }
        );
        assert!(fencing_path.exists());
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt as _;
            let mode = std::fs::metadata(&fencing_path)
                .unwrap()
                .permissions()
                .mode()
                & 0o777;
            assert_eq!(mode, 0o600, "lease.fencing must be mode 0600");
        }

        let (renewed, _, _) = first
            .acquire_control_lease("op-a", LeaseRole::Operator, 5_000_000_000, false)
            .unwrap();
        assert_eq!(
            renewed,
            AcquireOutcome::Renewed {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
            }
        );

        let (stolen, _, _) = first
            .acquire_control_lease("owner", LeaseRole::Supervisor, 5_000_000_000, true)
            .unwrap();
        assert_eq!(
            stolen,
            AcquireOutcome::Stolen {
                from: "op-a".to_string(),
                lease_id: "lease-2".to_string(),
                fencing_token: 2,
            }
        );

        // Simulated restart of remoted loads token 2 and mints token 3 on first acquire.
        let restarted = persisted_lease(latch_path.clone(), 20_000_000_000)
            .with_monotonic_clock(MonotonicClock::fixed(500_000_000));
        assert_eq!(restarted.lock().unwrap().fencing_token(), 2);
        let (out3, _, _) = restarted
            .acquire_control_lease("op-b", LeaseRole::Operator, 5_000_000_000, false)
            .unwrap();
        assert_eq!(
            out3,
            AcquireOutcome::Granted {
                lease_id: "lease-3".to_string(),
                fencing_token: 3,
            }
        );

        // Corrupt lease.fencing fails closed on startup (refuses new grants).
        for bad in [
            b"".as_slice(),
            b"{not json",
            br#"{"schema_version":2,"fencing_token":5}"#,
            br#"{"schema_version":1,"fencing_token":5,"extra":1}"#,
        ] {
            let bad_dir = tempfile::tempdir().unwrap();
            let bad_latch = bad_dir.path().join("estop.latch");
            let bad_fencing = bad_dir.path().join(LEASE_FENCING_FILENAME);
            std::fs::write(&bad_fencing, bad).unwrap();
            let loaded = persisted_lease(bad_latch, 0);
            let err = loaded
                .acquire_control_lease("op-a", LeaseRole::Operator, 5_000_000_000, false)
                .unwrap_err();
            assert!(
                err.to_string().contains("lease.fencing"),
                "corrupt fencing file must fail closed: {err}"
            );
        }

        // Write failure (directory at lease.fencing) refuses grant without mutating memory.
        let dir_err = tempfile::tempdir().unwrap();
        let err_latch = dir_err.path().join("estop.latch");
        let err_fencing = dir_err.path().join(LEASE_FENCING_FILENAME);
        let clean = persisted_lease(err_latch, 0);
        std::fs::create_dir(&err_fencing).unwrap();
        let err = clean
            .acquire_control_lease("op-a", LeaseRole::Operator, 5_000_000_000, false)
            .unwrap_err();
        assert!(err.to_string().contains("lease.fencing"), "{err}");
        assert!(clean.lock().unwrap().holder().is_none());
        assert_eq!(clean.lock().unwrap().fencing_token(), 0);
    }

    #[test]
    fn wall_clock_steps_do_not_distort_monotonic_lease_expiry() {
        let base_wall = 10_000_000_000_000u64;
        let wall = RemotedClock::fixed(base_wall);
        let mono = MonotonicClock::fixed(10_000_000_000);
        let l = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(5_000_000_000))))
            .with_clock(wall.clone())
            .with_monotonic_clock(mono.clone());

        let (out, _, _) = l
            .acquire_control_lease("op-a", LeaseRole::Operator, 5_000_000_000, false)
            .unwrap();
        assert_eq!(
            out,
            AcquireOutcome::Granted {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
            }
        );

        // Step wall clock forward +1 hour and backward -1 hour without moving monotonic clock.
        wall.set(base_wall + 3_600_000_000_000);
        assert!(
            matches!(
                l.evaluate_rcp_lease_headers("op-a"),
                RcpLeaseHeaders::Active {
                    fencing_token: 1,
                    remaining_ms: 5_000,
                    ..
                }
            ),
            "forward wall-clock step must not expire lease"
        );
        wall.set(base_wall - 3_600_000_000_000);
        assert!(
            matches!(
                l.evaluate_rcp_lease_headers("op-a"),
                RcpLeaseHeaders::Active {
                    fencing_token: 1,
                    remaining_ms: 5_000,
                    ..
                }
            ),
            "backward wall-clock step must not distort remaining TTL"
        );

        // Advance monotonic clock past 5s TTL -> expires and lazily evicts holder.
        mono.advance(5_000_000_001);
        assert_eq!(
            l.evaluate_rcp_lease_headers("op-a"),
            RcpLeaseHeaders::Clear {
                high_water_token: 1
            }
        );
        assert!(
            l.lock().unwrap().holder().is_none(),
            "expired holder must be lazily evicted"
        );
    }

    #[test]
    fn clear_with_shutdown_pre_unlink_rename_back_failure_keeps_fail_closed_marker() {
        let dir = tempfile::tempdir().unwrap();
        let latch_dir = dir.path().join("latch_state");
        std::fs::create_dir(&latch_dir).unwrap();
        let latch_path = latch_dir.join("estop.latch");
        let clearing_path = clearing_marker_path(&latch_path);
        let lease = persisted_lease(latch_path.clone(), 1_000_000);
        lease.engage_with_reason("desk-a", "pre-unlink rename-back failure test");
        assert!(lease.holds());
        assert!(latch_path.exists());

        let shutdown = Arc::new(crate::host::ShutdownFlag::new());
        let shutdown_for_hook = Arc::clone(&shutdown);
        let latch_path_for_hook = latch_path.clone();
        let err = lease
            .clear_with_hooks_and_shutdown(
                || {},
                move |_| {
                    // Rename to `.clearing` already happened; now shutdown fires
                    // AND a directory occupies `estop.latch` so renaming
                    // `.clearing` back to `estop.latch` fails regardless of
                    // user/root permissions.
                    shutdown_for_hook.request();
                    std::fs::create_dir(&latch_path_for_hook).unwrap();
                },
                private_file::sync_parent_dir,
                Some(&shutdown),
            )
            .unwrap_err();

        assert!(
            matches!(err, RemotedError::EstopLatchIo(_)),
            "rename-back I/O failure must surface as EstopLatchIo: {err:?}"
        );
        assert!(
            lease.holds(),
            "in-memory e-stop must remain engaged when rename-back fails"
        );
        assert!(
            clearing_path.exists(),
            "failed rename-back must leave the fail-closed .clearing marker on disk"
        );
    }

    #[test]
    fn clear_with_shutdown_without_latch_file_refuses_under_lease_lock() {
        let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
        lease.engage("desk-no-file");
        assert!(lease.holds());

        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());
        let flag = gate.flag();
        let held_lease = lease.lease.lock().unwrap();
        let (entered_tx, entered_rx) = mpsc::channel();
        let lease_bg = lease.clone();
        let flag_bg = Arc::clone(&flag);
        let handle = std::thread::spawn(move || {
            lease_bg.clear_with_hooks_and_shutdown(
                move || {
                    let _ = entered_tx.send(());
                },
                |_| {},
                private_file::sync_parent_dir,
                Some(&flag_bg),
            )
        });
        entered_rx.recv_timeout(Duration::from_secs(5)).unwrap();
        // Wait until worker is past `latch_io` and blocked on `self.lease.lock()`.
        // Since we hold `held_lease`, flipping shutdown now guarantees the
        // under-lease-lock check is the one that observes shutdown.
        gate.request();
        drop(held_lease);
        let err = handle.join().unwrap().unwrap_err();
        assert!(
            matches!(err, RemotedError::EstopClearShuttingDown),
            "{err:?}"
        );
        assert!(lease.holds(), "in-memory e-stop must stay engaged");
    }

    #[test]
    fn clear_with_shutdown_refuses_under_lease_lock_when_latch_file_configured_but_not_yet_on_disk()
    {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let lease = persisted_lease(latch_path.clone(), 1_000_000);
        // Engage only in memory (simulating pending background persistence):
        // neither `estop.latch` nor `estop.latch.clearing` exists on disk.
        let _ = lease.engage_in_memory("desk-pending-persist");
        assert!(lease.holds());
        assert!(!latch_path.exists());
        assert!(!clearing_marker_path(&latch_path).exists());

        let shutdown = Arc::new(crate::host::ShutdownFlag::new());
        let shutdown_for_hook = Arc::clone(&shutdown);
        let err = lease
            .clear_with_hooks_and_shutdown(
                || {},
                |_| {},
                move |parent| {
                    // `remove_file(&clearing)` saw NotFound (`removed_durable_latch == false`);
                    // shutdown arrives before `self.lease.lock()`. Because no durable latch
                    // was unlinked, the in-memory clear under `self.lease` is the commit
                    // point and must refuse.
                    shutdown_for_hook.request();
                    private_file::sync_parent_dir(parent)
                },
                Some(&shutdown),
            )
            .unwrap_err();
        assert!(
            matches!(err, RemotedError::EstopClearShuttingDown),
            "must refuse under self.lease when no durable latch was unlinked: {err:?}"
        );
        assert!(
            lease.holds(),
            "in-memory e-stop must remain engaged when refused before in-memory commit"
        );
    }

    #[test]
    fn shutdown_flag_atomic_word_orders_repeated_clears_against_shutdown() {
        let flag = crate::host::ShutdownFlag::new();
        assert!(!flag.is_requested());
        assert_eq!(flag.clear_generation(), 0);

        assert!(flag.try_admit_clear());
        assert_eq!(flag.clear_generation(), 1);
        assert!(!flag.is_requested());

        assert!(flag.try_admit_clear());
        assert_eq!(flag.clear_generation(), 2);
        assert!(!flag.is_requested());

        flag.request();
        assert!(flag.is_requested());
        assert_eq!(flag.clear_generation(), 2);

        assert!(!flag.try_admit_clear());
        assert!(!flag.try_admit_clear());
        assert_eq!(flag.clear_generation(), 2);

        // Idempotent shutdown request keeps the bit set and generation intact.
        flag.request();
        assert!(flag.is_requested());
        assert_eq!(flag.clear_generation(), 2);
    }

    #[test]
    fn clear_atomic_admission_shutdown_wins_before_unlink_refuses_and_restores_latch() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let clearing_path = clearing_marker_path(&latch_path);
        let lease = persisted_lease(latch_path.clone(), 1_000_000);
        lease.engage_with_reason("desk-a", "shutdown wins atomic step");
        assert!(lease.holds());
        assert!(latch_path.exists());

        let shutdown = Arc::new(crate::host::ShutdownFlag::new());
        let shutdown_for_hook = Arc::clone(&shutdown);
        let err = lease
            .clear_with_all_hooks_and_shutdown(
                || {},
                move |_| {
                    // Shutdown wins the atomic word immediately before clear's CAS.
                    shutdown_for_hook.request();
                },
                || panic!("after_admit must not run when shutdown won the atomic step"),
                private_file::sync_parent_dir,
                Some(&shutdown),
            )
            .unwrap_err();

        assert!(
            matches!(err, RemotedError::EstopClearShuttingDown),
            "expected EstopClearShuttingDown when shutdown wins atomic step, got: {err:?}"
        );
        assert!(shutdown.is_requested());
        assert_eq!(shutdown.clear_generation(), 0);
        assert!(lease.holds(), "in-memory e-stop must remain engaged");
        assert!(
            latch_path.exists(),
            "estop.latch must be restored when shutdown wins the atomic step"
        );
        assert!(
            !clearing_path.exists(),
            "estop.latch.clearing must be renamed back to estop.latch"
        );
    }

    #[test]
    fn clear_atomic_admission_clear_wins_before_shutdown_commits_without_rollback() {
        // 1. Durable latch path: clear wins the pre-unlink atomic CAS, then
        // shutdown fires immediately before `remove_file(&clearing)`. Clear
        // must finish without rollback.
        {
            let dir = tempfile::tempdir().unwrap();
            let latch_path = dir.path().join("estop.latch");
            let clearing_path = clearing_marker_path(&latch_path);
            let lease = persisted_lease(latch_path.clone(), 1_000_000);
            lease.engage_with_reason("desk-durable", "clear wins atomic step");
            assert!(lease.holds());
            assert!(latch_path.exists());

            let shutdown = Arc::new(crate::host::ShutdownFlag::new());
            let shutdown_for_hook = Arc::clone(&shutdown);
            let outcome = lease
                .clear_with_all_hooks_and_shutdown(
                    || {},
                    |_| {},
                    move || {
                        // Shutdown arrives immediately after clear won the atomic CAS.
                        shutdown_for_hook.request();
                    },
                    private_file::sync_parent_dir,
                    Some(&shutdown),
                )
                .expect("clear that won the atomic step must commit without rollback");

            assert!(outcome.was_engaged);
            assert!(outcome.removed_durable_latch);
            assert!(!lease.holds(), "in-memory e-stop must be cleared");
            assert!(!latch_path.exists(), "estop.latch must be removed");
            assert!(
                !clearing_path.exists(),
                "estop.latch.clearing must be removed"
            );
            assert!(shutdown.is_requested());
            assert_eq!(shutdown.clear_generation(), 1);
        }

        // 2. In-memory path (no latch file): clear wins the under-lease-lock
        // atomic CAS, then shutdown fires immediately before `lease.clear_estop()`.
        {
            let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(1_000_000_000))));
            lease.engage("desk-in-memory");
            assert!(lease.holds());

            let shutdown = Arc::new(crate::host::ShutdownFlag::new());
            let shutdown_for_hook = Arc::clone(&shutdown);
            let outcome = lease
                .clear_with_all_hooks_and_shutdown(
                    || {},
                    |_| {},
                    move || {
                        shutdown_for_hook.request();
                    },
                    private_file::sync_parent_dir,
                    Some(&shutdown),
                )
                .expect("in-memory clear that won the atomic step must commit");

            assert!(outcome.was_engaged);
            assert!(!outcome.removed_durable_latch);
            assert!(!lease.holds(), "in-memory e-stop must be cleared");
            assert!(shutdown.is_requested());
            assert_eq!(shutdown.clear_generation(), 1);
        }
    }

    #[test]
    fn second_clear_after_successful_clear_still_races_shutdown_correctly() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let clearing_path = clearing_marker_path(&latch_path);
        let lease = persisted_lease(latch_path.clone(), 1_000_000);
        let shutdown = Arc::new(crate::host::ShutdownFlag::new());

        // Clear #1 succeeds and advances the generation counter without leaving
        // any sticky committing state.
        lease.engage_with_reason("desk-1", "engage 1");
        let first = lease
            .clear_with_shutdown(Some(&shutdown))
            .expect("first clear must succeed");
        assert!(first.was_engaged);
        assert!(first.removed_durable_latch);
        assert!(!lease.holds());
        assert!(!latch_path.exists());
        assert_eq!(shutdown.clear_generation(), 1);

        // Clear #2 succeeds on a fresh engage.
        lease.engage_with_reason("desk-2", "engage 2");
        let second = lease
            .clear_with_shutdown(Some(&shutdown))
            .expect("second clear must succeed without sticky committing state");
        assert!(second.was_engaged);
        assert!(second.removed_durable_latch);
        assert!(!lease.holds());
        assert!(!latch_path.exists());
        assert_eq!(shutdown.clear_generation(), 2);

        // Clear #3 races shutdown at the atomic step and loses cleanly.
        lease.engage_with_reason("desk-3", "engage 3");
        let shutdown_for_hook = Arc::clone(&shutdown);
        let err = lease
            .clear_with_all_hooks_and_shutdown(
                || {},
                move |_| {
                    shutdown_for_hook.request();
                },
                || panic!("after_admit must not run when shutdown won"),
                private_file::sync_parent_dir,
                Some(&shutdown),
            )
            .unwrap_err();
        assert!(
            matches!(err, RemotedError::EstopClearShuttingDown),
            "third clear must lose to shutdown: {err:?}"
        );
        assert!(lease.holds());
        assert!(latch_path.exists());
        assert!(!clearing_path.exists());
        assert_eq!(shutdown.clear_generation(), 2);
    }
}
