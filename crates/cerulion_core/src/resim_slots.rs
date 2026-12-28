// SPDX-License-Identifier: AGPL-3.0-only
//! Private shared-memory namespace slots for deterministic replay processes.
//!
//! Both `cerulion bag play --resim` and `rmw_cerulion` delivery replay
//! (`CERULION_RMW_REPLAY` / `cerulion ros2 run --replay-deliveries`) run on
//! one of [`RESIM_NAMESPACE_SLOTS`] fixed-width hex iceoryx2 prefixes
//! (`cer_resim_<slot:08x>_`), serialized by an exclusive `flock` on
//! `cer_resim_<slot:08x>.lock` in [`resim_slot_lock_dir`].
//!
//! Keeping the slot constants, lock protocol, ownership metadata, reclaim
//! path, and process-wide transport initializer here guarantees that native
//! resims, ROS 2 delivery replays, `cerulion clean`, `cerulion doctor`, and
//! `graph run` exit hygiene share one namespace pool and one safety contract.

use std::path::{Path, PathBuf};
#[cfg(unix)]
use std::time::Duration;

#[cfg(unix)]
use std::collections::BTreeMap;
#[cfg(unix)]
use std::io::{Read, Seek, SeekFrom, Write};
#[cfg(unix)]
use std::ops::Range;
#[cfg(unix)]
use std::os::fd::AsRawFd;
#[cfg(unix)]
use std::sync::{Arc, Mutex};
#[cfg(unix)]
use std::time::Instant;

use iceoryx2::config::Config;

#[cfg(unix)]
use iceoryx2::node::{Node, NodeState};
#[cfg(unix)]
use iceoryx2::prelude::CallbackProgression;
#[cfg(unix)]
use iceoryx2::service::ipc_threadsafe::Service as CerService;

#[cfg(unix)]
use crate::transport::dead_node_sweep::{
    cleanup_dead_nodes_bounded, BoundedCleanup, STARTUP_DEAD_NODE_SWEEP_BUDGET,
};
#[cfg(unix)]
use crate::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
#[cfg(unix)]
use crate::transport::{TransportConfig, TransportKind, TransportManager, TRANSPORT_KIND};

/// The fixed head of every replay process's private iceoryx2 prefix
/// (`{RESIM_NAMESPACE_MARKER}{slot:08x}_`, see [`resim_namespace_prefix`]).
///
/// iceoryx2 names every node, service, and shared-memory segment
/// `{prefix}{name}` and opens only files carrying its own prefix, so a process
/// on the shared namespace (iceoryx2's default `iox2_`, used by `graph run`,
/// `cerulion-netd`, `cerulion-remoted`, `bagd`, and `topic echo`) cannot open
/// a service a replay creates, and a replay cannot open theirs.
///
/// It diverges from `iox2_` at its first character and from the multi-process
/// planning namespace's `cer_p_` at its fifth, so iceoryx2's string-prefix
/// listing of one namespace never reaches another's files.
pub const RESIM_NAMESPACE_MARKER: &str = "cer_resim_";

/// How many private replay namespaces a machine has. One running replay holds
/// one slot at a time, so at most this many replays run concurrently and
/// residue stays bounded by at most this many namespaces.
pub const RESIM_NAMESPACE_SLOTS: u32 = 256;

/// The macOS directory where `iceoryx2-pal-posix` stores `.shm_state` files.
#[cfg(target_os = "macos")]
const MACOS_SHM_STATE_DIR: &str = "/tmp/";

/// The macOS suffix `iceoryx2-pal-posix` appends to each state file.
#[cfg(target_os = "macos")]
const MACOS_SHM_STATE_SUFFIX: &str = ".shm_state";

/// Maximum `.shm_state` file size read on macOS (matches `shm_state::MAX_STATE_FILE_BYTES`).
#[cfg(target_os = "macos")]
const MACOS_MAX_STATE_FILE_BYTES: u64 = 4096;

/// The private iceoryx2 prefix of replay namespace slot `slot`.
///
/// The slot is rendered as exactly eight lowercase hex digits so every replay
/// prefix has the same length and none is a strict prefix of another.
#[must_use]
pub fn resim_namespace_prefix(slot: u32) -> String {
    format!("{RESIM_NAMESPACE_MARKER}{slot:08x}_")
}

/// The replay namespace slot whose [`resim_namespace_prefix`] `file_name`
/// begins with.
///
/// Returns `None` for other namespaces' files and for a slot's lock file
/// (`cer_resim_{slot:08x}.lock`, which has `.` rather than `_` after the hex).
#[must_use]
pub fn resim_namespace_slot(file_name: &str) -> Option<u32> {
    let rest = file_name.strip_prefix(RESIM_NAMESPACE_MARKER)?;
    let hex = rest.get(..8)?;
    if !rest.get(8..)?.starts_with('_')
        || !hex.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
    {
        return None;
    }
    u32::from_str_radix(hex, 16).ok()
}

/// Build the iceoryx2 config of replay namespace slot `slot` from `base`.
///
/// Preserves the host's resolved config (including `root_path`), overriding
/// only `global.prefix` with [`resim_namespace_prefix`].
pub fn resim_ix_config(base: &Config, slot: u32) -> Result<Config, String> {
    use iceoryx2::prelude::{FileName, SemanticString};
    let prefix = resim_namespace_prefix(slot);
    let file_name = FileName::new(prefix.as_bytes()).map_err(|e| {
        format!(
            "cannot build the resim's private iceoryx2 prefix '{prefix}': iceoryx2 rejects it \
             ({e:?})"
        )
    })?;
    let mut ix_config = base.clone();
    ix_config.global.prefix = file_name;
    Ok(ix_config)
}

/// The directory that holds this machine's shared-memory segment names:
/// `/dev/shm/` on Linux, `/tmp/` on macOS, and `None` elsewhere.
#[cfg(target_os = "linux")]
pub const SEGMENT_NAME_DIR: Option<&str> = Some("/dev/shm/");
/// The directory that holds this machine's shared-memory segment names:
/// `/dev/shm/` on Linux, `/tmp/` on macOS, and `None` elsewhere.
#[cfg(target_os = "macos")]
pub const SEGMENT_NAME_DIR: Option<&str> = Some(MACOS_SHM_STATE_DIR);
/// The directory that holds this machine's shared-memory segment names:
/// `/dev/shm/` on Linux, `/tmp/` on macOS, and `None` elsewhere.
#[cfg(not(any(target_os = "linux", target_os = "macos")))]
pub const SEGMENT_NAME_DIR: Option<&str> = None;

/// The directory that holds this machine's shared-memory segment names, if any.
#[must_use]
pub fn resim_segment_dir() -> Option<&'static Path> {
    SEGMENT_NAME_DIR.map(Path::new)
}

/// The directory where replay slot lock files live: [`resim_segment_dir`], or
/// `base`'s iceoryx2 root when the platform has no separate segment directory.
#[must_use]
pub fn resim_slot_lock_dir(base: &Config) -> PathBuf {
    SEGMENT_NAME_DIR.map_or_else(
        || PathBuf::from(String::from(base.global.root_path())),
        PathBuf::from,
    )
}

/// Verify that the active replay transport is running on `expected` rather
/// than another namespace (such as the shared `iox2_` namespace or a different
/// replay slot).
pub fn verify_resim_transport_prefix(running: &str, expected: &str) -> Result<(), String> {
    if running != expected {
        return Err(format!(
            "the replay transport was already running on the iceoryx2 namespace '{running}' \
             instead of the resim's private '{expected}'; refusing to re-execute onto a \
             namespace other processes attach to"
        ));
    }
    Ok(())
}

/// Effective user id of the calling process.
#[cfg(unix)]
#[must_use]
pub fn current_euid() -> u32 {
    // SAFETY: `geteuid(2)` takes no arguments and cannot fail.
    unsafe { libc::geteuid() }
}

#[cfg(unix)]
fn flock_fd(file: &std::fs::File, operation: libc::c_int) -> std::io::Result<()> {
    let fd = file.as_raw_fd();
    loop {
        // SAFETY: `fd` is an open file descriptor owned by `file` for the
        // duration of this call; `operation` is a valid `LOCK_*` bitmask.
        if unsafe { libc::flock(fd, operation) } == 0 {
            return Ok(());
        }
        let err = std::io::Error::last_os_error();
        if err.kind() == std::io::ErrorKind::Interrupted {
            continue;
        }
        return Err(err);
    }
}

/// A replay namespace slot this process holds: its lock file stays open, and
/// its exclusive `flock` held, until the value is dropped or the process ends
/// (including crashes, where the kernel closes the descriptor).
#[cfg(unix)]
#[derive(Debug)]
pub struct ResimSlot {
    /// Claimed slot number in `0..RESIM_NAMESPACE_SLOTS`.
    pub slot: u32,
    _lock: SlotLock,
}

#[cfg(unix)]
impl ResimSlot {
    /// The underlying open lock file carrying this slot's exclusive `flock`.
    #[must_use]
    pub fn lock_file(&self) -> &std::fs::File {
        &self._lock.0
    }
}

/// A slot's lock file with its exclusive `flock` held, released on drop.
///
/// Unlocks the open file description before closing the descriptor so a
/// forked child that briefly inherits a duplicate fd cannot keep the slot
/// pinned after this guard drops.
#[cfg(unix)]
#[derive(Debug)]
pub struct SlotLock(pub std::fs::File);

#[cfg(unix)]
impl Drop for SlotLock {
    fn drop(&mut self) {
        if let Err(error) = flock_fd(&self.0, libc::LOCK_UN) {
            tracing::warn!(
                error = %error,
                "replay: could not unlock a resim namespace slot before closing its lock file; \
                 the slot stays held until every copy of the descriptor is closed"
            );
        }
    }
}

/// Why a claim passed over a slot whose lock a running replay does not hold.
#[cfg(unix)]
#[derive(Debug)]
pub enum SlotPassedOver {
    /// Its lock file could not be opened, verified (symlink, non-regular file,
    /// or foreign owner), or locked.
    Lock(String),
    /// The slot's private iceoryx2 config could not be built.
    Config(String),
    /// Its namespace did not reclaim clean.
    Reclaim {
        /// Counts and errors from reclaiming the slot.
        reclaim: SlotReclaim,
        /// Human-readable refusal from [`SlotReclaim::refusal`].
        reason: String,
    },
}

#[cfg(unix)]
impl std::fmt::Display for SlotPassedOver {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Lock(failure) => {
                write!(f, "its lock file could not be opened or locked: {failure}")
            }
            Self::Config(reason) | Self::Reclaim { reason, .. } => f.write_str(reason),
        }
    }
}

/// Refuse a slot lock file whose `fstat` owner uid does not match
/// `expected_euid`.
#[cfg(unix)]
pub fn check_slot_lock_owner(path: &Path, file_uid: u32, expected_euid: u32) -> Result<(), String> {
    if file_uid == expected_euid {
        Ok(())
    } else {
        Err(format!(
            "{}: lock file is owned by uid {file_uid}, not current uid {expected_euid}",
            path.display()
        ))
    }
}

/// Outcome of trying to lock an existing slot lock file without creating it.
#[cfg(unix)]
pub enum ExistingLockAttempt {
    /// Lock acquired; no running replay owns this slot.
    Acquired(SlotLock),
    /// Lock file does not exist.
    Absent,
    /// Lock is currently held by a running replay (`EWOULDBLOCK`).
    HeldByLiveResim,
}

/// Open an existing slot lock file read-only with `O_NOFOLLOW | O_NONBLOCK`,
/// verify it is a regular file owned by `expected_euid`, and try a non-blocking
/// exclusive `flock`.
#[cfg(unix)]
pub fn try_lock_existing_slot(
    path: &Path,
    expected_euid: u32,
) -> Result<ExistingLockAttempt, String> {
    use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
    let lock = match std::fs::OpenOptions::new()
        .read(true)
        .write(false)
        .create(false)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(path)
    {
        Ok(file) => file,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            return Ok(ExistingLockAttempt::Absent);
        }
        Err(e) => return Err(format!("{}: {e}", path.display())),
    };
    let meta = lock
        .metadata()
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if !meta.file_type().is_file() {
        return Err(format!(
            "{}: lock file is not a regular file",
            path.display()
        ));
    }
    check_slot_lock_owner(path, meta.uid(), expected_euid)?;
    match flock_fd(&lock, libc::LOCK_EX | libc::LOCK_NB) {
        Ok(()) => Ok(ExistingLockAttempt::Acquired(SlotLock(lock))),
        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
            Ok(ExistingLockAttempt::HeldByLiveResim)
        }
        Err(e) => Err(format!("{}: {e}", path.display())),
    }
}

#[cfg(unix)]
fn log_passed_over_slot(latch: &mut FailureRegimeLatch, slot: u32, passed: &SlotPassedOver) {
    let reclaim = match passed {
        SlotPassedOver::Reclaim { reclaim, .. } => Some(reclaim),
        SlotPassedOver::Lock(_) | SlotPassedOver::Config(_) => None,
    };
    let nodes_left = reclaim.and_then(|r| r.nodes_left.as_ref().ok().copied());
    let cleanups = reclaim.map(|r| r.cleaned.cleanups);
    let failed_cleanups = reclaim.map(|r| r.cleaned.failed_cleanups);
    let deferred = reclaim.map(|r| r.cleaned.deferred);
    let segments_failed = reclaim.map(|r| r.segments_failed);
    match latch.on_failure() {
        RegimeDecision::Loud => tracing::warn!(
            slot,
            nodes_left,
            cleanups,
            failed_cleanups,
            deferred,
            segments_failed,
            error = %passed,
            "replay: passed over a resim namespace slot whose lock could not be taken or whose \
             namespace did not reclaim clean; the slot keeps what could not be removed and the \
             resim tries the next one"
        ),
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            slot,
            nodes_left,
            cleanups,
            failed_cleanups,
            deferred,
            segments_failed,
            total_failures = total,
            suppressed,
            error = %passed,
            "replay: still passing over resim namespace slots"
        ),
        RegimeDecision::Suppressed { suppressed } => tracing::debug!(
            slot,
            nodes_left,
            cleanups,
            failed_cleanups,
            deferred,
            segments_failed,
            suppressed,
            error = %passed,
            "replay: passed over another resim namespace slot (suppressed)"
        ),
    }
}

#[cfg(unix)]
const SLOT_OWNER_RECORD_VERSION: u32 = 1;

#[cfg(unix)]
const MAX_SLOT_LOCK_BYTES: u64 = 16 * 1024;

/// Owning iceoryx2 registry metadata persisted inside `cer_resim_<slot:08x>.lock`
/// while holding its exclusive `flock`.
#[cfg(unix)]
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SlotOwnerRecord {
    /// Format version (`1`).
    pub version: u32,
    /// Owning iceoryx2 `global.root_path`.
    pub root_path: String,
    /// Owning iceoryx2 `global.node.directory`.
    pub node_dir: String,
    /// Owning iceoryx2 `global.service.directory`.
    pub service_dir: String,
}

/// Resolution of a recorded owning registry on disk.
#[cfg(unix)]
pub enum OwnerRegistry {
    /// The recorded `root_path` no longer exists on disk, so it holds no nodes.
    Absent,
    /// Concrete iceoryx2 config targeting the recorded registry for one slot.
    Config(Box<Config>),
}

#[cfg(unix)]
impl SlotOwnerRecord {
    /// Build an owner record from `base`.
    #[must_use]
    pub fn from_config(base: &Config) -> Self {
        Self {
            version: SLOT_OWNER_RECORD_VERSION,
            root_path: String::from(base.global.root_path()),
            node_dir: String::from(&base.global.node.directory),
            service_dir: String::from(&base.global.service.directory),
        }
    }

    /// True when both records point at the same normalized registry paths.
    #[must_use]
    pub fn same_registry(&self, other: &Self) -> bool {
        Path::new(&self.root_path)
            .components()
            .eq(Path::new(&other.root_path).components())
            && Path::new(&self.node_dir)
                .components()
                .eq(Path::new(&other.node_dir).components())
            && Path::new(&self.service_dir)
                .components()
                .eq(Path::new(&other.service_dir).components())
    }

    /// Resolve this owner record into an iceoryx2 config targeting `slot`.
    pub fn resolve_owner_registry(
        &self,
        base: &Config,
        slot: u32,
    ) -> Result<OwnerRegistry, String> {
        use iceoryx2::prelude::{Path as IoxPath, SemanticString};
        let root_path = Path::new(&self.root_path);
        match std::fs::symlink_metadata(root_path) {
            Ok(meta) if meta.file_type().is_dir() => {}
            Ok(_) => {
                return Err(format!(
                    "recorded slot owner root '{}' is not a real directory",
                    self.root_path
                ));
            }
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
                return Ok(OwnerRegistry::Absent);
            }
            Err(err) => {
                return Err(format!(
                    "could not inspect recorded slot owner root '{}': {err}",
                    self.root_path
                ));
            }
        }
        let node_dir_path = root_path.join(&self.node_dir);
        match std::fs::symlink_metadata(&node_dir_path) {
            Ok(meta) if meta.file_type().is_dir() => {}
            Ok(_) => {
                return Err(format!(
                    "recorded slot owner node directory '{}' is not a real directory",
                    node_dir_path.display()
                ));
            }
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => {}
            Err(err) => {
                return Err(format!(
                    "could not inspect recorded slot owner node directory '{}': {err}",
                    node_dir_path.display()
                ));
            }
        }
        let mut cfg = resim_ix_config(base, slot)?;
        let iox_root = IoxPath::new(self.root_path.as_bytes()).map_err(|e| {
            format!(
                "invalid recorded slot owner root '{}': {e:?}",
                self.root_path
            )
        })?;
        let iox_node = IoxPath::new(self.node_dir.as_bytes()).map_err(|e| {
            format!(
                "invalid recorded slot owner node_dir '{}': {e:?}",
                self.node_dir
            )
        })?;
        let iox_service = IoxPath::new(self.service_dir.as_bytes()).map_err(|e| {
            format!(
                "invalid recorded slot owner service_dir '{}': {e:?}",
                self.service_dir
            )
        })?;
        cfg.global.set_root_path(&iox_root);
        cfg.global.node.directory = iox_node;
        cfg.global.service.directory = iox_service;
        Ok(OwnerRegistry::Config(Box::new(cfg)))
    }
}

/// Ownership metadata parsed from an already-locked slot lock descriptor.
#[cfg(unix)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SlotLockOwner {
    /// Empty 0-byte lock file (newly created or written by an older binary).
    LegacyEmpty,
    /// Valid v1 owning-registry record.
    Recorded(SlotOwnerRecord),
    /// Non-empty lock file that could not be parsed or uses an unknown schema.
    Unrecognized(String),
}

#[cfg(unix)]
impl SlotLock {
    /// Read the owning-registry metadata from this locked file descriptor.
    #[must_use]
    pub fn read_owner(&self) -> SlotLockOwner {
        let mut file = &self.0;
        if let Err(err) = file.seek(SeekFrom::Start(0)) {
            return SlotLockOwner::Unrecognized(format!("could not seek slot lock file: {err}"));
        }
        let mut buf = Vec::new();
        if let Err(err) = file
            .take(MAX_SLOT_LOCK_BYTES.saturating_add(1))
            .read_to_end(&mut buf)
        {
            return SlotLockOwner::Unrecognized(format!("could not read slot lock file: {err}"));
        }
        if buf.is_empty() {
            return SlotLockOwner::LegacyEmpty;
        }
        if buf.len() as u64 > MAX_SLOT_LOCK_BYTES {
            return SlotLockOwner::Unrecognized(format!(
                "slot lock metadata exceeds {MAX_SLOT_LOCK_BYTES} bytes"
            ));
        }
        match serde_json::from_slice::<SlotOwnerRecord>(&buf) {
            Ok(record) if record.version == SLOT_OWNER_RECORD_VERSION => {
                SlotLockOwner::Recorded(record)
            }
            Ok(record) => SlotLockOwner::Unrecognized(format!(
                "unsupported slot lock metadata version {}",
                record.version
            )),
            Err(err) => {
                SlotLockOwner::Unrecognized(format!("could not parse slot lock metadata: {err}"))
            }
        }
    }

    /// Overwrite this locked file descriptor with `owner`'s v1 JSON record.
    pub fn write_owner(&self, owner: &SlotOwnerRecord) -> Result<(), String> {
        let bytes = serde_json::to_vec(owner)
            .map_err(|err| format!("could not encode slot lock metadata: {err}"))?;
        let mut file = &self.0;
        file.seek(SeekFrom::Start(0))
            .map_err(|err| format!("could not seek slot lock file for write: {err}"))?;
        self.0
            .set_len(0)
            .map_err(|err| format!("could not truncate slot lock file: {err}"))?;
        file.write_all(&bytes)
            .map_err(|err| format!("could not write slot lock metadata: {err}"))?;
        file.flush()
            .map_err(|err| format!("could not flush slot lock metadata: {err}"))?;
        Ok(())
    }
}

/// Extract a readable message from a caught unwind payload.
#[cfg(unix)]
#[must_use]
pub fn panic_payload_message(payload: Box<dyn std::any::Any + Send>) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|s| (*s).to_string())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "<non-string panic payload>".to_string())
}

/// Run an iceoryx2 registry operation inside a panic boundary so a stray or
/// malformed registry entry turns into a reported error rather than crashing.
#[cfg(unix)]
pub fn run_guarded_registry_walk<T>(walk: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(walk)) {
        Ok(result) => result,
        Err(payload) => Err(format!(
            "iceoryx2 node registry walk panicked: {}",
            panic_payload_message(payload)
        )),
    }
}

/// The single panic-guarded `Node::list` entry point for replay slot operations.
#[cfg(unix)]
pub fn list_nodes_guarded(
    ix_config: &Config,
    mut on_node: impl FnMut(NodeState<CerService>),
) -> Result<(), String> {
    run_guarded_registry_walk(|| {
        Node::<CerService>::list(ix_config, |state| {
            on_node(state);
            CallbackProgression::Continue
        })
        .map_err(|error| format!("{error:?}"))
    })
}

/// Injectable registry operations for slot reclamation (allows panic-containment
/// testing without mutating host registries).
#[cfg(unix)]
pub trait ReclaimWalkOps {
    /// Count nodes still registered in `ix_config`.
    fn list_node_count(&self, ix_config: &Config) -> Result<u64, String>;
    /// Run a bounded dead-node sweep on `ix_config`.
    fn sweep_bounded(&self, ix_config: &Config, budget: Duration) -> BoundedCleanup;
}

/// Production registry operations backed by `iceoryx2`.
#[cfg(unix)]
pub struct RealReclaimWalkOps;

#[cfg(unix)]
impl ReclaimWalkOps for RealReclaimWalkOps {
    fn list_node_count(&self, ix_config: &Config) -> Result<u64, String> {
        let mut nodes = 0u64;
        list_nodes_guarded(ix_config, |_| {
            nodes += 1;
        })?;
        Ok(nodes)
    }

    fn sweep_bounded(&self, ix_config: &Config, budget: Duration) -> BoundedCleanup {
        cleanup_dead_nodes_bounded(ix_config, budget)
    }
}

#[cfg(unix)]
enum ClaimLockAttempt {
    Acquired { lock: SlotLock, created_fresh: bool },
    HeldByLiveResim,
}

#[cfg(unix)]
fn try_claim_slot_lock(path: &Path, expected_euid: u32) -> Result<ClaimLockAttempt, String> {
    use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
    let (lock, created_fresh) = match std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create_new(true)
        .mode(0o600)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(path)
    {
        Ok(file) => (file, true),
        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
            let file = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .create(false)
                .truncate(false)
                .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
                .open(path)
                .map_err(|err| format!("{}: {err}", path.display()))?;
            (file, false)
        }
        Err(e) => return Err(format!("{}: {e}", path.display())),
    };
    let meta = lock
        .metadata()
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if !meta.file_type().is_file() {
        return Err(format!(
            "{}: lock file is not a regular file",
            path.display()
        ));
    }
    check_slot_lock_owner(path, meta.uid(), expected_euid)?;
    match flock_fd(&lock, libc::LOCK_EX | libc::LOCK_NB) {
        Ok(()) => Ok(ClaimLockAttempt::Acquired {
            lock: SlotLock(lock),
            created_fresh,
        }),
        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
            Ok(ClaimLockAttempt::HeldByLiveResim)
        }
        Err(e) => Err(format!("{}: {e}", path.display())),
    }
}

/// Claim the lowest slot in `slots` whose lock file in `lock_dir` can be
/// exclusively locked and that `ready` accepts once the lock is held.
#[cfg(unix)]
pub fn claim_resim_slot_in_range(
    lock_dir: &Path,
    slots: Range<u32>,
    mut ready: impl FnMut(u32, &SlotLock, bool) -> Result<(), SlotPassedOver>,
) -> Result<ResimSlot, String> {
    let expected_euid = current_euid();
    let slot_count = slots.end.saturating_sub(slots.start);
    let mut latch = FailureRegimeLatch::new();
    let mut first_failure: Option<String> = None;
    let mut last_refusal: Option<(u32, SlotPassedOver)> = None;
    for slot in slots {
        let path = lock_dir.join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock"));
        let (lock, created_fresh) = match try_claim_slot_lock(&path, expected_euid) {
            Ok(ClaimLockAttempt::Acquired {
                lock,
                created_fresh,
            }) => (lock, created_fresh),
            Ok(ClaimLockAttempt::HeldByLiveResim) => continue,
            Err(failure) => {
                first_failure.get_or_insert_with(|| failure.clone());
                log_passed_over_slot(&mut latch, slot, &SlotPassedOver::Lock(failure));
                continue;
            }
        };
        match ready(slot, &lock, created_fresh) {
            Ok(()) => {
                if let Some(suppressed) = latch.on_success() {
                    tracing::info!(
                        slot,
                        suppressed,
                        total_failures = latch.total_failures(),
                        "replay: claimed a resim namespace slot after passing over others"
                    );
                }
                return Ok(ResimSlot { slot, _lock: lock });
            }
            Err(passed) => {
                log_passed_over_slot(&mut latch, slot, &passed);
                last_refusal = Some((slot, passed));
            }
        }
    }
    Err(format!(
        "no resim namespace slot is free: none of the {slot_count} slot locks in '{}' could be \
         taken by this process (each is held by a running resim, could not be opened or \
         locked, or its namespace did not reclaim clean){}{}",
        lock_dir.display(),
        first_failure
            .map(|failure| format!("; the first that could not be opened or locked: {failure}"))
            .unwrap_or_default(),
        last_refusal
            .map(|(slot, passed)| format!(
                "; the last whose namespace was refused: slot {slot}, {passed}"
            ))
            .unwrap_or_default()
    ))
}

/// Claim the lowest slot below `slots` in `lock_dir` accepted by `ready`.
#[cfg(unix)]
pub fn claim_resim_slot(
    lock_dir: &Path,
    slots: u32,
    mut ready: impl FnMut(u32) -> Result<(), SlotPassedOver>,
) -> Result<ResimSlot, String> {
    claim_resim_slot_in_range(lock_dir, 0..slots, |slot, _lock, _created_fresh| {
        ready(slot)
    })
}

/// What reclaiming one slot's namespace found and did.
#[cfg(unix)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlotReclaim {
    /// The dead-node sweep's counts.
    pub cleaned: BoundedCleanup,
    /// Nodes still registered after the sweep, or why the registry could not be listed.
    pub nodes_left: Result<u64, String>,
    /// Leftover segments removed.
    pub segments_removed: u64,
    /// Leftover segments that could not be removed.
    pub segments_failed: u64,
    /// Error text from the first leftover segment that could not be removed.
    pub first_segment_error: Option<String>,
}

#[cfg(unix)]
impl SlotReclaim {
    /// Why a replay may not start on the slot, or `None` when it may.
    #[must_use]
    pub fn refusal(&self) -> Option<String> {
        let cleaned = &self.cleaned;
        match &self.nodes_left {
            Err(error) => Some(format!(
                "its namespace's node registry could not be listed after the dead-node sweep \
                 ({error})"
            )),
            Ok(0) if self.segments_failed == 0 => None,
            Ok(0) => Some(match &self.first_segment_error {
                Some(first) => format!(
                    "leftover segments of its namespace that could not be removed: {} (first \
                     error: {first})",
                    self.segments_failed
                ),
                None => format!(
                    "leftover segments of its namespace that could not be removed: {}",
                    self.segments_failed
                ),
            }),
            Ok(left) => Some(format!(
                "nodes still registered in its namespace after the dead-node sweep: {left} (the \
                 sweep removed {}, failed on {} and deferred {}; it removes only the nodes of \
                 processes that have ended and that this user can inspect)",
                cleaned.cleanups, cleaned.failed_cleanups, cleaned.deferred
            )),
        }
    }
}

/// Whether `path` is a segment file that belongs to a reclaimed namespace
/// (a regular file, and on macOS a `.shm_state` file).
#[cfg(unix)]
#[must_use]
pub fn is_segment_file(path: &Path) -> bool {
    let is_file = std::fs::symlink_metadata(path).is_ok_and(|meta| meta.file_type().is_file());
    #[cfg(target_os = "macos")]
    let is_segment = is_file
        && path
            .file_name()
            .and_then(|name| name.to_str())
            .is_some_and(|name| name.ends_with(MACOS_SHM_STATE_SUFFIX));
    #[cfg(not(target_os = "macos"))]
    let is_segment = is_file;
    is_segment
}

/// What [`remove_leftover_segment`] did with one file.
#[cfg(unix)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SegmentRemoval {
    /// Removed cleanly.
    Removed,
    /// Not a segment file (directory, link, or non-`.shm_state` on macOS).
    NotASegment,
    /// Removal failed, with the underlying error message.
    Failed(String),
}

#[cfg(target_os = "macos")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MacosStateFileError {
    NotFourSegments { found: usize },
    PidNotNumeric,
    SegmentNotNumeric { index: usize },
    PidNotPositive,
    PidOutOfRange,
}

/// Parse a macOS `iceoryx2-pal-posix` real POSIX shm name (`<pid>_<sec>_<usec>_<counter>`).
#[cfg(target_os = "macos")]
fn parse_macos_real_shm_name(content: &[u8]) -> Result<Option<(String, i32)>, MacosStateFileError> {
    let end = content
        .iter()
        .position(|b| *b == 0)
        .unwrap_or(content.len());
    let name_bytes = &content[..end];
    if name_bytes.is_empty() {
        return Ok(None);
    }
    let segments: Vec<&[u8]> = name_bytes.split(|b| *b == b'_').collect();
    if segments.len() != 4 {
        return Err(MacosStateFileError::NotFourSegments {
            found: segments.len(),
        });
    }
    for (index, segment) in segments.iter().enumerate() {
        if segment.is_empty() || !segment.iter().all(u8::is_ascii_digit) {
            return Err(if index == 0 {
                MacosStateFileError::PidNotNumeric
            } else {
                MacosStateFileError::SegmentNotNumeric { index }
            });
        }
    }
    let pid_text =
        core::str::from_utf8(segments[0]).map_err(|_| MacosStateFileError::PidNotNumeric)?;
    let pid: i64 = pid_text
        .parse()
        .map_err(|_| MacosStateFileError::PidOutOfRange)?;
    if pid <= 0 {
        return Err(MacosStateFileError::PidNotPositive);
    }
    let pid = i32::try_from(pid).map_err(|_| MacosStateFileError::PidOutOfRange)?;
    let name: String = name_bytes.iter().map(|b| char::from(*b)).collect();
    Ok(Some((name, pid)))
}

#[cfg(target_os = "macos")]
fn remove_macos_unused_state_file(path: &Path) -> Result<(), String> {
    use std::ffi::CString;
    use std::os::unix::fs::{MetadataExt, OpenOptionsExt};

    let file = std::fs::OpenOptions::new()
        .read(true)
        .write(false)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(path)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    let meta = file
        .metadata()
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if !meta.file_type().is_file() {
        return Err(format!("{}: not a regular file", path.display()));
    }
    let expected_euid = current_euid();
    if meta.uid() != expected_euid {
        return Err(format!(
            "{}: owned by uid {}, not current uid {expected_euid}",
            path.display(),
            meta.uid()
        ));
    }
    if meta.nlink() != 1 {
        return Err(format!(
            "{}: hard-link count {} is not 1",
            path.display(),
            meta.nlink()
        ));
    }
    if meta.len() > MACOS_MAX_STATE_FILE_BYTES {
        return Err(format!(
            "{}: state file exceeds {MACOS_MAX_STATE_FILE_BYTES} bytes",
            path.display()
        ));
    }
    let mut content = Vec::new();
    file.take(MACOS_MAX_STATE_FILE_BYTES.saturating_add(1))
        .read_to_end(&mut content)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if content.len() as u64 > MACOS_MAX_STATE_FILE_BYTES {
        return Err(format!(
            "{}: state file exceeds {MACOS_MAX_STATE_FILE_BYTES} bytes",
            path.display()
        ));
    }
    if let Some((real_name, creator_pid)) =
        parse_macos_real_shm_name(&content).map_err(|r| format!("{}: {r:?}", path.display()))?
    {
        let own_pid = i32::try_from(std::process::id()).ok();
        let creator_ok = if own_pid == Some(creator_pid) {
            true
        } else {
            // SAFETY: `kill(pid, 0)` probes process existence without sending
            // a signal; `creator_pid > 0` was validated above.
            let rc = unsafe { libc::kill(creator_pid, 0) };
            rc != 0 && std::io::Error::last_os_error().raw_os_error() == Some(libc::ESRCH)
        };
        if !creator_ok {
            return Err(format!(
                "{}: creator pid {creator_pid} is not dead or this process",
                path.display()
            ));
        }
        let shm_name = CString::new(real_name.as_str())
            .map_err(|_| format!("{}: invalid shm name '{real_name}'", path.display()))?;
        // SAFETY: `shm_name` is a valid NUL-terminated POSIX shm object name.
        let rc = unsafe { crate::posix_shm::shm_unlink(shm_name.as_ptr()) };
        if rc != 0 {
            let err = std::io::Error::last_os_error();
            if err.raw_os_error() != Some(libc::ENOENT) {
                return Err(format!("{real_name}: {err}"));
            }
        }
    }
    std::fs::remove_file(path).map_err(|e| format!("{}: {e}", path.display()))
}

/// Remove one leftover segment of a reclaimed namespace.
#[cfg(unix)]
#[must_use]
pub fn remove_leftover_segment(path: &Path) -> SegmentRemoval {
    if !is_segment_file(path) {
        return SegmentRemoval::NotASegment;
    }
    #[cfg(target_os = "macos")]
    let result = remove_macos_unused_state_file(path);
    #[cfg(not(target_os = "macos"))]
    let result = std::fs::remove_file(path).map_err(|e| format!("{}: {e}", path.display()));
    match result {
        Ok(()) => SegmentRemoval::Removed,
        Err(error) => SegmentRemoval::Failed(error),
    }
}

/// Reclaim the namespace of a slot this process holds, within `budget`, before
/// a replay starts on it.
#[cfg(unix)]
#[must_use]
pub fn reclaim_resim_slot(
    ix_config: &Config,
    slot: u32,
    segment_dir: Option<&Path>,
    budget: Duration,
) -> SlotReclaim {
    reclaim_resim_slot_with_ops(ix_config, slot, segment_dir, budget, &RealReclaimWalkOps)
}

/// The suffix `iceoryx2` appends to per-service advisory lock files in
/// `global.service.directory` on Unix targets.
#[cfg(unix)]
const SERVICE_LOCK_SUFFIX: &str = ".service_lock";

/// Fallback suffix `iceoryx2` uses when `static_config_storage_suffix` is
/// itself `.service_lock`.
#[cfg(unix)]
const SERVICE_LOCK_FALLBACK_SUFFIX: &str = ".service_lock.lock";

#[cfg(unix)]
fn service_lock_suffix(ix_config: &Config) -> &'static str {
    use iceoryx2::prelude::SemanticString;
    if ix_config
        .global
        .service
        .static_config_storage_suffix
        .as_bytes()
        == SERVICE_LOCK_SUFFIX.as_bytes()
    {
        SERVICE_LOCK_FALLBACK_SUFFIX
    } else {
        SERVICE_LOCK_SUFFIX
    }
}

/// Remove leftover `.service_lock` files belonging to `slot` in `ix_config`'s
/// service directory once the slot is confirmed dead (`nodes_left == Ok(0)`).
///
/// Each candidate is opened without following symlinks and locked exclusively
/// without blocking before unlinking so a lock file still held by another
/// process is never unlinked out from under its holder.
#[cfg(unix)]
fn remove_leftover_service_locks(
    ix_config: &Config,
    slot: u32,
    started: Instant,
    budget: Duration,
) {
    use std::os::unix::fs::{MetadataExt, OpenOptionsExt};

    if started.elapsed() >= budget {
        return;
    }
    let lock_suffix = service_lock_suffix(ix_config);
    let service_dir = PathBuf::from(String::from(ix_config.global.root_path()))
        .join(String::from(&ix_config.global.service.directory));
    let entries = match std::fs::read_dir(&service_dir) {
        Ok(entries) => entries,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return,
        Err(error) => {
            tracing::warn!(
                slot,
                error = %error,
                "replay: could not list the service directory to reclaim leftover resim service \
                 locks; they stay until a later resim on the slot lists them"
            );
            return;
        }
    };
    for entry in entries {
        if started.elapsed() >= budget {
            break;
        }
        let Ok(entry) = entry else {
            continue;
        };
        let file_name = entry.file_name();
        let Some(name) = file_name.to_str() else {
            continue;
        };
        if !name.ends_with(lock_suffix) || resim_namespace_slot(name) != Some(slot) {
            continue;
        }
        let path = entry.path();
        let Ok(lstat) = std::fs::symlink_metadata(&path) else {
            continue;
        };
        if !lstat.file_type().is_file() {
            continue;
        }
        let file = match std::fs::OpenOptions::new()
            .read(true)
            .write(false)
            .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
            .open(&path)
        {
            Ok(file) => file,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => continue,
            Err(error) => {
                tracing::warn!(
                    slot,
                    error = %error,
                    "replay: could not open leftover resim service lock before removal"
                );
                continue;
            }
        };
        let Ok(fstat) = file.metadata() else {
            continue;
        };
        if !fstat.file_type().is_file() || fstat.dev() != lstat.dev() || fstat.ino() != lstat.ino()
        {
            continue;
        }
        match file.try_lock() {
            Ok(()) => {}
            Err(std::fs::TryLockError::WouldBlock) => continue,
            Err(std::fs::TryLockError::Error(error)) => {
                tracing::warn!(
                    slot,
                    error = %error,
                    "replay: could not probe leftover resim service lock before removal"
                );
                continue;
            }
        }
        // Re-verify the path still names the exact inode we hold locked before unlinking.
        let still_same_inode = std::fs::symlink_metadata(&path).is_ok_and(|cur| {
            cur.file_type().is_file() && cur.dev() == fstat.dev() && cur.ino() == fstat.ino()
        });
        if !still_same_inode {
            continue;
        }
        if let Err(error) = std::fs::remove_file(&path) {
            if error.kind() != std::io::ErrorKind::NotFound {
                tracing::warn!(
                    slot,
                    error = %error,
                    "replay: could not remove leftover resim service lock"
                );
            }
        }
    }
}

/// Reclaim one slot using injectable [`ReclaimWalkOps`] (for panic-containment tests).
#[cfg(unix)]
#[must_use]
pub fn reclaim_resim_slot_with_ops(
    ix_config: &Config,
    slot: u32,
    segment_dir: Option<&Path>,
    budget: Duration,
    ops: &dyn ReclaimWalkOps,
) -> SlotReclaim {
    let started = Instant::now();
    let cleaned = ops.sweep_bounded(ix_config, budget);
    let nodes_left = ops.list_node_count(ix_config);
    let mut reclaim = SlotReclaim {
        cleaned,
        nodes_left,
        segments_removed: 0,
        segments_failed: 0,
        first_segment_error: None,
    };
    if reclaim.nodes_left != Ok(0) {
        return reclaim;
    }
    remove_leftover_service_locks(ix_config, slot, started, budget);
    let Some(dir) = segment_dir else {
        return reclaim;
    };
    if started.elapsed() >= budget {
        return reclaim;
    }
    let entries = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(error) => {
            tracing::warn!(
                slot,
                error = %error,
                "replay: could not list the shared-memory segment names to reclaim a resim \
                 namespace slot; its leftover segments stay until a later resim on the slot \
                 lists them"
            );
            return reclaim;
        }
    };
    for entry in entries {
        if started.elapsed() >= budget {
            break;
        }
        let entry = match entry {
            Ok(entry) => entry,
            Err(error) => {
                reclaim.segments_failed += 1;
                reclaim
                    .first_segment_error
                    .get_or_insert_with(|| format!("{}: {error}", dir.display()));
                continue;
            }
        };
        if entry.file_name().to_str().and_then(resim_namespace_slot) != Some(slot) {
            continue;
        }
        match remove_leftover_segment(&entry.path()) {
            SegmentRemoval::Removed => reclaim.segments_removed += 1,
            SegmentRemoval::NotASegment => {}
            SegmentRemoval::Failed(error) => {
                reclaim.segments_failed += 1;
                reclaim.first_segment_error.get_or_insert(error);
            }
        }
    }
    reclaim
}

/// Why a bounded segment-directory scan for legacy empty slot locks could not
/// finish.
#[cfg(unix)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SegmentScanError {
    /// The shared startup cleanup budget expired before the scan finished.
    BudgetExhausted,
    /// Opening or reading `segment_dir` failed.
    Io(String),
}

/// Scan `segment_dir` once and count segment files per replay slot without
/// mutating them.
#[cfg(unix)]
pub fn scan_all_slot_segments_bounded(
    segment_dir: Option<&Path>,
    mut budget_expired: impl FnMut() -> bool,
) -> Result<BTreeMap<u32, u64>, SegmentScanError> {
    let Some(dir) = segment_dir else {
        return Ok(BTreeMap::new());
    };
    if budget_expired() {
        return Err(SegmentScanError::BudgetExhausted);
    }
    let entries = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(BTreeMap::new()),
        Err(error) => return Err(SegmentScanError::Io(format!("{}: {error}", dir.display()))),
    };
    let mut counts = BTreeMap::new();
    for entry in entries {
        if budget_expired() {
            return Err(SegmentScanError::BudgetExhausted);
        }
        let entry =
            entry.map_err(|error| SegmentScanError::Io(format!("{}: {error}", dir.display())))?;
        let Some(slot) = entry.file_name().to_str().and_then(resim_namespace_slot) else {
            continue;
        };
        if is_segment_file(&entry.path()) {
            *counts.entry(slot).or_insert(0) += 1;
        }
    }
    Ok(counts)
}

/// Count segment files belonging to `slot` in `segment_dir` without mutating
/// them.
#[cfg(unix)]
pub fn count_slot_segments_bounded(
    segment_dir: Option<&Path>,
    slot: u32,
    mut budget_expired: impl FnMut() -> bool,
) -> Result<u64, SegmentScanError> {
    let Some(dir) = segment_dir else {
        return Ok(0);
    };
    if budget_expired() {
        return Err(SegmentScanError::BudgetExhausted);
    }
    let entries = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(0),
        Err(error) => return Err(SegmentScanError::Io(format!("{}: {error}", dir.display()))),
    };
    let mut count = 0u64;
    for entry in entries {
        if budget_expired() {
            return Err(SegmentScanError::BudgetExhausted);
        }
        let entry =
            entry.map_err(|error| SegmentScanError::Io(format!("{}: {error}", dir.display())))?;
        if entry.file_name().to_str().and_then(resim_namespace_slot) != Some(slot) {
            continue;
        }
        if is_segment_file(&entry.path()) {
            count += 1;
        }
    }
    Ok(count)
}

/// Injectable legacy segment scan seam for deterministic tests.
#[cfg(unix)]
pub trait LegacySegmentScanOps {
    /// Scan all slots in `segment_dir` once within `budget`.
    fn scan_all(
        &self,
        segment_dir: Option<&Path>,
        started: Instant,
        budget: Duration,
    ) -> Result<BTreeMap<u32, u64>, SegmentScanError>;

    /// Count leftover segments for `slot` within `budget`.
    fn count_slot(
        &self,
        segment_dir: Option<&Path>,
        slot: u32,
        started: Instant,
        budget: Duration,
    ) -> Result<u64, SegmentScanError>;
}

/// Production legacy segment scanner backed by `std::fs::read_dir`.
#[cfg(unix)]
pub struct RealLegacySegmentScanOps;

#[cfg(unix)]
impl LegacySegmentScanOps for RealLegacySegmentScanOps {
    fn scan_all(
        &self,
        segment_dir: Option<&Path>,
        started: Instant,
        budget: Duration,
    ) -> Result<BTreeMap<u32, u64>, SegmentScanError> {
        scan_all_slot_segments_bounded(segment_dir, || started.elapsed() >= budget)
    }

    fn count_slot(
        &self,
        segment_dir: Option<&Path>,
        slot: u32,
        started: Instant,
        budget: Duration,
    ) -> Result<u64, SegmentScanError> {
        count_slot_segments_bounded(segment_dir, slot, || started.elapsed() >= budget)
    }
}

#[cfg(unix)]
fn legacy_budget_exhausted_refusal(reclaim: SlotReclaim) -> SlotPassedOver {
    SlotPassedOver::Reclaim {
        reclaim,
        reason: "legacy slot lock records no owning registry and the startup cleanup budget \
                 expired before the segment directory scan finished"
            .to_string(),
    }
}

#[cfg(unix)]
fn legacy_leftover_segments_refusal(reclaim: SlotReclaim, leftover: u64) -> SlotPassedOver {
    SlotPassedOver::Reclaim {
        reclaim,
        reason: format!(
            "legacy slot lock records no owning registry and {leftover} leftover segment(s) \
             remain; preserving mappings to avoid stranding another registry"
        ),
    }
}

#[cfg(unix)]
fn legacy_scan_io_refusal(reclaim: SlotReclaim, err: &str) -> SlotPassedOver {
    SlotPassedOver::Reclaim {
        reclaim,
        reason: format!(
            "legacy slot lock records no owning registry and segment directory could not be \
             inspected ({err})"
        ),
    }
}

/// Claim and reclaim a replay namespace slot against explicit `lock_dir` and
/// `segment_dir` paths, bounded by `budget`.
#[cfg(unix)]
pub fn claim_and_reclaim_resim_slot(
    base: &Config,
    lock_dir: &Path,
    segment_dir: Option<&Path>,
    slots: u32,
    budget: Duration,
) -> Result<ResimSlot, String> {
    claim_and_reclaim_resim_slot_in_range(base, lock_dir, segment_dir, 0..slots, budget)
}

/// Claim and reclaim a replay namespace slot within `slots`, bounded by `budget`.
#[cfg(unix)]
pub fn claim_and_reclaim_resim_slot_in_range(
    base: &Config,
    lock_dir: &Path,
    segment_dir: Option<&Path>,
    slots: Range<u32>,
    budget: Duration,
) -> Result<ResimSlot, String> {
    claim_and_reclaim_resim_slot_with_scanner(
        base,
        lock_dir,
        segment_dir,
        slots,
        budget,
        &RealLegacySegmentScanOps,
    )
}

/// Claim and reclaim a replay namespace slot within `slots` using `scanner`.
#[cfg(unix)]
pub fn claim_and_reclaim_resim_slot_with_scanner(
    base: &Config,
    lock_dir: &Path,
    segment_dir: Option<&Path>,
    slots: Range<u32>,
    budget: Duration,
    scanner: &dyn LegacySegmentScanOps,
) -> Result<ResimSlot, String> {
    let started = Instant::now();
    let _ = std::fs::create_dir_all(lock_dir);
    let base_owner = SlotOwnerRecord::from_config(base);
    let (mut cleanups, mut deferred, mut segments, mut total_failures) = (0u64, 0u64, 0u64, 0u64);
    let mut legacy_segment_scan: Option<Result<BTreeMap<u32, u64>, SegmentScanError>> = None;
    let claimed = claim_resim_slot_in_range(lock_dir, slots, |slot, lock, created_fresh| {
        let ix_config = resim_ix_config(base, slot).map_err(SlotPassedOver::Config)?;
        let prior_owner = if created_fresh {
            SlotLockOwner::LegacyEmpty
        } else {
            lock.read_owner()
        };

        let mut reclaim_segments = true;
        match &prior_owner {
            SlotLockOwner::Unrecognized(error) => {
                return Err(SlotPassedOver::Lock(error.clone()));
            }
            SlotLockOwner::Recorded(owner_rec) if !owner_rec.same_registry(&base_owner) => {
                let owner_registry = owner_rec
                    .resolve_owner_registry(base, slot)
                    .map_err(SlotPassedOver::Config)?;
                if let OwnerRegistry::Config(owner_ix) = owner_registry {
                    let owner_reclaim = reclaim_resim_slot(
                        &owner_ix,
                        slot,
                        None,
                        budget.saturating_sub(started.elapsed()),
                    );
                    cleanups += owner_reclaim.cleaned.cleanups;
                    deferred += owner_reclaim.cleaned.deferred;
                    total_failures += owner_reclaim.cleaned.failed_cleanups;
                    if let Some(reason) = owner_reclaim.refusal() {
                        return Err(SlotPassedOver::Reclaim {
                            reclaim: owner_reclaim,
                            reason,
                        });
                    }
                }
            }
            SlotLockOwner::Recorded(_) => {}
            SlotLockOwner::LegacyEmpty if !created_fresh => {
                if segment_dir.is_some()
                    && (started.elapsed() >= budget
                        || matches!(
                            legacy_segment_scan,
                            Some(Err(SegmentScanError::BudgetExhausted))
                        ))
                {
                    let skipped = SlotReclaim {
                        cleaned: BoundedCleanup::default(),
                        nodes_left: Err("startup cleanup budget expired".to_string()),
                        segments_removed: 0,
                        segments_failed: 0,
                        first_segment_error: None,
                    };
                    return Err(legacy_budget_exhausted_refusal(skipped));
                }
                reclaim_segments = false;
            }
            SlotLockOwner::LegacyEmpty => {}
        }

        let target_segment_dir = if reclaim_segments { segment_dir } else { None };
        let mut reclaim = reclaim_resim_slot(
            &ix_config,
            slot,
            target_segment_dir,
            budget.saturating_sub(started.elapsed()),
        );
        if !reclaim_segments && reclaim.refusal().is_none() {
            if reclaim.cleaned.cleanups > 0 {
                let seg_reclaim = reclaim_resim_slot(
                    &ix_config,
                    slot,
                    segment_dir,
                    budget.saturating_sub(started.elapsed()),
                );
                reclaim.segments_removed += seg_reclaim.segments_removed;
                reclaim.segments_failed += seg_reclaim.segments_failed;
                if reclaim.first_segment_error.is_none() {
                    reclaim.first_segment_error = seg_reclaim.first_segment_error;
                }
                reclaim.nodes_left = seg_reclaim.nodes_left;
            } else if segment_dir.is_some() {
                let fresh_scan = legacy_segment_scan.is_none();
                if fresh_scan {
                    legacy_segment_scan = Some(scanner.scan_all(segment_dir, started, budget));
                }
                let cached = match legacy_segment_scan.as_ref() {
                    Some(Ok(counts)) => counts.get(&slot).copied().unwrap_or(0),
                    Some(Err(SegmentScanError::BudgetExhausted)) => {
                        return Err(legacy_budget_exhausted_refusal(reclaim));
                    }
                    Some(Err(SegmentScanError::Io(err))) => {
                        return Err(legacy_scan_io_refusal(reclaim, err));
                    }
                    None => unreachable!("legacy_segment_scan populated above"),
                };
                if cached > 0 {
                    return Err(legacy_leftover_segments_refusal(reclaim, cached));
                }
                if !fresh_scan {
                    match scanner.count_slot(segment_dir, slot, started, budget) {
                        Ok(0) => {}
                        Ok(leftover) => {
                            if let Some(Ok(counts)) = legacy_segment_scan.as_mut() {
                                counts.insert(slot, leftover);
                            }
                            return Err(legacy_leftover_segments_refusal(reclaim, leftover));
                        }
                        Err(SegmentScanError::BudgetExhausted) => {
                            legacy_segment_scan = Some(Err(SegmentScanError::BudgetExhausted));
                            return Err(legacy_budget_exhausted_refusal(reclaim));
                        }
                        Err(SegmentScanError::Io(err)) => {
                            return Err(legacy_scan_io_refusal(reclaim, &err));
                        }
                    }
                }
            }
        }
        cleanups += reclaim.cleaned.cleanups;
        deferred += reclaim.cleaned.deferred;
        segments += reclaim.segments_removed;
        total_failures += reclaim.cleaned.failed_cleanups + reclaim.segments_failed;
        if let Some(reason) = reclaim.refusal() {
            return Err(SlotPassedOver::Reclaim { reclaim, reason });
        }
        lock.write_owner(&base_owner)
            .map_err(SlotPassedOver::Lock)?;
        Ok(())
    })?;
    tracing::debug!(
        slot = claimed.slot,
        cleanups,
        deferred,
        segments,
        total_failures,
        "replay: claimed and reclaimed a resim namespace slot"
    );
    Ok(claimed)
}

#[cfg(unix)]
static PROCESS_RESIM_SLOT: Mutex<Option<ResimSlot>> = Mutex::new(None);

/// Why initializing a replay process's private transport failed.
#[cfg(unix)]
#[derive(Debug)]
pub enum ResimTransportInitError {
    /// Initializing `TransportManager` failed.
    Transport(crate::TransportError),
    /// Resolving config, claiming a slot, or verifying the active prefix failed.
    Slot(String),
}

#[cfg(unix)]
impl std::fmt::Display for ResimTransportInitError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Transport(err) => write!(f, "transport init failed: {err}"),
            Self::Slot(reason) => f.write_str(reason),
        }
    }
}

/// Claim (or reuse) this process's private replay namespace slot and initialize
/// the `TransportManager` singleton on `cer_resim_<slot:08x>_`.
///
/// Refuses if no slot is free, if the transport singleton was already
/// initialized on another namespace (such as the shared live `iox2_`
/// namespace), or if transport initialization fails. On refusal, no newly
/// claimed slot is retained.
#[cfg(unix)]
pub fn init_process_resim_transport(
    config: TransportConfig,
) -> Result<(Arc<TransportManager>, u32), ResimTransportInitError> {
    match TRANSPORT_KIND {
        TransportKind::InProcess => {
            let transport =
                TransportManager::init(config).map_err(ResimTransportInitError::Transport)?;
            Ok((transport, 0))
        }
        TransportKind::CrossProcess => {
            let base = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                Config::global_config().clone()
            })) {
                Ok(cfg) => cfg,
                Err(payload) => {
                    return Err(ResimTransportInitError::Slot(format!(
                        "failed to load iceoryx2 global config: {}",
                        panic_payload_message(payload)
                    )));
                }
            };
            init_process_resim_transport_on(config, &base)
        }
    }
}

/// Variant of [`init_process_resim_transport`] targeting an explicit base
/// iceoryx2 config.
#[cfg(unix)]
pub fn init_process_resim_transport_on(
    config: TransportConfig,
    base: &Config,
) -> Result<(Arc<TransportManager>, u32), ResimTransportInitError> {
    let mut held = PROCESS_RESIM_SLOT
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some(running_slot) = held.as_ref() {
        let slot = running_slot.slot;
        let expected = resim_namespace_prefix(slot);
        let transport = if let Ok(existing) = TransportManager::get() {
            existing
        } else {
            let ix_config = resim_ix_config(base, slot).map_err(ResimTransportInitError::Slot)?;
            TransportManager::init_with_config(config, ix_config)
                .map_err(ResimTransportInitError::Transport)?
        };
        let running = transport.iox_config().global.prefix.to_string();
        verify_resim_transport_prefix(&running, &expected)
            .map_err(ResimTransportInitError::Slot)?;
        return Ok((transport, slot));
    }
    if let Ok(existing) = TransportManager::get() {
        let running = existing.iox_config().global.prefix.to_string();
        return Err(ResimTransportInitError::Slot(format!(
            "the replay transport was already running on the iceoryx2 namespace '{running}' \
             instead of a private resim namespace; refusing to re-execute onto a namespace \
             other processes attach to"
        )));
    }
    let lock_dir = resim_slot_lock_dir(base);
    let claimed = claim_and_reclaim_resim_slot(
        base,
        &lock_dir,
        resim_segment_dir(),
        RESIM_NAMESPACE_SLOTS,
        STARTUP_DEAD_NODE_SWEEP_BUDGET,
    )
    .map_err(ResimTransportInitError::Slot)?;
    let slot = claimed.slot;
    let ix_config = resim_ix_config(base, slot).map_err(ResimTransportInitError::Slot)?;
    let transport = TransportManager::init_with_config(config, ix_config)
        .map_err(ResimTransportInitError::Transport)?;
    let expected = resim_namespace_prefix(slot);
    let running = transport.iox_config().global.prefix.to_string();
    verify_resim_transport_prefix(&running, &expected).map_err(ResimTransportInitError::Slot)?;
    *held = Some(claimed);
    Ok((transport, slot))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prefix_and_slot_round_trip_and_reject_lock_files() {
        for slot in [0, 1, 42, RESIM_NAMESPACE_SLOTS - 1, u32::MAX] {
            let prefix = resim_namespace_prefix(slot);
            assert_eq!(resim_namespace_slot(&format!("{prefix}seg")), Some(slot));
            assert_eq!(
                resim_namespace_slot(&format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock")),
                None
            );
        }
        assert_eq!(resim_namespace_slot("iox2_seg"), None);
        assert_eq!(resim_namespace_slot("cer_p_12345678_seg"), None);
        assert_eq!(resim_namespace_slot("cer_resim_0000000G_seg"), None);
    }

    #[test]
    fn verify_prefix_accepts_match_and_refuses_mismatch() {
        let expected = resim_namespace_prefix(0);
        assert!(verify_resim_transport_prefix(&expected, &expected).is_ok());
        for wrong in ["iox2_", &resim_namespace_prefix(1)] {
            let err = verify_resim_transport_prefix(wrong, &expected)
                .expect_err("wrong prefix must be refused");
            assert!(err.contains(wrong), "{err}");
            assert!(err.contains(&expected), "{err}");
        }
    }

    #[cfg(unix)]
    #[test]
    fn every_node_list_call_in_core_resim_slots_goes_through_guarded_helper() {
        let src: String = include_str!("resim_slots.rs")
            .lines()
            .map(|l| match l.find("//") {
                Some(i) => &l[..i],
                None => l,
            })
            .collect::<Vec<_>>()
            .join("\n");
        let production_src = src
            .split("#[cfg(test)]")
            .next()
            .expect("resim_slots production source");
        assert_eq!(
            production_src.matches("Node::<CerService>::list(").count(),
            1,
            "all Node::list walks in core resim_slots.rs must route through list_nodes_guarded"
        );
        assert!(
            production_src.contains("pub fn list_nodes_guarded("),
            "core resim_slots.rs must define list_nodes_guarded"
        );
    }

    #[cfg(target_os = "macos")]
    #[test]
    fn macos_real_shm_name_parser_accepts_four_digit_segments_and_rejects_malformed() {
        assert_eq!(
            parse_macos_real_shm_name(b"4242_1700000000_123456_7\0\0"),
            Ok(Some(("4242_1700000000_123456_7".to_string(), 4242)))
        );
        assert_eq!(parse_macos_real_shm_name(b"\0\0"), Ok(None));
        assert!(parse_macos_real_shm_name(b"0_1_2_3").is_err());
        assert!(parse_macos_real_shm_name(b"4242_1_2").is_err());
        assert!(parse_macos_real_shm_name(b"4242_a_2_3").is_err());
        assert!(parse_macos_real_shm_name(b"../etc/passwd").is_err());
    }

    #[cfg(target_os = "macos")]
    #[test]
    fn remove_leftover_segment_unlinks_real_macos_shm_object_without_leading_slash() {
        use std::ffi::CString;

        struct UnlinkGuard(CString);
        impl Drop for UnlinkGuard {
            fn drop(&mut self) {
                // SAFETY: `self.0` is a valid NUL-terminated POSIX shm name.
                unsafe {
                    crate::posix_shm::shm_unlink(self.0.as_ptr());
                }
            }
        }

        let pid = std::process::id();
        let real_name = format!("{pid}_1700000000_123456_9");
        let c_name = CString::new(real_name.as_str()).expect("valid CString");
        // SAFETY: `c_name` is a valid NUL-terminated POSIX shm name; mode 0o600
        // is passed as c_uint per Darwin's variadic `shm_open`.
        let fd = unsafe {
            crate::posix_shm::shm_open(
                c_name.as_ptr(),
                libc::O_CREAT | libc::O_EXCL | libc::O_RDWR,
                0o600 as libc::c_uint,
            )
        };
        assert!(
            fd >= 0,
            "shm_open({real_name}) failed: {}",
            std::io::Error::last_os_error()
        );
        // SAFETY: `fd` is a live open descriptor returned by `shm_open`.
        unsafe {
            libc::close(fd);
        }
        let _guard = UnlinkGuard(c_name.clone());

        let tmp = tempfile::tempdir().expect("tempdir");
        let state_path = tmp
            .path()
            .join(format!("{}00000000_test.shm_state", RESIM_NAMESPACE_MARKER));
        let mut buf = [0u8; 33];
        buf[..real_name.len()].copy_from_slice(real_name.as_bytes());
        std::fs::write(&state_path, buf).expect("write state file");

        assert_eq!(
            remove_leftover_segment(&state_path),
            SegmentRemoval::Removed
        );
        assert!(
            !state_path.exists(),
            "state file must be removed after unlinking its backing shm object"
        );
        // SAFETY: `c_name` is a valid NUL-terminated POSIX shm name.
        let probe_fd = unsafe { crate::posix_shm::shm_open(c_name.as_ptr(), libc::O_RDONLY, 0) };
        if probe_fd >= 0 {
            // SAFETY: close the leaked descriptor before failing the test.
            unsafe {
                libc::close(probe_fd);
            }
        }
        assert!(
            probe_fd < 0,
            "kernel shm object '{real_name}' was leaked instead of unlinked"
        );
        assert_eq!(
            std::io::Error::last_os_error().raw_os_error(),
            Some(libc::ENOENT)
        );
    }
}
