// SPDX-License-Identifier: AGPL-3.0-only
//! [`EstopLease`]: the robot's control lease shared with a count of the
//! e-stop engages that wait for its lock, plus durable `<data_dir>/estop.latch`
//! persistence so an engaged e-stop survives daemon restarts and crashes.
//!
//! The lease is a [`std::sync::Mutex`], which does not queue its waiters in
//! order: a thread that unlocks it and locks it again at once can take it
//! ahead of a thread that is already waiting. The `topic-publish` and
//! `service-call` act verbs send under that lock ([`crate::act_verbs`]).
//! [`EstopLease::engage`] counts the engage in before it waits for the lock
//! and out after it has engaged the latch, and the act verbs send only when
//! they read the count at zero under the lock, so an engage waits for at most
//! the one send that holds the lock when it starts waiting.
//!
//! [`EstopLease::holds`] is the e-stop read that the act verbs' refusal,
//! `restart`'s gate and the rcp plane's Act check share; the act verbs'
//! watcher and send path read the latch themselves. Its lock wait is
//! bounded by the same one send.
//!
//! When constructed with a latch path via [`EstopLease::open`], engaging writes
//! a versioned JSON [`EstopLatchRecord`] atomically (`0600` temp file, fsync,
//! rename, parent-dir fsync). On startup, any present latch path initializes
//! the lease engaged, failing closed if the file is corrupt, truncated,
//! unreadable, oversized, or not a regular file. [`EstopLease::clear`] removes
//! the latch file and fsyncs its parent directory before clearing in-memory
//! state, refusing to clear if unlink or fsync fails or if a concurrent engage
//! overtakes the clear.

use std::fs::OpenOptions;
use std::io::{self, Read as _};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, LockResult, Mutex, MutexGuard, PoisonError, TryLockResult};

use cerud::lease::{ControlLease, EstopState, SafeFrame};
use serde::{Deserialize, Serialize};

use crate::clock::RemotedClock;
use crate::private_file;

/// Schema version written into and accepted from `estop.latch`.
pub const ESTOP_LATCH_SCHEMA_VERSION: u32 = 1;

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

/// Outcome of loading `<data_dir>/estop.latch` at startup.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum LatchLoadState {
    /// No latch file exists at the path; e-stop starts clear.
    Clear,
    /// A valid latch record exists; e-stop starts engaged.
    Engaged(EstopLatchRecord),
    /// A latch path exists (or could not be inspected) and failed validation;
    /// e-stop starts engaged (fail closed).
    EngagedCorrupt { detail: String },
}

/// Inspect and strictly validate `path` at startup, failing closed on any
/// present corrupt, unreadable, oversized, symlinked, or non-regular entry.
pub(crate) fn load_latch_file(path: &Path) -> LatchLoadState {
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

/// Outcome of a successful [`EstopLease::clear`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ClearOutcome {
    /// True when the e-stop was engaged prior to this clear.
    pub was_engaged: bool,
    /// Previous engager identity when the latch was engaged.
    pub previous_by: Option<String>,
    /// Monotonic engage sequence observed when the clear succeeded.
    pub seen_seq: u64,
}

/// Failure modes for [`EstopLease::clear`]. Every error leaves the e-stop engaged.
#[derive(Debug, thiserror::Error)]
pub enum ClearError {
    /// A concurrent e-stop engage arrived while the clear was in progress.
    #[error("an e-stop engaged while clear-estop was running; e-stop remains engaged")]
    Overtaken,
    /// An internal mutex protecting the latch state is poisoned.
    #[error("e-stop latch lock is poisoned; e-stop remains engaged")]
    Poisoned,
    /// Removing or fsyncing the persisted latch file failed.
    #[error("failed to remove persisted e-stop latch file; e-stop remains engaged: {0}")]
    Io(#[from] io::Error),
}

/// The robot's control lease and the count of e-stop engages waiting for its
/// lock or holding it, optionally backed by `<data_dir>/estop.latch`. Clones
/// share all state, so the e-stop verbs, act verbs, `restart` gate, and rcp
/// plane are built from clones of one `EstopLease`.
#[derive(Clone, Debug)]
pub struct EstopLease {
    lease: Arc<Mutex<ControlLease>>,
    engaging: Arc<AtomicUsize>,
    engage_seq: Arc<AtomicU64>,
    latch_io: Arc<Mutex<()>>,
    latch_file: Option<PathBuf>,
    clock: RemotedClock,
}

impl EstopLease {
    /// `lease` with a count of its own, at zero, with no on-disk latch file.
    /// An engage through another `EstopLease` over the same lease is not
    /// counted on this one.
    pub fn new(lease: Arc<Mutex<ControlLease>>) -> Self {
        EstopLease {
            lease,
            engaging: Arc::new(AtomicUsize::new(0)),
            engage_seq: Arc::new(AtomicU64::new(0)),
            latch_io: Arc::new(Mutex::new(())),
            latch_file: None,
            clock: RemotedClock::wall(),
        }
    }

    /// Open a persisted `EstopLease` backed by `latch_file`.
    ///
    /// On startup, if `latch_file` exists, the lease initializes with e-stop
    /// ENGAGED. Any corrupt, truncated, unreadable, oversized, symlinked, or
    /// non-regular entry fails closed (engages the latch) and logs a warning.
    pub fn open(lease: Arc<Mutex<ControlLease>>, latch_file: PathBuf, clock: RemotedClock) -> Self {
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
            }
            LatchLoadState::EngagedCorrupt { detail } => {
                tracing::warn!(
                    path = %latch_file.display(),
                    error = %detail,
                    "cerulion_remoted: corrupt or unreadable e-stop latch file on startup; failing closed with e-stop ENGAGED"
                );
                let mut guard = lease.lock().unwrap_or_else(PoisonError::into_inner);
                guard.engage_estop(CORRUPT_LATCH_ACTOR);
            }
        }
        EstopLease {
            lease,
            engaging: Arc::new(AtomicUsize::new(0)),
            engage_seq: Arc::new(AtomicU64::new(0)),
            latch_io: Arc::new(Mutex::new(())),
            latch_file: Some(latch_file),
            clock,
        }
    }

    /// The control lease.
    pub fn lease(&self) -> &Arc<Mutex<ControlLease>> {
        &self.lease
    }

    /// The persisted latch file path, if configured.
    pub fn latch_file(&self) -> Option<&Path> {
        self.latch_file.as_deref()
    }

    /// Monotonic counter bumped on every engage call.
    pub fn engage_seq(&self) -> u64 {
        self.engage_seq.load(Ordering::SeqCst)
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
    /// [`EstopLease::engage`] is.
    pub fn lock(&self) -> LockResult<MutexGuard<'_, ControlLease>> {
        self.lease.lock()
    }

    /// Lock the control lease if no other thread holds it.
    pub fn try_lock(&self) -> TryLockResult<MutexGuard<'_, ControlLease>> {
        self.lease.try_lock()
    }

    /// Engage the e-stop for `session` using the default reason.
    pub fn engage(&self, session: &str) -> SafeFrame {
        self.engage_with_reason(session, DEFAULT_ENGAGE_REASON)
    }

    /// Engage the e-stop for `session` with `reason`: count the engage in, flip
    /// the in-memory latch immediately (taking a poisoned lock as it is), then
    /// atomically persist `<data_dir>/estop.latch` when configured. A disk
    /// persistence error is logged loudly and never fails or clears the
    /// in-memory e-stop.
    pub fn engage_with_reason(&self, session: &str, reason: &str) -> SafeFrame {
        let _counted = CountedIn::new(&self.engaging);
        self.engage_seq.fetch_add(1, Ordering::SeqCst);
        let safe = {
            let mut lease = self.lease.lock().unwrap_or_else(PoisonError::into_inner);
            lease.engage_estop(session)
        };
        if let Some(path) = &self.latch_file {
            let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
            // Re-assert engagement under latch_io so a racing clear cannot
            // leave memory clear while disk is latched, and read the effective
            // engager identity (idempotent engage preserves the first engager).
            let effective_actor = {
                let mut lease = self.lease.lock().unwrap_or_else(PoisonError::into_inner);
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
                .and_then(|bytes| private_file::write_private_atomic(path, &bytes))
            {
                Ok(()) => {}
                Err(err) => {
                    tracing::error!(
                        path = %path.display(),
                        actor = %record.actor,
                        error = %err,
                        "cerulion_remoted: failed to persist e-stop latch file; in-memory e-stop remains ENGAGED"
                    );
                }
            }
        }
        safe
    }

    /// Clear the e-stop latch after durably removing `<data_dir>/estop.latch`
    /// and fsyncing its parent directory. Never clears in-memory state if
    /// unlink or fsync fails, if any lock is poisoned, or if a concurrent
    /// engage overtakes this clear.
    pub fn clear(&self) -> Result<ClearOutcome, ClearError> {
        let seen_seq = self.engage_seq.load(Ordering::SeqCst);
        let _io = self.latch_io.lock().map_err(|_| ClearError::Poisoned)?;
        if self.engage_pending() || self.engage_seq.load(Ordering::SeqCst) != seen_seq {
            return Err(ClearError::Overtaken);
        }
        if self.lease.is_poisoned() {
            return Err(ClearError::Poisoned);
        }
        if let Some(path) = &self.latch_file {
            private_file::remove_file_durable(path)?;
        }
        let mut lease = self.lease.lock().map_err(|_| ClearError::Poisoned)?;
        if self.engage_pending() || self.engage_seq.load(Ordering::SeqCst) != seen_seq {
            return Err(ClearError::Overtaken);
        }
        let (was_engaged, previous_by) = match lease.estop() {
            EstopState::Clear => (false, None),
            EstopState::Engaged { by } => (true, Some(by.clone())),
        };
        lease.clear_estop();
        Ok(ClearOutcome {
            was_engaged,
            previous_by,
            seen_seq,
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
        // The lock-free read has already passed when the engage counts in:
        // `holds_under_lock` is the part of `holds` that waits for the lock,
        // so the count must be read again once the lock is taken.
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
        // The reader cannot return before the lock is released.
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

        // Authorized clear removes the file and clears in-memory state.
        let cleared = restarted.clear().unwrap();
        assert!(cleared.was_engaged);
        assert_eq!(cleared.previous_by.as_deref(), Some("operator-key-01"));
        assert!(!restarted.holds());
        assert!(!path.exists());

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
                matches!(loaded.clear(), Err(ClearError::Io(_))),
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
    fn clear_refuses_when_an_engage_is_in_flight() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("estop.latch");
        let l = persisted_lease(path.clone(), 1_000_000);
        l.engage("first");
        let _pending = CountedIn::new(&l.engaging);
        assert!(matches!(l.clear(), Err(ClearError::Overtaken)));
        assert!(l.holds());
        assert!(
            path.exists(),
            "overtaken clear must leave latch file intact"
        );
    }
}
