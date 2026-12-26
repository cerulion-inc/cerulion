// SPDX-License-Identifier: AGPL-3.0-only
//! The resolved connect parameters + the pure input parsers.
//!
//! The binary parses CLI flags into raw strings; these helpers turn them into
//! the typed [`ConnectConfig`] the worker consumes. Every parser is PURE and
//! oracle-tested — the only file-reading helpers are [`resolve_desk_seed`] (an
//! optional key file) and [`resolve_desk_account`] (the cached device cert,
//! A4), and both split a pure core ([`parse_device_cert`] for the latter)
//! from the I/O so the decision logic stays oracle-tested.

use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::time::Duration;

use cerulion_link::{EndpointId, RelayConfig};

use crate::error::{ConnectError, ConnectResult};

/// Default bound on each robot control/preamble read (f1 — bounded waits
/// everywhere; an admit-then-stall robot must not hang the pre-shutdown setup).
pub const DEFAULT_ROBOT_TIMEOUT: Duration = Duration::from_secs(30);

/// Which of the robot's topics to demand.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DemandSet {
    /// Demand nothing — fetch + print the catalog, then idle (the discoverable
    /// default: zero `--topic` and no `--all`).
    CatalogOnly,
    /// Demand exactly these topics (`--topic /x` repeated).
    Named(Vec<String>),
    /// Demand EVERY topic the catalog lists (`--all`).
    All,
}

impl DemandSet {
    /// Resolve the demand set from the CLI flags: `--all` wins; else the named
    /// topics if any; else the catalog-only default.
    pub fn from_flags(topics: Vec<String>, all: bool) -> Self {
        if all {
            DemandSet::All
        } else if topics.is_empty() {
            DemandSet::CatalogOnly
        } else {
            DemandSet::Named(topics)
        }
    }
}

/// The fully-resolved parameters for one `cerulion connect` session.
#[derive(Clone)]
pub struct ConnectConfig {
    /// The robot's iroh endpoint id (== its device key's public half).
    pub robot_eid: EndpointId,
    /// Optional direct socket addresses for the robot (LAN direct-dial); empty ⇒
    /// resolve the eid via relay/discovery.
    pub direct_addrs: Vec<SocketAddr>,
    /// Which topics to demand.
    pub demand: DemandSet,
    /// The desk's 32-byte ed25519 device seed (its iroh identity + pairing seed).
    pub desk_seed: [u8; 32],
    /// The iroh relay configuration.
    pub relay: RelayConfig,
    /// Where to materialize fetched `.msg`/YAML schemas so `topic echo` / `viz`
    /// can decode a never-seen type. `None` ⇒ skip schema materialization.
    pub schemas_dir: Option<PathBuf>,
    /// Bound on each robot control/preamble read (f1). The binary uses
    /// [`DEFAULT_ROBOT_TIMEOUT`]; tests can shorten it.
    pub robot_timeout: Duration,
    /// The desk's revocation-epoch cache DIRECTORY (`<robot>.epoch` files).
    /// The session PUSHES the cached epoch for the robot it dials — UNCONDITIONALLY:
    /// revocation propagation is not something a user opts
    /// into, and a flag would let someone dial a robot while silently withholding a
    /// revocation they are holding. `None` (an ephemeral desk key with no key file)
    /// simply means there is no cache to read — a no-op, never a refusal.
    ///
    /// The binary fills this from `epoch::resolve_epoch_dir_from_env`; tests inject a
    /// tempdir.
    pub epoch_dir: Option<PathBuf>,
    /// The name THIS DESK knows the dialed robot by — the key its
    /// revocation-epoch cache lookup uses (`<robot_name>.epoch` inside [`Self::epoch_dir`]).
    ///
    /// It is deliberately NOT the robot's own reported catalog identity. The desk dials
    /// an eid it chose and cryptographically authenticates; the cache is filed under the
    /// desk's own name for that robot (the name→eid pin in
    /// `~/.cerulion/robots.toml`). Keying by peer-supplied text would let the dialed
    /// robot select WHICH cached artifact it receives — e.g. another robot's signed
    /// epoch, whose revoked account/device ids are not its business.
    ///
    /// `None` when this desk has no verified name for the eid (a raw `--eid` dial of an
    /// unpinned robot, or an ambiguous reverse lookup): the session then pushes NOTHING
    /// and says so loudly — it never falls back to the peer's word.
    pub robot_name: Option<String>,
}

impl std::fmt::Debug for ConnectConfig {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let public =
            cerulion_pairing::client::DeviceIdentity::from_seed(&self.desk_seed).public_key();
        f.write_str("ConnectConfig { desk_seed: [REDACTED], desk_eid: \"")?;
        for byte in public.0 {
            write!(f, "{byte:02x}")?;
        }
        f.write_str("\" }")
    }
}

/// Parse a robot endpoint id from its 64-char hex form (the `--eid` flag).
///
/// The iroh `EndpointId` is an ed25519 public key; its canonical hex is 64
/// lowercase hex chars (32 bytes). A `0x` prefix and surrounding whitespace are
/// tolerated. A wrong length / non-hex / non-canonical key is a LOUD error naming
/// the value.
pub fn parse_eid(raw: &str) -> ConnectResult<EndpointId> {
    let trimmed = raw.trim();
    let hexed = trimmed.strip_prefix("0x").unwrap_or(trimmed);
    let bytes = hex::decode(hexed).map_err(|e| {
        ConnectError::Eid(format!(
            "'{raw}' is not valid hex ({e}); expected 64 hex chars (the robot's 32-byte device key)"
        ))
    })?;
    let arr: [u8; 32] = bytes.as_slice().try_into().map_err(|_| {
        ConnectError::Eid(format!(
            "'{raw}' decoded to {} bytes, but a robot endpoint id is exactly 32 bytes (64 hex chars)",
            bytes.len()
        ))
    })?;
    // `from_bytes` rejects a non-canonical / not-on-curve key — a real ed25519
    // public-key validity check, not just a length gate.
    EndpointId::from_bytes(&arr)
        .map_err(|e| ConnectError::Eid(format!("'{raw}' is not a valid ed25519 endpoint id: {e}")))
}

/// Parse an optional `--account` hex string into a 32-byte account id.
///
/// `None` (flag omitted) yields `None` — the `pair` ceremony then derives a
/// self-account from the desk device key. A present value MUST be 64 hex chars
/// (32 bytes); a `0x` prefix + surrounding whitespace are tolerated. A wrong
/// length / non-hex is a LOUD error naming the value (never a silent default).
pub fn parse_account(raw: Option<&str>) -> ConnectResult<Option<[u8; 32]>> {
    let Some(raw) = raw else {
        return Ok(None);
    };
    let trimmed = raw.trim();
    let hexed = trimmed.strip_prefix("0x").unwrap_or(trimmed);
    let bytes = hex::decode(hexed).map_err(|e| {
        ConnectError::DeskKey(format!(
            "--account '{raw}' is not valid hex ({e}); expected 64 hex chars (a 32-byte account id)"
        ))
    })?;
    let arr: [u8; 32] = bytes.as_slice().try_into().map_err(|_| {
        ConnectError::DeskKey(format!(
            "--account '{raw}' decoded to {} bytes, but an account id is exactly 32 bytes (64 hex chars)",
            bytes.len()
        ))
    })?;
    Ok(Some(arr))
}

/// Parse the repeatable `--addr ip:port` direct socket addresses.
pub fn parse_addrs(raw: &[String]) -> ConnectResult<Vec<SocketAddr>> {
    raw.iter()
        .map(|s| {
            s.trim().parse::<SocketAddr>().map_err(|e| {
                ConnectError::Addr(format!(
                    "'{s}' is not an ip:port socket address ({e}); e.g. 192.168.1.20:7842"
                ))
            })
        })
        .collect()
}

/// Resolve the desk's 32-byte device seed: from `key_file` if given (exactly 32
/// raw bytes), else a freshly-generated EPHEMERAL seed.
///
/// An ephemeral desk identity is UNPAIRED — an un-paired robot refuses it (the
/// intended v1 default: pair the desk first). A persisted key file gives the
/// desk a STABLE identity the robot can put on its access list.
pub fn resolve_desk_seed(key_file: Option<&Path>) -> ConnectResult<[u8; 32]> {
    match key_file {
        Some(path) => load_desk_seed(path),
        None => ephemeral_seed(),
    }
}

/// Resolve the desk seed for PAIRING: load `path` if it exists (exactly 32
/// bytes), else CREATE a fresh 32-byte key there (0600, parent dirs created 0700).
///
/// This is the persistent-identity path `cerulion pair` uses — an ephemeral key
/// the robot access-lists would vanish on exit, so pairing always writes a stable
/// key. An EXISTING key is NEVER overwritten: the new key is written to a synced
/// 0600 dot-named sibling that is hard-linked into place, which fails when the
/// target exists (`create_new` on the target is the fallback where hard links
/// are unavailable). A wrong-size existing file is a LOUD
/// error (never silently regenerated over a real key). The file handling is the
/// machine identity's own ([`cerulion_pairing::identity::load_or_create_key_file`]),
/// so this and `cerulion login` write keys the same way.
///
/// When `path` is spelled exactly as this machine's key under the config
/// directory (its `identity/device.key` or legacy `desk.key` name), the machine
/// key is loaded
/// or created through [`cerulion_pairing::identity::IdentityLayout`], so both
/// names stay one key.
#[cfg(all(unix, any(target_os = "linux", target_os = "android")))]
fn nonblocking_nofollow_flags() -> i32 {
    0o4000 | 0o400000
}

#[cfg(all(unix, not(any(target_os = "linux", target_os = "android"))))]
fn nonblocking_nofollow_flags() -> i32 {
    0x0004 | 0x0100
}

/// Refuse durable key enrollment (such as pairing or robot registration) while
/// a machine-key rotation is in the `replaced` phase without the publishing
/// marker. In that window `cerulion login` has not yet published `auth.json` and
/// may still roll back to the previous key.
pub fn ensure_machine_key_not_rollbackable(
    layout: &cerulion_pairing::identity::IdentityLayout,
) -> ConnectResult<()> {
    use std::io::Read as _;
    let identity_dir = layout.identity_dir();
    let state_path = identity_dir.join("device.key.rotation");
    let md = match std::fs::symlink_metadata(&state_path) {
        Ok(md) => md,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(e) => {
            return Err(ConnectError::DeskKey(format!(
                "inspecting machine key rotation state ({}): {e}",
                state_path.display()
            )));
        }
    };
    if !md.file_type().is_file() {
        return Err(ConnectError::DeskKey(format!(
            "machine key rotation state ({}) must be a regular file",
            state_path.display()
        )));
    }
    let mut options = std::fs::OpenOptions::new();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options.custom_flags(nonblocking_nofollow_flags());
    }
    let file = options.open(&state_path).map_err(|e| {
        ConnectError::DeskKey(format!(
            "reading machine key rotation state ({}): {e}",
            state_path.display()
        ))
    })?;
    if !file
        .metadata()
        .map(|m| m.file_type().is_file())
        .unwrap_or(false)
    {
        return Err(ConnectError::DeskKey(format!(
            "machine key rotation state ({}) must be a regular file",
            state_path.display()
        )));
    }
    let mut bytes = Vec::new();
    file.take(65).read_to_end(&mut bytes).map_err(|e| {
        ConnectError::DeskKey(format!(
            "reading machine key rotation state ({}): {e}",
            state_path.display()
        ))
    })?;
    if bytes.len() > 64 {
        return Err(ConnectError::DeskKey(format!(
            "machine key rotation state ({}) exceeds size limit",
            state_path.display()
        )));
    }
    let text = String::from_utf8(bytes).map_err(|e| {
        ConnectError::DeskKey(format!(
            "reading machine key rotation state ({}): {e}",
            state_path.display()
        ))
    })?;
    if text.trim() == "replaced" {
        let publishing_path = identity_dir.join("device.key.rotation.publishing");
        match std::fs::symlink_metadata(&publishing_path) {
            Ok(_) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                return Err(ConnectError::DeskKey(
                    "a machine key rotation is still in progress; finish `cerulion login` and retry pairing"
                        .to_string(),
                ));
            }
            Err(e) => {
                return Err(ConnectError::DeskKey(format!(
                    "inspecting machine key rotation state ({}): {e}",
                    publishing_path.display()
                )));
            }
        }
    }
    Ok(())
}

/// Explicitly calls `unlock()` on drop so the shared `flock` is released on
/// the open file description immediately even if a sibling thread forked a
/// subprocess while the lock was held.
struct StoreLockGuard(std::fs::File);

impl Drop for StoreLockGuard {
    fn drop(&mut self) {
        let _ = self.0.unlock();
    }
}

/// Hold the credential store lock (`<config>/.studio-auth.lock`, the lock
/// `cerulion login` holds while it rotates the machine key) shared across the
/// rotation guard and the key read of a durable enrollment, so both observe one
/// rotation state. The lock file is created when missing, as login does, so a
/// login that starts later waits for this enrollment to finish reading.
fn lock_store_for_enrollment(
    layout: &cerulion_pairing::identity::IdentityLayout,
) -> ConnectResult<StoreLockGuard> {
    let lock_path = layout.config_dir().join(".studio-auth.lock");
    // Pairing may enroll before the config directory exists; create it
    // owner-only, as the key creation and login do, before opening the lock.
    if !layout.config_dir().is_dir() {
        let mut builder = std::fs::DirBuilder::new();
        builder.recursive(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt as _;
            builder.mode(0o700);
        }
        builder.create(layout.config_dir()).map_err(|e| {
            ConnectError::DeskKey(format!(
                "opening credential store lock ({}): {e}",
                lock_path.display()
            ))
        })?;
    }
    let mut options = std::fs::OpenOptions::new();
    options.read(true).write(true).create(true).truncate(false);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options
            .mode(0o600)
            .custom_flags(nonblocking_nofollow_flags());
    }
    let file = options.open(&lock_path).map_err(|e| {
        ConnectError::DeskKey(format!(
            "opening credential store lock ({}): {e}",
            lock_path.display()
        ))
    })?;
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    loop {
        match file.try_lock_shared() {
            Ok(()) => return Ok(StoreLockGuard(file)),
            Err(std::fs::TryLockError::WouldBlock) => {
                if std::time::Instant::now() >= deadline {
                    return Err(ConnectError::DeskKey(format!(
                        "locking credential store for pairing ({}): another Cerulion process is writing the login state; retry",
                        lock_path.display()
                    )));
                }
                std::thread::sleep(std::time::Duration::from_millis(10));
            }
            Err(std::fs::TryLockError::Error(e)) => {
                return Err(ConnectError::DeskKey(format!(
                    "locking credential store for pairing ({}): {e}",
                    lock_path.display()
                )));
            }
        }
    }
}

/// Load the machine key for durable enrollment (pairing) while holding the
/// credential store lock across the rollback guard and the key read.
pub fn enroll_machine_key(
    layout: &cerulion_pairing::identity::IdentityLayout,
) -> ConnectResult<[u8; 32]> {
    let _store_lock = lock_store_for_enrollment(layout)?;
    ensure_machine_key_not_rollbackable(layout)?;
    let (key, _) = layout
        .load_or_create_machine_key()
        .map_err(|e| ConnectError::DeskKey(e.to_string()))?;
    Ok(*key.seed())
}

pub fn resolve_or_create_desk_seed(path: &Path) -> ConnectResult<[u8; 32]> {
    use cerulion_pairing::identity::{load_or_create_key_file, IdentityLayout, KeyOrigin};
    // Only this process's own machine key goes through the layout (rotation
    // markers, store lock). The comparison is on canonical paths, so relative
    // and `.`-prefixed spellings of that key still match. Any other path, such
    // as an explicit `--key-file` in another directory, reads or creates
    // exactly that file.
    let machine_layout = IdentityLayout::resolve()
        .ok()
        .filter(|l| names_machine_key_of(path, l));
    let _store_lock = match machine_layout.as_ref() {
        Some(layout) => Some(lock_store_for_enrollment(layout)?),
        None => None,
    };
    if let Some(layout) = machine_layout.as_ref() {
        ensure_machine_key_not_rollbackable(layout)?;
    }
    // Any spelling that names this machine's key (absolute, relative, or
    // `.`-prefixed) loads through the layout, so a pending rotation resolves
    // read-only to the same key for every caller.
    let (key, origin) = match machine_layout {
        Some(layout) => layout.load_or_create_machine_key(),
        None => load_or_create_key_file(path),
    }
    .map_err(|e| ConnectError::DeskKey(e.to_string()))?;
    match origin {
        KeyOrigin::Created => tracing::info!(
            path = %path.display(),
            fingerprint = %key.short_fingerprint(),
            "cerulion pair: created a new desk device key (0600)"
        ),
        _ => tracing::info!(
            path = %path.display(),
            fingerprint = %key.short_fingerprint(),
            "cerulion pair: using the existing desk device key"
        ),
    }
    Ok(*key.seed())
}

/// Verify that the effective desk key at `path` still matches `expected` and
/// is not in a rollback-able rotation phase.
///
/// Called by `cerulion-connectd pair` after the pairing code is read and again
/// before reporting pairing success, so a concurrent `cerulion login` that
/// rotated this machine's revoked key while pairing was waiting at the prompt
/// or running the ceremony cannot report success for the displaced key.
pub fn verify_desk_seed_unchanged(path: &Path, expected: &[u8; 32]) -> ConnectResult<()> {
    let machine_layout = cerulion_pairing::identity::IdentityLayout::resolve()
        .ok()
        .filter(|l| names_machine_key_of(path, l));
    let _store_lock = match machine_layout.as_ref() {
        Some(layout) => Some(lock_store_for_enrollment(layout)?),
        None => None,
    };
    if let Some(layout) = machine_layout.as_ref() {
        ensure_machine_key_not_rollbackable(layout)?;
    }
    let current = resolve_desk_seed(Some(path)).map_err(|e| {
        ConnectError::DeskKey(format!(
            "desk device key ({}) could not be verified ({e}); run pairing again",
            path.display()
        ))
    })?;
    if &current != expected {
        return Err(ConnectError::DeskKey(format!(
            "desk device key ({}) changed during pairing; run pairing again so the robot trusts the current key",
            path.display()
        )));
    }
    Ok(())
}

/// Canonical form of `path`: the path itself when it exists, otherwise its
/// canonical parent joined with its file name. Relative paths resolve against
/// the current directory.
fn canonical_key_path(path: &Path) -> Option<PathBuf> {
    if let Ok(c) = std::fs::canonicalize(path) {
        return Some(c);
    }
    // The file or its parent may not exist yet (for example
    // <config>/identity/device.key on a machine that only has desk.key).
    // Canonicalize the nearest existing ancestor and append the rest.
    let mut rest: Vec<std::ffi::OsString> = Vec::new();
    let mut cursor = path;
    loop {
        if let Ok(mut base) = std::fs::canonicalize(cursor) {
            for part in rest.iter().rev() {
                base.push(part);
            }
            return Some(base);
        }
        let name = cursor.file_name()?;
        if name == std::ffi::OsStr::new("..") {
            return None;
        }
        rest.push(name.to_os_string());
        cursor = match cursor.parent() {
            Some(p) if !p.as_os_str().is_empty() => p,
            _ => Path::new("."),
        };
        if rest.len() > 64 {
            return None;
        }
    }
}

/// Whether `path` names `layout`'s `<config>/desk.key` or
/// `<config>/identity/device.key`, comparing canonical paths.
fn names_machine_key_of(path: &Path, layout: &cerulion_pairing::identity::IdentityLayout) -> bool {
    if path == layout.legacy_desk_key_path() || path == layout.device_key_path() {
        return true;
    }
    let Some(canon) = canonical_key_path(path) else {
        return false;
    };
    [layout.legacy_desk_key_path(), layout.device_key_path()]
        .iter()
        .any(|machine| canonical_key_path(machine).as_ref() == Some(&canon))
}

/// Infer the machine [`cerulion_pairing::identity::IdentityLayout`] when `path`
/// spells `<config>/desk.key` or `<config>/identity/device.key`.
fn layout_for_machine_key_path(path: &Path) -> Option<cerulion_pairing::identity::IdentityLayout> {
    use std::ffi::OsStr;

    use cerulion_pairing::identity::{
        IdentityLayout, DEVICE_KEY_FILENAME, IDENTITY_SUBDIR, LEGACY_DESK_KEY_FILENAME,
    };
    fn normalize_parent(parent: &Path) -> &Path {
        if parent.as_os_str().is_empty() {
            Path::new(".")
        } else {
            parent
        }
    }

    let file_name = path.file_name()?;
    if file_name == OsStr::new(LEGACY_DESK_KEY_FILENAME) {
        let parent = normalize_parent(path.parent()?);
        return Some(IdentityLayout::at(parent));
    }
    if file_name == OsStr::new(DEVICE_KEY_FILENAME) {
        let identity_dir = path.parent()?;
        if identity_dir.file_name()? == OsStr::new(IDENTITY_SUBDIR) {
            let config_dir = normalize_parent(identity_dir.parent()?);
            return Some(IdentityLayout::at(config_dir));
        }
    }
    None
}

/// Location of `path`: its parent directory canonicalized (so symlinked
/// ancestors resolve) plus its own file name. The final component is not
/// followed, because rotation markers live beside the named path, not beside
/// whatever a symlink there points at.
fn key_location(path: &Path) -> Option<PathBuf> {
    let name = path.file_name()?;
    let parent = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let mut base = canonical_key_path(parent)?;
    base.push(name);
    Some(base)
}

/// Whether the path names this process's own `<config>/desk.key` or
/// `<config>/identity/device.key`, comparing locations with symlinked
/// ancestors resolved. When the process config dir cannot be resolved, no
/// path is known to be this process's key, so the answer is false.
fn is_process_machine_key(path: &Path) -> bool {
    is_process_machine_key_in(
        path,
        cerulion_pairing::identity::IdentityLayout::resolve()
            .ok()
            .as_ref(),
    )
}

/// [`is_process_machine_key`] against an already resolved process layout.
/// `None` means the config dir could not be resolved, and then no path is
/// this process's key.
fn is_process_machine_key_in(
    path: &Path,
    process: Option<&cerulion_pairing::identity::IdentityLayout>,
) -> bool {
    let Some(process) = process else {
        return false;
    };
    let Some(location) = key_location(path) else {
        return false;
    };
    [process.legacy_desk_key_path(), process.device_key_path()]
        .iter()
        .any(|machine| key_location(machine).as_ref() == Some(&location))
}

fn load_desk_seed(path: &Path) -> ConnectResult<[u8; 32]> {
    load_desk_seed_inner(path, || {}, || {}, || {}, || {})
}

fn load_desk_seed_inner(
    path: &Path,
    before_read: impl FnOnce(),
    after_read: impl FnOnce(),
    after_reread: impl FnOnce(),
    after_final_read: impl FnOnce(),
) -> ConnectResult<[u8; 32]> {
    load_desk_seed_with_attempts(
        path,
        MAX_DESK_SEED_SNAPSHOT_ATTEMPTS,
        before_read,
        after_read,
        after_reread,
        after_final_read,
    )
}

fn load_desk_seed_with_attempts(
    path: &Path,
    max_attempts: usize,
    before_read: impl FnOnce(),
    after_read: impl FnOnce(),
    after_reread: impl FnOnce(),
    after_final_read: impl FnOnce(),
) -> ConnectResult<[u8; 32]> {
    // Only this process's own machine key gets rotation handling. A foreign
    // explicit key file that happens to be named desk.key or
    // identity/device.key reads its own contents.
    let Some(layout) = layout_for_machine_key_path(path).filter(|_| is_process_machine_key(path))
    else {
        return read_desk_seed_file(path);
    };
    // Lock-free stable snapshot. A rotation writes its markers before it
    // changes either key name and removes them only after the final key is in
    // place, so a key read bracketed by two identical "no rotation" marker
    // snapshots saw the committed key. Any marker change retries, and a
    // pending rotation reconciles read-only. Readers take no lock and write
    // nothing, so they work on a read-only config dir and never wait behind a
    // login.
    let mut before_read = Some(before_read);
    let mut after_read = Some(after_read);
    let mut after_reread = Some(after_reread);
    let mut after_final_read = Some(after_final_read);
    for _ in 0..max_attempts {
        let start = rotation_marker_snapshot(&layout)?;
        if start.pending() {
            match layout.load_machine_key() {
                Ok(Some(key)) => return Ok(*key.seed()),
                Ok(None) => continue,
                Err(e) => return Err(ConnectError::DeskKey(e.to_string())),
            }
        }
        if let Some(hook) = before_read.take() {
            hook();
        }
        let seed = read_desk_seed_file(path)?;
        if let Some(hook) = after_read.take() {
            hook();
        }
        if rotation_marker_snapshot(&layout)? != start {
            continue;
        }
        let again = read_desk_seed_file(path)?;
        if let Some(hook) = after_reread.take() {
            hook();
        }
        if rotation_marker_snapshot(&layout)? != start {
            continue;
        }
        // Final key read after the last marker snapshot: a rotation that
        // committed after `again` was read changed the markers in between, so
        // an unchanged snapshot means this read sees the committed key.
        let latest = read_desk_seed_file(path)?;
        if let Some(hook) = after_final_read.take() {
            hook();
        }
        if rotation_marker_snapshot(&layout)? != start {
            continue;
        }
        if latest == again && again == seed {
            return Ok(latest);
        }
    }
    // Rotations kept overlapping every snapshot attempt. Refuse instead of
    // falling back to an unbracketed read that could observe an uncommitted key.
    Err(ConnectError::DeskKey(format!(
        "desk device key ({}) changed repeatedly during rotation; retry",
        path.display()
    )))
}

const MAX_DESK_SEED_SNAPSHOT_ATTEMPTS: usize = 16;

/// Presence and contents of the rotation markers, so a phase change between
/// two snapshots is detected even when both snapshots are pending.
#[derive(Debug, PartialEq, Eq)]
struct RotationMarkerSnapshot {
    backup: Option<Vec<u8>>,
    state: Option<Vec<u8>>,
    canonical_key: Option<FileIdentity>,
    legacy_key: Option<FileIdentity>,
}

/// Identity of a key file as the filesystem records it. Login writes keys by
/// renaming a staged file into place, which changes the inode, and an in-place
/// write changes mtime or ctime. A full rotation that starts and commits
/// between two snapshots therefore changes this identity even though both
/// snapshots show no markers.
#[derive(Debug, PartialEq, Eq)]
struct FileIdentity {
    len: u64,
    modified: Option<std::time::SystemTime>,
    #[cfg(unix)]
    inode: u64,
    #[cfg(unix)]
    changed: (i64, i64),
}

fn file_identity(path: &Path) -> ConnectResult<Option<FileIdentity>> {
    match std::fs::symlink_metadata(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(ConnectError::DeskKey(format!(
            "inspecting desk key ({}): {e}",
            path.display()
        ))),
        Ok(md) => {
            #[cfg(unix)]
            use std::os::unix::fs::MetadataExt as _;
            Ok(Some(FileIdentity {
                len: md.len(),
                modified: md.modified().ok(),
                #[cfg(unix)]
                inode: md.ino(),
                #[cfg(unix)]
                changed: (md.ctime(), md.ctime_nsec()),
            }))
        }
    }
}

impl RotationMarkerSnapshot {
    fn pending(&self) -> bool {
        self.backup.is_some() || self.state.is_some()
    }
}

fn rotation_marker_snapshot(
    layout: &cerulion_pairing::identity::IdentityLayout,
) -> ConnectResult<RotationMarkerSnapshot> {
    let identity_dir = layout.identity_dir();
    Ok(RotationMarkerSnapshot {
        backup: read_rotation_marker_bytes(&identity_dir.join("device.key.bak"))?,
        state: read_rotation_marker_bytes(&identity_dir.join("device.key.rotation"))?,
        canonical_key: file_identity(&layout.device_key_path())?,
        legacy_key: file_identity(&layout.legacy_desk_key_path())?,
    })
}

/// Marker bytes, or None when absent. Opens nonblocking and refuses
/// non-regular files, like the key reader, and reads at most 65 bytes.
pub fn read_rotation_marker_bytes(path: &Path) -> ConnectResult<Option<Vec<u8>>> {
    use std::io::Read as _;
    match std::fs::symlink_metadata(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => {
            return Err(ConnectError::DeskKey(format!(
                "inspecting machine key rotation state ({}): {e}",
                path.display()
            )))
        }
        Ok(_) => {}
    }
    let mut options = std::fs::OpenOptions::new();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options.custom_flags(nonblocking_nofollow_flags());
    }
    let file = match options.open(path) {
        Ok(f) => f,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => {
            return Err(ConnectError::DeskKey(format!(
                "reading machine key rotation state ({}): {e}",
                path.display()
            )))
        }
    };
    if !file.metadata().map(|m| m.is_file()).unwrap_or(false) {
        return Err(ConnectError::DeskKey(format!(
            "reading machine key rotation state ({}): expected a regular file",
            path.display()
        )));
    }
    let mut bytes = Vec::new();
    file.take(65).read_to_end(&mut bytes).map_err(|e| {
        ConnectError::DeskKey(format!(
            "reading machine key rotation state ({}): {e}",
            path.display()
        ))
    })?;
    Ok(Some(bytes))
}

fn read_desk_seed_file(path: &Path) -> ConnectResult<[u8; 32]> {
    cerulion_pairing::identity::read_key_file(path)
        .map(|key| *key.seed())
        .map_err(|e| ConnectError::DeskKey(e.to_string()))
}

/// Generate a fresh ephemeral 32-byte seed from OS entropy.
fn ephemeral_seed() -> ConnectResult<[u8; 32]> {
    let mut seed = [0u8; 32];
    getrandom::fill(&mut seed)
        .map_err(|e| ConnectError::KeyGen(format!("getrandom failed: {e}")))?;
    Ok(seed)
}

// ===========================================================================
// A4 — resolve the desk's cloud ACCOUNT from the cached device cert.
//
// `cerulion login` writes `~/.cerulion/device.cert` = `base64url(postcard(
// SignedDeviceCert))`, the cert the account service issues at login binding the
// desk's DEVICE key → its cloud account (A3's proof-of-possession model). The desk
// (transport) identity and the account thus travel together on-disk. These helpers
// are the READ half of that binding: given the desk's device SEED (its transport
// identity) they resolve the account the cached cert binds it to — so the netd WAN
// dial config presents an account-bound identity. There is NO second account file:
// the device cert is the ONE source, written once by `cerulion login`.
// ===========================================================================

/// Decode a cached device cert (`base64url(postcard(SignedDeviceCert))`, the exact
/// shape `cerulion login` writes) and return the account it binds `desk_public_key`
/// to (pairing A4). Delegates the I1 binding check to the shared
/// [`cerulion_pairing::format::SignedDeviceCert::account_for_device_key`] — the SAME
/// verifier `cerulion_cli_engine::device_binding` uses, so the desk CLI and the netd
/// WAN plane can never derive a DIFFERENT account from one cert.
///
/// Loud errors (never a silent/fabricated account): a non-base64url blob, a blob
/// that is not a `SignedDeviceCert`, or a cert that attests a DIFFERENT device key
/// than the desk holds (I1 — a stale/foreign cert). Pure — oracle-tested, no I/O.
pub fn parse_device_cert(cert_b64: &str, desk_public_key: &[u8; 32]) -> ConnectResult<[u8; 32]> {
    use base64::engine::general_purpose::URL_SAFE_NO_PAD;
    use base64::Engine;
    use cerulion_pairing::format::{PublicKey, SignedDeviceCert};

    let bytes = URL_SAFE_NO_PAD
        .decode(cert_b64.trim().as_bytes())
        .map_err(|e| ConnectError::DeviceCert(format!("not base64url: {e}")))?;
    let signed: SignedDeviceCert = postcard::from_bytes(&bytes).map_err(|e| {
        ConnectError::DeviceCert(format!(
            "did not decode as a SignedDeviceCert: {e} (re-run `cerulion login` to refresh it)"
        ))
    })?;
    let account = signed
        .account_for_device_key(&PublicKey(*desk_public_key))
        .map_err(|_| {
            ConnectError::DeviceCert(
                "attests a DIFFERENT device key than the desk holds (a stale or foreign cert) — \
                 re-run `cerulion login` to refresh it"
                    .into(),
            )
        })?;
    Ok(account.0)
}

/// Resolve the desk's cloud account for `desk_seed` from the cached device cert at
/// `cert_path` (pairing A4). Derives the desk's device public key from the seed (the
/// SAME `DeviceIdentity::from_seed` derivation the pairing layer uses) and reads the
/// cert bound to it:
///
/// - `Ok(Some(account))` — the cert exists and binds THIS desk key (the account bytes);
/// - `Ok(None)` — no cert is cached (the desk has not completed a login that issued
///   one) — the caller presents no account (never bricks; A5 gates the WAN plane);
/// - `Err(..)` — the cert exists but is corrupt OR binds a DIFFERENT key (a loud
///   misconfiguration; the caller warns and presents no account, never a WRONG one).
pub fn resolve_desk_account(
    desk_seed: &[u8; 32],
    cert_path: &Path,
) -> ConnectResult<Option<[u8; 32]>> {
    let cert_b64 = match std::fs::read_to_string(cert_path) {
        Ok(s) => s,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => {
            return Err(ConnectError::DeviceCert(format!(
                "reading {}: {e}",
                cert_path.display()
            )))
        }
    };
    let desk_public_key = cerulion_pairing::client::DeviceIdentity::from_seed(desk_seed)
        .public_key()
        .0;
    parse_device_cert(&cert_b64, &desk_public_key).map(Some)
}

// ===========================================================================
// A5 — the desk-side owner-signed grant CARRIAGE.
//
// The decided model: the robot's OWNER signs an access grant for a subject
// account; the DESK carries it and PRESENTS it at dial time; the robot verifies it
// OFFLINE against its own owner. This is the desk's READ + COMBINE half:
//
//   - the owner hands the subject a GRANT BUNDLE = { intermediate, owner_cert,
//     access_grant }, stored at `~/.cerulion/grants/<robot>.grant` (base64url(
//     postcard(..)), the SAME on-disk convention as A4's `device.cert`);
//   - the desk holds its OWN `device.cert` (its subject cert, A4);
//   - at dial time the desk COMBINES the bundle + its subject cert into the shared
//     `OwnerGrantPresentationWire` and hands the hex-encoded postcard blob to the
//     robot's `present-grant` ops verb.
//
// OWNER SHORT-CIRCUIT: the robot's OWNER needs NO grant — its device key is already
// bound to the owner account (OWNER_FULL) at claim, so the accept gate admits it.
// The owner's desk simply has no `<robot>.grant` file → `resolve_owner_grant`
// returns `Ok(None)` → the desk presents nothing (never bricks). Everything is
// offline; no online call on any dial/present path.
// ===========================================================================

/// The owner-provided half of an owner-signed grant, carried on the desk. Combined
/// at present time with the desk's OWN subject cert (`device.cert`) to form the full
/// [`cerulion_pairing::verify::OwnerGrantPresentationWire`] the `present-grant` verb
/// consumes. Serialized as `base64url(postcard(OwnerGrantBundle))` on disk (the A4
/// `device.cert` convention).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct OwnerGrantBundle {
    /// The root-signed intermediate certificate.
    pub intermediate: cerulion_pairing::format::SignedIntermediateCert,
    /// The OWNER's device cert (binds the grant's signing key to the owner account).
    pub owner_cert: cerulion_pairing::format::SignedDeviceCert,
    /// The owner-signed access grant (subject account + robot + scope).
    pub access_grant: cerulion_pairing::format::SignedAccessGrant,
}

impl OwnerGrantBundle {
    /// Decode a bundle from its on-disk `base64url(postcard(..))` form. Loud errors
    /// (never fail-open) on a non-base64url blob or a malformed bundle.
    pub fn from_b64(bundle_b64: &str) -> ConnectResult<Self> {
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        let bytes = URL_SAFE_NO_PAD
            .decode(bundle_b64.trim().as_bytes())
            .map_err(|e| ConnectError::OwnerGrant(format!("not base64url: {e}")))?;
        postcard::from_bytes(&bytes).map_err(|e| {
            ConnectError::OwnerGrant(format!(
                "did not decode as an owner-grant bundle: {e} (re-request the grant from the robot owner)"
            ))
        })
    }

    /// Encode to the on-disk `base64url(postcard(..))` form (the shape the owner's
    /// team page / CLI writes; used by the desk-side round-trip tests).
    pub fn to_b64(&self) -> ConnectResult<String> {
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        let bytes = postcard::to_stdvec(self).map_err(|e| {
            ConnectError::OwnerGrant(format!("encoding the grant bundle failed: {e}"))
        })?;
        Ok(URL_SAFE_NO_PAD.encode(bytes))
    }

    /// Combine this owner-provided bundle with the desk's OWN subject cert into the
    /// shared presentation wire, then hex-encode its postcard blob — the exact
    /// `grant_postcard` value the robot's `present-grant` ops verb decodes.
    ///
    /// Sanity-binds (never a chain verify — that is the robot's job) the grant's
    /// `subject` to the subject cert's account: a bundle granting a DIFFERENT account
    /// than the desk's own cert is a loud [`ConnectError::OwnerGrant`], so the desk
    /// never presents a grant that could not admit it.
    pub fn to_present_grant_blob(
        &self,
        subject_cert: cerulion_pairing::format::SignedDeviceCert,
    ) -> ConnectResult<String> {
        let grant_subject = self.access_grant.grant.subject;
        let cert_account = subject_cert.cert.account;
        if grant_subject != cert_account {
            return Err(ConnectError::OwnerGrant(format!(
                "grants access to account {} but the desk's own device cert is account {} — \
                 the grant was issued for a DIFFERENT account (re-request a grant for this desk's account)",
                hex::encode(grant_subject.0),
                hex::encode(cert_account.0)
            )));
        }
        let wire = cerulion_pairing::verify::OwnerGrantPresentationWire {
            intermediate: self.intermediate.clone(),
            owner_cert: self.owner_cert.clone(),
            subject_cert,
            access_grant: self.access_grant.clone(),
        };
        let bytes = wire.to_postcard().map_err(|e| {
            ConnectError::OwnerGrant(format!("encoding the presentation failed: {e}"))
        })?;
        Ok(hex::encode(bytes))
    }
}

/// Load the desk's OWN subject cert (`~/.cerulion/device.cert`, the exact A4 shape
/// `base64url(postcard(SignedDeviceCert))`) as a full `SignedDeviceCert`, asserting
/// it attests THIS desk key. Reuses the shared `account_for_device_key` binding
/// so the cert the desk presents can never bind a different key than its account
/// resolution derived. Pure — oracle-tested.
pub fn parse_desk_subject_cert(
    cert_b64: &str,
    desk_public_key: &[u8; 32],
) -> ConnectResult<cerulion_pairing::format::SignedDeviceCert> {
    use base64::engine::general_purpose::URL_SAFE_NO_PAD;
    use base64::Engine;
    use cerulion_pairing::format::{PublicKey, SignedDeviceCert};

    let bytes = URL_SAFE_NO_PAD
        .decode(cert_b64.trim().as_bytes())
        .map_err(|e| ConnectError::DeviceCert(format!("not base64url: {e}")))?;
    let signed: SignedDeviceCert = postcard::from_bytes(&bytes).map_err(|e| {
        ConnectError::DeviceCert(format!(
            "did not decode as a SignedDeviceCert: {e} (re-run `cerulion login` to refresh it)"
        ))
    })?;
    // I1: the cert must attest THIS desk key (never present a stale/foreign cert).
    signed
        .account_for_device_key(&PublicKey(*desk_public_key))
        .map_err(|_| {
            ConnectError::DeviceCert(
                "attests a DIFFERENT device key than the desk holds (a stale or foreign cert) — \
                 re-run `cerulion login` to refresh it"
                    .into(),
            )
        })?;
    Ok(signed)
}

/// Resolve the desk's `present-grant` blob for a robot (pairing A5). Loads the cached
/// owner-grant bundle at `grant_bundle_path`, combines it with the desk's own subject
/// cert at `device_cert_path`, and returns the hex-encoded presentation blob:
///
/// - `Ok(None)` — no `<robot>.grant` bundle is cached: the desk presents no grant.
///   This is the OWNER short-circuit (the owner needs none — its claim already admits
///   it) AND the not-yet-granted guest (the robot will refuse it at accept, with its reason).
/// - `Ok(Some(blob))` — the bundle exists, binds this desk's account, and combined
///   with the desk's subject cert into the presentation the `present-grant` verb takes.
/// - `Err(..)` — the bundle exists but is corrupt / grants a different account, or the
///   desk has no cached `device.cert` to combine it with (a loud misconfiguration; the
///   caller surfaces it rather than presenting a broken grant).
///
/// Fully offline — no network I/O on any path (never bricks).
pub fn resolve_owner_grant(
    desk_seed: &[u8; 32],
    device_cert_path: &Path,
    grant_bundle_path: &Path,
) -> ConnectResult<Option<String>> {
    // No cached bundle → the owner short-circuit / no-grant path: present nothing.
    let bundle_b64 = match std::fs::read_to_string(grant_bundle_path) {
        Ok(s) => s,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => {
            return Err(ConnectError::OwnerGrant(format!(
                "reading {}: {e}",
                grant_bundle_path.display()
            )))
        }
    };
    let bundle = OwnerGrantBundle::from_b64(&bundle_b64)?;

    // The desk MUST have its own subject cert to combine with the bundle.
    let cert_b64 = std::fs::read_to_string(device_cert_path).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            ConnectError::OwnerGrant(format!(
                "a grant bundle is cached at {} but no desk device cert is at {} — \
                 run `cerulion login` first (the grant is presented WITH the desk's own cert)",
                grant_bundle_path.display(),
                device_cert_path.display()
            ))
        } else {
            ConnectError::OwnerGrant(format!("reading {}: {e}", device_cert_path.display()))
        }
    })?;
    let desk_public_key = cerulion_pairing::client::DeviceIdentity::from_seed(desk_seed)
        .public_key()
        .0;
    let subject_cert = parse_desk_subject_cert(&cert_b64, &desk_public_key)?;
    bundle.to_present_grant_blob(subject_cert).map(Some)
}

/// Cached cloud-issued share-grant bundle (`<config>/share-grants/<robot_id>.json`),
/// written by the CLI's share-grant acquisition and renewal loop.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct CachedShareGrantWire {
    robot_id: String,
    grant: String,
    intermediate: String,
}

/// Wire shape matching `cerulion_remoted::pairing_verbs::PresentationWire` for
/// the `pair` ops verb's `presentation_postcard` argument.
#[derive(serde::Serialize)]
struct PairPresentationWire {
    intermediate: cerulion_pairing::format::SignedIntermediateCert,
    device_cert: cerulion_pairing::format::SignedDeviceCert,
    grant: cerulion_pairing::format::SignedGrant,
    delegation: Option<cerulion_pairing::format::Delegation>,
}

/// Resolve the desk's `pair` (`presentation_postcard`) hex blob from a cached
/// cloud-issued share-grant bundle (`<config>/share-grants/<robot_id>.json`)
/// combined with the desk's own `device.cert`.
///
/// - `Ok(None)` when no cached share grant exists at `share_grant_path`.
/// - `Ok(Some(blob))` when the bundle exists, binds this desk's account, and
///   encodes into the hex postcard blob expected by `pair` (`presentation_postcard`).
/// - `Err(..)` when the bundle or device cert is corrupt or mismatched.
pub fn resolve_share_grant(
    desk_seed: &[u8; 32],
    device_cert_path: &Path,
    share_grant_path: &Path,
) -> ConnectResult<Option<String>> {
    use base64::engine::general_purpose::URL_SAFE_NO_PAD;
    use base64::Engine;

    let raw = match std::fs::read_to_string(share_grant_path) {
        Ok(s) => s,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => {
            return Err(ConnectError::OwnerGrant(format!(
                "reading {}: {e}",
                share_grant_path.display()
            )))
        }
    };
    let bundle: CachedShareGrantWire = serde_json::from_str(&raw).map_err(|e| {
        ConnectError::OwnerGrant(format!(
            "parsing cached share grant {}: {e}",
            share_grant_path.display()
        ))
    })?;
    let grant_bytes = URL_SAFE_NO_PAD
        .decode(bundle.grant.trim().as_bytes())
        .map_err(|e| ConnectError::OwnerGrant(format!("cached share grant not base64url: {e}")))?;
    let grant: cerulion_pairing::format::SignedGrant = postcard::from_bytes(&grant_bytes)
        .map_err(|e| ConnectError::OwnerGrant(format!("cached share grant did not decode: {e}")))?;
    let expected_robot = URL_SAFE_NO_PAD.encode(grant.grant.robot.0);
    if bundle.robot_id.trim() != expected_robot {
        return Err(ConnectError::OwnerGrant(
            "cached share grant robot_id does not match the signed grant".into(),
        ));
    }
    let inter_bytes = URL_SAFE_NO_PAD
        .decode(bundle.intermediate.trim().as_bytes())
        .map_err(|e| {
            ConnectError::OwnerGrant(format!(
                "cached share grant intermediate not base64url: {e}"
            ))
        })?;
    let intermediate: cerulion_pairing::format::SignedIntermediateCert =
        postcard::from_bytes(&inter_bytes).map_err(|e| {
            ConnectError::OwnerGrant(format!(
                "cached share grant intermediate did not decode: {e}"
            ))
        })?;
    let cert_b64 = std::fs::read_to_string(device_cert_path).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            ConnectError::OwnerGrant(format!(
                "a share grant is cached at {} but no desk device cert is at {}; \
                 run `cerulion login` first",
                share_grant_path.display(),
                device_cert_path.display()
            ))
        } else {
            ConnectError::OwnerGrant(format!("reading {}: {e}", device_cert_path.display()))
        }
    })?;
    let desk_public_key = cerulion_pairing::client::DeviceIdentity::from_seed(desk_seed)
        .public_key()
        .0;
    let device_cert = parse_desk_subject_cert(&cert_b64, &desk_public_key)?;
    if grant.grant.subject != device_cert.cert.account {
        return Err(ConnectError::OwnerGrant(
            "cached share grant was issued for a different account than this desk's device cert"
                .into(),
        ));
    }
    let wire = PairPresentationWire {
        intermediate,
        device_cert,
        grant,
        delegation: None,
    };
    let bytes = postcard::to_stdvec(&wire).map_err(|e| {
        ConnectError::OwnerGrant(format!("encoding share grant presentation failed: {e}"))
    })?;
    Ok(Some(hex::encode(bytes)))
}

// ===========================================================================
// The desk-side revocation-EPOCH carriage.
//
// The decided model: revocations reach a robot because the DESKS that
// talk to it PUSH the latest signed epoch on connect. This is the desk's READ half
// (the exact sibling of A5's `resolve_owner_grant`):
//
//   - something online (Studio / the account page / a CLI sync) fetches
//     `GET /v1/robots/{id}/access` from the account service and caches its
//     `{ intermediate, signed_epoch }` pair at `~/.cerulion/epochs/<robot>.epoch`
//     as `base64url(postcard(EpochSyncWire))` — the SAME on-disk convention as A4's
//     `device.cert` and A5's `<robot>.grant`;
//   - at dial time the desk reads that cache and hands the hex-encoded postcard
//     blob to the robot's `sync_epoch` wire verb.
//
// NEVER BLOCKS THE CONNECTION (issue point 3). No cache ⇒ `Ok(None)` ⇒ push
// nothing. A corrupt cache ⇒ a loud `Err` the CALLER logs and then proceeds with
// the dial anyway — a desk that cannot deliver a revocation must still be able to
// reach the robot (the never-bricks-offline floor). Everything here is offline: no
// network I/O on any dial path, so an accountd outage costs nothing.
//
// The desk is a COURIER, not a trust anchor — there is deliberately NO desk-side
// signature check here. The robot re-verifies the intermediate against its own root
// set plus the epoch's signature, issuer, robot id, and monotonic floor
// (`TrustStore::apply_epoch`). A desk-side check would be duplicated policy that
// could only ever be MORE permissive than the robot's, never less.
// ===========================================================================

/// The desk's on-disk epoch cache filename for `robot` (inside the epochs dir):
/// `<robot>.epoch`, mirroring A5's `<robot>.grant`.
///
/// A verbatim re-export of [`cerulion_pairing::verify::epoch_cache_file_name`], which
/// is where the convention LIVES: the cache's WRITER
/// (`cerulion_cli_engine::account_cmd`) must stay iroh-free and therefore cannot link
/// this crate, so writer and reader share the one function in `cerulion_pairing`
/// rather than duplicating a name that could silently drift (a drifted name reads as
/// "nothing cached" forever, and revocations never travel).
pub use cerulion_pairing::verify::epoch_cache_file_name;

// The epoch-cache DIRECTORY resolver lives in `cerulion_pairing::verify`
// (`resolve_epoch_dir` + `EPOCH_DIR_ENV`), re-exported by [`crate::epoch`]. It is NOT
// duplicated here: `cerulion-netd`'s WAN plane and this crate's `cerulion connect`
// session must resolve the SAME directory from the SAME inputs (including the env
// override), or an epoch cached by one path is invisible to the other with no symptom
// at either end. The push itself remains unconditional — the env override relocates
// the cache, it can never disable a push.

/// Encode an epoch-sync artifact to its on-disk `base64url(postcard(..))` form —
/// what an online sync (Studio / the account page / a CLI) writes into the desk's
/// epoch cache after fetching `GET /v1/robots/{id}/access`.
pub fn encode_epoch_cache(wire: &cerulion_pairing::verify::EpochSyncWire) -> ConnectResult<String> {
    use base64::engine::general_purpose::URL_SAFE_NO_PAD;
    use base64::Engine;
    let bytes = wire
        .to_postcard()
        .map_err(|e| ConnectError::EpochSync(format!("encoding the epoch artifact failed: {e}")))?;
    Ok(URL_SAFE_NO_PAD.encode(bytes))
}

/// Decode a cached epoch artifact from its on-disk `base64url(postcard(..))` form.
/// Loud errors (never fail-open) on a non-base64url blob or a malformed artifact —
/// a silently-skipped corrupt cache would look exactly like a delivered revocation.
pub fn decode_epoch_cache(
    cache_b64: &str,
) -> ConnectResult<cerulion_pairing::verify::EpochSyncWire> {
    use base64::engine::general_purpose::URL_SAFE_NO_PAD;
    use base64::Engine;
    let bytes = URL_SAFE_NO_PAD
        .decode(cache_b64.trim().as_bytes())
        .map_err(|e| ConnectError::EpochSync(format!("not base64url: {e}")))?;
    cerulion_pairing::verify::EpochSyncWire::from_postcard(&bytes).map_err(|e| {
        ConnectError::EpochSync(format!(
            "did not decode as an epoch-sync artifact: {e} (re-sync it from the account service)"
        ))
    })
}

/// Resolve the desk's `sync_epoch` blob for a robot. Reads the cached
/// artifact at `epoch_cache_path` and returns the hex-encoded postcard blob the
/// robot's `sync_epoch` wire verb decodes:
///
/// - `Ok(None)` — nothing cached: the desk pushes no epoch. The NORMAL state for a
///   desk that has never synced this robot (and for every guest desk, since
///   `GET /v1/robots/{id}/access` is owner-only). The robot keeps whatever epoch it
///   already has; nothing is weakened.
/// - `Ok(Some(blob))` — the cached artifact, ready to hand to the verb.
/// - `Err(..)` — the cache exists but is unreadable / corrupt. LOUD, so an operator
///   sees that this desk is not carrying revocations; the caller logs it and dials
///   ANYWAY (never block the connection on epoch freshness).
///
/// Fully offline — no network I/O on any path.
pub fn resolve_epoch_sync(epoch_cache_path: &Path) -> ConnectResult<Option<String>> {
    let cache_b64 = match std::fs::read_to_string(epoch_cache_path) {
        Ok(s) => s,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => {
            return Err(ConnectError::EpochSync(format!(
                "reading {}: {e}",
                epoch_cache_path.display()
            )))
        }
    };
    let wire = decode_epoch_cache(&cache_b64)?;
    let bytes = wire.to_postcard().map_err(|e| {
        ConnectError::EpochSync(format!("re-encoding the cached epoch artifact failed: {e}"))
    })?;
    Ok(Some(hex::encode(bytes)))
}

#[cfg(test)]
mod tests {
    /// Serializes every test that changes the process current directory.
    static CWD_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    use super::*;

    #[test]
    fn connect_config_debug_redacts_seed_and_reports_public_identity() {
        // RFC 8032, section 7.1, test vector 1: independent public-key oracle.
        let seed = [
            0x9d, 0x61, 0xb1, 0x9d, 0xef, 0xfd, 0x5a, 0x60, 0xba, 0x84, 0x4a, 0xf4, 0x92, 0xec,
            0x2c, 0xc4, 0x44, 0x49, 0xc5, 0x69, 0x7b, 0x32, 0x69, 0x19, 0x70, 0x3b, 0xac, 0x03,
            0x1c, 0xae, 0x7f, 0x60,
        ];
        let public_hex = "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a";
        let secret_hex = "9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60";
        let public_bytes: [u8; 32] = hex::decode(public_hex).unwrap().try_into().unwrap();
        let config = ConnectConfig {
            robot_eid: EndpointId::from_bytes(&public_bytes).unwrap(),
            direct_addrs: Vec::new(),
            demand: DemandSet::CatalogOnly,
            desk_seed: seed,
            relay: RelayConfig::Disabled,
            schemas_dir: None,
            robot_timeout: Duration::from_secs(1),
            epoch_dir: None,
            robot_name: None,
        };
        let compact = format!("{config:?}");
        let pretty = format!("{config:#?}");
        assert_eq!(
            compact,
            format!("ConnectConfig {{ desk_seed: [REDACTED], desk_eid: \"{public_hex}\" }}")
        );
        for output in [compact, pretty] {
            assert!(output.contains("[REDACTED]"));
            assert!(output.contains(public_hex));
            assert!(!output.contains(secret_hex));
            assert!(!output.contains(&format!("{seed:?}")));
            assert!(!output.contains(&format!("{seed:#?}")));
        }
    }

    /// `--all` wins over named topics; named topics beat the catalog-only default;
    /// empty + no `--all` is catalog-only. Hand oracle.
    #[test]
    fn demand_set_resolution() {
        assert_eq!(
            DemandSet::from_flags(vec!["/a".into()], true),
            DemandSet::All,
            "--all wins even with named topics"
        );
        assert_eq!(
            DemandSet::from_flags(vec!["/a".into(), "/b".into()], false),
            DemandSet::Named(vec!["/a".into(), "/b".into()])
        );
        assert_eq!(
            DemandSet::from_flags(vec![], false),
            DemandSet::CatalogOnly,
            "zero topics + no --all is the discoverable catalog-only default"
        );
        assert_eq!(
            DemandSet::from_flags(vec![], true),
            DemandSet::All,
            "--all with no named topics is still All"
        );
    }

    /// A round-trip: a real 32-byte key hex-encoded parses back to the SAME
    /// endpoint id (derived via the pairing seed → public key equivalence).
    #[test]
    fn parse_eid_round_trips_a_real_key() {
        // Derive a real public key from a seed (the SAME derivation the desk +
        // robot use), hex-encode it, and parse it back.
        let seed = [7u8; 32];
        let public = cerulion_pairing::client::DeviceIdentity::from_seed(&seed)
            .public_key()
            .0;
        let hexed = hex::encode(public);
        let eid = parse_eid(&hexed).expect("a real key parses");
        assert_eq!(eid.as_bytes(), &public, "parsed eid == the derived key");

        // A `0x` prefix + surrounding whitespace are tolerated.
        let eid2 = parse_eid(&format!("  0x{hexed}  ")).expect("prefix+ws tolerated");
        assert_eq!(eid2.as_bytes(), &public);
    }

    /// Wrong length / non-hex are LOUD errors naming the value.
    #[test]
    fn parse_eid_rejects_bad_input() {
        // Too short (16 hex chars = 8 bytes).
        let err = parse_eid("deadbeefdeadbeef").unwrap_err();
        assert!(matches!(err, ConnectError::Eid(_)));
        assert!(err.to_string().contains("32 bytes"), "err: {err}");
        // Non-hex.
        let err = parse_eid("nothexnothexnothex").unwrap_err();
        assert!(matches!(err, ConnectError::Eid(_)));
        assert!(err.to_string().contains("not valid hex"), "err: {err}");
        // Empty.
        assert!(matches!(parse_eid(""), Err(ConnectError::Eid(_))));
    }

    /// Direct addresses parse (v4 + v6); a bad one is a LOUD error naming it.
    #[test]
    fn parse_addrs_oracle() {
        let addrs = parse_addrs(&["192.168.1.20:7842".to_string(), "[::1]:9000".to_string()])
            .expect("valid addrs");
        assert_eq!(addrs.len(), 2);
        assert_eq!(addrs[0], "192.168.1.20:7842".parse::<SocketAddr>().unwrap());

        let err = parse_addrs(&["not-an-addr".to_string()]).unwrap_err();
        assert!(matches!(err, ConnectError::Addr(_)));
        assert!(err.to_string().contains("not-an-addr"), "err: {err}");
        // A missing port is rejected.
        assert!(parse_addrs(&["192.168.1.20".to_string()]).is_err());
    }

    /// A 32-byte key file loads its exact bytes; a wrong-size file is a LOUD
    /// error; an absent file (with a path) errors (never fabricated).
    #[test]
    fn resolve_desk_seed_from_file() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("desk.key");
        let seed = [42u8; 32];
        std::fs::write(&path, seed).unwrap();
        assert_eq!(resolve_desk_seed(Some(&path)).unwrap(), seed);

        // Wrong size.
        let short = dir.path().join("short.key");
        std::fs::write(&short, [1u8; 16]).unwrap();
        let err = resolve_desk_seed(Some(&short)).unwrap_err();
        assert!(matches!(err, ConnectError::DeskKey(_)));
        assert!(err.to_string().contains("not 32"), "err: {err}");

        // Absent (with a path) → error (never fabricated).
        let missing = dir.path().join("nope.key");
        assert!(matches!(
            resolve_desk_seed(Some(&missing)),
            Err(ConnectError::DeskKey(_))
        ));
    }

    #[test]
    fn resolve_desk_seed_reconciles_pending_rotation_read_only() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x11u8; 32];
        let new_seed = [0x22u8; 32];
        let device_key = identity_dir.join("device.key");
        let desk_key = dir.path().join("desk.key");
        let backup = identity_dir.join("device.key.bak");
        let marker = identity_dir.join("device.key.rotation");

        // Prepared split state: device.key already has new_seed while desk.key holds old_seed.
        std::fs::write(&backup, old_seed).unwrap();
        std::fs::write(&marker, b"prepared\n").unwrap();
        std::fs::write(&device_key, new_seed).unwrap();
        std::fs::write(&desk_key, old_seed).unwrap();

        assert_eq!(resolve_desk_seed(Some(&device_key)).unwrap(), old_seed);
        assert_eq!(resolve_desk_seed(Some(&desk_key)).unwrap(), old_seed);
        assert_eq!(std::fs::read(&device_key).unwrap(), new_seed);
        assert!(backup.exists());
        assert!(marker.exists());

        // Replaced phase: both readers observe new_seed without mutating disk.
        std::fs::write(&desk_key, new_seed).unwrap();
        std::fs::write(&marker, b"replaced\n").unwrap();
        assert_eq!(resolve_desk_seed(Some(&device_key)).unwrap(), new_seed);
        assert_eq!(resolve_desk_seed(Some(&desk_key)).unwrap(), new_seed);
        assert!(backup.exists());
        assert!(marker.exists());
    }

    /// `--account`: omitted → `None` (self-account derived later); a 64-hex value
    /// → the 32 bytes (0x-prefix + whitespace tolerated); wrong length / non-hex →
    /// a LOUD error naming the value.
    #[test]
    fn parse_account_oracle() {
        assert_eq!(parse_account(None).unwrap(), None, "omitted → self-account");
        let hex64 = "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff";
        // Hand oracle: the 16-byte pattern 00 11 22 … ff, twice (NOT a self-compare
        // of `hex::decode`).
        let half: [u8; 16] = [
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd,
            0xee, 0xff,
        ];
        let mut expect = [0u8; 32];
        expect[..16].copy_from_slice(&half);
        expect[16..].copy_from_slice(&half);
        assert_eq!(parse_account(Some(hex64)).unwrap(), Some(expect));
        // 0x-prefix + surrounding whitespace tolerated.
        assert_eq!(
            parse_account(Some(&format!("  0x{hex64}  "))).unwrap(),
            Some(expect)
        );
        // Wrong length → loud error naming the value.
        let err = parse_account(Some("deadbeef")).unwrap_err();
        assert!(matches!(err, ConnectError::DeskKey(_)));
        assert!(err.to_string().contains("32 bytes"), "err: {err}");
        // Non-hex → loud error.
        let err = parse_account(Some("nothexnothexnothex")).unwrap_err();
        assert!(err.to_string().contains("not valid hex"), "err: {err}");
    }

    /// `resolve_or_create_desk_seed`: an ABSENT path is CREATED (32 bytes, mode
    /// 0600, non-zero, parent dirs made); an EXISTING key is loaded, NEVER
    /// regenerated (same bytes); a wrong-size existing file is a LOUD error.
    #[test]
    fn resolve_or_create_desk_seed_creates_0600_and_never_overwrites() {
        let dir = tempfile::tempdir().unwrap();
        // A nested path proves the parent dirs are created.
        let path = dir.path().join(".cerulion").join("desk.key");

        // 1. Absent → created.
        let s1 = resolve_or_create_desk_seed(&path).expect("create");
        assert!(path.exists(), "the key file must be created");
        let meta = std::fs::metadata(&path).unwrap();
        assert_eq!(meta.len(), 32, "a desk key is exactly 32 bytes");
        assert_ne!(s1, [0u8; 32], "a created key is real entropy, not zeros");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(
                meta.permissions().mode() & 0o777,
                0o600,
                "a desk key must be created 0600 (owner-only)"
            );
            let parent = std::fs::metadata(path.parent().unwrap()).unwrap();
            assert_eq!(
                parent.permissions().mode() & 0o777,
                0o700,
                "a created key directory is owner-only (0700)"
            );
        }

        // 2. Present → the SAME bytes, never regenerated (never overwritten).
        let s2 = resolve_or_create_desk_seed(&path).expect("load existing");
        assert_eq!(s1, s2, "an existing desk key is loaded, NEVER re-created");

        // 3. A wrong-size existing file → a LOUD error (never a silent regenerate).
        let bad = dir.path().join("bad.key");
        std::fs::write(&bad, [1u8; 16]).unwrap();
        let err = resolve_or_create_desk_seed(&bad).unwrap_err();
        assert!(matches!(err, ConnectError::DeskKey(_)), "err: {err}");
        assert!(err.to_string().contains("not 32"), "err: {err}");
    }

    /// An ephemeral seed (no key file) is non-zero and differs between calls
    /// (real OS entropy, not a fixed placeholder).
    #[test]
    fn resolve_desk_seed_ephemeral_is_random() {
        let a = resolve_desk_seed(None).expect("ephemeral a");
        let b = resolve_desk_seed(None).expect("ephemeral b");
        assert_ne!(a, [0u8; 32], "an ephemeral seed is not all-zero");
        assert_ne!(a, b, "two ephemeral seeds differ");
    }

    // --- pairing A4: device-cert → account resolution ------------------------

    /// The desk public key derived from `seed` (the SAME derivation the pairing
    /// layer + `resolve_desk_account` use).
    fn desk_public_key(seed: &[u8; 32]) -> [u8; 32] {
        cerulion_pairing::client::DeviceIdentity::from_seed(seed)
            .public_key()
            .0
    }

    /// Build a cached cert blob (`base64url(postcard(SignedDeviceCert))`, the EXACT
    /// shape `cerulion login` / `cerulion_cli_engine::device_binding` write + read)
    /// binding `device_key` → `account`. A throwaway issuer — the account resolver
    /// does NOT check the signature chain (that is the robot's job at pairing time).
    fn make_cert_b64(device_key: [u8; 32], account: [u8; 32]) -> String {
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        use cerulion_pairing::format::{
            AccountId, DeviceCert, PrincipalKind, PublicKey, Scope, Validity, FORMAT_VERSION,
        };
        let issuer = cerulion_pairing::client::DeviceIdentity::from_seed(&[0xAB; 32]);
        let cert = DeviceCert {
            version: FORMAT_VERSION,
            device_key: PublicKey(device_key),
            account: AccountId(account),
            principal_kind: PrincipalKind::Human,
            scope: Scope::OWNER_FULL,
            validity: Validity {
                not_before_ns: 0,
                not_after_ns: u64::MAX,
            },
            issued_at_ns: 0,
            issuer_key: issuer.public_key(),
        }
        .sign(&ed25519_dalek::SigningKey::from_bytes(&[0xAB; 32]));
        URL_SAFE_NO_PAD.encode(postcard::to_stdvec(&cert).unwrap())
    }

    /// `parse_device_cert`: a cert for THIS desk key resolves to the exact account
    /// bytes; a cert for a DIFFERENT key is a loud I1 refusal; garbage/non-cert
    /// blobs are loud errors (never a fabricated account). Hand oracles.
    #[test]
    fn parse_device_cert_oracle() {
        let seed = [7u8; 32];
        let key = desk_public_key(&seed);
        let account = [0x42u8; 32];
        let cert_b64 = make_cert_b64(key, account);

        // Matching key → the exact account bytes put in (NOT a self-compare).
        assert_eq!(parse_device_cert(&cert_b64, &key).unwrap(), account);

        // A cert that binds a DIFFERENT device key → I1 refusal naming the mismatch.
        let other_key = desk_public_key(&[9u8; 32]);
        let foreign = make_cert_b64(other_key, account);
        let err = parse_device_cert(&foreign, &key).unwrap_err();
        assert!(matches!(err, ConnectError::DeviceCert(_)));
        assert!(
            err.to_string().contains("DIFFERENT device key"),
            "err: {err}"
        );

        // Non-base64url → loud error.
        let err = parse_device_cert("not base64url !!!", &key).unwrap_err();
        assert!(err.to_string().contains("base64url"), "err: {err}");

        // Valid base64url whose bytes are NOT a SignedDeviceCert → loud decode error.
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        let junk = URL_SAFE_NO_PAD.encode(b"not a postcard SignedDeviceCert");
        let err = parse_device_cert(&junk, &key).unwrap_err();
        assert!(err.to_string().contains("SignedDeviceCert"), "err: {err}");
    }

    /// `resolve_desk_account`: an ABSENT cert file → `Ok(None)` (no fabricated
    /// account); a present cert bound to this desk key → `Ok(Some(account))`; a
    /// present cert bound to a FOREIGN key → a loud `Err` (never a wrong account).
    #[test]
    fn resolve_desk_account_oracle() {
        let dir = tempfile::tempdir().unwrap();
        let seed = [3u8; 32];
        let key = desk_public_key(&seed);
        let account = [0x77u8; 32];

        // 1. Absent cert file → Ok(None) (never logged in / no cert cached).
        let missing = dir.path().join("device.cert");
        assert_eq!(resolve_desk_account(&seed, &missing).unwrap(), None);

        // 2. Present cert bound to THIS desk key → Some(account) — the closed
        //    login→netd loop (the file shape is exactly what `cerulion login` writes).
        std::fs::write(&missing, make_cert_b64(key, account)).unwrap();
        assert_eq!(
            resolve_desk_account(&seed, &missing).unwrap(),
            Some(account)
        );

        // 3. Present cert bound to a DIFFERENT key (operator pointed the desk key
        //    env at a different key than the one that logged in) → loud Err, so the
        //    caller presents NO account rather than a wrong one.
        let foreign = dir.path().join("foreign.cert");
        std::fs::write(
            &foreign,
            make_cert_b64(desk_public_key(&[9u8; 32]), account),
        )
        .unwrap();
        let err = resolve_desk_account(&seed, &foreign).unwrap_err();
        assert!(matches!(err, ConnectError::DeviceCert(_)), "err: {err}");
    }

    // --- pairing A5: owner-signed grant carriage -----------------------------

    use cerulion_pairing::format::{
        AccessGrant, AccountId, IntermediateCert, PublicKey, RobotId, Role, Scope,
        SignedAccessGrant, SignedDeviceCert, SignedIntermediateCert,
    };
    use ed25519_dalek::SigningKey;

    const A5_ISSUED: u64 = 500_000_000_000;

    fn a5_sk(seed: u8) -> SigningKey {
        SigningKey::from_bytes(&[seed; 32])
    }
    fn a5_pk(k: &SigningKey) -> PublicKey {
        PublicKey(k.verifying_key().to_bytes())
    }
    fn a5_wide() -> cerulion_pairing::format::Validity {
        cerulion_pairing::format::Validity {
            not_before_ns: 0,
            not_after_ns: u64::MAX,
        }
    }
    fn a5_op_scope() -> Scope {
        Scope {
            role: Role::OPERATOR,
            caps: Scope::CAP_TELEOP | Scope::CAP_OBSERVE,
        }
    }

    fn a5_intermediate() -> SignedIntermediateCert {
        IntermediateCert {
            version: cerulion_pairing::format::FORMAT_VERSION,
            intermediate_key: a5_pk(&a5_sk(10)),
            validity: a5_wide(),
            issued_at_ns: A5_ISSUED,
            max_scope: Scope::OWNER_FULL,
        }
        .sign_by_roots(&[&a5_sk(1)])
    }

    /// The owner's device cert: account 0x01, device key sk(30), issued by the
    /// intermediate (sk(10)).
    fn a5_owner_cert() -> SignedDeviceCert {
        cerulion_pairing::format::DeviceCert {
            version: cerulion_pairing::format::FORMAT_VERSION,
            device_key: a5_pk(&a5_sk(30)),
            account: AccountId([0x01; 32]),
            principal_kind: cerulion_pairing::format::PrincipalKind::Human,
            scope: Scope::OWNER_FULL,
            validity: a5_wide(),
            issued_at_ns: A5_ISSUED,
            issuer_key: a5_pk(&a5_sk(10)),
        }
        .sign(&a5_sk(10))
    }

    /// A bundle granting `subject_account` the operator scope on robot 0x0B, signed by
    /// owner (sk(30)) / account 0x01.
    fn a5_bundle(subject_account: [u8; 32]) -> OwnerGrantBundle {
        let access_grant: SignedAccessGrant = AccessGrant {
            version: cerulion_pairing::format::FORMAT_VERSION,
            subject: AccountId(subject_account),
            robot: RobotId([0x0B; 32]),
            scope: a5_op_scope(),
            principal_kind: cerulion_pairing::format::PrincipalKind::Human,
            validity: a5_wide(),
            issued_at_ns: A5_ISSUED,
            owner: AccountId([0x01; 32]),
            owner_device_key: a5_pk(&a5_sk(30)),
        }
        .sign(&a5_sk(30));
        OwnerGrantBundle {
            intermediate: a5_intermediate(),
            owner_cert: a5_owner_cert(),
            access_grant,
        }
    }

    /// The desk's subject cert (`device.cert`) binding `desk_key` → `account`,
    /// base64url-postcard-encoded — the exact A4 shape.
    fn a5_subject_cert_b64(desk_key: [u8; 32], account: [u8; 32]) -> String {
        make_cert_b64(desk_key, account)
    }

    #[test]
    fn owner_grant_bundle_round_trips_through_b64() {
        let bundle = a5_bundle([0x0A; 32]);
        let b64 = bundle.to_b64().unwrap();
        let back = OwnerGrantBundle::from_b64(&b64).unwrap();
        assert_eq!(
            back, bundle,
            "the owner-grant bundle must survive the on-disk round-trip"
        );
        // Bad base64url + non-postcard bytes are LOUD (never fail-open).
        assert!(OwnerGrantBundle::from_b64("not base64url !!!")
            .unwrap_err()
            .to_string()
            .contains("base64url"));
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        let junk = URL_SAFE_NO_PAD.encode(b"not a bundle");
        assert!(OwnerGrantBundle::from_b64(&junk)
            .unwrap_err()
            .to_string()
            .contains("did not decode"));
    }

    #[test]
    fn to_present_grant_blob_combines_and_decodes_on_the_robot_side() {
        // The desk holds a subject cert binding its key → account 0x0A; the bundle
        // grants 0x0A. The combined blob decodes back to the SAME four fields via the
        // shared wire shape (byte-compat with the robot's `present-grant` verb).
        let seed = [3u8; 32];
        let desk_key = desk_public_key(&seed);
        let subject_account = [0x0A; 32];
        let subject_cert =
            parse_desk_subject_cert(&a5_subject_cert_b64(desk_key, subject_account), &desk_key)
                .unwrap();
        let bundle = a5_bundle(subject_account);
        let blob = bundle.to_present_grant_blob(subject_cert.clone()).unwrap();

        // Decode the way the robot's verb does — the shared pairing wire shape.
        let bytes = hex::decode(&blob).unwrap();
        let pres =
            cerulion_pairing::verify::OwnerGrantPresentationWire::from_postcard(&bytes).unwrap();
        // Hand oracle: the four fields are exactly what the desk combined.
        assert_eq!(pres.subject_cert, subject_cert);
        assert_eq!(pres.owner_cert, a5_owner_cert());
        assert_eq!(pres.access_grant.grant.subject, AccountId(subject_account));
        assert_eq!(pres.access_grant.grant.robot, RobotId([0x0B; 32]));
    }

    #[test]
    fn to_present_grant_blob_refuses_a_bundle_for_a_different_account() {
        // The bundle grants 0x0C but the desk's cert is account 0x0A → loud refusal,
        // so the desk never presents a grant that could not admit it.
        let seed = [3u8; 32];
        let desk_key = desk_public_key(&seed);
        let subject_cert =
            parse_desk_subject_cert(&a5_subject_cert_b64(desk_key, [0x0A; 32]), &desk_key).unwrap();
        let bundle = a5_bundle([0x0C; 32]); // a DIFFERENT account
        let err = bundle.to_present_grant_blob(subject_cert).unwrap_err();
        assert!(matches!(err, ConnectError::OwnerGrant(_)), "err: {err}");
        assert!(err.to_string().contains("DIFFERENT account"), "err: {err}");
    }

    #[test]
    fn resolve_owner_grant_oracle() {
        let dir = tempfile::tempdir().unwrap();
        let seed = [3u8; 32];
        let desk_key = desk_public_key(&seed);
        let subject_account = [0x0A; 32];
        let cert_path = dir.path().join("device.cert");
        let grant_path = dir.path().join("go2.grant");

        // 1. Absent bundle → Ok(None): the OWNER short-circuit / no-grant path.
        assert_eq!(
            resolve_owner_grant(&seed, &cert_path, &grant_path).unwrap(),
            None
        );

        // 2. Bundle present + a matching device cert → Some(blob) that decodes on the
        //    robot side to the desk's subject cert.
        std::fs::write(&grant_path, a5_bundle(subject_account).to_b64().unwrap()).unwrap();
        std::fs::write(&cert_path, a5_subject_cert_b64(desk_key, subject_account)).unwrap();
        let blob = resolve_owner_grant(&seed, &cert_path, &grant_path)
            .unwrap()
            .expect("a cached bundle + cert yields a present blob");
        let bytes = hex::decode(&blob).unwrap();
        let pres =
            cerulion_pairing::verify::OwnerGrantPresentationWire::from_postcard(&bytes).unwrap();
        assert_eq!(pres.access_grant.grant.subject, AccountId(subject_account));

        // 3. Bundle present but NO device cert → loud Err (present nothing broken).
        std::fs::remove_file(&cert_path).unwrap();
        let err = resolve_owner_grant(&seed, &cert_path, &grant_path).unwrap_err();
        assert!(matches!(err, ConnectError::OwnerGrant(_)), "err: {err}");
        assert!(err.to_string().contains("cerulion login"), "err: {err}");

        // 4. Corrupt bundle → loud Err.
        std::fs::write(&grant_path, "not-a-bundle").unwrap();
        assert!(matches!(
            resolve_owner_grant(&seed, &cert_path, &grant_path),
            Err(ConnectError::OwnerGrant(_))
        ));
    }

    // ---- The desk-side epoch carriage ----------------------------

    /// A cached epoch-sync artifact: the A5 intermediate (so it chains to the same
    /// root fixture) + a genuine signed epoch `n` for robot 0x0B revoking
    /// `revoked_account` and `revoked_device`.
    fn artifact(
        n: u64,
        revoked_account: [u8; 32],
        revoked_device: PublicKey,
    ) -> cerulion_pairing::verify::EpochSyncWire {
        let epoch = cerulion_pairing::format::AccessListEpoch {
            version: cerulion_pairing::format::FORMAT_VERSION,
            robot: RobotId([0x0B; 32]),
            epoch: n,
            min_robot_epoch: 0,
            pruned_before_ns: 0,
            device_pruned_before_ns: 0,
            revoked_accounts: vec![AccountId(revoked_account)],
            revoked_devices: vec![revoked_device],
            issued_at_ns: A5_ISSUED,
            issuer_key: a5_pk(&a5_sk(10)),
        }
        .sign(&a5_sk(10));
        cerulion_pairing::verify::EpochSyncWire::new(a5_intermediate(), epoch)
    }

    #[test]
    fn epoch_cache_round_trips_through_b64_and_refuses_junk_loudly() {
        let art = artifact(4, [0x0C; 32], a5_pk(&a5_sk(31)));
        let b64 = encode_epoch_cache(&art).unwrap();
        assert_eq!(
            decode_epoch_cache(&b64).unwrap(),
            art,
            "the epoch artifact must survive the on-disk round-trip"
        );
        // Bad base64url + non-postcard bytes are LOUD (never fail-open — a silently
        // skipped corrupt cache looks identical to a delivered revocation).
        assert!(decode_epoch_cache("not base64url !!!")
            .unwrap_err()
            .to_string()
            .contains("base64url"));
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        let junk = URL_SAFE_NO_PAD.encode(b"not an epoch artifact");
        assert!(decode_epoch_cache(&junk)
            .unwrap_err()
            .to_string()
            .contains("did not decode"));
    }

    // The epoch-cache DIRECTORY resolver's oracle lives with the resolver, in
    // `cerulion_pairing::verify` (`resolve_epoch_dir_is_the_one_desk_wide_rule`), and
    // the two-path AGREEMENT pin — netd's registry vs this crate's connect session
    // resolving the SAME path from the SAME inputs — is
    // `cerulion_wireclient::epoch::both_desk_paths_resolve_one_cache_path`.

    #[test]
    fn resolve_epoch_sync_oracle() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(epoch_cache_file_name("go2"));
        assert_eq!(path.file_name().unwrap(), "go2.epoch");
        // Traversal-safe: separators and dot-only names can never escape the dir.
        assert_eq!(
            epoch_cache_file_name("../../etc/passwd"),
            ".._.._etc_passwd.epoch"
        );
        assert_eq!(epoch_cache_file_name(".."), "__.epoch");
        assert_eq!(epoch_cache_file_name("  go2  "), "go2.epoch");
        // Empty / whitespace-only names must NOT become the hidden dotfile `.epoch`
        // (the vacuous-`all` arm): they get a sentinel.
        assert_eq!(epoch_cache_file_name(""), "_unnamed_.epoch");
        assert_eq!(epoch_cache_file_name("   "), "_unnamed_.epoch");

        // 1. Absent cache → Ok(None): the desk pushes nothing. The normal state for a
        //    never-synced desk and for every guest (the access endpoint is owner-only).
        assert_eq!(resolve_epoch_sync(&path).unwrap(), None);

        // 2. Cached → Some(blob) that decodes ROBOT-SIDE through the shared pairing
        //    wire shape, carrying the exact epoch/robot/revocation sets written.
        let revoked_device = a5_pk(&a5_sk(31));
        let art = artifact(9, [0x0C; 32], revoked_device);
        std::fs::write(&path, encode_epoch_cache(&art).unwrap()).unwrap();
        let blob = resolve_epoch_sync(&path)
            .unwrap()
            .expect("a cached artifact yields a push blob");
        let decoded = cerulion_pairing::verify::EpochSyncWire::from_postcard(
            &hex::decode(&blob).expect("the blob is hex — the wire verb hex-decodes it"),
        )
        .expect("the blob decodes as the shared wire shape");
        // Hand oracle: every carried field, not a self-compare against `art` alone.
        assert_eq!(decoded.signed_epoch.epoch_data.epoch, 9);
        assert_eq!(
            decoded.signed_epoch.epoch_data.robot,
            RobotId([0x0B; 32]),
            "the epoch must stay bound to its robot (the robot refuses a foreign one)"
        );
        assert_eq!(
            decoded.signed_epoch.epoch_data.revoked_accounts,
            vec![AccountId([0x0C; 32])]
        );
        assert_eq!(
            decoded.signed_epoch.epoch_data.revoked_devices,
            vec![revoked_device]
        );
        assert_eq!(decoded, art, "and the artifact survives whole");

        // 3. Corrupt cache → loud Err (the caller logs it and dials ANYWAY). BOTH
        //    corruption shapes are distinguished, so an operator can tell a mangled
        //    file from a stale-format one.
        //    (a) not base64url at all.
        std::fs::write(&path, "not-an-epoch-artifact").unwrap();
        let err = resolve_epoch_sync(&path).unwrap_err();
        assert!(matches!(err, ConnectError::EpochSync(_)), "err: {err}");
        assert!(
            err.to_string().contains("base64url"),
            "a mangled file must be named as such: {err}"
        );
        //    (b) valid base64url whose bytes are not an epoch artifact → the
        //        re-sync hint.
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        std::fs::write(&path, URL_SAFE_NO_PAD.encode(b"not an epoch artifact")).unwrap();
        let err = resolve_epoch_sync(&path).unwrap_err();
        assert!(matches!(err, ConnectError::EpochSync(_)), "err: {err}");
        assert!(
            err.to_string().contains("account service"),
            "the error must name the fix: {err}"
        );
    }

    #[test]
    fn resolve_epoch_sync_is_deterministic_across_reads() {
        // Two reads of the same cache produce the SAME blob — the push is a pure
        // function of the cached bytes (no clock, no entropy, no network).
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(epoch_cache_file_name("orin"));
        std::fs::write(
            &path,
            encode_epoch_cache(&artifact(2, [0x0C; 32], a5_pk(&a5_sk(31)))).unwrap(),
        )
        .unwrap();
        assert_eq!(
            resolve_epoch_sync(&path).unwrap(),
            resolve_epoch_sync(&path).unwrap()
        );
    }

    #[test]
    fn resolve_share_grant_combines_cached_bundle_and_device_cert_for_pair_verb() {
        use base64::engine::general_purpose::URL_SAFE_NO_PAD;
        use base64::Engine;
        use cerulion_pairing::format::{
            AccountId, DeviceCert, Grant, IntermediateCert, PrincipalKind, RobotId, Role, Scope,
            Validity, FORMAT_VERSION,
        };

        let dir = tempfile::tempdir().unwrap();
        let desk_seed = [0x31u8; 32];
        let desk_pk = cerulion_pairing::client::DeviceIdentity::from_seed(&desk_seed).public_key();
        let root_sk = a5_sk(1);
        let inter_sk = a5_sk(2);
        let inter_pk = a5_pk(&inter_sk);
        let subject = AccountId([0x44; 32]);
        let robot = RobotId([0x55; 32]);
        let validity = Validity {
            not_before_ns: 100,
            not_after_ns: 10_000,
        };
        let intermediate = IntermediateCert {
            version: FORMAT_VERSION,
            intermediate_key: inter_pk,
            validity,
            issued_at_ns: 100,
            max_scope: Scope::OWNER_FULL,
        }
        .sign_by_roots(&[&root_sk]);
        let device_cert = DeviceCert {
            version: FORMAT_VERSION,
            device_key: desk_pk,
            account: subject,
            principal_kind: PrincipalKind::Human,
            scope: Scope::OWNER_FULL,
            validity,
            issued_at_ns: 100,
            issuer_key: inter_pk,
        }
        .sign(&inter_sk);
        let grant = Grant {
            version: FORMAT_VERSION,
            subject,
            robot,
            scope: Scope {
                role: Role::OPERATOR,
                caps: Scope::CAP_OBSERVE,
            },
            principal_kind: PrincipalKind::Human,
            delegation_depth: 0,
            validity,
            issued_at_ns: 100,
            issuer: AccountId([0x99; 32]),
            issuer_key: inter_pk,
        }
        .sign(&inter_sk);

        let cert_path = dir.path().join("device.cert");
        let share_path = dir.path().join("share.json");
        assert_eq!(
            resolve_share_grant(&desk_seed, &cert_path, &share_path).unwrap(),
            None
        );

        std::fs::write(
            &cert_path,
            URL_SAFE_NO_PAD.encode(postcard::to_stdvec(&device_cert).unwrap()),
        )
        .unwrap();
        let cached = CachedShareGrantWire {
            robot_id: URL_SAFE_NO_PAD.encode(robot.0),
            grant: URL_SAFE_NO_PAD.encode(postcard::to_stdvec(&grant).unwrap()),
            intermediate: URL_SAFE_NO_PAD.encode(postcard::to_stdvec(&intermediate).unwrap()),
        };
        std::fs::write(&share_path, serde_json::to_vec(&cached).unwrap()).unwrap();

        let hex_blob = resolve_share_grant(&desk_seed, &cert_path, &share_path)
            .unwrap()
            .expect("cached share grant yields presentation_postcard blob");
        let raw = hex::decode(&hex_blob).unwrap();
        #[derive(serde::Deserialize)]
        struct DecodedWire {
            intermediate: cerulion_pairing::format::SignedIntermediateCert,
            device_cert: cerulion_pairing::format::SignedDeviceCert,
            grant: cerulion_pairing::format::SignedGrant,
            delegation: Option<cerulion_pairing::format::Delegation>,
        }
        let decoded: DecodedWire = postcard::from_bytes(&raw).unwrap();
        assert_eq!(decoded.intermediate, intermediate);
        assert_eq!(decoded.device_cert, device_cert);
        assert_eq!(decoded.grant, grant);
        assert!(decoded.delegation.is_none());
    }

    #[test]
    fn resolve_desk_seed_reconciles_relative_key_paths_from_config_dir() {
        let _guard = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let _home_r7 = R5HomeGuard::unset_pending();
        struct RestoreCwd(PathBuf);
        impl Drop for RestoreCwd {
            fn drop(&mut self) {
                let _ = std::env::set_current_dir(&self.0);
            }
        }
        let orig = std::env::current_dir().unwrap();

        let dir = tempfile::tempdir().unwrap();
        let _home_r7 = _home_r7.set(dir.path());
        let _restore = RestoreCwd(orig);
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x11u8; 32];
        let new_seed = [0x22u8; 32];
        std::fs::write(identity_dir.join("device.key.bak"), old_seed).unwrap();
        std::fs::write(identity_dir.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(identity_dir.join("device.key"), new_seed).unwrap();
        std::fs::write(dir.path().join("desk.key"), new_seed).unwrap();

        std::env::set_current_dir(dir.path()).unwrap();
        assert_eq!(
            resolve_desk_seed(Some(Path::new("desk.key"))).unwrap(),
            old_seed,
            "relative desk.key must resolve the backed-up seed during prepared rotation"
        );
        assert_eq!(
            resolve_desk_seed(Some(Path::new("identity/device.key"))).unwrap(),
            old_seed,
            "relative identity/device.key must resolve the backed-up seed during prepared rotation"
        );
    }

    #[test]
    fn resolve_or_create_desk_seed_refuses_replaced_without_publishing_marker_and_allows_after() {
        let dir = tempfile::tempdir().unwrap();
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x31u8; 32];
        let new_seed = [0x42u8; 32];
        std::fs::write(identity_dir.join("device.key.bak"), old_seed).unwrap();
        std::fs::write(identity_dir.join("device.key.rotation"), b"replaced\n").unwrap();
        std::fs::write(identity_dir.join("device.key"), new_seed).unwrap();
        std::fs::write(dir.path().join("desk.key"), new_seed).unwrap();

        let err = resolve_or_create_desk_seed(&identity_dir.join("device.key"))
            .expect_err("pairing must refuse a rollback-able replaced rotation");
        assert!(
            err.to_string().contains("still in progress")
                && err.to_string().contains("cerulion login"),
            "unexpected error: {err}"
        );

        std::fs::write(
            identity_dir.join("device.key.rotation.publishing"),
            b"publishing\n",
        )
        .unwrap();
        assert_eq!(
            resolve_or_create_desk_seed(&identity_dir.join("device.key")).unwrap(),
            new_seed,
            "pairing must allow the new key once publishing marker is present"
        );

        std::fs::remove_file(identity_dir.join("device.key.rotation.publishing")).unwrap();
        std::fs::remove_file(identity_dir.join("device.key.bak")).unwrap();
        std::fs::remove_file(identity_dir.join("device.key.rotation")).unwrap();
        assert_eq!(
            resolve_or_create_desk_seed(&identity_dir.join("device.key")).unwrap(),
            new_seed,
            "pairing must allow the new key after commit removes rotation files"
        );
    }

    #[test]
    fn load_desk_seed_reconciles_when_prepared_rotation_starts_during_read() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x51u8; 32];
        let new_seed = [0x62u8; 32];
        let key_path = identity_dir.join("device.key");
        std::fs::write(&key_path, old_seed).unwrap();
        std::fs::write(dir.path().join("desk.key"), old_seed).unwrap();

        let seed = load_desk_seed_inner(
            &key_path,
            || {
                std::fs::write(identity_dir.join("device.key.bak"), old_seed).unwrap();
                std::fs::write(identity_dir.join("device.key.rotation"), b"prepared\n").unwrap();
                std::fs::write(&key_path, new_seed).unwrap();
            },
            || {},
            || {},
            || {},
        )
        .unwrap();
        assert_eq!(
            seed, old_seed,
            "load_desk_seed must reconcile read-only when prepared rotation starts mid-read"
        );
    }

    #[cfg(unix)]
    fn r3_mkfifo(path: &std::path::Path) {
        let status = std::process::Command::new("mkfifo")
            .arg(path)
            .status()
            .expect("run mkfifo");
        assert!(status.success(), "mkfifo failed");
    }

    #[cfg(unix)]
    fn r3_within<T: Send + 'static>(
        limit: std::time::Duration,
        f: impl FnOnce() -> T + Send + 'static,
    ) -> T {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(f());
        });
        rx.recv_timeout(limit)
            .expect("call did not return within the bound: it blocked on the file")
    }

    #[cfg(unix)]
    #[test]
    fn r3_pairing_waits_for_a_login_holding_the_store_lock() {
        let dir = tempfile::tempdir().unwrap();
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        std::fs::create_dir_all(dir.path().join("identity")).unwrap();
        let key = dir.path().join("identity").join("device.key");
        std::fs::write(&key, [0x33u8; 32]).unwrap();
        let lock = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(dir.path().join(".studio-auth.lock"))
            .unwrap();
        lock.lock().unwrap();
        let k2 = key.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(resolve_or_create_desk_seed(&k2));
        });
        let early = rx.recv_timeout(std::time::Duration::from_millis(1500));
        lock.unlock().unwrap();
        assert!(
            early.is_err(),
            "pairing read the machine key while login held the credential store lock: {early:?}"
        );
        let after = rx
            .recv_timeout(std::time::Duration::from_secs(10))
            .expect("pairing finishes once the store lock is released");
        assert_eq!(after.unwrap(), [0x33u8; 32]);
    }

    #[cfg(unix)]
    #[test]
    fn r3_enrollment_guard_does_not_block_on_a_fifo_journal() {
        let dir = tempfile::tempdir().unwrap();
        let identity = dir.path().join("identity");
        std::fs::create_dir_all(&identity).unwrap();
        r3_mkfifo(&identity.join("device.key.rotation"));
        let layout = cerulion_pairing::identity::IdentityLayout::at(dir.path());
        let res = r3_within(std::time::Duration::from_secs(5), move || {
            ensure_machine_key_not_rollbackable(&layout).map_err(|e| e.to_string())
        });
        let err = res.expect_err("a FIFO journal must be refused");
        assert!(err.contains("regular file"), "unexpected error: {err}");
    }

    #[cfg(unix)]
    #[test]
    fn r3_read_only_seed_does_not_block_on_a_fifo_key() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(dir.path().join("identity")).unwrap();
        let key = dir.path().join("identity").join("device.key");
        r3_mkfifo(&key);
        let res = r3_within(std::time::Duration::from_secs(5), move || {
            resolve_desk_seed(Some(&key)).map_err(|e| e.to_string())
        });
        let err = res.expect_err("a FIFO key must be refused");
        assert!(err.contains("regular file"), "unexpected error: {err}");
    }

    #[test]
    fn r4_enroll_relative_key_path_returns_backup_during_prepared_rotation() {
        let _guard = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        struct RestoreCwd(PathBuf);
        impl Drop for RestoreCwd {
            fn drop(&mut self) {
                let _ = std::env::set_current_dir(&self.0);
            }
        }
        let orig = std::env::current_dir().unwrap();

        let dir = tempfile::tempdir().unwrap();
        let _restore = RestoreCwd(orig.clone());
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x11u8; 32];
        let new_seed = [0x22u8; 32];
        std::fs::write(identity_dir.join("device.key.bak"), old_seed).unwrap();
        std::fs::write(identity_dir.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(identity_dir.join("device.key"), new_seed).unwrap();
        std::fs::write(dir.path().join("desk.key"), new_seed).unwrap();

        std::env::set_current_dir(dir.path()).unwrap();
        let via_desk = resolve_or_create_desk_seed(Path::new("desk.key"));
        let via_device = resolve_or_create_desk_seed(Path::new("identity/device.key"));
        let via_dot = resolve_or_create_desk_seed(Path::new("./desk.key"));
        let via_dot_device = resolve_or_create_desk_seed(Path::new("./identity/device.key"));
        std::env::set_current_dir(&orig).unwrap();

        assert_eq!(
            via_desk.unwrap(),
            old_seed,
            "relative desk.key must enroll the backed-up seed during a prepared rotation"
        );
        assert_eq!(
            via_device.unwrap(),
            old_seed,
            "relative identity/device.key must enroll the backed-up seed during a prepared rotation"
        );
        assert_eq!(via_dot.unwrap(), old_seed, "./desk.key");
        assert_eq!(via_dot_device.unwrap(), old_seed, "./identity/device.key");
        assert_eq!(
            std::fs::read(identity_dir.join("device.key")).unwrap(),
            new_seed
        );
        assert!(identity_dir.join("device.key.bak").exists());
    }

    #[test]
    fn r4_reader_does_not_return_revoked_seed_when_rotation_commits_during_read() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x51u8; 32];
        let new_seed = [0x62u8; 32];
        let key_path = identity_dir.join("device.key");
        let desk_path = dir.path().join("desk.key");
        std::fs::write(&key_path, old_seed).unwrap();
        std::fs::write(&desk_path, old_seed).unwrap();

        let seed = load_desk_seed_inner(
            &key_path,
            || {},
            || {
                // A login rotates the revoked key and commits before the reader resumes.
                std::fs::write(identity_dir.join("device.key.bak"), old_seed).unwrap();
                std::fs::write(identity_dir.join("device.key.rotation"), b"prepared\n").unwrap();
                std::fs::write(&key_path, new_seed).unwrap();
                std::fs::write(&desk_path, new_seed).unwrap();
                std::fs::write(identity_dir.join("device.key.rotation"), b"replaced\n").unwrap();
                std::fs::remove_file(identity_dir.join("device.key.bak")).unwrap();
                std::fs::remove_file(identity_dir.join("device.key.rotation")).unwrap();
            },
            || {},
            || {},
        )
        .unwrap();
        assert_eq!(
            seed, new_seed,
            "a reader must not return the revoked seed after the rotation committed"
        );
    }

    struct R5HomeGuard(Option<std::ffi::OsString>);
    impl R5HomeGuard {
        fn unset_pending() -> Self {
            Self(std::env::var_os("CERULION_HOME"))
        }
        fn set(self, dir: &Path) -> Self {
            std::env::set_var("CERULION_HOME", dir);
            self
        }
    }
    impl Drop for R5HomeGuard {
        fn drop(&mut self) {
            match self.0.take() {
                Some(v) => std::env::set_var("CERULION_HOME", v),
                None => std::env::remove_var("CERULION_HOME"),
            }
        }
    }

    /// A login-style commit of a rotation from 0x51 to 0x62. It takes the
    /// exclusive credential store lock first, as login does, and does nothing
    /// while a reader holds that lock shared.
    fn r5_try_commit_rotation(dir: &Path) -> bool {
        let lock = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(dir.join(".studio-auth.lock"))
            .unwrap();
        if lock.try_lock().is_err() {
            return false;
        }
        let identity_dir = dir.join("identity");
        let old_seed = [0x51u8; 32];
        let new_seed = [0x62u8; 32];
        std::fs::write(identity_dir.join("device.key.bak"), old_seed).unwrap();
        std::fs::write(identity_dir.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(identity_dir.join("device.key"), new_seed).unwrap();
        std::fs::write(dir.join("desk.key"), new_seed).unwrap();
        std::fs::write(identity_dir.join("device.key.rotation"), b"replaced\n").unwrap();
        std::fs::remove_file(identity_dir.join("device.key.bak")).unwrap();
        std::fs::remove_file(identity_dir.join("device.key.rotation")).unwrap();
        lock.unlock().unwrap();
        true
    }

    #[test]
    fn r5_reader_never_returns_a_seed_a_commit_replaced_after_the_reread() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let key_path = identity_dir.join("device.key");
        std::fs::write(&key_path, [0x51u8; 32]).unwrap();
        std::fs::write(dir.path().join("desk.key"), [0x51u8; 32]).unwrap();
        let root = dir.path().to_path_buf();
        let mut committed = false;
        let seed = load_desk_seed_inner(
            &key_path,
            || {},
            || {},
            || {
                committed = r5_try_commit_rotation(&root);
            },
            || {},
        )
        .unwrap();
        let on_disk = std::fs::read(&key_path).unwrap();
        assert_eq!(
            seed.as_slice(),
            on_disk.as_slice(),
            "reader returned {:#x} but the disk holds {:#x} (commit interleaved: {committed})",
            seed[0],
            on_disk[0]
        );
    }

    fn r5_foreign_setup() -> (tempfile::TempDir, tempfile::TempDir, R5HomeGuard) {
        let home = tempfile::tempdir().unwrap();
        let guard = R5HomeGuard::unset_pending().set(home.path());
        let foreign = tempfile::tempdir().unwrap();
        (home, foreign, guard)
    }

    #[test]
    fn r5_foreign_key_file_in_prepared_rotation_returns_its_own_contents() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (_home, foreign, _g) = r5_foreign_setup();
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key.bak"), [0x11u8; 32]).unwrap();
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(id.join("device.key"), [0x44u8; 32]).unwrap();
        std::fs::write(foreign.path().join("desk.key"), [0x44u8; 32]).unwrap();
        assert_eq!(
            resolve_or_create_desk_seed(&foreign.path().join("desk.key")).unwrap(),
            [0x44u8; 32]
        );
    }

    #[test]
    fn r5_foreign_absent_desk_key_does_not_adopt_identity_key() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (_home, foreign, _g) = r5_foreign_setup();
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key"), [0x44u8; 32]).unwrap();
        let desk = foreign.path().join("desk.key");
        let seed = resolve_or_create_desk_seed(&desk).unwrap();
        assert_ne!(
            seed, [0x44u8; 32],
            "foreign desk.key must not adopt identity/device.key"
        );
        assert_eq!(std::fs::read(&desk).unwrap(), seed);
        assert_eq!(std::fs::read(id.join("device.key")).unwrap(), [0x44u8; 32]);
    }

    #[test]
    fn r5_foreign_desk_key_differing_from_identity_key_returns_its_contents() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (_home, foreign, _g) = r5_foreign_setup();
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key"), [0x55u8; 32]).unwrap();
        std::fs::write(foreign.path().join("desk.key"), [0x44u8; 32]).unwrap();
        assert_eq!(
            resolve_or_create_desk_seed(&foreign.path().join("desk.key")).unwrap(),
            [0x44u8; 32]
        );
    }

    #[test]
    fn r5_empty_foreign_dir_creates_only_the_exact_key_path() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (_home, foreign, _g) = r5_foreign_setup();
        let desk = foreign.path().join("desk.key");
        let seed = resolve_or_create_desk_seed(&desk).unwrap();
        assert_eq!(std::fs::read(&desk).unwrap(), seed);
        assert!(!foreign.path().join("identity").exists());
        assert!(!foreign.path().join(".studio-auth.lock").exists());
    }

    #[test]
    fn r5_relative_spelling_of_process_machine_key_still_enrolls_backup() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        struct Restore(PathBuf);
        impl Drop for Restore {
            fn drop(&mut self) {
                let _ = std::env::set_current_dir(&self.0);
            }
        }

        let dir = tempfile::tempdir().unwrap();
        let _restore = Restore(std::env::current_dir().unwrap());
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let id = dir.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key.bak"), [0x11u8; 32]).unwrap();
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(id.join("device.key"), [0x22u8; 32]).unwrap();
        std::fs::write(dir.path().join("desk.key"), [0x22u8; 32]).unwrap();
        std::env::set_current_dir(dir.path()).unwrap();
        assert_eq!(
            resolve_or_create_desk_seed(Path::new("./desk.key")).unwrap(),
            [0x11u8; 32]
        );
        assert_eq!(
            resolve_or_create_desk_seed(Path::new("identity/device.key")).unwrap(),
            [0x11u8; 32]
        );
    }

    #[test]
    fn r6_enroll_identity_path_adopts_legacy_desk_key_when_identity_dir_is_absent() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let home = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(home.path());
        let legacy = [0x77u8; 32];
        std::fs::write(home.path().join("desk.key"), legacy).unwrap();
        assert!(!home.path().join("identity").exists());
        let seed =
            resolve_or_create_desk_seed(&home.path().join("identity").join("device.key")).unwrap();
        assert_eq!(
            seed, legacy,
            "identity/device.key must adopt the legacy desk.key"
        );
        assert_eq!(std::fs::read(home.path().join("desk.key")).unwrap(), legacy);
    }

    #[cfg(unix)]
    #[test]
    fn r6_explicit_desk_key_reads_without_writing_beside_it() {
        use std::os::unix::fs::PermissionsExt as _;
        let foreign = tempfile::tempdir().unwrap();
        let desk = foreign.path().join("desk.key");
        std::fs::write(&desk, [0x45u8; 32]).unwrap();
        std::fs::set_permissions(foreign.path(), std::fs::Permissions::from_mode(0o555)).unwrap();
        let d = desk.clone();
        let res = r3_within(std::time::Duration::from_secs(5), move || {
            resolve_desk_seed(Some(&d)).map_err(|e| e.to_string())
        });
        std::fs::set_permissions(foreign.path(), std::fs::Permissions::from_mode(0o755)).unwrap();
        assert_eq!(
            res.unwrap(),
            [0x45u8; 32],
            "a readable key in a read-only directory must load"
        );
        assert!(!foreign.path().join(".studio-auth.lock").exists());
    }

    #[cfg(unix)]
    #[test]
    fn r6_reader_does_not_wait_for_a_login_holding_the_store_lock() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let key = identity_dir.join("device.key");
        std::fs::write(&key, [0x36u8; 32]).unwrap();
        let lock = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(dir.path().join(".studio-auth.lock"))
            .unwrap();
        lock.lock().unwrap();
        let k2 = key.clone();
        let started = std::time::Instant::now();
        let res = r3_within(std::time::Duration::from_secs(2), move || {
            resolve_desk_seed(Some(&k2)).map_err(|e| e.to_string())
        });
        let elapsed = started.elapsed();
        lock.unlock().unwrap();
        assert_eq!(res.unwrap(), [0x36u8; 32]);
        assert!(
            elapsed < std::time::Duration::from_secs(1),
            "reader waited {elapsed:?} behind the store lock"
        );
    }

    /// A login-style rotation written the way login writes: staged file renamed
    /// into place. Commits fully, from 0x51 to 0x62, leaving no markers.
    fn r7_commit_rotation_by_rename(dir: &Path) {
        fn put(path: &Path, bytes: &[u8]) {
            let tmp = path.with_extension("tmp-r7");
            std::fs::write(&tmp, bytes).unwrap();
            std::fs::rename(&tmp, path).unwrap();
        }
        let identity_dir = dir.join("identity");
        put(&identity_dir.join("device.key.bak"), &[0x51u8; 32]);
        put(&identity_dir.join("device.key.rotation"), b"prepared\n");
        put(&identity_dir.join("device.key"), &[0x62u8; 32]);
        put(&dir.join("desk.key"), &[0x62u8; 32]);
        put(&identity_dir.join("device.key.rotation"), b"replaced\n");
        std::fs::remove_file(identity_dir.join("device.key.bak")).unwrap();
        std::fs::remove_file(identity_dir.join("device.key.rotation")).unwrap();
    }

    #[test]
    fn r7_reader_detects_full_rotation_between_final_key_read_and_final_snapshot() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let key_path = identity_dir.join("device.key");
        std::fs::write(&key_path, [0x51u8; 32]).unwrap();
        std::fs::write(dir.path().join("desk.key"), [0x51u8; 32]).unwrap();
        let root = dir.path().to_path_buf();
        let seed = load_desk_seed_inner(
            &key_path,
            || {},
            || {},
            || {},
            || {
                r7_commit_rotation_by_rename(&root);
            },
        )
        .unwrap();
        let on_disk = std::fs::read(&key_path).unwrap();
        assert_eq!(
            seed.as_slice(),
            on_disk.as_slice(),
            "reader returned {:#x} but the disk holds {:#x}",
            seed[0],
            on_disk[0]
        );
    }

    #[test]
    fn r7_read_foreign_desk_key_returns_its_own_contents_during_prepared_rotation() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (_home, foreign, _g) = r5_foreign_setup();
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key.bak"), [0x11u8; 32]).unwrap();
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(id.join("device.key"), [0x44u8; 32]).unwrap();
        std::fs::write(foreign.path().join("desk.key"), [0x44u8; 32]).unwrap();
        assert_eq!(
            resolve_desk_seed(Some(&foreign.path().join("desk.key"))).unwrap(),
            [0x44u8; 32]
        );
    }

    #[test]
    fn r7_read_foreign_identity_key_ignores_sibling_desk_key() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (_home, foreign, _g) = r5_foreign_setup();
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key.bak"), [0x11u8; 32]).unwrap();
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(id.join("device.key"), [0x44u8; 32]).unwrap();
        std::fs::write(foreign.path().join("desk.key"), [0x55u8; 32]).unwrap();
        assert_eq!(
            resolve_desk_seed(Some(&id.join("device.key"))).unwrap(),
            [0x44u8; 32]
        );
    }

    #[cfg(unix)]
    #[test]
    fn r8_read_foreign_symlink_named_desk_key_pointing_at_process_key_skips_rotation() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (home, foreign, _g) = r5_foreign_setup();
        std::fs::write(home.path().join("desk.key"), [0x44u8; 32]).unwrap();
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key.bak"), [0x11u8; 32]).unwrap();
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        let link = foreign.path().join("desk.key");
        std::os::unix::fs::symlink(home.path().join("desk.key"), &link).unwrap();
        assert_eq!(resolve_desk_seed(Some(&link)).unwrap(), [0x44u8; 32]);
    }

    #[test]
    fn r8_read_foreign_relative_desk_key_returns_its_own_contents_during_prepared_rotation() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        struct Restore(PathBuf);
        impl Drop for Restore {
            fn drop(&mut self) {
                let _ = std::env::set_current_dir(&self.0);
            }
        }
        let (_home, foreign, _g) = r5_foreign_setup();
        let _restore = Restore(std::env::current_dir().unwrap());
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key.bak"), [0x11u8; 32]).unwrap();
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(id.join("device.key"), [0x44u8; 32]).unwrap();
        std::fs::write(foreign.path().join("desk.key"), [0x44u8; 32]).unwrap();
        std::env::set_current_dir(foreign.path()).unwrap();
        assert_eq!(
            resolve_desk_seed(Some(Path::new("desk.key"))).unwrap(),
            [0x44u8; 32]
        );
    }

    #[test]
    fn r8_read_without_resolvable_config_dir_skips_rotation_handling() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let foreign = tempfile::tempdir().unwrap();
        let previous_home = std::env::var_os("HOME");
        let guard = R5HomeGuard::unset_pending();
        std::env::remove_var("CERULION_HOME");
        std::env::remove_var("HOME");
        let unresolved = cerulion_pairing::identity::IdentityLayout::resolve().is_err();
        let id = foreign.path().join("identity");
        std::fs::create_dir_all(&id).unwrap();
        std::fs::write(id.join("device.key.bak"), [0x11u8; 32]).unwrap();
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        std::fs::write(id.join("device.key"), [0x44u8; 32]).unwrap();
        std::fs::write(foreign.path().join("desk.key"), [0x44u8; 32]).unwrap();
        let got = resolve_desk_seed(Some(&foreign.path().join("desk.key")));
        drop(guard);
        if let Some(v) = previous_home {
            std::env::set_var("HOME", v);
        }
        if !unresolved {
            eprintln!("config dir still resolvable without CERULION_HOME and HOME");
            return;
        }
        assert_eq!(got.unwrap(), [0x44u8; 32]);
    }

    #[test]
    fn r9_unresolvable_config_dir_is_never_the_process_machine_key() {
        let dir = tempfile::tempdir().unwrap();
        let layout = cerulion_pairing::identity::IdentityLayout::at(dir.path().to_path_buf());
        assert!(is_process_machine_key_in(
            &layout.legacy_desk_key_path(),
            Some(&layout)
        ));
        assert!(!is_process_machine_key_in(
            &layout.legacy_desk_key_path(),
            None
        ));
        assert!(!is_process_machine_key_in(&layout.device_key_path(), None));
    }

    #[test]
    fn verify_desk_seed_unchanged_detects_rotation_and_rollbackable_states() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x21u8; 32];
        let new_seed = [0x32u8; 32];
        let device_key = identity_dir.join("device.key");
        let desk_key = dir.path().join("desk.key");
        std::fs::write(&device_key, old_seed).unwrap();
        std::fs::write(&desk_key, old_seed).unwrap();

        // Unchanged machine key passes for both canonical and legacy paths.
        verify_desk_seed_unchanged(&desk_key, &old_seed).unwrap();
        verify_desk_seed_unchanged(&device_key, &old_seed).unwrap();

        // Rollback-able replaced rotation (no publishing marker) is refused.
        std::fs::write(identity_dir.join("device.key.bak"), old_seed).unwrap();
        std::fs::write(identity_dir.join("device.key.rotation"), b"replaced\n").unwrap();
        std::fs::write(&device_key, new_seed).unwrap();
        let err = verify_desk_seed_unchanged(&desk_key, &old_seed)
            .expect_err("rollback-able rotation must fail verification");
        assert!(
            err.to_string().contains("still in progress"),
            "unexpected error: {err}"
        );

        // Committed replaced rotation (publishing marker present, desk.key still
        // holds the old seed) resolves read-only to the new seed and fails.
        std::fs::write(
            identity_dir.join("device.key.rotation.publishing"),
            b"publishing\n",
        )
        .unwrap();
        let err = verify_desk_seed_unchanged(&desk_key, &old_seed)
            .expect_err("committed pending rotation must fail verification for old seed");
        assert!(
            err.to_string().contains("changed during pairing"),
            "unexpected error: {err}"
        );

        // Completed rotation (both files hold the new seed, markers removed) fails
        // for the old seed and passes for the new seed.
        std::fs::write(&desk_key, new_seed).unwrap();
        std::fs::remove_file(identity_dir.join("device.key.rotation.publishing")).unwrap();
        std::fs::remove_file(identity_dir.join("device.key.bak")).unwrap();
        std::fs::remove_file(identity_dir.join("device.key.rotation")).unwrap();
        let err = verify_desk_seed_unchanged(&desk_key, &old_seed)
            .expect_err("rotated key must fail verification for old seed");
        assert!(
            err.to_string().contains("changed during pairing"),
            "unexpected error: {err}"
        );
        verify_desk_seed_unchanged(&desk_key, &new_seed).unwrap();

        // Explicit foreign key file is also checked without touching machine layout.
        let foreign = tempfile::tempdir().unwrap();
        let foreign_key = foreign.path().join("custom.key");
        std::fs::write(&foreign_key, old_seed).unwrap();
        verify_desk_seed_unchanged(&foreign_key, &old_seed).unwrap();
        std::fs::write(&foreign_key, new_seed).unwrap();
        let err = verify_desk_seed_unchanged(&foreign_key, &old_seed)
            .expect_err("replaced foreign key must fail verification");
        assert!(
            err.to_string().contains("changed during pairing"),
            "unexpected error: {err}"
        );
        std::fs::remove_file(&foreign_key).unwrap();
        let err = verify_desk_seed_unchanged(&foreign_key, &new_seed)
            .expect_err("deleted key file must fail verification");
        assert!(
            err.to_string().contains("could not be verified"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn load_desk_seed_refuses_unbracketed_fallback_when_retries_exhaust() {
        let _cwd = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let _home = R5HomeGuard::unset_pending().set(dir.path());
        let identity_dir = dir.path().join("identity");
        std::fs::create_dir_all(&identity_dir).unwrap();
        let old_seed = [0x31u8; 32];
        let new_seed = [0x42u8; 32];
        let key_path = identity_dir.join("device.key");
        std::fs::write(&key_path, old_seed).unwrap();
        std::fs::write(dir.path().join("desk.key"), old_seed).unwrap();

        // A single attempt whose snapshot invalidates mid-read must return an
        // error rather than falling back to an unbracketed read of device.key.
        let err = load_desk_seed_with_attempts(
            &key_path,
            1,
            || {
                std::fs::write(&key_path, new_seed).unwrap();
            },
            || {},
            || {},
            || {},
        )
        .expect_err("exhausted snapshot retries must fail instead of returning an unverified read");
        assert!(
            err.to_string()
                .contains("changed repeatedly during rotation"),
            "unexpected error: {err}"
        );
    }
}
