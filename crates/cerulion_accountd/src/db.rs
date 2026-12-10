// SPDX-License-Identifier: AGPL-3.0-only
//! The account database — a stateless API over SQLite (`rusqlite`, bundled).
//!
//! The full resource model is created on open so every feature (robots,
//! grants/epochs, service accounts) builds on a stable schema; the endpoints exercise
//! the **active** tables: `users`, `devices`, `sessions`, `device_codes`,
//! `magic_links`, `oauth_flows`, `robots`, `service_accounts`,
//! `access_list_epochs`. The rest (`orgs`, `org_members`, `grants`) are created
//! but **dormant** -- no endpoint reads or writes them.
//!
//! One `Connection` behind a `Mutex` (SQLite calls are microseconds; the guard is
//! never held across an `.await`). Only SHA-256 token *hashes* are stored, never
//! plaintext secrets.

use std::sync::{Arc, Mutex, MutexGuard};

use rusqlite::{params, Connection, OptionalExtension};

use crate::device_code::{
    insert_with_collision_retry, AttemptOutcome, DeviceCodeSnapshot, DeviceCodeState, RetryGiveUp,
};
use crate::error::{AccountdError, Result};
use crate::session::{ServiceAccountSnapshot, SessionSnapshot};

const SCHEMA: &str = include_str!("schema.sql");

/// Issuance clock skew margin folded into revocation prune windows (5 minutes).
pub const EPOCH_PRUNE_SKEW_NS: u64 = 5 * 60 * crate::config::SEC_NS;

/// Default retention window for revoked accounts before pruning (24 hours + 5 minutes).
pub const DEFAULT_ACCOUNT_PRUNE_WINDOW_NS: u64 =
    cerulion_pairing::format::DEFAULT_SHARE_GRANT_TTL_NS + EPOCH_PRUNE_SKEW_NS;

/// Default retention window for revoked devices before pruning (7 days + 5 minutes).
pub const DEFAULT_DEVICE_PRUNE_WINDOW_NS: u64 =
    7 * 24 * 3600 * crate::config::SEC_NS + EPOCH_PRUNE_SKEW_NS;

/// Which session token-hash column a lookup keys on. An enum (not a `&str`) so
/// the SQL is a hardcoded literal per variant — the column name is never
/// string-interpolated into a query (defense against a future injection rot).
enum SessionHashColumn {
    Session,
    Refresh,
}

/// A device-code INSERT failure, split so a retryable `user_code` collision is
/// distinguished from every fatal error.
enum DeviceCodeInsertError {
    /// The `user_code` UNIQUE constraint was violated — retry with a fresh code.
    UserCodeCollision,
    /// Any other failure (incl. a `device_code_hash` primary-key collision) — fatal.
    Other(AccountdError),
}

/// Whether a rusqlite error is a UNIQUE-constraint violation specifically on
/// `device_codes.user_code` (the only collision the `device/start` allocator
/// retries — a `device_code_hash` PK collision, astronomically unlikely on a
/// 256-bit token, stays fatal).
fn is_user_code_collision(err: &rusqlite::Error) -> bool {
    matches!(
        err,
        rusqlite::Error::SqliteFailure(e, Some(msg))
            if e.code == rusqlite::ErrorCode::ConstraintViolation
                && msg.contains("device_codes.user_code")
    )
}

/// Whether a rusqlite error is a UNIQUE/constraint violation (matched on the error
/// KIND, not message text). Used to map a race-lost robot INSERT — a concurrent
/// registration of the SAME transport key from ANOTHER connection that slipped
/// between our SELECT pre-check and INSERT (the per-process `Mutex` only serializes
/// this process's connection) — to the same loud [`AccountdError::Conflict`] the
/// pre-checked cross-account path returns, instead of a bare 500.
fn is_constraint_violation(err: &rusqlite::Error) -> bool {
    matches!(
        err,
        rusqlite::Error::SqliteFailure(e, _)
            if e.code == rusqlite::ErrorCode::ConstraintViolation
    )
}

/// Idempotent, additive schema migrations run at open (AFTER `CREATE TABLE IF NOT
/// EXISTS`). SQLite's `CREATE TABLE IF NOT EXISTS` never ADDS a column to an already-
/// existing table, so a table created by an older build (one whose
/// `access_list_epochs` has fewer columns) does NOT gain a new column just by re-running the schema —
/// every migration here is a guarded `ALTER TABLE ... ADD COLUMN` that runs only when
/// the column is missing.
fn run_migrations(conn: &Connection) -> Result<()> {
    // `access_list_epochs.revoked_devices`. On a FRESH DB the CREATE TABLE
    // already added it (column_exists → true → no-op); on an older DB whose table
    // predates the column, this ALTER adds it so the INSERT/SELECTs naming it work.
    if !column_exists(conn, "access_list_epochs", "revoked_devices")? {
        conn.execute(
            "ALTER TABLE access_list_epochs ADD COLUMN revoked_devices BLOB NOT NULL DEFAULT x''",
            [],
        )?;
    }
    for (column, decl) in [
        ("min_robot_epoch", "INTEGER NOT NULL DEFAULT 0"),
        ("pruned_before_ns", "INTEGER NOT NULL DEFAULT 0"),
        ("device_pruned_before_ns", "INTEGER NOT NULL DEFAULT 0"),
    ] {
        if !column_exists(conn, "access_list_epochs", column)? {
            conn.execute(
                &format!("ALTER TABLE access_list_epochs ADD COLUMN {column} {decl}"),
                [],
            )?;
        }
    }
    conn.execute(
        "CREATE TABLE IF NOT EXISTS access_revocations ( \
            robot_id BLOB NOT NULL, \
            kind TEXT NOT NULL, \
            target BLOB NOT NULL, \
            revoked_at_ns INTEGER NOT NULL, \
            prune_after_ns INTEGER NOT NULL, \
            PRIMARY KEY (robot_id, kind, target) \
        )",
        [],
    )?;
    conn.execute(
        "CREATE INDEX IF NOT EXISTS idx_access_revocations_prune \
         ON access_revocations (robot_id, prune_after_ns)",
        [],
    )?;
    // The refresh-token reuse window's columns on `sessions`. A row an older build
    // wrote keeps them NULL / 0, so its previous refresh token is never replayable.
    for (column, decl) in [
        ("prev_refresh_token_hash", "TEXT"),
        ("prev_rotated_at_ns", "INTEGER"),
        ("reuse_salt", "BLOB"),
        ("reuse_spent", "INTEGER NOT NULL DEFAULT 0"),
    ] {
        if !column_exists(conn, "sessions", column)? {
            // `column` and `decl` are the fixed literals above, never input.
            conn.execute(
                &format!("ALTER TABLE sessions ADD COLUMN {column} {decl}"),
                [],
            )?;
        }
    }
    // Created here, not in SCHEMA: on an older DB the column exists only after the
    // ALTER above.
    conn.execute(
        "CREATE INDEX IF NOT EXISTS idx_sessions_prev_refresh ON sessions (prev_refresh_token_hash)",
        [],
    )?;
    // Additive columns for activating `service_accounts` on databases created
    // before service-account tokens existed.
    for (column, decl) in [
        ("name", "TEXT NOT NULL DEFAULT ''"),
        ("token_hash", "BLOB"),
        ("created_by_user_id", "TEXT NOT NULL DEFAULT ''"),
        ("expires_at_ns", "INTEGER"),
        ("revoked_at_ns", "INTEGER"),
    ] {
        if !column_exists(conn, "service_accounts", column)? {
            conn.execute(
                &format!("ALTER TABLE service_accounts ADD COLUMN {column} {decl}"),
                [],
            )?;
        }
    }
    conn.execute(
        "CREATE UNIQUE INDEX IF NOT EXISTS idx_service_accounts_token_hash ON service_accounts (token_hash)",
        [],
    )?;
    conn.execute(
        "CREATE INDEX IF NOT EXISTS idx_service_accounts_org ON service_accounts (org_id)",
        [],
    )?;
    Ok(())
}

/// Whether `table` has a column named `column` (via `PRAGMA table_info`).
fn column_exists(conn: &Connection, table: &str, column: &str) -> Result<bool> {
    // The table name is a fixed internal literal (never user input), so the format! is
    // safe (PRAGMA does not accept a bound parameter for the table name).
    let mut stmt = conn.prepare(&format!("PRAGMA table_info({table})"))?;
    let names = stmt
        .query_map([], |row| row.get::<_, String>(1))?
        .collect::<rusqlite::Result<Vec<String>>>()?;
    Ok(names.iter().any(|c| c == column))
}

/// Encode a slice of 32-byte ids as the flat `access_list_epochs` blob (32*N bytes,
/// count implicit from the length).
fn encode_ids(ids: &[[u8; 32]]) -> Vec<u8> {
    let mut out = Vec::with_capacity(ids.len() * 32);
    for id in ids {
        out.extend_from_slice(id);
    }
    out
}

/// Decode the flat `access_list_epochs` blob back into 32-byte ids. A length that is
/// not a multiple of 32 is a corrupt row — a LOUD [`AccountdError::Internal`], never
/// a silent truncation.
fn decode_ids(blob: &[u8]) -> Result<Vec<[u8; 32]>> {
    if !blob.len().is_multiple_of(32) {
        return Err(AccountdError::Internal(format!(
            "access-list-epoch id blob length {} is not a multiple of 32 (corrupt row)",
            blob.len()
        )));
    }
    // `as_chunks` yields `&[u8; 32]` directly, so the staging buffer the slice-typed
    // chunks forced is gone; the length guard above already refused a partial tail.
    Ok(blob.as_chunks::<32>().0.to_vec())
}

/// The single conflict message both the SELECT pre-check and the INSERT
/// constraint-violation branch of [`Db::register_robot`] return, so a robot
/// transport key owned by another account surfaces the SAME loud 409 whether the
/// pre-check catches it or a concurrent registration wins the race.
const ROBOT_KEY_CONFLICT_MSG: &str =
    "robot transport key is already registered to a different account \
     (one transport key maps to exactly one robot owner)";

/// A user row.
#[derive(Clone, Debug)]
pub struct UserRow {
    /// Opaque user id (primary key).
    pub user_id: String,
    /// Identity provider (`google` | `github` | `email` | `supabase`).
    pub provider: String,
    /// Provider-scoped subject (the external identity's stable id).
    pub subject: String,
    /// Email, if the provider supplied one.
    pub email: Option<String>,
    /// The stable 32-byte `AccountId` (distinct from any signing key).
    pub account_id: [u8; 32],
    /// Principal kind discriminant (1 = Human, 2 = Machine).
    pub principal_kind: u8,
}

/// A device row.
#[derive(Clone, Debug)]
pub struct DeviceRow {
    /// Opaque device id.
    pub device_id: String,
    /// The device (transport) public key = iroh EndpointId.
    pub public_key: [u8; 32],
    /// The owning account.
    pub account_id: [u8; 32],
    /// Principal kind discriminant.
    pub principal_kind: u8,
    /// Registration time (Unix ns).
    pub created_at_ns: u64,
    /// Whether the device was revoked.
    pub revoked: bool,
}

/// A robot row (login-gated ownership at install).
#[derive(Clone, Debug)]
pub struct RobotRow {
    /// The stable 32-byte `RobotId` minted at registration.
    pub robot_id: [u8; 32],
    /// The robot's human name (its stamped hostname — the robot identity).
    pub hostname: String,
    /// The account that owns the robot (the installer's account).
    pub owner_account_id: [u8; 32],
    /// The owning org, if any (bound verbatim — org membership is NOT
    /// validated here).
    pub org_id: Option<String>,
    /// The robot's transport public key (its iroh EndpointId); one key = one robot.
    pub robot_transport_key: [u8; 32],
    /// Registration time (Unix ns).
    pub created_at_ns: u64,
}

/// What [`Db::issue_robot_pop_challenge`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RobotChallengeIssue {
    /// Stored and counted.
    Issued,
    /// The request time is not later than the robot's latest accepted one,
    /// which this names; nothing changed.
    Replayed {
        /// The robot's latest accepted request time, Unix nanoseconds.
        last_request_ns: u64,
    },
    /// The robot's window is spent; nothing changed.
    Limited,
}

/// A stored access-list revocation epoch. The account service owns the
/// per-robot epoch; the robot syncs the latest one + applies it via
/// `TrustStore::apply_epoch`. Ids are decoded from the flat 32*N-byte blobs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EpochRow {
    /// The monotonic epoch number.
    pub epoch: u64,
    /// Monotonic prune floor counter (incremented by 1 on each prune event).
    pub min_robot_epoch: u32,
    /// Account-revocation prune watermark (Unix ns).
    pub pruned_before_ns: u64,
    /// Device-revocation prune watermark (Unix ns).
    pub device_pruned_before_ns: u64,
    /// The revoked account ids (32 bytes each).
    pub revoked_accounts: Vec<[u8; 32]>,
    /// The revoked device (transport) keys (32 bytes each).
    pub revoked_devices: Vec<[u8; 32]>,
    /// Issuance time (Unix ns).
    pub issued_at_ns: u64,
}

struct PruneStats {
    pruned_count: usize,
    min_robot_epoch: u32,
    pruned_before_ns: u64,
    device_pruned_before_ns: u64,
}

/// A persisted share-grant authorization row (`grants` table).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GrantRow {
    /// Opaque grant id.
    pub grant_id: String,
    /// The authorized subject account.
    pub subject_account: [u8; 32],
    /// The target robot id.
    pub robot_id: [u8; 32],
    /// Role discriminant (`cerulion_pairing::format::Role`).
    pub role: u16,
    /// Capability bitmask (`cerulion_pairing::format::Scope::caps`).
    pub caps: u64,
    /// Principal kind discriminant (1 = Human, 2 = Machine).
    pub principal_kind: u8,
    /// Delegation depth (0 = direct CA grant).
    pub delegation_depth: u8,
    /// Grant validity start (Unix ns).
    pub not_before_ns: u64,
    /// Grant validity end (Unix ns).
    pub not_after_ns: u64,
    /// Issuance time (Unix ns).
    pub issued_at_ns: u64,
    /// Issuing account id.
    pub issuer: [u8; 32],
    /// Whether this share authorization has been revoked.
    pub revoked: bool,
}

/// One target of a robot access-list revocation: a whole account OR one
/// device (transport) key. Both are 32-byte ids.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RevocationTarget {
    /// Revoke a whole account's access to the robot.
    Account([u8; 32]),
    /// Revoke ONE device key from the robot (the account's other devices keep access).
    Device([u8; 32]),
}

/// The latest rotation of a session, found by the refresh token it replaced.
#[derive(Clone, Debug)]
pub struct PreviousRotation {
    /// The session row id.
    pub id: String,
    /// The owning user id.
    pub user_id: String,
    /// The session-token hash the rotation stored.
    pub session_token_hash: String,
    /// The refresh-token hash the rotation stored.
    pub refresh_token_hash: String,
    /// The session-token expiry the rotation stored (Unix ns).
    pub session_expires_at_ns: u64,
    /// When the rotation committed (Unix ns).
    pub rotated_at_ns: u64,
    /// The salt the rotation derived its pair with
    /// ([`crate::session::derive_rotated_pair`]).
    pub reuse_salt: [u8; 32],
}

/// A session identity + its validity snapshot.
#[derive(Clone, Debug)]
pub struct SessionLookup {
    /// The session row id.
    pub id: String,
    /// The owning user id.
    pub user_id: String,
    /// The validity snapshot (for the pure session/refresh decisions).
    pub snapshot: SessionSnapshot,
}

/// A service-account row representing a non-interactive machine principal.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ServiceAccountRow {
    /// Opaque service-account id (primary key).
    pub service_account_id: String,
    /// Owning organization or scope identifier.
    pub org_id: String,
    /// Stable 32-byte `AccountId` bound to this service account.
    pub account_id: [u8; 32],
    /// Human-readable label for the service account.
    pub name: String,
    /// Raw 32-byte SHA-256 digest of the bearer token, if provisioned.
    pub token_hash: Option<[u8; 32]>,
    /// The human `user_id` that created this service account.
    pub created_by_user_id: String,
    /// Optional expiry timestamp (Unix ns).
    pub expires_at_ns: Option<u64>,
    /// Optional revocation timestamp (Unix ns).
    pub revoked_at_ns: Option<u64>,
    /// Creation timestamp (Unix ns).
    pub created_at_ns: u64,
}

impl ServiceAccountRow {
    /// Validity snapshot for pure authentication checks.
    pub fn snapshot(&self) -> ServiceAccountSnapshot {
        ServiceAccountSnapshot {
            revoked_at_ns: self.revoked_at_ns,
            expires_at_ns: self.expires_at_ns,
        }
    }
}

/// The account database handle (cheap to clone — shares one connection).
#[derive(Clone)]
pub struct Db {
    conn: Arc<Mutex<Connection>>,
}

impl std::fmt::Debug for Db {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Db(sqlite)")
    }
}

impl Db {
    /// Open (or create) a file-backed database and apply the schema.
    pub fn open(path: impl AsRef<std::path::Path>) -> Result<Self> {
        let conn = Connection::open(path)?;
        Self::init(conn)
    }

    /// Open a private in-memory database (hermetic tests).
    pub fn open_in_memory() -> Result<Self> {
        Self::init(Connection::open_in_memory()?)
    }

    fn init(conn: Connection) -> Result<Self> {
        conn.execute_batch("PRAGMA journal_mode = WAL; PRAGMA foreign_keys = ON;")?;
        conn.execute_batch(SCHEMA)?;
        run_migrations(&conn)?;
        Ok(Db {
            conn: Arc::new(Mutex::new(conn)),
        })
    }

    fn lock(&self) -> Result<MutexGuard<'_, Connection>> {
        self.conn
            .lock()
            .map_err(|_| AccountdError::Internal("db mutex poisoned".into()))
    }

    // -- users ---------------------------------------------------------------

    /// Find a user by (provider, subject), or create one with a fresh
    /// `AccountId`. The email is refreshed on an existing user.
    pub fn upsert_user_by_identity(
        &self,
        provider: &str,
        subject: &str,
        email: Option<&str>,
        principal_kind: u8,
        now_ns: u64,
    ) -> Result<UserRow> {
        let conn = self.lock()?;
        let existing: Option<UserRow> = conn
            .query_row(
                "SELECT user_id, provider, subject, email, account_id, principal_kind \
                 FROM users WHERE provider = ?1 AND subject = ?2",
                params![provider, subject],
                Self::map_user,
            )
            .optional()?;
        if let Some(mut row) = existing {
            if email.is_some() && email != row.email.as_deref() {
                conn.execute(
                    "UPDATE users SET email = ?1 WHERE user_id = ?2",
                    params![email, row.user_id],
                )?;
                row.email = email.map(str::to_string);
            }
            return Ok(row);
        }
        let user_id = crate::rng::opaque_token()?;
        let account_id = crate::rng::id_32()?;
        conn.execute(
            "INSERT INTO users (user_id, provider, subject, email, account_id, principal_kind, created_at_ns) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7)",
            params![
                user_id,
                provider,
                subject,
                email,
                &account_id[..],
                principal_kind as i64,
                now_ns as i64
            ],
        )?;
        Ok(UserRow {
            user_id,
            provider: provider.to_string(),
            subject: subject.to_string(),
            email: email.map(str::to_string),
            account_id,
            principal_kind,
        })
    }

    /// Find an external identity without creating it.
    pub fn user_by_identity(&self, provider: &str, subject: &str) -> Result<Option<UserRow>> {
        let conn = self.lock()?;
        Ok(conn
            .query_row(
                "SELECT user_id, provider, subject, email, account_id, principal_kind \
                 FROM users WHERE provider = ?1 AND subject = ?2",
                params![provider, subject],
                Self::map_user,
            )
            .optional()?)
    }

    /// Upsert an identity and authorize its pending device code atomically.
    ///
    /// An invalid, expired, or already-consumed code returns `None` and rolls
    /// back the identity write, so a rejected device exchange cannot create an
    /// account as a side effect.
    pub fn upsert_user_for_device_code(
        &self,
        provider: &str,
        subject: &str,
        email: Option<&str>,
        principal_kind: u8,
        user_code: &str,
        now_ns: u64,
    ) -> Result<Option<UserRow>> {
        let mut conn = self.lock()?;
        let tx = conn.transaction()?;
        let code_exists: Option<i64> = tx
            .query_row(
                "SELECT 1 FROM device_codes \
                 WHERE user_code = ?1 AND state = 'pending' AND expires_at_ns > ?2",
                params![user_code, now_ns as i64],
                |row| row.get(0),
            )
            .optional()?;
        if code_exists.is_none() {
            return Ok(None);
        }

        let existing: Option<UserRow> = tx
            .query_row(
                "SELECT user_id, provider, subject, email, account_id, principal_kind \
                 FROM users WHERE provider = ?1 AND subject = ?2",
                params![provider, subject],
                Self::map_user,
            )
            .optional()?;
        let user = if let Some(mut row) = existing {
            if email.is_some() && email != row.email.as_deref() {
                tx.execute(
                    "UPDATE users SET email = ?1 WHERE user_id = ?2",
                    params![email, row.user_id],
                )?;
                row.email = email.map(str::to_string);
            }
            row
        } else {
            let user_id = crate::rng::opaque_token()?;
            let account_id = crate::rng::id_32()?;
            tx.execute(
                "INSERT INTO users (user_id, provider, subject, email, account_id, principal_kind, created_at_ns) \
                 VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7)",
                params![
                    user_id,
                    provider,
                    subject,
                    email,
                    &account_id[..],
                    principal_kind as i64,
                    now_ns as i64
                ],
            )?;
            UserRow {
                user_id,
                provider: provider.to_string(),
                subject: subject.to_string(),
                email: email.map(str::to_string),
                account_id,
                principal_kind,
            }
        };
        let authorized = tx.execute(
            "UPDATE device_codes SET state = 'authorized', user_id = ?1 \
             WHERE user_code = ?2 AND state = 'pending' AND expires_at_ns > ?3",
            params![user.user_id, user_code, now_ns as i64],
        )?;
        if authorized != 1 {
            return Ok(None);
        }
        tx.commit()?;
        Ok(Some(user))
    }

    /// Fetch a user by id.
    pub fn get_user(&self, user_id: &str) -> Result<Option<UserRow>> {
        let conn = self.lock()?;
        Ok(conn
            .query_row(
                "SELECT user_id, provider, subject, email, account_id, principal_kind \
                 FROM users WHERE user_id = ?1",
                params![user_id],
                Self::map_user,
            )
            .optional()?)
    }

    fn map_user(row: &rusqlite::Row<'_>) -> rusqlite::Result<UserRow> {
        Ok(UserRow {
            user_id: row.get(0)?,
            provider: row.get(1)?,
            subject: row.get(2)?,
            email: row.get(3)?,
            account_id: row
                .get::<_, Vec<u8>>(4)?
                .try_into()
                .map_err(|_| rusqlite::Error::InvalidQuery)?,
            principal_kind: row.get::<_, i64>(5)? as u8,
        })
    }

    // -- devices -------------------------------------------------------------

    /// Register a device key for an account.
    ///
    /// A device key maps to EXACTLY ONE account (the invariant: accounts
    /// authorize, device keys authenticate). Re-registration is idempotent ONLY
    /// for the SAME account (returns the existing row unchanged, e.g. at
    /// login/refresh); a key already owned by a DIFFERENT account is refused with
    /// a LOUD [`AccountdError::Conflict`] — never a silent foreign-row return that
    /// would let the caller cert a key it does not own.
    pub fn register_device(
        &self,
        account_id: &[u8; 32],
        public_key: &[u8; 32],
        principal_kind: u8,
        now_ns: u64,
    ) -> Result<DeviceRow> {
        let conn = self.lock()?;
        let existing: Option<DeviceRow> = conn
            .query_row(
                "SELECT device_id, public_key, account_id, principal_kind, created_at_ns, revoked \
                 FROM devices WHERE public_key = ?1",
                params![&public_key[..]],
                Self::map_device,
            )
            .optional()?;
        if let Some(row) = existing {
            if row.account_id != *account_id {
                return Err(AccountdError::Conflict(
                    "device key is already registered to a different account \
                     (one device key maps to exactly one account)"
                        .to_string(),
                ));
            }
            // Same-account re-registration: idempotent — return the stored row.
            return Ok(row);
        }
        let device_id = crate::rng::opaque_token()?;
        conn.execute(
            "INSERT INTO devices (device_id, public_key, account_id, principal_kind, created_at_ns, revoked) \
             VALUES (?1, ?2, ?3, ?4, ?5, 0)",
            params![
                device_id,
                &public_key[..],
                &account_id[..],
                principal_kind as i64,
                now_ns as i64
            ],
        )?;
        Ok(DeviceRow {
            device_id,
            public_key: *public_key,
            account_id: *account_id,
            principal_kind,
            created_at_ns: now_ns,
            revoked: false,
        })
    }

    /// List the devices registered to an account.
    pub fn list_devices(&self, account_id: &[u8; 32]) -> Result<Vec<DeviceRow>> {
        let conn = self.lock()?;
        let mut stmt = conn.prepare(
            "SELECT device_id, public_key, account_id, principal_kind, created_at_ns, revoked \
             FROM devices WHERE account_id = ?1 ORDER BY created_at_ns ASC",
        )?;
        let rows = stmt
            .query_map(params![&account_id[..]], Self::map_device)?
            .collect::<rusqlite::Result<Vec<_>>>()?;
        Ok(rows)
    }

    fn map_device(row: &rusqlite::Row<'_>) -> rusqlite::Result<DeviceRow> {
        Ok(DeviceRow {
            device_id: row.get(0)?,
            public_key: row
                .get::<_, Vec<u8>>(1)?
                .try_into()
                .map_err(|_| rusqlite::Error::InvalidQuery)?,
            account_id: row
                .get::<_, Vec<u8>>(2)?
                .try_into()
                .map_err(|_| rusqlite::Error::InvalidQuery)?,
            principal_kind: row.get::<_, i64>(3)? as u8,
            created_at_ns: row.get::<_, i64>(4)? as u64,
            revoked: row.get::<_, i64>(5)? != 0,
        })
    }

    // -- robots ------------------------------------------------------------------

    /// Register a robot owned by `owner_account`, keyed on its transport key.
    ///
    /// Ownership is login-gated at install, by design: the installer's account owns
    /// the robot. A robot's transport key (its iroh EndpointId) maps to EXACTLY ONE
    /// robot, so re-registration is idempotent ONLY for the SAME owner (returns the
    /// stored row unchanged — a re-run / retried install); a transport key already
    /// owned by a DIFFERENT account is refused with a LOUD
    /// [`AccountdError::Conflict`] — never a silent foreign-row return that would let
    /// one account mint an owner grant for a robot it does not own. Mirrors
    /// [`Db::register_device`]'s one-key-one-owner discipline.
    ///
    /// `org_id` is stored verbatim (org membership is not validated
    /// here); a `None` org is a personally-owned robot.
    pub fn register_robot(
        &self,
        owner_account: &[u8; 32],
        hostname: &str,
        robot_transport_key: &[u8; 32],
        org_id: Option<&str>,
        now_ns: u64,
    ) -> Result<RobotRow> {
        let conn = self.lock()?;
        let existing: Option<RobotRow> = conn
            .query_row(
                "SELECT robot_id, hostname, owner_account_id, org_id, robot_transport_key, created_at_ns \
                 FROM robots WHERE robot_transport_key = ?1",
                params![&robot_transport_key[..]],
                Self::map_robot,
            )
            .optional()?;
        if let Some(row) = existing {
            if row.owner_account_id != *owner_account {
                return Err(AccountdError::Conflict(ROBOT_KEY_CONFLICT_MSG.to_string()));
            }
            // Same-owner re-registration: idempotent — return the stored row.
            return Ok(row);
        }
        // Not found by the pre-check — INSERT. A concurrent registration from ANOTHER
        // connection could have inserted the same transport key between our SELECT
        // and this INSERT (the `Mutex` only serializes THIS process's connection);
        // the `idx_robots_transport_key` UNIQUE index catches it and the constraint
        // violation is mapped to the SAME loud 409 the cross-account pre-check
        // returns, never a bare 500.
        Self::insert_robot_row(
            &conn,
            owner_account,
            hostname,
            robot_transport_key,
            org_id,
            now_ns,
        )
    }

    /// The single robots INSERT, classifying a UNIQUE-constraint violation
    /// (mapped to [`AccountdError::Conflict`], the same loud 409 the pre-check
    /// returns) distinctly from any other DB error (fatal). Split out so the
    /// race-lost mapping is testable directly (bypassing the SELECT pre-check).
    fn insert_robot_row(
        conn: &Connection,
        owner_account: &[u8; 32],
        hostname: &str,
        robot_transport_key: &[u8; 32],
        org_id: Option<&str>,
        now_ns: u64,
    ) -> Result<RobotRow> {
        let robot_id = crate::rng::id_32()?;
        match conn.execute(
            "INSERT INTO robots (robot_id, hostname, owner_account_id, org_id, robot_transport_key, created_at_ns) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6)",
            params![
                &robot_id[..],
                hostname,
                &owner_account[..],
                org_id,
                &robot_transport_key[..],
                now_ns as i64
            ],
        ) {
            Ok(_) => Ok(RobotRow {
                robot_id,
                hostname: hostname.to_string(),
                owner_account_id: *owner_account,
                org_id: org_id.map(str::to_string),
                robot_transport_key: *robot_transport_key,
                created_at_ns: now_ns,
            }),
            Err(e) if is_constraint_violation(&e) => {
                Err(AccountdError::Conflict(ROBOT_KEY_CONFLICT_MSG.to_string()))
            }
            Err(e) => Err(AccountdError::Db(e)),
        }
    }

    /// Fetch a robot by its 32-byte id.
    pub fn get_robot(&self, robot_id: &[u8; 32]) -> Result<Option<RobotRow>> {
        let conn = self.lock()?;
        Ok(conn
            .query_row(
                "SELECT robot_id, hostname, owner_account_id, org_id, robot_transport_key, created_at_ns \
                 FROM robots WHERE robot_id = ?1",
                params![&robot_id[..]],
                Self::map_robot,
            )
            .optional()?)
    }

    /// Every robot OWNED by `account_id` (the device self-revoke fan-out
    /// enumerates the account's robots to add the device to each one's revocation
    /// epoch). Uses the `idx_robots_owner` index.
    pub fn list_robots_by_owner(&self, account_id: &[u8; 32]) -> Result<Vec<RobotRow>> {
        let conn = self.lock()?;
        let mut stmt = conn.prepare(
            "SELECT robot_id, hostname, owner_account_id, org_id, robot_transport_key, created_at_ns \
             FROM robots WHERE owner_account_id = ?1 ORDER BY created_at_ns ASC",
        )?;
        let rows = stmt
            .query_map(params![&account_id[..]], Self::map_robot)?
            .collect::<rusqlite::Result<Vec<_>>>()?;
        Ok(rows)
    }

    fn map_robot(row: &rusqlite::Row<'_>) -> rusqlite::Result<RobotRow> {
        Ok(RobotRow {
            robot_id: row
                .get::<_, Vec<u8>>(0)?
                .try_into()
                .map_err(|_| rusqlite::Error::InvalidQuery)?,
            hostname: row.get(1)?,
            owner_account_id: row
                .get::<_, Vec<u8>>(2)?
                .try_into()
                .map_err(|_| rusqlite::Error::InvalidQuery)?,
            org_id: row.get(3)?,
            robot_transport_key: row
                .get::<_, Vec<u8>>(4)?
                .try_into()
                .map_err(|_| rusqlite::Error::InvalidQuery)?,
            created_at_ns: row.get::<_, i64>(5)? as u64,
        })
    }

    // -- devices (self-revoke) -----------------------------------------------

    /// Revoke a device the CALLER owns (a lost/decommissioned desk). Flips
    /// `devices.revoked = 1` guarded on BOTH the device id AND the owning account, so
    /// one account can never revoke another's device. Returns the updated row, or
    /// `None` if no such device belongs to the account (a caller cannot even learn
    /// that another account's device exists). Idempotent — re-revoking is a no-op
    /// that still returns the (already-revoked) row.
    pub fn revoke_device(
        &self,
        account_id: &[u8; 32],
        device_id: &str,
    ) -> Result<Option<DeviceRow>> {
        let conn = self.lock()?;
        // The UPDATE is account-scoped: it flips `revoked` only when the row belongs to
        // the caller (0 rows changed for a foreign / absent device). The SELECT below —
        // also account-scoped — is the source of truth for the return: an owned device
        // (even one already revoked) returns its row; a foreign/absent one returns None.
        conn.execute(
            "UPDATE devices SET revoked = 1 WHERE device_id = ?1 AND account_id = ?2",
            params![device_id, &account_id[..]],
        )?;
        let row = conn
            .query_row(
                "SELECT device_id, public_key, account_id, principal_kind, created_at_ns, revoked \
                 FROM devices WHERE device_id = ?1 AND account_id = ?2",
                params![device_id, &account_id[..]],
                Self::map_device,
            )
            .optional()?;
        Ok(row)
    }

    // -- share grant authorizations ------------------------------------------

    /// Persist a share-grant authorization for `subject_account` on `robot_id`.
    #[allow(clippy::too_many_arguments)]
    pub fn insert_grant(
        &self,
        subject_account: &[u8; 32],
        robot_id: &[u8; 32],
        role: u16,
        caps: u64,
        principal_kind: u8,
        delegation_depth: u8,
        not_before_ns: u64,
        not_after_ns: u64,
        issued_at_ns: u64,
        issuer: &[u8; 32],
    ) -> Result<String> {
        let grant_id = crate::rng::opaque_token()?;
        let conn = self.lock()?;
        conn.execute(
            "INSERT INTO grants \
             (grant_id, subject_account, robot_id, role, caps, principal_kind, \
              delegation_depth, not_before_ns, not_after_ns, issued_at_ns, issuer, revoked) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, 0)",
            params![
                grant_id,
                &subject_account[..],
                &robot_id[..],
                role as i64,
                caps as i64,
                principal_kind as i64,
                delegation_depth as i64,
                not_before_ns as i64,
                not_after_ns as i64,
                issued_at_ns as i64,
                &issuer[..],
            ],
        )?;
        Ok(grant_id)
    }

    /// Return the latest non-revoked share-grant authorization for
    /// `(robot_id, subject_account)`, if any.
    pub fn active_grant_for(
        &self,
        robot_id: &[u8; 32],
        subject_account: &[u8; 32],
    ) -> Result<Option<GrantRow>> {
        let conn = self.lock()?;
        Ok(conn
            .query_row(
                "SELECT grant_id, subject_account, robot_id, role, caps, principal_kind, \
                        delegation_depth, not_before_ns, not_after_ns, issued_at_ns, issuer, revoked \
                 FROM grants \
                 WHERE robot_id = ?1 AND subject_account = ?2 AND revoked = 0 \
                 ORDER BY issued_at_ns DESC LIMIT 1",
                params![&robot_id[..], &subject_account[..]],
                |row| {
                    Ok(GrantRow {
                        grant_id: row.get(0)?,
                        subject_account: row
                            .get::<_, Vec<u8>>(1)?
                            .try_into()
                            .map_err(|_| rusqlite::Error::InvalidQuery)?,
                        robot_id: row
                            .get::<_, Vec<u8>>(2)?
                            .try_into()
                            .map_err(|_| rusqlite::Error::InvalidQuery)?,
                        role: row.get::<_, i64>(3)? as u16,
                        caps: row.get::<_, i64>(4)? as u64,
                        principal_kind: row.get::<_, i64>(5)? as u8,
                        delegation_depth: row.get::<_, i64>(6)? as u8,
                        not_before_ns: row.get::<_, i64>(7)? as u64,
                        not_after_ns: row.get::<_, i64>(8)? as u64,
                        issued_at_ns: row.get::<_, i64>(9)? as u64,
                        issuer: row
                            .get::<_, Vec<u8>>(10)?
                            .try_into()
                            .map_err(|_| rusqlite::Error::InvalidQuery)?,
                        revoked: row.get::<_, i64>(11)? != 0,
                    })
                },
            )
            .optional()?)
    }

    // -- access-list revocation epochs ---------------------------------------

    /// The LATEST (highest-numbered) revocation epoch for a robot, or `None` if the
    /// robot has never had one (a fresh robot with no revocations).
    pub fn latest_epoch(&self, robot_id: &[u8; 32]) -> Result<Option<EpochRow>> {
        let conn = self.lock()?;
        Self::latest_epoch_in(&conn, robot_id)
    }

    /// Insert a NEW revocation epoch for a robot. `epoch` MUST be strictly greater
    /// than any existing epoch for the robot (the caller derives it from
    /// [`Db::latest_epoch`]); a collision on `(robot_id, epoch)` is a
    /// [`AccountdError::Conflict`].
    pub fn insert_epoch(
        &self,
        robot_id: &[u8; 32],
        epoch: u64,
        revoked_accounts: &[[u8; 32]],
        revoked_devices: &[[u8; 32]],
        issued_at_ns: u64,
    ) -> Result<()> {
        let conn = self.lock()?;
        conn.execute(
            "INSERT INTO access_list_epochs \
             (robot_id, epoch, min_robot_epoch, pruned_before_ns, device_pruned_before_ns, \
              revoked_accounts, revoked_devices, issued_at_ns) \
             VALUES (?1, ?2, 0, 0, 0, ?3, ?4, ?5)",
            params![
                &robot_id[..],
                epoch as i64,
                encode_ids(revoked_accounts),
                encode_ids(revoked_devices),
                issued_at_ns as i64,
            ],
        )
        .map(|_| ())
        .map_err(|e| {
            if is_constraint_violation(&e) {
                AccountdError::Conflict(format!(
                    "epoch {epoch} already exists for this robot (a concurrent revoke won the \
                     race); re-read the latest epoch and retry"
                ))
            } else {
                AccountdError::Db(e)
            }
        })
    }

    /// Prune expired revocation entries (`prune_after_ns <= now_ns`) for `robot_id`
    /// under the DB mutex. When at least one entry is pruned, increments
    /// `min_robot_epoch` by 1 (checked against `i32::MAX`), advances
    /// `pruned_before_ns` for pruned account entries and `device_pruned_before_ns`
    /// for pruned device entries, mints the next monotonic epoch, and returns it.
    /// Returns `Ok(None)` when no entries are eligible for pruning.
    pub fn prune_epoch(&self, robot_id: &[u8; 32], now_ns: u64) -> Result<Option<EpochRow>> {
        let conn = self.lock()?;
        let tx = conn.unchecked_transaction()?;
        let Some(latest) = Self::latest_epoch_in(&tx, robot_id)? else {
            return Ok(None);
        };
        Self::backfill_revocations_in(&tx, robot_id, &latest)?;
        let mut accounts = latest.revoked_accounts;
        let mut devices = latest.revoked_devices;
        let stats = Self::apply_prune_in(
            &tx,
            robot_id,
            now_ns,
            &mut accounts,
            &mut devices,
            latest.min_robot_epoch,
            latest.pruned_before_ns,
            latest.device_pruned_before_ns,
        )?;
        if stats.pruned_count == 0 {
            return Ok(None);
        }
        let next = latest
            .epoch
            .checked_add(1)
            .ok_or_else(|| AccountdError::Internal("epoch number overflow".into()))?;
        tx.execute(
            "INSERT INTO access_list_epochs \
             (robot_id, epoch, min_robot_epoch, pruned_before_ns, device_pruned_before_ns, \
              revoked_accounts, revoked_devices, issued_at_ns) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8)",
            params![
                &robot_id[..],
                next as i64,
                stats.min_robot_epoch as i64,
                stats.pruned_before_ns as i64,
                stats.device_pruned_before_ns as i64,
                encode_ids(&accounts),
                encode_ids(&devices),
                now_ns as i64,
            ],
        )?;
        tx.commit()?;
        Ok(Some(EpochRow {
            epoch: next,
            min_robot_epoch: stats.min_robot_epoch,
            pruned_before_ns: stats.pruned_before_ns,
            device_pruned_before_ns: stats.device_pruned_before_ns,
            revoked_accounts: accounts,
            revoked_devices: devices,
            issued_at_ns: now_ns,
        }))
    }

    /// Atomically prune any expired revocations (`prune_after_ns <= now_ns`), add
    /// `target` to a robot's revocation set, and mint the next epoch under ONE
    /// connection lock and transaction. Returns the new [`EpochRow`], or `None` if
    /// `target` was already actively revoked and nothing was pruned (idempotent).
    pub fn add_revocation(
        &self,
        robot_id: &[u8; 32],
        target: RevocationTarget,
        now_ns: u64,
    ) -> Result<Option<EpochRow>> {
        let conn = self.lock()?;
        let tx = conn.unchecked_transaction()?;

        let latest = Self::latest_epoch_in(&tx, robot_id)?;
        if let Some(ref e) = latest {
            Self::backfill_revocations_in(&tx, robot_id, e)?;
        }
        let cur_epoch = latest.as_ref().map(|e| e.epoch).unwrap_or(0);
        let cur_min_robot_epoch = latest.as_ref().map(|e| e.min_robot_epoch).unwrap_or(0);
        let cur_pruned_before_ns = latest.as_ref().map(|e| e.pruned_before_ns).unwrap_or(0);
        let cur_device_pruned_before_ns = latest
            .as_ref()
            .map(|e| e.device_pruned_before_ns)
            .unwrap_or(0);
        let mut accounts = latest
            .as_ref()
            .map(|e| e.revoked_accounts.clone())
            .unwrap_or_default();
        let mut devices = latest
            .as_ref()
            .map(|e| e.revoked_devices.clone())
            .unwrap_or_default();

        let stats = Self::apply_prune_in(
            &tx,
            robot_id,
            now_ns,
            &mut accounts,
            &mut devices,
            cur_min_robot_epoch,
            cur_pruned_before_ns,
            cur_device_pruned_before_ns,
        )?;

        let already_present = match target {
            RevocationTarget::Account(a) => {
                // Mark any persisted share-grant authorizations revoked so the
                // account cannot mint a fresh grant after its epoch entry ages out.
                tx.execute(
                    "UPDATE grants SET revoked = 1 WHERE robot_id = ?1 AND subject_account = ?2",
                    params![&robot_id[..], &a[..]],
                )?;
                if accounts.contains(&a) {
                    true
                } else {
                    accounts.push(a);
                    let prune_after = now_ns.saturating_add(DEFAULT_ACCOUNT_PRUNE_WINDOW_NS);
                    tx.execute(
                        "INSERT OR REPLACE INTO access_revocations \
                         (robot_id, kind, target, revoked_at_ns, prune_after_ns) \
                         VALUES (?1, 'account', ?2, ?3, ?4)",
                        params![&robot_id[..], &a[..], now_ns as i64, prune_after as i64],
                    )?;
                    false
                }
            }
            RevocationTarget::Device(d) => {
                if devices.contains(&d) {
                    true
                } else {
                    devices.push(d);
                    let prune_after = now_ns.saturating_add(DEFAULT_DEVICE_PRUNE_WINDOW_NS);
                    tx.execute(
                        "INSERT OR REPLACE INTO access_revocations \
                         (robot_id, kind, target, revoked_at_ns, prune_after_ns) \
                         VALUES (?1, 'device', ?2, ?3, ?4)",
                        params![&robot_id[..], &d[..], now_ns as i64, prune_after as i64],
                    )?;
                    false
                }
            }
        };
        if already_present && stats.pruned_count == 0 {
            tx.commit()?;
            return Ok(None);
        }

        let next = cur_epoch
            .checked_add(1)
            .ok_or_else(|| AccountdError::Internal("epoch number overflow".into()))?;
        tx.execute(
            "INSERT INTO access_list_epochs \
             (robot_id, epoch, min_robot_epoch, pruned_before_ns, device_pruned_before_ns, \
              revoked_accounts, revoked_devices, issued_at_ns) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8)",
            params![
                &robot_id[..],
                next as i64,
                stats.min_robot_epoch as i64,
                stats.pruned_before_ns as i64,
                stats.device_pruned_before_ns as i64,
                encode_ids(&accounts),
                encode_ids(&devices),
                now_ns as i64,
            ],
        )?;
        tx.commit()?;
        Ok(Some(EpochRow {
            epoch: next,
            min_robot_epoch: stats.min_robot_epoch,
            pruned_before_ns: stats.pruned_before_ns,
            device_pruned_before_ns: stats.device_pruned_before_ns,
            revoked_accounts: accounts,
            revoked_devices: devices,
            issued_at_ns: now_ns,
        }))
    }

    fn latest_epoch_in(conn: &Connection, robot_id: &[u8; 32]) -> Result<Option<EpochRow>> {
        Ok(conn
            .query_row(
                "SELECT epoch, min_robot_epoch, pruned_before_ns, device_pruned_before_ns, \
                        revoked_accounts, revoked_devices, issued_at_ns \
                 FROM access_list_epochs WHERE robot_id = ?1 ORDER BY epoch DESC LIMIT 1",
                params![&robot_id[..]],
                Self::map_epoch,
            )
            .optional()?)
    }

    fn backfill_revocations_in(
        conn: &Connection,
        robot_id: &[u8; 32],
        latest: &EpochRow,
    ) -> Result<()> {
        let acct_prune = latest
            .issued_at_ns
            .saturating_add(DEFAULT_ACCOUNT_PRUNE_WINDOW_NS);
        for account in &latest.revoked_accounts {
            conn.execute(
                "INSERT OR IGNORE INTO access_revocations \
                 (robot_id, kind, target, revoked_at_ns, prune_after_ns) \
                 VALUES (?1, 'account', ?2, ?3, ?4)",
                params![
                    &robot_id[..],
                    &account[..],
                    latest.issued_at_ns as i64,
                    acct_prune as i64,
                ],
            )?;
        }
        let dev_prune = latest
            .issued_at_ns
            .saturating_add(DEFAULT_DEVICE_PRUNE_WINDOW_NS);
        for device in &latest.revoked_devices {
            conn.execute(
                "INSERT OR IGNORE INTO access_revocations \
                 (robot_id, kind, target, revoked_at_ns, prune_after_ns) \
                 VALUES (?1, 'device', ?2, ?3, ?4)",
                params![
                    &robot_id[..],
                    &device[..],
                    latest.issued_at_ns as i64,
                    dev_prune as i64,
                ],
            )?;
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_prune_in(
        conn: &Connection,
        robot_id: &[u8; 32],
        now_ns: u64,
        accounts: &mut Vec<[u8; 32]>,
        devices: &mut Vec<[u8; 32]>,
        cur_min_robot_epoch: u32,
        cur_pruned_before_ns: u64,
        cur_device_pruned_before_ns: u64,
    ) -> Result<PruneStats> {
        let mut stmt = conn.prepare(
            "SELECT kind, target, revoked_at_ns FROM access_revocations \
             WHERE robot_id = ?1 AND prune_after_ns <= ?2",
        )?;
        let rows = stmt
            .query_map(params![&robot_id[..], now_ns as i64], |row| {
                let kind: String = row.get(0)?;
                let target: Vec<u8> = row.get(1)?;
                let target_arr: [u8; 32] = target
                    .try_into()
                    .map_err(|_| rusqlite::Error::InvalidQuery)?;
                let revoked_at_ns = row.get::<_, i64>(2)? as u64;
                Ok((kind, target_arr, revoked_at_ns))
            })?
            .collect::<rusqlite::Result<Vec<_>>>()?;
        drop(stmt);

        if rows.is_empty() {
            return Ok(PruneStats {
                pruned_count: 0,
                min_robot_epoch: cur_min_robot_epoch,
                pruned_before_ns: cur_pruned_before_ns,
                device_pruned_before_ns: cur_device_pruned_before_ns,
            });
        }

        let mut max_account_revoked_at_ns = 0u64;
        let mut max_device_revoked_at_ns = 0u64;
        for (kind, target, revoked_at_ns) in &rows {
            match kind.as_str() {
                "account" => {
                    max_account_revoked_at_ns = max_account_revoked_at_ns.max(*revoked_at_ns);
                    accounts.retain(|a| a != target);
                }
                "device" => {
                    max_device_revoked_at_ns = max_device_revoked_at_ns.max(*revoked_at_ns);
                    devices.retain(|d| d != target);
                }
                _ => {}
            }
        }
        conn.execute(
            "DELETE FROM access_revocations WHERE robot_id = ?1 AND prune_after_ns <= ?2",
            params![&robot_id[..], now_ns as i64],
        )?;
        if cur_min_robot_epoch >= i32::MAX as u32 {
            return Err(AccountdError::Internal(
                "min_robot_epoch overflow (exceeded i32::MAX)".into(),
            ));
        }
        Ok(PruneStats {
            pruned_count: rows.len(),
            min_robot_epoch: cur_min_robot_epoch + 1,
            pruned_before_ns: cur_pruned_before_ns.max(max_account_revoked_at_ns),
            device_pruned_before_ns: cur_device_pruned_before_ns.max(max_device_revoked_at_ns),
        })
    }

    fn map_epoch(row: &rusqlite::Row<'_>) -> rusqlite::Result<EpochRow> {
        let min_robot_epoch_i64 = row.get::<_, i64>(1)?;
        let min_robot_epoch =
            u32::try_from(min_robot_epoch_i64).map_err(|_| rusqlite::Error::InvalidQuery)?;
        Ok(EpochRow {
            epoch: row.get::<_, i64>(0)? as u64,
            min_robot_epoch,
            pruned_before_ns: row.get::<_, i64>(2)? as u64,
            device_pruned_before_ns: row.get::<_, i64>(3)? as u64,
            revoked_accounts: decode_ids(&row.get::<_, Vec<u8>>(4)?).map_err(|e| {
                tracing::error!(error = %e, "corrupt access_list_epochs revoked_accounts blob");
                rusqlite::Error::InvalidQuery
            })?,
            revoked_devices: decode_ids(&row.get::<_, Vec<u8>>(5)?).map_err(|e| {
                tracing::error!(error = %e, "corrupt access_list_epochs revoked_devices blob");
                rusqlite::Error::InvalidQuery
            })?,
            issued_at_ns: row.get::<_, i64>(6)? as u64,
        })
    }

    // -- sessions ------------------------------------------------------------

    /// Create a session/refresh pair (both stored as SHA-256 hashes).
    #[allow(clippy::too_many_arguments)]
    pub fn insert_session(
        &self,
        user_id: &str,
        session_hash: &str,
        refresh_hash: &str,
        session_expires_at_ns: u64,
        refresh_expires_at_ns: u64,
        now_ns: u64,
    ) -> Result<String> {
        let id = crate::rng::opaque_token()?;
        let conn = self.lock()?;
        conn.execute(
            "INSERT INTO sessions \
             (id, user_id, session_token_hash, refresh_token_hash, session_expires_at_ns, refresh_expires_at_ns, revoked, created_at_ns) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, 0, ?7)",
            params![
                id,
                user_id,
                session_hash,
                refresh_hash,
                session_expires_at_ns as i64,
                refresh_expires_at_ns as i64,
                now_ns as i64
            ],
        )?;
        Ok(id)
    }

    /// Look up a session by its session-token hash.
    pub fn session_by_session_hash(&self, session_hash: &str) -> Result<Option<SessionLookup>> {
        self.session_by_hash(SessionHashColumn::Session, session_hash)
    }

    /// Look up a session by its refresh-token hash.
    pub fn session_by_refresh_hash(&self, refresh_hash: &str) -> Result<Option<SessionLookup>> {
        self.session_by_hash(SessionHashColumn::Refresh, refresh_hash)
    }

    fn session_by_hash(
        &self,
        column: SessionHashColumn,
        hash: &str,
    ) -> Result<Option<SessionLookup>> {
        let conn = self.lock()?;
        // The full SQL is a hardcoded literal per column — NO string interpolation
        // of a column name, so this can never rot into a SQL-injection surface.
        let sql = match column {
            SessionHashColumn::Session => {
                "SELECT id, user_id, session_expires_at_ns, refresh_expires_at_ns, revoked \
                 FROM sessions WHERE session_token_hash = ?1"
            }
            SessionHashColumn::Refresh => {
                "SELECT id, user_id, session_expires_at_ns, refresh_expires_at_ns, revoked \
                 FROM sessions WHERE refresh_token_hash = ?1"
            }
        };
        Ok(conn
            .query_row(sql, params![hash], |row| {
                Ok(SessionLookup {
                    id: row.get(0)?,
                    user_id: row.get(1)?,
                    snapshot: SessionSnapshot {
                        session_expires_at_ns: row.get::<_, i64>(2)? as u64,
                        refresh_expires_at_ns: row.get::<_, i64>(3)? as u64,
                        revoked: row.get::<_, i64>(4)? != 0,
                    },
                })
            })
            .optional()?)
    }

    /// Rotate a session's token hashes + expiries — an atomic compare-and-swap
    /// guarded on `id`, `revoked = 0`, AND the OLD refresh-token hash. Returns
    /// whether THIS call won (rows-affected == 1). The two guards close two races:
    /// - `refresh_token_hash = old` makes refresh single-use — two concurrent
    ///   refreshes with the same token cannot both rotate (the second finds the
    ///   hash already replaced, `false`), so one client is never silently
    ///   invalidated by the other.
    /// - `revoked = 0` stops a concurrent revoke (which flips `revoked = 1` between
    ///   the snapshot read and this write) from being clobbered back to valid — the
    ///   guard lives IN the statement because the Mutex is per-statement, not a
    ///   transaction spanning the read.
    ///
    /// The same statement records the replaced refresh hash, `rotated_at_ns` and
    /// the derivation `reuse_salt`, and re-arms the single replay
    /// (`reuse_spent = 0`), which is what [`Db::previous_rotation`] and
    /// [`Db::claim_refresh_reuse`] read. Each rotation overwrites the previous
    /// one's record, so only the most recently replaced token is ever replayable.
    #[allow(clippy::too_many_arguments)]
    pub fn rotate_session(
        &self,
        id: &str,
        old_refresh_hash: &str,
        new_session_hash: &str,
        new_refresh_hash: &str,
        session_expires_at_ns: u64,
        refresh_expires_at_ns: u64,
        rotated_at_ns: u64,
        reuse_salt: &[u8; 32],
    ) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE sessions SET session_token_hash = ?1, refresh_token_hash = ?2, \
             session_expires_at_ns = ?3, refresh_expires_at_ns = ?4, \
             prev_refresh_token_hash = ?6, prev_rotated_at_ns = ?7, reuse_salt = ?8, \
             reuse_spent = 0 \
             WHERE id = ?5 AND revoked = 0 AND refresh_token_hash = ?6",
            params![
                new_session_hash,
                new_refresh_hash,
                session_expires_at_ns as i64,
                refresh_expires_at_ns as i64,
                id,
                old_refresh_hash,
                rotated_at_ns as i64,
                reuse_salt.as_slice()
            ],
        )?;
        Ok(n == 1)
    }

    /// The latest rotation whose replaced refresh-token hash is `prev_refresh_hash`,
    /// or `None` when no session's latest rotation replaced that token (including
    /// a row an older build rotated, which recorded no salt). Reads no revoked or
    /// spent state: [`Db::claim_refresh_reuse`] is the authoritative guard.
    pub fn previous_rotation(&self, prev_refresh_hash: &str) -> Result<Option<PreviousRotation>> {
        let conn = self.lock()?;
        let row = conn
            .query_row(
                "SELECT id, user_id, session_token_hash, refresh_token_hash, \
                 session_expires_at_ns, prev_rotated_at_ns, reuse_salt \
                 FROM sessions WHERE prev_refresh_token_hash = ?1 \
                 AND prev_rotated_at_ns IS NOT NULL AND reuse_salt IS NOT NULL",
                params![prev_refresh_hash],
                |row| {
                    Ok((
                        row.get::<_, String>(0)?,
                        row.get::<_, String>(1)?,
                        row.get::<_, String>(2)?,
                        row.get::<_, String>(3)?,
                        row.get::<_, i64>(4)? as u64,
                        row.get::<_, i64>(5)? as u64,
                        row.get::<_, Vec<u8>>(6)?,
                    ))
                },
            )
            .optional()?;
        let Some((id, user_id, session_token_hash, refresh_token_hash, session_exp, rotated, salt)) =
            row
        else {
            return Ok(None);
        };
        let reuse_salt: [u8; 32] = salt.try_into().map_err(|salt: Vec<u8>| {
            AccountdError::Internal(format!(
                "session reuse_salt is {} bytes, not 32 (corrupt row)",
                salt.len()
            ))
        })?;
        Ok(Some(PreviousRotation {
            id,
            user_id,
            session_token_hash,
            refresh_token_hash,
            session_expires_at_ns: session_exp,
            rotated_at_ns: rotated,
            reuse_salt,
        }))
    }

    /// Spend the single replay of session `id`'s replaced refresh token: an
    /// atomic compare-and-swap guarded on `prev_refresh_token_hash`,
    /// `reuse_spent = 0` and `revoked = 0`. Returns whether THIS call spent it, so
    /// two concurrent replays of one token yield exactly one `true`, a later
    /// rotation (which replaces `prev_refresh_token_hash`) makes it `false`, and
    /// a revoked session is never replayed.
    pub fn claim_refresh_reuse(&self, id: &str, prev_refresh_hash: &str) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE sessions SET reuse_spent = 1 \
             WHERE id = ?1 AND prev_refresh_token_hash = ?2 AND reuse_spent = 0 AND revoked = 0",
            params![id, prev_refresh_hash],
        )?;
        Ok(n == 1)
    }

    /// Close the replay of a replaced refresh token (`reuse_spent = 1` where
    /// `prev_refresh_token_hash` matches), leaving the session itself live.
    /// Returns whether a row was affected.
    pub fn close_refresh_reuse(&self, prev_refresh_hash: &str) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE sessions SET reuse_spent = 1 WHERE prev_refresh_token_hash = ?1",
            params![prev_refresh_hash],
        )?;
        Ok(n > 0)
    }

    /// Revoke the session whose session- OR refresh-token hash matches. Returns
    /// whether a row was affected.
    pub fn revoke_session_by_token_hash(&self, hash: &str) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE sessions SET revoked = 1 \
             WHERE session_token_hash = ?1 OR refresh_token_hash = ?1",
            params![hash],
        )?;
        Ok(n > 0)
    }

    // -- service accounts ----------------------------------------------------

    /// Create a service account with a fresh `service_account_id` and 32-byte
    /// `account_id`, storing only the SHA-256 `token_hash` (never the plaintext).
    pub fn create_service_account(
        &self,
        org_id: &str,
        name: &str,
        token_hash: &[u8; 32],
        created_by_user_id: &str,
        expires_at_ns: Option<u64>,
        now_ns: u64,
    ) -> Result<ServiceAccountRow> {
        let service_account_id = crate::rng::opaque_token()?;
        let account_id = crate::rng::id_32()?;
        let conn = self.lock()?;
        match conn.execute(
            "INSERT INTO service_accounts \
             (service_account_id, org_id, account_id, name, token_hash, created_by_user_id, expires_at_ns, revoked_at_ns, created_at_ns) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, NULL, ?8)",
            params![
                service_account_id,
                org_id,
                &account_id[..],
                name,
                &token_hash[..],
                created_by_user_id,
                expires_at_ns.map(|v| v as i64),
                now_ns as i64,
            ],
        ) {
            Ok(_) => Ok(ServiceAccountRow {
                service_account_id,
                org_id: org_id.to_string(),
                account_id,
                name: name.to_string(),
                token_hash: Some(*token_hash),
                created_by_user_id: created_by_user_id.to_string(),
                expires_at_ns,
                revoked_at_ns: None,
                created_at_ns: now_ns,
            }),
            Err(e) if is_constraint_violation(&e) => Err(AccountdError::Conflict(
                "service account token hash already exists".to_string(),
            )),
            Err(e) => Err(AccountdError::Db(e)),
        }
    }

    /// Look up a service account by the 32-byte SHA-256 hash of its bearer token.
    pub fn service_account_by_token_hash(
        &self,
        token_hash: &[u8; 32],
    ) -> Result<Option<ServiceAccountRow>> {
        let conn = self.lock()?;
        Ok(conn
            .query_row(
                "SELECT service_account_id, org_id, account_id, name, token_hash, \
                 created_by_user_id, expires_at_ns, revoked_at_ns, created_at_ns \
                 FROM service_accounts WHERE token_hash = ?1",
                params![&token_hash[..]],
                Self::map_service_account,
            )
            .optional()?)
    }

    /// List all service accounts belonging to `org_id`, ordered by creation time.
    pub fn list_service_accounts_for_org(&self, org_id: &str) -> Result<Vec<ServiceAccountRow>> {
        let conn = self.lock()?;
        let mut stmt = conn.prepare(
            "SELECT service_account_id, org_id, account_id, name, token_hash, \
             created_by_user_id, expires_at_ns, revoked_at_ns, created_at_ns \
             FROM service_accounts WHERE org_id = ?1 ORDER BY created_at_ns ASC, service_account_id ASC",
        )?;
        let rows = stmt
            .query_map(params![org_id], Self::map_service_account)?
            .collect::<rusqlite::Result<Vec<_>>>()?;
        Ok(rows)
    }

    /// List service accounts created by `created_by_user_id`, optionally filtered by `org_id`.
    pub fn list_service_accounts_for_creator(
        &self,
        created_by_user_id: &str,
        org_id: Option<&str>,
    ) -> Result<Vec<ServiceAccountRow>> {
        let conn = self.lock()?;
        let rows = match org_id {
            Some(org) => {
                let mut stmt = conn.prepare(
                    "SELECT service_account_id, org_id, account_id, name, token_hash, \
                     created_by_user_id, expires_at_ns, revoked_at_ns, created_at_ns \
                     FROM service_accounts WHERE created_by_user_id = ?1 AND org_id = ?2 \
                     ORDER BY created_at_ns ASC, service_account_id ASC",
                )?;
                let collected = stmt
                    .query_map(params![created_by_user_id, org], Self::map_service_account)?
                    .collect::<rusqlite::Result<Vec<_>>>()?;
                collected
            }
            None => {
                let mut stmt = conn.prepare(
                    "SELECT service_account_id, org_id, account_id, name, token_hash, \
                     created_by_user_id, expires_at_ns, revoked_at_ns, created_at_ns \
                     FROM service_accounts WHERE created_by_user_id = ?1 \
                     ORDER BY created_at_ns ASC, service_account_id ASC",
                )?;
                let collected = stmt
                    .query_map(params![created_by_user_id], Self::map_service_account)?
                    .collect::<rusqlite::Result<Vec<_>>>()?;
                collected
            }
        };
        Ok(rows)
    }

    /// Revoke a service account by id. Idempotent: preserves the first revocation
    /// timestamp when already revoked. Returns `None` if no matching row exists.
    pub fn revoke_service_account(
        &self,
        service_account_id: &str,
        now_ns: u64,
    ) -> Result<Option<ServiceAccountRow>> {
        let conn = self.lock()?;
        conn.execute(
            "UPDATE service_accounts SET revoked_at_ns = COALESCE(revoked_at_ns, ?1) \
             WHERE service_account_id = ?2",
            params![now_ns as i64, service_account_id],
        )?;
        Ok(conn
            .query_row(
                "SELECT service_account_id, org_id, account_id, name, token_hash, \
                 created_by_user_id, expires_at_ns, revoked_at_ns, created_at_ns \
                 FROM service_accounts WHERE service_account_id = ?1",
                params![service_account_id],
                Self::map_service_account,
            )
            .optional()?)
    }

    /// Revoke a service account scoped to its creator (`created_by_user_id`).
    /// Returns `None` when the id does not exist or belongs to another creator.
    pub fn revoke_service_account_for_creator(
        &self,
        service_account_id: &str,
        created_by_user_id: &str,
        now_ns: u64,
    ) -> Result<Option<ServiceAccountRow>> {
        let conn = self.lock()?;
        conn.execute(
            "UPDATE service_accounts SET revoked_at_ns = COALESCE(revoked_at_ns, ?1) \
             WHERE service_account_id = ?2 AND created_by_user_id = ?3",
            params![now_ns as i64, service_account_id, created_by_user_id],
        )?;
        Ok(conn
            .query_row(
                "SELECT service_account_id, org_id, account_id, name, token_hash, \
                 created_by_user_id, expires_at_ns, revoked_at_ns, created_at_ns \
                 FROM service_accounts WHERE service_account_id = ?1 AND created_by_user_id = ?2",
                params![service_account_id, created_by_user_id],
                Self::map_service_account,
            )
            .optional()?)
    }

    fn map_service_account(row: &rusqlite::Row<'_>) -> rusqlite::Result<ServiceAccountRow> {
        let token_hash = match row.get::<_, Option<Vec<u8>>>(4)? {
            Some(bytes) => Some(
                bytes
                    .try_into()
                    .map_err(|_| rusqlite::Error::InvalidQuery)?,
            ),
            None => None,
        };
        Ok(ServiceAccountRow {
            service_account_id: row.get(0)?,
            org_id: row.get(1)?,
            account_id: row
                .get::<_, Vec<u8>>(2)?
                .try_into()
                .map_err(|_| rusqlite::Error::InvalidQuery)?,
            name: row.get(3)?,
            token_hash,
            created_by_user_id: row.get(5)?,
            expires_at_ns: row.get::<_, Option<i64>>(6)?.map(|v| v as u64),
            revoked_at_ns: row.get::<_, Option<i64>>(7)?.map(|v| v as u64),
            created_at_ns: row.get::<_, i64>(8)? as u64,
        })
    }

    // -- device codes --------------------------------------------------------

    /// Insert a fresh (pending) device code, allocating a UNIQUE `user_code` with
    /// bounded retry: `gen_user_code` proposes candidates and a rare
    /// birthday-collision on the short human code is retried (up to `max_attempts`)
    /// with a fresh candidate before it becomes an error — a collision no longer
    /// surfaces as a 500. Returns the `user_code` that was actually stored.
    pub fn insert_device_code_retrying(
        &self,
        device_code_hash: &str,
        expires_at_ns: u64,
        interval_secs: u64,
        now_ns: u64,
        max_attempts: usize,
        mut gen_user_code: impl FnMut() -> Result<String>,
    ) -> Result<String> {
        let outcome = insert_with_collision_retry(max_attempts, &mut gen_user_code, |user_code| {
            match self.try_insert_device_code_raw(
                device_code_hash,
                user_code,
                expires_at_ns,
                interval_secs,
                now_ns,
            ) {
                Ok(()) => AttemptOutcome::Inserted(user_code.to_string()),
                Err(DeviceCodeInsertError::UserCodeCollision) => AttemptOutcome::Collision,
                Err(DeviceCodeInsertError::Other(e)) => AttemptOutcome::Fatal(e),
            }
        });
        match outcome {
            Ok(code) => Ok(code),
            Err(RetryGiveUp::Fatal(e)) => Err(e),
            Err(RetryGiveUp::Exhausted { attempts }) => Err(AccountdError::Internal(format!(
                "could not allocate a unique user_code after {attempts} attempts"
            ))),
        }
    }

    /// The single INSERT, classifying a `user_code` UNIQUE collision (retryable)
    /// distinctly from any other error (fatal — including a `device_code_hash`
    /// primary-key collision, which is NOT a user_code collision).
    fn try_insert_device_code_raw(
        &self,
        device_code_hash: &str,
        user_code: &str,
        expires_at_ns: u64,
        interval_secs: u64,
        now_ns: u64,
    ) -> std::result::Result<(), DeviceCodeInsertError> {
        let conn = self.lock().map_err(DeviceCodeInsertError::Other)?;
        match conn.execute(
            "INSERT INTO device_codes \
             (device_code_hash, user_code, state, user_id, expires_at_ns, interval_secs, last_poll_at_ns, created_at_ns) \
             VALUES (?1, ?2, 'pending', NULL, ?3, ?4, NULL, ?5)",
            params![
                device_code_hash,
                user_code,
                expires_at_ns as i64,
                interval_secs as i64,
                now_ns as i64
            ],
        ) {
            Ok(_) => Ok(()),
            Err(e) if is_user_code_collision(&e) => Err(DeviceCodeInsertError::UserCodeCollision),
            Err(e) => Err(DeviceCodeInsertError::Other(AccountdError::Db(e))),
        }
    }

    /// Snapshot a device code by its hash (for the pure poll decision).
    pub fn device_code_snapshot(
        &self,
        device_code_hash: &str,
    ) -> Result<Option<DeviceCodeSnapshot>> {
        let conn = self.lock()?;
        Ok(conn
            .query_row(
                "SELECT state, user_id, expires_at_ns, interval_secs, last_poll_at_ns \
                 FROM device_codes WHERE device_code_hash = ?1",
                params![device_code_hash],
                |row| {
                    let state_str: String = row.get(0)?;
                    let user_id: Option<String> = row.get(1)?;
                    let state = match state_str.as_str() {
                        // An authorized row ALWAYS has a user_id (authorize_device_code
                        // sets it in the same UPDATE). A NULL here is a violated
                        // invariant — error, never fabricate an empty user_id (which
                        // would permanently redeem the code and mint a session for "",
                        // unrecoverably breaking the login).
                        "authorized" => DeviceCodeState::Authorized {
                            user_id: user_id.ok_or(rusqlite::Error::InvalidQuery)?,
                        },
                        "consumed" => DeviceCodeState::Consumed,
                        _ => DeviceCodeState::Pending,
                    };
                    Ok(DeviceCodeSnapshot {
                        state,
                        expires_at_ns: row.get::<_, i64>(2)? as u64,
                        interval_secs: row.get::<_, i64>(3)? as u64,
                        last_poll_at_ns: row.get::<_, Option<i64>>(4)?.map(|v| v as u64),
                    })
                },
            )
            .optional()?)
    }

    /// Authorize a pending, UNEXPIRED device code by its human `user_code`.
    /// Returns whether a still-authorizable code matched (a wrong /
    /// already-authorized / already-consumed / EXPIRED code → `false`). The expiry
    /// predicate keeps this consistent with the poll side (`poll_outcome` also
    /// treats an expired code as dead) — an expired pending code cannot be
    /// authorized into a live session.
    pub fn authorize_device_code(
        &self,
        user_code: &str,
        user_id: &str,
        now_ns: u64,
    ) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE device_codes SET state = 'authorized', user_id = ?1 \
             WHERE user_code = ?2 AND state = 'pending' AND expires_at_ns > ?3",
            params![user_id, user_code, now_ns as i64],
        )?;
        Ok(n == 1)
    }

    /// Record a poll instant (drives the slow-down gate).
    pub fn touch_device_code_poll(&self, device_code_hash: &str, now_ns: u64) -> Result<()> {
        let conn = self.lock()?;
        conn.execute(
            "UPDATE device_codes SET last_poll_at_ns = ?1 WHERE device_code_hash = ?2",
            params![now_ns as i64, device_code_hash],
        )?;
        Ok(())
    }

    /// Atomically redeem an AUTHORIZED device code — the compare-and-swap that
    /// makes single-use hold under concurrency. Flips `authorized`→`consumed` in
    /// ONE statement guarded by `WHERE state = 'authorized'` and returns whether
    /// THIS call won (rows-affected == 1). Two concurrent polls race here: exactly
    /// one flips the row (and issues a session); the loser sees `false` and is told
    /// the code was already redeemed. A non-atomic unconditional
    /// consume would let two polls both mint a session from one authorization.
    pub fn redeem_device_code(&self, device_code_hash: &str) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE device_codes SET state = 'consumed' \
             WHERE device_code_hash = ?1 AND state = 'authorized'",
            params![device_code_hash],
        )?;
        Ok(n == 1)
    }

    // -- magic links ---------------------------------------------------------

    /// Store a magic-link token (hash), bound to an email + the device-flow
    /// `user_code` it authorizes.
    pub fn insert_magic_link(
        &self,
        token_hash: &str,
        email: &str,
        user_code: &str,
        expires_at_ns: u64,
    ) -> Result<()> {
        let conn = self.lock()?;
        conn.execute(
            "INSERT INTO magic_links (token_hash, email, user_code, expires_at_ns, consumed) \
             VALUES (?1, ?2, ?3, ?4, 0)",
            params![token_hash, email, user_code, expires_at_ns as i64],
        )?;
        Ok(())
    }

    /// Consume a magic link atomically (rows-affected CAS): flip `consumed`→1 in
    /// ONE statement guarded by `consumed = 0 AND expires_at_ns > now`, and only
    /// the winner (rows-affected == 1) reads back `(email, user_code)`. Single-use
    /// and expiry-gated; two concurrent consumes can never both win (the same
    /// conditional-UPDATE discipline as [`Db::redeem_device_code`]).
    pub fn consume_magic_link(
        &self,
        token_hash: &str,
        now_ns: u64,
    ) -> Result<Option<(String, String)>> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE magic_links SET consumed = 1 \
             WHERE token_hash = ?1 AND consumed = 0 AND expires_at_ns > ?2",
            params![token_hash, now_ns as i64],
        )?;
        if n != 1 {
            return Ok(None);
        }
        // Won the CAS — read back the bound email + user_code.
        let row = conn.query_row(
            "SELECT email, user_code FROM magic_links WHERE token_hash = ?1",
            params![token_hash],
            |r| Ok((r.get(0)?, r.get(1)?)),
        )?;
        Ok(Some(row))
    }

    // -- oauth flows ---------------------------------------------------------

    /// Store a pending OAuth authorization flow (PKCE verifier + the device-flow
    /// `user_code` to authorize on callback) with an expiry — the CSRF/lookup
    /// `state` is time-bounded, matching the magic-link path.
    pub fn insert_oauth_flow(
        &self,
        state: &str,
        provider: &str,
        pkce_verifier: &str,
        user_code: Option<&str>,
        expires_at_ns: u64,
        now_ns: u64,
    ) -> Result<()> {
        let conn = self.lock()?;
        conn.execute(
            "INSERT INTO oauth_flows (state, provider, pkce_verifier, user_code, expires_at_ns, created_at_ns) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6)",
            params![
                state,
                provider,
                pkce_verifier,
                user_code,
                expires_at_ns as i64,
                now_ns as i64
            ],
        )?;
        Ok(())
    }

    /// PEEK a pending, UNEXPIRED OAuth flow by its `state` WITHOUT consuming it —
    /// so the caller can run the token exchange FIRST and only [`Db::consume_oauth_flow`]
    /// on success. A failed exchange therefore leaves the flow row RETRYABLE (it was
    /// never deleted), while the original expiry/CSRF guard is preserved: an expired or
    /// unknown state returns `None`, so a leaked state cannot be replayed after expiry.
    pub fn peek_oauth_flow(
        &self,
        state: &str,
        now_ns: u64,
    ) -> Result<Option<(String, String, Option<String>)>> {
        let conn = self.lock()?;
        Ok(conn
            .query_row(
                "SELECT provider, pkce_verifier, user_code FROM oauth_flows \
                 WHERE state = ?1 AND expires_at_ns > ?2",
                params![state, now_ns as i64],
                |row| Ok((row.get(0)?, row.get(1)?, row.get(2)?)),
            )
            .optional()?)
    }

    /// Consume (delete) an OAuth flow by its `state` after a SUCCESSFUL exchange —
    /// an atomic single-use compare-and-swap: returns whether THIS call deleted the
    /// row (rows-affected == 1). Two concurrent callbacks that both peeked + exchanged
    /// race here; exactly one wins and proceeds, the loser is rejected.
    pub fn consume_oauth_flow(&self, state: &str) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute("DELETE FROM oauth_flows WHERE state = ?1", params![state])?;
        Ok(n == 1)
    }

    // -- device PoP challenges -----------------------------------------------

    /// Store a fresh proof-of-possession challenge (hash), bound to the issuing
    /// account with an expiry. Only the SHA-256 hash of the bearer is stored, never
    /// the plaintext (a DB read never yields a spendable challenge).
    pub fn insert_device_challenge(
        &self,
        challenge_hash: &str,
        account_id: &[u8; 32],
        expires_at_ns: u64,
        now_ns: u64,
    ) -> Result<()> {
        let conn = self.lock()?;
        conn.execute(
            "INSERT INTO device_challenges (challenge_hash, account_id, expires_at_ns, consumed, created_at_ns) \
             VALUES (?1, ?2, ?3, 0, ?4)",
            params![
                challenge_hash,
                &account_id[..],
                expires_at_ns as i64,
                now_ns as i64
            ],
        )?;
        Ok(())
    }

    /// Atomically SPEND a PoP challenge (single-use): flip `consumed`→1 in ONE
    /// statement guarded by `consumed = 0`, `expires_at_ns > now`, AND
    /// `account_id = the spending account`, returning whether THIS call won
    /// (rows-affected == 1). A `false` therefore covers EVERY failure the caller must
    /// reject identically — unknown / already-spent (replay) / expired / wrong-account
    /// challenge — so a challenge can never be reused and one account can never spend
    /// another's. Mirrors the [`Db::redeem_device_code`] / [`Db::consume_magic_link`]
    /// conditional-UPDATE single-use discipline.
    pub fn consume_device_challenge(
        &self,
        challenge_hash: &str,
        account_id: &[u8; 32],
        now_ns: u64,
    ) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE device_challenges SET consumed = 1 \
             WHERE challenge_hash = ?1 AND consumed = 0 AND expires_at_ns > ?2 AND account_id = ?3",
            params![challenge_hash, now_ns as i64, &account_id[..]],
        )?;
        Ok(n == 1)
    }

    // -- robot access challenges ----------------------------------------------

    /// Issue a robot access challenge for a request the caller has verified as
    /// signed by the robot's key at `requested_at_ns`: refused uncounted when that
    /// time is not later than the robot's latest accepted request
    /// ([`RobotChallengeIssue::Replayed`]) or when the robot has had `limit`
    /// challenges in its fixed window of `window_ns`, reset once the window is
    /// that old ([`RobotChallengeIssue::Limited`]); else the hash is stored. One
    /// transaction on the locked connection, so concurrent issues for one robot
    /// are decided one at a time.
    #[allow(clippy::too_many_arguments)]
    pub fn issue_robot_pop_challenge(
        &self,
        challenge_hash: &str,
        robot_id: &[u8; 32],
        requested_at_ns: u64,
        expires_at_ns: u64,
        now_ns: u64,
        window_ns: u64,
        limit: u32,
    ) -> Result<RobotChallengeIssue> {
        let mut conn = self.lock()?;
        let tx = conn.transaction()?;
        let current: Option<(i64, i64, i64)> = tx
            .query_row(
                "SELECT window_start_ns, issued, last_request_ns FROM robot_pop_rate WHERE robot_id = ?1",
                params![&robot_id[..]],
                |r| Ok((r.get(0)?, r.get(1)?, r.get(2)?)),
            )
            .optional()?;
        let last_request = current.map_or(0, |(_, _, last)| last as u64);
        if requested_at_ns <= last_request {
            return Ok(RobotChallengeIssue::Replayed {
                last_request_ns: last_request,
            });
        }
        let (start, issued) = match current {
            Some((start, issued, _)) if (start as u64).saturating_add(window_ns) > now_ns => {
                (start as u64, issued as u64)
            }
            _ => (now_ns, 0),
        };
        if issued >= u64::from(limit) {
            return Ok(RobotChallengeIssue::Limited);
        }
        tx.execute(
            "INSERT INTO robot_pop_rate (robot_id, window_start_ns, issued, last_request_ns) \
             VALUES (?1, ?2, ?3, ?4) \
             ON CONFLICT (robot_id) DO UPDATE SET window_start_ns = ?2, issued = ?3, last_request_ns = ?4",
            params![
                &robot_id[..],
                start as i64,
                (issued + 1) as i64,
                requested_at_ns as i64
            ],
        )?;
        tx.execute(
            "INSERT INTO robot_pop_challenges (challenge_hash, robot_id, expires_at_ns, consumed, created_at_ns) \
             VALUES (?1, ?2, ?3, 0, ?4)",
            params![challenge_hash, &robot_id[..], expires_at_ns as i64, now_ns as i64],
        )?;
        tx.commit()?;
        Ok(RobotChallengeIssue::Issued)
    }

    /// Whether `challenge_hash` is an unspent, unexpired challenge issued to
    /// `robot_id`. Spends nothing.
    pub fn robot_pop_challenge_live(
        &self,
        challenge_hash: &str,
        robot_id: &[u8; 32],
        now_ns: u64,
    ) -> Result<bool> {
        let conn = self.lock()?;
        let live: Option<i64> = conn
            .query_row(
                "SELECT 1 FROM robot_pop_challenges \
                 WHERE challenge_hash = ?1 AND consumed = 0 AND expires_at_ns > ?2 AND robot_id = ?3",
                params![challenge_hash, now_ns as i64, &robot_id[..]],
                |r| r.get(0),
            )
            .optional()?;
        Ok(live.is_some())
    }

    /// Atomically SPEND a robot access challenge: one conditional UPDATE guarded by
    /// `consumed = 0`, `expires_at_ns > now` and `robot_id = the spending robot`.
    /// `false` covers unknown, spent, expired and another robot's challenge.
    pub fn consume_robot_pop_challenge(
        &self,
        challenge_hash: &str,
        robot_id: &[u8; 32],
        now_ns: u64,
    ) -> Result<bool> {
        let conn = self.lock()?;
        let n = conn.execute(
            "UPDATE robot_pop_challenges SET consumed = 1 \
             WHERE challenge_hash = ?1 AND consumed = 0 AND expires_at_ns > ?2 AND robot_id = ?3",
            params![challenge_hash, now_ns as i64, &robot_id[..]],
        )?;
        Ok(n == 1)
    }

    /// Opportunistic housekeeping: delete expired device codes, magic links
    /// (expired OR already consumed), and OAuth flows so these tables do not grow
    /// unbounded. Best-effort — invoked on a frequent entry point (`device/start`).
    /// Returns the number of rows deleted.
    pub fn sweep_expired(&self, now_ns: u64) -> Result<usize> {
        let conn = self.lock()?;
        let now = now_ns as i64;
        let mut deleted = 0usize;
        deleted += conn.execute(
            "DELETE FROM device_codes WHERE expires_at_ns <= ?1",
            params![now],
        )?;
        deleted += conn.execute(
            "DELETE FROM magic_links WHERE expires_at_ns <= ?1 OR consumed = 1",
            params![now],
        )?;
        deleted += conn.execute(
            "DELETE FROM oauth_flows WHERE expires_at_ns <= ?1",
            params![now],
        )?;
        deleted += conn.execute(
            "DELETE FROM device_challenges WHERE expires_at_ns <= ?1 OR consumed = 1",
            params![now],
        )?;
        deleted += conn.execute(
            "DELETE FROM robot_pop_challenges WHERE expires_at_ns <= ?1 OR consumed = 1",
            params![now],
        )?;
        Ok(deleted)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn column_names(db: &Db, table: &str) -> Vec<String> {
        let conn = db.lock().unwrap();
        let mut stmt = conn
            .prepare(&format!("PRAGMA table_info({table})"))
            .unwrap();
        stmt.query_map([], |row| row.get::<_, String>(1))
            .unwrap()
            .collect::<rusqlite::Result<Vec<_>>>()
            .unwrap()
    }

    /// A DB created from an older schema (its
    /// `access_list_epochs` predates `revoked_devices`) MUST gain the column via the
    /// open-time migration, so the INSERT/SELECTs naming it work. Seeds a file DB
    /// with the older table (NO `revoked_devices`), then `Db::open` migrates it.
    #[test]
    fn a6_migration_adds_revoked_devices_to_an_a0_era_db_through_open() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a0era.db");
        // Seed the older table shape: `CREATE TABLE IF NOT EXISTS` (what an older build ran) with
        // NO `revoked_devices` column.
        {
            let conn = Connection::open(&path).unwrap();
            conn.execute_batch(
                "CREATE TABLE access_list_epochs (
                    robot_id         BLOB NOT NULL,
                    epoch            INTEGER NOT NULL,
                    revoked_accounts BLOB NOT NULL,
                    issued_at_ns     INTEGER NOT NULL,
                    PRIMARY KEY (robot_id, epoch)
                );",
            )
            .unwrap();
            assert!(
                !column_exists(&conn, "access_list_epochs", "revoked_devices").unwrap(),
                "precondition: the older table lacks the column"
            );
        }

        // Db::open runs SCHEMA (CREATE TABLE IF NOT EXISTS is a NO-OP for the existing
        // table — so it does NOT add the column) then run_migrations (which does).
        let db = Db::open(&path).unwrap();
        assert!(
            column_names(&db, "access_list_epochs")
                .iter()
                .any(|c| c == "revoked_devices"),
            "the migration must add revoked_devices to the older table"
        );

        // The write path (which names revoked_devices) works — pre-migration it
        // would fail with "no such column: revoked_devices".
        let robot = [0x11u8; 32];
        let row = db
            .add_revocation(&robot, RevocationTarget::Device([0x99; 32]), 5)
            .unwrap()
            .expect("mints an epoch");
        assert_eq!(row.epoch, 1);
        assert_eq!(row.revoked_devices, vec![[0x99u8; 32]]);
    }

    /// A `sessions` table an older build created (no reuse columns) gains them and
    /// their index at open; its rows keep NULL / 0, so none is replayable.
    #[test]
    fn the_reuse_migration_adds_the_session_columns_to_an_older_db() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("older.db");
        {
            let conn = Connection::open(&path).unwrap();
            conn.execute_batch(
                "CREATE TABLE sessions (
                    id                    TEXT PRIMARY KEY,
                    user_id               TEXT NOT NULL,
                    session_token_hash    TEXT NOT NULL UNIQUE,
                    refresh_token_hash    TEXT NOT NULL UNIQUE,
                    session_expires_at_ns INTEGER NOT NULL,
                    refresh_expires_at_ns INTEGER NOT NULL,
                    revoked               INTEGER NOT NULL DEFAULT 0,
                    created_at_ns         INTEGER NOT NULL
                );
                INSERT INTO sessions VALUES ('old', 'u', 's', 'r', 9, 9, 0, 1);",
            )
            .unwrap();
        }
        let db = Db::open(&path).unwrap();
        let cols = column_names(&db, "sessions");
        for c in [
            "prev_refresh_token_hash",
            "prev_rotated_at_ns",
            "reuse_salt",
            "reuse_spent",
        ] {
            assert!(cols.iter().any(|x| x == c), "missing {c}: {cols:?}");
        }
        let indexed: i64 = db
            .lock()
            .unwrap()
            .query_row(
                "SELECT COUNT(*) FROM sqlite_master WHERE type = 'index' \
                 AND name = 'idx_sessions_prev_refresh'",
                [],
                |row| row.get(0),
            )
            .unwrap();
        assert_eq!(indexed, 1);
        assert!(db.previous_rotation("r").unwrap().is_none());
        // Rotating the older row works and records its replaced token.
        assert!(db
            .rotate_session("old", "r", "s2", "r2", 9, 9, 5, &[3; 32])
            .unwrap());
        assert_eq!(db.previous_rotation("r").unwrap().unwrap().rotated_at_ns, 5);
        // Re-opening (migrations again) is a no-op.
        drop(db);
        Db::open(&path).unwrap();
    }

    /// The migration is idempotent: running it on a FRESH DB (where SCHEMA already
    /// added the column) is a no-op, and running it twice never errors.
    #[test]
    fn a6_migration_is_idempotent_on_a_fresh_db() {
        let conn = Connection::open_in_memory().unwrap();
        conn.execute_batch(SCHEMA).unwrap();
        // Fresh SCHEMA already has the column.
        assert!(column_exists(&conn, "access_list_epochs", "revoked_devices").unwrap());
        // Running the migration (twice) is a harmless no-op.
        run_migrations(&conn).unwrap();
        run_migrations(&conn).unwrap();
        assert!(column_exists(&conn, "access_list_epochs", "revoked_devices").unwrap());
    }

    #[test]
    fn dormant_grants_table_carries_the_issuer_column() {
        // Grant.issuer — present in the dormant schema so a SignedGrant can be
        // persisted without a migration.
        let db = Db::open_in_memory().unwrap();
        assert!(
            column_names(&db, "grants").iter().any(|c| c == "issuer"),
            "grants table must carry the issuer AccountId column"
        );
    }

    #[test]
    fn oauth_flows_carries_the_expires_at_column() {
        let db = Db::open_in_memory().unwrap();
        assert!(
            column_names(&db, "oauth_flows")
                .iter()
                .any(|c| c == "expires_at_ns"),
            "oauth_flows must carry an expires_at_ns column (the state is time-bounded)"
        );
    }

    #[test]
    fn robots_transport_key_is_uniquely_indexed() {
        // The uniqueness rides a SEPARATE `CREATE UNIQUE INDEX IF NOT EXISTS`
        // (not an inline column UNIQUE) so it applies to a DB created before the index too. Introspect
        // the index list to prove the unique index is actually present.
        let db = Db::open_in_memory().unwrap();
        let conn = db.lock().unwrap();
        let mut stmt = conn.prepare("PRAGMA index_list(robots)").unwrap();
        // PRAGMA index_list columns: seq(0) name(1) unique(2) origin(3) partial(4).
        let found = stmt
            .query_map([], |row| {
                Ok((row.get::<_, String>(1)?, row.get::<_, i64>(2)? != 0))
            })
            .unwrap()
            .collect::<rusqlite::Result<Vec<_>>>()
            .unwrap();
        assert!(
            found
                .iter()
                .any(|(name, unique)| name == "idx_robots_transport_key" && *unique),
            "robots must carry a UNIQUE index on robot_transport_key, got {found:?}"
        );
    }

    #[test]
    fn a_raced_duplicate_transport_key_insert_maps_to_a_loud_conflict() {
        // The INSERT-path UNIQUE violation (a concurrent registration that
        // slipped past the SELECT pre-check) maps to a loud 409 `Conflict`, not a
        // 500. Exercised deterministically by calling the raw INSERT helper twice
        // with the SAME transport key (each mints its own random robot_id, so the
        // collision is the transport-key index) — bypassing the SELECT pre-check.
        // This also proves the transport-key index is ACTIVE (a missing constraint
        // would let the second INSERT succeed).
        let db = Db::open_in_memory().unwrap();
        let conn = db.lock().unwrap();
        Db::insert_robot_row(&conn, &ACCT_A, "orin-01", &ROBOT_KEY, None, NOW)
            .expect("the first insert succeeds");
        let err = Db::insert_robot_row(&conn, &ACCT_B, "impostor", &ROBOT_KEY, None, NOW)
            .expect_err("a duplicate transport key must hit the UNIQUE index");
        assert!(
            matches!(err, AccountdError::Conflict(_)),
            "a duplicate-key INSERT maps to Conflict (409), not a bare Db 500; got {err:?}"
        );
    }

    const ACCT_A: [u8; 32] = [0xAA; 32];
    const ACCT_B: [u8; 32] = [0xBB; 32];
    const ROBOT_KEY: [u8; 32] = [0x22; 32];
    const NOW: u64 = 1_000_000_000_000;

    #[test]
    fn a_pop_challenge_is_single_use_account_bound_and_expiry_gated() {
        // The challenge consume CAS is the single-use + account-bound +
        // expiry gate the PoP rests on. Hand oracles, no HTTP.
        let db = Db::open_in_memory().unwrap();
        let far_future = NOW + 1_000_000_000_000;

        // (1) A fresh challenge for ACCT_A spends EXACTLY ONCE.
        db.insert_device_challenge("c1", &ACCT_A, far_future, NOW)
            .unwrap();
        assert!(
            db.consume_device_challenge("c1", &ACCT_A, NOW).unwrap(),
            "the first spend wins"
        );
        assert!(
            !db.consume_device_challenge("c1", &ACCT_A, NOW).unwrap(),
            "a replayed (already-consumed) challenge is rejected"
        );

        // (2) A DIFFERENT account cannot spend ACCT_A's challenge.
        db.insert_device_challenge("c2", &ACCT_A, far_future, NOW)
            .unwrap();
        assert!(
            !db.consume_device_challenge("c2", &ACCT_B, NOW).unwrap(),
            "a wrong-account spend is rejected"
        );
        // ...and the challenge is still spendable by its OWN account (the failed
        // wrong-account attempt did not consume it).
        assert!(
            db.consume_device_challenge("c2", &ACCT_A, NOW).unwrap(),
            "the owning account can still spend after a foreign attempt"
        );

        // (3) An EXPIRED challenge cannot be spent (now == expiry is expired: the
        // guard is `expires_at_ns > now`).
        db.insert_device_challenge("c3", &ACCT_A, NOW, NOW).unwrap();
        assert!(
            !db.consume_device_challenge("c3", &ACCT_A, NOW).unwrap(),
            "an expired challenge is rejected"
        );

        // (4) An UNKNOWN challenge hash is rejected.
        assert!(
            !db.consume_device_challenge("never-issued", &ACCT_A, NOW)
                .unwrap(),
            "an unknown challenge is rejected"
        );
    }

    #[test]
    fn a_robot_challenge_is_rate_windowed_single_use_robot_bound_and_swept() {
        use RobotChallengeIssue::{Issued, Limited};
        let replayed = |last| RobotChallengeIssue::Replayed {
            last_request_ns: last,
        };
        let db = Db::open_in_memory().unwrap();
        let (r1, r2) = ([0x44u8; 32], [0x55u8; 32]);
        let later = NOW + 1_000_000_000_000;
        let window = 100;
        let at = std::cell::Cell::new(10u64);
        let issue = |h: &str, robot: &[u8; 32], now: u64| {
            at.set(at.get() + 1);
            db.issue_robot_pop_challenge(h, robot, at.get(), later, now, window, 2)
                .unwrap()
        };
        assert_eq!(issue("a", &r1, NOW), Issued);
        assert_eq!(issue("b", &r1, NOW + 1), Issued);
        // The limit: nothing stored for the refused one.
        assert_eq!(issue("c", &r1, NOW + 2), Limited);
        assert!(!db.robot_pop_challenge_live("c", &r1, NOW).unwrap());
        // Another robot has its own budget.
        assert_eq!(issue("d", &r2, NOW + 2), Issued);
        // Window boundary: still the same window 1 ns before, a new one at.
        assert_eq!(issue("e", &r1, NOW + window - 1), Limited);
        assert_eq!(issue("f", &r1, NOW + window), Issued);
        // A request time not later than the robot's latest is a replay, uncounted.
        let last = at.get();
        assert_eq!(
            db.issue_robot_pop_challenge("g", &r1, last, later, NOW + window, window, 2)
                .unwrap(),
            replayed(last)
        );
        assert_eq!(
            db.issue_robot_pop_challenge("g", &r1, last - 1, later, NOW + window, window, 2)
                .unwrap(),
            replayed(last)
        );
        assert_eq!(
            db.issue_robot_pop_challenge("g", &r1, last + 1, later, NOW + window, window, 2)
                .unwrap(),
            Issued
        );
        // Live only for its own robot, until spent or expired.
        assert!(db.robot_pop_challenge_live("a", &r1, NOW).unwrap());
        assert!(!db.robot_pop_challenge_live("a", &r2, NOW).unwrap());
        assert!(!db.robot_pop_challenge_live("a", &r1, later).unwrap());
        // Bound to the robot, single use, expiry-gated.
        assert!(!db.consume_robot_pop_challenge("a", &r2, NOW).unwrap());
        assert!(db.consume_robot_pop_challenge("a", &r1, NOW).unwrap());
        assert!(!db.consume_robot_pop_challenge("a", &r1, NOW).unwrap());
        assert!(!db.robot_pop_challenge_live("a", &r1, NOW).unwrap());
        assert!(!db.consume_robot_pop_challenge("b", &r1, later).unwrap());
        // The sweep removes the spent and the expired.
        db.sweep_expired(later).unwrap();
        assert!(!db.consume_robot_pop_challenge("b", &r1, NOW).unwrap());
    }

    #[test]
    fn sweep_expired_purges_expired_and_consumed_challenges() {
        let db = Db::open_in_memory().unwrap();
        let far_future = NOW + 1_000_000_000_000;
        // expired, consumed, and live-unconsumed.
        db.insert_device_challenge("expired", &ACCT_A, NOW, NOW)
            .unwrap();
        db.insert_device_challenge("consumed", &ACCT_A, far_future, NOW)
            .unwrap();
        db.insert_device_challenge("live", &ACCT_A, far_future, NOW)
            .unwrap();
        assert!(db
            .consume_device_challenge("consumed", &ACCT_A, NOW)
            .unwrap());

        db.sweep_expired(NOW).unwrap();

        // The live-unconsumed one survives (spendable); expired + consumed are gone.
        assert!(
            db.consume_device_challenge("live", &ACCT_A, NOW).unwrap(),
            "a live challenge survives the sweep"
        );
        // A second insert with the swept hashes proves the rows were deleted (a
        // lingering PRIMARY-KEY row would make the insert fail).
        db.insert_device_challenge("expired", &ACCT_A, far_future, NOW)
            .expect("the expired row was swept, so the hash is reusable");
        db.insert_device_challenge("consumed", &ACCT_A, far_future, NOW)
            .expect("the consumed row was swept, so the hash is reusable");
    }

    #[test]
    fn an_authorized_row_with_null_user_id_errors_never_fabricates_empty() {
        // A NULL user_id on an 'authorized' row is a violated invariant.
        // device_code_snapshot must ERROR, not fabricate Authorized{user_id:""}
        // (which would permanently redeem the code + mint a session for "").
        let db = Db::open_in_memory().unwrap();
        {
            let conn = db.lock().unwrap();
            conn.execute(
                "INSERT INTO device_codes \
                 (device_code_hash, user_code, state, user_id, expires_at_ns, interval_secs, last_poll_at_ns, created_at_ns) \
                 VALUES ('h', 'UC', 'authorized', NULL, ?1, 0, NULL, 0)",
                params![i64::MAX],
            )
            .unwrap();
        }
        assert!(
            db.device_code_snapshot("h").is_err(),
            "a NULL user_id on an authorized row must error, not fabricate an empty user_id"
        );
    }
}
