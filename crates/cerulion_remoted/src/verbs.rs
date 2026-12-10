// SPDX-License-Identifier: AGPL-3.0-only
//! Verb-name constants the [`crate::authorizer::PairingAuthorizer`] classifies.
//!
//! The ops verbs (`inventory` / `log-tail` / `restart`) MIRROR cerud's
//! registered handler names verbatim — pinned by an anti-drift test against
//! cerud's real handlers (`authorizer_matrix_test.rs`). The bootstrap (`claim`
//! / `pair` / `code-pair-start` / `code-pair-finish`) and e-stop
//! (`engage-estop`) verbs are the remote-plane handlers registered
//! in `crate::pairing_verbs`; the authorizer classifies them as the pre-authz
//! bootstrap + safety-floor set. `deploy` / `teleop` are FORWARD classifications
//! (not yet registered in cerud) so a future mutating/actuation verb cannot ship
//! unclassified (deny-by-default). `clear-estop` is registered on the daemon
//! (refused with `unsupported_host` on an embedded library host). `estop-status`
//! is a FORWARD classification: no host registers a handler for it yet, so a
//! caller the authorizer admits gets `unknown_verb`.

// ── Ops verbs (mirror cerud's registered handler `name()` strings) ──────────

/// Read-only platform inventory probe (cerud `InventoryVerb`).
pub const INVENTORY: &str = "inventory";
/// Read-only tail of an allow-listed log (cerud `LogTailVerb`).
pub const LOG_TAIL: &str = "log-tail";
/// Restart a systemd unit — a mutating lifecycle op (cerud `RestartVerb`).
pub const RESTART: &str = "restart";
/// Apply a deploy bundle — a mutating lifecycle op. FORWARD (not yet a cerud
/// handler); classified now so it can never ship unclassified.
pub const DEPLOY: &str = "deploy";
/// Teleoperate / command the robot — actuation. FORWARD (not yet a cerud
/// handler); classified now.
pub const TELEOP: &str = "teleop";

// ── E-stop floor ────────────────────────────────────────────────────────────

/// Engage the e-stop permission floor. Allowed for ANY paired account
/// regardless of scope (`cerud::lease` — any paired session, always wins).
pub const ENGAGE_ESTOP: &str = "engage-estop";
/// Clear the e-stop latch. Role `OPERATOR` or higher, and never from a row
/// whose principal is cloud, whatever the allow-from-cloud switch says.
pub const CLEAR_ESTOP: &str = "clear-estop";
/// Read the e-stop latch. `CAP_OBSERVE` and role `VIEWER` or higher. FORWARD
/// (no handler yet); classified now.
pub const ESTOP_STATUS: &str = "estop-status";

// ── Bootstrap verbs (self-gating) ────────────────────

/// Physical-possession claim (chassis secret). The ONLY verb admissible on an
/// unclaimed robot.
pub const CLAIM: &str = "claim";
/// Strong-path new pairing (a signed certificate chain, verified offline), or
/// certificate presentation: an owner-account device presents its device
/// certificate chain and is admitted with its own row, with no code and no
/// user step (`owner_certificate_postcard`).
pub const PAIR: &str = "pair";
/// A5: establish access from a DESK-CARRIED, OWNER-SIGNED access grant,
/// verified offline against the robot's own owner. Self-gating (its proof is the
/// owner's signature over the presented grant) — classified bootstrap so a not-yet-
/// paired but TLS-authed desk can present the grant its owner signed to get onto the
/// access list, exactly like `pair`. Requires a CLAIMED robot (there must be an owner
/// to verify against — an unclaimed robot admits only `claim`).
pub const PRESENT_GRANT: &str = "present-grant";
/// CPace fallback pairing — STEP 1: the guest's `msg1` → the robot's `msg2` +
/// responder confirmation tag (consumes one bounded attempt). No durable effect.
pub const CODE_PAIR_START: &str = "code-pair-start";
/// CPace fallback pairing — STEP 2: verify the initiator confirmation tag and
/// persist the code-paired access row (the durable, mutating effect).
pub const CODE_PAIR_FINISH: &str = "code-pair-finish";

/// Owner-only interactive terminal session.
pub const SHELL: &str = "shell";
/// Owner-only command execution session.
pub const EXEC: &str = "exec";
/// Owner-only policy inspection and mutation.
pub const REMOTE_SHELL_POLICY: &str = "remote-shell-policy";

// ── Owner robot settings ─────────────────────────────────────────────────────

/// Read or set the robot's allow-from-cloud switch (`{"allow": bool}` sets it;
/// no argument reads it). Owner only, from a non-cloud device. While OFF,
/// every cloud device of every account is refused on every plane.
pub const CLOUD_ACCESS: &str = "cloud-access";

// Control lease verbs

/// Acquire (or renew, or preempt as owner) the robot's exclusive control lease.
pub const ACQUIRE_LEASE: &str = "acquire-lease";
/// Renew the caller's active control lease before its deadman TTL lapses.
pub const RENEW_LEASE: &str = "renew-lease";
/// Release the caller's active control lease.
pub const RELEASE_LEASE: &str = "release-lease";
/// Read the current control lease holder, fencing token, and expiry.
pub const LEASE_STATUS: &str = "lease-status";
