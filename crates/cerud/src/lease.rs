// SPDX-License-Identifier: AGPL-3.0-only
//! The control-lease / deadman / e-stop state machine (PURE).
//!
//! One actuation lease holder at a time, always visible. A holder must renew
//! within the deadman window or the lease lapses and is freed. A lapse sends
//! no stop to the robot. A higher-role challenger may steal the lease. And e-stop is a
//! PERMISSION FLOOR — **any** paired session may engage it, it is never
//! lease-gated, and it always wins (no actuation while engaged).
//!
//! This module is deterministic: every operation takes an explicit `now_ns`
//! rather than reading a clock, so the whole matrix is oracle-testable.
//!
//! **ROBOT_CONFIRM**: the deadman window and the safe-frame contents are
//! placeholders confirmed on-robot at integration time — see
//! [`crate::constants::LEASE_DEADMAN_WINDOW_MS_ROBOT_CONFIRM`] and
//! [`crate::constants::SAFE_FRAME_DESCRIPTION_ROBOT_CONFIRM`]. `cerud` owns the
//! *permission* floor only; it does not yet emit any actuation.

use crate::constants::{
    LEASE_DEADMAN_WINDOW_MS_ROBOT_CONFIRM, SAFE_FRAME_DESCRIPTION_ROBOT_CONFIRM,
};

/// Minimum configurable control-lease TTL for remote ops verbs (100 ms).
pub const MIN_OPS_LEASE_TTL_MS: u64 = 100;

/// Default control-lease TTL for remote ops verbs (30 s).
pub const DEFAULT_OPS_LEASE_TTL_MS: u64 = 30_000;

/// Maximum configurable control-lease TTL for remote ops verbs (5 minutes).
pub const MAX_OPS_LEASE_TTL_MS: u64 = 300_000;

/// Maximum configurable control-lease TTL in nanoseconds (5 minutes).
pub const MAX_LEASE_TTL_NS: u64 = MAX_OPS_LEASE_TTL_MS * 1_000_000;

/// A lease-holding role. Steal-by-role uses [`LeaseRole::rank`]: a strictly
/// higher rank may steal from a lower one; equal ranks may not steal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeaseRole {
    /// A normal operator (teleop / app-driven control).
    Operator,
    /// A supervisor (may steal from an operator).
    Supervisor,
    /// A safety authority (may steal from anyone).
    Safety,
}

impl LeaseRole {
    /// The steal-precedence rank (higher wins).
    pub fn rank(&self) -> u8 {
        match self {
            LeaseRole::Operator => 1,
            LeaseRole::Supervisor => 2,
            LeaseRole::Safety => 3,
        }
    }

    /// Stable lowercase role name for JSON replies and diagnostics.
    pub fn as_str(&self) -> &'static str {
        match self {
            LeaseRole::Operator => "operator",
            LeaseRole::Supervisor => "supervisor",
            LeaseRole::Safety => "safety",
        }
    }
}

/// The current lease holder.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LeaseHolder {
    /// Unique identifier for this granted lease instance.
    pub lease_id: String,
    /// Monotonic fencing token issued when this lease was granted or stolen.
    pub fencing_token: u64,
    /// The holding session identity.
    pub session: String,
    /// The holder's role.
    pub role: LeaseRole,
    /// When the lease was first acquired (ns).
    pub acquired_at_ns: u64,
    /// When the holder last renewed (ns). The deadman measures from here.
    pub last_renew_ns: u64,
    /// Effective deadman TTL window for this lease (ns).
    pub ttl_ns: u64,
}

impl LeaseHolder {
    /// Timestamp (ns) after which this lease lapses if not renewed.
    pub fn expires_at_ns(&self) -> u64 {
        self.last_renew_ns.saturating_add(self.ttl_ns)
    }

    /// Whether this lease has lapsed at `now_ns` (strictly past `ttl_ns`).
    pub fn is_expired(&self, now_ns: u64) -> bool {
        now_ns.saturating_sub(self.last_renew_ns) > self.ttl_ns
    }
}

/// The e-stop permission floor state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EstopState {
    /// Not engaged; actuation permitted (subject to a live lease).
    Clear,
    /// Engaged by `by`; no actuation until cleared.
    Engaged { by: String },
}

/// A placeholder description reported with a deadman or e-stop result (its
/// contents are ROBOT_CONFIRM). Nothing publishes it to the robot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SafeFrame {
    /// A human-readable description (ROBOT_CONFIRM placeholder).
    pub description: &'static str,
}

impl SafeFrame {
    /// The placeholder safe frame.
    pub fn placeholder() -> Self {
        SafeFrame {
            description: SAFE_FRAME_DESCRIPTION_ROBOT_CONFIRM,
        }
    }
}

/// The outcome of a [`ControlLease::acquire`] or [`ControlLease::acquire_with_ttl`] call.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AcquireOutcome {
    /// The lease was free (or the prior holder had lapsed) and is now held by
    /// the caller under a newly minted monotonic `fencing_token`.
    Granted {
        lease_id: String,
        fencing_token: u64,
    },
    /// The caller already held the active lease; the acquire renewed it in
    /// place while keeping the same `lease_id` and `fencing_token`.
    Renewed {
        lease_id: String,
        fencing_token: u64,
    },
    /// The caller's role outranked the holder and preempted the lease under a
    /// newly minted monotonic `fencing_token`; `from` names the displaced party.
    Stolen {
        from: String,
        lease_id: String,
        fencing_token: u64,
    },
    /// The lease is actively held by another party that was not preempted; the
    /// caller is refused and state is unchanged.
    Busy {
        held_by: String,
        held_by_role: LeaseRole,
        acquired_at_ns: u64,
        expires_at_ns: u64,
        fencing_token: u64,
    },
}

/// The event a [`ControlLease::poll_deadman`] may emit.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeadmanFired {
    /// The session whose missed renewal tripped the deadman.
    pub lapsed_session: String,
    /// The placeholder safe frame description reported with the event.
    pub safe_frame: SafeFrame,
}

/// An observable snapshot of the lease state (Principle #3: the holder is
/// always visible, independent of execution).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LeaseSnapshot {
    pub holder: Option<LeaseHolder>,
    pub estop: EstopState,
    pub deadman_window_ns: u64,
    /// Highest monotonic fencing token issued so far (0 before any grant).
    pub fencing_token: u64,
}

/// The pure control-lease / deadman / e-stop state machine.
#[derive(Debug, Clone)]
pub struct ControlLease {
    holder: Option<LeaseHolder>,
    estop: EstopState,
    deadman_window_ns: u64,
    fencing_token: u64,
}

impl ControlLease {
    /// A fresh lease with the given deadman window (ns).
    pub fn new(deadman_window_ns: u64) -> Self {
        ControlLease::with_initial_fencing_token(deadman_window_ns, 0)
    }

    /// A fresh lease with the given deadman window (ns) and an initial
    /// persisted monotonic fencing-token floor (so restarting the daemon
    /// never mints a token at or below one already accepted downstream).
    pub fn with_initial_fencing_token(deadman_window_ns: u64, initial_fencing_token: u64) -> Self {
        ControlLease {
            holder: None,
            estop: EstopState::Clear,
            deadman_window_ns,
            fencing_token: initial_fencing_token,
        }
    }

    /// A fresh lease using the ROBOT_CONFIRM default window.
    pub fn with_default_window() -> Self {
        ControlLease::new(LEASE_DEADMAN_WINDOW_MS_ROBOT_CONFIRM * 1_000_000)
    }

    /// A fresh lease using the ROBOT_CONFIRM default window and an initial
    /// persisted monotonic fencing-token floor.
    pub fn with_default_window_and_token(initial_fencing_token: u64) -> Self {
        ControlLease::with_initial_fencing_token(
            LEASE_DEADMAN_WINDOW_MS_ROBOT_CONFIRM * 1_000_000,
            initial_fencing_token,
        )
    }

    /// Raise the monotonic fencing-token floor to at least `floor` without
    /// altering any active holder. Used on startup when restoring a persisted
    /// fencing counter from disk.
    pub fn set_fencing_token_floor(&mut self, floor: u64) {
        self.fencing_token = self.fencing_token.max(floor);
    }

    /// Mint the next monotonic fencing token and deterministic lease id.
    fn next_grant(&mut self) -> (String, u64) {
        self.fencing_token = self.fencing_token.saturating_add(1);
        let token = self.fencing_token;
        (format!("lease-{token}"), token)
    }

    /// Effective TTL clamped to [`MAX_LEASE_TTL_NS`] when an override is given.
    fn effective_ttl(&self, ttl_ns: Option<u64>) -> u64 {
        match ttl_ns {
            Some(ns) => ns.clamp(1, MAX_LEASE_TTL_NS),
            None => self.deadman_window_ns,
        }
    }

    /// Acquire (or renew, or steal) the lease using the default deadman window
    /// and role-based preemption enabled.
    ///
    /// - Free (or prior holder lapsed) -> `Granted` (bumps `fencing_token`).
    /// - Held by the caller (live) -> `Renewed` (keeps `lease_id`, `fencing_token`,
    ///   and stored `role` unchanged; bumps `last_renew_ns`).
    /// - Held by a strictly-lower role (live) -> `Stolen` (bumps `fencing_token`).
    /// - Held by an equal-or-higher role (live) -> `Busy` (state unchanged).
    ///
    /// **No self-escalation (security).** A same-session re-acquire NEVER changes
    /// the holder's stored `role`, even if the call carries a higher (or lower)
    /// `role`. Role is fixed at grant/steal time; the only ways it can change are
    /// a fresh acquire *after releasing* (a new grant) or a steal by a
    /// strictly-higher **different** session. This lease is a pure state machine
    /// with no authorization context, so it must never be an escalation vector: a
    /// session that already holds the lease cannot silently raise its own
    /// steal-precedence (or any role-gated outcome such as `may_actuate`) by
    /// re-acquiring with a higher role. Caller-role authorization lives in the
    /// ops-server / authorizer, not here.
    pub fn acquire(&mut self, session: &str, role: LeaseRole, now_ns: u64) -> AcquireOutcome {
        self.acquire_with_ttl(session, role, now_ns, None, true)
    }

    /// Acquire (or renew, or optionally preempt) the lease with an optional
    /// per-lease TTL override (`ttl_ns`, clamped to `1..=MAX_LEASE_TTL_NS`).
    ///
    /// When `allow_preempt` is `false`, a strictly higher role still receives
    /// [`AcquireOutcome::Busy`] instead of displacing an active holder.
    /// If the existing holder has already lapsed at `now_ns`, it is cleared and
    /// the caller receives a fresh [`AcquireOutcome::Granted`] with a bumped
    /// monotonic `fencing_token`.
    pub fn acquire_with_ttl(
        &mut self,
        session: &str,
        role: LeaseRole,
        now_ns: u64,
        ttl_ns: Option<u64>,
        allow_preempt: bool,
    ) -> AcquireOutcome {
        if self.holder.as_ref().is_some_and(|h| h.is_expired(now_ns)) {
            self.holder = None;
        }
        let ttl = self.effective_ttl(ttl_ns);
        match &self.holder {
            None => {
                let (lease_id, fencing_token) = self.next_grant();
                self.holder = Some(LeaseHolder {
                    lease_id: lease_id.clone(),
                    fencing_token,
                    session: session.to_string(),
                    role,
                    acquired_at_ns: now_ns,
                    last_renew_ns: now_ns,
                    ttl_ns: ttl,
                });
                AcquireOutcome::Granted {
                    lease_id,
                    fencing_token,
                }
            }
            Some(h) if h.session == session => {
                // RENEW in place: keep the EXISTING role (no self-escalation),
                // lease_id, fencing_token, and original acquire time; only bump
                // the deadman clock (and optional TTL override).
                let lease_id = h.lease_id.clone();
                let fencing_token = h.fencing_token;
                let acquired_at = h.acquired_at_ns;
                let existing_role = h.role;
                let new_ttl = match ttl_ns {
                    Some(_) => ttl,
                    None => h.ttl_ns,
                };
                self.holder = Some(LeaseHolder {
                    lease_id: lease_id.clone(),
                    fencing_token,
                    session: session.to_string(),
                    role: existing_role,
                    acquired_at_ns: acquired_at,
                    last_renew_ns: now_ns,
                    ttl_ns: new_ttl,
                });
                AcquireOutcome::Renewed {
                    lease_id,
                    fencing_token,
                }
            }
            Some(h) if allow_preempt && role.rank() > h.role.rank() => {
                let from = h.session.clone();
                let (lease_id, fencing_token) = self.next_grant();
                self.holder = Some(LeaseHolder {
                    lease_id: lease_id.clone(),
                    fencing_token,
                    session: session.to_string(),
                    role,
                    acquired_at_ns: now_ns,
                    last_renew_ns: now_ns,
                    ttl_ns: ttl,
                });
                AcquireOutcome::Stolen {
                    from,
                    lease_id,
                    fencing_token,
                }
            }
            Some(h) => AcquireOutcome::Busy {
                held_by: h.session.clone(),
                held_by_role: h.role,
                acquired_at_ns: h.acquired_at_ns,
                expires_at_ns: h.expires_at_ns(),
                fencing_token: h.fencing_token,
            },
        }
    }

    /// Renew the lease. Only the current active (non-lapsed) holder may renew;
    /// anyone else (or a lapsed holder) gets an error, never a silent no-op.
    pub fn renew(&mut self, session: &str, now_ns: u64) -> Result<(), LeaseViolation> {
        self.renew_with_ttl(session, now_ns, None).map(|_| ())
    }

    /// Renew the active lease, optionally updating its TTL (clamped to
    /// `1..=MAX_LEASE_TTL_NS`), returning the updated [`LeaseHolder`].
    pub fn renew_with_ttl(
        &mut self,
        session: &str,
        now_ns: u64,
        ttl_ns: Option<u64>,
    ) -> Result<LeaseHolder, LeaseViolation> {
        let expired = self.holder.as_ref().and_then(|h| {
            h.is_expired(now_ns)
                .then(|| (h.session.clone(), h.expires_at_ns()))
        });
        if let Some((holder, expired_at_ns)) = expired {
            self.holder = None;
            return Err(LeaseViolation::Expired {
                holder,
                expired_at_ns,
            });
        }
        let override_ttl = ttl_ns.map(|ns| ns.clamp(1, MAX_LEASE_TTL_NS));
        match &mut self.holder {
            Some(h) if h.session == session => {
                h.last_renew_ns = now_ns;
                if let Some(ttl) = override_ttl {
                    h.ttl_ns = ttl;
                }
                Ok(h.clone())
            }
            Some(h) => Err(LeaseViolation::NotHolder {
                caller: session.to_string(),
                held_by: h.session.clone(),
            }),
            None => Err(LeaseViolation::NoHolder {
                caller: session.to_string(),
            }),
        }
    }

    /// Release the lease. Only the current holder may release.
    pub fn release(&mut self, session: &str) -> Result<(), LeaseViolation> {
        match &self.holder {
            Some(h) if h.session == session => {
                self.holder = None;
                Ok(())
            }
            Some(h) => Err(LeaseViolation::NotHolder {
                caller: session.to_string(),
                held_by: h.session.clone(),
            }),
            None => Err(LeaseViolation::NoHolder {
                caller: session.to_string(),
            }),
        }
    }

    /// Validate that `session` is permitted to act under `fencing_token` at
    /// `now_ns`:
    ///
    /// 1. E-stop must be clear (e-stop always wins).
    /// 2. A live (non-lapsed) holder must exist.
    /// 3. `fencing_token` must equal the active holder's `fencing_token`
    ///    (rejecting stale or mismatched tokens with
    ///    [`LeaseViolation::StaleFencingToken`]).
    /// 4. The active holder's `session` must equal `session`.
    pub fn validate_fencing_token(
        &self,
        session: &str,
        fencing_token: u64,
        now_ns: u64,
    ) -> Result<(), LeaseViolation> {
        if let EstopState::Engaged { by } = &self.estop {
            return Err(LeaseViolation::EstopEngaged { by: by.clone() });
        }
        match &self.holder {
            None => {
                if fencing_token < self.fencing_token
                    || (self.fencing_token > 0 && fencing_token != self.fencing_token)
                {
                    Err(LeaseViolation::StaleFencingToken {
                        provided: fencing_token,
                        current: self.fencing_token,
                    })
                } else {
                    Err(LeaseViolation::NoHolder {
                        caller: session.to_string(),
                    })
                }
            }
            Some(h) if h.is_expired(now_ns) => {
                if fencing_token != h.fencing_token {
                    Err(LeaseViolation::StaleFencingToken {
                        provided: fencing_token,
                        current: self.fencing_token,
                    })
                } else {
                    Err(LeaseViolation::Expired {
                        holder: h.session.clone(),
                        expired_at_ns: h.expires_at_ns(),
                    })
                }
            }
            Some(h) => {
                if fencing_token != h.fencing_token {
                    return Err(LeaseViolation::StaleFencingToken {
                        provided: fencing_token,
                        current: h.fencing_token,
                    });
                }
                if h.session != session {
                    return Err(LeaseViolation::NotHolder {
                        caller: session.to_string(),
                        held_by: h.session.clone(),
                    });
                }
                Ok(())
            }
        }
    }

    /// Poll the deadman. If a holder exists and has not renewed within its
    /// TTL window, the deadman fires: the lease is dropped and the event
    /// carries the placeholder safe frame description. Nothing acts on the
    /// event to stop the robot. A second poll returns `None` (it already fired).
    pub fn poll_deadman(&mut self, now_ns: u64) -> Option<DeadmanFired> {
        let fired = self.holder.as_ref().is_some_and(|h| h.is_expired(now_ns));
        if fired {
            let lapsed_session = self.holder.take().map(|h| h.session).unwrap_or_default();
            Some(DeadmanFired {
                lapsed_session,
                safe_frame: SafeFrame::placeholder(),
            })
        } else {
            None
        }
    }

    /// Engage e-stop. The PERMISSION FLOOR: any session may engage it, it is
    /// never lease-gated, and it always wins. Idempotent (re-engaging keeps
    /// the original engager). Returns a placeholder safe frame; nothing
    /// enforces it.
    pub fn engage_estop(&mut self, session: &str) -> SafeFrame {
        if let EstopState::Clear = self.estop {
            self.estop = EstopState::Engaged {
                by: session.to_string(),
            };
        }
        SafeFrame::placeholder()
    }

    /// Clear e-stop, returning to normal (subject to a live lease). Any paired
    /// session may clear it in this skeleton; a stricter clear policy (only
    /// the engager / a safety role) is not implemented.
    pub fn clear_estop(&mut self) {
        self.estop = EstopState::Clear;
    }

    /// Whether actuation is permitted RIGHT NOW: a live (unexpired) holder AND
    /// e-stop clear. E-stop always dominates: an engaged e-stop forbids
    /// actuation regardless of the lease.
    pub fn may_actuate(&self, now_ns: u64) -> bool {
        if !matches!(self.estop, EstopState::Clear) {
            return false;
        }
        self.active_holder(now_ns).is_some()
    }

    /// The current e-stop state.
    pub fn estop(&self) -> &EstopState {
        &self.estop
    }

    /// The current holder, if any (regardless of expiry; use
    /// [`ControlLease::active_holder`] for expiry-checked reads).
    pub fn holder(&self) -> Option<&LeaseHolder> {
        self.holder.as_ref()
    }

    /// The current holder if and only if it has not lapsed at `now_ns`.
    pub fn active_holder(&self, now_ns: u64) -> Option<&LeaseHolder> {
        self.holder.as_ref().filter(|h| !h.is_expired(now_ns))
    }

    /// Highest monotonic fencing token issued so far (0 before any grant).
    pub fn fencing_token(&self) -> u64 {
        self.fencing_token
    }

    /// An observable snapshot.
    pub fn snapshot(&self) -> LeaseSnapshot {
        LeaseSnapshot {
            holder: self.holder.clone(),
            estop: self.estop.clone(),
            deadman_window_ns: self.deadman_window_ns,
            fencing_token: self.fencing_token,
        }
    }
}

/// A lease operation was attempted by a party not entitled to it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LeaseViolation {
    /// The caller is not the holder (someone else holds it).
    NotHolder { caller: String, held_by: String },
    /// There is no holder to operate on.
    NoHolder { caller: String },
    /// The supplied fencing token does not match the current active token.
    StaleFencingToken { provided: u64, current: u64 },
    /// The lease lapsed past its deadman TTL without renewal.
    Expired { holder: String, expired_at_ns: u64 },
    /// The robot's e-stop is engaged, overriding any control lease.
    EstopEngaged { by: String },
}

impl std::fmt::Display for LeaseViolation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            LeaseViolation::NotHolder { caller, held_by } => write!(
                f,
                "session '{caller}' is not the lease holder (held by '{held_by}')"
            ),
            LeaseViolation::NoHolder { caller } => {
                write!(f, "session '{caller}' operated on a lease with no holder")
            }
            LeaseViolation::StaleFencingToken { provided, current } => write!(
                f,
                "stale fencing token {provided} (current fencing token is {current})"
            ),
            LeaseViolation::Expired {
                holder,
                expired_at_ns,
            } => write!(f, "lease held by '{holder}' expired at {expired_at_ns} ns"),
            LeaseViolation::EstopEngaged { by } => {
                write!(f, "e-stop is engaged by '{by}'")
            }
        }
    }
}

impl std::error::Error for LeaseViolation {}
