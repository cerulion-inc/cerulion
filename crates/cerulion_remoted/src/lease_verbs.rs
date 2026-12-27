// SPDX-License-Identifier: AGPL-3.0-only
//! Ops-plane control-lease verbs: `acquire-lease`, `renew-lease`,
//! `release-lease`, and `lease-status`.
//!
//! These verbs expose [`cerud::lease::ControlLease`] over the ops plane using
//! the daemon's shared [`EstopLease`] and trusted [`RemotedClock`]. Caller
//! roles are derived exclusively from the live [`SharedTrust`] access row for
//! the TLS-authenticated device key, never from client-supplied arguments.

use crate::host::ShutdownFlag;
use std::sync::Arc;

use cerud::error::{CerudError, CerudResult};
use cerud::lease::{
    AcquireOutcome, EstopState, LeaseHolder, LeaseRole, LeaseViolation, DEFAULT_OPS_LEASE_TTL_MS,
    MAX_OPS_LEASE_TTL_MS, MIN_OPS_LEASE_TTL_MS,
};
use cerud::transport::CallerIdentity;
use cerud::verbs::VerbHandler;
use cerulion_msgio::text::VerbError;
use cerulion_pairing::format::Role;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::clock::RemotedClock;
use crate::estop_lease::EstopLease;
use crate::trust::SharedTrust;
use crate::verbs;

fn requires_caller(verb: &str) -> CerudError {
    CerudError::Verb(
        VerbError::Usage(format!(
            "verb '{verb}' requires a transport-authenticated caller"
        ))
        .to_classed(),
    )
}

fn usage(verb: &str, detail: impl std::fmt::Display) -> CerudError {
    CerudError::Verb(VerbError::Usage(format!("invalid {verb} args: {detail}")).to_classed())
}

fn authed_device_key(caller: &CallerIdentity, verb: &str) -> CerudResult<[u8; 32]> {
    if !caller.authenticated {
        return Err(requires_caller(verb));
    }
    let bytes = hex::decode(&caller.id).map_err(|_| requires_caller(verb))?;
    bytes.try_into().map_err(|_| requires_caller(verb))
}

fn validate_ttl_ms(verb: &str, ttl_ms: u64) -> CerudResult<u64> {
    if !(MIN_OPS_LEASE_TTL_MS..=MAX_OPS_LEASE_TTL_MS).contains(&ttl_ms) {
        return Err(usage(
            verb,
            format!(
                "`ttl_ms` must be between {MIN_OPS_LEASE_TTL_MS} and {MAX_OPS_LEASE_TTL_MS} (got {ttl_ms})"
            ),
        ));
    }
    Ok(ttl_ms * 1_000_000)
}

fn map_violation(err: LeaseViolation) -> CerudError {
    let prefix = match &err {
        LeaseViolation::NotHolder { .. } => "lease_held",
        LeaseViolation::NoHolder { .. } => "no_lease",
        LeaseViolation::StaleFencingToken { .. } => "stale_fencing_token",
        LeaseViolation::Expired { .. } => "lease_expired",
        LeaseViolation::EstopEngaged { .. } => "estopped",
    };
    CerudError::Lease(format!("{prefix}: {err}"))
}

/// Project a holder's monotonic timestamps onto diagnostic wall-clock
/// timestamps (`acquired_at_ns`, `last_renew_ns`, `expires_at_ns`,
/// `remaining_ms`) so JSON replies remain human-readable while lease age and
/// expiry are driven exclusively by the monotonic clock.
fn diagnostic_wall_timestamps(
    holder: &LeaseHolder,
    mono_now: u64,
    wall_now: u64,
) -> (u64, u64, u64, u64) {
    let acquired_age = mono_now.saturating_sub(holder.acquired_at_ns);
    let renew_age = mono_now.saturating_sub(holder.last_renew_ns);
    let remaining_ns = holder.expires_at_ns().saturating_sub(mono_now);
    (
        wall_now.saturating_sub(acquired_age),
        wall_now.saturating_sub(renew_age),
        wall_now.saturating_add(remaining_ns),
        remaining_ns / 1_000_000,
    )
}

#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct AcquireLeaseArgs {
    ttl_ms: Option<u64>,
    preempt: Option<bool>,
}

/// `acquire-lease`: acquire, renew in place, or (for `OWNER` with
/// `preempt: true`) preempt the robot's exclusive control lease.
pub struct AcquireLeaseVerb {
    lease: EstopLease,
    shared: SharedTrust,
    clock: RemotedClock,
    shutdown: Option<Arc<ShutdownFlag>>,
}

impl AcquireLeaseVerb {
    /// Build `acquire-lease` over the shared control lease, live trust state,
    /// and trusted robot clock.
    pub fn new(lease: EstopLease, shared: SharedTrust, clock: RemotedClock) -> Self {
        Self {
            lease,
            shared,
            clock,
            shutdown: None,
        }
    }

    pub(crate) fn with_shutdown_flag(mut self, shutdown: Arc<ShutdownFlag>) -> Self {
        self.shutdown = Some(shutdown);
        self
    }
}

impl VerbHandler for AcquireLeaseVerb {
    fn name(&self) -> &'static str {
        verbs::ACQUIRE_LEASE
    }

    fn is_mutating(&self) -> bool {
        true
    }

    fn execute(&self, _args: &Value) -> CerudResult<Value> {
        Err(requires_caller(verbs::ACQUIRE_LEASE))
    }

    fn execute_with_caller(&self, caller: &CallerIdentity, args: &Value) -> CerudResult<Value> {
        if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
            return Err(crate::act_verbs::shutdown_refusal(verbs::ACQUIRE_LEASE));
        }
        let device_key = authed_device_key(caller, verbs::ACQUIRE_LEASE)?;
        let parsed: AcquireLeaseArgs = if args.is_null() {
            AcquireLeaseArgs::default()
        } else {
            serde_json::from_value(args.clone()).map_err(|err| usage(verbs::ACQUIRE_LEASE, err))?
        };
        let ttl_ms = parsed.ttl_ms.unwrap_or(DEFAULT_OPS_LEASE_TTL_MS);
        let ttl_ns = validate_ttl_ms(verbs::ACQUIRE_LEASE, ttl_ms)?;
        let allow_preempt = parsed.preempt.unwrap_or(false);

        let (_, _, row) = self.shared.snapshot_row_for_key(&device_key);
        let row_role = row.map(|r| r.scope.role);
        if allow_preempt && row_role != Some(Role::OWNER) {
            return Err(CerudError::Denied {
                caller: caller.id.clone(),
                verb: verbs::ACQUIRE_LEASE.to_string(),
                reason: "preempting a control lease requires OWNER role".to_string(),
            });
        }
        let lease_role = match row_role {
            Some(Role::OWNER) => LeaseRole::Supervisor,
            _ => LeaseRole::Operator,
        };

        let wall_now = self.clock.now_ns();
        let (outcome, holder_opt, mono_now) = self.lease.acquire_control_lease_with_shutdown(
            &caller.id,
            lease_role,
            ttl_ns,
            allow_preempt,
            self.shutdown.as_deref(),
        )?;
        match outcome {
            AcquireOutcome::Granted {
                lease_id,
                fencing_token,
            } => {
                let holder = holder_opt.expect("granted lease has holder");
                let (acquired_at_ns, last_renew_ns, expires_at_ns, remaining_ms) =
                    diagnostic_wall_timestamps(&holder, mono_now, wall_now);
                Ok(json!({
                    "status": "granted",
                    "lease_id": lease_id,
                    "fencing_token": fencing_token,
                    "holder": holder.session,
                    "role": holder.role.as_str(),
                    "acquired_at_ns": acquired_at_ns,
                    "last_renew_ns": last_renew_ns,
                    "expires_at_ns": expires_at_ns,
                    "remaining_ms": remaining_ms,
                    "ttl_ms": holder.ttl_ns / 1_000_000,
                    "preempted": Value::Null,
                }))
            }
            AcquireOutcome::Renewed {
                lease_id,
                fencing_token,
            } => {
                let holder = holder_opt.expect("renewed lease has holder");
                let (acquired_at_ns, last_renew_ns, expires_at_ns, remaining_ms) =
                    diagnostic_wall_timestamps(&holder, mono_now, wall_now);
                Ok(json!({
                    "status": "renewed",
                    "lease_id": lease_id,
                    "fencing_token": fencing_token,
                    "holder": holder.session,
                    "role": holder.role.as_str(),
                    "acquired_at_ns": acquired_at_ns,
                    "last_renew_ns": last_renew_ns,
                    "expires_at_ns": expires_at_ns,
                    "remaining_ms": remaining_ms,
                    "ttl_ms": holder.ttl_ns / 1_000_000,
                    "preempted": Value::Null,
                }))
            }
            AcquireOutcome::Stolen {
                from,
                lease_id,
                fencing_token,
            } => {
                let holder = holder_opt.expect("preempted lease has holder");
                let (acquired_at_ns, last_renew_ns, expires_at_ns, remaining_ms) =
                    diagnostic_wall_timestamps(&holder, mono_now, wall_now);
                tracing::warn!(
                    by = %caller.id,
                    preempted = %from,
                    fencing_token,
                    "cerulion_remoted: control lease preempted by owner"
                );
                Ok(json!({
                    "status": "preempted",
                    "lease_id": lease_id,
                    "fencing_token": fencing_token,
                    "holder": holder.session,
                    "role": holder.role.as_str(),
                    "acquired_at_ns": acquired_at_ns,
                    "last_renew_ns": last_renew_ns,
                    "expires_at_ns": expires_at_ns,
                    "remaining_ms": remaining_ms,
                    "ttl_ms": holder.ttl_ns / 1_000_000,
                    "preempted": from,
                }))
            }
            AcquireOutcome::Busy {
                held_by,
                held_by_role,
                acquired_at_ns,
                expires_at_ns,
                fencing_token,
            } => {
                let wall_acquired =
                    wall_now.saturating_sub(mono_now.saturating_sub(acquired_at_ns));
                let wall_expires = wall_now.saturating_add(expires_at_ns.saturating_sub(mono_now));
                Err(CerudError::Lease(format!(
                    "lease_held: control lease is held by '{held_by}' (role {}, fencing_token \
                     {fencing_token}, acquired_at_ns {wall_acquired}, expires_at_ns {wall_expires})",
                    held_by_role.as_str()
                )))
            }
        }
    }
}

#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct RenewLeaseArgs {
    lease_id: Option<String>,
    fencing_token: Option<u64>,
    ttl_ms: Option<u64>,
}

/// `renew-lease`: extend the caller's active control lease deadline without
/// changing its `lease_id` or `fencing_token`.
pub struct RenewLeaseVerb {
    lease: EstopLease,
    clock: RemotedClock,
    shutdown: Option<Arc<ShutdownFlag>>,
}

impl RenewLeaseVerb {
    /// Build `renew-lease` over the shared control lease and trusted clock.
    pub fn new(lease: EstopLease, clock: RemotedClock) -> Self {
        Self {
            lease,
            clock,
            shutdown: None,
        }
    }

    pub(crate) fn with_shutdown_flag(mut self, shutdown: Arc<ShutdownFlag>) -> Self {
        self.shutdown = Some(shutdown);
        self
    }
}

impl VerbHandler for RenewLeaseVerb {
    fn name(&self) -> &'static str {
        verbs::RENEW_LEASE
    }

    fn is_mutating(&self) -> bool {
        true
    }

    fn execute(&self, _args: &Value) -> CerudResult<Value> {
        Err(requires_caller(verbs::RENEW_LEASE))
    }

    fn execute_with_caller(&self, caller: &CallerIdentity, args: &Value) -> CerudResult<Value> {
        if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
            return Err(crate::act_verbs::shutdown_refusal(verbs::RENEW_LEASE));
        }
        let _ = authed_device_key(caller, verbs::RENEW_LEASE)?;
        let parsed: RenewLeaseArgs = if args.is_null() {
            RenewLeaseArgs::default()
        } else {
            serde_json::from_value(args.clone()).map_err(|err| usage(verbs::RENEW_LEASE, err))?
        };
        let ttl_ns = match parsed.ttl_ms {
            Some(ms) => Some(validate_ttl_ms(verbs::RENEW_LEASE, ms)?),
            None => None,
        };
        let mono_now = self.lease.mono_now_ns();
        let wall_now = self.clock.now_ns();
        let mut guard = self.lease.lock().map_err(|_| {
            CerudError::Lease("lease_error: control lease lock is poisoned".to_string())
        })?;
        if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
            return Err(crate::act_verbs::shutdown_refusal(verbs::RENEW_LEASE));
        }
        // Check supplied fencing_token / lease_id against active lease before renewing.
        if let Some(tok) = parsed.fencing_token {
            match guard.active_holder(mono_now) {
                Some(h) if h.fencing_token != tok => {
                    return Err(map_violation(LeaseViolation::StaleFencingToken {
                        provided: tok,
                        current: h.fencing_token,
                    }));
                }
                None if tok < guard.fencing_token()
                    || (guard.fencing_token() > 0 && tok != guard.fencing_token()) =>
                {
                    return Err(map_violation(LeaseViolation::StaleFencingToken {
                        provided: tok,
                        current: guard.fencing_token(),
                    }));
                }
                _ => {}
            }
        }
        if let Some(ref lid) = parsed.lease_id {
            if let Some(h) = guard.active_holder(mono_now) {
                if h.lease_id != *lid {
                    return Err(CerudError::Lease(format!(
                        "stale_fencing_token: lease_id '{lid}' does not match active lease '{}'",
                        h.lease_id
                    )));
                }
            }
        }
        let holder = guard
            .renew_with_ttl(&caller.id, mono_now, ttl_ns)
            .map_err(map_violation)?;
        let (acquired_at_ns, last_renew_ns, expires_at_ns, remaining_ms) =
            diagnostic_wall_timestamps(&holder, mono_now, wall_now);
        Ok(json!({
            "status": "renewed",
            "lease_id": holder.lease_id,
            "fencing_token": holder.fencing_token,
            "holder": holder.session,
            "role": holder.role.as_str(),
            "acquired_at_ns": acquired_at_ns,
            "last_renew_ns": last_renew_ns,
            "expires_at_ns": expires_at_ns,
            "remaining_ms": remaining_ms,
            "ttl_ms": holder.ttl_ns / 1_000_000,
        }))
    }
}

#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct ReleaseLeaseArgs {
    lease_id: Option<String>,
    fencing_token: Option<u64>,
}

/// `release-lease`: explicitly release the caller's active control lease.
pub struct ReleaseLeaseVerb {
    lease: EstopLease,
    shutdown: Option<Arc<ShutdownFlag>>,
}

impl ReleaseLeaseVerb {
    /// Build `release-lease` over the shared control lease (clock parameter
    /// kept for constructor symmetry with the other lease verbs).
    pub fn new(lease: EstopLease, _clock: RemotedClock) -> Self {
        Self {
            lease,
            shutdown: None,
        }
    }

    pub(crate) fn with_shutdown_flag(mut self, shutdown: Arc<ShutdownFlag>) -> Self {
        self.shutdown = Some(shutdown);
        self
    }
}

impl VerbHandler for ReleaseLeaseVerb {
    fn name(&self) -> &'static str {
        verbs::RELEASE_LEASE
    }

    fn is_mutating(&self) -> bool {
        true
    }

    fn execute(&self, _args: &Value) -> CerudResult<Value> {
        Err(requires_caller(verbs::RELEASE_LEASE))
    }

    fn execute_with_caller(&self, caller: &CallerIdentity, args: &Value) -> CerudResult<Value> {
        if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
            return Err(crate::act_verbs::shutdown_refusal(verbs::RELEASE_LEASE));
        }
        let _ = authed_device_key(caller, verbs::RELEASE_LEASE)?;
        let parsed: ReleaseLeaseArgs = if args.is_null() {
            ReleaseLeaseArgs::default()
        } else {
            serde_json::from_value(args.clone()).map_err(|err| usage(verbs::RELEASE_LEASE, err))?
        };
        let mono_now = self.lease.mono_now_ns();
        let mut guard = self.lease.lock().map_err(|_| {
            CerudError::Lease("lease_error: control lease lock is poisoned".to_string())
        })?;
        if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
            return Err(crate::act_verbs::shutdown_refusal(verbs::RELEASE_LEASE));
        }
        let _ = guard.poll_deadman(mono_now);
        if let Some(tok) = parsed.fencing_token {
            match guard.holder() {
                Some(h) if h.fencing_token != tok => {
                    return Err(map_violation(LeaseViolation::StaleFencingToken {
                        provided: tok,
                        current: h.fencing_token,
                    }));
                }
                None if tok < guard.fencing_token()
                    || (guard.fencing_token() > 0 && tok != guard.fencing_token()) =>
                {
                    return Err(map_violation(LeaseViolation::StaleFencingToken {
                        provided: tok,
                        current: guard.fencing_token(),
                    }));
                }
                _ => {}
            }
        }
        if let Some(ref lid) = parsed.lease_id {
            if let Some(h) = guard.holder() {
                if h.lease_id != *lid {
                    return Err(CerudError::Lease(format!(
                        "stale_fencing_token: lease_id '{lid}' does not match active lease '{}'",
                        h.lease_id
                    )));
                }
            }
        }
        let token = guard.fencing_token();
        guard.release(&caller.id).map_err(map_violation)?;
        Ok(json!({
            "status": "released",
            "released_by": caller.id,
            "fencing_token": token,
        }))
    }
}

#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct LeaseStatusArgs {}

/// `lease-status`: read-only view of the active control lease holder,
/// monotonic fencing token, expiry, and e-stop state.
pub struct LeaseStatusVerb {
    lease: EstopLease,
    clock: RemotedClock,
}

impl LeaseStatusVerb {
    /// Build `lease-status` over the shared control lease and trusted clock.
    pub fn new(lease: EstopLease, clock: RemotedClock) -> Self {
        Self { lease, clock }
    }
}

impl VerbHandler for LeaseStatusVerb {
    fn name(&self) -> &'static str {
        verbs::LEASE_STATUS
    }

    fn is_mutating(&self) -> bool {
        false
    }

    fn execute(&self, args: &Value) -> CerudResult<Value> {
        if !args.is_null() {
            let _: LeaseStatusArgs = serde_json::from_value(args.clone())
                .map_err(|err| usage(verbs::LEASE_STATUS, err))?;
        }
        let mono_now = self.lease.mono_now_ns();
        let wall_now = self.clock.now_ns();
        let mut guard = self.lease.lock().map_err(|_| {
            CerudError::Lease("lease_error: control lease lock is poisoned".to_string())
        })?;
        // Lazily evict any lapsed holder so expired leases cannot linger in
        // memory regardless of wall-clock adjustments.
        let _ = guard.poll_deadman(mono_now);
        let snap = guard.snapshot();
        let active = guard.active_holder(mono_now);
        let (estop_str, estop_by) = match &snap.estop {
            EstopState::Clear => ("clear", Value::Null),
            EstopState::Engaged { by } => ("engaged", Value::String(by.clone())),
        };
        match active {
            Some(h) => {
                let (acquired_at_ns, last_renew_ns, expires_at_ns, remaining_ms) =
                    diagnostic_wall_timestamps(h, mono_now, wall_now);
                Ok(json!({
                    "held": true,
                    "holder": h.session,
                    "role": h.role.as_str(),
                    "lease_id": h.lease_id,
                    "fencing_token": h.fencing_token,
                    "acquired_at_ns": acquired_at_ns,
                    "last_renew_ns": last_renew_ns,
                    "expires_at_ns": expires_at_ns,
                    "remaining_ms": remaining_ms,
                    "ttl_ms": h.ttl_ns / 1_000_000,
                    "deadman_window_ms": snap.deadman_window_ns / 1_000_000,
                    "estop": estop_str,
                    "estop_by": estop_by,
                    "now_ns": wall_now,
                }))
            }
            None => Ok(json!({
                "held": false,
                "holder": Value::Null,
                "role": Value::Null,
                "lease_id": Value::Null,
                "fencing_token": snap.fencing_token,
                "acquired_at_ns": Value::Null,
                "last_renew_ns": Value::Null,
                "expires_at_ns": Value::Null,
                "remaining_ms": Value::Null,
                "ttl_ms": Value::Null,
                "deadman_window_ms": snap.deadman_window_ns / 1_000_000,
                "estop": estop_str,
                "estop_by": estop_by,
                "now_ns": wall_now,
            })),
        }
    }
}
