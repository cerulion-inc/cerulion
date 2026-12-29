// SPDX-License-Identifier: AGPL-3.0-only
//! Control-lease / deadman / e-stop state-machine matrix.

use cerud::constants::LEASE_DEADMAN_WINDOW_MS_ROBOT_CONFIRM;
use cerud::lease::{
    AcquireOutcome, ControlLease, EstopState, LeaseRole, LeaseViolation, MAX_LEASE_TTL_NS,
};

const WINDOW: u64 = 1_000; // 1000 ns window for deterministic tests

#[test]
fn acquire_free_grants_and_holder_is_visible() {
    let mut lease = ControlLease::new(WINDOW);
    assert_eq!(lease.fencing_token(), 0);
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(lease.fencing_token(), 1);
    let holder = lease.holder().expect("holder is visible");
    assert_eq!(holder.session, "op-1");
    assert_eq!(holder.role, LeaseRole::Operator);
    assert_eq!(holder.lease_id, "lease-1");
    assert_eq!(holder.fencing_token, 1);
    assert_eq!(holder.expires_at_ns(), WINDOW);
    // Snapshot exposes the same, independent of execution (Principle #3).
    let snap = lease.snapshot();
    assert_eq!(snap.fencing_token, 1);
    assert_eq!(snap.holder.unwrap().session, "op-1");
    assert_eq!(snap.estop, EstopState::Clear);
}

#[test]
fn same_session_reacquire_renews_with_same_fencing_token() {
    let mut lease = ControlLease::new(WINDOW);
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Operator, 500),
        AcquireOutcome::Renewed {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    let holder = lease.holder().unwrap();
    assert_eq!(holder.last_renew_ns, 500);
    assert_eq!(holder.fencing_token, 1);
    assert_eq!(lease.fencing_token(), 1);
}

#[test]
fn same_session_reacquire_cannot_change_role() {
    // SECURITY: a same-session re-acquire RENEWS but must NEVER change the
    // holder's stored role: a session that already holds the lease cannot
    // silently escalate its own steal-precedence / role-gated outcomes by
    // re-acquiring with a higher role, nor de-escalate by re-acquiring lower.
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire("op-1", LeaseRole::Operator, 0);

    // Re-acquire carrying a HIGHER role -> Renewed, same token, role stays Operator.
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Safety, 100),
        AcquireOutcome::Renewed {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(
        lease.holder().unwrap().role,
        LeaseRole::Operator,
        "a same-session re-acquire must NOT escalate the stored role"
    );
    // The renew still bumped the deadman clock (the legitimate effect).
    assert_eq!(lease.holder().unwrap().last_renew_ns, 100);

    // Now hold as Supervisor (via a clean release + fresh grant) and re-acquire
    // with a LOWER role -> role stays Supervisor (no de-escalation either).
    lease.release("op-1").unwrap();
    assert_eq!(
        lease.acquire("sup-1", LeaseRole::Supervisor, 200),
        AcquireOutcome::Granted {
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    assert_eq!(
        lease.acquire("sup-1", LeaseRole::Operator, 300),
        AcquireOutcome::Renewed {
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    assert_eq!(
        lease.holder().unwrap().role,
        LeaseRole::Supervisor,
        "a same-session re-acquire must NOT lower the stored role"
    );

    // The steal path (strictly-higher DIFFERENT session) is unaffected: a Safety
    // challenger still steals from the Supervisor holder and bumps fencing_token.
    assert_eq!(
        lease.acquire("safety-1", LeaseRole::Safety, 400),
        AcquireOutcome::Stolen {
            from: "sup-1".to_string(),
            lease_id: "lease-3".to_string(),
            fencing_token: 3,
        }
    );
    assert_eq!(lease.holder().unwrap().role, LeaseRole::Safety);
    assert_eq!(lease.holder().unwrap().fencing_token, 3);
}

#[test]
fn steal_by_role_matrix() {
    // A strictly HIGHER role steals and bumps the monotonic fencing token.
    let mut lease = ControlLease::new(WINDOW);
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(
        lease.acquire("sup-1", LeaseRole::Supervisor, 10),
        AcquireOutcome::Stolen {
            from: "op-1".to_string(),
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    assert_eq!(lease.holder().unwrap().session, "sup-1");

    // Safety steals from a Supervisor.
    assert_eq!(
        lease.acquire("safety-1", LeaseRole::Safety, 20),
        AcquireOutcome::Stolen {
            from: "sup-1".to_string(),
            lease_id: "lease-3".to_string(),
            fencing_token: 3,
        }
    );

    // An EQUAL role cannot steal -> Busy, holder and fencing token unchanged.
    assert_eq!(
        lease.acquire("safety-2", LeaseRole::Safety, 30),
        AcquireOutcome::Busy {
            held_by: "safety-1".to_string(),
            held_by_role: LeaseRole::Safety,
            acquired_at_ns: 20,
            expires_at_ns: 20 + WINDOW,
            fencing_token: 3,
        }
    );
    assert_eq!(lease.holder().unwrap().session, "safety-1");
    assert_eq!(lease.fencing_token(), 3);

    // A LOWER role cannot steal -> Busy.
    assert_eq!(
        lease.acquire("op-2", LeaseRole::Operator, 40),
        AcquireOutcome::Busy {
            held_by: "safety-1".to_string(),
            held_by_role: LeaseRole::Safety,
            acquired_at_ns: 20,
            expires_at_ns: 20 + WINDOW,
            fencing_token: 3,
        }
    );
}

#[test]
fn renew_and_release_require_holding() {
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire("op-1", LeaseRole::Operator, 0);

    // A non-holder cannot renew.
    assert_eq!(
        lease.renew("intruder", 100),
        Err(LeaseViolation::NotHolder {
            caller: "intruder".to_string(),
            held_by: "op-1".to_string()
        })
    );
    // The holder can, keeping its fencing token unchanged.
    lease.renew("op-1", 100).unwrap();
    assert_eq!(lease.holder().unwrap().fencing_token, 1);

    // A non-holder cannot release.
    assert!(matches!(
        lease.release("intruder"),
        Err(LeaseViolation::NotHolder { .. })
    ));
    // The holder can.
    lease.release("op-1").unwrap();
    assert!(lease.holder().is_none());

    // Operating on an empty lease is a NoHolder violation, never a silent no-op.
    assert_eq!(
        lease.renew("op-1", 200),
        Err(LeaseViolation::NoHolder {
            caller: "op-1".to_string()
        })
    );
}

#[test]
fn deadman_fires_once_when_the_holder_lapses() {
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire("op-1", LeaseRole::Operator, 0);

    // Within the window: no deadman.
    assert!(lease.poll_deadman(WINDOW).is_none());
    assert!(lease.holder().is_some());

    // Past the window: the deadman fires, drops the holder, enters safe frame.
    let fired = lease.poll_deadman(WINDOW + 1).expect("deadman fires");
    assert_eq!(fired.lapsed_session, "op-1");
    assert!(!fired.safe_frame.description.is_empty());
    assert!(lease.holder().is_none(), "lease dropped after deadman");

    // A second poll does NOT re-fire (already fired).
    assert!(lease.poll_deadman(WINDOW + 100).is_none());
}

#[test]
fn renewing_keeps_the_deadman_at_bay() {
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire("op-1", LeaseRole::Operator, 0);
    // Renew just before expiry resets the deadman clock.
    lease.renew("op-1", WINDOW).unwrap();
    assert!(lease.poll_deadman(WINDOW + WINDOW).is_none());
    // Only after a fresh window of silence does it fire.
    assert!(lease.poll_deadman(WINDOW + WINDOW + 1).is_some());
}

#[test]
fn may_actuate_requires_live_holder_and_clear_estop() {
    let mut lease = ControlLease::new(WINDOW);
    // No holder -> no actuation.
    assert!(!lease.may_actuate(0));

    lease.acquire("op-1", LeaseRole::Operator, 0);
    assert!(lease.may_actuate(WINDOW)); // live holder, e-stop clear
    assert!(!lease.may_actuate(WINDOW + 1)); // holder lapsed -> no actuation
}

#[test]
fn estop_always_wins_and_any_session_may_engage() {
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire("op-1", LeaseRole::Operator, 0);
    assert!(lease.may_actuate(0));

    // ANY session (not the lease holder, no role gate) may engage e-stop.
    let safe = lease.engage_estop("bystander-42");
    assert!(!safe.description.is_empty());
    assert_eq!(
        lease.estop(),
        &EstopState::Engaged {
            by: "bystander-42".to_string()
        }
    );

    // E-stop dominates: no actuation even with a perfectly live lease.
    assert!(!lease.may_actuate(0));

    // Re-engaging is idempotent (keeps the original engager).
    lease.engage_estop("someone-else");
    assert_eq!(
        lease.estop(),
        &EstopState::Engaged {
            by: "bystander-42".to_string()
        }
    );

    // Clearing returns to normal: the lease is still held, so actuation
    // resumes (within the deadman window).
    lease.clear_estop();
    assert_eq!(lease.estop(), &EstopState::Clear);
    assert!(lease.may_actuate(0));
}

#[test]
fn default_window_uses_the_robot_confirm_placeholder() {
    let lease = ControlLease::with_default_window();
    assert_eq!(
        lease.snapshot().deadman_window_ns,
        LEASE_DEADMAN_WINDOW_MS_ROBOT_CONFIRM * 1_000_000
    );
}

#[test]
fn lease_role_rank_ordering() {
    assert!(LeaseRole::Supervisor.rank() > LeaseRole::Operator.rank());
    assert!(LeaseRole::Safety.rank() > LeaseRole::Supervisor.rank());
}

#[test]
fn initial_fencing_token_floor_prevents_restart_regression() {
    let mut lease = ControlLease::with_initial_fencing_token(WINDOW, 7);
    assert_eq!(lease.fencing_token(), 7);
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-8".to_string(),
            fencing_token: 8,
        }
    );
    lease.set_fencing_token_floor(3);
    assert_eq!(lease.fencing_token(), 8);
    lease.set_fencing_token_floor(15);
    assert_eq!(lease.fencing_token(), 15);
    lease.release("op-1").unwrap();
    assert_eq!(
        lease.acquire("op-2", LeaseRole::Operator, 10),
        AcquireOutcome::Granted {
            lease_id: "lease-16".to_string(),
            fencing_token: 16,
        }
    );
}

#[test]
fn lease_is_reacquirable_after_a_deadman_drop_with_bumped_fencing_token() {
    let mut lease = ControlLease::new(WINDOW);
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    // The holder lapses -> deadman drops the lease.
    assert!(lease.poll_deadman(WINDOW + 1).is_some());
    assert!(lease.holder().is_none());
    // A fresh acquire after the drop is a clean grant with token 2 (not Busy).
    assert_eq!(
        lease.acquire("op-2", LeaseRole::Operator, WINDOW + 2),
        AcquireOutcome::Granted {
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    assert_eq!(lease.holder().unwrap().session, "op-2");
    assert!(lease.may_actuate(WINDOW + 2));
}

#[test]
fn lease_ops_still_function_while_estop_engaged_but_actuation_stays_blocked() {
    let mut lease = ControlLease::new(WINDOW);
    lease.engage_estop("safety-op");
    // take/steal/renew/release all continue to work under an engaged e-stop:
    // the lease bookkeeping is orthogonal to the permission floor.
    assert_eq!(
        lease.acquire("op-1", LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(
        lease.acquire("sup-1", LeaseRole::Supervisor, 1),
        AcquireOutcome::Stolen {
            from: "op-1".to_string(),
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    lease.renew("sup-1", 2).unwrap();
    // ...but e-stop ALWAYS wins: no actuation regardless of the live lease.
    assert!(!lease.may_actuate(2));
    lease.release("sup-1").unwrap();
    assert!(lease.holder().is_none());
    // Still no actuation (e-stop engaged AND no holder).
    assert!(!lease.may_actuate(3));

    // Clearing e-stop with no holder still yields no actuation.
    lease.clear_estop();
    assert!(!lease.may_actuate(3));
}

#[test]
fn session_token_reconnect_within_the_deadman_window_renews_the_same_lease() {
    const TOKEN: &str = "pairing-session-7f3a";
    let mut lease = ControlLease::new(WINDOW);

    assert_eq!(
        lease.acquire(TOKEN, LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );

    let within = WINDOW;
    assert_eq!(
        lease.acquire(TOKEN, LeaseRole::Operator, within),
        AcquireOutcome::Renewed {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    let holder = lease.holder().expect("holder survives the reconnect");
    assert_eq!(holder.session, TOKEN);
    assert_eq!(holder.acquired_at_ns, 0);
    assert_eq!(holder.last_renew_ns, within);
    assert_eq!(holder.fencing_token, 1);
    assert!(lease.may_actuate(within));

    // A reconnect AFTER the window is a FRESH grant with a bumped fencing token.
    let mut lapsed = ControlLease::new(WINDOW);
    lapsed.acquire(TOKEN, LeaseRole::Operator, 0);
    assert!(lapsed.poll_deadman(WINDOW + 1).is_some());
    assert!(lapsed.holder().is_none());
    assert_eq!(
        lapsed.acquire(TOKEN, LeaseRole::Operator, WINDOW + 2),
        AcquireOutcome::Granted {
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        },
        "a post-window reconnect is a fresh grant, not a renew"
    );
}

#[test]
fn a_different_session_token_cannot_renew_anothers_lease_on_reconnect() {
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire("token-A", LeaseRole::Operator, 0);
    assert_eq!(
        lease.acquire("token-B", LeaseRole::Operator, 10),
        AcquireOutcome::Busy {
            held_by: "token-A".to_string(),
            held_by_role: LeaseRole::Operator,
            acquired_at_ns: 0,
            expires_at_ns: WINDOW,
            fencing_token: 1,
        }
    );
    assert_eq!(
        lease.acquire("token-A", LeaseRole::Operator, 20),
        AcquireOutcome::Renewed {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(lease.holder().unwrap().session, "token-A");
}

#[test]
fn estop_state_persists_across_a_reconnect_and_a_different_token_cannot_take_the_floor() {
    const TOKEN_A: &str = "pairing-session-A";
    const TOKEN_B: &str = "pairing-session-B";
    let mut lease = ControlLease::new(WINDOW);

    let safe = lease.engage_estop(TOKEN_A);
    assert!(!safe.description.is_empty());
    assert_eq!(
        lease.estop(),
        &EstopState::Engaged {
            by: TOKEN_A.to_string()
        }
    );

    lease.engage_estop(TOKEN_A);
    assert_eq!(
        lease.estop(),
        &EstopState::Engaged {
            by: TOKEN_A.to_string()
        }
    );

    lease.engage_estop(TOKEN_B);
    assert_eq!(
        lease.estop(),
        &EstopState::Engaged {
            by: TOKEN_A.to_string()
        }
    );

    assert!(!lease.may_actuate(0));
    lease.clear_estop();
    assert_eq!(lease.estop(), &EstopState::Clear);
}

#[test]
fn estop_survives_actuation_lease_churn_until_explicitly_cleared() {
    const TOKEN: &str = "op-token";
    let mut lease = ControlLease::new(WINDOW);

    lease.engage_estop("safety-observer");
    assert_eq!(
        lease.acquire(TOKEN, LeaseRole::Operator, 0),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert!(!lease.may_actuate(0));
    assert_eq!(
        lease.acquire(TOKEN, LeaseRole::Operator, WINDOW),
        AcquireOutcome::Renewed {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert!(!lease.may_actuate(WINDOW));
    assert_eq!(
        lease.acquire("sup", LeaseRole::Supervisor, WINDOW + 1),
        AcquireOutcome::Stolen {
            from: TOKEN.to_string(),
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    assert!(!lease.may_actuate(WINDOW + 1));
    assert!(lease.poll_deadman(WINDOW + 1 + WINDOW + 1).is_some());
    assert!(lease.holder().is_none());
    assert_eq!(
        lease.estop(),
        &EstopState::Engaged {
            by: "safety-observer".to_string()
        }
    );
    lease.clear_estop();
    assert_eq!(lease.estop(), &EstopState::Clear);
}

#[test]
fn reconnect_renew_keeps_actuation_gapless_within_the_window() {
    const TOKEN: &str = "pairing-session-gapless";
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire(TOKEN, LeaseRole::Operator, 0);

    assert!(lease.may_actuate(WINDOW));
    assert!(lease.poll_deadman(WINDOW).is_none());

    assert_eq!(
        lease.acquire(TOKEN, LeaseRole::Operator, WINDOW),
        AcquireOutcome::Renewed {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(lease.holder().unwrap().last_renew_ns, WINDOW);

    assert!(lease.may_actuate(WINDOW + WINDOW));
    assert!(lease.poll_deadman(WINDOW + WINDOW).is_none());
    assert!(lease.poll_deadman(WINDOW + WINDOW + 1).is_some());
}

#[test]
fn deadman_does_not_underflow_or_fire_on_a_backwards_clock() {
    let mut lease = ControlLease::new(WINDOW);
    lease.acquire("op-1", LeaseRole::Operator, 1_000);
    assert!(lease.poll_deadman(500).is_none());
    assert!(lease.holder().is_some());
    assert!(lease.may_actuate(500));
    assert!(lease.poll_deadman(1_000 + WINDOW + 1).is_some());
}

#[test]
fn validate_fencing_token_enforces_estop_expiry_holder_and_token() {
    let mut lease = ControlLease::new(WINDOW);

    // No holder yet -> NoHolder.
    assert_eq!(
        lease.validate_fencing_token("op-1", 0, 0),
        Err(LeaseViolation::NoHolder {
            caller: "op-1".to_string(),
        })
    );

    // Grant to op-1 -> token 1 valid within window.
    lease.acquire("op-1", LeaseRole::Operator, 100);
    assert_eq!(lease.validate_fencing_token("op-1", 1, 100), Ok(()));
    assert_eq!(
        lease.validate_fencing_token("op-1", 1, 100 + WINDOW),
        Ok(())
    );

    // Wrong session with active token -> NotHolder.
    assert_eq!(
        lease.validate_fencing_token("op-2", 1, 200),
        Err(LeaseViolation::NotHolder {
            caller: "op-2".to_string(),
            held_by: "op-1".to_string(),
        })
    );

    // Stale/wrong token for active holder -> StaleFencingToken.
    assert_eq!(
        lease.validate_fencing_token("op-1", 0, 200),
        Err(LeaseViolation::StaleFencingToken {
            provided: 0,
            current: 1,
        })
    );
    assert_eq!(
        lease.validate_fencing_token("op-1", 99, 200),
        Err(LeaseViolation::StaleFencingToken {
            provided: 99,
            current: 1,
        })
    );

    // Past deadman TTL -> Expired.
    assert_eq!(
        lease.validate_fencing_token("op-1", 1, 100 + WINDOW + 1),
        Err(LeaseViolation::Expired {
            holder: "op-1".to_string(),
            expired_at_ns: 100 + WINDOW,
        })
    );

    // Preempt by Supervisor -> token bumps to 2; op-1's token 1 is now stale.
    assert_eq!(
        lease.acquire("owner-1", LeaseRole::Supervisor, 300),
        AcquireOutcome::Stolen {
            from: "op-1".to_string(),
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    assert_eq!(
        lease.validate_fencing_token("op-1", 1, 350),
        Err(LeaseViolation::StaleFencingToken {
            provided: 1,
            current: 2,
        })
    );
    assert_eq!(lease.validate_fencing_token("owner-1", 2, 350), Ok(()));

    // E-stop engaged overrides even a valid active token.
    lease.engage_estop("safety-1");
    assert_eq!(
        lease.validate_fencing_token("owner-1", 2, 350),
        Err(LeaseViolation::EstopEngaged {
            by: "safety-1".to_string(),
        })
    );
    lease.clear_estop();

    // Release drops holder; stale token 1 still reports StaleFencingToken,
    // while released token 2 reports NoHolder.
    lease.release("owner-1").unwrap();
    assert_eq!(
        lease.validate_fencing_token("op-1", 1, 400),
        Err(LeaseViolation::StaleFencingToken {
            provided: 1,
            current: 2,
        })
    );
    assert_eq!(
        lease.validate_fencing_token("owner-1", 2, 400),
        Err(LeaseViolation::NoHolder {
            caller: "owner-1".to_string(),
        })
    );
}

#[test]
fn configurable_ttl_preempt_flag_and_lazy_expiry() {
    let mut lease = ControlLease::new(WINDOW);

    // Explicit TTL above MAX_LEASE_TTL_NS is clamped to MAX_LEASE_TTL_NS.
    assert_eq!(
        lease.acquire_with_ttl("op-1", LeaseRole::Operator, 0, Some(u64::MAX), false),
        AcquireOutcome::Granted {
            lease_id: "lease-1".to_string(),
            fencing_token: 1,
        }
    );
    assert_eq!(lease.holder().unwrap().ttl_ns, MAX_LEASE_TTL_NS);

    // Renew with a shorter custom TTL updates expiry while keeping token 1.
    let renewed = lease
        .renew_with_ttl("op-1", 1_000, Some(500))
        .expect("holder renews with custom ttl");
    assert_eq!(renewed.fencing_token, 1);
    assert_eq!(renewed.ttl_ns, 500);
    assert_eq!(renewed.expires_at_ns(), 1_500);

    // Higher role with allow_preempt = false gets Busy instead of stealing.
    assert_eq!(
        lease.acquire_with_ttl("owner-1", LeaseRole::Supervisor, 1_200, Some(2_000), false),
        AcquireOutcome::Busy {
            held_by: "op-1".to_string(),
            held_by_role: LeaseRole::Operator,
            acquired_at_ns: 0,
            expires_at_ns: 1_500,
            fencing_token: 1,
        }
    );

    // Higher role with allow_preempt = true steals and bumps token to 2.
    assert_eq!(
        lease.acquire_with_ttl("owner-1", LeaseRole::Supervisor, 1_200, Some(2_000), true),
        AcquireOutcome::Stolen {
            from: "op-1".to_string(),
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
        }
    );
    assert_eq!(lease.holder().unwrap().expires_at_ns(), 3_200);

    // Renew past expiry fails with Expired and clears the lapsed holder.
    assert_eq!(
        lease.renew("owner-1", 3_201),
        Err(LeaseViolation::Expired {
            holder: "owner-1".to_string(),
            expired_at_ns: 3_200,
        })
    );
    assert!(lease.holder().is_none());

    // Re-acquiring after an unpolled expiry grants a fresh lease with bumped token.
    lease.acquire_with_ttl("op-1", LeaseRole::Operator, 4_000, Some(500), false);
    assert_eq!(lease.fencing_token(), 3);
    assert!(lease.active_holder(4_500).is_some());
    assert!(lease.active_holder(4_501).is_none());
    assert_eq!(
        lease.acquire_with_ttl("op-2", LeaseRole::Operator, 4_501, Some(500), false),
        AcquireOutcome::Granted {
            lease_id: "lease-4".to_string(),
            fencing_token: 4,
        }
    );
}
