// SPDX-License-Identifier: AGPL-3.0-only
//! The JSON the Java Temi adapter (`TemiRobotAdapter` under
//! `crates/cerulion_android/java`) writes on `/teleop/cmd_applied` and
//! `/temi/state` is the gate's own payload: every line of
//! `fixtures/java_adapter_payloads.txt` decodes as [`TeleopCommandApplied`] or
//! [`TemiStateSnapshot`] and equals the hand-written value for its case here.
//!
//! The fixture is the adapter's exact output; the JVM suite
//! (`TemiPhase1BMergeGateTest`) fails when the adapter stops writing it byte
//! for byte, so the two tests together hold the Java and Rust formats equal
//! without a JDK on this runner.

use std::collections::BTreeSet;

use temi_safety_gate::{
    PrecedenceLevel, SafetyConditions, TeleopCommandApplied, TemiStateSnapshot,
};

const FIXTURE: &str = include_str!("fixtures/java_adapter_payloads.txt");

/// Every level and the name the Java adapter's `PrecedenceLevel.serdeName()`
/// writes for it.
const LEVEL_NAMES: [(PrecedenceLevel, &str); 6] = [
    (
        PrecedenceLevel::PhysicalHardwareEstop,
        "physical_hardware_estop",
    ),
    (PrecedenceLevel::RemoteOpsHostEstop, "remote_ops_host_estop"),
    (PrecedenceLevel::LocalUserOverride, "local_user_override"),
    (PrecedenceLevel::SafetyInterlock, "safety_interlock"),
    (
        PrecedenceLevel::DeadmanWatchdogTimeout,
        "deadman_watchdog_timeout",
    ),
    (
        PrecedenceLevel::ActiveClampedTeleop,
        "active_clamped_teleop",
    ),
];

/// The fixture's `(kind, case, json)` lines, comments and blank lines skipped.
fn fixture_lines() -> Vec<(&'static str, &'static str, &'static str)> {
    FIXTURE
        .lines()
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(|line| {
            let mut parts = line.splitn(3, ' ');
            let kind = parts.next().expect("a kind");
            let case = parts.next().expect("a case name");
            let json = parts.next().expect("a JSON payload");
            (kind, case, json)
        })
        .collect()
}

fn halted(precedence: PrecedenceLevel, stamp_ns: u64) -> TeleopCommandApplied {
    TeleopCommandApplied {
        x: 0.0,
        y: 0.0,
        smart: true,
        tilt_angle_deg: None,
        stop_movement: true,
        precedence,
        precedence_rank: precedence.rank(),
        seq: 9,
        stamp_ns,
    }
}

fn expected_applied(case: &str) -> TeleopCommandApplied {
    match case {
        "active_with_tilt" => TeleopCommandApplied {
            x: 0.5,
            y: -0.5,
            smart: true,
            tilt_angle_deg: Some(50),
            stop_movement: false,
            precedence: PrecedenceLevel::ActiveClampedTeleop,
            precedence_rank: 6,
            seq: 7,
            stamp_ns: 30_000_000_000,
        },
        "active_without_tilt" => TeleopCommandApplied {
            x: -0.35,
            y: 0.25,
            smart: true,
            tilt_angle_deg: None,
            stop_movement: false,
            precedence: PrecedenceLevel::ActiveClampedTeleop,
            precedence_rank: 6,
            seq: 8,
            stamp_ns: 30_050_000_000,
        },
        "active_at_the_largest_seq" => TeleopCommandApplied {
            x: 0.1,
            y: 0.0,
            smart: true,
            tilt_angle_deg: Some(-25),
            stop_movement: false,
            precedence: PrecedenceLevel::ActiveClampedTeleop,
            precedence_rank: 6,
            seq: u64::MAX,
            stamp_ns: 9_223_372_036_854_775_807,
        },
        "halted_by_physical_hardware_estop" => {
            halted(PrecedenceLevel::PhysicalHardwareEstop, 30_100_000_001)
        }
        "halted_by_remote_ops_host_estop" => {
            halted(PrecedenceLevel::RemoteOpsHostEstop, 30_100_000_002)
        }
        "halted_by_local_user_override" => {
            halted(PrecedenceLevel::LocalUserOverride, 30_100_000_003)
        }
        "halted_by_safety_interlock" => halted(PrecedenceLevel::SafetyInterlock, 30_100_000_004),
        "halted_by_deadman_watchdog_timeout" => {
            halted(PrecedenceLevel::DeadmanWatchdogTimeout, 30_100_000_005)
        }
        other => panic!("no hand-written value for applied case {other}"),
    }
}

fn conditions(physical: bool, remote: bool, local: bool, interlock: bool) -> SafetyConditions {
    SafetyConditions {
        physical_hardware_estop: physical,
        remote_opshost_estop: remote,
        local_user_override: local,
        safety_interlock: interlock,
    }
}

fn expected_state(case: &str) -> TemiStateSnapshot {
    let snapshot = |precedence: PrecedenceLevel,
                    conditions: SafetyConditions,
                    deadman_expired: bool,
                    heartbeat_age_ms: Option<u64>,
                    stamp_ns: u64| TemiStateSnapshot {
        precedence,
        precedence_rank: precedence.rank(),
        conditions,
        deadman_expired,
        heartbeat_age_ms,
        motion_halted: precedence.halts_motion(),
        stamp_ns,
    };
    match case {
        "active" => snapshot(
            PrecedenceLevel::ActiveClampedTeleop,
            conditions(false, false, false, false),
            false,
            Some(20),
            31_000_000_000,
        ),
        "every_stop_engaged" => snapshot(
            PrecedenceLevel::PhysicalHardwareEstop,
            conditions(true, true, true, true),
            true,
            Some(1_500),
            31_000_000_001,
        ),
        "remote_estop" => snapshot(
            PrecedenceLevel::RemoteOpsHostEstop,
            conditions(false, true, false, false),
            true,
            Some(40),
            31_000_000_002,
        ),
        "local_override_before_any_heartbeat" => snapshot(
            PrecedenceLevel::LocalUserOverride,
            conditions(false, false, true, false),
            true,
            None,
            31_000_000_003,
        ),
        "docked_interlock" => snapshot(
            PrecedenceLevel::SafetyInterlock,
            conditions(false, false, false, true),
            true,
            Some(5_000),
            31_000_000_004,
        ),
        "deadman_before_any_heartbeat" => snapshot(
            PrecedenceLevel::DeadmanWatchdogTimeout,
            conditions(false, false, false, false),
            true,
            None,
            31_000_000_005,
        ),
        "deadman_after_a_stale_heartbeat" => snapshot(
            PrecedenceLevel::DeadmanWatchdogTimeout,
            conditions(false, false, false, false),
            true,
            Some(301),
            31_000_000_006,
        ),
        other => panic!("no hand-written value for state case {other}"),
    }
}

#[test]
fn every_precedence_level_is_written_under_the_name_the_java_adapter_uses() {
    for (level, name) in LEVEL_NAMES {
        assert_eq!(
            serde_json::to_string(&level).unwrap(),
            format!("\"{name}\""),
            "{level:?}"
        );
        assert_eq!(
            serde_json::from_str::<PrecedenceLevel>(&format!("\"{name}\"")).unwrap(),
            level
        );
    }
}

#[test]
fn the_java_adapter_applied_commands_decode_as_the_gate_payload() {
    let mut cases = BTreeSet::new();
    let mut levels = BTreeSet::new();
    for (kind, case, json) in fixture_lines() {
        if kind != "applied" {
            continue;
        }
        let decoded: TeleopCommandApplied = serde_json::from_str(json)
            .unwrap_or_else(|error| panic!("applied {case} does not decode: {error}\n{json}"));
        assert_eq!(decoded, expected_applied(case), "applied {case}");
        assert!(cases.insert(case), "applied {case} appears twice");
        levels.insert(decoded.precedence);
    }
    assert_eq!(cases.len(), 8, "applied cases: {cases:?}");
    assert_eq!(
        levels,
        LEVEL_NAMES.iter().map(|(level, _)| *level).collect(),
        "every level appears in an applied case"
    );
}

#[test]
fn the_java_adapter_state_snapshots_decode_as_the_gate_payload() {
    let mut cases = BTreeSet::new();
    let mut levels = BTreeSet::new();
    for (kind, case, json) in fixture_lines() {
        if kind != "state" {
            continue;
        }
        let decoded: TemiStateSnapshot = serde_json::from_str(json)
            .unwrap_or_else(|error| panic!("state {case} does not decode: {error}\n{json}"));
        assert_eq!(decoded, expected_state(case), "state {case}");
        // The two Temi fields ride along and the gate's reader ignores them.
        let raw: serde_json::Value = serde_json::from_str(json).unwrap();
        assert!(
            raw.get("battery_level")
                .is_some_and(serde_json::Value::is_u64)
                && raw
                    .get("charging_on_dock")
                    .is_some_and(serde_json::Value::is_boolean),
            "state {case} carries the Temi fields: {json}"
        );
        assert!(cases.insert(case), "state {case} appears twice");
        levels.insert(decoded.precedence);
    }
    assert_eq!(cases.len(), 7, "state cases: {cases:?}");
    assert_eq!(
        levels,
        LEVEL_NAMES.iter().map(|(level, _)| *level).collect(),
        "every level appears in a state case"
    );
}

#[test]
fn every_fixture_line_has_a_known_kind() {
    for (kind, case, _) in fixture_lines() {
        assert!(
            kind == "applied" || kind == "state",
            "unknown kind {kind} for case {case}"
        );
    }
}

#[test]
fn a_payload_without_precedence_or_conditions_is_refused_by_the_gate_readers() {
    let no_precedence_applied = r#"{"x":0.2000,"y":0.0500,"smart":true,"tilt_angle_deg":5,"stop_movement":false,"precedence_rank":6,"seq":9,"stamp_ns":30000000000}"#;
    let error = serde_json::from_str::<TeleopCommandApplied>(no_precedence_applied).unwrap_err();
    assert!(
        error.to_string().contains("missing field `precedence`"),
        "{error}"
    );

    let no_precedence_state = r#"{"precedence_rank":6,"conditions":{"physical_hardware_estop":false,"remote_opshost_estop":false,"local_user_override":false,"safety_interlock":false},"deadman_expired":false,"heartbeat_age_ms":null,"motion_halted":false,"stamp_ns":30000000000}"#;
    let error = serde_json::from_str::<TemiStateSnapshot>(no_precedence_state).unwrap_err();
    assert!(
        error.to_string().contains("missing field `precedence`"),
        "{error}"
    );

    // Flat safety flags in place of the `conditions` object.
    let flat_flags_state = r#"{"precedence":"active_clamped_teleop","precedence_rank":6,"physical_estop":false,"remote_estop":false,"local_override":false,"safety_interlock":false,"deadman_expired":false,"heartbeat_age_ms":null,"motion_halted":false,"stamp_ns":30000000000}"#;
    let error = serde_json::from_str::<TemiStateSnapshot>(flat_flags_state).unwrap_err();
    assert!(
        error.to_string().contains("missing field `conditions`"),
        "{error}"
    );
}
