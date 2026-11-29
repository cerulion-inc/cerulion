// SPDX-License-Identifier: AGPL-3.0-only
//! Hand-written oracle, edge, adversarial, and determinism tests for [`Outcome`].

use cerulion_rcp::{
    FrameError, IndexMap, JointResult, Outcome, OutcomeKind, StopMotion, StopStatus,
};
use serde::de::value::{Error as DeValueError, MapDeserializer};
use serde::Deserialize;

#[test]
fn completed_move_outcome_parses_and_serializes_to_exact_oracle_bytes() {
    let oracle = concat!(
        r#"{"call_id":42,"outcome":"completed","observation_seq":120,"#,
        r#""joints":{"#,
        r#""gripper":{"target":0.25,"final":0.24},"#,
        r#""shoulder_pan":{"target":0.5,"final":0.499}"#,
        r#"},"stop":{"latched":false,"generation":3,"motion":"stopped"}}"#,
    );

    let parsed = Outcome::parse(oracle).expect("valid completed move outcome must parse");

    let mut expected_joints = IndexMap::new();
    expected_joints.insert(
        "gripper".to_owned(),
        JointResult {
            target: 0.25,
            final_position: 0.24,
        },
    );
    expected_joints.insert(
        "shoulder_pan".to_owned(),
        JointResult {
            target: 0.5,
            final_position: 0.499,
        },
    );
    let expected = Outcome {
        call_id: 42,
        outcome: OutcomeKind::Completed,
        reason: None,
        observation_seq: 120,
        joints: Some(expected_joints),
        stop: StopStatus {
            latched: false,
            generation: 3,
            motion: StopMotion::Stopped,
        },
    };
    assert_eq!(parsed, expected);

    // Non-alphabetical joint key order is preserved.
    let keys: Vec<&str> = parsed
        .joints
        .as_ref()
        .expect("joints present")
        .keys()
        .map(String::as_str)
        .collect();
    assert_eq!(keys, vec!["gripper", "shoulder_pan"]);

    // Optional `reason` is omitted and `final_position` writes as `"final"`.
    assert_eq!(parsed.to_json().expect("serialize"), oracle);

    // Serde trait round-trip matches parse/to_json byte for byte.
    let via_serde: Outcome = serde_json::from_str(oracle).expect("serde parse");
    assert_eq!(via_serde, expected);
    assert_eq!(
        serde_json::to_string(&via_serde).expect("serde serialize"),
        oracle
    );
}

#[test]
fn every_outcome_kind_and_stop_motion_variant_round_trips() {
    let cases = [
        (
            OutcomeKind::Completed,
            "completed",
            StopMotion::Stopped,
            "stopped",
            None,
            false,
            r#"{"call_id":1,"outcome":"completed","observation_seq":10,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
        ),
        (
            OutcomeKind::Preempted,
            "preempted",
            StopMotion::Stopping,
            "stopping",
            Some("estop"),
            true,
            r#"{"call_id":2,"outcome":"preempted","reason":"estop","observation_seq":11,"stop":{"latched":true,"generation":1,"motion":"stopping"}}"#,
        ),
        (
            OutcomeKind::Rejected,
            "rejected",
            StopMotion::Stopped,
            "stopped",
            Some("latched"),
            true,
            r#"{"call_id":3,"outcome":"rejected","reason":"latched","observation_seq":12,"stop":{"latched":true,"generation":1,"motion":"stopped"}}"#,
        ),
        (
            OutcomeKind::Unknown,
            "unknown",
            StopMotion::Moving,
            "moving",
            Some("driver_timeout"),
            true,
            r#"{"call_id":4,"outcome":"unknown","reason":"driver_timeout","observation_seq":13,"stop":{"latched":true,"generation":2,"motion":"moving"}}"#,
        ),
    ];

    for (kind, kind_str, motion, motion_str, reason, latched, oracle) in cases {
        assert_eq!(kind.as_str(), kind_str);
        assert_eq!(motion.as_str(), motion_str);

        let parsed = Outcome::parse(oracle).expect(oracle);
        assert_eq!(parsed.outcome, kind);
        assert_eq!(parsed.stop.motion, motion);
        assert_eq!(parsed.stop.latched, latched);
        assert_eq!(parsed.reason.as_deref(), reason);
        assert_eq!(parsed.joints, None);
        assert_eq!(parsed.to_json().expect("serialize"), oracle);
    }
}

#[test]
fn explicit_null_optional_fields_parse_as_none_and_omit_on_serialize() {
    let input = concat!(
        r#"{"call_id":9,"outcome":"completed","reason":null,"observation_seq":5,"#,
        r#""joints":null,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
    );
    let parsed = Outcome::parse(input).expect("null optionals must parse");
    assert_eq!(parsed.reason, None);
    assert_eq!(parsed.joints, None);
    assert_eq!(
        parsed.to_json().expect("serialize"),
        r#"{"call_id":9,"outcome":"completed","observation_seq":5,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#
    );
}

#[test]
fn serialization_of_same_outcome_twice_is_byte_identical() {
    let mut joints = IndexMap::new();
    joints.insert(
        "wrist_flex".to_owned(),
        JointResult {
            target: -0.3,
            final_position: -0.295,
        },
    );
    joints.insert(
        "elbow_flex".to_owned(),
        JointResult {
            target: 1.0,
            final_position: 1.0,
        },
    );
    let outcome = Outcome {
        call_id: 50,
        outcome: OutcomeKind::Preempted,
        reason: Some("hold".to_owned()),
        observation_seq: 99,
        joints: Some(joints),
        stop: StopStatus {
            latched: false,
            generation: 2,
            motion: StopMotion::Stopping,
        },
    };
    let first = outcome.to_json().expect("first");
    let second = outcome.to_json().expect("second");
    assert_eq!(first.as_bytes(), second.as_bytes());
    assert_eq!(
        first,
        r#"{"call_id":50,"outcome":"preempted","reason":"hold","observation_seq":99,"joints":{"wrist_flex":{"target":-0.3,"final":-0.295},"elbow_flex":{"target":1.0,"final":1.0}},"stop":{"latched":false,"generation":2,"motion":"stopping"}}"#
    );
}

#[test]
fn outcome_unknown_missing_invalid_variant_and_type_errors() {
    // Unknown field at root, inside stop, and inside JointResult (including wrong key `final_position`).
    let unknown_cases = [
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"},"extra":1}"#,
            "outcome",
            "extra",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped","extra":1}}"#,
            "outcome.stop",
            "extra",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"target":0.0,"final_position":0.0}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            "outcome.joints.j1",
            "final_position",
        ),
    ];
    for (input, ctx, field) in unknown_cases {
        assert_eq!(
            Outcome::parse(input),
            Err(FrameError::UnknownField {
                context: ctx.to_owned(),
                field: field.to_owned(),
            })
        );
    }

    // Missing required fields.
    let missing_cases = [
        (
            r#"{"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            "outcome",
            "call_id",
        ),
        (
            r#"{"call_id":1,"observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            "outcome",
            "outcome",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            "outcome",
            "observation_seq",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1}"#,
            "outcome",
            "stop",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"generation":0,"motion":"stopped"}}"#,
            "outcome.stop",
            "latched",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"motion":"stopped"}}"#,
            "outcome.stop",
            "generation",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0}}"#,
            "outcome.stop",
            "motion",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"final":0.0}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            "outcome.joints.j1",
            "target",
        ),
        (
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"target":0.0}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            "outcome.joints.j1",
            "final",
        ),
    ];
    for (input, ctx, field) in missing_cases {
        assert_eq!(
            Outcome::parse(input),
            Err(FrameError::MissingField {
                context: ctx.to_owned(),
                field: field.to_owned(),
            })
        );
    }

    // Invalid enum variants.
    assert_eq!(
        Outcome::parse(
            r#"{"call_id":1,"outcome":"failed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#
        ),
        Err(FrameError::InvalidVariant {
            context: "outcome",
            value: "failed".to_owned(),
        })
    );
    assert_eq!(
        Outcome::parse(
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"idle"}}"#
        ),
        Err(FrameError::InvalidVariant {
            context: "stop.motion",
            value: "idle".to_owned(),
        })
    );

    // Wrong root/field types, integer joint values, and duplicate keys.
    assert_eq!(
        Outcome::parse("null"),
        Err(FrameError::InvalidType {
            context: "outcome".to_owned(),
            field: "root".to_owned(),
            expected: "object",
            found: "null",
        })
    );
    assert_eq!(
        Outcome::parse(
            r#"{"call_id":1,"outcome":"completed","reason":42,"observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#
        ),
        Err(FrameError::InvalidType {
            context: "outcome".to_owned(),
            field: "reason".to_owned(),
            expected: "string",
            found: "integer",
        })
    );
    assert_eq!(
        Outcome::parse(
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"target":0.0,"final":0.0},"j1":{"target":1.0,"final":1.0}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#
        ),
        Err(FrameError::DuplicateKey {
            key: "j1".to_owned(),
        })
    );

    // Integer JSON literals are valid for f64 JointResult fields.
    let int_outcome = Outcome::parse(
        r#"{"call_id":2,"outcome":"completed","observation_seq":2,"joints":{"j1":{"target":1,"final":-2}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
    )
    .expect("integer JSON numbers must parse into JointResult f64 fields");
    assert_eq!(
        int_outcome.joints.expect("joints")["j1"],
        JointResult {
            target: 1.0,
            final_position: -2.0,
        }
    );

    // Standalone JointResult::validate rejects non-finite numbers.
    assert_eq!(
        JointResult {
            target: 0.0,
            final_position: f64::INFINITY,
        }
        .validate(),
        Err(FrameError::NonFinite {
            field: "final".to_owned(),
        })
    );
}

#[test]
fn non_finite_joint_results_are_refused() {
    for bad_json in [
        r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"target":NaN,"final":0.0}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
        r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"target":0.0,"final":1e309}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
    ] {
        assert!(matches!(
            Outcome::parse(bad_json),
            Err(FrameError::InvalidJson { .. })
        ));
    }

    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut joints_t = IndexMap::new();
        joints_t.insert(
            "j1".to_owned(),
            JointResult {
                target: bad,
                final_position: 0.0,
            },
        );
        let outcome_t = Outcome {
            call_id: 1,
            outcome: OutcomeKind::Completed,
            reason: None,
            observation_seq: 1,
            joints: Some(joints_t),
            stop: StopStatus {
                latched: false,
                generation: 0,
                motion: StopMotion::Stopped,
            },
        };
        assert_eq!(
            outcome_t.to_json(),
            Err(FrameError::NonFinite {
                field: "joints.j1.target".to_owned(),
            })
        );

        let mut joints_f = IndexMap::new();
        joints_f.insert(
            "j1".to_owned(),
            JointResult {
                target: 0.0,
                final_position: bad,
            },
        );
        let outcome_f = Outcome {
            call_id: 1,
            outcome: OutcomeKind::Completed,
            reason: None,
            observation_seq: 1,
            joints: Some(joints_f),
            stop: StopStatus {
                latched: false,
                generation: 0,
                motion: StopMotion::Stopped,
            },
        };
        assert_eq!(
            outcome_f.to_json(),
            Err(FrameError::NonFinite {
                field: "joints.j1.final".to_owned(),
            })
        );

        let de =
            MapDeserializer::<_, DeValueError>::new([("target", 0.0), ("final", bad)].into_iter());
        assert!(JointResult::deserialize(de).is_err());
    }
}
