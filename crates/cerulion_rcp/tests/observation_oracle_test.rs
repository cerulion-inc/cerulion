// SPDX-License-Identifier: AGPL-3.0-only
//! Hand-written oracle, edge, adversarial, and determinism tests for [`Observation`],
//! plus exhaustive `FrameError` coverage.

use cerulion_rcp::{FrameError, IndexMap, JointSample, MotionState, Observation, ObservedStop};
use serde::de::value::{Error as DeValueError, MapDeserializer};
use serde::Deserialize;

#[test]
fn moving_observation_with_operation_parses_and_serializes_to_exact_oracle_bytes() {
    let oracle = concat!(
        r#"{"seq":120,"observed_at_ns":1500000000,"joints":{"#,
        r#""wrist_roll":{"position":0.1,"velocity":-0.05,"effort":0.2},"#,
        r#""shoulder_pan":{"position":0.5,"velocity":0.0,"effort":0.12},"#,
        r#""gripper":{"position":0.25,"velocity":0.02,"effort":1.4}"#,
        r#"},"stop":{"latched":false,"generation":3},"motion":"moving","operation":42}"#,
    );

    let parsed = Observation::parse(oracle).expect("valid moving observation must parse");

    let mut expected_joints = IndexMap::new();
    expected_joints.insert(
        "wrist_roll".to_owned(),
        JointSample {
            position: 0.1,
            velocity: -0.05,
            effort: 0.2,
        },
    );
    expected_joints.insert(
        "shoulder_pan".to_owned(),
        JointSample {
            position: 0.5,
            velocity: 0.0,
            effort: 0.12,
        },
    );
    expected_joints.insert(
        "gripper".to_owned(),
        JointSample {
            position: 0.25,
            velocity: 0.02,
            effort: 1.4,
        },
    );
    let expected = Observation {
        seq: 120,
        observed_at_ns: 1_500_000_000,
        joints: expected_joints,
        stop: ObservedStop {
            latched: false,
            generation: 3,
        },
        motion: MotionState::Moving,
        operation: Some(42),
    };
    assert_eq!(parsed, expected);

    let keys: Vec<&str> = parsed.joints.keys().map(String::as_str).collect();
    assert_eq!(keys, vec!["wrist_roll", "shoulder_pan", "gripper"]);

    assert_eq!(parsed.to_json().expect("serialize"), oracle);

    // Serde trait round-trip matches parse/to_json byte for byte.
    let via_serde: Observation = serde_json::from_str(oracle).expect("serde parse");
    assert_eq!(via_serde, expected);
    assert_eq!(
        serde_json::to_string(&via_serde).expect("serde serialize"),
        oracle
    );
}

#[test]
fn idle_observation_writes_operation_as_null() {
    let oracle = concat!(
        r#"{"seq":1,"observed_at_ns":10000000,"joints":{"#,
        r#""shoulder_pan":{"position":0.0,"velocity":0.0,"effort":0.0}"#,
        r#"},"stop":{"latched":true,"generation":1},"motion":"stopped","operation":null}"#,
    );

    let parsed = Observation::parse(oracle).expect("valid idle observation must parse");
    assert_eq!(parsed.operation, None);
    assert_eq!(parsed.motion, MotionState::Stopped);
    assert_eq!(parsed.to_json().expect("serialize"), oracle);
}

#[test]
fn every_motion_state_variant_round_trips() {
    let cases = [
        (MotionState::Idle, "idle", None, false),
        (MotionState::Moving, "moving", Some(12), false),
        (MotionState::Holding, "holding", None, false),
        (MotionState::Stopped, "stopped", None, true),
    ];

    for (state, wire, operation, latched) in cases {
        assert_eq!(state.as_str(), wire);
        let op_json = match operation {
            Some(id) => id.to_string(),
            None => "null".to_owned(),
        };
        let oracle = format!(
            r#"{{"seq":5,"observed_at_ns":500,"joints":{{}},"stop":{{"latched":{latched},"generation":2}},"motion":"{wire}","operation":{op_json}}}"#
        );
        let parsed = Observation::parse(&oracle).expect(&oracle);
        assert_eq!(parsed.motion, state);
        assert_eq!(parsed.operation, operation);
        assert_eq!(parsed.to_json().expect("serialize"), oracle);
    }
}

#[test]
fn serialization_of_same_observation_twice_is_byte_identical() {
    let mut joints = IndexMap::new();
    joints.insert(
        "z_joint".to_owned(),
        JointSample {
            position: 1.25,
            velocity: 0.0,
            effort: -0.5,
        },
    );
    joints.insert(
        "a_joint".to_owned(),
        JointSample {
            position: -0.75,
            velocity: 0.25,
            effort: 0.0,
        },
    );
    let obs = Observation {
        seq: 77,
        observed_at_ns: 9_000_000_000,
        joints,
        stop: ObservedStop {
            latched: false,
            generation: 4,
        },
        motion: MotionState::Holding,
        operation: None,
    };

    let first = obs.to_json().expect("first");
    let second = obs.to_json().expect("second");
    assert_eq!(first.as_bytes(), second.as_bytes());
    assert_eq!(
        first,
        r#"{"seq":77,"observed_at_ns":9000000000,"joints":{"z_joint":{"position":1.25,"velocity":0.0,"effort":-0.5},"a_joint":{"position":-0.75,"velocity":0.25,"effort":0.0}},"stop":{"latched":false,"generation":4},"motion":"holding","operation":null}"#
    );
}

#[test]
fn observation_missing_unknown_invalid_variant_and_type_errors() {
    // Missing each required key, including `operation`.
    let missing_cases = [
        (
            r#"{"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            "observation",
            "seq",
        ),
        (
            r#"{"seq":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            "observation",
            "observed_at_ns",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            "observation",
            "joints",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"motion":"idle","operation":null}"#,
            "observation",
            "stop",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"operation":null}"#,
            "observation",
            "motion",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle"}"#,
            "observation",
            "operation",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"generation":0},"motion":"idle","operation":null}"#,
            "observation.stop",
            "latched",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false},"motion":"idle","operation":null}"#,
            "observation.stop",
            "generation",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"velocity":0.0,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            "observation.joints.j1",
            "position",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            "observation.joints.j1",
            "velocity",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"velocity":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            "observation.joints.j1",
            "effort",
        ),
    ];
    for (input, ctx, field) in missing_cases {
        assert_eq!(
            Observation::parse(input),
            Err(FrameError::MissingField {
                context: ctx.to_owned(),
                field: field.to_owned(),
            })
        );
    }

    // Unknown fields at root, stop, and joint sample.
    let unknown_cases = [
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null,"extra":1}"#,
            "observation",
            "extra",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0,"motion":"stopped"},"motion":"idle","operation":null}"#,
            "observation.stop",
            "motion",
        ),
        (
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"velocity":0.0,"effort":0.0,"temp":25.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            "observation.joints.j1",
            "temp",
        ),
    ];
    for (input, ctx, field) in unknown_cases {
        assert_eq!(
            Observation::parse(input),
            Err(FrameError::UnknownField {
                context: ctx.to_owned(),
                field: field.to_owned(),
            })
        );
    }

    // Invalid motion variant.
    assert_eq!(
        Observation::parse(
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"stopping","operation":null}"#
        ),
        Err(FrameError::InvalidVariant {
            context: "motion",
            value: "stopping".to_owned(),
        })
    );

    // Wrong operation type, wrong root/field types, integer joint values, and duplicate joint key.
    assert_eq!(
        Observation::parse("[]"),
        Err(FrameError::InvalidType {
            context: "observation".to_owned(),
            field: "root".to_owned(),
            expected: "object",
            found: "array",
        })
    );
    assert_eq!(
        Observation::parse(
            r#"{"seq":1,"observed_at_ns":-1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#
        ),
        Err(FrameError::InvalidType {
            context: "observation".to_owned(),
            field: "observed_at_ns".to_owned(),
            expected: "u64",
            found: "negative integer",
        })
    );
    assert_eq!(
        Observation::parse(
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":"false","generation":0},"motion":"idle","operation":null}"#
        ),
        Err(FrameError::InvalidType {
            context: "observation.stop".to_owned(),
            field: "latched".to_owned(),
            expected: "boolean",
            found: "string",
        })
    );
    assert_eq!(
        Observation::parse(
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":"42"}"#
        ),
        Err(FrameError::InvalidType {
            context: "observation".to_owned(),
            field: "operation".to_owned(),
            expected: "u64 or null",
            found: "string",
        })
    );
    assert_eq!(
        Observation::parse(
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"velocity":0.0,"effort":0.0},"j1":{"position":1.0,"velocity":0.0,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#
        ),
        Err(FrameError::DuplicateKey {
            key: "j1".to_owned(),
        })
    );

    // Integer JSON literals are valid for f64 joint sample fields.
    let int_obs = Observation::parse(
        r#"{"seq":2,"observed_at_ns":20,"joints":{"j1":{"position":-1,"velocity":0,"effort":3}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
    )
    .expect("integer JSON numbers must parse into JointSample f64 fields");
    assert_eq!(
        int_obs.joints["j1"],
        JointSample {
            position: -1.0,
            velocity: 0.0,
            effort: 3.0,
        }
    );
}

#[test]
fn non_finite_joint_samples_are_refused() {
    for bad_json in [
        r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":NaN,"velocity":0.0,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
        r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"velocity":-Infinity,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
        r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"velocity":0.0,"effort":1e309}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
    ] {
        assert!(matches!(
            Observation::parse(bad_json),
            Err(FrameError::InvalidJson { .. })
        ));
    }

    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (sample, expected_field) in [
            (
                JointSample {
                    position: bad,
                    velocity: 0.0,
                    effort: 0.0,
                },
                "joints.j1.position",
            ),
            (
                JointSample {
                    position: 0.0,
                    velocity: bad,
                    effort: 0.0,
                },
                "joints.j1.velocity",
            ),
            (
                JointSample {
                    position: 0.0,
                    velocity: 0.0,
                    effort: bad,
                },
                "joints.j1.effort",
            ),
        ] {
            let mut joints = IndexMap::new();
            joints.insert("j1".to_owned(), sample);
            let obs = Observation {
                seq: 1,
                observed_at_ns: 1,
                joints,
                stop: ObservedStop {
                    latched: false,
                    generation: 0,
                },
                motion: MotionState::Idle,
                operation: None,
            };
            assert_eq!(
                obs.to_json(),
                Err(FrameError::NonFinite {
                    field: expected_field.to_owned(),
                })
            );
            assert!(serde_json::to_string(&obs).is_err());
        }

        let de = MapDeserializer::<_, DeValueError>::new(
            [("position", 0.0), ("velocity", bad), ("effort", 0.0)].into_iter(),
        );
        assert!(JointSample::deserialize(de).is_err());
    }
}

#[test]
fn every_frame_error_variant_has_non_empty_display() {
    let samples = [
        FrameError::InvalidJson {
            message: "unexpected eof".to_owned(),
        },
        FrameError::DuplicateKey {
            key: "j1".to_owned(),
        },
        FrameError::UnknownTool {
            tool: "bogus".to_owned(),
        },
        FrameError::UnknownField {
            context: "command".to_owned(),
            field: "extra".to_owned(),
        },
        FrameError::MissingField {
            context: "command".to_owned(),
            field: "call_id".to_owned(),
        },
        FrameError::InvalidType {
            context: "command".to_owned(),
            field: "call_id".to_owned(),
            expected: "u64",
            found: "string",
        },
        FrameError::InvalidVariant {
            context: "motion",
            value: "fast".to_owned(),
        },
        FrameError::NonFinite {
            field: "targets.j1.position".to_owned(),
        },
        FrameError::EmptyTargets,
        FrameError::NonPositiveSpeed {
            joint: "j1".to_owned(),
            speed: 0.0,
        },
    ];

    for err in samples {
        // Exhaustive match guarantees every FrameError arm stays exercised here.
        let expected_token = match &err {
            FrameError::InvalidJson { .. } => "invalid JSON",
            FrameError::DuplicateKey { .. } => "duplicate JSON key",
            FrameError::UnknownTool { .. } => "unknown command tool",
            FrameError::UnknownField { .. } => "unknown field",
            FrameError::MissingField { .. } => "missing required field",
            FrameError::InvalidType { .. } => "invalid type",
            FrameError::InvalidVariant { .. } => "invalid motion value",
            FrameError::NonFinite { .. } => "non-finite number",
            FrameError::EmptyTargets => "at least one joint",
            FrameError::NonPositiveSpeed { .. } => "speed must be positive",
        };
        let rendered = err.to_string();
        assert!(
            rendered.contains(expected_token),
            "error display `{rendered}` did not contain `{expected_token}`"
        );
    }
}
