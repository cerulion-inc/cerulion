// SPDX-License-Identifier: AGPL-3.0-only
//! Hand-written oracle, edge, adversarial, and determinism tests for [`CommandFrame`].

use cerulion_rcp::{Command, CommandFrame, FrameError, IndexMap, JointTarget};
use serde::de::value::{Error as DeValueError, MapDeserializer};
use serde::Deserialize;

#[test]
fn move_joints_frame_parses_and_serializes_to_exact_oracle_bytes() {
    let oracle = concat!(
        r#"{"call_id":42,"tool":"move_joints","args":{"#,
        r#""targets":{"#,
        r#""wrist_roll":{"position":-0.25,"speed":1.5},"#,
        r#""shoulder_pan":{"position":0.5,"speed":1.0},"#,
        r#""gripper":{"position":0.125,"speed":0.5}"#,
        r#"},"stop_generation":3}}"#,
    );

    let frame = CommandFrame::parse(oracle).expect("valid move_joints oracle must parse");

    let mut expected_targets = IndexMap::new();
    expected_targets.insert(
        "wrist_roll".to_owned(),
        JointTarget {
            position: -0.25,
            speed: 1.5,
        },
    );
    expected_targets.insert(
        "shoulder_pan".to_owned(),
        JointTarget {
            position: 0.5,
            speed: 1.0,
        },
    );
    expected_targets.insert(
        "gripper".to_owned(),
        JointTarget {
            position: 0.125,
            speed: 0.5,
        },
    );
    let expected = CommandFrame {
        call_id: 42,
        command: Command::MoveJoints {
            targets: expected_targets,
            stop_generation: 3,
        },
    };
    assert_eq!(frame, expected);
    assert_eq!(frame.command.tool_name(), "move_joints");

    // Verify exact non-alphabetical insertion order survived parsing.
    let Command::MoveJoints { targets, .. } = &frame.command else {
        panic!("expected MoveJoints");
    };
    let keys: Vec<&str> = targets.keys().map(String::as_str).collect();
    assert_eq!(keys, vec!["wrist_roll", "shoulder_pan", "gripper"]);

    let serialized = frame.to_json().expect("valid frame must serialize");
    assert_eq!(serialized, oracle);

    // Serde trait round-trip matches parse/to_json byte for byte.
    let via_serde: CommandFrame = serde_json::from_str(oracle).expect("serde parse");
    assert_eq!(via_serde, expected);
    assert_eq!(
        serde_json::to_string(&via_serde).expect("serde serialize"),
        oracle
    );
}

#[test]
fn hold_frame_parses_and_serializes_to_exact_oracle_bytes() {
    let oracle = r#"{"call_id":43,"tool":"hold","args":{"stop_generation":7}}"#;
    let frame = CommandFrame::parse(oracle).expect("valid hold oracle must parse");
    assert_eq!(
        frame,
        CommandFrame {
            call_id: 43,
            command: Command::Hold { stop_generation: 7 },
        }
    );
    assert_eq!(frame.command.tool_name(), "hold");
    assert_eq!(frame.to_json().expect("serialize hold"), oracle);
}

#[test]
fn estop_rcp2_frame_parses_and_serializes_to_exact_oracle_bytes() {
    let oracle =
        r#"{"call_id":44,"tool":"estop","args":{"reason":"operator stop","stop_generation":8}}"#;
    let frame = CommandFrame::parse(oracle).expect("valid RCP 2 estop oracle must parse");
    assert_eq!(
        frame,
        CommandFrame {
            call_id: 44,
            command: Command::Estop {
                reason: "operator stop".to_owned(),
                stop_generation: Some(8),
            },
        }
    );
    assert_eq!(frame.command.tool_name(), "estop");
    assert_eq!(frame.to_json().expect("serialize RCP 2 estop"), oracle);
}

#[test]
fn estop_rcp1_frame_without_stop_generation_parses_and_omits_it_on_serialize() {
    let oracle = r#"{"call_id":45,"tool":"estop","args":{"reason":"legacy stop"}}"#;
    let frame = CommandFrame::parse(oracle).expect("valid RCP 1 estop oracle must parse");
    assert_eq!(
        frame,
        CommandFrame {
            call_id: 45,
            command: Command::Estop {
                reason: "legacy stop".to_owned(),
                stop_generation: None,
            },
        }
    );
    assert_eq!(frame.to_json().expect("serialize RCP 1 estop"), oracle);
}

#[test]
fn estop_frame_with_null_stop_generation_parses_as_none() {
    let input =
        r#"{"call_id":45,"tool":"estop","args":{"reason":"legacy stop","stop_generation":null}}"#;
    let frame = CommandFrame::parse(input).expect("null stop_generation parses as None");
    assert_eq!(
        frame,
        CommandFrame {
            call_id: 45,
            command: Command::Estop {
                reason: "legacy stop".to_owned(),
                stop_generation: None,
            },
        }
    );
    assert_eq!(
        frame.to_json().expect("serialize"),
        r#"{"call_id":45,"tool":"estop","args":{"reason":"legacy stop"}}"#
    );
}

#[test]
fn estop_clear_frame_parses_and_serializes_to_exact_oracle_bytes() {
    let oracle = r#"{"call_id":46,"tool":"estop_clear","args":{"reason":"workspace clear","stop_generation":8}}"#;
    let frame = CommandFrame::parse(oracle).expect("valid estop_clear oracle must parse");
    assert_eq!(
        frame,
        CommandFrame {
            call_id: 46,
            command: Command::EstopClear {
                reason: "workspace clear".to_owned(),
                stop_generation: 8,
            },
        }
    );
    assert_eq!(frame.command.tool_name(), "estop_clear");
    assert_eq!(frame.to_json().expect("serialize estop_clear"), oracle);
}

#[test]
fn remote_call_with_caller_key_parses_and_drops_caller_on_serialize() {
    let input = concat!(
        r#"{"call_id":99,"tool":"hold","args":{"stop_generation":2},"#,
        r#""caller":"iroh:ab12/acct:cd34"}"#,
    );
    let frame = CommandFrame::parse(input).expect("frame with caller must parse");
    assert_eq!(
        frame,
        CommandFrame {
            call_id: 99,
            command: Command::Hold { stop_generation: 2 },
        }
    );
    assert_eq!(
        frame.to_json().expect("serialize"),
        r#"{"call_id":99,"tool":"hold","args":{"stop_generation":2}}"#
    );
}

#[test]
fn reordered_envelope_keys_still_preserve_target_insertion_order() {
    let input = concat!(
        r#"{"args":{"stop_generation":5,"targets":{"#,
        r#""z_joint":{"speed":2,"position":-1},"#,
        r#""a_joint":{"position":0,"speed":1}"#,
        r#"}},"caller":"desk","tool":"move_joints","call_id":100}"#,
    );
    let frame = CommandFrame::parse(input).expect("reordered keys must parse");
    let Command::MoveJoints {
        targets,
        stop_generation,
    } = &frame.command
    else {
        panic!("expected MoveJoints");
    };
    assert_eq!(*stop_generation, 5);
    let keys: Vec<&str> = targets.keys().map(String::as_str).collect();
    assert_eq!(keys, vec!["z_joint", "a_joint"]);
    assert_eq!(
        targets["z_joint"],
        JointTarget {
            position: -1.0,
            speed: 2.0,
        }
    );
    assert_eq!(
        targets["a_joint"],
        JointTarget {
            position: 0.0,
            speed: 1.0,
        }
    );
    assert_eq!(
        frame.to_json().expect("serialize"),
        concat!(
            r#"{"call_id":100,"tool":"move_joints","args":{"targets":{"#,
            r#""z_joint":{"position":-1.0,"speed":2.0},"#,
            r#""a_joint":{"position":0.0,"speed":1.0}"#,
            r#"},"stop_generation":5}}"#,
        )
    );
}

#[test]
fn boundary_u64_and_smallest_positive_speed_round_trip() {
    let oracle = concat!(
        r#"{"call_id":18446744073709551615,"tool":"move_joints","args":{"#,
        r#""targets":{"j1":{"position":0.0,"speed":2.2250738585072014e-308}},"#,
        r#""stop_generation":18446744073709551615}}"#,
    );
    let frame = CommandFrame::parse(oracle).expect("u64::MAX and MIN_POSITIVE must parse");
    assert_eq!(frame.call_id, u64::MAX);
    let Command::MoveJoints {
        targets,
        stop_generation,
    } = &frame.command
    else {
        panic!("expected MoveJoints");
    };
    assert_eq!(*stop_generation, u64::MAX);
    assert_eq!(targets["j1"].speed, f64::MIN_POSITIVE);
    assert_eq!(frame.to_json().expect("serialize"), oracle);
}

#[test]
fn serialization_of_same_command_frame_twice_is_byte_identical() {
    let mut targets = IndexMap::new();
    targets.insert(
        "elbow_flex".to_owned(),
        JointTarget {
            position: 0.75,
            speed: 2.0,
        },
    );
    targets.insert(
        "shoulder_lift".to_owned(),
        JointTarget {
            position: -0.5,
            speed: 1.25,
        },
    );
    let frame = CommandFrame {
        call_id: 7,
        command: Command::MoveJoints {
            targets,
            stop_generation: 1,
        },
    };
    let first = frame.to_json().expect("first serialization");
    let second = frame.to_json().expect("second serialization");
    assert_eq!(first.as_bytes(), second.as_bytes());
    assert_eq!(
        first,
        r#"{"call_id":7,"tool":"move_joints","args":{"targets":{"elbow_flex":{"position":0.75,"speed":2.0},"shoulder_lift":{"position":-0.5,"speed":1.25}},"stop_generation":1}}"#
    );
}

#[test]
fn unknown_tool_returns_typed_error() {
    let input = r#"{"call_id":1,"tool":"set_torque","args":{}}"#;
    let err = CommandFrame::parse(input).expect_err("unknown tool must fail");
    assert_eq!(
        err,
        FrameError::UnknownTool {
            tool: "set_torque".to_owned(),
        }
    );

    // Tool names are case-sensitive.
    let err = CommandFrame::parse(r#"{"call_id":1,"tool":"HOLD","args":{"stop_generation":0}}"#)
        .expect_err("uppercase tool must fail");
    assert_eq!(
        err,
        FrameError::UnknownTool {
            tool: "HOLD".to_owned(),
        }
    );
}

#[test]
fn unknown_fields_at_every_command_level_are_refused() {
    let cases = [
        (
            r#"{"call_id":1,"tool":"hold","args":{"stop_generation":0},"extra":true}"#,
            "command",
            "extra",
        ),
        (
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0,"speed":1.0}},"stop_generation":0,"extra":1}}"#,
            "move_joints.args",
            "extra",
        ),
        (
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0,"speed":1.0,"accel":2.0}},"stop_generation":0}}"#,
            "move_joints.args.targets.j1",
            "accel",
        ),
        (
            r#"{"call_id":1,"tool":"hold","args":{"stop_generation":0,"reason":"nope"}}"#,
            "hold.args",
            "reason",
        ),
        (
            r#"{"call_id":1,"tool":"estop","args":{"reason":"x","extra":1}}"#,
            "estop.args",
            "extra",
        ),
        (
            r#"{"call_id":1,"tool":"estop_clear","args":{"reason":"x","stop_generation":1,"extra":1}}"#,
            "estop_clear.args",
            "extra",
        ),
    ];

    for (input, expected_ctx, expected_field) in cases {
        let err = CommandFrame::parse(input).expect_err(input);
        assert_eq!(
            err,
            FrameError::UnknownField {
                context: expected_ctx.to_owned(),
                field: expected_field.to_owned(),
            },
            "input: {input}"
        );
    }
}

#[test]
fn missing_required_fields_at_every_command_level_are_refused() {
    let cases = [
        (
            r#"{"tool":"hold","args":{"stop_generation":0}}"#,
            "command",
            "call_id",
        ),
        (
            r#"{"call_id":1,"args":{"stop_generation":0}}"#,
            "command",
            "tool",
        ),
        (r#"{"call_id":1,"tool":"hold"}"#, "command", "args"),
        (
            r#"{"call_id":1,"tool":"move_joints","args":{"stop_generation":0}}"#,
            "move_joints.args",
            "targets",
        ),
        (
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0,"speed":1.0}}}}"#,
            "move_joints.args",
            "stop_generation",
        ),
        (
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"speed":1.0}},"stop_generation":0}}"#,
            "move_joints.args.targets.j1",
            "position",
        ),
        (
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0}},"stop_generation":0}}"#,
            "move_joints.args.targets.j1",
            "speed",
        ),
        (
            r#"{"call_id":1,"tool":"hold","args":{}}"#,
            "hold.args",
            "stop_generation",
        ),
        (
            r#"{"call_id":1,"tool":"estop","args":{"stop_generation":1}}"#,
            "estop.args",
            "reason",
        ),
        (
            r#"{"call_id":1,"tool":"estop_clear","args":{"stop_generation":1}}"#,
            "estop_clear.args",
            "reason",
        ),
        (
            r#"{"call_id":1,"tool":"estop_clear","args":{"reason":"ok"}}"#,
            "estop_clear.args",
            "stop_generation",
        ),
    ];

    for (input, expected_ctx, expected_field) in cases {
        let err = CommandFrame::parse(input).expect_err(input);
        assert_eq!(
            err,
            FrameError::MissingField {
                context: expected_ctx.to_owned(),
                field: expected_field.to_owned(),
            },
            "input: {input}"
        );
    }
}

#[test]
fn empty_targets_is_refused_on_parse_validate_and_serialize() {
    let input = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{},"stop_generation":0}}"#;
    assert_eq!(CommandFrame::parse(input), Err(FrameError::EmptyTargets));

    let empty = CommandFrame {
        call_id: 1,
        command: Command::MoveJoints {
            targets: IndexMap::new(),
            stop_generation: 0,
        },
    };
    assert_eq!(empty.validate(), Err(FrameError::EmptyTargets));
    assert_eq!(empty.to_json(), Err(FrameError::EmptyTargets));
    assert!(serde_json::to_string(&empty).is_err());
}

#[test]
fn non_positive_speed_is_refused_on_parse_and_serialize() {
    for (raw_speed, expected_speed) in [("0", 0.0), ("0.0", 0.0), ("-0.0", -0.0), ("-1.5", -1.5)] {
        let input = format!(
            r#"{{"call_id":1,"tool":"move_joints","args":{{"targets":{{"shoulder_pan":{{"position":0.2,"speed":{raw_speed}}}}},"stop_generation":0}}}}"#
        );
        let err = CommandFrame::parse(&input).expect_err("non-positive speed must fail");
        assert_eq!(
            err,
            FrameError::NonPositiveSpeed {
                joint: "shoulder_pan".to_owned(),
                speed: expected_speed,
            },
            "raw_speed={raw_speed}"
        );
    }

    let mut targets = IndexMap::new();
    targets.insert(
        "gripper".to_owned(),
        JointTarget {
            position: 0.1,
            speed: 0.0,
        },
    );
    let frame = CommandFrame {
        call_id: 2,
        command: Command::MoveJoints {
            targets,
            stop_generation: 0,
        },
    };
    assert_eq!(
        frame.to_json(),
        Err(FrameError::NonPositiveSpeed {
            joint: "gripper".to_owned(),
            speed: 0.0,
        })
    );
}

#[test]
fn non_finite_numbers_are_refused_across_parse_serialize_and_serde() {
    // JSON syntax cannot carry bare NaN/Infinity and refuses f64 overflow.
    for bad_json in [
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":NaN,"speed":1.0}},"stop_generation":0}}"#,
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":Infinity,"speed":1.0}},"stop_generation":0}}"#,
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":-Infinity,"speed":1.0}},"stop_generation":0}}"#,
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":1e309,"speed":1.0}},"stop_generation":0}}"#,
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0,"speed":1e309}},"stop_generation":0}}"#,
    ] {
        assert!(
            matches!(
                CommandFrame::parse(bad_json),
                Err(FrameError::InvalidJson { .. })
            ),
            "expected InvalidJson for {bad_json}"
        );
    }

    // In-memory NaN and +/-Infinity are refused with FrameError::NonFinite,
    // never silently serialized as JSON null and never misclassified as NonPositiveSpeed.
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut pos_targets = IndexMap::new();
        pos_targets.insert(
            "j1".to_owned(),
            JointTarget {
                position: bad,
                speed: 1.0,
            },
        );
        let frame_pos = CommandFrame {
            call_id: 1,
            command: Command::MoveJoints {
                targets: pos_targets,
                stop_generation: 0,
            },
        };
        assert_eq!(
            frame_pos.to_json(),
            Err(FrameError::NonFinite {
                field: "targets.j1.position".to_owned(),
            })
        );
        assert!(serde_json::to_string(&frame_pos).is_err());

        let mut spd_targets = IndexMap::new();
        spd_targets.insert(
            "j1".to_owned(),
            JointTarget {
                position: 0.0,
                speed: bad,
            },
        );
        let frame_spd = CommandFrame {
            call_id: 1,
            command: Command::MoveJoints {
                targets: spd_targets,
                stop_generation: 0,
            },
        };
        assert_eq!(
            frame_spd.to_json(),
            Err(FrameError::NonFinite {
                field: "targets.j1.speed".to_owned(),
            })
        );
        assert!(serde_json::to_string(&frame_spd).is_err());

        // Non-JSON Deserializer delivering NaN/Infinity directly into JointTarget is refused too.
        let de = MapDeserializer::<_, DeValueError>::new(
            [("position", bad), ("speed", 1.0)].into_iter(),
        );
        let err = JointTarget::deserialize(de).expect_err("non-finite deserialize must fail");
        assert!(err.to_string().contains("non-finite"), "got: {err}");
    }
}

#[test]
fn invalid_json_duplicate_keys_and_wrong_types_are_refused() {
    for malformed in [
        "",
        "{",
        r#"{"call_id":1,"tool":"hold","args":{"stop_generation":0}} trailing"#,
    ] {
        assert!(
            matches!(
                CommandFrame::parse(malformed),
                Err(FrameError::InvalidJson { .. })
            ),
            "expected InvalidJson for {malformed:?}"
        );
    }

    let dup_root = r#"{"call_id":1,"call_id":2,"tool":"hold","args":{"stop_generation":0}}"#;
    assert_eq!(
        CommandFrame::parse(dup_root),
        Err(FrameError::DuplicateKey {
            key: "call_id".to_owned(),
        })
    );

    let dup_joint = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.1,"speed":1.0},"j1":{"position":0.2,"speed":1.0}},"stop_generation":0}}"#;
    assert_eq!(
        CommandFrame::parse(dup_joint),
        Err(FrameError::DuplicateKey {
            key: "j1".to_owned(),
        })
    );

    let wrong_root = CommandFrame::parse("[]").expect_err("array root must fail");
    assert_eq!(
        wrong_root,
        FrameError::InvalidType {
            context: "command".to_owned(),
            field: "root".to_owned(),
            expected: "object",
            found: "array",
        }
    );

    let neg_call_id =
        CommandFrame::parse(r#"{"call_id":-1,"tool":"hold","args":{"stop_generation":0}}"#)
            .expect_err("negative call_id must fail");
    assert_eq!(
        neg_call_id,
        FrameError::InvalidType {
            context: "command".to_owned(),
            field: "call_id".to_owned(),
            expected: "u64",
            found: "negative integer",
        }
    );

    let float_gen =
        CommandFrame::parse(r#"{"call_id":1,"tool":"hold","args":{"stop_generation":1.5}}"#)
            .expect_err("float stop_generation must fail");
    assert_eq!(
        float_gen,
        FrameError::InvalidType {
            context: "hold.args".to_owned(),
            field: "stop_generation".to_owned(),
            expected: "u64",
            found: "number",
        }
    );

    let string_position = CommandFrame::parse(
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":"NaN","speed":1.0}},"stop_generation":0}}"#,
    )
    .expect_err("string position must fail");
    assert_eq!(
        string_position,
        FrameError::InvalidType {
            context: "move_joints.args.targets.j1".to_owned(),
            field: "position".to_owned(),
            expected: "number",
            found: "string",
        }
    );

    // u64::MAX + 1 overflows u64 and is refused as wrong type.
    let overflow_call_id = CommandFrame::parse(
        r#"{"call_id":18446744073709551616,"tool":"hold","args":{"stop_generation":0}}"#,
    )
    .expect_err("u64 overflow must fail");
    assert_eq!(
        overflow_call_id,
        FrameError::InvalidType {
            context: "command".to_owned(),
            field: "call_id".to_owned(),
            expected: "u64",
            found: "number",
        }
    );

    // Non-object `args` is refused with InvalidType.
    let array_args = CommandFrame::parse(r#"{"call_id":1,"tool":"hold","args":[]}"#)
        .expect_err("array args must fail");
    assert_eq!(
        array_args,
        FrameError::InvalidType {
            context: "command".to_owned(),
            field: "args".to_owned(),
            expected: "object",
            found: "array",
        }
    );

    // Deeply nested JSON is rejected by serde_json's recursion limit without panicking.
    let deep = format!("{}{}", "[".repeat(200), "]".repeat(200));
    assert!(matches!(
        CommandFrame::parse(&deep),
        Err(FrameError::InvalidJson { .. })
    ));

    // Serde Deserialize enforces the same rejection rules as parse.
    assert!(serde_json::from_str::<CommandFrame>(dup_root).is_err());
    assert!(serde_json::from_str::<CommandFrame>(
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{},"stop_generation":0}}"#
    )
    .is_err());

    // Standalone JointTarget::validate refuses non-positive speed with a non-empty joint label.
    assert_eq!(
        JointTarget {
            position: 0.0,
            speed: 0.0,
        }
        .validate(),
        Err(FrameError::NonPositiveSpeed {
            joint: "joint_target".to_owned(),
            speed: 0.0,
        })
    );
}
