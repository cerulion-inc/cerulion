// SPDX-License-Identifier: AGPL-3.0-only
//! Wire and quaternion oracles for pose observations.

use cerulion_rcp::{FrameError, PoseFrame, RigidPose, Wxyz, Xyz};

const BASE: &str =
    r#"{"position":{"x":1.0,"y":2.0,"z":3.0},"orientation":{"w":1.0,"x":0.0,"y":0.0,"z":0.0}}"#;
const TOOL: &str =
    r#"{"position":{"x":-2.0,"y":0.0,"z":4.0},"orientation":{"w":0.5,"x":-0.5,"y":0.5,"z":-0.5}}"#;
const WIRE: &str = concat!(
    r#"{"seq":7,"observed_at_ns":41,"frame":"world","bodies":{"tool":"#,
    r#"{"position":{"x":-2.0,"y":0.0,"z":4.0},"orientation":{"w":0.5,"x":-0.5,"y":0.5,"z":-0.5}},"base":"#,
    r#"{"position":{"x":1.0,"y":2.0,"z":3.0},"orientation":{"w":1.0,"x":0.0,"y":0.0,"z":0.0}}}}"#,
);

#[test]
fn pose_wire_preserves_body_order_and_values() {
    let pose = PoseFrame::parse(WIRE).unwrap();
    assert_eq!((pose.seq, pose.observed_at_ns), (7, 41));
    assert_eq!(pose.frame, "world");
    assert_eq!(
        pose.bodies.keys().map(String::as_str).collect::<Vec<_>>(),
        ["tool", "base"]
    );
    assert_eq!(
        pose.bodies["tool"],
        RigidPose {
            position: Xyz {
                x: -2.0,
                y: 0.0,
                z: 4.0
            },
            orientation: Wxyz {
                w: 0.5,
                x: -0.5,
                y: 0.5,
                z: -0.5
            },
        },
    );
    let encoded = pose.to_json().unwrap();
    assert_eq!(encoded, WIRE);
    assert_eq!(PoseFrame::parse(&encoded).unwrap().to_json().unwrap(), WIRE);
}

#[test]
fn blank_frame_names_fail_in_both_directions() {
    let expected = FrameError::Json("pose frame name must not be empty".into());
    for name in ["", " \t "] {
        let json_name = serde_json::to_string(name).unwrap();
        assert_eq!(
            PoseFrame::parse(&WIRE.replace("\"world\"", &json_name)),
            Err(expected.clone())
        );
        let mut frame = PoseFrame::parse(WIRE).unwrap();
        frame.frame = name.into();
        assert_eq!(frame.to_json(), Err(expected.clone()));
    }
}

#[test]
fn duplicate_body_names_are_refused_by_name() {
    let err = PoseFrame::parse(&WIRE.replace(r#""tool":"#, r#""base":"#)).unwrap_err();
    assert!(
        matches!(err, FrameError::Json(message) if message.contains("body `base` appears twice"))
    );
}

#[test]
fn arrays_are_refused_instead_of_decoding_structs_as_sequences() {
    for json in [
        format!(r#"[7,41,"world",{{"tool":{TOOL}}}]"#),
        WIRE.replace(
            TOOL,
            r#"[{"x":-2.0,"y":0.0,"z":4.0},{"w":0.5,"x":-0.5,"y":0.5,"z":-0.5}]"#,
        ),
        WIRE.replace(r#"{"x":1.0,"y":2.0,"z":3.0}"#, "[1.0,2.0,3.0]"),
        WIRE.replace(r#"{"w":1.0,"x":0.0,"y":0.0,"z":0.0}"#, "[1.0,0.0,0.0,0.0]"),
    ] {
        assert_eq!(
            PoseFrame::parse(&json),
            Err(FrameError::Json("a frame holds no JSON arrays".into()))
        );
    }
}

#[test]
fn unknown_fields_fail_at_each_object_level() {
    for (old, new) in [
        (r#""seq":7"#, r#""extra":0,"seq":7"#),
        (r#""position":"#, r#""extra":0,"position":"#),
        (r#""x":1.0"#, r#""extra":0,"x":1.0"#),
        (r#""w":1.0"#, r#""extra":0,"w":1.0"#),
    ] {
        assert!(
            matches!(PoseFrame::parse(&WIRE.replacen(old, new, 1)), Err(FrameError::Json(text)) if text.contains("unknown field `extra`"))
        );
    }
}

#[test]
fn non_finite_numbers_cannot_be_read_or_written() {
    for invalid in ["NaN", "Infinity", "-Infinity", "1e9999"] {
        for value in ["\"x\":1.0", "\"w\":1.0"] {
            let json = WIRE.replace(value, &value.replace("1.0", invalid));
            assert!(matches!(PoseFrame::parse(&json), Err(FrameError::Json(_))));
        }
    }
    for (put, field) in [
        (
            |pose: &mut RigidPose, value| pose.position.x = value,
            "position.x",
        ),
        (
            |pose: &mut RigidPose, value| pose.position.y = value,
            "position.y",
        ),
        (
            |pose: &mut RigidPose, value| pose.position.z = value,
            "position.z",
        ),
        (
            |pose: &mut RigidPose, value| pose.orientation.w = value,
            "orientation.w",
        ),
        (
            |pose: &mut RigidPose, value| pose.orientation.x = value,
            "orientation.x",
        ),
        (
            |pose: &mut RigidPose, value| pose.orientation.y = value,
            "orientation.y",
        ),
        (
            |pose: &mut RigidPose, value| pose.orientation.z = value,
            "orientation.z",
        ),
    ] as [(fn(&mut RigidPose, f64), &str); 7]
    {
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut frame = PoseFrame::parse(WIRE).unwrap();
            put(frame.bodies.get_mut("base").unwrap(), invalid);
            assert_eq!(
                frame.to_json(),
                Err(FrameError::NonFinite {
                    field: format!("bodies.base.{field}")
                })
            );
        }
    }
}

#[test]
fn quaternion_norm_must_be_within_tolerance() {
    for w in [0.9991, 1.0009] {
        let json = WIRE.replace(BASE, &BASE.replace(r#""w":1.0"#, &format!(r#""w":{w}"#)));
        assert!(PoseFrame::parse(&json).is_ok());
    }
    let expected = FrameError::NonUnitQuaternion {
        field: "bodies.base.orientation".into(),
    };
    for w in [0.0, 0.9989, 1.0011, 2.0] {
        let json = WIRE.replace(BASE, &BASE.replace(r#""w":1.0"#, &format!(r#""w":{w}"#)));
        assert_eq!(PoseFrame::parse(&json), Err(expected.clone()));
        let mut frame = PoseFrame::parse(WIRE).unwrap();
        frame.bodies.get_mut("base").unwrap().orientation.w = w;
        assert_eq!(frame.to_json(), Err(expected.clone()));
    }
}

#[test]
fn equivalent_quaternions_share_the_normalized_sign_and_zero_bits() {
    let canonical = |w, x, y, z| {
        RigidPose {
            position: Xyz {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            orientation: Wxyz { w, x, y, z },
        }
        .canonical_orientation()
    };

    for (q, expected) in [
        ([-1.0005, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]),
        (
            [-0.0, -0.50025, 0.50025, 0.50025],
            [0.0, 1.0, -1.0, -1.0].map(|v| v / 3.0_f64.sqrt()),
        ),
        ([0.0, 0.0, -1.0, 0.0], [0.0, 0.0, 1.0, 0.0]),
        ([0.0, 0.0, 0.0, -1.0], [0.0, 0.0, 0.0, 1.0]),
    ] {
        for [w, x, y, z] in [q, q.map(|v| -v)] {
            let got = canonical(w, x, y, z);
            assert_eq!(
                [got.w, got.x, got.y, got.z].map(f64::to_bits),
                expected.map(f64::to_bits)
            );
        }
    }
}
