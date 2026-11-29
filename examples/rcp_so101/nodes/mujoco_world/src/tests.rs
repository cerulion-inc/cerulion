//! Oracle tests for the worker protocol, the joint target rule, the truth
//! JSON and the stream session. Every expected byte and string is written by
//! hand from the layouts in the module docs; `worker/test_wire.py` checks the
//! Python side against the same vectors.

use crate::proto::{
    self, ByeReason, Frame, Hello, JointSample, Pose, ProtoError, MAX_FRAME_LEN, MAX_NAMES,
    SETPOINT_FRAME_MAX,
};
use crate::session::{Session, CAMERA_OUTPUTS};
use crate::targets::{self, TargetRefusal};
use crate::truth;

// f64 bit patterns, little-endian.
const F_1: [u8; 8] = [0, 0, 0, 0, 0, 0, 0xf0, 0x3f]; // 1.0
const F_NEG_2_5: [u8; 8] = [0, 0, 0, 0, 0, 0, 0x04, 0xc0]; // -2.5
const F_0_25: [u8; 8] = [0, 0, 0, 0, 0, 0, 0xd0, 0x3f]; // 0.25
const F_0_5: [u8; 8] = [0, 0, 0, 0, 0, 0, 0xe0, 0x3f]; // 0.5
const F_2: [u8; 8] = [0, 0, 0, 0, 0, 0, 0x00, 0x40]; // 2.0
const F_NEG_1: [u8; 8] = [0, 0, 0, 0, 0, 0, 0xf0, 0xbf]; // -1.0
const F_0: [u8; 8] = [0; 8];

const PNG_SIG: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1a, b'\n'];

fn cat(parts: &[&[u8]]) -> Vec<u8> {
    parts.concat()
}

/// A hello with joints `a`, `bc`, cameras `front`, `wrist` and object `jar`,
/// timestep 5 ms.
fn hello_bytes() -> Vec<u8> {
    let body = cat(&[
        &[1, 0],                            // version 1
        &[0x40, 0x4b, 0x4c, 0, 0, 0, 0, 0], // 5_000_000
        &[2, 1, b'a', 2, b'b', b'c'],       // joints
        &[
            2, 5, b'f', b'r', b'o', b'n', b't', 5, b'w', b'r', b'i', b's', b't',
        ], // cameras
        &[1, 3, b'j', b'a', b'r'],          // objects
    ]);
    framed(b'H', &body)
}

fn framed(kind: u8, body: &[u8]) -> Vec<u8> {
    let len = (body.len() + 1) as u32;
    cat(&[&len.to_le_bytes(), &[kind], body])
}

/// Joint state at 10 ms: a = (1.0, -2.5, 0.25), bc = (0.5, 2.0, -1.0).
fn joints_bytes() -> Vec<u8> {
    let body = cat(&[
        &[0x80, 0x96, 0x98, 0, 0, 0, 0, 0], // 10_000_000
        &[2],
        &F_1,
        &F_NEG_2_5,
        &F_0_25,
        &F_0_5,
        &F_2,
        &F_NEG_1,
    ]);
    framed(b'J', &body)
}

/// A wrist image (hello index 1), 2 x 1 pixels, at 200 ms; the "PNG" is the
/// signature and two more bytes.
fn image_bytes(camera: u8) -> Vec<u8> {
    let body = cat(&[
        &[0x00, 0xc2, 0xeb, 0x0b, 0, 0, 0, 0], // 200_000_000
        &[camera],
        &[2, 0, 0, 0],
        &[1, 0, 0, 0],
        &PNG_SIG,
        &[0xab, 0xcd],
    ]);
    framed(b'I', &body)
}

/// Truth at 100 ms: jar at (0.5, 1.0, 2.0), quaternion (1, 0, 0, 0).
fn truth_bytes() -> Vec<u8> {
    let body = cat(&[
        &[0x00, 0xe1, 0xf5, 0x05, 0, 0, 0, 0], // 100_000_000
        &[1],
        &F_0_5,
        &F_1,
        &F_2,
        &F_1,
        &F_0,
        &F_0,
        &F_0,
    ]);
    framed(b'T', &body)
}

fn expected_hello() -> Hello {
    Hello {
        timestep_ns: 5_000_000,
        joints: vec!["a".into(), "bc".into()],
        cameras: vec!["front".into(), "wrist".into()],
        objects: vec!["jar".into()],
    }
}

fn names(list: &[&str]) -> Vec<String> {
    list.iter().map(|s| s.to_string()).collect()
}

// ---- proto: decoding --------------------------------------------------------

#[test]
fn hello_frame_decodes_every_list() {
    let bytes = hello_bytes();
    let (frame, used) = proto::next_frame(&bytes).unwrap().unwrap();
    assert_eq!(used, bytes.len());
    assert_eq!(frame, Frame::Hello(expected_hello()));
}

#[test]
fn joints_frame_reads_each_sample_in_hello_order() {
    let bytes = joints_bytes();
    let (frame, used) = proto::next_frame(&bytes).unwrap().unwrap();
    assert_eq!(used, 5 + 9 + 48);
    let Frame::Joints(f) = frame else {
        panic!("expected a joints frame, got {frame:?}")
    };
    assert_eq!(f.sim_time_ns, 10_000_000);
    assert_eq!(f.len(), 2);
    assert_eq!(
        f.joint(0),
        JointSample {
            position: 1.0,
            velocity: -2.5,
            effort: 0.25
        }
    );
    assert_eq!(
        f.joint(1),
        JointSample {
            position: 0.5,
            velocity: 2.0,
            effort: -1.0
        }
    );
}

#[test]
fn image_frame_hands_back_the_whole_png() {
    let bytes = image_bytes(1);
    let (frame, _) = proto::next_frame(&bytes).unwrap().unwrap();
    let Frame::Image(f) = frame else {
        panic!("expected an image frame, got {frame:?}")
    };
    assert_eq!(
        (f.sim_time_ns, f.camera, f.width, f.height),
        (200_000_000, 1, 2, 1)
    );
    assert_eq!(f.png, &cat(&[&PNG_SIG, &[0xab, 0xcd]])[..]);
}

#[test]
fn truth_frame_reads_position_and_quaternion() {
    let bytes = truth_bytes();
    let (frame, _) = proto::next_frame(&bytes).unwrap().unwrap();
    let Frame::Truth(f) = frame else {
        panic!("expected a truth frame, got {frame:?}")
    };
    assert_eq!(f.sim_time_ns, 100_000_000);
    assert_eq!(
        f.pose(0),
        Pose {
            pos: [0.5, 1.0, 2.0],
            quat: [1.0, 0.0, 0.0, 0.0]
        }
    );
}

#[test]
fn bye_frame_names_the_closed_viewer() {
    let bytes = [2, 0, 0, 0, b'B', 1];
    assert_eq!(
        proto::next_frame(&bytes).unwrap(),
        Some((Frame::Bye(ByeReason::ViewerClosed), 6))
    );
}

#[test]
fn an_incomplete_frame_asks_for_more_bytes() {
    let bytes = joints_bytes();
    for cut in [0, 1, 3, 4, 5, bytes.len() - 1] {
        assert_eq!(
            proto::next_frame(&bytes[..cut]).unwrap(),
            None,
            "cut at {cut}"
        );
    }
}

#[test]
fn back_to_back_frames_decode_one_at_a_time() {
    let stream = cat(&[&hello_bytes(), &joints_bytes()]);
    let (_, first) = proto::next_frame(&stream).unwrap().unwrap();
    assert_eq!(first, hello_bytes().len());
    let (frame, second) = proto::next_frame(&stream[first..]).unwrap().unwrap();
    assert!(matches!(frame, Frame::Joints(_)));
    assert_eq!(first + second, stream.len());
}

#[test]
fn decoding_the_same_bytes_twice_gives_the_same_frame() {
    let stream = cat(&[
        &hello_bytes(),
        &joints_bytes(),
        &image_bytes(0),
        &truth_bytes(),
    ]);
    let run = || {
        let mut out = Vec::new();
        let mut at = 0;
        while let Some((frame, used)) = proto::next_frame(&stream[at..]).unwrap() {
            out.push(format!("{frame:?}"));
            at += used;
        }
        out
    };
    assert_eq!(run(), run());
    assert_eq!(run().len(), 4);
}

// ---- proto: every error arm -------------------------------------------------

#[test]
fn a_zero_length_frame_is_refused() {
    assert_eq!(
        proto::next_frame(&[0, 0, 0, 0]),
        Err(ProtoError::EmptyFrame)
    );
}

#[test]
fn a_frame_above_the_limit_is_refused_before_it_arrives() {
    let len = (MAX_FRAME_LEN as u32 + 1).to_le_bytes();
    assert_eq!(
        proto::next_frame(&len),
        Err(ProtoError::FrameTooLarge {
            len: MAX_FRAME_LEN + 1
        })
    );
}

#[test]
fn an_unknown_kind_is_refused() {
    assert_eq!(
        proto::next_frame(&[1, 0, 0, 0, b'Z']),
        Err(ProtoError::UnknownKind(b'Z'))
    );
}

#[test]
fn a_joints_frame_shorter_than_its_count_is_refused() {
    // count 2, one sample.
    let body = cat(&[&[0; 8], &[2], &F_1, &F_1, &F_1]);
    assert_eq!(
        proto::next_frame(&framed(b'J', &body)),
        Err(ProtoError::BadLength {
            kind: 'J',
            expected: 9 + 48,
            got: 9 + 24
        })
    );
}

#[test]
fn a_truth_frame_without_its_count_is_refused() {
    assert_eq!(
        proto::next_frame(&framed(b'T', &[0; 8])),
        Err(ProtoError::BadLength {
            kind: 'T',
            expected: 9,
            got: 8
        })
    );
}

#[test]
fn a_hello_for_another_version_is_refused() {
    let mut bytes = hello_bytes();
    bytes[5] = 2;
    assert_eq!(proto::next_frame(&bytes), Err(ProtoError::BadVersion(2)));
}

#[test]
fn a_hello_shorter_than_its_header_is_refused() {
    assert_eq!(
        proto::next_frame(&framed(b'H', &[1, 0, 0])),
        Err(ProtoError::BadLength {
            kind: 'H',
            expected: 10,
            got: 3
        })
    );
}

#[test]
fn a_hello_whose_name_runs_past_the_frame_is_refused() {
    let body = cat(&[&[1, 0], &[0; 8], &[1, 9, b'a']]);
    assert!(matches!(
        proto::next_frame(&framed(b'H', &body)),
        Err(ProtoError::BadLength { kind: 'H', .. })
    ));
}

#[test]
fn a_hello_with_trailing_bytes_is_refused() {
    let body = cat(&[&[1, 0], &[0; 8], &[0, 0, 0], &[7]]);
    assert_eq!(
        proto::next_frame(&framed(b'H', &body)),
        Err(ProtoError::BadLength {
            kind: 'H',
            expected: 13,
            got: 14
        })
    );
}

#[test]
fn a_hello_with_an_empty_or_non_utf8_name_is_refused() {
    let empty = cat(&[&[1, 0], &[0; 8], &[1, 0], &[0, 0]]);
    assert_eq!(
        proto::next_frame(&framed(b'H', &empty)),
        Err(ProtoError::BadName)
    );
    let bad = cat(&[&[1, 0], &[0; 8], &[1, 1, 0xff], &[0, 0]]);
    assert_eq!(
        proto::next_frame(&framed(b'H', &bad)),
        Err(ProtoError::BadName)
    );
}

#[test]
fn a_hello_with_too_many_names_is_refused() {
    let body = cat(&[&[1, 0], &[0; 8], &[MAX_NAMES as u8 + 1]]);
    assert_eq!(
        proto::next_frame(&framed(b'H', &body)),
        Err(ProtoError::TooManyNames(MAX_NAMES + 1))
    );
}

#[test]
fn an_image_that_is_not_a_png_is_refused() {
    let mut bytes = image_bytes(0);
    let sig_at = 5 + proto::IMAGE_HEAD_LEN;
    bytes[sig_at + 1] = b'J';
    assert_eq!(proto::next_frame(&bytes), Err(ProtoError::NotPng));
}

#[test]
fn an_image_shorter_than_a_png_signature_is_refused() {
    let body = cat(&[&[0; 17], &PNG_SIG[..4]]);
    assert_eq!(
        proto::next_frame(&framed(b'I', &body)),
        Err(ProtoError::BadLength {
            kind: 'I',
            expected: 25,
            got: 21
        })
    );
}

#[test]
fn a_bye_with_an_unknown_reason_or_length_is_refused() {
    assert_eq!(
        proto::next_frame(&[2, 0, 0, 0, b'B', 7]),
        Err(ProtoError::UnknownBye(7))
    );
    assert_eq!(
        proto::next_frame(&[3, 0, 0, 0, b'B', 1, 1]),
        Err(ProtoError::BadLength {
            kind: 'B',
            expected: 1,
            got: 2
        })
    );
}

// ---- proto: setpoint encoding -----------------------------------------------

#[test]
fn setpoints_encode_only_the_pending_joints_in_index_order() {
    let mut out = [0u8; SETPOINT_FRAME_MAX];
    let n = proto::encode_setpoints(&[Some(0.5), None, Some(-1.0)], &mut out);
    let expected = cat(&[&[20, 0, 0, 0, b'S', 2], &[0], &F_0_5, &[2], &F_NEG_1]);
    assert_eq!(&out[..n], &expected[..]);
}

#[test]
fn no_pending_setpoint_encodes_an_empty_frame() {
    let mut out = [0u8; SETPOINT_FRAME_MAX];
    let n = proto::encode_setpoints(&[None; 4], &mut out);
    assert_eq!(&out[..n], &[2, 0, 0, 0, b'S', 0]);
}

#[test]
fn a_full_setpoint_frame_fits_its_buffer() {
    let mut out = [0u8; SETPOINT_FRAME_MAX];
    let n = proto::encode_setpoints(&[Some(1.0); MAX_NAMES], &mut out);
    assert_eq!(n, SETPOINT_FRAME_MAX);
    assert_eq!(out[5], MAX_NAMES as u8);
}

// ---- targets ----------------------------------------------------------------

#[test]
fn joint_names_encode_as_a_counted_string_array() {
    let bytes = targets::encode_names(&names(&["a", "bb"]));
    assert_eq!(
        bytes,
        [2, 0, 0, 0, 1, 0, 0, 0, b'a', 2, 0, 0, 0, b'b', b'b']
    );
    assert_eq!(targets::encode_names(&[]), [0, 0, 0, 0]);
}

fn name_array(list: &[&str]) -> Vec<u8> {
    targets::encode_names(&names(list))
}

const JOINTS: [&str; 3] = ["shoulder_pan", "elbow_flex", "gripper"];

#[test]
fn a_target_sets_each_named_joint() {
    let mut pending = [None; 3];
    let got = targets::apply_target(
        &names(&JOINTS),
        &name_array(&["gripper", "shoulder_pan"]),
        &[0.3, -0.5],
        &mut pending,
    );
    assert_eq!(got, Ok(2));
    assert_eq!(pending, [Some(-0.5), None, Some(0.3)]);
}

#[test]
fn a_later_target_replaces_an_earlier_one_per_joint() {
    let joints = names(&JOINTS);
    let mut pending = [None; 3];
    targets::apply_target(
        &joints,
        &name_array(&["gripper", "elbow_flex"]),
        &[0.1, 0.2],
        &mut pending,
    )
    .unwrap();
    targets::apply_target(&joints, &name_array(&["gripper"]), &[0.9], &mut pending).unwrap();
    assert_eq!(pending, [None, Some(0.2), Some(0.9)]);
}

#[test]
fn an_empty_target_changes_nothing() {
    let mut pending = [None; 3];
    assert_eq!(
        targets::apply_target(&names(&JOINTS), &name_array(&[]), &[], &mut pending),
        Ok(0)
    );
    assert_eq!(pending, [None; 3]);
}

/// Every refusal leaves the pending setpoints exactly as they were.
fn refuse(name_bytes: &[u8], positions: &[f64]) -> TargetRefusal {
    let before = [Some(7.0), None, Some(8.0)];
    let mut pending = before;
    let err = targets::apply_target(&names(&JOINTS), name_bytes, positions, &mut pending)
        .expect_err("the frame must be refused");
    assert_eq!(pending, before, "a refused frame changed a setpoint");
    err
}

#[test]
fn a_target_with_an_unknown_joint_is_refused_whole() {
    assert_eq!(
        refuse(&name_array(&["gripper", "elbow"]), &[0.1, 0.2]),
        TargetRefusal::UnknownJoint("elbow".into())
    );
}

#[test]
fn a_target_naming_a_joint_twice_is_refused() {
    assert_eq!(
        refuse(&name_array(&["gripper", "gripper"]), &[0.1, 0.2]),
        TargetRefusal::DuplicateJoint("gripper".into())
    );
}

#[test]
fn a_target_with_a_non_finite_position_is_refused() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            refuse(&name_array(&["shoulder_pan", "gripper"]), &[0.0, bad]),
            TargetRefusal::NonFinite("gripper".into())
        );
    }
}

#[test]
fn a_target_with_more_names_than_positions_is_refused() {
    assert_eq!(
        refuse(&name_array(&["shoulder_pan", "gripper"]), &[0.0]),
        TargetRefusal::LengthMismatch {
            names: 2,
            positions: 1
        }
    );
}

#[test]
fn a_target_with_a_malformed_name_array_is_refused() {
    // Count without its names, a name running past the end, trailing bytes,
    // non-UTF-8, and fewer than four bytes.
    for bytes in [
        vec![1, 0, 0, 0],
        vec![1, 0, 0, 0, 9, 0, 0, 0, b'g'],
        cat(&[&name_array(&["gripper"]), &[0]]),
        vec![1, 0, 0, 0, 1, 0, 0, 0, 0xff],
        vec![1, 0],
    ] {
        assert_eq!(refuse(&bytes, &[0.0]), TargetRefusal::BadNames, "{bytes:?}");
    }
}

#[test]
fn a_target_naming_more_joints_than_the_limit_is_refused() {
    let count = (MAX_NAMES as u32 + 1).to_le_bytes();
    assert_eq!(
        refuse(&count, &[]),
        TargetRefusal::TooManyJoints(MAX_NAMES + 1)
    );
}

// ---- truth ------------------------------------------------------------------

#[test]
fn truth_json_lists_objects_by_name_with_shortest_numbers() {
    let objects = names(&["mug", "jar"]);
    let order = truth::sorted_order(&objects);
    assert_eq!(order, [1, 0]);
    // mug at (0.25, -2.5, 0.0) turned by (0.5, 0.5, 0.5, 0.5); jar as in truth_bytes().
    let body = cat(&[
        &[0x00, 0xe1, 0xf5, 0x05, 0, 0, 0, 0],
        &[2],
        &F_0_25,
        &F_NEG_2_5,
        &F_0,
        &F_0_5,
        &F_0_5,
        &F_0_5,
        &F_0_5,
        &F_0_5,
        &F_1,
        &F_2,
        &F_1,
        &F_0,
        &F_0,
        &F_0,
    ]);
    let bytes = framed(b'T', &body);
    let Some((Frame::Truth(f), _)) = proto::next_frame(&bytes).unwrap() else {
        panic!("expected a truth frame")
    };
    let mut out = b"stale".to_vec();
    truth::write_truth_json(&mut out, &objects, &order, &f);
    assert_eq!(
        std::str::from_utf8(&out).unwrap(),
        r#"{"sim_time_ns":100000000,"objects":{"jar":{"pos":[0.5,1.0,2.0],"quat":[1.0,0.0,0.0,0.0]},"mug":{"pos":[0.25,-2.5,0.0],"quat":[0.5,0.5,0.5,0.5]}}}"#
    );
}

#[test]
fn truth_json_escapes_names_and_writes_null_for_non_finite_numbers() {
    let objects = names(&["a\"b"]);
    let nan = f64::NAN.to_le_bytes();
    let body = cat(&[&[0; 8], &[1], &nan, &F_0, &F_0, &F_1, &F_0, &F_0, &F_0]);
    let bytes = framed(b'T', &body);
    let Some((Frame::Truth(f), _)) = proto::next_frame(&bytes).unwrap() else {
        panic!("expected a truth frame")
    };
    let mut out = Vec::new();
    truth::write_truth_json(&mut out, &objects, &[0], &f);
    assert_eq!(
        std::str::from_utf8(&out).unwrap(),
        r#"{"sim_time_ns":0,"objects":{"a\"b":{"pos":[null,0.0,0.0],"quat":[1.0,0.0,0.0,0.0]}}}"#
    );
}

#[test]
fn truth_json_with_no_objects_is_an_empty_map() {
    let bytes = framed(b'T', &cat(&[&[0; 8], &[0]]));
    let Some((Frame::Truth(f), _)) = proto::next_frame(&bytes).unwrap() else {
        panic!("expected a truth frame")
    };
    let mut out = Vec::new();
    truth::write_truth_json(&mut out, &[], &[], &f);
    assert_eq!(out, br#"{"sim_time_ns":0,"objects":{}}"#);
}

// ---- session ----------------------------------------------------------------

#[test]
fn a_session_reads_the_hello_then_publishes_the_newest_frames() {
    let stream = cat(&[
        &hello_bytes(),
        &joints_bytes(),
        &truth_bytes(),
        &image_bytes(1),
    ]);
    let mut s = Session::default();
    let scan = s.scan(&stream).unwrap();
    assert!(scan.hello && scan.joints && scan.truth && !scan.bye);
    assert_eq!(scan.consumed, stream.len());
    assert_eq!(scan.superseded, 0);
    assert_eq!(s.world().unwrap().hello, expected_hello());

    let j = s.joints();
    assert_eq!(j.sim_time_ns, 10_000_000);
    assert_eq!(
        j.name_bytes,
        &[2, 0, 0, 0, 1, 0, 0, 0, b'a', 2, 0, 0, 0, b'b', b'c']
    );
    assert_eq!(j.position, &[1.0, 0.5]);
    assert_eq!(j.velocity, &[-2.5, 2.0]);
    assert_eq!(j.effort, &[0.25, -1.0]);

    assert_eq!(
        s.truth_json(),
        br#"{"sim_time_ns":100000000,"objects":{"jar":{"pos":[0.5,1.0,2.0],"quat":[1.0,0.0,0.0,0.0]}}}"#
    );

    assert_eq!(scan.images[0], None);
    let mark = scan.images[1].expect("a wrist image");
    assert_eq!(
        (mark.sim_time_ns, mark.width, mark.height),
        (200_000_000, 2, 1)
    );
    assert_eq!(
        &stream[mark.start..mark.end],
        &cat(&[&PNG_SIG, &[0xab, 0xcd]])[..]
    );
}

#[test]
fn a_session_maps_cameras_to_outputs_by_name() {
    // Cameras listed as wrist, front: hello index 0 feeds the wrist output.
    let body = cat(&[
        &[1, 0],
        &[0; 8],
        &[0],
        &[
            2, 5, b'w', b'r', b'i', b's', b't', 5, b'f', b'r', b'o', b'n', b't',
        ],
        &[0],
    ]);
    let stream = cat(&[&framed(b'H', &body), &image_bytes(0)]);
    let mut s = Session::default();
    let scan = s.scan(&stream).unwrap();
    assert_eq!(CAMERA_OUTPUTS[1], "wrist");
    assert!(scan.images[0].is_none());
    assert!(scan.images[1].is_some());
}

#[test]
fn a_newer_frame_of_a_kind_supersedes_the_older_one_and_is_counted() {
    let later = {
        let mut b = joints_bytes();
        b[5] = 0x81; // sim time 10_000_001
        b
    };
    let stream = cat(&[
        &hello_bytes(),
        &joints_bytes(),
        &later,
        &image_bytes(1),
        &image_bytes(1),
    ]);
    let mut s = Session::default();
    let scan = s.scan(&stream).unwrap();
    assert_eq!(scan.superseded, 2);
    assert_eq!(s.joints().sim_time_ns, 10_000_001);
    let second_image_start = stream.len() - image_bytes(1).len();
    assert!(scan.images[1].unwrap().start > second_image_start);
}

#[test]
fn a_session_leaves_a_partial_frame_for_the_next_scan() {
    let whole = cat(&[&hello_bytes(), &joints_bytes()]);
    let partial = &image_bytes(0)[..10];
    let stream = cat(&[&whole, partial]);
    let mut s = Session::default();
    let scan = s.scan(&stream).unwrap();
    assert_eq!(scan.consumed, whole.len());
    assert!(scan.images[0].is_none());
}

#[test]
fn a_session_sees_the_bye() {
    let stream = cat(&[&hello_bytes(), &[2, 0, 0, 0, b'B', 1]]);
    let scan = Session::default().scan(&stream).unwrap();
    assert!(scan.bye);
}

fn scan_err(stream: &[u8]) -> ProtoError {
    Session::default()
        .scan(stream)
        .expect_err("the stream must be refused")
}

#[test]
fn a_frame_before_the_hello_is_refused() {
    assert_eq!(scan_err(&joints_bytes()), ProtoError::MissingHello);
}

#[test]
fn a_second_hello_is_refused() {
    assert_eq!(
        scan_err(&cat(&[&hello_bytes(), &hello_bytes()])),
        ProtoError::SecondHello
    );
}

#[test]
fn a_frame_after_the_bye_is_refused() {
    assert_eq!(
        scan_err(&cat(&[
            &hello_bytes(),
            &[2, 0, 0, 0, b'B', 1],
            &joints_bytes()
        ])),
        ProtoError::AfterBye
    );
}

#[test]
fn a_hello_naming_one_joint_twice_is_refused() {
    let body = cat(&[&[1, 0], &[0; 8], &[2, 1, b'a', 1, b'a'], &[0], &[0]]);
    assert_eq!(
        scan_err(&framed(b'H', &body)),
        ProtoError::DuplicateName {
            what: "joint",
            name: "a".into()
        }
    );
}

#[test]
fn a_hello_naming_a_camera_this_node_does_not_publish_is_refused() {
    let body = cat(&[
        &[1, 0],
        &[0; 8],
        &[0],
        &[1, 4, b'r', b'e', b'a', b'r'],
        &[0],
    ]);
    assert_eq!(
        scan_err(&framed(b'H', &body)),
        ProtoError::UnknownCamera("rear".into())
    );
}

#[test]
fn a_joint_count_other_than_the_hello_is_refused() {
    let one = framed(b'J', &cat(&[&[0; 8], &[1], &F_1, &F_1, &F_1]));
    assert_eq!(
        scan_err(&cat(&[&hello_bytes(), &one])),
        ProtoError::CountMismatch {
            kind: 'J',
            expected: 2,
            got: 1
        }
    );
}

#[test]
fn an_object_count_other_than_the_hello_is_refused() {
    let none = framed(b'T', &cat(&[&[0; 8], &[0]]));
    assert_eq!(
        scan_err(&cat(&[&hello_bytes(), &none])),
        ProtoError::CountMismatch {
            kind: 'T',
            expected: 1,
            got: 0
        }
    );
}

#[test]
fn an_image_for_an_unlisted_camera_is_refused() {
    assert_eq!(
        scan_err(&cat(&[&hello_bytes(), &image_bytes(2)])),
        ProtoError::CameraIndex(2)
    );
}

#[test]
fn two_sessions_fed_the_same_bytes_agree() {
    let stream = cat(&[
        &hello_bytes(),
        &joints_bytes(),
        &truth_bytes(),
        &image_bytes(0),
    ]);
    let (mut a, mut b) = (Session::default(), Session::default());
    assert_eq!(a.scan(&stream).unwrap(), b.scan(&stream).unwrap());
    assert_eq!(a.joints(), b.joints());
    assert_eq!(a.truth_json(), b.truth_json());
}

// ---- frames split across reads, buffer compaction, failure counting --------

#[test]
fn a_frame_split_across_two_reads_is_read_whole_after_compaction() {
    let whole = cat(&[&hello_bytes(), &joints_bytes()]);
    let image = image_bytes(1);
    let mut buf = vec![0u8; 256];
    let first = cat(&[&whole, &image[..10]]);
    buf[..first.len()].copy_from_slice(&first);
    let mut filled = first.len();

    let mut s = Session::default();
    let scan = s.scan(&buf[..filled]).unwrap();
    assert_eq!(scan.consumed, whole.len());
    filled = crate::drop_front(&mut buf, filled, scan.consumed);
    assert_eq!(&buf[..filled], &image[..10]);

    buf[filled..filled + image.len() - 10].copy_from_slice(&image[10..]);
    filled += image.len() - 10;
    let scan = s.scan(&buf[..filled]).unwrap();
    assert_eq!(scan.consumed, image.len());
    let mark = scan.images[1].expect("the completed wrist image");
    assert_eq!(
        &buf[mark.start..mark.end],
        &cat(&[&PNG_SIG, &[0xab, 0xcd]])[..]
    );
}

#[test]
fn dropping_the_front_keeps_the_tail_in_order() {
    let mut buf = *b"abcdefgh";
    assert_eq!(crate::drop_front(&mut buf, 6, 4), 2);
    assert_eq!(&buf[..2], b"ef");
    assert_eq!(crate::drop_front(&mut buf, 2, 2), 0);
    assert_eq!(crate::drop_front(&mut buf, 3, 0), 3);
    assert_eq!(&buf[..3], b"efc");
}

#[test]
fn failures_are_loud_at_the_first_and_at_each_decade_of_the_total() {
    use cerulion_core::transport::failure_regime_latch::FailureRegimeLatch;
    let mut latch = FailureRegimeLatch::new();
    assert!(
        crate::record_failures(&mut latch, 1),
        "failure 1 opens the regime"
    );
    assert!(
        !crate::record_failures(&mut latch, 8),
        "failures 2 to 9 are quiet"
    );
    assert!(
        crate::record_failures(&mut latch, 1),
        "failure 10 is a decade"
    );
    assert!(
        !crate::record_failures(&mut latch, 89),
        "failures 11 to 99 are quiet"
    );
    assert!(
        crate::record_failures(&mut latch, 5),
        "a batch that crosses 100 is loud"
    );
    assert_eq!(latch.total_failures(), 104);
}

// ---- more error arms ----------------------------------------------------------

#[test]
fn a_frame_of_exactly_the_limit_waits_for_its_bytes() {
    let len = (MAX_FRAME_LEN as u32).to_le_bytes();
    assert_eq!(proto::next_frame(&cat(&[&len, b"I"])), Ok(None));
}

#[test]
fn a_joints_frame_longer_than_its_count_is_refused() {
    let body = cat(&[&[0; 8], &[0], &F_1]);
    assert_eq!(
        proto::next_frame(&framed(b'J', &body)),
        Err(ProtoError::BadLength {
            kind: 'J',
            expected: 9,
            got: 17
        })
    );
}

#[test]
fn a_hello_naming_a_camera_or_object_twice_is_refused() {
    let cameras = cat(&[
        &[1, 0],
        &[0; 8],
        &[0],
        &[
            2, 5, b'f', b'r', b'o', b'n', b't', 5, b'f', b'r', b'o', b'n', b't',
        ],
        &[0],
    ]);
    assert_eq!(
        scan_err(&framed(b'H', &cameras)),
        ProtoError::DuplicateName {
            what: "camera",
            name: "front".into()
        }
    );
    let objects = cat(&[&[1, 0], &[0; 8], &[0], &[0], &[2, 1, b'm', 1, b'm']]);
    assert_eq!(
        scan_err(&framed(b'H', &objects)),
        ProtoError::DuplicateName {
            what: "object",
            name: "m".into()
        }
    );
}

#[test]
fn a_hello_with_too_many_objects_is_refused() {
    let body = cat(&[&[1, 0], &[0; 8], &[0], &[0], &[MAX_NAMES as u8 + 1]]);
    assert_eq!(
        proto::next_frame(&framed(b'H', &body)),
        Err(ProtoError::TooManyNames(MAX_NAMES + 1))
    );
}

#[test]
fn a_target_with_more_positions_than_names_is_refused() {
    assert_eq!(
        refuse(&name_array(&["gripper"]), &[0.0, 1.0]),
        TargetRefusal::LengthMismatch {
            names: 1,
            positions: 2
        }
    );
}
