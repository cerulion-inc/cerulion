// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use crate::tests::{header, names, HOME, NAMES};

#[test]
fn feedback_is_reordered_by_name_and_preserves_sim_time_and_readings() {
    let mut input_names = NAMES;
    input_names.reverse();
    let mut position = HOME;
    position.reverse();
    let velocity = [0.002, -0.001, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1];
    let effort = [1.0, 2.0, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9];
    let sample = joint_state(
        &header(1, 250_000_000),
        &names(&input_names),
        [&position, &velocity, &effort],
    )
    .unwrap();
    assert_eq!(sample.stamp_ns, 1_250_000_000);
    assert_eq!(sample.measured_positions(), HOME);
    assert_eq!(
        sample.joints.map(|j| j.velocity),
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, -0.001, 0.002]
    );
    assert_eq!(
        sample.joints.map(|j| j.effort),
        [0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 2.0, 1.0]
    );
}

#[test]
fn corrupt_feedback_is_refused_as_a_whole() {
    let h = header(0, 0);
    let canonical = names(&NAMES);
    let pos: &[f64] = &HOME;
    let length = "joint state array lengths differ";
    let value = "non-finite joint state value";
    let malformed = "invalid joint state name array";
    let mut extra = canonical.clone();
    extra.push(0);
    let mut invalid_utf8 = canonical.clone();
    invalid_utf8[8] = 0xff;
    let mut duplicate = NAMES;
    duplicate[8] = duplicate[7];
    let mut unknown = NAMES;
    unknown[8] = "other_joint";
    let mut nonfinite = HOME;
    nonfinite[8] = f64::NAN;
    for (stamp, names, values, error) in [
        (
            &h[..8],
            canonical.as_slice(),
            [pos; 3],
            "truncated joint state header",
        ),
        (
            &header(-1, 0),
            &canonical,
            [pos; 3],
            "negative joint state seconds",
        ),
        (
            &header(0, 1_000_000_000),
            &canonical,
            [pos; 3],
            "joint state nanoseconds out of range",
        ),
        (&h, &[], [pos; 3], malformed),
        (&h, &canonical[..5], [pos; 3], malformed),
        (&h, &canonical[..canonical.len() - 1], [pos; 3], malformed),
        (&h, &extra, [pos; 3], malformed),
        (&h, &invalid_utf8, [pos; 3], malformed),
        (
            &h,
            &names(&NAMES[..8]),
            [pos; 3],
            "joint state must name all nine Panda joints",
        ),
        (&h, &names(&duplicate), [pos; 3], "duplicate joint name"),
        (&h, &names(&unknown), [pos; 3], "unknown joint name"),
        (&h, &canonical, [&[], pos, pos], length),
        (&h, &canonical, [pos, &[], pos], length),
        (&h, &canonical, [pos, pos, &[]], length),
        (&h, &canonical, [&nonfinite, pos, pos], value),
        (&h, &canonical, [pos, &nonfinite, pos], value),
        (&h, &canonical, [pos, pos, &nonfinite], value),
    ] {
        assert_eq!(joint_state(stamp, names, values).unwrap_err(), error);
    }
}

#[test]
fn unreadable_commands_recover_only_unambiguous_call_ids() {
    let cases: &[(&[u8], Option<u64>)] = &[
        (b"{", None),
        (&[0xff], None),
        (b"[7]", None),
        (br#"{"call_id":7,"call_id":8,"tool":"hold"}"#, None),
        (br#"{"call_id":7,"tool":"hold","args":{}}"#, Some(7)),
        (br#"{"call_id":7,"tool":"move_joints","args":{"targets":{"panda_joint1":{"position":0.2,"speed":0}},"stop_generation":0}}"#, Some(7)),
    ];
    for &(bytes, expected) in cases {
        let (input, error) = command(std::str::from_utf8(bytes));
        assert!(error.is_some());
        assert!(matches!(input, Input::CommandUnreadable(id) if id == expected));
    }
}
