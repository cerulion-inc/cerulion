// SPDX-License-Identifier: AGPL-3.0-only
//! Hand-written oracle, refusal, validation, and determinism tests for RCP driver frames.

use cerulion_rcp::{
    Command, CommandFrame, FrameError, IndexMap, JointResult, JointSample, JointTarget,
    MotionState, Observation, ObservedStop, Outcome, OutcomeKind, StopMotion, StopStatus,
    ValidatedCommandFrame,
};

fn jmap<V, const N: usize>(e: [(&str, V); N]) -> IndexMap<String, V> {
    e.into_iter().map(|(k, v)| (k.into(), v)).collect()
}
fn jt(position: f64, speed: f64) -> JointTarget {
    JointTarget { position, speed }
}
fn jr(target: f64, final_position: f64) -> JointResult {
    JointResult {
        target,
        final_position,
    }
}
fn js(position: f64, velocity: f64, effort: f64) -> JointSample {
    JointSample {
        position,
        velocity,
        effort,
    }
}
fn move_cmd(call_id: u64, targets: IndexMap<String, JointTarget>, stop_gen: u64) -> CommandFrame {
    let command = Command::MoveJoints {
        targets,
        stop_generation: stop_gen,
    };
    CommandFrame { call_id, command }
}
fn out(
    call_id: u64,
    outcome: OutcomeKind,
    reason: Option<&str>,
    observation_seq: u64,
    joints: Option<IndexMap<String, JointResult>>,
    (latched, generation, motion): (bool, u64, StopMotion),
) -> Outcome {
    let reason = reason.map(Into::into);
    let stop = StopStatus {
        latched,
        generation,
        motion,
    };
    Outcome {
        call_id,
        outcome,
        reason,
        observation_seq,
        joints,
        stop,
    }
}
fn obs(
    seq: u64,
    observed_at_ns: u64,
    joints: IndexMap<String, JointSample>,
    (latched, generation): (bool, u64),
    motion: MotionState,
    operation: Option<u64>,
) -> Observation {
    let stop = ObservedStop {
        latched,
        generation,
    };
    Observation {
        seq,
        observed_at_ns,
        joints,
        stop,
        motion,
        operation,
    }
}
fn assert_json_err<T: std::fmt::Debug>(inputs: &[&str], parse: fn(&str) -> Result<T, FrameError>) {
    for input in inputs {
        assert!(
            matches!(parse(input), Err(FrameError::Json(_))),
            "input: {input}"
        );
    }
}
fn assert_bad(v: Result<(), FrameError>, j: Result<String, FrameError>, want: FrameError) {
    assert_eq!(v, Err(want.clone()));
    assert_eq!(j, Err(want));
}

#[test]
fn command_frame_variants_round_trip_exact_oracle_bytes() {
    let multi = jmap([
        ("wrist_roll", jt(-0.25, 1.5)),
        ("shoulder_pan", jt(0.5, 1.0)),
        ("gripper", jt(0.125, 0.5)),
    ]);
    let max_t = jmap([("j1", jt(0.0, f64::MIN_POSITIVE))]);
    let cmd = |call_id, command| CommandFrame { call_id, command };
    let estop = |r: &str, g| Command::Estop {
        reason: r.into(),
        stop_generation: g,
    };
    let clear = Command::EstopClear {
        reason: "workspace clear".into(),
        stop_generation: 8,
    };
    let cases = [
        (
            r#"{"call_id":42,"tool":"move_joints","args":{"targets":{"wrist_roll":{"position":-0.25,"speed":1.5},"shoulder_pan":{"position":0.5,"speed":1.0},"gripper":{"position":0.125,"speed":0.5}},"stop_generation":3}}"#,
            move_cmd(42, multi, 3),
        ),
        (
            r#"{"call_id":43,"tool":"hold","args":{"stop_generation":7}}"#,
            cmd(43, Command::Hold { stop_generation: 7 }),
        ),
        (
            r#"{"call_id":44,"tool":"estop","args":{"reason":"operator stop","stop_generation":8}}"#,
            cmd(44, estop("operator stop", Some(8))),
        ),
        (
            r#"{"call_id":45,"tool":"estop","args":{"reason":"legacy stop"}}"#,
            cmd(45, estop("legacy stop", None)),
        ),
        (
            r#"{"call_id":46,"tool":"estop_clear","args":{"reason":"workspace clear","stop_generation":8}}"#,
            cmd(46, clear),
        ),
        (
            r#"{"call_id":9007199254740991,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0,"speed":2.2250738585072014e-308}},"stop_generation":18446744073709551615}}"#,
            move_cmd((1u64 << 53) - 1, max_t, u64::MAX),
        ),
    ];
    for (oracle, expected) in cases {
        let parsed = CommandFrame::parse(oracle).expect(oracle);
        assert_eq!(parsed, expected, "oracle: {oracle}");
        assert_eq!(parsed.to_json().expect(oracle), oracle);

        let checked = ValidatedCommandFrame::parse(oracle).expect(oracle);
        assert_eq!(checked.call_id, expected.call_id);
        assert_eq!(checked.as_frame(), &expected);
        assert_eq!(checked.to_json().expect(oracle), oracle);
        assert_eq!(ValidatedCommandFrame::try_from(expected), Ok(checked));
    }

    // Explicit null stop_generation omits the key on write; reordered keys keep targets order.
    let rewrite = |s| CommandFrame::parse(s).expect(s).to_json().expect(s);
    let null_gen =
        r#"{"call_id":45,"tool":"estop","args":{"reason":"legacy","stop_generation":null}}"#;
    assert_eq!(
        rewrite(null_gen),
        r#"{"call_id":45,"tool":"estop","args":{"reason":"legacy"}}"#
    );
    let reordered = r#"{"args":{"stop_generation":5,"targets":{"z_joint":{"speed":2,"position":-1},"a_joint":{"position":0,"speed":1}}},"tool":"move_joints","call_id":100}"#;
    let canonical = r#"{"call_id":100,"tool":"move_joints","args":{"targets":{"z_joint":{"position":-1.0,"speed":2.0},"a_joint":{"position":0.0,"speed":1.0}},"stop_generation":5}}"#;
    assert_eq!(rewrite(reordered), canonical);
}

#[test]
fn invalid_command_frames_cannot_construct_validated_frames() {
    let empty = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{},"stop_generation":0}}"#;
    assert_eq!(
        ValidatedCommandFrame::parse(empty),
        Err(FrameError::EmptyTargets)
    );
    assert_eq!(
        ValidatedCommandFrame::try_new(move_cmd(1, IndexMap::new(), 0)),
        Err(FrameError::EmptyTargets)
    );
    assert_eq!(
        ValidatedCommandFrame::try_from(move_cmd(1, jmap([("j1", jt(f64::NAN, 1.0))]), 0)),
        Err(FrameError::NonFinite {
            field: "targets.j1.position".into()
        })
    );

    let checked =
        ValidatedCommandFrame::try_new(move_cmd(1, jmap([("j1", jt(0.0, 1.0))]), 0)).unwrap();
    let mut frame = checked.into_inner();
    frame.call_id = 1 << 53;
    assert!(ValidatedCommandFrame::try_from(frame).is_err());
}

#[test]
fn outcome_variants_round_trip_exact_oracle_bytes() {
    use OutcomeKind::*;
    use StopMotion::*;
    let joints = jmap([
        ("shoulder_pan", jr(0.5, 0.499)),
        ("gripper", jr(0.25, 0.24)),
    ]);
    let cases = [
        (
            r#"{"call_id":42,"outcome":"completed","observation_seq":120,"joints":{"shoulder_pan":{"target":0.5,"final":0.499},"gripper":{"target":0.25,"final":0.24}},"stop":{"latched":false,"generation":3,"motion":"stopped"}}"#,
            out(42, Completed, None, 120, Some(joints), (false, 3, Stopped)),
        ),
        (
            r#"{"call_id":2,"outcome":"preempted","reason":"estop","observation_seq":11,"stop":{"latched":true,"generation":1,"motion":"stopping"}}"#,
            out(2, Preempted, Some("estop"), 11, None, (true, 1, Stopping)),
        ),
        (
            r#"{"call_id":3,"outcome":"rejected","reason":"latched","observation_seq":12,"stop":{"latched":true,"generation":1,"motion":"stopped"}}"#,
            out(3, Rejected, Some("latched"), 12, None, (true, 1, Stopped)),
        ),
        (
            r#"{"call_id":9007199254740991,"outcome":"unknown","reason":"timeout","observation_seq":13,"stop":{"latched":true,"generation":2,"motion":"moving"}}"#,
            out(
                (1u64 << 53) - 1,
                Unknown,
                Some("timeout"),
                13,
                None,
                (true, 2, Moving),
            ),
        ),
    ];
    for (oracle, expected) in cases {
        let parsed = Outcome::parse(oracle).expect(oracle);
        assert_eq!(parsed, expected, "oracle: {oracle}");
        assert_eq!(parsed.to_json().expect(oracle), oracle);
    }

    let nulls = r#"{"call_id":9,"outcome":"completed","reason":null,"observation_seq":5,"joints":null,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#;
    let omitted = r#"{"call_id":9,"outcome":"completed","observation_seq":5,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#;
    assert_eq!(
        Outcome::parse(nulls)
            .expect("nulls")
            .to_json()
            .expect("ser"),
        omitted
    );
}

#[test]
fn observation_variants_round_trip_exact_oracle_bytes() {
    use MotionState::*;
    let multi = jmap([
        ("wrist_roll", js(0.1, -0.05, 0.2)),
        ("shoulder_pan", js(0.5, 0.0, 0.12)),
        ("gripper", js(0.25, 0.02, 1.4)),
    ]);
    let single = jmap([("shoulder_pan", js(0.0, 0.0, 0.0))]);
    let cases = [
        (
            r#"{"seq":120,"observed_at_ns":1500000000,"joints":{"wrist_roll":{"position":0.1,"velocity":-0.05,"effort":0.2},"shoulder_pan":{"position":0.5,"velocity":0.0,"effort":0.12},"gripper":{"position":0.25,"velocity":0.02,"effort":1.4}},"stop":{"latched":false,"generation":3},"motion":"moving","operation":42}"#,
            obs(120, 1_500_000_000, multi, (false, 3), Moving, Some(42)),
        ),
        (
            r#"{"seq":1,"observed_at_ns":10000000,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            obs(1, 10_000_000, IndexMap::new(), (false, 0), Idle, None),
        ),
        (
            r#"{"seq":2,"observed_at_ns":20000000,"joints":{},"stop":{"latched":false,"generation":1},"motion":"holding","operation":null}"#,
            obs(2, 20_000_000, IndexMap::new(), (false, 1), Holding, None),
        ),
        (
            r#"{"seq":3,"observed_at_ns":30000000,"joints":{"shoulder_pan":{"position":0.0,"velocity":0.0,"effort":0.0}},"stop":{"latched":true,"generation":2},"motion":"stopped","operation":null}"#,
            obs(3, 30_000_000, single, (true, 2), Stopped, None),
        ),
    ];
    for (oracle, expected) in cases {
        let parsed = Observation::parse(oracle).expect(oracle);
        assert_eq!(parsed, expected, "oracle: {oracle}");
        assert_eq!(parsed.to_json().expect(oracle), oracle);
    }
}

#[test]
fn command_caller_of_any_json_type_is_accepted_and_dropped() {
    let want_json = r#"{"call_id":99,"tool":"hold","args":{"stop_generation":2}}"#;
    let hold = CommandFrame {
        call_id: 99,
        command: Command::Hold { stop_generation: 2 },
    };
    let callers = [
        r#""iroh:ab12/acct:cd34""#,
        "42",
        "true",
        "null",
        r#"[1,"desk"]"#,
        r#"{"k":[true]}"#,
    ];
    for caller in callers {
        let input = format!(
            r#"{{"call_id":99,"tool":"hold","args":{{"stop_generation":2}},"caller":{caller}}}"#
        );
        let parsed = CommandFrame::parse(&input).expect(&input);
        assert_eq!(parsed, hold);
        assert_eq!(parsed.to_json().expect("ser"), want_json);
    }
}

#[test]
fn invalid_frames_are_refused_across_all_three_parsers() {
    for (tool, args) in [("set_torque", "{}"), ("HOLD", r#"{"stop_generation":0}"#)] {
        let s = format!(r#"{{"call_id":1,"tool":"{tool}","args":{args}}}"#);
        assert_eq!(
            CommandFrame::parse(&s),
            Err(FrameError::UnknownTool(tool.into()))
        );
    }
    let empty = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{},"stop_generation":0}}"#;
    assert_eq!(CommandFrame::parse(empty), Err(FrameError::EmptyTargets));
    for spd in ["0", "0.0", "-0.0", "-1.5"] {
        let s = format!(
            r#"{{"call_id":1,"tool":"move_joints","args":{{"targets":{{"shoulder_pan":{{"position":0.2,"speed":{spd}}}}},"stop_generation":0}}}}"#
        );
        assert_eq!(
            CommandFrame::parse(&s),
            Err(FrameError::NonPositiveSpeed {
                joint: "shoulder_pan".into()
            })
        );
    }

    assert_json_err(
        &[
            // Unknown key at root, in args, and in a joint target.
            r#"{"call_id":1,"tool":"hold","args":{"stop_generation":0},"extra":true}"#,
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0,"speed":1.0}},"stop_generation":0,"extra":1}}"#,
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0,"speed":1.0,"accel":2.0}},"stop_generation":0}}"#,
            r#"{"call_id":1,"tool":"hold","args":{"stop_generation":0,"reason":"x"}}"#,
            r#"{"call_id":1,"tool":"estop","args":{"reason":"x","extra":1}}"#,
            r#"{"call_id":1,"tool":"estop_clear","args":{"reason":"x","stop_generation":1,"extra":1}}"#,
            // Missing keys at root, args, and joint target.
            r#"{"tool":"hold","args":{"stop_generation":0}}"#,
            r#"{"call_id":1,"tool":"hold"}"#,
            r#"{"call_id":1,"tool":"move_joints","args":{"stop_generation":0}}"#,
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":0.0}},"stop_generation":0}}"#,
            r#"{"call_id":1,"tool":"estop","args":{"stop_generation":1}}"#,
            r#"{"call_id":1,"tool":"estop_clear","args":{"reason":"ok"}}"#,
            r#"{"call_id":1,"tool":"estop_clear","args":{"reason":"ok","stop_generation":null}}"#,
            r#"{"call_id":1,"tool":"estop_clear","args":{"stop_generation":1}}"#,
            // Wrong type, negative/fractional/overflow integers, non-finite JSON, truncated, trailing.
            "[]",
            r#"{"call_id":1,"tool":"hold","args":[]}"#,
            r#"{"call_id":-1,"tool":"hold","args":{"stop_generation":0}}"#,
            r#"{"call_id":18446744073709551616,"tool":"hold","args":{"stop_generation":0}}"#,
            r#"{"call_id":1,"tool":"hold","args":{"stop_generation":1.5}}"#,
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":"NaN","speed":1.0}},"stop_generation":0}}"#,
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":{"position":1e309,"speed":1.0}},"stop_generation":0}}"#,
            "",
            "{",
            r#"{"call_id":1,"tool":"hold","args":{"stop_generation":0}} trailing"#,
        ],
        CommandFrame::parse,
    );

    assert_json_err(
        &[
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"},"extra":1}"#,
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped","extra":1}}"#,
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"target":0.0,"final_position":0.0}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"call_id":1,"observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"joints":{"j1":{"target":0.0}},"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"call_id":1,"outcome":"failed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"call_id":-1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"call_id":1,"outcome":"completed","observation_seq":1.5,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"call_id":1,"outcome":"completed","reason":42,"observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"idle"}}"#,
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}} trailing"#,
            "{",
        ],
        Outcome::parse,
    );

    assert_json_err(
        &[
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null,"extra":1}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0,"motion":"stopped"},"motion":"idle","operation":null}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"velocity":0.0,"effort":0.0,"temp":25.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle"}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":0.0,"velocity":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            r#"{"seq":1.5,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            r#"{"seq":1,"observed_at_ns":-1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":"false","generation":0},"motion":"idle","operation":null}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"stopping","operation":null}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":"42"}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{"j1":{"position":NaN,"velocity":0.0,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#,
            r#"{"seq":1,"observed_at_ns":1,"joints":{},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null} trailing"#,
            "{",
        ],
        Observation::parse,
    );
}

#[test]
fn call_ids_at_the_json_limit_are_refused_on_read_and_write() {
    let command = r#"{"call_id":9007199254740992,"tool":"hold","args":{"stop_generation":0}}"#;
    let outcome = r#"{"call_id":9007199254740992,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#;
    assert!(CommandFrame::parse(command)
        .unwrap_err()
        .to_string()
        .contains("call_id"));
    assert!(Outcome::parse(outcome)
        .unwrap_err()
        .to_string()
        .contains("call_id"));
    assert!(serde_json::from_str::<Outcome>(outcome).is_err());

    for call_id in [1u64 << 53, u64::MAX] {
        let cmd = CommandFrame {
            call_id,
            command: Command::Hold { stop_generation: 0 },
        };
        let result = out(
            call_id,
            OutcomeKind::Completed,
            None,
            1,
            None,
            (false, 0, StopMotion::Stopped),
        );
        let want = FrameError::Json(format!("call_id {call_id} must be below 2^53"));
        assert_bad(cmd.validate(), cmd.to_json(), want.clone());
        assert_bad(result.validate(), result.to_json(), want);
        assert!(serde_json::to_string(&cmd).is_err());
        assert!(serde_json::to_string(&result).is_err());
    }
}

#[test]
fn in_memory_invalid_frames_are_refused_by_validate_and_to_json() {
    let empty = move_cmd(1, IndexMap::new(), 0);
    assert_bad(empty.validate(), empty.to_json(), FrameError::EmptyTargets);

    for bad_speed in [0.0, -0.0, -1.5] {
        let f = move_cmd(2, jmap([("gripper", jt(0.1, bad_speed))]), 0);
        let want = FrameError::NonPositiveSpeed {
            joint: "gripper".into(),
        };
        assert_bad(f.validate(), f.to_json(), want);
    }

    let nf = |field: &str| FrameError::NonFinite {
        field: field.into(),
    };
    let stop = (false, 0, StopMotion::Stopped);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (target, field) in [
            (jt(bad, 1.0), "targets.j1.position"),
            (jt(0.0, bad), "targets.j1.speed"),
        ] {
            let f = move_cmd(1, jmap([("j1", target)]), 0);
            assert_bad(f.validate(), f.to_json(), nf(field));
        }
        for (res, field) in [
            (jr(bad, 0.0), "joints.j1.target"),
            (jr(0.0, bad), "joints.j1.final"),
        ] {
            let j = Some(jmap([("j1", res)]));
            let f = out(1, OutcomeKind::Completed, None, 1, j, stop);
            assert_bad(f.validate(), f.to_json(), nf(field));
        }
        for (samp, field) in [
            (js(bad, 0.0, 0.0), "joints.j1.position"),
            (js(0.0, bad, 0.0), "joints.j1.velocity"),
            (js(0.0, 0.0, bad), "joints.j1.effort"),
        ] {
            let j = jmap([("j1", samp)]);
            let f = obs(1, 1, j, (false, 0), MotionState::Idle, None);
            assert_bad(f.validate(), f.to_json(), nf(field));
        }
    }
}

#[test]
fn serialization_is_byte_identical_and_preserves_joint_key_order() {
    let check = |a: String, b: String, oracle: &str| {
        assert_eq!(a.as_bytes(), b.as_bytes());
        assert_eq!(a, oracle);
    };
    let cj = jmap([("z_joint", jt(0.75, 2.0)), ("a_joint", jt(-0.5, 1.25))]);
    let c = move_cmd(7, cj, 1);
    check(
        c.to_json().unwrap(),
        c.to_json().unwrap(),
        r#"{"call_id":7,"tool":"move_joints","args":{"targets":{"z_joint":{"position":0.75,"speed":2.0},"a_joint":{"position":-0.5,"speed":1.25}},"stop_generation":1}}"#,
    );
    let oj = jmap([("z_joint", jr(-0.3, -0.295)), ("a_joint", jr(1.0, 1.0))]);
    let st = (false, 2, StopMotion::Stopping);
    let o = out(50, OutcomeKind::Preempted, Some("hold"), 99, Some(oj), st);
    check(
        o.to_json().unwrap(),
        o.to_json().unwrap(),
        r#"{"call_id":50,"outcome":"preempted","reason":"hold","observation_seq":99,"joints":{"z_joint":{"target":-0.3,"final":-0.295},"a_joint":{"target":1.0,"final":1.0}},"stop":{"latched":false,"generation":2,"motion":"stopping"}}"#,
    );
    let sj = jmap([
        ("z_joint", js(1.25, 0.0, -0.5)),
        ("a_joint", js(-0.75, 0.25, 0.0)),
    ]);
    let m = MotionState::Holding;
    let s = obs(77, 9_000_000_000, sj, (false, 4), m, None);
    check(
        s.to_json().unwrap(),
        s.to_json().unwrap(),
        r#"{"seq":77,"observed_at_ns":9000000000,"joints":{"z_joint":{"position":1.25,"velocity":0.0,"effort":-0.5},"a_joint":{"position":-0.75,"velocity":0.25,"effort":0.0}},"stop":{"latched":false,"generation":4},"motion":"holding","operation":null}"#,
    );
}

#[test]
fn every_frame_error_variant_formats_meaningful_message() {
    let errors = [
        FrameError::Json("unexpected eof".into()),
        FrameError::UnknownTool("bogus".into()),
        FrameError::EmptyTargets,
        FrameError::NonPositiveSpeed { joint: "j1".into() },
        FrameError::NonFinite {
            field: "targets.j1.position".into(),
        },
    ];
    for err in errors {
        let token = match &err {
            FrameError::Json(_) => "invalid frame JSON: unexpected eof",
            FrameError::UnknownTool(_) => "unknown command tool `bogus`",
            FrameError::EmptyTargets => "at least one joint",
            FrameError::NonPositiveSpeed { .. } => "joint `j1` speed must be positive",
            FrameError::NonFinite { .. } => "non-finite number in `targets.j1.position`",
        };
        assert!(err.to_string().contains(token), "got: {err}");
    }
}

#[test]
fn a_joint_named_twice_is_refused_in_every_joint_map() {
    let refused = |err: Result<(), FrameError>| {
        assert!(
            matches!(&err, Err(FrameError::Json(m)) if m.contains("joint `j1` appears twice")),
            "{err:?}"
        );
    };
    let target = r#"{"position":0.1,"speed":0.5}"#;
    refused(
        CommandFrame::parse(&format!(
            r#"{{"call_id":1,"tool":"move_joints","args":{{"targets":{{"j1":{target},"j1":{target}}},"stop_generation":0}}}}"#
        ))
        .map(drop),
    );
    let result = r#"{"target":0.1,"final":0.1}"#;
    let stop = r#"{"latched":false,"generation":0,"motion":"stopped"}"#;
    refused(
        Outcome::parse(&format!(
            r#"{{"call_id":1,"outcome":"completed","observation_seq":3,"joints":{{"j1":{result},"j1":{result}}},"stop":{stop}}}"#
        ))
        .map(drop),
    );
    let sample = r#"{"position":0.1,"velocity":0.0,"effort":0.0}"#;
    refused(
        Observation::parse(&format!(
            r#"{{"seq":3,"observed_at_ns":10,"joints":{{"j1":{sample},"j1":{sample}}},"stop":{{"latched":false,"generation":0}},"motion":"idle","operation":null}}"#
        ))
        .map(drop),
    );
    let no_joints =
        format!(r#"{{"call_id":1,"outcome":"completed","observation_seq":3,"stop":{stop}}}"#);
    assert_eq!(Outcome::parse(&no_joints).map(|o| o.joints), Ok(None));
}

#[test]
fn a_struct_written_as_an_array_is_refused() {
    let stop = r#"{"latched":false,"generation":0,"motion":"stopped"}"#;
    let target = r#"{"position":0.1,"speed":0.5}"#;
    for json in [
        r#"{"call_id":1,"tool":"hold","args":[0]}"#.to_string(),
        r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"j1":[0.1,0.5]},"stop_generation":0}}"#.to_string(),
        r#"[1,"hold",{"stop_generation":0}]"#.to_string(),
        format!(r#"{{"call_id":1,"tool":"move_joints","args":{{"targets":{{"j1":{target}}},"stop_generation":0}}}}"#)
            .replace(r#""stop_generation":0}}"#, r#""stop_generation":[0]}}"#),
    ] {
        assert!(matches!(CommandFrame::parse(&json), Err(FrameError::Json(_))), "{json}");
    }
    let outcome =
        r#"{"call_id":1,"outcome":"completed","observation_seq":3,"stop":[false,0,"stopped"]}"#;
    assert!(matches!(Outcome::parse(outcome), Err(FrameError::Json(_))));
    let observation = r#"{"seq":3,"observed_at_ns":10,"joints":{"j1":[0.1,0.0,0.0]},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#;
    assert!(matches!(
        Observation::parse(observation),
        Err(FrameError::Json(_))
    ));
    let fine = format!(
        r#"{{"call_id":1,"outcome":"completed","reason":"held [x]","observation_seq":3,"stop":{stop}}}"#
    );
    assert!(
        Outcome::parse(&fine).is_ok(),
        "a bracket inside a string is not an array"
    );
}
