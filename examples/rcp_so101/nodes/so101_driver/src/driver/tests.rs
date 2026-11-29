// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use cerulion_rcp::JointTarget;

fn sample(ms: u64, positions: [f64; 3], velocities: [f64; 3]) -> Input {
    Input::JointState(
        JointSample::from_parts(
            ms * 1_000_000,
            ["shoulder_pan", "wrist_roll", "gripper"]
                .map(str::to_owned)
                .into(),
            &positions,
            &velocities,
            &[0.0, 0.0, 0.25],
        )
        .expect("valid joint sample"),
    )
}

fn first_sample() -> Input {
    sample(0, [0.0, 1.0, 0.5], [0.0; 3])
}

fn command(call_id: u64, command: Command) -> Input {
    Input::Command {
        frame: CommandFrame { call_id, command },
        retained_after_drop: false,
    }
}

fn movement(call_id: u64, stop_generation: u64, targets: &[(&str, f64, f64)]) -> Input {
    command(
        call_id,
        Command::MoveJoints {
            targets: targets
                .iter()
                .map(|&(name, position, speed)| (name.into(), JointTarget { position, speed }))
                .collect(),
            stop_generation,
        },
    )
}

fn estop(call_id: u64, stop_generation: Option<u64>) -> Input {
    command(
        call_id,
        Command::Estop {
            reason: "stop".into(),
            stop_generation,
        },
    )
}

fn clear(call_id: u64, stop_generation: u64) -> Input {
    command(
        call_id,
        Command::EstopClear {
            reason: "clear".into(),
            stop_generation,
        },
    )
}

fn hold(call_id: u64, stop_generation: u64) -> Input {
    command(call_id, Command::Hold { stop_generation })
}

fn moving() -> Driver {
    let mut driver = Driver::default();
    driver.on_frame(first_sample());
    let started = driver.on_frame(movement(11, 0, &[("shoulder_pan", 1.0, 1.0)]));
    assert!(started.outcomes.is_empty());
    assert_eq!(started.observation.unwrap().operation, Some(11));
    let ramping = driver.on_frame(sample(250, [0.125, 0.75, 0.5], [0.25; 3]));
    assert_setpoints(&ramping, 250, [0.25, 1.0, 0.5]);
    driver
}

fn assert_setpoints(outputs: &Outputs, ms: u64, [shoulder, wrist, gripper]: [f64; 3]) {
    assert_eq!(
        outputs.setpoints,
        Some((
            ms * 1_000_000,
            Setpoints::from([
                ("gripper".into(), gripper),
                ("shoulder_pan".into(), shoulder),
                ("wrist_roll".into(), wrist),
            ]),
        ))
    );
}

fn assert_refusal(outputs: Outputs, call_id: u64, reason: &str, observation_seq: u64) {
    assert!(outputs.setpoints.is_none());
    let [outcome] = outputs.outcomes.as_slice() else {
        panic!("expected one rejection");
    };
    assert_eq!(outcome.call_id, call_id);
    assert_eq!(outcome.outcome, OutcomeKind::Rejected);
    assert_eq!(outcome.reason.as_deref(), Some(reason));
    assert_eq!(outcome.observation_seq, observation_seq);
}

#[test]
fn measured_stamps_ramp_each_commanded_joint_and_hold_the_other() {
    let mut driver = Driver::default();
    assert_setpoints(&driver.on_frame(first_sample()), 0, [0.0, 1.0, 0.5]);
    let started = driver.on_frame(movement(
        11,
        0,
        &[("shoulder_pan", 0.5, 2.0), ("wrist_roll", 0.75, 0.5)],
    ));
    assert_setpoints(&started, 0, [0.0, 1.0, 0.5]);
    let observation = started.observation.unwrap();
    assert_eq!(
        (observation.seq, observation.motion),
        (2, MotionState::Moving)
    );
    assert!(started.outcomes.is_empty());
    for (ms, shoulder, wrist) in [(125, 0.25, 0.9375), (250, 0.5, 0.875), (375, 0.5, 0.8125)] {
        let ramp = driver.on_frame(sample(ms, [shoulder, wrist, 0.4], [0.25; 3]));
        assert_setpoints(&ramp, ms, [shoulder, wrist, 0.5]);
        assert!(ramp.outcomes.is_empty());
    }

    let done = driver.on_frame(sample(500, [0.49, 0.765625, 0.4], [0.25; 3]));
    assert_setpoints(&done, 500, [0.5, 0.75, 0.5]);
    let obs = done.observation.unwrap();
    assert_eq!(
        (obs.seq, obs.observed_at_ns, obs.motion, obs.operation),
        (3, 500_000_000, MotionState::Idle, None)
    );
    assert_eq!(done.outcomes.len(), 1);
    assert_eq!(
        done.outcomes[0].to_json().unwrap(),
        r#"{"call_id":11,"outcome":"completed","observation_seq":3,"joints":{"shoulder_pan":{"target":0.5,"final":0.49},"wrist_roll":{"target":0.75,"final":0.765625}},"stop":{"latched":false,"generation":0,"motion":"stopping"}}"#
    );
    assert!(driver
        .on_frame(sample(510, [0.5, 0.75, 0.5], [0.0; 3]))
        .outcomes
        .is_empty());
}

#[test]
fn blocked_gripper_completes_after_five_consecutive_quiet_samples() {
    let mut driver = Driver::default();
    driver.on_frame(first_sample());
    driver.on_frame(movement(12, 0, &[("gripper", 1.0, 1.0)]));
    for (ms, shoulder_speed) in [
        (100, 0.0),
        (490, 0.0),
        (500, 0.0),
        (510, 0.02),
        (520, 0.0),
        (530, 0.0),
        (540, 0.0),
        (550, 0.0),
    ] {
        let step = driver.on_frame(sample(ms, [0.0, 1.0, 0.6], [shoulder_speed, 0.0, 0.0]));
        assert!(step.outcomes.is_empty(), "completed at {ms} ms");
    }
    let done = driver.on_frame(sample(560, [0.0, 1.0, 0.6], [0.0; 3]));
    assert_setpoints(&done, 560, [0.0, 1.0, 1.0]);
    let outcome = &done.outcomes[0];
    assert_eq!(outcome.outcome, OutcomeKind::Completed);
    assert_eq!(
        outcome.joints.as_ref().unwrap()["gripper"],
        JointResult {
            target: 1.0,
            final_position: 0.6
        }
    );
    assert_eq!(outcome.observation_seq, done.observation.unwrap().seq);
}

#[test]
fn estop_preempts_at_measured_pose_until_the_matching_clear() {
    let mut driver = moving();
    let stopped = driver.on_frame(estop(13, Some(2)));
    assert_setpoints(&stopped, 250, [0.125, 0.75, 0.5]);
    assert_eq!(stopped.observation.unwrap().motion, MotionState::Stopped);
    let [preempted, ack] = stopped.outcomes.as_slice() else {
        panic!("expected the move result and stop acknowledgement");
    };
    assert_eq!(
        (
            preempted.call_id,
            preempted.outcome,
            preempted.reason.as_deref(),
            preempted.observation_seq
        ),
        (11, OutcomeKind::Preempted, Some("estop"), 3)
    );
    assert_eq!(
        (ack.call_id, ack.outcome, ack.observation_seq),
        (13, OutcomeKind::Completed, 3)
    );
    assert_eq!(
        ack.stop,
        StopStatus {
            latched: true,
            generation: 2,
            motion: StopMotion::Stopping
        }
    );
    assert_refusal(
        driver.on_frame(movement(14, 2, &[("gripper", 1.0, 1.0)])),
        14,
        "estopped",
        3,
    );
    assert_refusal(driver.on_frame(clear(15, 1)), 15, "estop_overtaken", 3);
    assert_refusal(driver.on_frame(clear(16, 3)), 16, "estop_overtaken", 3);

    let cleared = driver.on_frame(clear(17, 2));
    assert!(cleared.setpoints.is_none());
    let observation = cleared.observation.unwrap();
    assert_eq!(
        (observation.motion, observation.operation),
        (MotionState::Holding, None)
    );
    assert!(!cleared.outcomes[0].stop.latched);
    assert_eq!(cleared.outcomes[0].outcome, OutcomeKind::Completed);
    assert_refusal(
        driver.on_frame(movement(18, 1, &[("gripper", 1.0, 1.0)])),
        18,
        "stale_generation",
        4,
    );
    for (input, reason, motion, latched) in [
        (hold(19, 1), "hold", MotionState::Holding, false),
        (estop(20, Some(1)), "estop", MotionState::Stopped, true),
    ] {
        assert!(driver
            .on_frame(movement(21, 2, &[("gripper", 1.0, 1.0)]))
            .outcomes
            .is_empty());
        let ramp = driver.on_frame(sample(
            driver.latest.as_ref().unwrap().stamp_ns / 1_000_000 + 250,
            [0.125, 0.75, 0.5],
            [0.25; 3],
        ));
        assert!(ramp.setpoints.is_some());
        let stopped = driver.on_frame(input);
        let obs = stopped.observation.unwrap();
        assert_eq!(
            (obs.motion, obs.stop.latched, obs.stop.generation),
            (motion, latched, 2)
        );
        assert_eq!(stopped.setpoints.unwrap().1["gripper"], 0.5);
        assert_eq!(stopped.outcomes[0].outcome, OutcomeKind::Preempted);
        assert_eq!(stopped.outcomes[0].reason.as_deref(), Some(reason));
        assert_eq!(stopped.outcomes[1].outcome, OutcomeKind::Completed);
    }
}

#[test]
fn hold_preempts_at_measured_pose_and_leaves_moves_open() {
    let mut driver = moving();
    let held = driver.on_frame(hold(22, 0));
    assert_setpoints(&held, 250, [0.125, 0.75, 0.5]);
    assert_eq!(held.observation.unwrap().motion, MotionState::Holding);
    assert_eq!(held.outcomes[0].reason.as_deref(), Some("hold"));
    assert_eq!(held.outcomes[0].outcome, OutcomeKind::Preempted);
    assert_eq!(held.outcomes[1].outcome, OutcomeKind::Completed);
    assert!(!held.outcomes[1].stop.latched);
    assert!(driver
        .on_frame(movement(23, 0, &[("shoulder_pan", 1.0, 1.0)]))
        .outcomes
        .is_empty());
}

#[test]
fn no_setpoints_before_feedback_even_if_estopped() {
    let mut driver = Driver::default();
    assert_refusal(
        driver.on_frame(movement(24, 0, &[("shoulder_pan", 1.0, 1.0)])),
        24,
        "source_stale",
        0,
    );
    let stopped = driver.on_frame(estop(25, None));
    assert!(stopped.setpoints.is_none());
    assert!(stopped.observation.is_none());
    assert_eq!(stopped.outcomes[0].stop.generation, 1);
    assert_eq!(stopped.outcomes[0].observation_seq, 0);
    assert_refusal(driver.on_frame(clear(26, 0)), 26, "estop_overtaken", 0);
    let first = driver.on_frame(first_sample());
    assert_setpoints(&first, 0, [0.0, 1.0, 0.5]);
    assert_eq!(first.observation.unwrap().motion, MotionState::Stopped);
    assert!(!driver.on_frame(clear(27, 1)).outcomes[0].stop.latched);
}

#[test]
fn input_drop_preempts_and_fences_even_a_matching_retained_clear() {
    let mut driver = moving();
    let stopped = driver.on_frame(Input::FrameDropped);
    assert_setpoints(&stopped, 250, [0.125, 0.75, 0.5]);
    assert_eq!(stopped.outcomes[0].reason.as_deref(), Some("input_dropped"));
    assert_eq!(stopped.outcomes[0].outcome, OutcomeKind::Preempted);
    assert!(stopped.outcomes[0].stop.latched);
    let Input::Command { frame, .. } = clear(28, 1) else {
        unreachable!()
    };
    assert_refusal(
        driver.on_frame(Input::Command {
            frame,
            retained_after_drop: true,
        }),
        28,
        "estop_overtaken",
        3,
    );
    assert_refusal(
        driver.on_frame(movement(29, 1, &[("gripper", 1.0, 1.0)])),
        29,
        "estopped",
        3,
    );
    assert!(!driver.on_frame(clear(30, 1)).outcomes[0].stop.latched);
}

#[test]
fn unknown_joint_and_invalid_targets_never_change_held_setpoints() {
    let mut driver = Driver::default();
    driver.on_frame(first_sample());
    for (name, position, speed, refusal) in [
        ("elbow_flex", 0.25, 1.0, "unknown_joint"),
        ("gripper", f64::NAN, 1.0, "invalid_args"),
        ("gripper", 0.25, f64::INFINITY, "invalid_args"),
        ("gripper", 0.25, 0.0, "invalid_args"),
    ] {
        assert_refusal(
            driver.on_frame(movement(31, 0, &[(name, position, speed)])),
            31,
            refusal,
            1,
        );
    }
    assert_refusal(driver.on_frame(movement(32, 0, &[])), 32, "invalid_args", 1);
    assert_setpoints(&driver.on_frame(hold(33, 0)), 0, [0.0, 1.0, 0.5]);
}

#[test]
fn repeated_and_backwards_samples_cannot_advance_or_replace_a_move() {
    let mut driver = moving();
    for ms in [250, 125] {
        let ignored = driver.on_frame(sample(ms, [1.0, 1.0, 0.5], [0.0; 3]));
        assert!(ignored.setpoints.is_none());
        assert!(ignored.observation.is_none());
        assert!(ignored.outcomes.is_empty());
    }
    assert_refusal(
        driver.on_frame(movement(34, 0, &[("gripper", 1.0, 1.0)])),
        34,
        "operation_in_progress",
        3,
    );
    assert_setpoints(&driver.on_frame(hold(35, 0)), 250, [0.125, 0.75, 0.5]);
}

#[test]
fn losing_a_commanded_joint_freezes_its_last_measured_pose() {
    let mut driver = moving();
    let partial = JointSample::from_parts(
        500_000_000,
        ["wrist_roll", "gripper"].map(str::to_owned).into(),
        &[0.8125, 0.375],
        &[0.0; 2],
        &[0.0; 2],
    )
    .unwrap();
    let lost = driver.on_frame(Input::JointState(partial));
    assert_eq!(
        (lost.outcomes[0].call_id, lost.outcomes[0].outcome),
        (11, OutcomeKind::Unknown)
    );
    assert_setpoints(&lost, 500, [0.125, 0.8125, 0.375]);
    assert_refusal(
        driver.on_frame(movement(36, 0, &[("shoulder_pan", 1.0, 1.0)])),
        36,
        "unknown_joint",
        3,
    );
}

#[test]
fn observation_reports_sim_time_and_effort_every_fifth_sample() {
    let mut driver = Driver::default();
    let first = driver.on_frame(first_sample()).observation.unwrap();
    assert_eq!(
        first.to_json().unwrap(),
        r#"{"seq":1,"observed_at_ns":0,"joints":{"gripper":{"position":0.5,"velocity":0.0,"effort":0.25},"shoulder_pan":{"position":0.0,"velocity":0.0,"effort":0.0},"wrist_roll":{"position":1.0,"velocity":0.0,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#
    );
    for ms in 1..=10 {
        let observation = driver
            .on_frame(sample(ms * 10, [0.0, 1.0, 0.5], [0.0; 3]))
            .observation;
        let expected = match ms {
            4 => Some((2, 40_000_000)),
            9 => Some((3, 90_000_000)),
            _ => None,
        };
        assert_eq!(
            observation.map(|obs| (obs.seq, obs.observed_at_ns)),
            expected
        );
    }
}

#[test]
fn identical_inputs_produce_identical_outcome_observation_and_setpoint_bytes() {
    let run = || {
        let mut driver = Driver::default();
        [
            first_sample(),
            movement(40, 0, &[("gripper", 1.0, 1.0)]),
            sample(125, [0.125, 0.75, 0.625], [0.25; 3]),
            estop(41, Some(2)),
            clear(42, 2),
            movement(43, 2, &[("wrist_roll", 0.5, 1.0)]),
            sample(375, [0.125, 0.5, 0.625], [0.0; 3]),
        ]
        .into_iter()
        .map(|input| {
            let out = driver.on_frame(input);
            let outcomes: Vec<_> = out.outcomes.iter().map(|v| v.to_json().unwrap()).collect();
            let observation = out.observation.map(|v| v.to_json().unwrap());
            let setpoints = out.setpoints.map(|(stamp, values)| {
                let names = crate::joint_names::encode(values.keys().map(String::as_str)).unwrap();
                let positions: Vec<_> = values.values().flat_map(|v| v.to_le_bytes()).collect();
                (stamp.to_le_bytes(), names, positions)
            });
            (outcomes, observation, setpoints)
        })
        .collect::<Vec<_>>()
    };
    let first = run();
    assert!(first[3].0[0].contains(r#""outcome":"preempted""#));
    assert!(first[6].0[0].contains(r#""outcome":"completed""#));
    assert_eq!(first, run());
}
