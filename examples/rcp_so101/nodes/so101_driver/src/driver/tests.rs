// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use OutcomeKind::{Completed, Preempted, Rejected, Unknown};

const HOME: [f64; 3] = [0.0, 1.0, 0.5];
const PAN: &[(&str, f64, f64)] = &[("pan", 1.0, 1.0)];

fn sample(ms: u64, pos: [f64; 3], vel: [f64; 3]) -> Input {
    let names = ["pan", "roll", "grip"].map(str::to_owned).into();
    let sample = JointSample::from_parts(ms * 1_000_000, names, [&pos, &vel, &[0.0, 0.0, 0.25]]);
    Input::JointState(sample.unwrap())
}

fn cmd(call_id: u64, command: Command) -> Input {
    Input::Command(CommandFrame { call_id, command })
}

fn movement(stop_generation: u64, specs: &[(&str, f64, f64)]) -> Input {
    let joints = specs
        .iter()
        .map(|&(n, position, speed)| (n.into(), JointTarget { position, speed }));
    let targets = joints.collect();
    let command = Command::MoveJoints {
        targets,
        stop_generation,
    };
    cmd(1, command)
}

fn hold(stop_generation: u64) -> Input {
    cmd(2, Command::Hold { stop_generation })
}

fn estop(stop_generation: Option<u64>) -> Input {
    let command = Command::Estop {
        reason: "stop".into(),
        stop_generation,
    };
    cmd(3, command)
}

fn clear(stop_generation: u64) -> Input {
    let command = Command::EstopClear {
        reason: "clear".into(),
        stop_generation,
    };
    cmd(4, command)
}

fn pose(d: &Driver) -> [f64; 3] {
    ["pan", "roll", "grip"].map(|name| d.setpoints()[name])
}

pub(crate) fn moving(generation: u64) -> Driver {
    let mut d = Driver::default();
    d.test_frame(sample(0, HOME, [0.0; 3]));
    if generation > 0 {
        d.test_frame(hold(generation));
    }
    d.test_frame(movement(generation, PAN));
    d.test_frame(sample(250, [0.125, 0.75, 0.5], [0.25; 3]));
    assert_eq!(pose(&d), [0.25, 1.0, 0.5]);
    d
}

fn stop_tuple(o: &Outcome) -> (bool, u64, StopMotion) {
    (o.stop.latched, o.stop.generation, o.stop.motion)
}

fn result(o: &Outcome) -> (u64, OutcomeKind, Option<&str>) {
    (o.call_id, o.outcome, o.reason.as_deref())
}

fn refusal(d: &mut Driver, input: Input, reason: &str) -> Outcome {
    let out = d.test_frame(input);
    assert_eq!(out.target_stamp, None);
    let [o]: [Outcome; 1] = out.outcomes.try_into().unwrap();
    assert_eq!((o.outcome, o.reason.as_deref()), (Rejected, Some(reason)));
    o
}

#[test]
fn measured_stamps_ramp_two_joints_and_hold_the_third() {
    let mut d = Driver::default();
    d.test_frame(sample(0, HOME, [0.0; 3]));
    d.test_frame(movement(0, &[("pan", 0.5, 2.0), ("roll", 0.75, 0.5)]));
    for (ms, pan, roll) in [(125, 0.25, 0.9375), (250, 0.5, 0.875), (375, 0.5, 0.8125)] {
        let out = d.test_frame(sample(ms, [pan, roll, 0.4], [0.25; 3]));
        assert_eq!(out.target_stamp, Some(ms * 1_000_000));
        assert_eq!(pose(&d), [pan, roll, 0.5]);
        assert!(out.outcomes.is_empty());
    }
    let out = d.test_frame(sample(500, [0.49, 0.765625, 0.4], [0.25; 3]));
    assert_eq!(pose(&d), [0.5, 0.75, 0.5]);
    let [end]: [Outcome; 1] = out.outcomes.try_into().unwrap();
    assert_eq!(result(&end), (1, Completed, None));
    assert_eq!(end.observation_seq, out.observation.unwrap().seq);
    let joints = end.joints.unwrap();
    assert_eq!(joints.len(), 2);
    for (n, target, final_pos) in [("pan", 0.5, 0.49), ("roll", 0.75, 0.765625)] {
        let joint = &joints[n];
        assert_eq!((joint.target, joint.final_position), (target, final_pos));
    }
    assert_eq!(d.operation(), None);
}

#[test]
fn ramp_completion_includes_tolerance_edge_but_excludes_moving_far_joints() {
    for (start, speed, ms, measured, done) in [
        (0.25, 1.0, 250, 0.02, true),
        (0.25, 1.0, 250, 0.0201, false),
        (0.25, 1.0, 300, 0.25, false),
        (0.0, 1.0, 10, 0.0, true),
        (0.25, f64::MAX, 10_000, 0.0, true),
    ] {
        let mut d = Driver::default();
        d.test_frame(sample(0, [start, 1.0, 0.5], [0.0; 3]));
        d.test_frame(movement(0, &[("pan", 0.0, speed)]));
        let out = d.test_frame(sample(ms, [measured, 1.0, 0.5], [0.25; 3]));
        assert_eq!(pose(&d), HOME);
        let verdict = out.outcomes.first().map(|o| o.outcome);
        assert_eq!(verdict, done.then_some(Completed));
        assert_eq!(d.operation(), (!done).then_some(1));
    }
}

#[test]
fn blocked_gripper_needs_five_consecutive_quiet_samples_after_the_ramp() {
    let mut d = Driver::default();
    d.test_frame(sample(0, HOME, [0.0; 3]));
    d.test_frame(movement(0, &[("grip", 1.0, 1.0)]));
    for ms in [100, 490, 500, 510, 520, 530, 540, 550] {
        let speed = if ms == 510 { 0.02 } else { 0.0 };
        let out = d.test_frame(sample(ms, [0.0, 1.0, 0.6], [speed, 0.0, 0.0]));
        assert!(out.outcomes.is_empty());
    }
    let out = d.test_frame(sample(560, [0.0, 1.0, 0.6], [0.0; 3]));
    let end = &out.outcomes[0];
    assert_eq!(
        (end.outcome, end.stop.motion),
        (Completed, StopMotion::Stopped)
    );
    assert_eq!(end.joints.as_ref().unwrap()["grip"].final_position, 0.6);
    assert_eq!(pose(&d), [0.0, 1.0, 1.0]);
}

#[test]
fn stale_stops_and_input_drop_preempt_and_freeze_every_setpoint() {
    for (input, reason, latched, generation, ack) in [
        (hold(1), "hold", false, 2, Some(2)),
        (estop(Some(1)), "estop", true, 2, Some(3)),
        (Input::FrameDropped, "input_dropped", true, 3, None),
    ] {
        let mut d = moving(2);
        let out = d.test_frame(input);
        assert_eq!(out.target_stamp, Some(250_000_000));
        assert_eq!(pose(&d), [0.125, 0.75, 0.5]);
        assert_eq!(d.operation(), None);
        let o = &out.outcomes[0];
        assert_eq!(result(o), (1, Preempted, Some(reason)));
        assert_eq!(stop_tuple(o), (latched, generation, StopMotion::Stopping));
        assert_eq!(o.observation_seq, out.observation.unwrap().seq);
        let reply = out.outcomes.get(1).map(result);
        assert_eq!(reply, ack.map(|id| (id, Completed, None)));
        if !latched {
            let resumed = d.test_frame(movement(generation, PAN));
            assert!(resumed.outcomes.is_empty());
            assert_eq!(resumed.target_stamp, Some(250_000_000));
            assert_eq!(d.operation(), Some(1));
        }
    }
}

#[test]
fn stops_without_feedback_have_no_targets_and_hold_keeps_the_latch() {
    let mut d = Driver::default();
    let move_pan = |gen| movement(gen, PAN);
    let first = refusal(&mut d, move_pan(0), "source_stale");
    assert_eq!(first.observation_seq, 0);
    for (input, latched, generation) in [(hold(0), false, 0), (estop(None), true, 1)] {
        let out = d.test_frame(input);
        assert!(out.observation.is_none() && out.target_stamp.is_none());
        let o = &out.outcomes[0];
        let stop = o.stop;
        assert_eq!(o.outcome, Completed);
        assert_eq!((stop.latched, stop.generation), (latched, generation));
    }
    d.test_frame(sample(0, HOME, [0.0; 3]));
    let hold = d.test_frame(hold(0));
    assert_eq!(
        stop_tuple(&hold.outcomes[0]),
        (true, 1, StopMotion::Stopped)
    );
    assert_eq!(d.test_frame(estop(None)).outcomes[0].stop.generation, 2);
    for gen in [1, 3] {
        refusal(&mut d, clear(gen), "estop_overtaken");
    }
    refusal(&mut d, move_pan(2), "estopped");
    let out = d.test_frame(clear(2));
    assert!(!out.outcomes[0].stop.latched);
    assert_eq!(out.target_stamp, None);
    refusal(&mut d, move_pan(1), "stale_generation");
    let resumed = d.test_frame(move_pan(2));
    assert!(resumed.outcomes.is_empty());
    assert_eq!(resumed.target_stamp, Some(0));
    assert_eq!(d.operation(), Some(1));
}

#[test]
fn refused_moves_and_old_measurements_do_not_write_setpoints() {
    let mut d = Driver::default();
    d.test_frame(sample(0, HOME, [0.0; 3]));
    for (target, reason) in [
        (&[("missing", 0.25, 1.0)][..], "unknown_joint"),
        (&[("grip", f64::NAN, 1.0)], "invalid_args"),
        (&[("grip", 0.25, f64::INFINITY)], "invalid_args"),
        (&[("grip", 0.25, 0.0)], "invalid_args"),
        (&[], "invalid_args"),
    ] {
        let o = refusal(&mut d, movement(0, target), reason);
        assert_eq!(o.observation_seq, 1);
        assert_eq!(pose(&d), HOME);
    }
    let mut d = moving(0);
    for ms in [250, 125] {
        let out = d.test_frame(sample(ms, [1.0, 1.0, 0.5], [0.0; 3]));
        assert_eq!(out, Outputs::default());
    }
    let second = movement(0, &[("grip", 1.0, 1.0)]);
    let o = refusal(&mut d, second, "operation_in_progress");
    assert_eq!((o.observation_seq, o.stop.motion), (3, StopMotion::Moving));
    assert_eq!(pose(&d), [0.25, 1.0, 0.5]);
}

#[test]
fn losing_a_commanded_joint_freezes_its_last_measured_pose() {
    let mut d = moving(0);
    let names = vec!["roll".into(), "grip".into()];
    let sample =
        JointSample::from_parts(500_000_000, names, [&[0.8125, 0.375], &[0.0; 2], &[0.0; 2]]);
    let out = d.test_frame(Input::JointState(sample.unwrap()));
    let why = "unknown_joint";
    assert_eq!(result(&out.outcomes[0]), (1, Unknown, Some(why)));
    assert_eq!(out.target_stamp, Some(500_000_000));
    assert_eq!(pose(&d), [0.125, 0.8125, 0.375]);
}

#[test]
fn typed_frames_are_deterministic_and_report_sim_time_and_effort() {
    for _ in 0..2 {
        let mut d = Driver::default();
        let mut out: Vec<_> = (0..=10)
            .map(|i| d.test_frame(sample(i * 10, HOME, [0.0; 3])))
            .collect();
        out.push(d.test_frame(movement(0, PAN)));
        out.push(d.test_frame(sample(250, [0.125, 1.0, 0.5], [0.25; 3])));
        out.push(d.test_frame(estop(Some(2))));
        let stamps: Vec<_> = out.iter().map(|o| o.target_stamp).collect();
        assert_eq!(
            stamps,
            [
                Some(0),
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                Some(100_000_000),
                Some(250_000_000),
                Some(250_000_000)
            ]
        );
        assert!(out[..13].iter().all(|o| o.outcomes.is_empty()));
        assert!(out[12].observation.is_none());
        let first = out[0].observation.as_ref().unwrap().to_json().unwrap();
        assert_eq!(
            first,
            r#"{"seq":1,"observed_at_ns":0,"joints":{"grip":{"position":0.5,"velocity":0.0,"effort":0.25},"pan":{"position":0.0,"velocity":0.0,"effort":0.0},"roll":{"position":1.0,"velocity":0.0,"effort":0.0}},"stop":{"latched":false,"generation":0},"motion":"idle","operation":null}"#
        );
        let observations = out[..11].iter().filter_map(|o| o.observation.as_ref());
        let stamps: Vec<_> = observations.map(|o| (o.seq, o.observed_at_ns)).collect();
        assert_eq!(stamps, [(1, 0), (2, 40_000_000), (3, 90_000_000)]);
        let moving = out[11].observation.as_ref().unwrap();
        assert_eq!(
            (
                moving.seq,
                moving.observed_at_ns,
                moving.operation,
                moving.motion
            ),
            (4, 100_000_000, Some(1), MotionState::Moving)
        );
        let stopped = out[13].observation.as_ref().unwrap();
        assert_eq!(
            (
                stopped.seq,
                stopped.observed_at_ns,
                stopped.operation,
                stopped.motion
            ),
            (5, 250_000_000, None, MotionState::Stopped)
        );
        assert_eq!((stopped.stop.latched, stopped.stop.generation), (true, 2));
        assert_eq!(
            out[13].outcomes.iter().map(result).collect::<Vec<_>>(),
            [(1, Preempted, Some("estop")), (3, Completed, None)]
        );
        for reply in &out[13].outcomes {
            assert_eq!(reply.observation_seq, 5);
            assert_eq!(stop_tuple(reply), (true, 2, StopMotion::Stopping));
        }
    }
}

#[test]
fn a_stop_freezes_a_joint_the_newest_sample_omits_at_its_last_measured_pose() {
    for stop in [estop(None), hold(0), Input::FrameDropped] {
        let mut d = moving(0);
        let partial =
            JointSample::from_parts(300_000_000, vec!["pan".into()], [&[0.2], &[0.25], &[0.0]]);
        d.test_frame(Input::JointState(partial.unwrap()));
        d.test_frame(stop);
        assert_eq!(
            pose(&d),
            [0.2, 0.75, 0.5],
            "roll and grip keep their last measured pose"
        );
    }
}

#[test]
fn an_exhausted_generation_cannot_clear_a_later_fault() {
    let mut d = moving(0);
    d.test_frame(estop(Some(u64::MAX)));
    d.test_frame(Input::FrameDropped);
    let reply = refusal(&mut d, clear(u64::MAX), "estop_overtaken");
    assert_eq!(stop_tuple(&reply), (true, u64::MAX, StopMotion::Stopping));
    assert_eq!(pose(&d), [0.125, 0.75, 0.5]);
}
