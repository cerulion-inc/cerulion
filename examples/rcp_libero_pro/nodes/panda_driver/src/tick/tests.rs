// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use crate::{
    motion::JointSample,
    tests::{ARM_MOVE, FINGER_MOVE, HOME, NAMES},
};
use cerulion_rcp::{CommandFrame, JointSample as Reading, MotionState, Observation, Outcome};
use cerulion_rcp::{OutcomeKind::*, StopMotion};

fn sample(ms: u64, position: Setpoints, velocity: Setpoints) -> Input {
    sample_with_effort(ms, position, velocity, ZERO)
}

fn sample_with_effort(
    ms: u64,
    position: Setpoints,
    velocity: Setpoints,
    effort: Setpoints,
) -> Input {
    Input::JointState(JointSample {
        stamp_ns: ms * 1_000_000,
        joints: std::array::from_fn(|i| Reading {
            position: position[i],
            velocity: velocity[i],
            effort: effort[i],
        }),
    })
}

fn command(json: &str) -> Input {
    Input::Command(CommandFrame::parse(json).unwrap())
}

#[derive(Default)]
struct Rig(Tick);

impl Rig {
    fn ingest(
        &mut self,
        ms: u64,
        mut inputs: Vec<(u64, Input)>,
        command_dropped: bool,
        joint_state_dropped: bool,
    ) -> Report {
        self.0
            .ingest(
                ms * 1_000_000,
                &mut inputs,
                command_dropped,
                joint_state_dropped,
            )
            .unwrap();
        let target = self.0.target().map(|(stamp, q)| (stamp, *q));
        let mut observations = Vec::new();
        let mut outcomes = Vec::new();
        while self.0.observation().is_some() || self.0.outcome().is_some() {
            if let Some(json) = self.0.outcome() {
                let outcome = Outcome::parse(json).unwrap();
                assert!(outcome.observation_seq <= self.0.sent_seq);
                outcomes.push(outcome);
            }
            if let Some(json) = self.0.observation() {
                observations.push(Observation::parse(json).unwrap());
            }
            self.0.published();
        }
        self.0.published();
        Report {
            target,
            observations,
            outcomes,
        }
    }

    fn step(&mut self, ms: u64, input: Input) -> Report {
        self.ingest(ms, vec![(ms, input)], false, false)
    }
}

struct Report {
    target: Option<(u64, Setpoints)>,
    observations: Vec<Observation>,
    outcomes: Vec<Outcome>,
}

impl Report {
    fn replies(&self) -> Vec<(u64, cerulion_rcp::OutcomeKind, Option<&str>)> {
        self.outcomes
            .iter()
            .map(|o| (o.call_id, o.outcome, o.reason.as_deref()))
            .collect()
    }
}

fn with_fingers(first: f64, second: f64) -> Setpoints {
    let mut q = HOME;
    q[7] = first;
    q[8] = second;
    q
}

const HOLD: &str = r#"{"call_id":3,"tool":"hold","args":{"stop_generation":0}}"#;
const STOP: &str = r#"{"call_id":4,"tool":"estop","args":{"reason":"stop","stop_generation":1}}"#;
const CLEAR: &str =
    r#"{"call_id":5,"tool":"estop_clear","args":{"reason":"clear","stop_generation":1}}"#;
const ZERO: Setpoints = [0.0; 9];

#[test]
fn seven_arm_joints_ramp_from_the_same_sim_stamp_with_distinct_speeds() {
    let mut rig = Rig::default();
    // Same wire stamp: the measurement comes before the command.
    let report = rig.ingest(
        0,
        vec![(3, command(ARM_MOVE)), (3, sample(100, HOME, ZERO))],
        false,
        false,
    );
    assert_eq!(report.target, Some((100_000_000, HOME)));
    let observations: Vec<_> = report
        .observations
        .iter()
        .map(|o| (o.seq, o.observed_at_ns, o.motion, o.operation))
        .collect();
    assert_eq!(
        observations,
        [
            (1, 100_000_000, MotionState::Idle, None),
            (2, 100_000_000, MotionState::Moving, Some(1)),
        ]
    );
    let halfway = [0.125, -0.375, 0.5, -1.125, 0.25, 1.25, -0.125, 0.04, 0.04];
    let report = rig.step(50, sample(225, HOME, ZERO));
    assert_eq!(report.target, Some((225_000_000, halfway)));
    assert!(report.outcomes.is_empty());

    let goals = [0.25, -0.5, 0.5, -1.25, 0.25, 1.5, -0.25, 0.04, 0.04];
    let too_far = [0.247, -0.5, 0.5, -1.25, 0.25, 1.5, -0.25, 0.04, 0.04];
    let report = rig.step(60, sample(350, too_far, [0.04; 9]));
    assert_eq!(report.target, Some((350_000_000, goals)));
    assert!(report.outcomes.is_empty());
    let arrived = [
        0.2485, -0.4985, 0.5015, -1.2485, 0.2485, 1.4985, -0.2485, 0.04, 0.04,
    ];
    let report = rig.step(70, sample(360, arrived, ZERO));
    assert_eq!(report.replies(), [(1, Completed, None)]);
    let out = &report.outcomes[0];
    assert_eq!(out.observation_seq, report.observations[0].seq);
    let joints = out.joints.as_ref().unwrap();
    assert_eq!(
        joints.keys().map(String::as_str).collect::<Vec<_>>(),
        NAMES[..7]
    );
    for i in 0..7 {
        assert_eq!(
            (joints[NAMES[i]].target, joints[NAMES[i]].final_position),
            (goals[i], arrived[i])
        );
    }
}

#[test]
fn both_fingers_must_reach_their_metre_tolerance_for_arrival() {
    for (from, goal, far, near, json) in [
        (0.04, 0.0, 0.015, 0.001, FINGER_MOVE),
        (
            0.0,
            0.04,
            0.025,
            0.0391,
            r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint1":{"position":0.04,"speed":0.125},"panda_finger_joint2":{"position":0.04,"speed":0.125}},"stop_generation":0}}"#,
        ),
    ] {
        let mut rig = Rig::default();
        rig.step(0, sample(0, with_fingers(from, from), ZERO));
        rig.step(1, command(json));
        let mut v = ZERO;
        v[8] = 0.003; // Moving for a finger, although it would be quiet for an arm joint.
        for ms in [400, 410, 420, 430, 440, 450] {
            let report = rig.step(ms - 380, sample(ms, with_fingers(goal, far), v));
            assert_eq!(
                report.target,
                Some((ms * 1_000_000, with_fingers(goal, goal)))
            );
            assert!(
                report.outcomes.is_empty(),
                "one distant finger blocks arrival"
            );
        }
        let report = rig.step(80, sample(460, with_fingers(near, near), ZERO));
        assert_eq!(report.replies(), [(2, Completed, None)]);
        let o = &report.outcomes[0];
        let joints = o.joints.as_ref().unwrap();
        for name in &NAMES[7..] {
            assert_eq!(
                (joints[*name].target, joints[*name].final_position),
                (goal, near)
            );
        }
    }
}

#[test]
fn an_obstructed_grasp_requires_consecutive_quiet_feedback_after_the_ramp() {
    let mut rig = Rig::default();
    rig.step(0, sample(0, HOME, ZERO));
    rig.step(1, command(FINGER_MOVE));
    let mut quiet = ZERO;
    quiet[7] = -0.0019;
    let mut noisy = quiet;
    noisy[8] = 0.002;
    let mut squeeze = ZERO;
    squeeze[7] = -10.0;
    squeeze[8] = -10.0;
    let blocked = with_fingers(0.018, 0.018);
    for (now, ms, v) in [
        (2, 200, quiet), // Still ramping.
        (3, 400, quiet),
        (4, 410, noisy), // The second finger resets the settling window.
        (5, 420, quiet),
        (6, 421, quiet),
        (7, 422, quiet),
        (8, 423, quiet),
        (9, 424, quiet), // Five samples, but only 4 ms of simulator time.
        (10, 459, quiet),
    ] {
        assert!(rig
            .step(now, sample_with_effort(ms, blocked, v, squeeze))
            .outcomes
            .is_empty());
    }
    let report = rig.step(11, sample_with_effort(460, blocked, quiet, squeeze));
    assert_eq!(report.replies(), [(2, Completed, None)]);
    assert_eq!(report.target, Some((460_000_000, with_fingers(0.0, 0.0))));
    let o = &report.outcomes[0];
    assert_eq!(o.stop.motion, StopMotion::Stopped);
    let joints = o.joints.as_ref().unwrap();
    for name in &NAMES[7..] {
        assert_eq!(
            (joints[*name].target, joints[*name].final_position),
            (0.0, 0.018)
        );
    }
}

const MEASURED: Setpoints = [0.03, -0.3, 0.41, -1.04, 0.09, 1.05, -0.06, 0.033, 0.034];

fn moving() -> Rig {
    let mut rig = Rig::default();
    rig.step(0, sample(0, HOME, ZERO));
    rig.step(1, command(ARM_MOVE));
    rig.step(100, sample(100, MEASURED, [0.03; 9]));
    rig
}

#[test]
fn hold_and_estop_freeze_all_joints_and_preempt_before_replying() {
    for (json, reason, id, latch, motion) in [
        (HOLD, "hold", 3, false, MotionState::Holding),
        (STOP, "estop", 4, true, MotionState::Stopped),
    ] {
        let mut rig = moving();
        let report = rig.step(101, command(json));
        assert_eq!(report.target, Some((100_000_000, MEASURED)));
        assert_eq!(
            report.replies(),
            [(1, Preempted, Some(reason)), (id, Completed, None)]
        );
        assert_eq!(report.observations[0].motion, motion);
        assert_eq!(report.observations[0].stop.latched, latch);
        assert!(report
            .outcomes
            .iter()
            .all(|o| o.observation_seq == report.observations[0].seq
                && o.stop.motion == StopMotion::Stopping));
        assert_eq!(rig.step(102, sample(102, HOME, ZERO)).target, None);
        if latch {
            let refusal = rig.step(103, command(ARM_MOVE));
            assert_eq!(refusal.replies(), [(1, Rejected, Some("estopped"))]);
            assert_eq!(refusal.target, None);
            let clear = rig.step(104, command(CLEAR));
            assert_eq!(clear.replies(), [(5, Completed, None)]);
            assert_eq!(clear.outcomes[0].stop.generation, 1);
            assert!(!clear.outcomes[0].stop.latched);
            let stale = rig.step(105, command(ARM_MOVE));
            assert_eq!(stale.replies(), [(1, Rejected, Some("stale_generation"))]);
            assert_eq!(stale.target, None);
            let fresh = ARM_MOVE.replace(r#""stop_generation":0"#, r#""stop_generation":1"#);
            assert_eq!(
                rig.step(106, command(&fresh)).target,
                Some((102_000_000, with_fingers(0.033, 0.034)))
            );
        }
    }
}

#[test]
fn drop_and_corruption_fence_the_batch_and_freeze_at_newest_retained_pose() {
    for (cmd_drop, state_drop, reason, needs_fresh_after) in [
        (true, false, "input_dropped", false),
        (false, true, "input_dropped", true),
        (false, false, "joint_state_unreadable", true),
    ] {
        let mut rig = moving();
        let mut inputs = vec![
            (2, command(CLEAR)),
            (1, sample(201, HOME, ZERO)),
            (3, sample(200, MEASURED, ZERO)),
        ];
        if !cmd_drop && !state_drop {
            inputs.push((4, Input::JointStateUnreadable));
        }
        let report = rig.ingest(101, inputs, cmd_drop, state_drop);
        assert_eq!(report.target, Some((201_000_000, HOME)));
        assert_eq!(
            report.replies(),
            [
                (1, Preempted, Some(reason)),
                (5, Rejected, Some("estop_overtaken"))
            ]
        );
        let stop = report.observations[0].stop;
        assert_eq!((stop.latched, stop.generation), (true, 1));
        if needs_fresh_after {
            // Trailing unreadable or dropped feedback must require a new valid sample before clear.
            assert_eq!(
                rig.step(102, command(CLEAR)).replies(),
                [(5, Rejected, Some("source_stale"))]
            );
            rig.step(103, sample(250, HOME, ZERO));
            assert_eq!(
                rig.step(104, command(CLEAR)).replies(),
                [(5, Completed, None)]
            );
        } else {
            assert_eq!(
                rig.step(102, command(CLEAR)).replies(),
                [(5, Completed, None)]
            );
        }
    }
}

#[test]
fn missing_or_nonadvancing_feedback_trips_once_and_clear_needs_fresh_state() {
    // A fresh advancing sample arriving right at the 500 ms boundary keeps motion alive.
    let mut on_time = moving();
    let fresh = on_time.step(600, sample(150, MEASURED, ZERO));
    assert!(fresh.outcomes.is_empty());
    assert!(fresh.target.is_some());

    let mut rig = moving();
    for (now, stamp) in [(250, 100), (400, 99), (599, 100)] {
        let report = rig.step(now, sample(stamp, HOME, ZERO));
        assert_eq!(report.target, None);
        assert!(report.outcomes.is_empty());
    }
    let report = rig.ingest(600, vec![], false, false);
    assert_eq!(
        report.replies(),
        [(1, Preempted, Some("joint_state_stale"))]
    );
    assert_eq!(report.target, Some((100_000_000, MEASURED)));
    let stop = report.observations[0].stop;
    assert_eq!((stop.latched, stop.generation), (true, 1));
    assert_eq!(rig.ingest(900, vec![], false, false).target, None);
    assert_eq!(
        rig.step(901, command(CLEAR)).replies(),
        [(5, Rejected, Some("source_stale"))]
    );
    assert_eq!(rig.step(902, sample(101, HOME, ZERO)).target, None);
    assert_eq!(
        rig.step(903, command(CLEAR)).replies(),
        [(5, Completed, None)]
    );
}

#[test]
fn stalled_arm_and_opening_fingers_never_complete_via_quiet_settling() {
    // Blocked arm stays moving even after many quiet samples past ramp completion.
    let mut arm = Rig::default();
    arm.step(0, sample(0, HOME, ZERO));
    arm.step(1, command(ARM_MOVE));
    for i in 0..10u64 {
        let ms = 1000 + i * 50;
        let report = arm.step(10 + i * 50, sample(ms, HOME, ZERO));
        assert!(report.outcomes.is_empty(), "blocked arm must not complete");
    }

    // Blocked opening fingers also require reaching target tolerance.
    let mut open = Rig::default();
    open.step(0, sample(0, with_fingers(0.0, 0.0), ZERO));
    let release = r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint1":{"position":0.04,"speed":0.125},"panda_finger_joint2":{"position":0.04,"speed":0.125}},"stop_generation":0}}"#;
    open.step(1, command(release));
    let stuck = with_fingers(0.015, 0.015);
    for i in 0..10u64 {
        let ms = 1000 + i * 50;
        let report = open.step(10 + i * 50, sample(ms, stuck, ZERO));
        assert!(
            report.outcomes.is_empty(),
            "blocked release must not complete"
        );
    }

    // Stalled closing fingers without closing actuator effort never complete.
    let mut no_force = Rig::default();
    no_force.step(0, sample(0, HOME, ZERO));
    no_force.step(1, command(FINGER_MOVE));
    let mut one_sided = ZERO;
    one_sided[7] = -10.0;
    for effort in [ZERO, one_sided] {
        for i in 0..10u64 {
            let ms = 1000 + i * 50;
            let report = no_force.step(
                10 + i * 50,
                sample_with_effort(ms, with_fingers(0.018, 0.018), ZERO, effort),
            );
            assert!(
                report.outcomes.is_empty(),
                "stalled closing move without full contact effort must not complete"
            );
        }
    }

    // A partial closing move (target > tolerance) never completes on contact alone.
    let mut partial = Rig::default();
    partial.step(0, sample(0, HOME, ZERO));
    let half_close = r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint1":{"position":0.01,"speed":0.1},"panda_finger_joint2":{"position":0.01,"speed":0.1}},"stop_generation":0}}"#;
    partial.step(1, command(half_close));
    let mut squeeze = ZERO;
    squeeze[7] = -12.0;
    squeeze[8] = -12.0;
    for i in 0..10u64 {
        let ms = 1000 + i * 50;
        let report = partial.step(
            10 + i * 50,
            sample_with_effort(ms, with_fingers(0.02, 0.02), ZERO, squeeze),
        );
        assert!(
            report.outcomes.is_empty(),
            "partial closing move must reach its commanded target"
        );
    }
}

#[test]
fn asymmetric_or_single_finger_targets_are_rejected() {
    let mut rig = Rig::default();
    rig.step(0, sample(0, HOME, ZERO));
    for bad in [
        r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint1":{"position":0.02,"speed":0.1}},"stop_generation":0}}"#,
        r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint2":{"position":0.02,"speed":0.1}},"stop_generation":0}}"#,
        r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint1":{"position":0.02,"speed":0.1},"panda_finger_joint2":{"position":0.03,"speed":0.1}},"stop_generation":0}}"#,
        r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint1":{"position":0.02,"speed":0.1},"panda_finger_joint2":{"position":0.02,"speed":0.05}},"stop_generation":0}}"#,
    ] {
        let report = rig.step(1, command(bad));
        assert_eq!(
            report.replies(),
            [(2, Rejected, Some("invalid_args"))],
            "{bad}"
        );
        assert_eq!(report.target, None);
    }
}

#[test]
fn camera_period_ticks_always_emit_an_observation() {
    let mut rig = Rig::default();
    // Advance starting at an arbitrary offset so sample_phase does not align with 200 ms.
    rig.step(0, sample(50, HOME, ZERO));
    rig.step(50, sample(100, HOME, ZERO));
    rig.step(100, sample(150, HOME, ZERO));
    let at_camera = rig.step(150, sample(200, HOME, ZERO));
    assert_eq!(at_camera.observations.len(), 1);
    assert_eq!(at_camera.observations[0].observed_at_ns, 200_000_000);
    let next_camera = rig.step(350, sample(400, HOME, ZERO));
    assert_eq!(next_camera.observations.len(), 1);
    assert_eq!(next_camera.observations[0].observed_at_ns, 400_000_000);
}

#[test]
fn refusal_paths_do_not_write_targets_or_replace_active_motion() {
    let mut rig = Rig::default();
    let no_pose = rig.step(0, command(ARM_MOVE));
    assert_eq!(no_pose.replies(), [(1, Rejected, Some("source_stale"))]);
    assert_eq!(no_pose.target, None);
    assert!(no_pose.observations.is_empty());
    rig.step(1, sample(0, HOME, ZERO));
    assert_eq!(
        rig.step(2, command(CLEAR)).replies(),
        [(5, Rejected, Some("estop_overtaken"))]
    );
    for (input, reason) in [
        (
            command(&ARM_MOVE.replace("panda_joint7", "other_joint")),
            "unknown_joint",
        ),
        (
            Input::Command(CommandFrame {
                call_id: 1,
                command: cerulion_rcp::Command::MoveJoints {
                    targets: Default::default(),
                    stop_generation: 0,
                },
            }),
            "invalid_args",
        ),
    ] {
        let report = rig.step(3, input);
        assert_eq!(report.replies(), [(1, Rejected, Some(reason))]);
        assert_eq!(report.target, None);
        assert!(report.observations.is_empty());
    }
    assert_eq!(rig.step(4, command(ARM_MOVE)).target, Some((0, HOME)));
    let busy = rig.step(5, command(FINGER_MOVE));
    assert_eq!(
        busy.replies(),
        [(2, Rejected, Some("operation_in_progress"))]
    );
    assert_eq!(busy.target, None);
}

#[test]
fn stops_without_feedback_and_synchronization_follow_the_generation_fence() {
    let mut rig = Rig::default();
    let report = rig.step(0, command(STOP));
    assert_eq!(report.replies(), [(4, Completed, None)]);
    assert_eq!(report.target, None);
    assert!(report.observations.is_empty());
    assert_eq!(
        rig.step(1, sample(12, HOME, ZERO)).target,
        Some((12_000_000, HOME))
    );
    let report = rig.step(2, command(HOLD));
    assert!(report.outcomes[0].stop.latched);
    let report = rig.step(3, command(STOP));
    assert_eq!(report.outcomes[0].stop.generation, 2);
    assert_eq!(
        rig.step(4, command(CLEAR)).replies(),
        [(5, Rejected, Some("estop_overtaken"))]
    );
    let max_stop = STOP.replace(
        r#""stop_generation":1"#,
        r#""stop_generation":18446744073709551615"#,
    );
    let max_clear = CLEAR.replace(
        r#""stop_generation":1"#,
        r#""stop_generation":18446744073709551615"#,
    );
    assert_eq!(
        rig.step(5, command(&max_stop)).outcomes[0].stop.generation,
        u64::MAX
    );
    let report = rig.step(6, command(&max_clear));
    assert_eq!(report.replies(), [(5, Rejected, Some("estop_overtaken"))]);
    assert!(report.outcomes[0].stop.latched);
}

#[test]
fn unreadable_commands_latch_and_refuse_a_retained_clear() {
    let mut rig = moving();
    let report = rig.ingest(
        101,
        vec![(1, Input::CommandUnreadable(Some(7))), (2, command(CLEAR))],
        false,
        false,
    );
    assert_eq!(report.target, Some((100_000_000, MEASURED)));
    assert_eq!(
        report.replies(),
        [
            (1, Preempted, Some("command_unreadable")),
            (7, Rejected, Some("command_unreadable")),
            (5, Rejected, Some("estop_overtaken"))
        ]
    );
    assert_eq!(
        rig.step(102, command(CLEAR)).replies(),
        [(5, Completed, None)]
    );
}
