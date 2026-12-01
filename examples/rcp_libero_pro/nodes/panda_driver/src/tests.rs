// SPDX-License-Identifier: AGPL-3.0-only

use super::*;
use cerulion_rcp::{MotionState, Observation, Outcome, OutcomeKind};
use std::sync::Arc;

// Isolated in-process transport for reading the real node output ports.
use cerulion_core::testing::TestTransport;

pub(crate) const NAMES: [&str; 9] = [
    "panda_joint1",
    "panda_joint2",
    "panda_joint3",
    "panda_joint4",
    "panda_joint5",
    "panda_joint6",
    "panda_joint7",
    "panda_finger_joint1",
    "panda_finger_joint2",
];
pub(crate) const HOME: [f64; 9] = [0.0, -0.25, 0.5, -1.0, 0.25, 1.0, 0.0, 0.04, 0.04];
pub(crate) const ARM_MOVE: &str = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"panda_joint7":{"position":-0.25,"speed":1.0},"panda_joint2":{"position":-0.5,"speed":1.0},"panda_joint1":{"position":0.25,"speed":1.0},"panda_joint4":{"position":-1.25,"speed":1.0},"panda_joint3":{"position":0.5,"speed":0.5},"panda_joint5":{"position":0.25,"speed":1.0},"panda_joint6":{"position":1.5,"speed":2.0}},"stop_generation":0}}"#;
pub(crate) const FINGER_MOVE: &str = r#"{"call_id":2,"tool":"move_joints","args":{"targets":{"panda_finger_joint2":{"position":0.0,"speed":0.125},"panda_finger_joint1":{"position":0.0,"speed":0.125}},"stop_generation":0}}"#;

pub(crate) fn names(names: &[&str]) -> Vec<u8> {
    let mut bytes = (names.len() as u32).to_le_bytes().to_vec();
    for name in names {
        bytes.extend((name.len() as u32).to_le_bytes());
        bytes.extend(name.as_bytes());
    }
    bytes
}

pub(crate) fn header(sec: i32, nsec: u32) -> [u8; 16] {
    let mut bytes = [0; 16];
    bytes[..4].copy_from_slice(&sec.to_le_bytes());
    bytes[4..8].copy_from_slice(&nsec.to_le_bytes());
    bytes[8..12].copy_from_slice(&16_u32.to_le_bytes());
    bytes
}

#[test]
fn two_virtual_clock_runs_publish_identical_bytes_on_all_three_ports() {
    let run = || {
        let tt = TestTransport::new();
        let publisher = |port| tt.publisher(port, MaxSliceLen::const_new(4096), 0);
        let mut command = publisher("command");
        let mut feedback = publisher("joint_state");
        let outputs = ["joint_target", "observation", "outcome"];
        let pubs = outputs
            .into_iter()
            .map(|port| (port.to_owned(), AnyPublisher::Ipc(publisher(port))))
            .collect();
        let mut subs = outputs.map(|port| tt.subscriber(port));
        let inputs = ["command", "joint_state"]
            .into_iter()
            .map(|port| (port.to_owned(), AnySubscriber::Ipc(tt.subscriber(port))))
            .collect();
        let clock = Arc::new(VirtualClock::new());
        let mut node = PandaDriverEntry::new();
        node.init(NodeContext::with_runtime_env(
            pubs,
            inputs,
            clock.clone(),
            ShutdownSignal::new(),
            Arc::default(),
        ))
        .unwrap();

        let actual = [0.03, -0.3, 0.41, -1.04, 0.09, 1.05, -0.06, 0.033, 0.034];
        let ramp = [0.125, -0.375, 0.5, -1.125, 0.25, 1.25, -0.125, 0.04, 0.04];
        let expected_names = names(&NAMES);
        let mut bytes: [Vec<Vec<u8>>; 3] = Default::default();
        let input_ports = ["command".to_owned(), "joint_state".to_owned()];
        for i in 0..6 {
            clock.advance_ms(10);
            match i {
                0 | 2 => {
                    let (ns, q) = if i == 0 {
                        (0, HOME)
                    } else {
                        (125_000_000, actual)
                    };
                    let mut writer = feedback.loan_proxy::<JointState>().unwrap();
                    writer.set_header_bytes(&header(1, ns)).unwrap();
                    writer.set_name_bytes(&expected_names).unwrap();
                    writer.set_position(&q).unwrap();
                    writer.set_velocity(&[0.0; 9]).unwrap();
                    writer.set_effort(&[0.0; 9]).unwrap();
                }
                1 | 3 => {
                    let mut writer = command.loan_proxy::<RosString>().unwrap();
                    let text = if i == 1 {
                        ARM_MOVE
                    } else {
                        r#"{"call_id":4,"tool":"estop","args":{"reason":"stop","stop_generation":1}}"#
                    };
                    writer.set_data(text).unwrap();
                }
                _ => {}
            }
            node.snapshot_inputs(&input_ports);
            node.tick().unwrap();
            let [target, observation, outcome] = &mut subs;
            let q = target
                .try_view_raw(|frame| {
                    let payload = &frame[WireHeader::SIZE..];
                    bytes[0].push(payload.to_vec());
                    let msg = JointState::build_reader(payload);
                    assert_eq!(msg.name_bytes(), expected_names);
                    assert!(msg.velocity().is_empty() && msg.effort().is_empty());
                    (msg.header_bytes().to_vec(), msg.position().to_vec())
                })
                .unwrap();
            let expected_q = match i {
                0 | 1 => Some((header(1, 0).to_vec(), HOME.to_vec())),
                2 => Some((header(1, 125_000_000).to_vec(), ramp.to_vec())),
                3 => Some((header(1, 125_000_000).to_vec(), actual.to_vec())),
                _ => None,
            };
            assert_eq!(q, expected_q);

            let obs = observation
                .try_view_raw(|frame| {
                    let payload = &frame[WireHeader::SIZE..];
                    bytes[1].push(payload.to_vec());
                    let obs = Observation::parse(RosString::build_reader(payload).data().unwrap())
                        .unwrap();
                    assert_eq!(
                        obs.joints.keys().map(String::as_str).collect::<Vec<_>>(),
                        NAMES
                    );
                    (obs.seq, obs.observed_at_ns, obs.motion, obs.stop.latched)
                })
                .unwrap();
            assert_eq!(
                obs,
                match i {
                    0 => Some((1, 1_000_000_000, MotionState::Idle, false)),
                    1 => Some((2, 1_000_000_000, MotionState::Moving, false)),
                    3 => Some((3, 1_125_000_000, MotionState::Stopped, true)),
                    _ => None,
                }
            );
            let out = outcome
                .try_view_raw(|frame| {
                    let payload = &frame[WireHeader::SIZE..];
                    bytes[2].push(payload.to_vec());
                    let out =
                        Outcome::parse(RosString::build_reader(payload).data().unwrap()).unwrap();
                    assert_eq!((out.observation_seq, out.stop.generation), (3, 1));
                    (out.call_id, out.outcome)
                })
                .unwrap();
            assert_eq!(
                out,
                match i {
                    4 => Some((1, OutcomeKind::Preempted)),
                    5 => Some((4, OutcomeKind::Completed)),
                    _ => None,
                }
            );
        }
        bytes
    };
    assert_eq!(run(), run());
}
