// SPDX-License-Identifier: AGPL-3.0-only

use std::fmt::Display;

use cerulion_rcp::CommandFrame;
use native_ros2_messages::std_msgs::HeaderShm;

use crate::{driver::Input, joint_names, motion::JointSample, NS_PER_SECOND};

#[derive(serde::Deserialize)]
struct CallId {
    call_id: u64,
}

pub(crate) fn command(raw: Result<&str, impl Display>) -> (Input, Option<String>) {
    let (call_id, error) = match raw {
        Ok(raw) => match CommandFrame::parse(raw) {
            Ok(frame) => {
                return (
                    Input::Command {
                        frame,
                        retained_after_drop: false,
                    },
                    None,
                )
            }
            Err(error) => {
                let call_id = serde_json::from_str::<CallId>(raw)
                    .ok()
                    .map(|id| id.call_id);
                (call_id, error.to_string())
            }
        },
        Err(error) => (None, error.to_string()),
    };
    (Input::CommandUnreadable(call_id), Some(error))
}

/// Empty velocity or effort arrays are refused.
pub(crate) fn joint_state(
    header: &[u8],
    names: &[u8],
    positions: &[f64],
    velocities: &[f64],
    efforts: &[f64],
) -> Result<JointSample, &'static str> {
    if header.len() < HeaderShm::OFFSET_TABLE_OFFSET + HeaderShm::OFFSET_TABLE_BYTES {
        return Err("truncated joint state header");
    }
    let header = HeaderShm::from_bytes(header);
    let sec = u64::try_from(header.stamp.sec).map_err(|_| "negative joint state seconds")?;
    let nsec = u64::from(header.stamp.nanosec);
    if nsec >= NS_PER_SECOND {
        return Err("joint state nanoseconds out of range");
    }
    JointSample::from_parts(
        sec * NS_PER_SECOND + nsec,
        joint_names::decode(names).ok_or("invalid joint state name array")?,
        positions,
        velocities,
        efforts,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::Driver;
    use cerulion_rcp::{MotionState, OutcomeKind};

    const HEADER: [u8; HeaderShm::OFFSET_TABLE_OFFSET + HeaderShm::OFFSET_TABLE_BYTES] =
        [0; HeaderShm::OFFSET_TABLE_OFFSET + HeaderShm::OFFSET_TABLE_BYTES];
    const NAME: &[u8] = b"\x01\0\0\0\x01\0\0\0a";

    #[test]
    fn malformed_joint_state_names_values_lengths_and_stamps_are_refused() {
        let mut negative = HEADER;
        negative[..4].copy_from_slice(&(-1_i32).to_le_bytes());
        let mut overflow = HEADER;
        overflow[4..8].copy_from_slice(&1_000_000_000_u32.to_le_bytes());
        let header = HEADER.as_slice();
        let one: &[f64] = &[1.0];
        let two: &[f64] = &[1.0, 2.0];
        for (h, names, p, v, e, error) in [
            (
                &header[..4],
                NAME,
                one,
                one,
                one,
                "truncated joint state header",
            ),
            (
                &negative,
                NAME,
                one,
                one,
                one,
                "negative joint state seconds",
            ),
            (
                &overflow,
                NAME,
                one,
                one,
                one,
                "joint state nanoseconds out of range",
            ),
            (
                header,
                b"\x01\0\0\0",
                one,
                one,
                one,
                "invalid joint state name array",
            ),
            (
                header,
                b"\0\0\0\0",
                &[],
                &[],
                &[],
                "empty joint state name array",
            ),
            (
                header,
                NAME,
                &[],
                one,
                one,
                "joint state array lengths differ",
            ),
            (
                header,
                NAME,
                one,
                &[],
                one,
                "joint state array lengths differ",
            ),
            (
                header,
                NAME,
                one,
                one,
                &[],
                "joint state array lengths differ",
            ),
            (
                header,
                NAME,
                &[f64::NAN],
                one,
                one,
                "non-finite joint state value",
            ),
            (
                header,
                NAME,
                one,
                &[f64::INFINITY],
                one,
                "non-finite joint state value",
            ),
            (
                header,
                NAME,
                one,
                one,
                &[f64::NEG_INFINITY],
                "non-finite joint state value",
            ),
            (
                header,
                b"\x01\0\0\0\0\0\0\0",
                one,
                one,
                one,
                "empty joint name",
            ),
            (
                header,
                b"\x02\0\0\0\x01\0\0\0a\x01\0\0\0a",
                two,
                two,
                two,
                "duplicate joint name",
            ),
        ] {
            assert_eq!(joint_state(h, names, p, v, e).unwrap_err(), error);
        }
        let valid = joint_state(header, NAME, &[0.25], &[0.5], &[0.75]).unwrap();
        let joint = valid.joints["a"];
        assert_eq!(
            (valid.stamp_ns, joint.position, joint.velocity, joint.effort),
            (0, 0.25, 0.5, 0.75)
        );
    }

    #[test]
    fn unreadable_commands_freeze_and_latch_and_reject_only_recoverable_ids() {
        let moving = br#"{"call_id":1,"tool":"move_joints","args":{"stop_generation":0,"targets":{"a":{"position":1.0,"speed":1.0}}}}"#;
        for (raw, id) in [
            (&b"{"[..], None),
            (b"\xff", None),
            (
                br#"{"call_id":7,"tool":"estop","args":{"reason":"stop","unknown":true}}"#,
                Some(7),
            ),
            (
                br#"{"call_id":7,"call_id":8,"tool":"estop","args":{"reason":"stop"}}"#,
                None,
            ),
        ] {
            let mut driver = Driver::default();
            driver.on_frame(Input::JointState(
                joint_state(&HEADER, NAME, &[0.0], &[0.0], &[0.0]).unwrap(),
            ));
            let started = driver.on_frame(command(std::str::from_utf8(moving)).0);
            assert_eq!(started.observation.unwrap().operation, Some(1));
            let mut quarter = HEADER;
            quarter[4..8].copy_from_slice(&250_000_000_u32.to_le_bytes());
            driver.on_frame(Input::JointState(
                joint_state(&quarter, NAME, &[0.125], &[0.25], &[0.0]).unwrap(),
            ));
            let (input, error) = command(std::str::from_utf8(raw));
            assert!(error.is_some());
            let stopped = driver.on_frame(input);
            let obs = stopped.observation.unwrap();
            assert_eq!(
                (obs.motion, obs.stop.latched, obs.stop.generation),
                (MotionState::Stopped, true, 1)
            );
            assert_eq!(stopped.setpoints.unwrap().1["a"], 0.125);
            let outcomes: Vec<_> = stopped
                .outcomes
                .iter()
                .map(|o| (o.call_id, o.outcome, o.reason.as_deref()))
                .collect();
            let mut expected = vec![(1, OutcomeKind::Preempted, Some("command_unreadable"))];
            expected.extend(id.map(|id| (id, OutcomeKind::Rejected, Some("command_unreadable"))));
            assert_eq!(outcomes, expected);
        }
    }
}
