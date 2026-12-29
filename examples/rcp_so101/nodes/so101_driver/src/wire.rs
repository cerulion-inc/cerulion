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
    let raw = match raw {
        Ok(raw) => raw,
        Err(err) => return (Input::CommandUnreadable(None), Some(err.to_string())),
    };
    // The RCP JSON codec owns the strings and maps so commands can outlive the input loan.
    const LIMIT: u64 = 1 << 53;
    match CommandFrame::parse(raw) {
        Ok(frame) if frame.call_id < LIMIT => (Input::Command(frame), None),
        Ok(_) => (
            Input::CommandUnreadable(None),
            Some("call_id must be below 2^53".into()),
        ),
        Err(err) => {
            // A reply needs an unambiguous ID from a JSON object.
            let id = serde_json::from_str::<CallId>(raw)
                .ok()
                .filter(|_| raw.trim_start().starts_with('{'))
                .map(|id| id.call_id)
                .filter(|id| *id < LIMIT);
            (Input::CommandUnreadable(id), Some(err.to_string()))
        }
    }
}

/// Empty velocity or effort arrays are refused.
pub(crate) fn joint_state(
    header: &[u8],
    names: &[u8],
    values: [&[f64]; 3],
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
    // Own decoded joint names and readings so the latest pose outlives the input loan.
    JointSample::from_parts(
        sec * NS_PER_SECOND + nsec,
        joint_names::decode(names).ok_or("invalid joint state name array")?,
        values,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::tests::moving;
    use cerulion_rcp::{MotionState, OutcomeKind};

    const HEADER: [u8; HeaderShm::OFFSET_TABLE_OFFSET + HeaderShm::OFFSET_TABLE_BYTES] =
        [0; HeaderShm::OFFSET_TABLE_OFFSET + HeaderShm::OFFSET_TABLE_BYTES];
    const NAME: &[u8] = b"\x01\0\0\0\x01\0\0\0a";

    #[test]
    fn malformed_joint_state_names_values_lengths_and_stamps_are_refused() {
        let stamp = |offset: usize, word: [u8; 4]| {
            let mut header = HEADER;
            header[offset..offset + 4].copy_from_slice(&word);
            header
        };
        let negative = stamp(0, (-1_i32).to_le_bytes());
        let overflow = stamp(4, 1_000_000_000_u32.to_le_bytes());
        let h = HEADER.as_slice();
        let one: &[f64] = &[1.0];
        let yes = [one; 3];
        let length = "joint state array lengths differ";
        let finite = "non-finite joint state value";
        let bad_name_array = "invalid joint state name array";
        let empty = b"\0\0\0\0";
        let unnamed = b"\x01\0\0\0\0\0\0\0";
        let duplicate = b"\x02\0\0\0\x01\0\0\0a\x01\0\0\0a";
        for (h, names, values, error) in [
            (&h[..4], NAME, yes, "truncated joint state header"),
            (&negative, NAME, yes, "negative joint state seconds"),
            (&overflow, NAME, yes, "joint state nanoseconds out of range"),
            (h, b"", yes, bad_name_array),
            (h, b"\xff\xff\xff\xff", yes, bad_name_array),
            (h, b"\x01\0\0\0\x02\0\0\0a", yes, bad_name_array),
            (h, b"\x01\0\0\0\x01\0\0\0\xff", yes, bad_name_array),
            (h, b"\0\0\0\0a", yes, bad_name_array),
            (h, empty, [&[]; 3], "empty joint state name array"),
            (h, NAME, [&[], one, one], length),
            (h, NAME, [one, &[], one], length),
            (h, NAME, [one, one, &[]], length),
            (h, NAME, [&[f64::NAN], one, one], finite),
            (h, NAME, [one, &[f64::INFINITY], one], finite),
            (h, NAME, [one, one, &[f64::NEG_INFINITY]], finite),
            (h, unnamed, yes, "empty joint name"),
            (h, duplicate, [&[1.0, 2.0]; 3], "duplicate joint name"),
        ] {
            assert_eq!(joint_state(h, names, values).unwrap_err(), error);
        }
        let valid = joint_state(h, NAME, [&[0.25], &[0.5], &[0.75]]).unwrap();
        let j = valid.joints["a"];
        assert_eq!(
            (valid.stamp_ns, j.position, j.velocity, j.effort),
            (0, 0.25, 0.5, 0.75)
        );
    }

    #[test]
    fn unreadable_commands_freeze_and_latch_and_reject_only_recoverable_ids() {
        let unknown_key =
            br#"{"call_id":7,"tool":"estop","args":{"reason":"stop","unknown":true}}"#;
        let duplicate_id = br#"{"call_id":7,"call_id":8,"tool":"estop","args":{"reason":"stop"}}"#;
        let cases: [(&[u8], Option<u64>); 5] = [
            (b"{", None),
            (b"\xff", None),
            (b"[7]", None),
            (unknown_key, Some(7)),
            (duplicate_id, None),
        ];
        for (raw, id) in cases {
            let mut driver = moving(0);
            let (input, error) = command(std::str::from_utf8(raw));
            assert!(error.is_some());
            let stopped = driver.test_frame(input);
            let obs = stopped.observation.unwrap();
            assert_eq!(
                (obs.motion, obs.stop.latched, obs.stop.generation),
                (MotionState::Stopped, true, 1)
            );
            assert_eq!(stopped.target_stamp, Some(250_000_000));
            assert_eq!(driver.setpoints()["pan"], 0.125);
            let outcomes = stopped.outcomes;
            let reason = Some("command_unreadable");
            let o = &outcomes[0];
            assert_eq!(
                (o.call_id, o.outcome, o.reason.as_deref()),
                (1, OutcomeKind::Preempted, reason)
            );
            let rejection = outcomes
                .get(1)
                .map(|o| (o.call_id, o.outcome, o.reason.as_deref()));
            assert_eq!(rejection, id.map(|id| (id, OutcomeKind::Rejected, reason)));
            assert_eq!(outcomes.len(), 1 + usize::from(id.is_some()));
        }
    }
}
