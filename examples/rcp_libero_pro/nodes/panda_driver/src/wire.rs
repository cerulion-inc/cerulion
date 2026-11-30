// SPDX-License-Identifier: AGPL-3.0-only

use std::fmt::Display;

use cerulion_rcp::{CommandFrame, JointSample as JointReading};
use native_ros2_messages::std_msgs::HeaderShm;

use crate::{
    driver::Input,
    joint_names,
    motion::{JointSample, JOINT_COUNT},
    NS_PER_SECOND,
};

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
    match CommandFrame::parse(raw) {
        Ok(frame) => (Input::Command(frame), None),
        Err(err) => {
            // A reply needs an unambiguous ID from a JSON object.
            let id = serde_json::from_str::<CallId>(raw)
                .ok()
                .filter(|_| raw.trim_start().starts_with('{'))
                .map(|id| id.call_id);
            (Input::CommandUnreadable(id), Some(err.to_string()))
        }
    }
}

/// Empty velocity or effort arrays are refused.
pub(crate) fn joint_state(
    header: &[u8],
    names: &[u8],
    [position, velocity, effort]: [&[f64]; 3],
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
    let columns = joint_names::columns(names)?;
    if [position.len(), velocity.len(), effort.len()] != [JOINT_COUNT; 3] {
        return Err("joint state array lengths differ");
    }
    if !position
        .iter()
        .chain(velocity)
        .chain(effort)
        .all(|v| v.is_finite())
    {
        return Err("non-finite joint state value");
    }
    let joints = columns.map(|column| JointReading {
        position: position[column],
        velocity: velocity[column],
        effort: effort[column],
    });
    Ok(JointSample {
        stamp_ns: sec * NS_PER_SECOND + nsec,
        joints,
    })
}

#[cfg(test)]
mod tests;
