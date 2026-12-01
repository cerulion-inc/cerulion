// SPDX-License-Identifier: AGPL-3.0-only
//! JointState transports its string array as count and length prefixed UTF-8.

use crate::motion::{joint_index, JOINT_COUNT, JOINT_NAMES};

fn take_u32(bytes: &mut &[u8]) -> Option<u32> {
    let (word, rest) = bytes.split_first_chunk::<4>()?;
    *bytes = rest;
    Some(u32::from_le_bytes(*word))
}

/// Return the incoming column index for each joint in canonical Panda order.
pub(crate) fn columns(mut bytes: &[u8]) -> Result<[usize; JOINT_COUNT], &'static str> {
    const INVALID: &str = "invalid joint state name array";
    if take_u32(&mut bytes).ok_or(INVALID)? as usize != JOINT_COUNT {
        return Err("joint state must name all nine Panda joints");
    }
    let mut columns = [usize::MAX; JOINT_COUNT];
    for column in 0..JOINT_COUNT {
        let len = take_u32(&mut bytes).ok_or(INVALID)? as usize;
        let (name, rest) = bytes.split_at_checked(len).ok_or(INVALID)?;
        let name = std::str::from_utf8(name).map_err(|_| INVALID)?;
        let index = joint_index(name).ok_or("unknown joint name")?;
        if columns[index] != usize::MAX {
            return Err("duplicate joint name");
        }
        columns[index] = column;
        bytes = rest;
    }
    if !bytes.is_empty() {
        return Err(INVALID);
    }
    Ok(columns)
}

const fn names_len() -> usize {
    let mut len = 4;
    let mut i = 0;
    while i < JOINT_COUNT {
        len += 4 + JOINT_NAMES[i].len();
        i += 1;
    }
    len
}

pub(crate) const TARGET_NAMES: [u8; names_len()] = {
    let mut bytes = [0; names_len()];
    bytes[0] = JOINT_COUNT as u8;
    let mut offset = 4;
    let mut i = 0;
    while i < JOINT_COUNT {
        let name = JOINT_NAMES[i].as_bytes();
        bytes[offset] = name.len() as u8;
        offset += 4;
        let mut j = 0;
        while j < name.len() {
            bytes[offset] = name[j];
            offset += 1;
            j += 1;
        }
        i += 1;
    }
    bytes
};
