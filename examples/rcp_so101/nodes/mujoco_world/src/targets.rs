//! Joint names on the wire, and the rule that turns `joint_target` frames into
//! worker setpoints.
//!
//! A `sensor_msgs/JointState` `name` field (`string[]`) holds `u32 count`, then
//! per name `u32 len` and the UTF-8 bytes, all little-endian.

use std::fmt;

use crate::proto::MAX_NAMES;

/// Encode `names` in the `string[]` layout of a JointState `name` field.
pub fn encode_names(names: &[String]) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 + names.iter().map(|n| 4 + n.len()).sum::<usize>());
    out.extend_from_slice(&(names.len() as u32).to_le_bytes());
    for name in names {
        out.extend_from_slice(&(name.len() as u32).to_le_bytes());
        out.extend_from_slice(name.as_bytes());
    }
    out
}

/// Why a `joint_target` frame was refused. A refused frame changes no setpoint.
#[derive(Debug, Clone, PartialEq)]
pub enum TargetRefusal {
    /// The `name` field does not hold a well-formed `string[]`.
    BadNames,
    /// The frame names more joints than a setpoint frame can carry.
    TooManyJoints(usize),
    /// `name` and `position` have different lengths.
    LengthMismatch {
        /// Entries in `name`.
        names: usize,
        /// Entries in `position`.
        positions: usize,
    },
    /// A name the World's robot does not have.
    UnknownJoint(String),
    /// One joint named twice in one frame.
    DuplicateJoint(String),
    /// A position that is NaN or infinite.
    NonFinite(String),
}

impl fmt::Display for TargetRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BadNames => write!(f, "its name field is not a well-formed string array"),
            Self::TooManyJoints(n) => {
                write!(f, "it names {n} joints, the limit is {MAX_NAMES}")
            }
            Self::LengthMismatch { names, positions } => write!(
                f,
                "it has {names} names and {positions} positions, one position per name is required"
            ),
            Self::UnknownJoint(j) => write!(f, "the robot has no joint named '{j}'"),
            Self::DuplicateJoint(j) => write!(f, "it names joint '{j}' twice"),
            Self::NonFinite(j) => write!(f, "the position for joint '{j}' is not finite"),
        }
    }
}

/// Apply one `joint_target` frame to `pending`, all or nothing.
///
/// `joints` are the World's joint names in worker order; `pending[i]` is the
/// newest setpoint not yet sent for `joints[i]`. On success every named joint's
/// entry becomes its position and the number of joints set is returned. On a
/// refusal `pending` is unchanged.
pub fn apply_target(
    joints: &[String],
    name_bytes: &[u8],
    positions: &[f64],
    pending: &mut [Option<f64>],
) -> Result<usize, TargetRefusal> {
    debug_assert_eq!(joints.len(), pending.len());
    let mut picked = [0usize; MAX_NAMES];
    let count = decode_into(joints, name_bytes, &mut picked)?;
    if count != positions.len() {
        return Err(TargetRefusal::LengthMismatch {
            names: count,
            positions: positions.len(),
        });
    }
    for (k, &joint) in picked[..count].iter().enumerate() {
        if !positions[k].is_finite() {
            return Err(TargetRefusal::NonFinite(joints[joint].clone()));
        }
    }
    for (k, &joint) in picked[..count].iter().enumerate() {
        pending[joint] = Some(positions[k]);
    }
    Ok(count)
}

/// Resolve every name in `bytes` to its index in `joints`, in frame order.
fn decode_into(
    joints: &[String],
    bytes: &[u8],
    picked: &mut [usize; MAX_NAMES],
) -> Result<usize, TargetRefusal> {
    let count = read_u32(bytes, 0).ok_or(TargetRefusal::BadNames)? as usize;
    if count > MAX_NAMES {
        return Err(TargetRefusal::TooManyJoints(count));
    }
    let mut at = 4;
    let mut seen = [false; MAX_NAMES];
    for slot in picked.iter_mut().take(count) {
        let len = read_u32(bytes, at).ok_or(TargetRefusal::BadNames)? as usize;
        at += 4;
        let raw = at
            .checked_add(len)
            .and_then(|end| bytes.get(at..end))
            .ok_or(TargetRefusal::BadNames)?;
        at += len;
        let name = std::str::from_utf8(raw).map_err(|_| TargetRefusal::BadNames)?;
        let joint = joints
            .iter()
            .position(|j| j == name)
            .ok_or_else(|| TargetRefusal::UnknownJoint(name.to_owned()))?;
        if seen[joint] {
            return Err(TargetRefusal::DuplicateJoint(name.to_owned()));
        }
        seen[joint] = true;
        *slot = joint;
    }
    if at != bytes.len() {
        return Err(TargetRefusal::BadNames);
    }
    Ok(count)
}

fn read_u32(b: &[u8], at: usize) -> Option<u32> {
    let s = b.get(at..at + 4)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}
