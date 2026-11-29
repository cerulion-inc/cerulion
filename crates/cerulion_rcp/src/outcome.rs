// SPDX-License-Identifier: AGPL-3.0-only
//! Outcome frames sent from a robot driver back to the RCP endpoint.

use indexmap::IndexMap;
use serde::{de, ser, Deserialize, Deserializer, Serialize, Serializer};

use crate::json::{
    check_finite, deserialize_ordered, expect_bool, expect_finite_f64, expect_object,
    expect_string, expect_u64, parse_ordered_json, reject_unknown_fields, take_optional,
    take_required, to_json_string, OrderedValue,
};
use crate::FrameError;

/// Terminal outcome classification for a driver command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OutcomeKind {
    /// The command ran to completion (or a joint settled/blocked at its final pose).
    Completed,
    /// An in-flight command was interrupted by `hold` or `estop`.
    Preempted,
    /// The driver refused the command before executing it (for example latched or unknown joint).
    Rejected,
    /// Terminal execution state could not be determined truthfully.
    Unknown,
}

impl OutcomeKind {
    /// Wire `snake_case` name of this outcome classification.
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Completed => "completed",
            Self::Preempted => "preempted",
            Self::Rejected => "rejected",
            Self::Unknown => "unknown",
        }
    }

    fn from_wire_str(value: &str) -> Result<Self, FrameError> {
        match value {
            "completed" => Ok(Self::Completed),
            "preempted" => Ok(Self::Preempted),
            "rejected" => Ok(Self::Rejected),
            "unknown" => Ok(Self::Unknown),
            _ => Err(FrameError::InvalidVariant {
                context: "outcome",
                value: value.to_owned(),
            }),
        }
    }
}

/// Physical stopping progress reported inside [`StopStatus`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StopMotion {
    /// The robot is still in commanded motion.
    Moving,
    /// A stop has been commanded and motion is decelerating to rest.
    Stopping,
    /// Motion has ceased and setpoints are held at rest.
    Stopped,
}

impl StopMotion {
    /// Wire `snake_case` name of this stop-motion state.
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Moving => "moving",
            Self::Stopping => "stopping",
            Self::Stopped => "stopped",
        }
    }

    fn from_wire_str(value: &str) -> Result<Self, FrameError> {
        match value {
            "moving" => Ok(Self::Moving),
            "stopping" => Ok(Self::Stopping),
            "stopped" => Ok(Self::Stopped),
            _ => Err(FrameError::InvalidVariant {
                context: "stop.motion",
                value: value.to_owned(),
            }),
        }
    }
}

/// Emergency-stop latch and motion state attached to an [`Outcome`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StopStatus {
    /// Whether the driver's emergency-stop latch is currently engaged.
    pub latched: bool,
    /// Monotonic stop generation counter held by the driver.
    pub generation: u64,
    /// Current stopping progress of the robot.
    pub motion: StopMotion,
}

impl StopStatus {
    fn from_ordered(value: OrderedValue, context: &str, field: &str) -> Result<Self, FrameError> {
        let mut map = expect_object(value, context, field)?;
        let stop_ctx = if context.is_empty() {
            field.to_owned()
        } else {
            format!("{context}.{field}")
        };
        reject_unknown_fields(&map, &["latched", "generation", "motion"], &stop_ctx)?;
        let latched = expect_bool(
            take_required(&mut map, "latched", &stop_ctx)?,
            &stop_ctx,
            "latched",
        )?;
        let generation = expect_u64(
            take_required(&mut map, "generation", &stop_ctx)?,
            &stop_ctx,
            "generation",
        )?;
        let motion_str = expect_string(
            take_required(&mut map, "motion", &stop_ctx)?,
            &stop_ctx,
            "motion",
        )?;
        let motion = StopMotion::from_wire_str(&motion_str)?;
        Ok(Self {
            latched,
            generation,
            motion,
        })
    }
}

#[derive(Serialize)]
struct StopStatusWire {
    latched: bool,
    generation: u64,
    motion: StopMotion,
}

impl Serialize for StopStatus {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        StopStatusWire {
            latched: self.latched,
            generation: self.generation,
            motion: self.motion,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for StopStatus {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw, "", "stop").map_err(de::Error::custom)
    }
}

/// Target and achieved final position for one joint in an [`Outcome`].
///
/// On the wire, `final_position` is serialized under the JSON key `"final"`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointResult {
    /// Commanded target position in SI units.
    pub target: f64,
    /// Measured final position in SI units when the command ended (JSON key `"final"`).
    pub final_position: f64,
}

impl JointResult {
    /// Validate that both `target` and `final_position` are finite for a named joint.
    pub(crate) fn validate_for_joint(&self, joint: &str) -> Result<(), FrameError> {
        check_finite(self.target, format!("joints.{joint}.target"))?;
        check_finite(self.final_position, format!("joints.{joint}.final"))?;
        Ok(())
    }

    /// Validate that both `target` and `final_position` are finite.
    pub fn validate(&self) -> Result<(), FrameError> {
        check_finite(self.target, "target")?;
        check_finite(self.final_position, "final")?;
        Ok(())
    }

    fn from_ordered(
        value: OrderedValue,
        joint: &str,
        context: &str,
        path_prefix: &str,
    ) -> Result<Self, FrameError> {
        let mut map = expect_object(value, context, joint)?;
        let joint_ctx = if context.is_empty() {
            joint.to_owned()
        } else {
            format!("{context}.{joint}")
        };
        reject_unknown_fields(&map, &["target", "final"], &joint_ctx)?;
        let target_path = if path_prefix.is_empty() {
            "target".to_owned()
        } else {
            format!("{path_prefix}.target")
        };
        let final_path = if path_prefix.is_empty() {
            "final".to_owned()
        } else {
            format!("{path_prefix}.final")
        };
        let target = expect_finite_f64(
            take_required(&mut map, "target", &joint_ctx)?,
            &joint_ctx,
            "target",
            &target_path,
        )?;
        let final_position = expect_finite_f64(
            take_required(&mut map, "final", &joint_ctx)?,
            &joint_ctx,
            "final",
            &final_path,
        )?;
        Ok(Self {
            target,
            final_position,
        })
    }
}

#[derive(Serialize)]
struct JointResultWire {
    target: f64,
    #[serde(rename = "final")]
    final_position: f64,
}

impl Serialize for JointResult {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        self.validate().map_err(ser::Error::custom)?;
        JointResultWire {
            target: self.target,
            final_position: self.final_position,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for JointResult {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw, "joint_result", "", "").map_err(de::Error::custom)
    }
}

/// Terminal outcome frame published by a driver on `driver.outcome_topic`.
///
/// Optional fields (`reason` and `joints`) are omitted from JSON when `None`.
#[derive(Debug, Clone, PartialEq)]
pub struct Outcome {
    /// Call identifier copied from the [`crate::CommandFrame`] this answers.
    pub call_id: u64,
    /// Terminal classification of the command execution.
    pub outcome: OutcomeKind,
    /// Optional human-readable detail (for example preemption cause or refusal reason).
    pub reason: Option<String>,
    /// Sequence number of the driver [`crate::Observation`] matching this terminal state.
    pub observation_seq: u64,
    /// Optional per-joint target and final positions, preserving insertion order.
    pub joints: Option<IndexMap<String, JointResult>>,
    /// Emergency-stop status at the moment the outcome was produced.
    pub stop: StopStatus,
}

impl Outcome {
    /// Parse a JSON outcome frame from `driver.outcome_topic`.
    ///
    /// Preserves the insertion order of `joints` when present and refuses
    /// unknown fields, missing required fields, duplicate keys, and non-finite
    /// joint values.
    pub fn parse(json: &str) -> Result<Self, FrameError> {
        let raw = parse_ordered_json(json)?;
        Self::from_ordered(raw)
    }

    /// Validate all floating-point fields in this outcome without serializing it.
    pub fn validate(&self) -> Result<(), FrameError> {
        if let Some(joints) = &self.joints {
            for (joint, result) in joints {
                result.validate_for_joint(joint)?;
            }
        }
        Ok(())
    }

    /// Validate and serialize this outcome to compact deterministic JSON.
    ///
    /// `None` values for `reason` and `joints` are omitted from the output object.
    pub fn to_json(&self) -> Result<String, FrameError> {
        self.validate()?;
        to_json_string(self)
    }

    fn from_ordered(value: OrderedValue) -> Result<Self, FrameError> {
        let mut root = expect_object(value, "outcome", "root")?;
        reject_unknown_fields(
            &root,
            &[
                "call_id",
                "outcome",
                "reason",
                "observation_seq",
                "joints",
                "stop",
            ],
            "outcome",
        )?;

        let call_id = expect_u64(
            take_required(&mut root, "call_id", "outcome")?,
            "outcome",
            "call_id",
        )?;
        let outcome_str = expect_string(
            take_required(&mut root, "outcome", "outcome")?,
            "outcome",
            "outcome",
        )?;
        let outcome = OutcomeKind::from_wire_str(&outcome_str)?;
        let reason = match take_optional(&mut root, "reason") {
            None | Some(OrderedValue::Null) => None,
            Some(raw_reason) => Some(expect_string(raw_reason, "outcome", "reason")?),
        };
        let observation_seq = expect_u64(
            take_required(&mut root, "observation_seq", "outcome")?,
            "outcome",
            "observation_seq",
        )?;
        let joints = match take_optional(&mut root, "joints") {
            None | Some(OrderedValue::Null) => None,
            Some(raw_joints) => {
                let map = expect_object(raw_joints, "outcome", "joints")?;
                let mut parsed = IndexMap::with_capacity(map.len());
                for (joint, raw_joint) in map {
                    let path_prefix = format!("joints.{joint}");
                    let entry = JointResult::from_ordered(
                        raw_joint,
                        &joint,
                        "outcome.joints",
                        &path_prefix,
                    )?;
                    parsed.insert(joint, entry);
                }
                Some(parsed)
            }
        };
        let stop = StopStatus::from_ordered(
            take_required(&mut root, "stop", "outcome")?,
            "outcome",
            "stop",
        )?;

        Ok(Self {
            call_id,
            outcome,
            reason,
            observation_seq,
            joints,
            stop,
        })
    }
}

#[derive(Serialize)]
struct OutcomeWire<'a> {
    call_id: u64,
    outcome: OutcomeKind,
    #[serde(skip_serializing_if = "Option::is_none")]
    reason: Option<&'a str>,
    observation_seq: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    joints: Option<&'a IndexMap<String, JointResult>>,
    stop: StopStatus,
}

impl Serialize for Outcome {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        self.validate().map_err(ser::Error::custom)?;
        OutcomeWire {
            call_id: self.call_id,
            outcome: self.outcome,
            reason: self.reason.as_deref(),
            observation_seq: self.observation_seq,
            joints: self.joints.as_ref(),
            stop: self.stop,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Outcome {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw).map_err(de::Error::custom)
    }
}
