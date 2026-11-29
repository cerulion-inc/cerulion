// SPDX-License-Identifier: AGPL-3.0-only
//! Observation frames published periodically by a robot driver.

use indexmap::IndexMap;
use serde::{de, ser, Deserialize, Deserializer, Serialize, Serializer};

use crate::json::{
    check_finite, deserialize_ordered, expect_bool, expect_finite_f64, expect_object,
    expect_optional_u64, expect_string, expect_u64, parse_ordered_json, reject_unknown_fields,
    take_required, to_json_string, OrderedValue,
};
use crate::FrameError;

/// High-level motion state reported in an [`Observation`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotionState {
    /// Ready for commands with no active move or hold.
    Idle,
    /// Actively interpolating toward commanded joint targets.
    Moving,
    /// Holding a frozen setpoint after a `hold` command with power maintained.
    Holding,
    /// Stopped under an engaged emergency stop.
    Stopped,
}

impl MotionState {
    /// Wire `snake_case` name of this motion state.
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Moving => "moving",
            Self::Holding => "holding",
            Self::Stopped => "stopped",
        }
    }

    fn from_wire_str(value: &str) -> Result<Self, FrameError> {
        match value {
            "idle" => Ok(Self::Idle),
            "moving" => Ok(Self::Moving),
            "holding" => Ok(Self::Holding),
            "stopped" => Ok(Self::Stopped),
            _ => Err(FrameError::InvalidVariant {
                context: "motion",
                value: value.to_owned(),
            }),
        }
    }
}

/// Measured state of one joint in an [`Observation`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointSample {
    /// Measured joint position in SI units (radians or metres).
    pub position: f64,
    /// Measured joint velocity in SI units (radians per second or metres per second).
    pub velocity: f64,
    /// Measured joint effort in SI units (newton-metres or newtons).
    pub effort: f64,
}

impl JointSample {
    /// Validate that `position`, `velocity`, and `effort` are finite for a named joint.
    pub(crate) fn validate_for_joint(&self, joint: &str) -> Result<(), FrameError> {
        check_finite(self.position, format!("joints.{joint}.position"))?;
        check_finite(self.velocity, format!("joints.{joint}.velocity"))?;
        check_finite(self.effort, format!("joints.{joint}.effort"))?;
        Ok(())
    }

    /// Validate that `position`, `velocity`, and `effort` are all finite.
    pub fn validate(&self) -> Result<(), FrameError> {
        check_finite(self.position, "position")?;
        check_finite(self.velocity, "velocity")?;
        check_finite(self.effort, "effort")?;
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
        reject_unknown_fields(&map, &["position", "velocity", "effort"], &joint_ctx)?;
        let pos_path = if path_prefix.is_empty() {
            "position".to_owned()
        } else {
            format!("{path_prefix}.position")
        };
        let vel_path = if path_prefix.is_empty() {
            "velocity".to_owned()
        } else {
            format!("{path_prefix}.velocity")
        };
        let eff_path = if path_prefix.is_empty() {
            "effort".to_owned()
        } else {
            format!("{path_prefix}.effort")
        };
        let position = expect_finite_f64(
            take_required(&mut map, "position", &joint_ctx)?,
            &joint_ctx,
            "position",
            &pos_path,
        )?;
        let velocity = expect_finite_f64(
            take_required(&mut map, "velocity", &joint_ctx)?,
            &joint_ctx,
            "velocity",
            &vel_path,
        )?;
        let effort = expect_finite_f64(
            take_required(&mut map, "effort", &joint_ctx)?,
            &joint_ctx,
            "effort",
            &eff_path,
        )?;
        Ok(Self {
            position,
            velocity,
            effort,
        })
    }
}

#[derive(Serialize)]
struct JointSampleWire {
    position: f64,
    velocity: f64,
    effort: f64,
}

impl Serialize for JointSample {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        self.validate().map_err(ser::Error::custom)?;
        JointSampleWire {
            position: self.position,
            velocity: self.velocity,
            effort: self.effort,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for JointSample {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw, "joint_sample", "", "").map_err(de::Error::custom)
    }
}

/// Emergency-stop latch status reported inside an [`Observation`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ObservedStop {
    /// Whether the driver's emergency-stop latch is currently engaged.
    pub latched: bool,
    /// Monotonic stop generation counter held by the driver.
    pub generation: u64,
}

impl ObservedStop {
    fn from_ordered(value: OrderedValue, context: &str, field: &str) -> Result<Self, FrameError> {
        let mut map = expect_object(value, context, field)?;
        let stop_ctx = if context.is_empty() {
            field.to_owned()
        } else {
            format!("{context}.{field}")
        };
        reject_unknown_fields(&map, &["latched", "generation"], &stop_ctx)?;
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
        Ok(Self {
            latched,
            generation,
        })
    }
}

#[derive(Serialize)]
struct ObservedStopWire {
    latched: bool,
    generation: u64,
}

impl Serialize for ObservedStop {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        ObservedStopWire {
            latched: self.latched,
            generation: self.generation,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for ObservedStop {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw, "", "stop").map_err(de::Error::custom)
    }
}

/// Periodic driver observation published on `driver.observation_topic`.
///
/// `observed_at_ns` carries the deterministic source timestamp from the joint
/// state message, never a wall-clock read. On the wire, `operation` is always
/// written and serializes as `null` when `None`.
#[derive(Debug, Clone, PartialEq)]
pub struct Observation {
    /// Monotonic observation sequence number emitted by the driver.
    pub seq: u64,
    /// Deterministic source timestamp in nanoseconds from the underlying joint state stamp.
    pub observed_at_ns: u64,
    /// Measured samples keyed by URDF joint name, preserving insertion order.
    pub joints: IndexMap<String, JointSample>,
    /// Emergency-stop latch status and generation.
    pub stop: ObservedStop,
    /// Current high-level motion state of the driver.
    pub motion: MotionState,
    /// Call identifier of the active command, or `None` (written as `null` in JSON) when idle.
    pub operation: Option<u64>,
}

impl Observation {
    /// Parse a JSON observation frame from `driver.observation_topic`.
    ///
    /// Preserves the insertion order of `joints` and requires every field,
    /// including `"operation"` (which may be a `u64` or `null`).
    pub fn parse(json: &str) -> Result<Self, FrameError> {
        let raw = parse_ordered_json(json)?;
        Self::from_ordered(raw)
    }

    /// Validate all floating-point fields in this observation without serializing it.
    pub fn validate(&self) -> Result<(), FrameError> {
        for (joint, sample) in &self.joints {
            sample.validate_for_joint(joint)?;
        }
        Ok(())
    }

    /// Validate and serialize this observation to compact deterministic JSON.
    ///
    /// Writes `"operation":null` when `self.operation` is `None`.
    pub fn to_json(&self) -> Result<String, FrameError> {
        self.validate()?;
        to_json_string(self)
    }

    fn from_ordered(value: OrderedValue) -> Result<Self, FrameError> {
        let mut root = expect_object(value, "observation", "root")?;
        reject_unknown_fields(
            &root,
            &[
                "seq",
                "observed_at_ns",
                "joints",
                "stop",
                "motion",
                "operation",
            ],
            "observation",
        )?;

        let seq = expect_u64(
            take_required(&mut root, "seq", "observation")?,
            "observation",
            "seq",
        )?;
        let observed_at_ns = expect_u64(
            take_required(&mut root, "observed_at_ns", "observation")?,
            "observation",
            "observed_at_ns",
        )?;
        let raw_joints = expect_object(
            take_required(&mut root, "joints", "observation")?,
            "observation",
            "joints",
        )?;
        let mut joints = IndexMap::with_capacity(raw_joints.len());
        for (joint, raw_sample) in raw_joints {
            let path_prefix = format!("joints.{joint}");
            let sample =
                JointSample::from_ordered(raw_sample, &joint, "observation.joints", &path_prefix)?;
            joints.insert(joint, sample);
        }
        let stop = ObservedStop::from_ordered(
            take_required(&mut root, "stop", "observation")?,
            "observation",
            "stop",
        )?;
        let motion_str = expect_string(
            take_required(&mut root, "motion", "observation")?,
            "observation",
            "motion",
        )?;
        let motion = MotionState::from_wire_str(&motion_str)?;
        let operation = expect_optional_u64(
            take_required(&mut root, "operation", "observation")?,
            "observation",
            "operation",
        )?;

        Ok(Self {
            seq,
            observed_at_ns,
            joints,
            stop,
            motion,
            operation,
        })
    }
}

#[derive(Serialize)]
struct ObservationWire<'a> {
    seq: u64,
    observed_at_ns: u64,
    joints: &'a IndexMap<String, JointSample>,
    stop: ObservedStop,
    motion: MotionState,
    operation: Option<u64>,
}

impl Serialize for Observation {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        self.validate().map_err(ser::Error::custom)?;
        ObservationWire {
            seq: self.seq,
            observed_at_ns: self.observed_at_ns,
            joints: &self.joints,
            stop: self.stop,
            motion: self.motion,
            operation: self.operation,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Observation {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw).map_err(de::Error::custom)
    }
}
