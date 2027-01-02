// SPDX-License-Identifier: AGPL-3.0-only
//! Experimental driver-facing frame types for the Robot Context Protocol (RCP).
//!
//! Defines JSON codecs for [`CommandFrame`], [`Outcome`], and [`Observation`],
//! preserving wire key order via [`IndexMap`].

#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]
#![deny(missing_docs)]

pub use indexmap::IndexMap;
use serde::de::IgnoredAny;
use serde::{Deserialize, Deserializer, Serialize};
use serde_json::value::RawValue;

/// Failure while parsing, validating, or serializing an RCP driver frame.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum FrameError {
    /// Input was not valid JSON or did not match the frame schema.
    #[error("invalid frame JSON: {0}")]
    Json(String),
    /// A command frame named an unrecognized tool.
    #[error("unknown command tool `{0}`")]
    UnknownTool(String),
    /// A `move_joints` command had an empty `targets` map.
    #[error("move_joints targets must name at least one joint")]
    EmptyTargets,
    /// A `move_joints` target had a zero or negative speed.
    #[error("joint `{joint}` speed must be positive")]
    NonPositiveSpeed {
        /// Joint name whose speed was not strictly positive.
        joint: String,
    },
    /// A floating-point field was NaN or infinite.
    #[error("non-finite number in `{field}`")]
    NonFinite {
        /// Path of the non-finite field.
        field: String,
    },
}

impl From<serde_json::Error> for FrameError {
    fn from(err: serde_json::Error) -> Self {
        Self::Json(err.to_string())
    }
}

// Every frame holds only objects, strings, numbers, booleans and null, but
// serde's derived readers also take a struct from an array of its fields.
// A remote call's `caller` is dropped unread, so its shape is not checked.
fn refuse_arrays(json: &str) -> Result<(), FrameError> {
    fn holds_array(value: &serde_json::Value) -> bool {
        match value {
            serde_json::Value::Array(_) => true,
            serde_json::Value::Object(map) => map.values().any(holds_array),
            _ => false,
        }
    }
    let frame: serde_json::Value = serde_json::from_str(json)?;
    let holds = match &frame {
        serde_json::Value::Object(map) => {
            (map.iter()).any(|(key, value)| key != "caller" && holds_array(value))
        }
        other => holds_array(other),
    };
    if holds {
        return Err(FrameError::Json("a frame holds no JSON arrays".into()));
    }
    Ok(())
}

fn check_finite(value: f64, field: impl FnOnce() -> String) -> Result<(), FrameError> {
    if !value.is_finite() {
        return Err(FrameError::NonFinite { field: field() });
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Command frames
// ---------------------------------------------------------------------------

/// Target position and speed ceiling for one joint in [`Command::MoveJoints`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointTarget {
    /// Target joint position in SI units (radians or metres).
    pub position: f64,
    /// Maximum joint speed in SI units (finite and strictly greater than zero).
    pub speed: f64,
}

/// Command payload carried inside a [`CommandFrame`].
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "tool", content = "args", rename_all = "snake_case")]
pub enum Command {
    /// Move one or more joints to target positions within the given speeds.
    MoveJoints {
        /// Joint targets keyed by URDF joint name, preserving insertion order.
        targets: IndexMap<String, JointTarget>,
        /// Stop generation counter under which this move was admitted.
        stop_generation: u64,
    },
    /// Preempt active motion and hold the current pose with power maintained.
    Hold {
        /// Stop generation counter under which this hold was issued.
        stop_generation: u64,
    },
    /// Engage emergency stop and latch motion until explicitly cleared.
    Estop {
        /// Human-readable reason for engaging emergency stop.
        reason: String,
        /// Stop generation counter (`None` for legacy RCP 1 estop frames).
        #[serde(skip_serializing_if = "Option::is_none")]
        stop_generation: Option<u64>,
    },
    /// RCP 2 requires `stop_generation` so a stale clear cannot release a newer stop.
    /// Only [`Command::Estop`] accepts an RCP 1 stop without a generation.
    EstopClear {
        /// Human-readable reason for clearing emergency stop.
        reason: String,
        /// Stop generation being cleared.
        stop_generation: u64,
    },
}

mod call_id {
    use super::*;

    pub fn check(id: u64) -> Result<(), FrameError> {
        if id >= 1u64 << 53 {
            return Err(FrameError::Json(format!("call_id {id} must be below 2^53")));
        }
        Ok(())
    }

    pub fn serialize<S: serde::Serializer>(id: &u64, serializer: S) -> Result<S::Ok, S::Error> {
        check(*id).map_err(serde::ser::Error::custom)?;
        serializer.serialize_u64(*id)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<u64, D::Error> {
        let id = u64::deserialize(d)?;
        check(id).map_err(serde::de::Error::custom)?;
        Ok(id)
    }
}

/// One journal command frame published on `driver.command_topic`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CommandFrame {
    /// Monotonic call identifier echoed by the driver in its [`Outcome`].
    /// Must be below 2^53 for exact JSON representation.
    #[serde(with = "call_id")]
    pub call_id: u64,
    /// The tool command and its arguments.
    #[serde(flatten)]
    pub command: Command,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCommandFrame<'a> {
    call_id: u64,
    tool: String,
    // Borrow raw JSON so `targets` keeps document order without `serde_json/preserve_order`.
    #[serde(borrow)]
    args: &'a RawValue,
    #[serde(default, rename = "caller")]
    _caller: Option<IgnoredAny>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MoveJointsArgs {
    #[serde(deserialize_with = "unique_joints")]
    targets: IndexMap<String, JointTarget>,
    stop_generation: u64,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct HoldArgs {
    stop_generation: u64,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ReasonArgs<G> {
    reason: String,
    stop_generation: G,
}

impl CommandFrame {
    /// Parse and validate a JSON command frame from `driver.command_topic`.
    pub fn parse(json: &str) -> Result<Self, FrameError> {
        ValidatedCommandFrame::parse(json).map(ValidatedCommandFrame::into_inner)
    }

    fn parse_raw(json: &str) -> Result<Self, FrameError> {
        refuse_arrays(json)?;
        let raw: RawCommandFrame<'_> = serde_json::from_str(json)?;
        let args = raw.args.get();
        let command = match raw.tool.as_str() {
            "move_joints" => {
                let a: MoveJointsArgs = serde_json::from_str(args)?;
                Command::MoveJoints {
                    targets: a.targets,
                    stop_generation: a.stop_generation,
                }
            }
            "hold" => {
                let HoldArgs { stop_generation } = serde_json::from_str(args)?;
                Command::Hold { stop_generation }
            }
            "estop" => {
                let a: ReasonArgs<Option<u64>> = serde_json::from_str(args)?;
                Command::Estop {
                    reason: a.reason,
                    stop_generation: a.stop_generation,
                }
            }
            "estop_clear" => {
                let a: ReasonArgs<u64> = serde_json::from_str(args)?;
                Command::EstopClear {
                    reason: a.reason,
                    stop_generation: a.stop_generation,
                }
            }
            _ => return Err(FrameError::UnknownTool(raw.tool)),
        };
        let call_id = raw.call_id;
        Ok(Self { call_id, command })
    }

    /// Validate all value invariants on this command frame.
    pub fn validate(&self) -> Result<(), FrameError> {
        call_id::check(self.call_id)?;
        if let Command::MoveJoints { targets, .. } = &self.command {
            if targets.is_empty() {
                return Err(FrameError::EmptyTargets);
            }
            for (joint, target) in targets {
                check_finite(target.position, || format!("targets.{joint}.position"))?;
                check_finite(target.speed, || format!("targets.{joint}.speed"))?;
                if target.speed <= 0.0 {
                    let joint = joint.clone();
                    return Err(FrameError::NonPositiveSpeed { joint });
                }
            }
        }
        Ok(())
    }

    /// Validate and serialize this command frame to compact deterministic JSON.
    pub fn to_json(&self) -> Result<String, FrameError> {
        ValidatedCommandFrame::borrow_checked(self)?.to_json()
    }
}

/// A command frame checked once by [`CommandFrame::validate`].
///
/// Borrow the frame for read access, or take it back for editing and validation.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedCommandFrame(CommandFrame);

struct ValidatedFrameRef<'a>(&'a CommandFrame);

impl ValidatedFrameRef<'_> {
    fn to_json(&self) -> Result<String, FrameError> {
        Ok(serde_json::to_string(self.0)?)
    }
}

impl ValidatedCommandFrame {
    /// Parse and validate a JSON command frame.
    pub fn parse(json: &str) -> Result<Self, FrameError> {
        Self::try_new(CommandFrame::parse_raw(json)?)
    }

    /// Validate a command frame built in memory.
    pub fn try_new(frame: CommandFrame) -> Result<Self, FrameError> {
        Self::borrow_checked(&frame)?;
        Ok(Self(frame))
    }

    fn borrow_checked(frame: &CommandFrame) -> Result<ValidatedFrameRef<'_>, FrameError> {
        frame.validate()?;
        Ok(ValidatedFrameRef(frame))
    }

    /// Borrow the validated frame.
    pub fn as_frame(&self) -> &CommandFrame {
        &self.0
    }

    /// Return the underlying frame for ownership or editing.
    pub fn into_inner(self) -> CommandFrame {
        self.0
    }

    /// Serialize to compact deterministic JSON without repeating frame validation.
    pub fn to_json(&self) -> Result<String, FrameError> {
        ValidatedFrameRef(self.as_frame()).to_json()
    }
}

impl TryFrom<CommandFrame> for ValidatedCommandFrame {
    type Error = FrameError;

    fn try_from(frame: CommandFrame) -> Result<Self, Self::Error> {
        Self::try_new(frame)
    }
}

impl std::ops::Deref for ValidatedCommandFrame {
    type Target = CommandFrame;

    fn deref(&self) -> &Self::Target {
        self.as_frame()
    }
}

// ---------------------------------------------------------------------------
// Outcome frames
// ---------------------------------------------------------------------------

/// Terminal outcome classification for a driver command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OutcomeKind {
    /// Command ran to completion or settled at its final pose.
    Completed,
    /// In-flight command was interrupted by `hold` or `estop`.
    Preempted,
    /// Driver refused the command before executing it.
    Rejected,
    /// Terminal execution state could not be determined truthfully.
    Unknown,
}

/// Physical stopping progress reported inside [`StopStatus`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StopMotion {
    /// Robot is still in commanded motion.
    Moving,
    /// Stop has been commanded and motion is decelerating to rest.
    Stopping,
    /// Motion has ceased and setpoints are held at rest.
    Stopped,
}

/// Emergency-stop latch and motion state attached to an [`Outcome`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StopStatus {
    /// Whether the driver's emergency-stop latch is engaged.
    pub latched: bool,
    /// Monotonic stop generation counter held by the driver.
    pub generation: u64,
    /// Current stopping progress of the robot.
    pub motion: StopMotion,
}

/// Target and achieved final position for one joint in an [`Outcome`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointResult {
    /// Commanded target position in SI units.
    pub target: f64,
    /// Measured final position in SI units (serialized under key `"final"`).
    #[serde(rename = "final")]
    pub final_position: f64,
}

/// Terminal outcome frame published by a driver on `driver.outcome_topic`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Outcome {
    /// Call identifier copied from the [`CommandFrame`] this answers.
    /// Must be below 2^53 for exact JSON representation.
    #[serde(with = "call_id")]
    pub call_id: u64,
    /// Terminal classification of the command execution.
    pub outcome: OutcomeKind,
    /// Optional human-readable detail (omitted from JSON when `None`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// Sequence number of the driver [`Observation`] matching this state.
    pub observation_seq: u64,
    /// Optional per-joint target and final positions, preserving insertion order.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "unique_joints_opt"
    )]
    pub joints: Option<IndexMap<String, JointResult>>,
    /// Emergency-stop status at the moment the outcome was produced.
    pub stop: StopStatus,
}

impl Outcome {
    /// Parse and validate a JSON outcome frame from `driver.outcome_topic`.
    pub fn parse(json: &str) -> Result<Self, FrameError> {
        refuse_arrays(json)?;
        let frame: Self = serde_json::from_str(json)?;
        frame.validate().map(|()| frame)
    }

    /// Validate the call identifier and floating-point fields in this outcome.
    pub fn validate(&self) -> Result<(), FrameError> {
        call_id::check(self.call_id)?;
        if let Some(joints) = &self.joints {
            for (joint, result) in joints {
                check_finite(result.target, || format!("joints.{joint}.target"))?;
                check_finite(result.final_position, || format!("joints.{joint}.final"))?;
            }
        }
        Ok(())
    }

    /// Validate and serialize this outcome to compact deterministic JSON.
    pub fn to_json(&self) -> Result<String, FrameError> {
        self.validate()?;
        Ok(serde_json::to_string(self)?)
    }
}

// ---------------------------------------------------------------------------
// Observation frames
// ---------------------------------------------------------------------------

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

/// Measured state of one joint in an [`Observation`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointSample {
    /// Measured joint position in SI units (radians or metres).
    pub position: f64,
    /// Measured joint velocity in SI units (radians or metres per second).
    pub velocity: f64,
    /// Measured joint effort in SI units (newton-metres or newtons).
    pub effort: f64,
}

/// Emergency-stop latch status reported inside an [`Observation`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObservedStop {
    /// Whether the driver's emergency-stop latch is engaged.
    pub latched: bool,
    /// Monotonic stop generation counter held by the driver.
    pub generation: u64,
}

// Required on the wire (`u64 | null`); plain `Option<u64>` would accept an absent key.
fn required_option<'de, D: Deserializer<'de>>(d: D) -> Result<Option<u64>, D::Error> {
    Option::deserialize(d)
}

// A joint named twice is ambiguous; serde's map default keeps the last entry silently.
fn unique_joints<'de, D: Deserializer<'de>, V: Deserialize<'de>>(
    d: D,
) -> Result<IndexMap<String, V>, D::Error> {
    struct Unique<V>(std::marker::PhantomData<V>);
    impl<'de, V: Deserialize<'de>> serde::de::Visitor<'de> for Unique<V> {
        type Value = IndexMap<String, V>;
        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("a map of joint names")
        }
        fn visit_map<A: serde::de::MapAccess<'de>>(
            self,
            mut map: A,
        ) -> Result<Self::Value, A::Error> {
            let mut out = IndexMap::new();
            while let Some((joint, value)) = map.next_entry::<String, V>()? {
                if out.contains_key(&joint) {
                    return Err(serde::de::Error::custom(format!(
                        "joint `{joint}` appears twice"
                    )));
                }
                out.insert(joint, value);
            }
            Ok(out)
        }
    }
    d.deserialize_map(Unique(std::marker::PhantomData))
}

fn unique_joints_opt<'de, D: Deserializer<'de>, V: Deserialize<'de>>(
    d: D,
) -> Result<Option<IndexMap<String, V>>, D::Error> {
    #[derive(Deserialize)]
    #[serde(bound = "V: Deserialize<'de>")]
    struct Wrap<V>(#[serde(deserialize_with = "unique_joints")] IndexMap<String, V>);
    Ok(Option::<Wrap<V>>::deserialize(d)?.map(|w| w.0))
}

/// Periodic driver observation published on `driver.observation_topic`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Observation {
    /// Monotonic observation sequence number emitted by the driver.
    pub seq: u64,
    /// Deterministic source timestamp in nanoseconds from the joint state stamp.
    pub observed_at_ns: u64,
    /// Measured samples keyed by URDF joint name, preserving insertion order.
    #[serde(deserialize_with = "unique_joints")]
    pub joints: IndexMap<String, JointSample>,
    /// Emergency-stop latch status and generation.
    pub stop: ObservedStop,
    /// Current high-level motion state of the driver.
    pub motion: MotionState,
    /// Call identifier of the active command, or `None` (`null` on the wire).
    #[serde(deserialize_with = "required_option")]
    pub operation: Option<u64>,
}

impl Observation {
    /// Parse and validate a JSON observation frame from `driver.observation_topic`.
    pub fn parse(json: &str) -> Result<Self, FrameError> {
        refuse_arrays(json)?;
        let frame: Self = serde_json::from_str(json)?;
        frame.validate().map(|()| frame)
    }

    /// Validate all floating-point fields in this observation.
    pub fn validate(&self) -> Result<(), FrameError> {
        for (joint, sample) in &self.joints {
            check_finite(sample.position, || format!("joints.{joint}.position"))?;
            check_finite(sample.velocity, || format!("joints.{joint}.velocity"))?;
            check_finite(sample.effort, || format!("joints.{joint}.effort"))?;
        }
        Ok(())
    }

    /// Validate and serialize this observation to compact deterministic JSON.
    pub fn to_json(&self) -> Result<String, FrameError> {
        self.validate()?;
        Ok(serde_json::to_string(self)?)
    }
}
