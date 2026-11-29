// SPDX-License-Identifier: AGPL-3.0-only
//! Command frames sent from the RCP endpoint to a robot driver.

use indexmap::IndexMap;
use serde::{de, ser, Deserialize, Deserializer, Serialize, Serializer};

use crate::json::{
    check_finite, deserialize_ordered, expect_finite_f64, expect_object, expect_optional_u64,
    expect_string, expect_u64, parse_ordered_json, reject_unknown_fields, take_optional,
    take_required, to_json_string, OrderedValue,
};
use crate::FrameError;

/// Target position and speed ceiling for one joint in a [`Command::MoveJoints`] call.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointTarget {
    /// Target joint position in SI units (radians for revolute joints, metres for prismatic joints).
    pub position: f64,
    /// Maximum joint speed in SI units (radians per second or metres per second).
    /// Must be finite and strictly greater than zero.
    pub speed: f64,
}

impl JointTarget {
    /// Validate `position` and `speed` for a named joint.
    pub(crate) fn validate_for_joint(&self, joint: &str) -> Result<(), FrameError> {
        check_finite(self.position, format!("targets.{joint}.position"))?;
        check_finite(self.speed, format!("targets.{joint}.speed"))?;
        if self.speed <= 0.0 {
            return Err(FrameError::NonPositiveSpeed {
                joint: joint.to_owned(),
                speed: self.speed,
            });
        }
        Ok(())
    }

    /// Validate that both `position` and `speed` are finite and `speed > 0`.
    pub fn validate(&self) -> Result<(), FrameError> {
        check_finite(self.position, "position")?;
        check_finite(self.speed, "speed")?;
        if self.speed <= 0.0 {
            return Err(FrameError::NonPositiveSpeed {
                joint: "joint_target".to_owned(),
                speed: self.speed,
            });
        }
        Ok(())
    }

    pub(crate) fn from_ordered(
        value: OrderedValue,
        joint: &str,
        context: &str,
        path_prefix: &str,
    ) -> Result<Self, FrameError> {
        let mut map = expect_object(value, context, joint)?;
        let target_ctx = if context.is_empty() {
            joint.to_owned()
        } else {
            format!("{context}.{joint}")
        };
        reject_unknown_fields(&map, &["position", "speed"], &target_ctx)?;
        let pos_path = if path_prefix.is_empty() {
            "position".to_owned()
        } else {
            format!("{path_prefix}.position")
        };
        let speed_path = if path_prefix.is_empty() {
            "speed".to_owned()
        } else {
            format!("{path_prefix}.speed")
        };
        let position = expect_finite_f64(
            take_required(&mut map, "position", &target_ctx)?,
            &target_ctx,
            "position",
            &pos_path,
        )?;
        let speed = expect_finite_f64(
            take_required(&mut map, "speed", &target_ctx)?,
            &target_ctx,
            "speed",
            &speed_path,
        )?;
        if speed <= 0.0 {
            return Err(FrameError::NonPositiveSpeed {
                joint: joint.to_owned(),
                speed,
            });
        }
        Ok(Self { position, speed })
    }
}

#[derive(Serialize)]
struct JointTargetWire {
    position: f64,
    speed: f64,
}

impl Serialize for JointTarget {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        self.validate().map_err(ser::Error::custom)?;
        JointTargetWire {
            position: self.position,
            speed: self.speed,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for JointTarget {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw, "joint_target", "", "").map_err(de::Error::custom)
    }
}

/// Command payload carried inside a [`CommandFrame`].
///
/// Each variant corresponds to one tool name on the driver's command topic.
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    /// Move one or more named joints to target positions within the given speeds.
    MoveJoints {
        /// Joint targets keyed by URDF joint name, preserving insertion order.
        targets: IndexMap<String, JointTarget>,
        /// Stop generation counter under which the endpoint admitted this move.
        stop_generation: u64,
    },
    /// Preempt active motion and hold the current pose with power maintained.
    Hold {
        /// Stop generation counter under which this hold was issued.
        stop_generation: u64,
    },
    /// Engage emergency stop and latch motion until explicitly cleared.
    Estop {
        /// Human-readable reason explaining why emergency stop was engaged.
        reason: String,
        /// Stop generation assigned by the endpoint (`None` for legacy RCP 1 estop frames).
        stop_generation: Option<u64>,
    },
    /// Clear the emergency-stop latch for a specific stop generation.
    EstopClear {
        /// Human-readable reason explaining why emergency stop was cleared.
        reason: String,
        /// The stop generation being cleared.
        stop_generation: u64,
    },
}

impl Command {
    /// Wire `"tool"` string for this command variant.
    pub fn tool_name(&self) -> &'static str {
        match self {
            Self::MoveJoints { .. } => "move_joints",
            Self::Hold { .. } => "hold",
            Self::Estop { .. } => "estop",
            Self::EstopClear { .. } => "estop_clear",
        }
    }

    /// Validate all invariants on this command without serializing it.
    pub fn validate(&self) -> Result<(), FrameError> {
        match self {
            Self::MoveJoints { targets, .. } => {
                if targets.is_empty() {
                    return Err(FrameError::EmptyTargets);
                }
                for (joint, target) in targets {
                    target.validate_for_joint(joint)?;
                }
                Ok(())
            }
            Self::Hold { .. } | Self::Estop { .. } | Self::EstopClear { .. } => Ok(()),
        }
    }
}

/// One journal command frame published on `driver.command_topic`.
///
/// Wire form: `{"call_id": <u64>, "tool": "<name>", "args": {...}}`. Remote
/// calls may carry an extra top-level `"caller"` key, which [`Self::parse`]
/// accepts and ignores.
#[derive(Debug, Clone, PartialEq)]
pub struct CommandFrame {
    /// Monotonic call identifier echoed by the driver in its [`crate::Outcome`].
    pub call_id: u64,
    /// The tool command and its typed arguments.
    pub command: Command,
}

impl CommandFrame {
    /// Parse a JSON command frame from `driver.command_topic`.
    ///
    /// Preserves the insertion order of `targets` in [`Command::MoveJoints`],
    /// accepts and ignores an optional top-level `"caller"` key, and accepts
    /// legacy RCP 1 `estop` frames without `stop_generation`.
    pub fn parse(json: &str) -> Result<Self, FrameError> {
        let raw = parse_ordered_json(json)?;
        Self::from_ordered(raw)
    }

    /// Validate this command frame without serializing it.
    pub fn validate(&self) -> Result<(), FrameError> {
        self.command.validate()
    }

    /// Validate and serialize this command frame to compact deterministic JSON.
    pub fn to_json(&self) -> Result<String, FrameError> {
        self.validate()?;
        to_json_string(self)
    }

    fn from_ordered(value: OrderedValue) -> Result<Self, FrameError> {
        let mut root = expect_object(value, "command", "root")?;
        reject_unknown_fields(&root, &["call_id", "tool", "args", "caller"], "command")?;

        let call_id = expect_u64(
            take_required(&mut root, "call_id", "command")?,
            "command",
            "call_id",
        )?;
        let tool = expect_string(
            take_required(&mut root, "tool", "command")?,
            "command",
            "tool",
        )?;
        let raw_args = take_required(&mut root, "args", "command")?;

        let command = match tool.as_str() {
            "move_joints" => {
                let mut args = expect_object(raw_args, "command", "args")?;
                reject_unknown_fields(&args, &["targets", "stop_generation"], "move_joints.args")?;
                let raw_targets = expect_object(
                    take_required(&mut args, "targets", "move_joints.args")?,
                    "move_joints.args",
                    "targets",
                )?;
                let stop_generation = expect_u64(
                    take_required(&mut args, "stop_generation", "move_joints.args")?,
                    "move_joints.args",
                    "stop_generation",
                )?;
                if raw_targets.is_empty() {
                    return Err(FrameError::EmptyTargets);
                }
                let mut targets = IndexMap::with_capacity(raw_targets.len());
                for (joint, raw_target) in raw_targets {
                    let path_prefix = format!("targets.{joint}");
                    let parsed = JointTarget::from_ordered(
                        raw_target,
                        &joint,
                        "move_joints.args.targets",
                        &path_prefix,
                    )?;
                    targets.insert(joint, parsed);
                }
                Command::MoveJoints {
                    targets,
                    stop_generation,
                }
            }
            "hold" => {
                let mut args = expect_object(raw_args, "command", "args")?;
                reject_unknown_fields(&args, &["stop_generation"], "hold.args")?;
                let stop_generation = expect_u64(
                    take_required(&mut args, "stop_generation", "hold.args")?,
                    "hold.args",
                    "stop_generation",
                )?;
                Command::Hold { stop_generation }
            }
            "estop" => {
                let mut args = expect_object(raw_args, "command", "args")?;
                reject_unknown_fields(&args, &["reason", "stop_generation"], "estop.args")?;
                let reason = expect_string(
                    take_required(&mut args, "reason", "estop.args")?,
                    "estop.args",
                    "reason",
                )?;
                let stop_generation = match take_optional(&mut args, "stop_generation") {
                    Some(raw_gen) => expect_optional_u64(raw_gen, "estop.args", "stop_generation")?,
                    None => None,
                };
                Command::Estop {
                    reason,
                    stop_generation,
                }
            }
            "estop_clear" => {
                let mut args = expect_object(raw_args, "command", "args")?;
                reject_unknown_fields(&args, &["reason", "stop_generation"], "estop_clear.args")?;
                let reason = expect_string(
                    take_required(&mut args, "reason", "estop_clear.args")?,
                    "estop_clear.args",
                    "reason",
                )?;
                let stop_generation = expect_u64(
                    take_required(&mut args, "stop_generation", "estop_clear.args")?,
                    "estop_clear.args",
                    "stop_generation",
                )?;
                Command::EstopClear {
                    reason,
                    stop_generation,
                }
            }
            _ => return Err(FrameError::UnknownTool { tool }),
        };

        Ok(Self { call_id, command })
    }
}

#[derive(Serialize)]
struct CommandFrameWire<A: Serialize> {
    call_id: u64,
    tool: &'static str,
    args: A,
}

#[derive(Serialize)]
struct MoveJointsArgsWire<'a> {
    targets: &'a IndexMap<String, JointTarget>,
    stop_generation: u64,
}

#[derive(Serialize)]
struct HoldArgsWire {
    stop_generation: u64,
}

#[derive(Serialize)]
struct EstopArgsWire<'a> {
    reason: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    stop_generation: Option<u64>,
}

#[derive(Serialize)]
struct EstopClearArgsWire<'a> {
    reason: &'a str,
    stop_generation: u64,
}

impl Serialize for CommandFrame {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        self.validate().map_err(ser::Error::custom)?;
        let tool = self.command.tool_name();
        match &self.command {
            Command::MoveJoints {
                targets,
                stop_generation,
            } => CommandFrameWire {
                call_id: self.call_id,
                tool,
                args: MoveJointsArgsWire {
                    targets,
                    stop_generation: *stop_generation,
                },
            }
            .serialize(serializer),
            Command::Hold { stop_generation } => CommandFrameWire {
                call_id: self.call_id,
                tool,
                args: HoldArgsWire {
                    stop_generation: *stop_generation,
                },
            }
            .serialize(serializer),
            Command::Estop {
                reason,
                stop_generation,
            } => CommandFrameWire {
                call_id: self.call_id,
                tool,
                args: EstopArgsWire {
                    reason,
                    stop_generation: *stop_generation,
                },
            }
            .serialize(serializer),
            Command::EstopClear {
                reason,
                stop_generation,
            } => CommandFrameWire {
                call_id: self.call_id,
                tool,
                args: EstopClearArgsWire {
                    reason,
                    stop_generation: *stop_generation,
                },
            }
            .serialize(serializer),
        }
    }
}

impl<'de> Deserialize<'de> for CommandFrame {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let raw = deserialize_ordered(deserializer)?;
        Self::from_ordered(raw).map_err(de::Error::custom)
    }
}
