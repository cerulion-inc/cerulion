// SPDX-License-Identifier: AGPL-3.0-only
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]
#![deny(dead_code, unused_imports, unused_variables)]

//! Translate RCP command frames and measured joint state into SO-101 setpoints.

mod driver;
mod joint_names;
mod motion;
mod tick;
mod wire;

use cerulion_core::prelude::*;
// The prelude has no flood suppression policy for application frames.
use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use native_ros2_messages::sensor_msgs::JointState;
use native_ros2_messages::std_msgs::String as RosString;

use driver::Input;
use tick::Tick;

const NS_PER_SECOND: u64 = 1_000_000_000;

#[cerulion_node(period_ms = 2)]
#[derive(Default)]
pub struct So101Driver {
    #[input(accumulate)]
    command: RosString,
    #[input(accumulate)]
    joint_state: JointState,

    #[output]
    outcome: RosString,
    #[output]
    observation: RosString,
    #[output]
    joint_target: JointState,

    flow: Tick,
    // Scratch is refilled before use; the flow holds the state needed for replay.
    #[cerulion(reconstruct)]
    frames: Vec<(u64, Input)>,
    #[cerulion(reconstruct)]
    target_names: Vec<u8>,
    #[cerulion(reconstruct)]
    target_positions: Vec<f64>,
    #[cerulion(reconstruct)]
    command_faults: FailureRegimeLatch,
    #[cerulion(reconstruct)]
    state_faults: FailureRegimeLatch,
}

#[cerulion_node_impl]
impl So101Driver {
    fn tick(&mut self) -> Result<(), NodeError> {
        let dropped = (self.command.dropped() | self.joint_state.dropped()) != 0;
        let frames = self
            .joint_state
            .iter()
            .filter_map(|frame| {
                let sample = wire::joint_state(
                    frame.header_bytes(),
                    frame.name_bytes(),
                    [frame.position(), frame.velocity(), frame.effort()],
                );
                report_read(
                    &mut self.state_faults,
                    "joint_state",
                    sample.as_ref().err().copied(),
                );
                sample
                    .ok()
                    .map(|sample| (frame.wire_timestamp_ns(), Input::JointState(sample)))
            })
            .chain(self.command.iter().map(|frame| {
                let (input, error) = wire::command(frame.data());
                report_read(&mut self.command_faults, "command", error.as_deref());
                (frame.wire_timestamp_ns(), input)
            }));
        self.frames.clear();
        self.frames.extend(frames);
        self.flow
            .ingest(&mut self.frames, dropped)
            .map_err(|error| NodeError::Logic(error.to_string()))?;
        if let Some((stamp_ns, setpoints)) = self.flow.target() {
            // Pack names and gather positions in wire order before filling the output loan.
            joint_names::encode(setpoints.keys().map(String::as_str), &mut self.target_names)
                .ok_or_else(|| {
                    NodeError::Logic("joint names exceed the JointState format".into())
                })?;
            self.target_positions.clear();
            self.target_positions.extend(setpoints.values().copied());
            self.joint_target.header.stamp.sec = (stamp_ns / NS_PER_SECOND) as i32;
            self.joint_target.header.stamp.nanosec = (stamp_ns % NS_PER_SECOND) as u32;
            self.joint_target.header.frame_id = "";
            self.joint_target.name = self.target_names.as_slice();
            self.joint_target.position = self.target_positions.as_slice();
            self.joint_target.velocity = &[];
            self.joint_target.effort = &[];
        }
        if let Some(json) = self.flow.observation() {
            self.observation.data = json;
        }
        if let Some(json) = self.flow.outcome() {
            self.outcome.data = json;
        }
        self.flow.published();
        Ok(())
    }
}

fn report_read(latch: &mut FailureRegimeLatch, input: &str, error: Option<&str>) {
    if let Some(error) = error {
        if latch.on_failure() == RegimeDecision::Loud {
            let total_failures = latch.total_failures();
            tracing::warn!(input, error, total_failures, "invalid driver input");
        }
    } else if let Some(suppressed) = latch.on_success() {
        let total_failures = latch.total_failures();
        tracing::info!(input, suppressed, total_failures, "driver input recovered");
    }
}
