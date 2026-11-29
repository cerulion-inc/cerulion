// SPDX-License-Identifier: AGPL-3.0-only
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]
#![deny(dead_code, unused_imports, unused_variables)]

//! Translate RCP command frames and measured joint state into SO-101 setpoints.

mod driver;
mod joint_names;
mod motion;
mod wire;

use std::collections::VecDeque;

use cerulion_core::prelude::*;
// The prelude has no flood suppression policy for application frames.
use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use cerulion_rcp::FrameError;
use native_ros2_messages::sensor_msgs::JointState;
use native_ros2_messages::std_msgs::String as RosString;

use driver::{Driver, Input, Outputs};
use motion::Setpoints;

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

    driver: Driver,
    observations: VecDeque<(u64, String)>,
    outcomes: VecDeque<(u64, String)>,
    sent_observation_seq: u64,
    #[cerulion(reconstruct)]
    command_faults: FailureRegimeLatch,
    #[cerulion(reconstruct)]
    state_faults: FailureRegimeLatch,
}

#[cerulion_node_impl]
impl So101Driver {
    fn tick(&mut self) -> Result<(), NodeError> {
        let command_drops = self.command.dropped();
        let state_drops = self.joint_state.dropped();
        let had_drop = command_drops != 0 || state_drops != 0;
        let mut target = None;
        if had_drop {
            let stopped = self.driver.on_frame(Input::FrameDropped);
            self.queue(stopped, &mut target)?;
        }

        // Each port serves its batch in wire order. Merge by publish stamp
        // across ports, with the measurement first if the stamps tie.
        let mut frames: Vec<_> = self
            .joint_state
            .iter()
            .filter_map(|frame| {
                let sample = wire::joint_state(
                    frame.header_bytes(),
                    frame.name_bytes(),
                    frame.position(),
                    frame.velocity(),
                    frame.effort(),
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
            }))
            .collect();
        frames.sort_by_key(|(stamp, _)| *stamp);
        let mut fenced = had_drop;
        for (_, mut input) in frames {
            match &mut input {
                Input::CommandUnreadable(_) => fenced = true,
                Input::Command {
                    retained_after_drop,
                    ..
                } => *retained_after_drop = fenced,
                _ => {}
            }
            let outputs = self.driver.on_frame(input);
            self.queue(outputs, &mut target)?;
        }

        if let Some((stamp, setpoints)) = target {
            self.write_setpoints(stamp, &setpoints)?;
        }
        // A port sends one frame per tick. Keep the whole result sequence,
        // including both the interrupted move and the stop acknowledgement.
        if let Some((seq, json)) = self.observations.front() {
            self.observation.data = json.as_str();
            self.sent_observation_seq = *seq;
            self.observations.pop_front();
        }
        if let Some((_, json)) = self
            .outcomes
            .front()
            .filter(|(seq, _)| *seq <= self.sent_observation_seq)
        {
            self.outcome.data = json.as_str();
            self.outcomes.pop_front();
        }
        Ok(())
    }

    fn queue(
        &mut self,
        outputs: Outputs,
        target: &mut Option<(u64, Setpoints)>,
    ) -> Result<(), NodeError> {
        if outputs.setpoints.is_some() {
            *target = outputs.setpoints;
        }
        if let Some(observation) = outputs.observation {
            self.observations
                .push_back((observation.seq, observation.to_json().map_err(json_error)?));
        }
        for outcome in outputs.outcomes {
            self.outcomes.push_back((
                outcome.observation_seq,
                outcome.to_json().map_err(json_error)?,
            ));
        }
        Ok(())
    }

    fn write_setpoints(&mut self, stamp_ns: u64, setpoints: &Setpoints) -> Result<(), NodeError> {
        let names = joint_names::encode(setpoints.keys().map(String::as_str))
            .ok_or_else(|| NodeError::Logic("joint names exceed the JointState format".into()))?;
        let positions: Vec<f64> = setpoints.values().copied().collect();
        self.joint_target.header.stamp.sec = (stamp_ns / NS_PER_SECOND) as i32;
        self.joint_target.header.stamp.nanosec = (stamp_ns % NS_PER_SECOND) as u32;
        self.joint_target.header.frame_id = "";
        self.joint_target.name = names.as_slice();
        self.joint_target.position = positions.as_slice();
        self.joint_target.velocity = &[];
        self.joint_target.effort = &[];
        Ok(())
    }
}

fn report_read(latch: &mut FailureRegimeLatch, input: &str, error: Option<&str>) {
    if let Some(error) = error {
        if latch.on_failure() == RegimeDecision::Loud {
            tracing::warn!(
                input,
                error,
                total_failures = latch.total_failures(),
                "invalid driver input"
            );
        }
    } else if let Some(suppressed) = latch.on_success() {
        tracing::info!(
            input,
            suppressed,
            total_failures = latch.total_failures(),
            "driver input recovered"
        );
    }
}

fn json_error(error: FrameError) -> NodeError {
    NodeError::Logic(error.to_string())
}
