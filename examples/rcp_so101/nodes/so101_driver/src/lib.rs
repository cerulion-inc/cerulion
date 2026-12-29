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
    output_faults: FailureRegimeLatch,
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
        self.flow.ingest(&mut self.frames, dropped);
        let mut failure = None;
        let mut observation_ok = true;
        let mut status = |flow: &mut Tick, target_ok: bool| {
            let mut observed = false;
            if let Some(reply) = flow.outcome().filter(|_| target_ok) {
                let result = (|| -> TransportResult<()> {
                    if let (true, Some(json)) = (flow.clearing(), flow.observation()) {
                        // Check capacity before exposing an unlatched observation.
                        // FillFrom commits the clear only if the observation succeeds.
                        self.outcome.fill_from_data(|dst: &mut [u8]| {
                            let available = dst.len();
                            let slot = dst.get_mut(..reply.len()).ok_or(
                                TransportError::ProxyBufferTooSmall {
                                    requested: reply.len(),
                                    available,
                                },
                            )?;
                            observed = true;
                            self.observation.set_data(json)?;
                            slot.copy_from_slice(reply.as_bytes());
                            Ok(slot.len())
                        })?;
                    } else {
                        self.outcome.data = reply;
                    }
                    Ok(())
                })();
                flow.reply_staged(result.is_ok());
                if let Err(error) = result {
                    observation_ok = !observed;
                    failure = Some(error);
                    flow.write_failed();
                }
            }
            if !observed {
                if let Some(json) = flow.observation() {
                    let result = (|| -> TransportResult<()> {
                        self.observation.data = json;
                        Ok(())
                    })();
                    if let Err(error) = result {
                        observation_ok = false;
                        failure = Some(error);
                        flow.write_failed();
                    }
                }
            }
        };

        // A status failure can create a target even on an otherwise idle fire.
        let due = self.flow.target().is_some();
        if !due {
            status(&mut self.flow, true);
        }
        let target = (|| -> TransportResult<()> {
            if let Some((stamp, _)) = self.flow.target() {
                // Keep the same key set even if staging consumes the last reply.
                let can_fault =
                    due && (self.flow.observation().is_some() || self.flow.outcome().is_some());
                let joints = self.flow.target_joints(can_fault);
                joint_names::encode(joints.keys().map(String::as_str), &mut self.target_names);
                self.joint_target.header.stamp.sec = (stamp / NS_PER_SECOND) as i32;
                self.joint_target.header.stamp.nanosec = (stamp % NS_PER_SECOND) as u32;
                self.joint_target.header.frame_id = "";
                JointState::flush_staged_nested(self.joint_target)?;
                self.joint_target.name = self.target_names.as_slice();
                self.joint_target.velocity = &[];
                self.joint_target.effort = &[];
                let positions = self.joint_target.loan_position(joints.len())?;
                // No more fallible target writes. Decide the pose only after
                // the other ports have had a chance to latch a stop.
                if due {
                    status(&mut self.flow, true);
                }
                for (slot, (name, position)) in
                    positions.iter_mut().zip(self.flow.target_joints(can_fault))
                {
                    *slot = *self.flow.setpoints().get(name).unwrap_or(position);
                }
            }
            Ok(())
        })();
        if target.is_err() {
            self.flow.write_failed();
            if due {
                status(&mut self.flow, false);
            }
        }
        self.flow.finish(target.is_ok(), observation_ok);
        if let Some(error) = target.err().or(failure) {
            if self.output_faults.on_failure() == RegimeDecision::Loud {
                tracing::warn!(error = %error, "driver output failed; stop latched");
            }
        } else if let Some(suppressed) = self.output_faults.on_success() {
            tracing::info!(suppressed, "driver outputs recovered");
        }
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

#[cfg(test)]
mod delivery;
