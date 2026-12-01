// SPDX-License-Identifier: AGPL-3.0-only

use std::collections::VecDeque;

// The prelude does not export the derive used to capture this tick state.
use cerulion_core::state::CerulionState;
use cerulion_rcp::FrameError;

use crate::driver::{Driver, Input, Outputs};
use crate::motion::Setpoints;

// Feedback must keep advancing on the sim graph's replayed clock (10 periods at 20 Hz).
const FEEDBACK_TIMEOUT_NS: u64 = 500_000_000;

#[derive(Default, CerulionState)]
pub(crate) struct Tick {
    driver: Driver,
    target_stamp: Option<u64>,
    observations: VecDeque<(u64, String)>,
    outcomes: VecDeque<(u64, String)>,
    sent_seq: u64,
    last_feedback_ns: Option<u64>,
}

impl Tick {
    pub(crate) fn ingest(
        &mut self,
        now_ns: u64,
        frames: &mut Vec<(u64, Input)>,
        command_dropped: bool,
        joint_state_dropped: bool,
    ) -> Result<(), FrameError> {
        // Stable within each port; a tied measurement informs the command.
        frames.sort_by_key(|(stamp, input)| (*stamp, !matches!(input, Input::JointState(_))));
        let unreadable = frames
            .iter()
            .any(|(_, input)| matches!(input, Input::JointStateUnreadable));
        let has_advancing_feedback = !joint_state_dropped
            && !unreadable
            && frames
                .iter()
                .any(|(_, input)| matches!(input, Input::JointState(sample) if self.driver.is_new_measurement(sample)));
        let stale = !has_advancing_feedback
            && self
                .last_feedback_ns
                .is_some_and(|last| now_ns.saturating_sub(last) >= FEEDBACK_TIMEOUT_NS);
        let dropped = command_dropped || joint_state_dropped;
        let fault = if dropped {
            Some("input_dropped")
        } else if unreadable {
            Some("joint_state_unreadable")
        } else if stale {
            Some("joint_state_stale")
        } else {
            None
        };
        let mut fenced = fault.is_some();
        if let Some(reason) = fault {
            let feedback_compromised = stale || unreadable || joint_state_dropped;
            if feedback_compromised {
                self.last_feedback_ns = None;
            }
            // Use retained feedback to freeze at the newest measured pose.
            // It must not complete or advance a move across a feedback fault,
            // and corrupted/dropped feedback must not mark state fresh for clear.
            for (_, input) in frames.extract_if(.., |(_, input)| {
                matches!(input, Input::JointState(_) | Input::JointStateUnreadable)
            }) {
                if let Input::JointState(sample) = input {
                    if self.driver.retain_measurement(sample) && !feedback_compromised {
                        self.last_feedback_ns = Some(now_ns);
                    }
                }
            }
            let outputs = self.driver.fault(reason, None);
            self.stage(outputs)?;
        }
        for (_, input) in frames.drain(..) {
            if let Input::JointState(sample) = &input {
                if self.driver.is_new_measurement(sample) {
                    self.last_feedback_ns = Some(now_ns);
                }
            }
            fenced |= matches!(input, Input::CommandUnreadable(_));
            let outputs = self
                .driver
                .on_frame(input, fenced, self.last_feedback_ns.is_some());
            self.stage(outputs)?;
        }
        Ok(())
    }

    fn stage(&mut self, outputs: Outputs) -> Result<(), FrameError> {
        self.target_stamp = outputs.target_stamp.or(self.target_stamp);
        // Keep owned JSON until its port can publish it; outcomes wait for their observation.
        if let Some(obs) = outputs.observation {
            self.observations.push_back((obs.seq, obs.to_json()?));
        }
        for out in outputs.outcomes {
            self.outcomes
                .push_back((out.observation_seq, out.to_json()?));
        }
        Ok(())
    }

    pub(crate) fn target(&self) -> Option<(u64, &Setpoints)> {
        self.target_stamp
            .map(|stamp| (stamp, self.driver.setpoints()))
    }

    pub(crate) fn observation(&self) -> Option<&str> {
        self.observations.front().map(|(_, json)| json.as_str())
    }

    pub(crate) fn outcome(&self) -> Option<&str> {
        self.outcomes
            .front()
            .filter(|(seq, _)| *seq <= self.sent_seq)
            .map(|(_, json)| json.as_str())
    }

    // A failed port write discards all of the tick's staged messages.
    pub(crate) fn published(&mut self) {
        self.target_stamp = None;
        if self.outcome().is_some() {
            self.outcomes.pop_front();
        }
        if let Some((seq, _)) = self.observations.pop_front() {
            self.sent_seq = seq;
        }
    }
}

#[cfg(test)]
mod tests;
