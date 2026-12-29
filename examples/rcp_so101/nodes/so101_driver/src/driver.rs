// SPDX-License-Identifier: AGPL-3.0-only
//! The command and measurement state machine.

// The prelude does not export the derive used to capture this driver state.
use cerulion_core::state::CerulionState;
use cerulion_rcp::{
    Command, CommandFrame, IndexMap, JointResult, JointTarget, MotionState, Observation,
    ObservedStop, Outcome, OutcomeKind, StopMotion, StopStatus,
};

use crate::motion::{JointSample, Setpoints, Trajectory};

#[derive(Debug, Default, CerulionState)]
enum State {
    #[default]
    Idle,
    Holding,
    Moving(u64, Trajectory),
    Latched,
}

#[derive(Debug, Default, CerulionState)]
pub(crate) struct Driver {
    state: State,
    setpoints: Setpoints,
    generation: u64,
    latest: Option<JointSample>,
    // The last measured position of every joint seen, so a stop freezes a
    // joint that the newest sample omits instead of leaving its old target.
    measured: Setpoints,
    observation_seq: u64,
    unobserved_feedback: bool,
    sample_phase: u8,
}

pub(crate) enum Input {
    Command(CommandFrame),
    JointState(JointSample),
    FrameDropped,
    CommandUnreadable(Option<u64>),
}

#[derive(Debug, Default, PartialEq, Clone, Copy, CerulionState)]
pub(crate) enum Ack {
    #[default]
    Ordinary,
    Estop,
    Clear(u64),
}

#[derive(Debug, Default, PartialEq)]
pub(crate) struct Outputs {
    pub(crate) ack: Ack,
    pub(crate) target_stamp: Option<u64>,
    pub(crate) observation: Option<Observation>,
    pub(crate) outcomes: Vec<Outcome>,
}

impl Driver {
    /// Apply one frame. `frozen` says an unsent freeze is pending, so newer
    /// feedback moves that freeze to the newest pose before it is sent.
    pub(crate) fn on_frame(&mut self, input: Input, fenced: bool, frozen: &mut bool) -> Outputs {
        let output = match input {
            Input::JointState(sample) => return self.on_measurement(sample, frozen),
            Input::Command(frame) => {
                let stops = matches!(frame.command, Command::Hold { .. } | Command::Estop { .. });
                let output = self.command(frame, fenced);
                if output.target_stamp.is_some() || stops {
                    *frozen = stops;
                }
                return output;
            }
            Input::FrameDropped => self.fault("input_dropped", None),
            Input::CommandUnreadable(id) => self.fault("command_unreadable", id),
        };
        *frozen = true;
        output
    }

    fn command(&mut self, frame: CommandFrame, fenced: bool) -> Outputs {
        let CommandFrame { call_id, command } = frame;
        let (generation, latch, reason) = match command {
            Command::MoveJoints {
                targets,
                stop_generation,
            } => {
                return self
                    .start_move(call_id, stop_generation, targets)
                    .unwrap_or_else(|reason| self.rejected(call_id, reason))
            }
            Command::Hold { stop_generation } => (stop_generation, false, "hold"),
            Command::Estop {
                stop_generation, ..
            } => (
                stop_generation.unwrap_or_else(|| self.next_generation()),
                true,
                "estop",
            ),
            Command::EstopClear {
                stop_generation, ..
            } => {
                // A retained clear may have crossed a stop that was lost in this batch.
                if fenced
                    || !self.latched()
                    || stop_generation != self.generation
                    || self.generation == u64::MAX
                {
                    return self.rejected(call_id, "estop_overtaken");
                }
                self.state = self.held_state();
                return Outputs {
                    ack: Ack::Clear(call_id),
                    observation: self.observe(),
                    outcomes: vec![self.outcome(call_id, OutcomeKind::Completed, None)],
                    ..Outputs::default()
                };
            }
        };
        self.generation = self.generation.max(generation);
        let mut output = self.stop(latch, reason, Some((call_id, OutcomeKind::Completed)));
        if latch {
            output.ack = Ack::Estop;
        }
        output
    }

    pub(crate) fn fault(&mut self, reason: &str, id: Option<u64>) -> Outputs {
        self.generation = self.next_generation();
        self.stop(true, reason, id.map(|id| (id, OutcomeKind::Rejected)))
    }

    fn stop(&mut self, latch: bool, reason: &str, ack: Option<(u64, OutcomeKind)>) -> Outputs {
        let interrupted = self.operation();
        self.state = if latch || self.latched() {
            State::Latched
        } else {
            self.held_state()
        };
        self.freeze();
        let observation = self.observe();
        let preempted =
            interrupted.map(|id| self.outcome(id, OutcomeKind::Preempted, Some(reason)));
        let acknowledgement = ack.map(|(id, kind)| {
            let reason = (kind == OutcomeKind::Rejected).then_some(reason);
            self.outcome(id, kind, reason)
        });
        Outputs {
            target_stamp: self.stamp(),
            observation,
            ack: Ack::Ordinary,
            outcomes: preempted.into_iter().chain(acknowledgement).collect(),
        }
    }

    fn freeze(&mut self) {
        if !self.measured.is_empty() {
            self.setpoints.clone_from(&self.measured);
        }
    }

    fn start_move(
        &mut self,
        id: u64,
        generation: u64,
        targets: IndexMap<String, JointTarget>,
    ) -> Result<Outputs, &'static str> {
        if self.latched() {
            return Err("estopped");
        }
        if generation < self.generation {
            return Err("stale_generation");
        }
        if self.operation().is_some() {
            return Err("operation_in_progress");
        }
        let sample = self.latest.as_ref().ok_or("source_stale")?;
        let trajectory = Trajectory::plan(sample, targets)?;
        for (name, _) in trajectory.targets() {
            self.setpoints
                .insert(name.to_owned(), sample.joints[name].position);
        }
        self.state = State::Moving(id, trajectory);
        Ok(Outputs {
            target_stamp: self.stamp(),
            observation: self.observe(),
            ..Outputs::default()
        })
    }

    // Bound both the lifetime union and the worst-case escaped JSON payload.
    pub(crate) fn accepts(&self, sample: &JointSample) -> bool {
        let new = sample
            .joints
            .keys()
            .filter(|name| !self.measured.contains_key(*name));
        sample.joints.keys().all(|name| name.len() <= 128)
            && self.measured.len() + new.count() <= 32
    }

    pub(crate) fn retain_measurement(&mut self, sample: JointSample) {
        if self.is_new_measurement(&sample) {
            self.record_measurement(sample);
        }
    }

    fn is_new_measurement(&self, sample: &JointSample) -> bool {
        self.stamp().is_none_or(|last| sample.stamp_ns > last)
    }

    fn record_measurement(&mut self, sample: JointSample) {
        self.measured.extend(sample.measured_positions());
        self.latest = Some(sample);
        self.unobserved_feedback = true;
        self.sample_phase = (self.sample_phase + 1) % 5;
    }

    fn on_measurement(&mut self, sample: JointSample, frozen: &mut bool) -> Outputs {
        if !self.is_new_measurement(&sample) {
            return Outputs::default();
        }
        let stamp = sample.stamp_ns;
        let first = self.latest.is_none();
        let moving = self.operation().is_some();
        let terminal = if let State::Moving(id, trajectory) = &mut self.state {
            let id = *id;
            match trajectory.advance(&sample, &mut self.setpoints) {
                Ok(false) => None,
                Ok(true) => {
                    let joints = trajectory
                        .targets()
                        .map(|(name, target)| {
                            let final_position = sample.joints[name].position;
                            let result = JointResult {
                                target,
                                final_position,
                            };
                            (name.to_owned(), result)
                        })
                        .collect();
                    self.state = State::Idle;
                    Some((id, OutcomeKind::Completed, None, Some(joints)))
                }
                Err(reason) => {
                    // A missing commanded joint must keep its last measured pose.
                    self.setpoints.clear();
                    if let Some(latest) = &self.latest {
                        self.setpoints.extend(latest.measured_positions());
                    }
                    self.setpoints.extend(sample.measured_positions());
                    self.state = State::Holding;
                    *frozen = true;
                    Some((id, OutcomeKind::Unknown, Some(reason), None))
                }
            }
        } else {
            if first {
                self.setpoints.extend(sample.measured_positions());
            }
            None
        };
        self.record_measurement(sample);
        if *frozen {
            self.freeze();
        }
        let observe = first || terminal.is_some() || self.sample_phase == 0;
        let observation = observe.then(|| self.observe()).flatten();
        let outcomes = terminal
            .into_iter()
            .map(|(id, kind, reason, joints)| Outcome {
                joints,
                ..self.outcome(id, kind, reason)
            })
            .collect();
        Outputs {
            ack: Ack::Ordinary,
            target_stamp: (first || moving || *frozen).then_some(stamp),
            observation,
            outcomes,
        }
    }

    fn observe(&mut self) -> Option<Observation> {
        let sample = self.latest.as_ref()?;
        self.unobserved_feedback = false;
        self.observation_seq = self.observation_seq.saturating_add(1);
        Some(Observation {
            seq: self.observation_seq,
            observed_at_ns: sample.stamp_ns,
            joints: sample
                .joints
                .iter()
                .map(|(name, &joint)| (name.clone(), joint))
                .collect(),
            stop: ObservedStop {
                latched: self.latched(),
                generation: self.generation,
            },
            motion: match self.state {
                State::Idle => MotionState::Idle,
                State::Holding => MotionState::Holding,
                State::Moving(..) => MotionState::Moving,
                State::Latched => MotionState::Stopped,
            },
            operation: self.operation(),
        })
    }

    fn rejected(&mut self, id: u64, reason: &str) -> Outputs {
        let observe = self.unobserved_feedback;
        Outputs {
            observation: observe.then(|| self.observe()).flatten(),
            outcomes: vec![self.outcome(id, OutcomeKind::Rejected, Some(reason))],
            ..Outputs::default()
        }
    }

    pub(crate) fn outcome(
        &self,
        call_id: u64,
        outcome: OutcomeKind,
        reason: Option<&str>,
    ) -> Outcome {
        let quiet = self.latest.as_ref().is_some_and(JointSample::is_quiet);
        let motion = match self.operation() {
            Some(_) => StopMotion::Moving,
            None if quiet => StopMotion::Stopped,
            None => StopMotion::Stopping,
        };
        Outcome {
            call_id,
            outcome,
            reason: reason.map(str::to_owned),
            observation_seq: self.observation_seq,
            joints: None,
            stop: StopStatus {
                latched: self.latched(),
                generation: self.generation,
                motion,
            },
        }
    }

    fn held_state(&self) -> State {
        if self.latest.is_some() {
            State::Holding
        } else {
            State::Idle
        }
    }

    fn next_generation(&self) -> u64 {
        self.generation.saturating_add(1)
    }

    fn latched(&self) -> bool {
        matches!(self.state, State::Latched)
    }

    fn operation(&self) -> Option<u64> {
        match self.state {
            State::Moving(id, _) => Some(id),
            _ => None,
        }
    }

    fn stamp(&self) -> Option<u64> {
        self.latest.as_ref().map(|sample| sample.stamp_ns)
    }

    pub(crate) fn measured(&self) -> &Setpoints {
        &self.measured
    }

    pub(crate) fn setpoints(&self) -> &Setpoints {
        &self.setpoints
    }
}

#[cfg(test)]
impl Driver {
    pub(crate) fn test_frame(&mut self, input: Input) -> Outputs {
        self.on_frame(input, false, &mut false)
    }
}

#[cfg(test)]
pub(crate) mod tests;
