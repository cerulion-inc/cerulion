// SPDX-License-Identifier: AGPL-3.0-only
//! The command and measurement state machine.

use cerulion_core::state::CerulionState;
use cerulion_rcp::{
    Command, CommandFrame, IndexMap, JointResult, JointSample as ObservedJoint, MotionState,
    Observation, ObservedStop, Outcome, OutcomeKind, StopMotion, StopStatus,
};

use super::motion::{JointSample, MoveRefusal, Setpoints, Trajectory};

const OBSERVE_EVERY_SAMPLES: u8 = 5;

#[derive(Debug, Default, CerulionState)]
enum State {
    #[default]
    Waiting,
    Idle(Setpoints),
    Holding(Setpoints),
    Moving {
        call_id: u64,
        trajectory: Trajectory,
        setpoints: Setpoints,
    },
    Latched(Option<Setpoints>),
}

#[derive(Debug, Default, CerulionState)]
pub(crate) struct Driver {
    state: State,
    generation: u64,
    latest: Option<JointSample>,
    observation_seq: u64,
    last_observed_stamp: Option<u64>,
    sample_phase: u8,
}

pub(crate) enum Input {
    Command {
        frame: CommandFrame,
        retained_after_drop: bool,
    },
    JointState(JointSample),
    FrameDropped,
    CommandUnreadable(Option<u64>),
}

#[derive(Debug, Default)]
pub(crate) struct Outputs {
    pub(crate) setpoints: Option<(u64, Setpoints)>,
    pub(crate) observation: Option<Observation>,
    pub(crate) outcomes: Vec<Outcome>,
}

impl Driver {
    pub(crate) fn on_frame(&mut self, input: Input) -> Outputs {
        match input {
            Input::Command {
                frame,
                retained_after_drop,
            } => self.command(frame, retained_after_drop),
            Input::JointState(sample) => self.on_measurement(sample),
            Input::FrameDropped => self.stop(self.next_generation(), true, "input_dropped", None),
            Input::CommandUnreadable(call_id) => self.stop(
                self.next_generation(),
                true,
                "command_unreadable",
                call_id.map(|id| (id, OutcomeKind::Rejected)),
            ),
        }
    }

    fn command(&mut self, frame: CommandFrame, retained_after_drop: bool) -> Outputs {
        let CommandFrame { call_id, command } = frame;
        let (generation, latch, reason) = match command {
            Command::MoveJoints {
                targets,
                stop_generation,
            } => {
                let targets = targets
                    .iter()
                    .map(|(name, target)| (name.as_str(), target.position, target.speed));
                return match self.start_move(call_id, stop_generation, targets) {
                    Ok(()) => self.effects(true, true),
                    Err(reason) => self.rejected(call_id, reason),
                };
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
                // A retained clear can name the generation of a stop that
                // was lost from this very batch. Require a later clear.
                if !retained_after_drop && self.clear(stop_generation) {
                    let mut outputs = self.effects(true, false);
                    outputs
                        .outcomes
                        .push(self.outcome(call_id, OutcomeKind::Completed, None));
                    return outputs;
                }
                return self.rejected(call_id, "estop_overtaken");
            }
        };
        self.stop(
            generation,
            latch,
            reason,
            Some((call_id, OutcomeKind::Completed)),
        )
    }

    fn stop(
        &mut self,
        generation: u64,
        latch: bool,
        reason: &str,
        ack: Option<(u64, OutcomeKind)>,
    ) -> Outputs {
        let preempted = self.operation();
        let measured = self.latest.as_ref().map(JointSample::measured_positions);
        self.generation = self.generation.max(generation);
        self.state = if latch || self.latched() {
            State::Latched(measured)
        } else {
            measured.map_or(State::Waiting, State::Holding)
        };
        let mut outputs = self.effects(true, true);
        if let Some(call_id) = preempted {
            outputs
                .outcomes
                .push(self.outcome(call_id, OutcomeKind::Preempted, Some(reason)));
        }
        if let Some((call_id, kind)) = ack {
            let rejection = (kind == OutcomeKind::Rejected).then_some(reason);
            outputs
                .outcomes
                .push(self.outcome(call_id, kind, rejection));
        }
        outputs
    }

    fn effects(&mut self, observe: bool, write_setpoints: bool) -> Outputs {
        Outputs {
            observation: if observe { self.observe() } else { None },
            setpoints: if write_setpoints {
                self.setpoints()
                    .zip(self.latest.as_ref())
                    .map(|(setpoints, sample)| (sample.stamp_ns, setpoints.clone()))
            } else {
                None
            },
            outcomes: Vec::new(),
        }
    }

    fn observe(&mut self) -> Option<Observation> {
        let sample = self.latest.as_ref()?;
        self.last_observed_stamp = Some(sample.stamp_ns);
        self.observation_seq += 1;
        Some(Observation {
            seq: self.observation_seq,
            observed_at_ns: sample.stamp_ns,
            joints: sample
                .joints
                .iter()
                .map(|(name, joint)| {
                    (
                        name.clone(),
                        ObservedJoint {
                            position: joint.position,
                            velocity: joint.velocity,
                            effort: joint.effort,
                        },
                    )
                })
                .collect(),
            stop: ObservedStop {
                latched: self.latched(),
                generation: self.generation,
            },
            motion: match self.state {
                State::Waiting | State::Idle(_) => MotionState::Idle,
                State::Holding(_) => MotionState::Holding,
                State::Moving { .. } => MotionState::Moving,
                State::Latched(_) => MotionState::Stopped,
            },
            operation: self.operation(),
        })
    }

    fn outcome(&self, call_id: u64, outcome: OutcomeKind, reason: Option<&str>) -> Outcome {
        let motion = if self.operation().is_some() {
            StopMotion::Moving
        } else if self.latest.as_ref().is_some_and(JointSample::is_quiet) {
            StopMotion::Stopped
        } else {
            StopMotion::Stopping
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

    fn rejected(&mut self, call_id: u64, reason: &str) -> Outputs {
        let latest_stamp = self.latest.as_ref().map(|sample| sample.stamp_ns);
        let mut outputs = self.effects(latest_stamp != self.last_observed_stamp, false);
        outputs
            .outcomes
            .push(self.outcome(call_id, OutcomeKind::Rejected, Some(reason)));
        outputs
    }

    fn start_move<'a>(
        &mut self,
        call_id: u64,
        generation: u64,
        targets: impl IntoIterator<Item = (&'a str, f64, f64)>,
    ) -> Result<(), &'static str> {
        if self.latched() {
            return Err("estopped");
        }
        self.check_generation(generation)?;
        let held = match &mut self.state {
            State::Waiting => return Err("source_stale"),
            State::Moving { .. } => return Err("operation_in_progress"),
            State::Latched(_) => return Err("estopped"),
            State::Idle(setpoints) | State::Holding(setpoints) => setpoints,
        };
        let sample = self.latest.as_ref().ok_or("source_stale")?;
        let trajectory = Trajectory::plan(sample, targets).map_err(|reason| match reason {
            MoveRefusal::UnknownJoint => "unknown_joint",
            MoveRefusal::InvalidArgs => "invalid_args",
        })?;
        let mut setpoints = std::mem::take(held);
        for (name, _) in trajectory.targets() {
            setpoints.insert(name.to_owned(), sample.joints[name].position);
        }
        self.state = State::Moving {
            call_id,
            trajectory,
            setpoints,
        };
        Ok(())
    }

    fn on_measurement(&mut self, sample: JointSample) -> Outputs {
        if self
            .latest
            .as_ref()
            .is_some_and(|last| sample.stamp_ns <= last.stamp_ns)
        {
            return Outputs::default();
        }
        let (changed, write_setpoints, terminal) = match &mut self.state {
            State::Waiting => {
                self.state = State::Idle(sample.measured_positions());
                (true, true, None)
            }
            State::Latched(setpoints @ None) => {
                *setpoints = Some(sample.measured_positions());
                (true, true, None)
            }
            State::Idle(_) | State::Holding(_) | State::Latched(Some(_)) => (false, false, None),
            State::Moving {
                call_id,
                trajectory,
                setpoints,
            } => match trajectory.advance(&sample, setpoints) {
                Ok(false) => (false, true, None),
                Ok(true) => {
                    let terminal = (*call_id, Some(measured_results(trajectory, &sample)));
                    self.state = State::Idle(std::mem::take(setpoints));
                    (true, true, Some(terminal))
                }
                Err(_) => {
                    let terminal = (*call_id, None);
                    // Keep the last measured position for an axis missing from
                    // this sample. Its previous command must not stay active.
                    let mut frozen = self
                        .latest
                        .as_ref()
                        .map_or_else(Setpoints::new, JointSample::measured_positions);
                    frozen.extend(sample.measured_positions());
                    self.state = State::Holding(frozen);
                    (true, true, Some(terminal))
                }
            },
        };
        self.latest = Some(sample);
        self.sample_phase = (self.sample_phase + 1) % OBSERVE_EVERY_SAMPLES;
        let mut outputs = self.effects(changed || self.sample_phase == 0, write_setpoints);
        if let Some((call_id, joints)) = terminal {
            let mut outcome = if joints.is_some() {
                self.outcome(call_id, OutcomeKind::Completed, None)
            } else {
                self.outcome(call_id, OutcomeKind::Unknown, Some("unknown_joint"))
            };
            outcome.joints = joints;
            outputs.outcomes.push(outcome);
        }
        outputs
    }

    fn check_generation(&self, generation: u64) -> Result<(), &'static str> {
        if generation < self.generation {
            return Err("stale_generation");
        }
        Ok(())
    }

    fn next_generation(&self) -> u64 {
        self.generation.saturating_add(1)
    }

    fn clear(&mut self, generation: u64) -> bool {
        if let State::Latched(frozen) = &mut self.state {
            if generation == self.generation {
                self.state = frozen.take().map_or(State::Waiting, State::Holding);
                return true;
            }
        }
        false
    }

    fn latched(&self) -> bool {
        matches!(self.state, State::Latched(_))
    }

    fn operation(&self) -> Option<u64> {
        match self.state {
            State::Moving { call_id, .. } => Some(call_id),
            _ => None,
        }
    }

    fn setpoints(&self) -> Option<&Setpoints> {
        match &self.state {
            State::Waiting => None,
            State::Idle(setpoints)
            | State::Holding(setpoints)
            | State::Moving { setpoints, .. } => Some(setpoints),
            State::Latched(frozen) => frozen.as_ref(),
        }
    }
}

fn measured_results(
    trajectory: &Trajectory,
    sample: &JointSample,
) -> IndexMap<String, JointResult> {
    trajectory
        .targets()
        .map(|(name, target)| {
            (
                name.to_owned(),
                JointResult {
                    target,
                    final_position: sample.joints[name].position,
                },
            )
        })
        .collect()
}

#[cfg(test)]
mod tests;
