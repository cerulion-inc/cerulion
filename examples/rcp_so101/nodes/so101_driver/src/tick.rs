// SPDX-License-Identifier: AGPL-3.0-only

use std::collections::VecDeque;

// The prelude does not export the derive used to capture this tick state.
use cerulion_core::state::CerulionState;
use cerulion_rcp::FrameError;

use crate::driver::{Driver, Input};
use crate::motion::Setpoints;

#[derive(Default, CerulionState)]
pub(crate) struct Tick {
    driver: Driver,
    target_stamp: Option<u64>,
    observations: VecDeque<(u64, String)>,
    outcomes: VecDeque<(u64, String)>,
    sent_seq: u64,
}

impl Tick {
    pub(crate) fn ingest(
        &mut self,
        frames: &mut Vec<(u64, Input)>,
        dropped: bool,
    ) -> Result<(), FrameError> {
        // Stable within each port; a tied measurement informs the command.
        frames.sort_by_key(|(stamp, input)| (*stamp, !matches!(input, Input::JointState(_))));
        if dropped {
            // Retained feedback locates the stop pose without advancing the interrupted move.
            for (_, input) in
                frames.extract_if(.., |(_, input)| matches!(input, Input::JointState(_)))
            {
                if let Input::JointState(sample) = input {
                    self.driver.retain_measurement(sample);
                }
            }
        }
        let frames = frames.drain(..);
        let mut fenced = dropped;
        if dropped {
            self.apply(Input::FrameDropped, fenced)?;
        }
        for (_, input) in frames {
            fenced |= matches!(input, Input::CommandUnreadable(_));
            self.apply(input, fenced)?;
        }
        Ok(())
    }

    fn apply(&mut self, input: Input, fenced: bool) -> Result<(), FrameError> {
        let outputs = self.driver.on_frame(input, fenced);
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
mod tests {
    use super::*;
    use crate::motion::JointSample;
    use cerulion_rcp::OutcomeKind::{Completed, Preempted, Rejected};
    use cerulion_rcp::{Command, CommandFrame, MotionState, Observation, Outcome};

    fn sample(wire: u64, ms: u64, position: f64) -> (u64, Input) {
        let values: [&[f64]; 3] = [&[position], &[0.25], &[0.0]];
        let sample = JointSample::from_parts(ms * 1_000_000, vec!["a".into()], values).unwrap();
        (wire, Input::JointState(sample))
    }

    fn clear(wire: u64, call_id: u64) -> (u64, Input) {
        let command = Command::EstopClear {
            reason: "clear".into(),
            stop_generation: 1,
        };
        (wire, Input::Command(CommandFrame { call_id, command }))
    }

    fn target(tick: &Tick) -> Option<(u64, f64)> {
        tick.target().map(|(stamp, target)| (stamp, target["a"]))
    }

    fn obs(tick: &Tick) -> Observation {
        Observation::parse(tick.observation().unwrap()).unwrap()
    }

    fn out(tick: &Tick) -> Outcome {
        Outcome::parse(tick.outcome().unwrap()).unwrap()
    }

    #[test]
    fn merged_wire_stamps_use_measurement_first_and_send_observation_before_outcome() {
        let mut tick = Tick::default();
        let movement = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"a":{"position":1.0,"speed":1.0}},"stop_generation":0}}"#;
        let hold = r#"{"call_id":2,"tool":"hold","args":{"stop_generation":0}}"#;
        let command = |stamp, text| (stamp, Input::Command(CommandFrame::parse(text).unwrap()));
        let mut frames = vec![
            command(20, hold),
            command(10, movement),
            sample(15, 250, 0.125),
            sample(10, 0, 0.0),
        ];
        tick.ingest(&mut frames, false).unwrap();
        assert_eq!(target(&tick), Some((250_000_000, 0.125)));
        for (seq, ns, motion) in [
            (1, 0, MotionState::Idle),
            (2, 0, MotionState::Moving),
            (3, 250_000_000, MotionState::Holding),
        ] {
            let o = obs(&tick);
            assert_eq!((o.seq, o.observed_at_ns, o.motion), (seq, ns, motion));
            assert!(tick.outcome().is_none());
            tick.published();
        }
        for (id, kind) in [(1, Preempted), (2, Completed)] {
            let o = out(&tick);
            assert_eq!((o.call_id, o.outcome, o.observation_seq), (id, kind, 3));
            tick.published();
        }
        assert!(tick.outcome().is_none() && tick.observation().is_none());
    }

    #[test]
    fn batch_partition_keeps_per_port_output_sequences() {
        let run = |split| {
            let mut tick = Tick::default();
            let mut frames = vec![
                sample(10, 0, 0.0),
                clear(11, 3),
                sample(12, 10, 0.25),
                clear(13, 4),
            ];
            let suffix = frames.split_off(split);
            let (mut observations, mut outcomes, mut targets) = (vec![], vec![], vec![]);
            for mut batch in [frames, suffix, vec![], vec![]] {
                tick.ingest(&mut batch, false).unwrap();
                observations.extend(tick.observation().map(|_| obs(&tick)));
                outcomes.extend(tick.outcome().map(|_| out(&tick)));
                targets.extend(target(&tick));
                tick.published();
            }
            (observations, outcomes, targets)
        };
        let together = run(4);
        assert_eq!(together, run(2));
        let (observations, outcomes, targets) = together;
        assert_eq!(targets, [(0, 0.0)]);
        let seqs: Vec<_> = observations.iter().map(|o| o.seq).collect();
        let replies: Vec<_> = outcomes
            .iter()
            .map(|o| (o.call_id, o.outcome, o.observation_seq))
            .collect();
        assert_eq!(seqs, [1, 2]);
        assert_eq!(replies, [(3, Rejected, 1), (4, Rejected, 2)]);
    }

    #[test]
    fn dropped_batch_preempts_and_freezes_at_newest_retained_measurement() {
        let mut tick = Tick::default();
        let movement = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"a":{"position":0.35,"speed":1.0}},"stop_generation":0}}"#;
        tick.ingest(&mut vec![sample(1, 0, 0.0)], false).unwrap();
        tick.published();
        tick.ingest(
            &mut vec![(2, Input::Command(CommandFrame::parse(movement).unwrap()))],
            false,
        )
        .unwrap();
        assert_eq!(obs(&tick).motion, MotionState::Moving);
        tick.published();
        tick.ingest(&mut vec![sample(3, 250, 0.125)], false)
            .unwrap();
        assert_eq!(target(&tick), Some((250_000_000, 0.25)));
        tick.published();

        // Without the drop, the final sample would complete the move.
        tick.ingest(&mut vec![sample(5, 500, 0.35), sample(4, 350, 0.25)], true)
            .unwrap();
        assert_eq!(target(&tick), Some((500_000_000, 0.35)));
        let o = obs(&tick);
        assert_eq!((o.seq, o.observed_at_ns), (3, 500_000_000));
        assert_eq!((o.motion, o.operation), (MotionState::Stopped, None));
        assert_eq!((o.stop.latched, o.stop.generation), (true, 1));
        tick.published();
        let o = out(&tick);
        assert_eq!((o.call_id, o.outcome, o.observation_seq), (1, Preempted, 3));
        assert_eq!(o.reason.as_deref(), Some("input_dropped"));
        tick.published();
        assert!(tick.outcome().is_none());

        tick.ingest(&mut vec![sample(6, 510, 0.375)], false)
            .unwrap();
        assert_eq!(target(&tick), None);
        assert_eq!(tick.driver.setpoints()["a"], 0.35);
    }

    #[test]
    fn a_faulted_batch_refuses_its_retained_clear() {
        for dropped in [false, true] {
            let mut tick = Tick::default();
            tick.ingest(&mut vec![sample(1, 0, 0.0)], false).unwrap();
            tick.published();
            let mut frames = vec![clear(11, 3)];
            if !dropped {
                frames.push((10, Input::CommandUnreadable(None)));
            }
            tick.ingest(&mut frames, dropped).unwrap();
            let stop = obs(&tick).stop;
            assert_eq!((stop.latched, stop.generation), (true, 1));
            tick.published();
            assert_eq!(out(&tick).reason.as_deref(), Some("estop_overtaken"));
            tick.published();
            frames.push(clear(12, 4));
            tick.ingest(&mut frames, false).unwrap();
            assert!(!obs(&tick).stop.latched);
        }
    }
}
