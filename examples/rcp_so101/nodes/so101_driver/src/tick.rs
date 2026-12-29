// SPDX-License-Identifier: AGPL-3.0-only

use std::collections::VecDeque;

// The prelude does not export the derive used to capture this tick state.
use cerulion_core::state::CerulionState;
use cerulion_rcp::{Command, CommandFrame, Outcome, OutcomeKind, StopStatus};

use crate::driver::{Ack, Driver, Input, Outputs};
use crate::motion::Setpoints;

#[derive(Default, CerulionState)]
pub(crate) struct Tick {
    driver: Driver,
    target_stamp: Option<u64>,
    observations: VecDeque<(u64, String)>,
    outcomes: VecDeque<Reply>,
    sent_seq: u64,
    retry: bool,
    /// The pending target is a freeze that has not been staged.
    frozen: bool,
}

#[derive(CerulionState)]
struct Reply {
    seq: u64,
    json: String,
    ack: Ack,
    failed: bool,
    /// Reports the unsent freeze, so it follows that freeze until staged.
    freeze: bool,
}

impl Reply {
    fn settle(&mut self, seq: u64, stop: StopStatus) {
        if !self.freeze {
            return;
        }
        // The driver encoded this reply itself from finite measurements.
        if let Ok(mut reply) = Outcome::parse(&self.json) {
            // `close_before` detaches replies first. Never cite another stop.
            let same = same_stop(reply.stop, stop);
            #[cfg(test)]
            assert!(same, "reply left attached across a stop change");
            if !same {
                self.freeze = false;
                return;
            }
            reply.observation_seq = seq;
            reply.stop.motion = stop.motion;
            if let Ok(json) = reply.to_json() {
                self.json = json;
                self.seq = seq;
            }
        }
    }
}

/// Whether two stop statuses share latch state and generation.
fn same_stop(a: StopStatus, b: StopStatus) -> bool {
    (a.latched, a.generation) == (b.latched, b.generation)
}

// Both accumulate ports admit ten frames per fire. Leave room for bursts,
// but never let a producer outrun either single-frame output indefinitely.
const LIMIT: usize = 64;

impl Tick {
    pub(crate) fn ingest(&mut self, frames: &mut Vec<(u64, Input)>, dropped: bool) {
        if frames.is_empty() && !dropped {
            return;
        }
        let (batch, emergency) = self.apply(frames, dropped);
        self.queue(batch, emergency);
    }

    fn apply(&mut self, frames: &mut Vec<(u64, Input)>, dropped: bool) -> (Vec<Outputs>, bool) {
        frames.sort_by_key(|(stamp, input)| (*stamp, !matches!(input, Input::JointState(_))));
        let mut emergency = dropped
            || frames.iter().any(|(_, input)| {
                matches!(
                    input,
                    Input::CommandUnreadable(_)
                        | Input::Command(CommandFrame {
                            command: Command::Estop { .. },
                            ..
                        })
                )
            });
        let mut batch = Vec::new();
        // While a freeze is unsent, it follows every newer sample. `moved`
        // records that its replies describe an older sample.
        let mut open = self.frozen;
        let mut moved = false;
        if dropped {
            if open {
                batch.extend(self.driver.close_before(&Input::FrameDropped, true, false));
            }
            for (_, input) in
                frames.extract_if(.., |(_, input)| matches!(input, Input::JointState(_)))
            {
                if let Input::JointState(sample) = input {
                    if self.driver.accepts(&sample) {
                        self.driver.retain_measurement(sample);
                    }
                }
            }
            let mut output = self.driver.on_frame(Input::FrameDropped, true);
            if open && self.target_stamp != self.driver.stamp() {
                output.settled = self.driver.settle().settled;
            }
            batch.push(output);
            open = true;
        }
        for (_, input) in frames.drain(..) {
            let input = match input {
                Input::JointState(ref sample) if !self.driver.accepts(sample) => {
                    emergency = true;
                    Input::FrameDropped
                }
                input => input,
            };
            let fenced = emergency || self.retry;
            if open {
                if let Some(closed) = self.driver.close_before(&input, fenced, moved) {
                    batch.push(closed);
                    moved = false;
                }
            }
            let fresh = matches!(&input, Input::JointState(sample) if self.driver.is_new_measurement(sample));
            let mut output = self.driver.on_frame(input, fenced);
            if output.froze {
                // This stop observed the newest sample; earlier replies join it.
                if moved {
                    output.settled = self.driver.settle().settled;
                }
                open = true;
                moved = false;
            } else if fresh && open {
                self.driver.follow(&mut output);
                moved = true;
            } else if output.target_stamp.is_some() {
                open = false;
            }
            batch.push(output);
        }
        if moved {
            batch.push(self.driver.settle());
        }
        self.frozen = open;
        (batch, emergency)
    }

    fn queue(&mut self, batch: Vec<Outputs>, mut emergency: bool) {
        let mut urgent = Vec::new();
        let mut failed = false;
        for output in batch {
            self.target_stamp = output.target_stamp.or(self.target_stamp);
            let refresh = output.settled.is_some() && !output.froze;
            if let Some(obs) = output.observation {
                if emergency {
                    self.observations.clear();
                } else if refresh && self.observations.len() >= LIMIT {
                    // Settling a freeze must not itself overflow into a fault.
                    self.observations.pop_front();
                }
                match obs.to_json() {
                    Ok(json) if self.observations.len() < LIMIT => {
                        self.observations.push_back((obs.seq, json));
                    }
                    _ => failed = true,
                }
            }
            if let Some((seq, stop)) = output.settled {
                for reply in self.outcomes.iter_mut().chain(urgent.iter_mut()) {
                    reply.settle(seq, stop);
                }
            }
            if output.detached {
                for reply in self.outcomes.iter_mut().chain(urgent.iter_mut()) {
                    reply.freeze = false;
                }
            }
            for reply in output.outcomes {
                match reply.to_json() {
                    Ok(json) => {
                        let completed = reply.outcome == OutcomeKind::Completed;
                        let item = Reply {
                            seq: reply.observation_seq,
                            json,
                            ack: if completed { output.ack } else { Ack::Ordinary },
                            failed: false,
                            freeze: output.froze,
                        };
                        if item.ack == Ack::Estop {
                            urgent.push(item);
                        } else {
                            self.outcomes.push_back(item);
                        }
                    }
                    Err(_) => failed = true,
                }
            }
        }
        let overloaded = self.outcomes.len() + urgent.len() > LIMIT;
        if failed || overloaded {
            // Only actual reply overload can evict an encodable reply.
            if overloaded {
                self.outcomes.truncate(LIMIT / 2);
            }
            if self
                .driver
                .close_before(&Input::FrameDropped, true, false)
                .is_some()
            {
                for reply in self.outcomes.iter_mut().chain(urgent.iter_mut()) {
                    reply.freeze = false;
                }
            }
            let fault = self.driver.fault("output_unavailable", None);
            self.target_stamp = fault.target_stamp.or(self.target_stamp);
            self.frozen = true;
            self.observations.clear();
            if let Some(obs) = fault.observation {
                if let Ok(json) = obs.to_json() {
                    self.observations.push_back((obs.seq, json));
                }
            }
            for reply in fault.outcomes {
                if let Ok(json) = reply.to_json() {
                    self.outcomes.push_back(Reply {
                        seq: reply.observation_seq,
                        json,
                        ack: Ack::Ordinary,
                        failed: false,
                        freeze: true,
                    });
                }
            }
            emergency = true;
        }
        for item in urgent.into_iter().rev() {
            self.outcomes.push_front(item);
        }
        self.outcomes.truncate(LIMIT);
        if emergency {
            // A delayed clear success could reopen the daemon after a new fault.
            self.outcomes.retain_mut(|reply| {
                if let Ack::Clear(id) = reply.ack {
                    let rejected =
                        self.driver
                            .outcome(id, OutcomeKind::Rejected, Some("estop_overtaken"));
                    let Ok(json) = rejected.to_json() else {
                        return false;
                    };
                    reply.json = json;
                    reply.seq = rejected.observation_seq;
                    reply.ack = Ack::Ordinary;
                }
                true
            });
            self.retry = true;
        }
    }

    pub(crate) fn target(&self) -> Option<(u64, &Setpoints)> {
        self.target_stamp
            .map(|stamp| (stamp, self.driver.setpoints()))
    }

    pub(crate) fn observation(&self) -> Option<&str> {
        self.observations.front().map(|(_, json)| json.as_str())
    }

    pub(crate) fn outcome(&self) -> Option<&str> {
        let reply = self.outcomes.front()?;
        (reply.ack == Ack::Estop || reply.seq <= self.sent_seq).then_some(reply.json.as_str())
    }

    pub(crate) fn clearing(&self) -> bool {
        matches!(self.outcomes.front().map(|r| r.ack), Some(Ack::Clear(_)))
    }

    pub(crate) fn reply_staged(&mut self, success: bool) {
        if success {
            self.outcomes.pop_front();
        } else if let Some(reply) = self.outcomes.front_mut() {
            reply.failed = true;
        }
    }

    pub(crate) fn target_joints(&self, can_fault: bool) -> &Setpoints {
        // A sibling failure can expand the hold to all measured joints.
        if can_fault {
            self.driver.measured()
        } else {
            self.driver.setpoints()
        }
    }

    pub(crate) fn setpoints(&self) -> &Setpoints {
        self.driver.setpoints()
    }

    pub(crate) fn write_failed(&mut self) {
        if !self.retry {
            let closed = self.driver.close_before(&Input::FrameDropped, true, false);
            let fault = self.driver.fault("output_unavailable", None);
            self.queue(closed.into_iter().chain([fault]).collect(), true);
            self.frozen = true;
        }
    }

    pub(crate) fn finish(&mut self, target_ok: bool, observation_ok: bool) {
        if target_ok {
            self.target_stamp = None;
            if self.frozen {
                self.frozen = false;
                for reply in &mut self.outcomes {
                    reply.freeze = false;
                }
            }
        }
        if observation_ok {
            if let Some((seq, _)) = self.observations.pop_front() {
                self.sent_seq = seq;
            }
        }
        self.retry = self.target_stamp.is_some()
            || !observation_ok
            || self.outcomes.iter().any(|r| r.failed);
    }

    #[cfg(test)]
    fn published(&mut self) {
        if self.outcome().is_some() {
            self.reply_staged(true);
        }
        self.finish(true, true);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::JointSample;
    use cerulion_rcp::OutcomeKind::{Completed, Preempted, Rejected};
    use cerulion_rcp::{Command, CommandFrame, MotionState, Observation, Outcome, StopMotion};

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
        tick.ingest(&mut frames, false);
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
                tick.ingest(&mut batch, false);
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
        tick.ingest(&mut vec![sample(1, 0, 0.0)], false);
        tick.published();
        tick.ingest(
            &mut vec![(2, Input::Command(CommandFrame::parse(movement).unwrap()))],
            false,
        );
        assert_eq!(obs(&tick).motion, MotionState::Moving);
        tick.published();
        tick.ingest(&mut vec![sample(3, 250, 0.125)], false);
        assert_eq!(target(&tick), Some((250_000_000, 0.25)));
        tick.published();

        // Without the drop, the final sample would complete the move.
        tick.ingest(&mut vec![sample(5, 500, 0.35), sample(4, 350, 0.25)], true);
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

        tick.ingest(&mut vec![sample(6, 510, 0.375)], false);
        assert_eq!(target(&tick), None);
        assert_eq!(tick.driver.setpoints()["a"], 0.35);
    }

    fn movement(wire: u64, joint: &str) -> (u64, Input) {
        let raw = format!(
            r#"{{"call_id":1,"tool":"move_joints","args":{{"targets":{{"{joint}":{{"position":1.0,"speed":1.0}}}},"stop_generation":0}}}}"#
        );
        (wire, Input::Command(CommandFrame::parse(&raw).unwrap()))
    }

    fn quiet(wire: u64, ms: u64, position: f64) -> (u64, Input) {
        let values: [&[f64]; 3] = [&[position], &[0.0], &[0.0]];
        let sample = JointSample::from_parts(ms * 1_000_000, vec!["a".into()], values).unwrap();
        (wire, Input::JointState(sample))
    }

    fn moving() -> Tick {
        let mut tick = Tick::default();
        tick.ingest(&mut vec![quiet(1, 0, 0.0), movement(2, "a")], false);
        tick.published();
        tick.published();
        tick
    }

    type Drained = (Vec<(u64, u64)>, Vec<(u64, u64, StopMotion)>);
    type Stop = fn(u64) -> (u64, Input);

    fn drain(tick: &mut Tick) -> Drained {
        let (mut seen, mut replies) = (vec![], vec![]);
        while tick.observation().is_some() || tick.outcome().is_some() {
            if tick.observation().is_some() {
                let o = obs(tick);
                seen.push((o.seq, o.observed_at_ns / 1_000_000));
            }
            if tick.outcome().is_some() {
                let o = out(tick);
                replies.push((o.call_id, o.observation_seq, o.stop.motion));
            }
            tick.published();
        }
        (seen, replies)
    }

    #[test]
    fn a_freeze_and_its_replies_follow_later_feedback_in_the_batch() {
        use StopMotion::Stopping;
        let unreadable = |wire| (wire, Input::CommandUnreadable(Some(9)));
        let cases: [(Stop, u64); 3] = [(estop, 7), (hold, 2), (unreadable, 9)];
        for (stop, id) in cases {
            let mut tick = moving();
            tick.ingest(
                &mut vec![sample(5, 20, 0.25), stop(3), quiet(4, 10, 0.125)],
                false,
            );
            assert_eq!(target(&tick), Some((20_000_000, 0.25)));
            let (seen, mut replies) = drain(&mut tick);
            let expected: &[(u64, u64)] = if id == 2 {
                &[(3, 0), (4, 20)]
            } else {
                &[(4, 20)]
            };
            assert_eq!(seen, expected);
            replies.sort_by_key(|r| r.0);
            assert_eq!(replies, [(1, 4, Stopping), (id, 4, Stopping)]);
            // A staged freeze stays where it was.
            tick.ingest(&mut vec![sample(6, 30, 0.375)], false);
            assert_eq!(target(&tick), None);
            assert_eq!(tick.setpoints()["a"], 0.25);
        }

        // A second stop in the same generation observes the newest sample,
        // and the first joins it.
        let mut tick = moving();
        tick.ingest(&mut vec![hold(3), sample(4, 10, 0.125), hold(5)], false);
        let (seen, replies) = drain(&mut tick);
        assert_eq!(seen, [(3, 0), (4, 10)]);
        assert_eq!(
            replies,
            [(1, 4, Stopping), (2, 4, Stopping), (2, 4, Stopping)]
        );

        // A later estop gets its own observation after the hold settles.
        let mut tick = moving();
        tick.ingest(&mut vec![hold(3), sample(4, 10, 0.125), estop(5)], false);
        let (seen, replies) = drain(&mut tick);
        assert_eq!(seen, [(5, 10)]);
        assert_eq!(
            replies,
            [(7, 5, Stopping), (1, 4, Stopping), (2, 4, Stopping)]
        );
        assert_eq!(tick.setpoints()["a"], 0.125);

        // Feedback that first arrives after the stop.
        let mut tick = Tick::default();
        tick.ingest(&mut vec![estop(1), quiet(2, 10, 0.5)], false);
        assert_eq!(target(&tick), Some((10_000_000, 0.5)));
        assert_eq!(
            drain(&mut tick),
            (vec![(1, 10)], vec![(7, 1, StopMotion::Stopped)])
        );
    }

    #[test]
    fn a_retried_freeze_follows_newer_feedback() {
        let mut tick = moving();
        tick.ingest(&mut vec![estop(3)], false);
        assert_eq!(obs(&tick).seq, 3);
        tick.write_failed();
        tick.finish(false, true);
        tick.ingest(&mut vec![sample(4, 10, 0.125)], false);
        assert_eq!(target(&tick), Some((10_000_000, 0.125)));
        let o = obs(&tick);
        assert_eq!(
            (o.seq, o.observed_at_ns, o.stop.latched),
            (4, 10_000_000, true)
        );
        assert_eq!(out(&tick).observation_seq, 4);
        assert_eq!(out(&tick).stop.generation, 1);
        assert_eq!(
            drain(&mut tick).1,
            [(7, 4, StopMotion::Stopping), (1, 4, StopMotion::Stopping)]
        );
    }

    #[test]
    fn a_fault_during_retry_detaches_the_earlier_replies() {
        use StopMotion::Stopped;
        // A dropped batch latches a new generation.
        let mut tick = moving();
        tick.ingest(&mut vec![estop(3)], false);
        tick.write_failed();
        tick.finish(false, true);
        tick.ingest(&mut vec![sample(4, 10, 0.125)], true);
        assert_eq!(target(&tick), Some((10_000_000, 0.125)));
        assert_eq!(obs(&tick).stop.generation, 2);
        assert_eq!(out(&tick).stop.generation, 1);
        assert_eq!(
            drain(&mut tick),
            (vec![(4, 10)], vec![(7, 3, Stopped), (1, 3, Stopped)])
        );

        // So does the write failure itself after a hold.
        let mut tick = moving();
        tick.ingest(&mut vec![hold(3)], false);
        tick.write_failed();
        tick.finish(false, true);
        tick.ingest(&mut vec![sample(4, 10, 0.125)], false);
        assert_eq!(target(&tick), Some((10_000_000, 0.125)));
        assert_eq!(
            drain(&mut tick),
            (vec![(5, 10)], vec![(1, 3, Stopped), (2, 3, Stopped)])
        );

        // A write failure during motion opens a freeze of its own.
        let mut tick = moving();
        tick.ingest(&mut vec![quiet(3, 10, 0.0)], false);
        tick.write_failed();
        tick.finish(false, true);
        tick.ingest(&mut vec![sample(4, 20, 0.125)], false);
        assert_eq!(target(&tick), Some((20_000_000, 0.125)));
        assert_eq!(
            drain(&mut tick),
            (vec![(4, 20)], vec![(1, 4, StopMotion::Stopping)])
        );
    }

    #[test]
    fn following_feedback_keeps_periodic_observations_in_order() {
        let mut tick = moving();
        let mut batch = vec![hold(3)];
        batch.extend((1..=10).map(|i| quiet(3 + i, i * 10, 0.25)));
        tick.ingest(&mut batch, false);
        assert_eq!(target(&tick), Some((100_000_000, 0.25)));
        let (seen, replies) = drain(&mut tick);
        assert_eq!(seen, [(3, 0), (4, 40), (5, 90), (6, 100)]);
        assert_eq!(
            replies,
            [(1, 6, StopMotion::Stopped), (2, 6, StopMotion::Stopped)]
        );
    }

    #[test]
    fn a_move_after_a_hold_is_admitted_on_the_feedback_before_it() {
        let mut tick = Tick::default();
        tick.ingest(
            &mut vec![hold(1), movement(2, "a"), quiet(3, 10, 0.5)],
            false,
        );
        assert_eq!(target(&tick), Some((10_000_000, 0.5)));
        assert_eq!(obs(&tick).motion, MotionState::Holding);
        let (_, replies) = drain(&mut tick);
        assert_eq!(
            replies,
            [(2, 1, StopMotion::Stopped), (1, 0, StopMotion::Stopping)]
        );

        // An admitted move ends the freeze at the sample before it.
        let mut tick = moving();
        tick.ingest(
            &mut vec![
                hold(3),
                quiet(4, 10, 0.125),
                movement(5, "a"),
                sample(6, 260, 0.2),
            ],
            false,
        );
        assert_eq!(target(&tick), Some((260_000_000, 0.375)));
        let (seen, replies) = drain(&mut tick);
        assert_eq!(seen, [(3, 0), (4, 10), (5, 10)]);
        assert_eq!(
            replies,
            [(1, 4, StopMotion::Stopped), (2, 4, StopMotion::Stopped)]
        );
    }

    #[test]
    fn settling_a_freeze_does_not_overflow_a_full_observation_queue() {
        let mut tick = moving();
        for _ in 0..LIMIT - 1 {
            let output = tick.driver.test_frame(hold(3).1);
            tick.queue(vec![output], false);
            tick.outcomes.clear();
        }
        tick.frozen = false;
        tick.target_stamp = None;
        assert_eq!(tick.observations.len(), LIMIT - 1);
        tick.ingest(&mut vec![hold(100), quiet(101, 10, 0.25)], false);
        assert_eq!(target(&tick), Some((10_000_000, 0.25)));
        let (seen, replies) = drain(&mut tick);
        assert_eq!(seen.len(), LIMIT);
        assert_eq!(seen.last(), Some(&(67, 10)));
        assert_eq!(replies, [(2, 67, StopMotion::Stopped)]);
        assert!(!tick.driver.outcome(0, Completed, None).stop.latched);
    }

    #[test]
    fn a_faulted_batch_refuses_its_retained_clear() {
        for dropped in [false, true] {
            let mut tick = Tick::default();
            tick.ingest(&mut vec![sample(1, 0, 0.0)], false);
            tick.published();
            let mut frames = vec![clear(11, 3)];
            if !dropped {
                frames.push((10, Input::CommandUnreadable(None)));
            }
            tick.ingest(&mut frames, dropped);
            let stop = obs(&tick).stop;
            assert_eq!((stop.latched, stop.generation), (true, 1));
            tick.published();
            assert_eq!(out(&tick).reason.as_deref(), Some("estop_overtaken"));
            tick.published();
            frames.push(clear(12, 4));
            tick.ingest(&mut frames, false);
            assert!(!obs(&tick).stop.latched);
        }
    }

    #[test]
    fn oversized_move_cannot_hide_estop() {
        let mut tick = Tick::default();
        let cmd = |stamp, raw| (stamp, crate::wire::command(Ok::<_, &str>(raw)).0);
        let movement = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"a":{"position":1.0,"speed":1.0}},"stop_generation":0}}"#;
        tick.ingest(&mut vec![sample(1, 0, 0.125), cmd(2, movement)], false);
        tick.published();
        tick.published();
        let bad = movement.replace(":1,", ":9007199254740992,");
        let stop = r#"{"call_id":7,"tool":"estop","args":{"reason":"stop"}}"#;
        tick.ingest(&mut vec![cmd(3, &bad), cmd(4, stop)], false);
        assert_eq!(target(&tick), Some((0, 0.125)));
        let stopped = obs(&tick);
        assert_eq!(
            (
                stopped.motion,
                stopped.stop.latched,
                stopped.stop.generation
            ),
            (MotionState::Stopped, true, 2)
        );
        let ack = out(&tick);
        assert_eq!(
            (ack.call_id, ack.outcome, ack.observation_seq),
            (7, Completed, stopped.seq)
        );
    }
    fn estop(wire: u64) -> (u64, Input) {
        (
            wire,
            Input::Command(CommandFrame {
                call_id: 7,
                command: Command::Estop {
                    reason: "stop".into(),
                    stop_generation: None,
                },
            }),
        )
    }

    #[test]
    fn stop_precedes_backlog_and_fences_both_sides_of_the_batch() {
        for order in [true, false] {
            let mut tick = Tick::default();
            tick.ingest(&mut vec![sample(1, 0, 0.125)], false);
            tick.published();
            tick.ingest(&mut vec![clear(2, 4), clear(3, 5)], false);
            tick.published();
            let mut batch = vec![clear(if order { 4 } else { 6 }, 6), estop(5)];
            tick.ingest(&mut batch, false);
            assert!(obs(&tick).stop.latched);
            assert_eq!(out(&tick).call_id, 7);
            tick.published();
            assert_eq!(out(&tick).call_id, 5);
            tick.published();
            assert_eq!(out(&tick).outcome, Rejected);
        }
    }

    #[test]
    fn before_feedback_stop_acknowledges_without_inventing_a_pose() {
        let mut tick = Tick::default();
        tick.ingest(&mut vec![clear(0, 4), clear(0, 5)], false);
        tick.published();
        tick.ingest(&mut vec![clear(1, 1), estop(2), clear(3, 3)], false);
        assert!(tick.target().is_none() && tick.observation().is_none());
        let o = out(&tick);
        assert_eq!((o.call_id, o.observation_seq, o.stop.latched), (7, 0, true));
        tick.published();
        for id in [5, 1, 3] {
            let reply = out(&tick);
            assert_eq!(
                (reply.call_id, reply.outcome, reply.observation_seq),
                (id, Rejected, 0)
            );
            tick.published();
        }
        tick.ingest(&mut vec![sample(4, 1, 0.25)], false);
        assert!(obs(&tick).stop.latched);
        assert_eq!(target(&tick), Some((1_000_000, 0.25)));
    }

    #[test]
    fn overload_bounds_both_queues_and_preserves_the_stop_slot() {
        for observations in [false, true] {
            let mut tick = Tick::default();
            tick.ingest(&mut vec![sample(0, 0, 0.25)], false);
            tick.published();
            let mut saw_stop = false;
            for i in 1..=200 {
                let mut batch = if observations {
                    (0..10).map(|j| sample(j, i * 10 + j, 0.25)).collect()
                } else {
                    vec![clear(1, 2), clear(2, 3)]
                };
                tick.ingest(&mut batch, false);
                if tick.target().is_some() {
                    assert!(obs(&tick).stop.latched);
                    saw_stop = true;
                }
                assert!(tick.outcomes.len() <= LIMIT && tick.observations.len() <= LIMIT);
                tick.published();
            }
            assert!(saw_stop);
            tick.ingest(&mut vec![estop(3)], false);
            assert!(obs(&tick).stop.latched);
            assert_eq!(out(&tick).call_id, 7);
        }
    }

    fn hold(wire: u64) -> (u64, Input) {
        (
            wire,
            Input::Command(CommandFrame {
                call_id: 2,
                command: Command::Hold { stop_generation: 0 },
            }),
        )
    }

    #[test]
    fn stop_preserves_completed_move_and_queued_hold_replies() {
        let movement = r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"a":{"position":1.0,"speed":1.0}},"stop_generation":0}}"#;
        for completed in [true, false] {
            let mut tick = Tick::default();
            let start = (2, Input::Command(CommandFrame::parse(movement).unwrap()));
            tick.ingest(&mut vec![sample(1, 0, 0.0), start], false);
            tick.published();
            if completed {
                tick.ingest(&mut vec![sample(3, 1000, 1.0), estop(4)], false);
            } else {
                tick.ingest(&mut vec![hold(3)], false);
                assert_eq!(obs(&tick).seq, 2);
                tick.published();
                assert!(tick.outcome().is_none());
                tick.ingest(&mut vec![estop(4)], false);
            }
            let stopped = obs(&tick);
            assert_eq!(
                (stopped.seq, stopped.stop.latched, stopped.stop.generation),
                (4, true, 1)
            );
            let ack = out(&tick);
            assert_eq!(
                (ack.call_id, ack.observation_seq, ack.stop.generation),
                (7, 4, 1)
            );
            tick.published();
            let reply = out(&tick);
            assert_eq!(
                (
                    reply.call_id,
                    reply.observation_seq,
                    reply.stop.generation,
                    reply.stop.latched
                ),
                (1, 3, 0, false)
            );
            tick.published();
            if completed {
                assert_eq!(reply.outcome, Completed);
                assert_eq!(reply.joints.unwrap()["a"].final_position, 1.0);
            } else {
                assert_eq!(reply.outcome, Preempted);
                let held = out(&tick);
                assert_eq!(
                    (
                        held.call_id,
                        held.outcome,
                        held.observation_seq,
                        held.stop.generation
                    ),
                    (2, Completed, 3, 0)
                );
                tick.published();
            }
            assert!(tick.outcome().is_none());
        }
    }

    #[test]
    fn codec_errors_latch_alone_or_on_either_side_of_a_stop() {
        for stop_at in [None, Some(0), Some(1)] {
            for observation in [true, false] {
                let mut tick = Tick::default();
                tick.ingest(&mut vec![sample(1, 0, 0.25)], false);
                tick.published();
                let mut batch = Vec::new();
                if stop_at == Some(0) {
                    batch.push(tick.driver.test_frame(estop(2).1));
                }
                let mut broken = tick.driver.test_frame(hold(3).1);
                if observation {
                    broken.observation.as_mut().unwrap().joints["a"].position = f64::NAN;
                } else {
                    broken.outcomes[0].joints = Some(
                        [(
                            "a".into(),
                            cerulion_rcp::JointResult {
                                target: f64::NAN,
                                final_position: 0.25,
                            },
                        )]
                        .into_iter()
                        .collect(),
                    );
                }
                batch.push(broken);
                if stop_at == Some(1) {
                    batch.push(tick.driver.test_frame(estop(4).1));
                }
                tick.queue(batch, stop_at.is_some());
                let observed = obs(&tick);
                assert_eq!(
                    (observed.stop.latched, observed.stop.generation),
                    (true, if stop_at.is_some() { 2 } else { 1 })
                );
                assert_eq!(target(&tick), Some((0, 0.25)));
                if let Some(index) = stop_at {
                    let ack = out(&tick);
                    assert_eq!(
                        (ack.call_id, ack.observation_seq, ack.stop.generation),
                        (7, 2 + index, 1)
                    );
                }
                tick.published();
                if observation {
                    assert_eq!(out(&tick).call_id, 2);
                    tick.published();
                }
                assert!(tick.outcome().is_none());
            }
        }
    }

    #[test]
    fn changing_joint_names_cannot_grow_the_frozen_pose_without_bound() {
        let mut tick = Tick::default();
        for i in 0..=32 {
            let sample =
                JointSample::from_parts(i, vec![format!("joint{i}")], [&[0.125]; 3]).unwrap();
            tick.ingest(&mut vec![(i, Input::JointState(sample))], false);
            if i == 32 {
                assert!(obs(&tick).stop.latched);
                assert_eq!(tick.target().unwrap().1.len(), 32);
            }
            tick.published();
        }
    }

    #[test]
    fn unreadable_alone_freezes_and_a_later_fault_fences_an_earlier_clear() {
        let mut tick = Tick::default();
        let bad = || crate::wire::command(Ok::<_, &str>("{")).0;
        tick.ingest(&mut vec![sample(1, 10, 0.125), (2, bad())], false);
        assert_eq!(target(&tick), Some((10_000_000, 0.125)));
        assert!(obs(&tick).stop.latched);
        tick.published();
        tick.ingest(&mut vec![clear(3, 8), (4, bad())], false);
        let stopped = obs(&tick);
        assert_eq!((stopped.stop.latched, stopped.stop.generation), (true, 2));
        assert_eq!(out(&tick).reason.as_deref(), Some("estop_overtaken"));
    }

    #[test]
    fn write_failure_revokes_an_unsent_clear() {
        let mut tick = Tick::default();
        tick.ingest(&mut vec![sample(1, 0, 0.25), estop(2)], false);
        tick.published();
        tick.ingest(&mut vec![clear(3, 8)], false);
        assert!(!obs(&tick).stop.latched);
        tick.published();
        tick.ingest(&mut vec![hold(4)], false);
        assert!(tick.target().is_some() && tick.observation().is_some());
        assert_eq!(out(&tick).outcome, Completed);
        tick.reply_staged(false);
        tick.write_failed();
        assert!(obs(&tick).stop.latched);
        assert_eq!(target(&tick), Some((0, 0.25)));
        tick.finish(true, true);
        let reply = out(&tick);
        assert_eq!(
            (reply.call_id, reply.outcome, reply.stop.latched),
            (8, Rejected, true)
        );
    }

    #[test]
    fn a_hold_before_feedback_reports_holding_in_either_batching() {
        for split in [false, true] {
            let mut tick = Tick::default();
            let mut frames = vec![hold(1), quiet(2, 10, 0.5)];
            if split {
                let rest = frames.split_off(1);
                tick.ingest(&mut frames, false);
                assert!(tick.target().is_none());
                tick.published();
                frames = rest;
            }
            tick.ingest(&mut frames, false);
            assert_eq!(target(&tick), Some((10_000_000, 0.5)));
            assert_eq!(obs(&tick).motion, MotionState::Holding);
        }
    }

    /// Every observation and reply the driver has produced in one run.
    #[derive(Default)]
    struct Ledger {
        seen: Vec<Observation>,
        issued: std::collections::BTreeMap<u64, StopStatus>,
        newest: u64,
    }

    impl Ledger {
        fn record(&mut self, o: &Observation) {
            if let Some(last) = self.seen.last() {
                assert!(o.seq == last.seq + 1 && o.observed_at_ns >= last.observed_at_ns);
            }
            self.seen.push(o.clone());
        }

        fn cited(&self, reply: &Outcome) -> Option<&Observation> {
            let seq = reply.observation_seq.checked_sub(1)?;
            let o = &self.seen[seq as usize];
            assert_eq!(
                (o.stop.latched, o.stop.generation),
                (reply.stop.latched, reply.stop.generation),
                "{reply:?} cites {o:?}"
            );
            Some(o)
        }

        fn check(&mut self, tick: &Tick) {
            let now = tick.driver.stop_status();
            if let Some((_, json)) = tick.observations.back() {
                let o = Observation::parse(json).unwrap();
                if self.seen.last().is_none_or(|last| o.seq > last.seq) {
                    self.record(&o);
                }
            }
            for item in &tick.outcomes {
                let reply = Outcome::parse(&item.json).unwrap();
                assert_eq!(reply.observation_seq, item.seq);
                let issued = self.issued.entry(reply.call_id).or_insert(reply.stop);
                // Only a revoked clear is reissued, as a rejection.
                if reply.reason.as_deref() == Some("estop_overtaken") {
                    *issued = reply.stop;
                }
                assert!(same_stop(*issued, reply.stop), "retagged {reply:?}");
                let cited = self.cited(&reply);
                if matches!(item.ack, Ack::Clear(_)) {
                    assert!(!now.latched && same_stop(reply.stop, now));
                }
                if item.freeze {
                    assert!(tick.frozen && same_stop(reply.stop, now));
                    assert_eq!(reply.stop.motion, now.motion);
                    match (tick.target(), cited) {
                        (Some((stamp, pose)), Some(o)) => {
                            assert_eq!(stamp, self.newest);
                            assert_eq!(o.observed_at_ns, stamp);
                            assert_eq!(o.joints["a"].position, pose["a"]);
                        }
                        (None, None) => {}
                        other => panic!("freeze mismatch: {other:?}"),
                    }
                }
            }
        }

        fn fire(&mut self, tick: &mut Tick, mut frames: Vec<(u64, Input)>, fail: bool) {
            let stops = frames.iter().any(|(_, input)| {
                matches!(
                    input,
                    Input::Command(CommandFrame {
                        command: Command::Estop { .. },
                        ..
                    })
                )
            });
            let (batch, emergency) = tick.apply(&mut frames, false);
            for output in &batch {
                if let Some(o) = &output.observation {
                    self.record(o);
                }
                for reply in &output.outcomes {
                    self.cited(reply);
                    self.issued.insert(reply.call_id, reply.stop);
                }
            }
            tick.queue(batch, emergency);
            self.check(tick);
            if stops {
                assert_eq!(tick.outcomes[0].ack, Ack::Estop);
                assert!(tick.outcome().is_some());
                if self.newest > 0 {
                    assert_eq!(tick.target().unwrap().0, self.newest);
                    assert!(obs(tick).stop.latched);
                }
            }
            if fail && tick.target().is_some() {
                tick.write_failed();
                self.check(tick);
                tick.finish(false, true);
            } else {
                tick.published();
            }
        }
    }

    #[test]
    fn short_interleavings_keep_replies_consistent_with_their_observations() {
        const KINDS: usize = 6;
        let frame = |kind: usize, n: u64| -> (u64, Input) {
            let command = match kind {
                0 => Command::Hold {
                    stop_generation: n % 2,
                },
                1 => Command::Estop {
                    reason: "stop".into(),
                    stop_generation: None,
                },
                2 => Command::EstopClear {
                    reason: "clear".into(),
                    stop_generation: 1,
                },
                3 => {
                    let Input::Command(mut frame) = movement(n, "a").1 else {
                        unreachable!()
                    };
                    if let Command::MoveJoints {
                        stop_generation, ..
                    } = &mut frame.command
                    {
                        *stop_generation = 9;
                    }
                    frame.call_id = 100 + n;
                    return (n, Input::Command(frame));
                }
                4 => {
                    let make = if n.is_multiple_of(2) { quiet } else { sample };
                    return make(n, n, n as f64 / 64.0);
                }
                _ => {
                    let name = vec!["x".repeat(129)];
                    let refused = JointSample::from_parts(n, name, [&[0.0]; 3]).unwrap();
                    return (n, Input::JointState(refused));
                }
            };
            let call_id = 100 + n;
            (n, Input::Command(CommandFrame { call_id, command }))
        };
        for code in 0..KINDS.pow(3) {
            let kinds = [code % KINDS, code / KINDS % KINDS, code / KINDS / KINDS];
            for start in 0..3 {
                for (split, fail) in [(3, false), (3, true), (1, false), (1, true), (2, true)] {
                    let (mut tick, mut ledger) = (Tick::default(), Ledger::default());
                    let mut feed = |tick: &mut Tick, plan: &[(usize, u64)], fail| {
                        let frames = plan.iter().map(|&(kind, n)| frame(kind, n)).collect();
                        if let Some(&(_, n)) = plan.iter().rfind(|p| p.0 == 4) {
                            ledger.newest = n * 1_000_000;
                        }
                        ledger.fire(tick, frames, fail);
                    };
                    match start {
                        1 => feed(&mut tick, &[(4, 1), (3, 2)], false),
                        2 => feed(&mut tick, &[(4, 1), (1, 2)], false),
                        _ => {}
                    }
                    let plan: Vec<_> = kinds.iter().zip(3..).map(|(&k, n)| (k, n)).collect();
                    feed(&mut tick, &plan[..split], fail);
                    if split < 3 {
                        feed(&mut tick, &plan[split..], false);
                    }
                    // A retry with more feedback, then proof that a staged
                    // freeze stays put.
                    feed(&mut tick, &[(4, 7)], false);
                    if !matches!(tick.driver.stop_status().motion, StopMotion::Moving) {
                        let held = tick.setpoints().clone();
                        feed(&mut tick, &[(4, 8)], false);
                        assert!(tick.target().is_none());
                        assert_eq!(tick.setpoints(), &held);
                    }
                }
            }
        }
    }
}
