// SPDX-License-Identifier: AGPL-3.0-only
//! Gripper setpoints and grip assessment from distinct, settled observations.
use super::*;
use crate::body::Gripper;

pub(super) const DEFAULT_SPEED_FRACTION: f64 = 0.1;
const BLOCKED_FRACTION: f64 = 0.05;
const SETTLE_NS: u64 = 100_000_000;
const SETTLE_DEADLINE: Duration = Duration::from_secs(1);

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Args {
    pub gripper: Option<String>,
    pub speed: Option<f64>,
}

#[derive(Default)]
struct Settling {
    anchor: Option<(u64, f64)>,
    last_seq: Option<u64>,
}
impl Settling {
    fn read(
        &mut self,
        g: &Gripper,
        observation: &Observation,
        seq: u64,
        generation: u64,
    ) -> Option<(bool, f64)> {
        if observation.seq < seq || self.last_seq.is_some_and(|last| observation.seq <= last) {
            return None;
        }
        self.last_seq = Some(observation.seq);
        let span = (g.open - g.closed).abs();
        let sample = observation.joints.get(&g.joint);
        if observation.stop.latched
            || observation.stop.generation != generation
            || observation.operation.is_some()
            || !matches!(
                observation.motion,
                cerulion_rcp::MotionState::Idle | cerulion_rcp::MotionState::Holding
            )
            || sample.is_none_or(|s| s.velocity.abs() > span * 0.02)
        {
            self.anchor = None;
            return None;
        }
        let position = sample?.position;
        let stamp = observation.observed_at_ns;
        let (t, p) = *self.anchor.get_or_insert((stamp, position));
        if stamp < t || (position - p).abs() > span * 0.003 {
            self.anchor = Some((stamp, position));
            return None;
        }
        (stamp - t >= SETTLE_NS).then(|| {
            (
                (position - g.closed) * (g.open - g.closed).signum() > span * BLOCKED_FRACTION,
                position,
            )
        })
    }
}
impl ToolHost {
    pub(super) async fn settled_grip(
        &self,
        g: &Gripper,
        seq: u64,
        generation: u64,
        fence: u64,
    ) -> Option<(bool, f64)> {
        let mut settling = Settling::default();
        let until = tokio::time::Instant::now() + SETTLE_DEADLINE;
        loop {
            if self.estopped()
                || self.stops.hold_fence() != fence
                || tokio::time::Instant::now() >= until
            {
                return None;
            }
            if let Some((obs, arrived)) = self
                .driver_observation(crate::caller::remote().is_some())
                .ok()?
            {
                if arrived.elapsed() < FRESH {
                    if let Some(result) = settling.read(g, &obs, seq, generation) {
                        return (!self.estopped() && self.stops.hold_fence() == fence)
                            .then_some(result);
                    }
                }
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn observation(seq: u64, stamp: u64, p: f64, v: f64) -> Observation {
        serde_json::from_value(json!({"seq":seq,"observed_at_ns":stamp,"joints":{"jaw":{"position":p,"velocity":v,"effort":0.}},
          "motion":"idle","operation":null,"stop":{"latched":false,"generation":3}})).unwrap()
    }

    #[test]
    fn grip_needs_distinct_still_measurements_after_the_command_and_a_directional_gap() {
        // docs/rcp.md:870-878. The same fractions apply to a rotary or sliding jaw.
        for (open, closed, position, holding) in [
            (1., 0., 0.205, true),
            (1., 0., -0.01, false),
            (0.001, 0.04, 0.030, true),
            (0.001, 0.04, 0.039, false),
        ] {
            let grip = Gripper {
                joint: "jaw".into(),
                open,
                closed,
            };
            let mut s = Settling::default();
            let mut read = |seq, stamp, p, v| s.read(&grip, &observation(seq, stamp, p, v), 10, 3);
            assert_eq!(read(9, 0, position, 0.), None);
            assert_eq!(read(10, 0, position, 0.), None);
            assert_eq!(read(10, 100_000_000, position, 0.), None);
            assert_eq!(read(11, 100_000_000, position, 1.), None);
            assert_eq!(read(12, 150_000_000, position, 0.), None);
            assert_eq!(read(13, 200_000_000, position + 0.01, 0.), None);
            assert_eq!(read(14, 250_000_000, position, 0.), None);
            assert_eq!(read(15, 349_999_999, position, 0.), None);
            assert_eq!(
                read(16, 350_000_000, position, 0.),
                Some((holding, position))
            );
        }
    }
}
