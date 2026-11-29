// SPDX-License-Identifier: AGPL-3.0-only
//! Joint samples and trajectories in simulator time.

use std::collections::BTreeMap;

use cerulion_core::state::CerulionState;

/// Allow about one degree of position error at the target.
pub(crate) const POSITION_TOLERANCE_RAD: f64 = 0.02;
/// Below this speed, motion is small enough to count as settled.
pub(crate) const SETTLED_SPEED_RAD_S: f64 = 0.02;
/// Require five consecutive quiet samples at the target setpoint (about 50 ms).
pub(crate) const SETTLED_SAMPLES: u8 = 5;

pub(crate) type Setpoints = BTreeMap<String, f64>;

#[derive(Debug, Clone, Copy, CerulionState)]
pub(crate) struct JointReading {
    pub(crate) position: f64,
    pub(crate) velocity: f64,
    pub(crate) effort: f64,
}

#[derive(Debug, CerulionState)]
pub(crate) struct JointSample {
    pub(crate) stamp_ns: u64,
    pub(crate) joints: BTreeMap<String, JointReading>,
}

impl JointSample {
    pub(crate) fn from_parts(
        stamp_ns: u64,
        names: Vec<String>,
        positions: &[f64],
        velocities: &[f64],
        efforts: &[f64],
    ) -> Result<Self, &'static str> {
        let len = names.len();
        if len == 0 {
            return Err("empty joint state name array");
        }
        if [positions.len(), velocities.len(), efforts.len()] != [len; 3] {
            return Err("joint state array lengths differ");
        }
        let mut joints = BTreeMap::new();
        for (i, name) in names.into_iter().enumerate() {
            let (position, velocity, effort) = (positions[i], velocities[i], efforts[i]);
            if name.is_empty() {
                return Err("empty joint name");
            }
            if ![position, velocity, effort].into_iter().all(f64::is_finite) {
                return Err("non-finite joint state value");
            }
            if joints
                .insert(
                    name,
                    JointReading {
                        position,
                        velocity,
                        effort,
                    },
                )
                .is_some()
            {
                return Err("duplicate joint name");
            }
        }
        Ok(Self { stamp_ns, joints })
    }

    pub(crate) fn measured_positions(&self) -> Setpoints {
        self.joints
            .iter()
            .map(|(name, reading)| (name.clone(), reading.position))
            .collect()
    }

    pub(crate) fn is_quiet(&self) -> bool {
        self.joints
            .values()
            .all(|reading| reading.velocity.abs() < SETTLED_SPEED_RAD_S)
    }
}

#[derive(Debug, CerulionState)]
struct Ramp {
    start: f64,
    target: f64,
    speed: f64,
}

impl Ramp {
    fn at(&self, elapsed_s: f64) -> (f64, bool) {
        let delta = self.target - self.start;
        let travel = self.speed * elapsed_s;
        if travel >= delta.abs() {
            (self.target, true)
        } else {
            (self.start + travel.copysign(delta), false)
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum MoveRefusal {
    UnknownJoint,
    InvalidArgs,
}

#[derive(Debug, CerulionState)]
pub(crate) struct Trajectory {
    started_ns: u64,
    ramps: BTreeMap<String, Ramp>,
    quiet_samples: u8,
}

impl Trajectory {
    pub(crate) fn plan<'a>(
        sample: &JointSample,
        targets: impl IntoIterator<Item = (&'a str, f64, f64)>,
    ) -> Result<Self, MoveRefusal> {
        let mut ramps = BTreeMap::new();
        for (name, target, speed) in targets {
            let start = sample
                .joints
                .get(name)
                .ok_or(MoveRefusal::UnknownJoint)?
                .position;
            if !speed.is_finite() || speed <= 0.0 || !(target - start).is_finite() {
                return Err(MoveRefusal::InvalidArgs);
            }
            ramps.insert(
                name.to_owned(),
                Ramp {
                    start,
                    target,
                    speed,
                },
            );
        }
        if ramps.is_empty() {
            return Err(MoveRefusal::InvalidArgs);
        }
        Ok(Self {
            started_ns: sample.stamp_ns,
            ramps,
            quiet_samples: 0,
        })
    }

    pub(crate) fn targets(&self) -> impl Iterator<Item = (&str, f64)> {
        self.ramps
            .iter()
            .map(|(name, ramp)| (name.as_str(), ramp.target))
    }

    /// Update the commanded joints and report whether the sample proves completion.
    pub(crate) fn advance(
        &mut self,
        sample: &JointSample,
        setpoints: &mut Setpoints,
    ) -> Result<bool, MoveRefusal> {
        if self
            .ramps
            .keys()
            .any(|name| !sample.joints.contains_key(name))
        {
            return Err(MoveRefusal::UnknownJoint);
        }
        let elapsed_s = sample.stamp_ns.saturating_sub(self.started_ns) as f64 / 1e9;
        let mut at_target = true;
        let mut within_tolerance = true;
        for (name, ramp) in &self.ramps {
            let (position, end) = ramp.at(elapsed_s);
            setpoints.insert(name.clone(), position);
            at_target &= end;
            within_tolerance &=
                (sample.joints[name].position - ramp.target).abs() <= POSITION_TOLERANCE_RAD;
        }
        self.quiet_samples = if at_target
            && sample.is_quiet()
            && setpoints
                .keys()
                .all(|name| sample.joints.contains_key(name))
        {
            self.quiet_samples.saturating_add(1)
        } else {
            0
        };
        Ok(at_target && (within_tolerance || self.quiet_samples >= SETTLED_SAMPLES))
    }
}
