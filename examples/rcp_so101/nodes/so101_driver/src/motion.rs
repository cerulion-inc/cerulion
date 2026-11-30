// SPDX-License-Identifier: AGPL-3.0-only
//! Joint samples and trajectories in simulator time.

use std::collections::BTreeMap;

// The prelude does not export the derive used to capture samples and trajectories.
use cerulion_core::state::CerulionState;
use cerulion_rcp::{IndexMap, JointSample as JointReading, JointTarget};

/// Allow about one degree of position error at the target.
const POSITION_TOLERANCE_RAD: f64 = 0.02;
/// Below this speed, motion is small enough to count as settled.
const SETTLED_SPEED_RAD_S: f64 = 0.02;
/// Require five consecutive quiet samples at the target setpoint (about 50 ms).
const SETTLED_SAMPLES: u8 = 5;

pub(crate) type Setpoints = BTreeMap<String, f64>;

#[derive(Debug, CerulionState)]
pub(crate) struct JointSample {
    pub(crate) stamp_ns: u64,
    // The RCP type owns the reading; capture the named joints in key order.
    #[cerulion(serde)]
    pub(crate) joints: BTreeMap<String, JointReading>,
}

impl JointSample {
    pub(crate) fn from_parts(
        stamp_ns: u64,
        names: Vec<String>,
        [positions, velocities, efforts]: [&[f64]; 3],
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
            let reading = JointReading {
                position,
                velocity,
                effort,
            };
            if joints.insert(name, reading).is_some() {
                return Err("duplicate joint name");
            }
        }
        Ok(Self { stamp_ns, joints })
    }

    pub(crate) fn measured_positions(&self) -> impl Iterator<Item = (String, f64)> + '_ {
        self.joints
            .iter()
            .map(|(name, reading)| (name.clone(), reading.position))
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

#[derive(Debug, CerulionState)]
pub(crate) struct Trajectory {
    started_ns: u64,
    ramps: BTreeMap<String, Ramp>,
    quiet_samples: u8,
}

impl Trajectory {
    pub(crate) fn plan(
        sample: &JointSample,
        targets: IndexMap<String, JointTarget>,
    ) -> Result<Self, &'static str> {
        let mut ramps = BTreeMap::new();
        for (
            name,
            JointTarget {
                position: target,
                speed,
            },
        ) in targets
        {
            let start = sample.joints.get(&name).ok_or("unknown_joint")?.position;
            if !speed.is_finite() || speed <= 0.0 || !(target - start).is_finite() {
                return Err("invalid_args");
            }
            let ramp = Ramp {
                start,
                target,
                speed,
            };
            ramps.insert(name, ramp);
        }
        if ramps.is_empty() {
            return Err("invalid_args");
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
    ) -> Result<bool, &'static str> {
        let mut names = self.ramps.keys();
        if names.any(|name| !sample.joints.contains_key(name)) {
            return Err("unknown_joint");
        }
        let elapsed_s = sample.stamp_ns.saturating_sub(self.started_ns) as f64 / 1e9;
        let mut at_target = true;
        let mut within_tolerance = true;
        for (name, ramp) in &self.ramps {
            let (position, end) = ramp.at(elapsed_s);
            if let Some(setpoint) = setpoints.get_mut(name) {
                *setpoint = position;
            } else {
                setpoints.insert(name.clone(), position);
            }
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
