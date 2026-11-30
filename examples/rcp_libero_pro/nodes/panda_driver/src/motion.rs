// SPDX-License-Identifier: AGPL-3.0-only
//! Joint samples and trajectories in simulator time.

// The prelude does not export the derive used to capture samples and trajectories.
use cerulion_core::state::CerulionState;
use cerulion_rcp::{IndexMap, JointSample as JointReading, JointTarget};

#[derive(Clone, Copy, PartialEq, Eq)]
enum JointKind {
    Revolute,
    Prismatic,
}

// Tight per-joint tolerance for Panda's 0.855 m reach so accumulated joint
// errors leave headroom within RCP 2's 5 mm straight-tip waypoint check while
// staying above the simulator controller's steady-state error floor.
const POSITION_TOLERANCE_RAD: f64 = 0.002;
const SETTLED_SPEED_RAD_S: f64 = 0.02;
const POSITION_TOLERANCE_M: f64 = 0.001;
const SETTLED_SPEED_M_S: f64 = 0.002;
// Five consecutive quiet samples span 200 ms at 20 Hz. The time floor
// prevents a burst of closely spaced samples from standing in for settling.
const SETTLED_SAMPLES: u8 = 5;
const SETTLED_WINDOW_NS: u64 = 40_000_000;
const FINGER_COUPLE_TOL_M: f64 = 1e-6;
const FINGER_SPEED_TOL_M_S: f64 = 1e-6;
// Closing against an object holds actuator force toward the closed stop.
const CONTACT_EFFORT_N: f64 = 0.5;

impl JointKind {
    fn position_tolerance(self) -> f64 {
        match self {
            Self::Revolute => POSITION_TOLERANCE_RAD,
            Self::Prismatic => POSITION_TOLERANCE_M,
        }
    }

    fn settled_speed(self) -> f64 {
        match self {
            Self::Revolute => SETTLED_SPEED_RAD_S,
            Self::Prismatic => SETTLED_SPEED_M_S,
        }
    }
}

const JOINTS: [(&str, JointKind); 9] = [
    ("panda_joint1", JointKind::Revolute),
    ("panda_joint2", JointKind::Revolute),
    ("panda_joint3", JointKind::Revolute),
    ("panda_joint4", JointKind::Revolute),
    ("panda_joint5", JointKind::Revolute),
    ("panda_joint6", JointKind::Revolute),
    ("panda_joint7", JointKind::Revolute),
    // Each finger travels 0.04 m; the arm's radian tolerance does not apply.
    ("panda_finger_joint1", JointKind::Prismatic),
    ("panda_finger_joint2", JointKind::Prismatic),
];

pub(crate) const JOINT_NAMES: [&str; JOINTS.len()] = {
    let mut names = [""; JOINTS.len()];
    let mut i = 0;
    while i < names.len() {
        names[i] = JOINTS[i].0;
        i += 1;
    }
    names
};
pub(crate) const JOINT_COUNT: usize = JOINT_NAMES.len();
pub(crate) type Setpoints = [f64; JOINT_COUNT];

pub(crate) fn joint_index(name: &str) -> Option<usize> {
    JOINT_NAMES.iter().position(|&joint| joint == name)
}

#[derive(Debug, CerulionState)]
pub(crate) struct JointSample {
    pub(crate) stamp_ns: u64,
    // The RCP type owns the reading; capture all nine joints in Panda order.
    #[cerulion(serde)]
    pub(crate) joints: [JointReading; JOINT_COUNT],
}

impl JointSample {
    pub(crate) fn measured_positions(&self) -> Setpoints {
        self.joints.map(|reading| reading.position)
    }

    pub(crate) fn is_quiet(&self) -> bool {
        self.joints
            .iter()
            .zip(JOINTS)
            .all(|(reading, (_, kind))| reading.velocity.abs() < kind.settled_speed())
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
    ramps: [Option<Ramp>; JOINT_COUNT],
    quiet_since_ns: Option<u64>,
    quiet_samples: u8,
}

impl Trajectory {
    pub(crate) fn plan(
        sample: &JointSample,
        targets: IndexMap<String, JointTarget>,
    ) -> Result<Self, &'static str> {
        if targets.is_empty() {
            return Err("invalid_args");
        }
        let mut ramps = [const { None }; JOINT_COUNT];
        for (
            name,
            JointTarget {
                position: target,
                speed,
            },
        ) in targets
        {
            let index = joint_index(&name).ok_or("unknown_joint")?;
            let start = sample.joints[index].position;
            if !speed.is_finite() || speed <= 0.0 || !(target - start).is_finite() {
                return Err("invalid_args");
            }
            ramps[index] = Some(Ramp {
                start,
                target,
                speed,
            });
        }
        // The Panda fingers are physically coupled to one gripper actuator.
        match (&ramps[7], &ramps[8]) {
            (None, None) => {}
            (Some(left), Some(right))
                if (left.target - right.target).abs() <= FINGER_COUPLE_TOL_M
                    && (left.speed - right.speed).abs() <= FINGER_SPEED_TOL_M_S => {}
            _ => return Err("invalid_args"),
        }
        Ok(Self {
            started_ns: sample.stamp_ns,
            ramps,
            quiet_since_ns: None,
            quiet_samples: 0,
        })
    }

    pub(crate) fn targets(&self) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.ramps
            .iter()
            .enumerate()
            .filter_map(|(index, ramp)| Some((index, ramp.as_ref()?.target)))
    }

    /// Contact completion applies only to a full-close grasp command (both
    /// fingers closing to the closed stop), never to arm moves, opening moves,
    /// or partial closing targets.
    fn allows_contact_completion(&self) -> bool {
        let arm_idle = self.ramps[..7].iter().all(Option::is_none);
        let closing_to_stop = |ramp: &Option<Ramp>| {
            ramp.as_ref()
                .is_some_and(|r| r.target <= POSITION_TOLERANCE_M && r.target < r.start)
        };
        arm_idle && closing_to_stop(&self.ramps[7]) && closing_to_stop(&self.ramps[8])
    }

    fn fingers_in_contact(&self, sample: &JointSample) -> bool {
        [7, 8].into_iter().all(|index| {
            let Some(ramp) = &self.ramps[index] else {
                return false;
            };
            (sample.joints[index].position - ramp.target).abs() <= POSITION_TOLERANCE_M
                || sample.joints[index].effort <= -CONTACT_EFFORT_N
        })
    }

    /// Update all commanded joints; retain the other joints' existing setpoints.
    pub(crate) fn advance(&mut self, sample: &JointSample, setpoints: &mut Setpoints) -> bool {
        let elapsed_s = (sample.stamp_ns - self.started_ns) as f64 / crate::NS_PER_SECOND as f64;
        let mut at_target = true;
        let mut within_tolerance = true;
        for (index, ramp) in self.ramps.iter().enumerate() {
            if let Some(ramp) = ramp {
                let (position, end) = ramp.at(elapsed_s);
                setpoints[index] = position;
                at_target &= end;
                within_tolerance &= (sample.joints[index].position - ramp.target).abs()
                    <= JOINTS[index].1.position_tolerance();
            }
        }
        let contact_ready = self.allows_contact_completion() && self.fingers_in_contact(sample);
        if at_target && sample.is_quiet() && contact_ready {
            self.quiet_since_ns.get_or_insert(sample.stamp_ns);
            self.quiet_samples = self.quiet_samples.saturating_add(1);
        } else {
            self.quiet_since_ns = None;
            self.quiet_samples = 0;
        }
        let settled = contact_ready
            && self.quiet_samples >= SETTLED_SAMPLES
            && self
                .quiet_since_ns
                .is_some_and(|since| sample.stamp_ns - since >= SETTLED_WINDOW_NS);
        // Contact can stop closing fingers short of their target. Report the
        // measured result and keep commanding the target to maintain the grip.
        at_target && (within_tolerance || settled)
    }
}
