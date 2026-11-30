// SPDX-License-Identifier: AGPL-3.0-only
//! Bounded damped least squares with position, approach and roll objectives.

mod path;
pub(crate) use path::TipSegment;
mod reach;

use super::*;
use cerulion_rcp::{IndexMap, JointTarget};
use serde::Deserialize;

#[derive(Deserialize, Clone, Copy)]
#[serde(deny_unknown_fields)]
struct Point {
    x: f64,
    y: f64,
    z: f64,
}
impl Point {
    fn vector(self) -> V {
        [self.x, self.y, self.z]
    }
}

#[derive(Clone, Copy, Deserialize)]
#[serde(try_from = "Point")]
struct Approach(V);

impl TryFrom<Point> for Approach {
    type Error = &'static str;

    fn try_from(point: Point) -> Result<Self, Self::Error> {
        unit(point.vector())
            .map(Self)
            .ok_or("approach must be finite and nonzero")
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct TipGoal {
    pub(crate) tip: Option<String>,
    position: Point,
    approach: Option<Approach>,
    speed: f64,
}

pub(crate) const MAX_TIP_SPEED: f64 = 0.25;
const POSITION_TOLERANCE: f64 = 0.005;
const ANGLE_TOLERANCE: f64 = 5.;
const MAX_ROLL_CHANGE_DEG: f64 = 10.;
const ANGLE_WEIGHT: f64 = 0.1;
const RELAXED_WEIGHT: f64 = ANGLE_WEIGHT / 4.;
const SEARCH_EPSILON: f64 = 0.00002;
const JOINT_STEP_EPSILON: f64 = 1e-9;
const ANGLE_SCORE_SCALE: f64 = POSITION_TOLERANCE / ANGLE_TOLERANCE;
const HOLD_RESOLUTION_DEG: f64 = SEARCH_EPSILON / ANGLE_SCORE_SCALE;
const RAMP_TRAVEL_RESERVE_S: f64 = 0.001;
const TASK_ROWS: usize = 9;
type Task = [f64; TASK_ROWS];

impl TipGoal {
    pub(crate) fn valid(&self) -> bool {
        self.speed > 0.
            && self.speed <= MAX_TIP_SPEED
            && self.position.vector().iter().all(|x| x.is_finite())
    }
}

// Solve (J J^T + damping^2 I) x = residual. Damping keeps the system
// positive definite even when the arm cannot move along every task axis.
fn damped(columns: &[Task], mut rhs: Task) -> Task {
    let mut a: [Task; TASK_ROWS] = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            columns.iter().map(|c| c[i] * c[j]).sum::<f64>() + if i == j { 1e-5 } else { 0. }
        })
    });
    for i in 0..TASK_ROWS {
        let pivot = a[i];
        for j in i + 1..TASK_ROWS {
            let f = a[j][i] / pivot[i];
            for (v, p) in a[j].iter_mut().zip(pivot) {
                *v -= f * p;
            }
            rhs[j] -= f * rhs[i];
        }
    }
    for i in (0..TASK_ROWS).rev() {
        rhs[i] = (rhs[i] - (i + 1..TASK_ROWS).map(|j| a[i][j] * rhs[j]).sum::<f64>()) / a[i][i];
    }
    rhs
}

type Targets = IndexMap<String, JointTarget>;
pub(crate) enum PlanError {
    Refuse(&'static str, &'static str),
    Unreachable(Value),
}
struct Axis<'a> {
    index: usize,
    name: &'a str,
    lo: f64,
    hi: f64,
    max_speed: f64,
}

impl Axis<'_> {
    fn seed(&self, start: f64, seed: usize, j: usize) -> f64 {
        if seed == 0 {
            start
        } else {
            let (lo, hi) = if self.lo.is_finite() {
                (self.lo, self.hi)
            } else {
                (start - std::f64::consts::PI, start + std::f64::consts::PI)
            };
            let f = if seed == 1 {
                0.5
            } else {
                ((seed * (j + 2) * 3) % 11) as f64 / 10.
            };
            lo * (1. - f) + hi * f
        }
        .clamp(self.lo, self.hi)
    }
}

fn joint_step(axes: &[Axis<'_>], q: &[f64], mut jac: Vec<Task>, residual: Task) -> Vec<f64> {
    // Re-solve without a column that would drive a pinned joint farther out.
    loop {
        let x = damped(&jac, residual);
        let dq: Vec<_> = jac
            .iter()
            .map(|c| c.iter().zip(x).map(|(a, b)| a * b).sum::<f64>())
            .collect();
        let mut changed = false;
        for ((c, axis), step) in jac.iter_mut().zip(axes).zip(&dq) {
            if (q[axis.index] <= axis.lo && *step < 0.) || (q[axis.index] >= axis.hi && *step > 0.)
            {
                *c = [0.; TASK_ROWS];
                changed = true;
            }
        }
        if !changed {
            return dq;
        }
    }
}

fn position_error(target: V, planned: V) -> f64 {
    norm(add(target, scale(planned, -1.)))
}

#[derive(PartialEq, PartialOrd)]
enum Rank {
    Fits {
        tracking_error: f64,
        rotation: f64,
        joint_change: f64,
        distance: f64,
    },
    Misses {
        exceeds_roll: bool,
        misses_approach: bool,
        closest: f64,
    },
}

impl Rank {
    fn fits(&self) -> bool {
        matches!(self, Self::Fits { .. })
    }

    fn angular_misses(&self) -> [bool; 2] {
        match *self {
            Self::Fits { .. } => [false; 2],
            Self::Misses {
                exceeds_roll,
                misses_approach,
                ..
            } => [exceeds_roll, misses_approach],
        }
    }
}

struct Solution {
    joints: Vec<f64>,
    rank: Rank,
}

struct Search<'a> {
    tip: Pose,
    chain: &'a [Segment],
    axes: &'a [Axis<'a>],
    start: &'a [f64],
    observed: Orientation,
    target: Pose,
    follow_line: bool,
}

impl Search<'_> {
    fn refine_crossings(
        &self,
        from: &[f64],
        to: &[f64],
        before: [bool; 2],
        after: [bool; 2],
        best: &mut Solution,
    ) {
        for bound in 0..2 {
            let side = before[bound];
            if side == after[bound] {
                continue;
            }
            let mut q = from.to_vec();
            let (mut lo, mut hi) = (0., 1.);
            for _ in 0..12 {
                let mid = (lo + hi) * 0.5;
                for ((q, &start), &end) in q.iter_mut().zip(from).zip(to) {
                    *q = start + mid * (end - start);
                }
                let rank = self.rank(forward(self.tip, self.chain, &q), &q);
                if rank.angular_misses()[bound] == side {
                    lo = mid;
                } else {
                    hi = mid;
                }
                if rank < best.rank {
                    best.rank = rank;
                    best.joints.clone_from(&q);
                }
            }
        }
    }

    fn rank(&self, pose: Pose, q: &[f64]) -> Rank {
        let distance = position_error(self.target.position, pose.position);
        let aim = angle_deg(self.target.orientation.approach, pose.orientation.approach);
        // Measure twist from the observation directly to the candidate. Going
        // via the requested approach can add a twist when the candidate misses it.
        let roll = self.observed.roll_change_deg(pose.orientation);
        if distance <= POSITION_TOLERANCE && aim <= ANGLE_TOLERANCE && roll <= MAX_ROLL_CHANGE_DEG {
            let rotation = aim.hypot(roll);
            Rank::Fits {
                tracking_error: if self.follow_line && distance > SEARCH_EPSILON {
                    distance
                } else {
                    0.
                },
                rotation: if rotation <= HOLD_RESOLUTION_DEG {
                    0.
                } else {
                    rotation
                },
                joint_change: self.axes.iter().fold(0_f64, |span, a| {
                    span.hypot(q[a.index] - self.start[a.index])
                }),
                distance,
            }
        } else {
            Rank::Misses {
                exceeds_roll: roll > MAX_ROLL_CHANGE_DEG,
                misses_approach: aim > ANGLE_TOLERANCE,
                closest: if aim > ANGLE_TOLERANCE {
                    distance.hypot(aim * ANGLE_SCORE_SCALE)
                } else {
                    distance
                },
            }
        }
    }

    fn iterate(
        &self,
        mut q: Vec<f64>,
        [approach_weight, roll_weight]: [f64; 2],
        best: &mut Solution,
    ) {
        let turning = self.target.orientation.approach != self.observed.approach;
        let task = |pose: Pose| -> Task {
            let [x, y, z] = pose.position;
            let [ax, ay, az] = scale(pose.orientation.approach, approach_weight);
            let across = if turning {
                let aligned = self.observed.toward(pose.orientation.approach);
                add(pose.orientation.across, scale(aligned.across, -1.))
            } else {
                // Keeping the full observed orientation also guides the fit
                // along joint limits, where aim and twist alone can drift.
                pose.orientation.across
            };
            let [rx, ry, rz] = scale(across, roll_weight);
            [x, y, z, ax, ay, az, rx, ry, rz]
        };
        let wanted = task(self.target);
        let mut previous_joints = q.clone();
        let mut previous_misses = None;
        for _ in 0..96 {
            let pose = forward(self.tip, self.chain, &q);
            let rank = self.rank(pose, &q);
            let misses = rank.angular_misses();
            let optimal = matches!(
                rank,
                Rank::Fits {
                    tracking_error: 0.,
                    rotation: 0.,
                    joint_change: 0.,
                    ..
                }
            );
            if rank < best.rank {
                best.rank = rank;
                best.joints.clone_from(&q);
            }
            // An iteration can jump from a positional miss to an angular
            // miss. Rank samples near any crossed angular limit before giving up.
            if !best.rank.fits() {
                if let Some(before) = previous_misses {
                    self.refine_crossings(&previous_joints, &q, before, misses, best);
                }
                previous_joints.clone_from(&q);
                previous_misses = Some(misses);
            }
            let value = task(pose);
            let residual = std::array::from_fn(|k| wanted[k] - value[k]);
            if optimal || residual.iter().map(|r| r * r).sum::<f64>() < SEARCH_EPSILON.powi(2) {
                break;
            }
            let jac: Vec<Task> = self
                .axes
                .iter()
                .map(|axis| {
                    const EPS: f64 = 1e-6;
                    let old = q[axis.index];
                    q[axis.index] = old + EPS;
                    let shifted = task(forward(self.tip, self.chain, &q));
                    q[axis.index] = old;
                    std::array::from_fn(|k| (shifted[k] - value[k]) / EPS)
                })
                .collect();
            let delta = joint_step(self.axes, &q, jac, residual);
            let largest = delta.iter().map(|v| v.abs()).fold(0., f64::max);
            if largest < JOINT_STEP_EPSILON || !largest.is_finite() {
                break;
            }
            let step = (0.20 / largest).min(1.);
            for (axis, d) in self.axes.iter().zip(delta) {
                let d = d * step;
                if d.abs() >= JOINT_STEP_EPSILON {
                    q[axis.index] = (q[axis.index] + d).clamp(axis.lo, axis.hi);
                }
            }
        }
    }

    fn search_seed(&self, seed: usize) -> Solution {
        let mut q = self.start.to_vec();
        for (j, axis) in self.axes.iter().enumerate() {
            let i = axis.index;
            q[i] = axis.seed(self.start[i], seed, j);
        }
        let mut best = Solution {
            rank: self.rank(forward(self.tip, self.chain, &q), &q),
            joints: q.clone(),
        };
        // Vary the search weights to explore the angular tolerance. Only
        // rank admits a pose, with the same bounds for every weight and seed.
        let w = ANGLE_WEIGHT;
        let r = RELAXED_WEIGHT;
        for weights in [[w, w], [w, r], [r, r], [0., 0.]] {
            self.iterate(q.clone(), weights, &mut best);
            if matches!(
                best.rank,
                Rank::Fits {
                    tracking_error: 0.,
                    ..
                }
            ) {
                break;
            }
        }
        best
    }

    fn solve(&self) -> Solution {
        let mut best = self.search_seed(0);
        // A distant branch must never displace an admissible local plan.
        if !best.rank.fits() {
            for seed in 1..7 {
                let candidate = self.search_seed(seed);
                if candidate.rank < best.rank {
                    best = candidate;
                }
            }
        }
        best
    }
}

fn synchronized(
    tip: &Tip,
    chain: &[Segment],
    axes: &[Axis<'_>],
    start: &[f64],
    best: &[f64],
    speed: f64,
) -> Targets {
    // The driver can start from a newer measurement. Every target,
    // including a nominally still axis, uses some of the same speed budget.
    let span = |axis: &Axis<'_>| {
        (best[axis.index] - start[axis.index])
            .abs()
            .max(axis.max_speed * RAMP_TRAVEL_RESERVE_S)
    };
    let mut commanded = axes.iter().peekable();
    let (mut reach, mut travel) = (norm(tip.point), 0.);
    for (i, segment) in chain.iter().enumerate() {
        if let Some(axis) = commanded.next_if(|axis| axis.index == i) {
            let scale = if segment.slide { 1. } else { reach };
            travel += scale * span(axis);
        }
        if segment.slide {
            reach += best[i].abs().max(start[i].abs());
        }
        reach += norm(segment.origin);
    }
    let duration = axes
        .iter()
        .fold(travel / speed, |t, a| t.max(span(a) / a.max_speed));
    axes.iter()
        .map(|a| {
            let position = best[a.index];
            let speed = (span(a) / duration).min(a.max_speed);
            (a.name.to_owned(), JointTarget { position, speed })
        })
        .collect()
}

struct TipChain<'a> {
    tip: &'a Tip,
    chain: &'a [Segment],
    axes: Vec<Axis<'a>>,
    start: Vec<f64>,
}

impl BodyView {
    fn tip_chain<'a>(&'a self, group: &str, obs: &Observation) -> Result<TipChain<'a>, PlanError> {
        let tip = &self.card.tips[group];
        let chain = &self.geometry.chains[&tip.link];
        let start = coordinates(chain, obs).map_err(|e| PlanError::Refuse("source_stale", e))?;
        let mut axes = Vec::new();
        for (index, s) in chain.iter().enumerate() {
            let Some(name) = s
                .joint
                .as_deref()
                .filter(|n| self.card.groups[group].iter().any(|m| m == n))
            else {
                continue;
            };
            let joint = self
                .joints
                .iter()
                .find(|j| j.name == name)
                .expect("validated chain");
            let limits = joint.actuation().ok_or(PlanError::Refuse(
                "limits_missing",
                "Complete the group's URDF limits before moving the tip.",
            ))?;
            let (lo, hi) = limits
                .position
                .unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
            axes.push(Axis {
                index,
                name,
                lo,
                hi,
                max_speed: limits.speed,
            });
        }
        Ok(TipChain {
            tip,
            chain,
            axes,
            start,
        })
    }

    pub(crate) fn solve_tip(
        &self,
        group: &str,
        goal: &TipGoal,
        obs: &Observation,
    ) -> Result<(Targets, Value), PlanError> {
        let TipChain {
            tip,
            chain,
            axes,
            start,
        } = self.tip_chain(group, obs)?;
        let pos = goal.position.vector();
        let approach = goal.approach.map(|a| a.0);
        let local_tip = Pose::at_tip(tip);
        let observed = forward(local_tip, chain, &start).orientation;
        let best = Search {
            tip: local_tip,
            chain,
            axes: &axes,
            start: &start,
            observed,
            follow_line: false,
            target: Pose {
                position: pos,
                orientation: approach.map_or(observed, |a| observed.toward(a)),
            },
        }
        .solve();
        let planned = forward(local_tip, chain, &best.joints);
        let report = pose_report(group, pos, approach, observed, planned)?;
        if !best.rank.fits() {
            return Err(PlanError::Unreachable(report));
        }
        let targets = synchronized(tip, chain, &axes, &start, &best.joints, goal.speed);
        Ok((targets, report))
    }
}

fn pose_report(
    group: &str,
    pos: V,
    approach: Option<V>,
    observed: Orientation,
    planned: Pose,
) -> Result<Value, PlanError> {
    let p = planned.position;
    let d = planned.orientation.approach;
    let distance = position_error(pos, p);
    let angle = approach.map(|v| angle_deg(d, v));
    if !distance.is_finite() {
        return Err(PlanError::Refuse(
            "out_of_limits",
            "Use a position whose distance can be represented in metres.",
        ));
    }
    Ok(
        json!({"group":group,"target":{"position":xyz(pos),"approach":approach.map(xyz)},
            "planned":{"position":xyz(p),"approach":xyz(d)},"position_error_m":distance,"approach_error_deg":angle,
            "approach_change_deg":angle_deg(observed.approach,d),
            "roll_change_deg":observed.roll_change_deg(planned.orientation)}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn approach_normalization_preserves_direction_at_finite_extremes() {
        // docs/rcp.md:882-884. Any finite nonzero vector sets the direction.
        let direction = |[x, y, z]: V| Approach::try_from(Point { x, y, z }).ok().map(|a| a.0);
        let c = std::f64::consts::FRAC_1_SQRT_2;
        for (v, want) in [
            ([3., -4., 0.], [0.6, -0.8, 0.]),
            ([f64::MAX, 0., -f64::MAX], [c, 0., -c]),
            ([0., f64::from_bits(1), 0.], Y),
        ] {
            let got = direction(v).unwrap();
            for (coordinate, expected) in got.into_iter().zip(want) {
                assert!((coordinate - expected).abs() < 1e-15);
            }
        }
        for v in [[0.; 3], [1., f64::NAN, 0.], [f64::NEG_INFINITY, 0., 1.]] {
            assert!(direction(v).is_none());
        }
    }

    #[test]
    fn near_a_reversal_admission_uses_the_twist_from_the_observed_hand() {
        // docs/rcp.md:888-890,912-915. The half turn from +z to -z
        // keeps x fixed. Pitching that target by 2 degrees keeps its twist
        // from the target zero, yet its twist from the observed hand is 180.
        let observed = Orientation {
            approach: Z,
            across: X,
        };
        let target = Pose {
            position: [0.; 3],
            orientation: observed.toward(scale(Z, -1.)),
        };
        let search = Search {
            tip: target,
            chain: &[],
            axes: &[],
            start: &[],
            observed,
            follow_line: false,
            target,
        };
        let at = |orientation| {
            search
                .rank(
                    Pose {
                        orientation,
                        ..target
                    },
                    &[],
                )
                .fits()
        };
        let pitched = target.orientation.map(|v| rotate(v, Y, 2_f64.to_radians()));
        assert!(!at(pitched));
        for (angle, fits) in [
            (9.99_f64, true),
            (10.01, false),
            (-9.99, true),
            (-10.01, false),
        ] {
            assert_eq!(
                at(target.orientation.map(|v| rotate(v, Z, angle.to_radians()))),
                fits
            );
        }
    }

    #[test]
    fn ranking_and_reporting_measure_the_same_roll_near_a_reversal() {
        // docs/rcp.md, Cartesian tip motion: compare direct observed-to-plan
        // twist. Turning +Z about +Y by 179 degrees also carries +X along
        // the same right-handed rotation, with no twist.
        let observed = Orientation {
            approach: Z,
            across: X,
        };
        let (sine, cosine) = 1_f64.to_radians().sin_cos();
        let direct = Orientation {
            approach: [sine, 0., -cosine],
            across: [-cosine, 0., -sine],
        };
        let through_request = Orientation {
            approach: [0., sine, -cosine],
            across: X,
        };
        let placement = |orientation| Pose {
            position: [0.; 3],
            orientation,
        };
        let search = Search {
            tip: placement(observed),
            chain: &[],
            axes: &[],
            start: &[],
            observed,
            target: placement(through_request),
            follow_line: false,
        };
        for _ in 0..2 {
            let kept = search.rank(placement(direct), &[]);
            let flipped = search.rank(
                placement(Orientation {
                    across: scale(direct.across, -1.),
                    ..direct
                }),
                &[],
            );
            assert!(kept.fits());
            assert!(!flipped.fits());
            assert!(observed.roll_change_deg(direct) < 1e-9);
        }
    }

    #[test]
    fn a_newer_driver_sample_does_not_stall_a_small_tip_correction() {
        // docs/rcp.md:807-812, 877-878. Two unit levers give the shoulder twice
        // the tip speed contribution of the wrist. The driver sees 3 milliradians
        // more shoulder travel than the planner saw.
        let segment = |name: &str, origin| Segment {
            joint: Some(name.into()),
            slide: false,
            axis: Z,
            origin,
            rotation: [X, Y, Z],
        };
        let chain = [segment("wrist", X), segment("shoulder", [0.; 3])];
        let tip = Tip {
            link: "tip".into(),
            point: X,
            approach: Z,
        };
        let axes = || -> Vec<_> {
            ["wrist", "shoulder"]
                .into_iter()
                .enumerate()
                .map(|(index, name)| Axis {
                    index,
                    name,
                    lo: -1.,
                    hi: 1.,
                    max_speed: 10.,
                })
                .collect()
        };
        let start = [0., 0.];
        let target = [0.16, 0.0003];
        let targets = synchronized(&tip, &chain, &axes(), &start, &target, 0.05);
        let wrist = targets["wrist"];
        let shoulder = targets["shoulder"];
        assert_eq!([wrist.position, shoulder.position], target);
        assert!(wrist.speed > 0. && wrist.speed <= 10.);
        assert!(shoulder.speed > 0. && shoulder.speed <= 10.);
        assert!(wrist.speed + 2. * shoulder.speed <= 0.05 + 1e-12);
        let deadline = (0.16 / wrist.speed).max(0.0003 / shoulder.speed) + 3.;
        let actual_shoulder_travel = 0.0033 / shoulder.speed;
        assert!(actual_shoulder_travel < deadline);

        let stationary = synchronized(&tip, &chain, &axes(), &start, &start, 0.05);
        assert!(stationary
            .values()
            .all(|q| q.position == 0. && q.speed > 0.));
        assert!(stationary["wrist"].speed + 2. * stationary["shoulder"].speed <= 0.05 + 1e-12);
    }
}
