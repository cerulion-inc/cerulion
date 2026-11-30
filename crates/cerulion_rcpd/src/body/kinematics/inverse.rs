// SPDX-License-Identifier: AGPL-3.0-only
//! Bounded damped least squares for a point and an optional direction.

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

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct TipGoal {
    pub(crate) tip: Option<String>,
    position: Point,
    approach: Option<Point>,
    speed: f64,
}

pub(crate) const MAX_TIP_SPEED: f64 = 0.25;
const POSITION_TOLERANCE: f64 = 0.005;
const ANGLE_TOLERANCE: f64 = 5.;
const ANGLE_WEIGHT: f64 = 0.1;
const RAMP_TRAVEL_RESERVE_S: f64 = 0.001;
type Task = [f64; 6];

impl TipGoal {
    pub(crate) fn valid(&self) -> bool {
        self.speed > 0.
            && self.speed <= MAX_TIP_SPEED
            && self.position.vector().iter().all(|x| x.is_finite())
            && self
                .approach
                .is_none_or(|a| (norm(a.vector()) - 1.).abs() <= 1e-6)
    }
}

// Solve (J J^T + damping^2 I) x = residual. Damping makes this 6x6
// system positive definite even at a singular pose or with fewer than six axes.
fn damped(columns: &[Task], mut rhs: Task) -> Task {
    let mut a: [Task; 6] = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            columns.iter().map(|c| c[i] * c[j]).sum::<f64>() + if i == j { 1e-5 } else { 0. }
        })
    });
    for i in 0..6 {
        let pivot = a[i];
        for j in i + 1..6 {
            let f = a[j][i] / pivot[i];
            for (v, p) in a[j].iter_mut().zip(pivot) {
                *v -= f * p;
            }
            rhs[j] -= f * rhs[i];
        }
    }
    for i in (0..6).rev() {
        rhs[i] = (rhs[i] - (i + 1..6).map(|j| a[i][j] * rhs[j]).sum::<f64>()) / a[i][i];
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
                *c = [0.; 6];
                changed = true;
            }
        }
        if !changed {
            return dq;
        }
    }
}

fn synchronized(
    tip: &Tip,
    chain: &[Segment],
    axes: Vec<Axis<'_>>,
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
    axes.into_iter()
        .map(|a| {
            let position = best[a.index];
            let speed = (span(&a) / duration).min(a.max_speed);
            (a.name.to_owned(), JointTarget { position, speed })
        })
        .collect()
}

impl BodyView {
    pub(crate) fn solve_tip(
        &self,
        group: &str,
        goal: &TipGoal,
        obs: &Observation,
    ) -> Result<(Targets, Value), PlanError> {
        let tip = &self.card.tips[group];
        let chain = &self.geometry.chains[group];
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
        let pos = goal.position.vector();
        let approach = goal.approach.and_then(|a| unit(a.vector()));
        let task = |(p, d): (V, V)| -> Task {
            let d = if approach.is_some() {
                scale(d, ANGLE_WEIGHT)
            } else {
                [0.; 3]
            };
            [p[0], p[1], p[2], d[0], d[1], d[2]]
        };
        let wanted = task((pos, approach.unwrap_or([0.; 3])));
        let errors = |(p, d): (V, V)| {
            (
                norm(add(pos, scale(p, -1.))),
                approach.map(|v| norm(cross(d, v)).atan2(dot(d, v)).to_degrees()),
            )
        };
        let mut best = start.clone();
        let mut best_score = f64::INFINITY;
        let mut accepted = false;
        for seed in 0..7 {
            let mut q = start.clone();
            for (j, axis) in axes.iter().enumerate() {
                let i = axis.index;
                q[i] = axis.seed(start[i], seed, j);
            }
            for _ in 0..96 {
                let pose = forward(tip, chain, &q);
                let (distance, angle) = errors(pose);
                let degrees = angle.unwrap_or(0.);
                let fits = distance <= POSITION_TOLERANCE && degrees <= ANGLE_TOLERANCE;
                let cost = distance.hypot(degrees * (POSITION_TOLERANCE / ANGLE_TOLERANCE));
                if (fits && !accepted) || (fits == accepted && cost < best_score) {
                    accepted = fits;
                    best_score = cost;
                    best.clone_from(&q);
                }
                if cost < 0.00002 {
                    break;
                }
                let value = task(pose);
                let residual = std::array::from_fn(|k| wanted[k] - value[k]);
                let jac: Vec<Task> = axes
                    .iter()
                    .map(|axis| {
                        const EPS: f64 = 1e-6;
                        let old = q[axis.index];
                        q[axis.index] = old + EPS;
                        let shifted = task(forward(tip, chain, &q));
                        q[axis.index] = old;
                        std::array::from_fn(|k| (shifted[k] - value[k]) / EPS)
                    })
                    .collect();
                let delta = joint_step(&axes, &q, jac, residual);
                let largest = delta.iter().map(|v| v.abs()).fold(0., f64::max);
                if largest < 1e-9 || !largest.is_finite() {
                    break;
                }
                let step = (0.20 / largest).min(1.);
                for (axis, d) in axes.iter().zip(delta) {
                    q[axis.index] = (q[axis.index] + d * step).clamp(axis.lo, axis.hi);
                }
            }
            if accepted {
                break;
            }
        }
        let (p, d) = forward(tip, chain, &best);
        let (distance, angle) = errors((p, d));
        if !distance.is_finite() {
            return Err(PlanError::Refuse(
                "out_of_limits",
                "Use a position whose distance can be represented in metres.",
            ));
        }
        let report = json!({"group":group,"target":{"position":xyz(pos),"approach":approach.map(xyz)},
            "planned":{"position":xyz(p),"approach":xyz(d)},"position_error_m":distance,"approach_error_deg":angle});
        if !accepted {
            return Err(PlanError::Unreachable(report));
        }
        let targets = synchronized(tip, chain, axes, &start, &best, goal.speed);
        Ok((targets, report))
    }
}
