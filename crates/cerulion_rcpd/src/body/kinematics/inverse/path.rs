// SPDX-License-Identifier: AGPL-3.0-only
//! Straight tip paths in the URDF root frame.

use super::*;
use std::time::Duration;

const SPACING_M: f64 = 0.004;
const SWING_DEG: f64 = 2.;
const MAX_SEGMENTS: usize = 4096;

#[derive(Clone, Copy)]
struct Line {
    start: Pose,
    delta: V,
    axis: V,
    angle: f64,
    count: usize,
}

impl Line {
    fn new(start: Pose, goal: &TipGoal) -> Result<Self, PlanError> {
        let delta = add(goal.position.vector(), scale(start.position, -1.));
        let a = start.orientation.approach;
        let b = goal.approach.map_or(a, |a| a.0);
        let cross = cross(a, b);
        let sine = norm(cross);
        let angle = sine.atan2(dot(a, b));
        let count = (norm(delta) / SPACING_M)
            .max(angle.to_degrees() / SWING_DEG)
            .ceil()
            .max(1.);
        if count > MAX_SEGMENTS as f64 || !norm(delta).is_finite() {
            return Err(PlanError::Refuse(
                "out_of_limits",
                "Choose a closer waypoint. A straight move can contain at most 4096 segments.",
            ));
        }
        Ok(Self {
            start,
            delta,
            axis: if sine > 1e-12 {
                scale(cross, 1. / sine)
            } else {
                start.orientation.across
            },
            angle,
            count: count as usize,
        })
    }

    fn at(&self, fraction: f64) -> Pose {
        Pose {
            position: add(self.start.position, scale(self.delta, fraction)),
            orientation: self
                .start
                .orientation
                .map(|v| rotate(v, self.axis, self.angle * fraction)),
        }
    }
}

fn command_span(from: f64, target: &JointTarget) -> f64 {
    (target.position - from)
        .abs()
        .max(target.speed * RAMP_TRAVEL_RESERVE_S)
}

/// Budget every commanded axis. A newer driver sample can make their ramps
/// finish at different times, so opposing velocities need not cancel.
fn command_travel(tip: &Tip, chain: &[Segment], start: &[f64], limits: &Targets) -> f64 {
    let (mut reach, mut travel) = (norm(tip.point), 0.);
    for (segment, &from) in chain.iter().zip(start) {
        let target = segment.joint.as_ref().and_then(|name| limits.get(name));
        if let Some(target) = target {
            let lever = if segment.slide { 1. } else { reach };
            travel += lever * command_span(from, target);
        }
        if segment.slide {
            reach += from.abs().max(target.map_or(from, |t| t.position).abs());
        }
        reach += norm(segment.origin);
    }
    travel
}

/// Positions are fixed by preflight. Re-time the ramps from the newest
/// measured start, since a completed driver target is not a joint reading.
pub(crate) struct TipSegment {
    limits: Targets,
    seconds: f64,
    line: Line,
    index: usize,
    speed: f64,
}

impl TipSegment {
    fn timed(
        &self,
        seconds: f64,
        mut position: impl FnMut(&str) -> Option<f64>,
    ) -> Result<Targets, (&'static str, &'static str)> {
        let mut targets = self.limits.clone();
        let mut duration = self.seconds.max(seconds);
        for (name, target) in &mut targets {
            let start = position(name).ok_or((
                "source_stale",
                "Wait for a full joint observation before continuing.",
            ))?;
            let span = command_span(start, target);
            duration = duration.max(span / target.speed);
            target.speed = span;
        }
        if Duration::try_from_secs_f64(duration + 3.).is_err() {
            return Err((
                "out_of_limits",
                "The requested segment travel time cannot be represented.",
            ));
        }
        for (name, t) in &mut targets {
            let max = self.limits[name].speed;
            t.speed = (t.speed / duration).min(max);
        }
        Ok(targets)
    }

    pub(crate) fn targets_from(
        &self,
        observation: &Observation,
    ) -> Result<Targets, (&'static str, &'static str)> {
        self.timed(0., |n| observation.joints.get(n).map(|j| j.position))
    }

    pub(crate) fn check_arrival(
        &self,
        body: &BodyView,
        group: &str,
        obs: &Observation,
    ) -> Result<(), (&'static str, &'static str)> {
        let tip = &body.card.tips[group];
        let chain = &body.geometry.chains[&tip.link];
        let q = coordinates(chain, obs).map_err(|m| ("source_stale", m))?;
        let measured = forward(Pose::at_tip(tip), chain, &q);
        if self
            .line
            .contains(measured, self.index as f64 / self.line.count as f64)
        {
            Ok(())
        } else {
            Err(("path_deviation", "The measured hand did not reach the planned waypoint. Read state before moving again."))
        }
    }

    pub(crate) fn dispatch_targets(
        &self,
        body: &BodyView,
        group: &str,
        obs: &Observation,
    ) -> Result<Targets, (&'static str, &'static str)> {
        let tip = &body.card.tips[group];
        let chain = &body.geometry.chains[&tip.link];
        let q = coordinates(chain, obs).map_err(|m| ("source_stale", m))?;
        let local = Pose::at_tip(tip);
        let at = forward(local, chain, &q);
        // A different configuration can have the same tip pose. Check its
        // actual joint ramp too, including any measured joints outside the group.
        let end: Vec<_> = chain
            .iter()
            .zip(&q)
            .map(|(s, &v)| {
                s.joint
                    .as_ref()
                    .and_then(|name| self.limits.get(name))
                    .map_or(v, |t| t.position)
            })
            .collect();
        let target = forward(local, chain, &end);
        let fraction = |offset: usize| (self.index - offset) as f64 / self.line.count as f64;
        if !self.line.contains(at, fraction(1))
            || !self.line.contains(target, fraction(0))
            || !self.line.follows_ramp(self.index, local, chain, &q, &end)
        {
            return Err((
                "path_deviation",
                "The measured hand is off the planned path. Read state before moving again.",
            ));
        }
        let distance = command_travel(tip, chain, &q, &self.limits);
        self.timed(distance / self.speed, |n| {
            obs.joints.get(n).map(|j| j.position)
        })
    }
}

impl BodyView {
    pub(crate) fn straight_tip(
        &self,
        group: &str,
        goal: &TipGoal,
        obs: &Observation,
        cancelled: impl Fn() -> bool,
    ) -> Result<(Vec<TipSegment>, Value), PlanError> {
        let TipChain {
            tip,
            chain,
            axes,
            start,
        } = self.tip_chain(group, obs)?;
        let local = Pose::at_tip(tip);
        let initial = forward(local, chain, &start);
        let line = Line::new(initial, goal)?;
        let mut previous = start;
        let mut segments = Vec::with_capacity(line.count);
        let mut planned = initial;
        for i in 1..=line.count {
            if cancelled() {
                return Err(PlanError::Refuse(
                    "cancelled",
                    "No motion sent. Straight path planning was cancelled.",
                ));
            }
            let target = line.at(i as f64 / line.count as f64);
            let search = Search {
                tip: local,
                chain,
                axes: &axes,
                start: &previous,
                observed: initial.orientation,
                target,
                follow_line: true,
            };
            // Starting on another IK branch could swing the links across the workspace.
            let best = search.search_seed(0);
            planned = forward(local, chain, &best.joints);
            if !best.rank.fits() || !line.follows_ramp(i, local, chain, &previous, &best.joints) {
                // Keep the endpoint's original diagnostic separate from the failed point on the line.
                let mut report = match self.solve_tip(group, goal, obs) {
                    Ok((_, report)) | Err(PlanError::Unreachable(report)) => report,
                    Err(e) => return Err(e),
                };
                report["failed_waypoint"] = json!({"index":i,"total":line.count,"position":xyz(target.position),
                    "approach":xyz(target.orientation.approach)});
                return Err(PlanError::Unreachable(report));
            }
            let limits: Targets = axes
                .iter()
                .map(|a| {
                    (
                        a.name.to_owned(),
                        JointTarget {
                            position: best.joints[a.index],
                            speed: a.max_speed,
                        },
                    )
                })
                .collect();
            let distance = (norm(line.delta) / line.count as f64)
                .max(command_travel(tip, chain, &previous, &limits));
            let seconds = distance / goal.speed;
            let segment = TipSegment {
                limits,
                seconds,
                line,
                index: i,
                speed: goal.speed,
            };
            let targets = if i == 1 {
                segment.targets_from(obs)
            } else {
                segment.timed(0., |n| {
                    axes.iter().find(|a| a.name == n).map(|a| previous[a.index])
                })
            }
            .map_err(|(c, m)| PlanError::Refuse(c, m))?;
            self.judge(&targets)
                .map_err(|(c, m)| PlanError::Refuse(c, m))?;
            segments.push(segment);
            previous = best.joints;
        }
        let report = pose_report(
            group,
            goal.position.vector(),
            goal.approach.map(|a| a.0),
            initial.orientation,
            planned,
        )?;
        Ok((segments, report))
    }
}

impl Line {
    fn contains(&self, pose: Pose, fraction: f64) -> bool {
        let desired = self.at(fraction);
        position_error(pose.position, desired.position) <= POSITION_TOLERANCE
            && angle_deg(pose.orientation.approach, desired.orientation.approach) <= ANGLE_TOLERANCE
            && self.start.orientation.roll_change_deg(pose.orientation) <= MAX_ROLL_CHANGE_DEG
    }

    fn follows_ramp(
        &self,
        i: usize,
        local: Pose,
        chain: &[Segment],
        start: &[f64],
        end: &[f64],
    ) -> bool {
        let samples = chain
            .iter()
            .zip(start)
            .zip(end)
            .map(|((s, a), b)| {
                (a - b).abs()
                    / if s.slide {
                        SPACING_M
                    } else {
                        SWING_DEG.to_radians()
                    }
            })
            .fold(1., f64::max)
            .ceil();
        if samples > MAX_SEGMENTS as f64 {
            return false;
        }
        let samples = samples as usize;
        for j in 1..samples {
            let t = j as f64 / samples as f64;
            let q: Vec<_> = start
                .iter()
                .zip(end)
                .map(|(a, b)| a + t * (b - a))
                .collect();
            let pose = forward(local, chain, &q);
            if !self.contains(pose, (i as f64 - 1. + t) / self.count as f64) {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn translation_and_swing_each_bound_spacing_even_at_a_half_turn() {
        // docs/rcp.md:878-890. Four equal steps traverse 14 mm, or turn 8 degrees.
        let start = Pose {
            position: [0.; 3],
            orientation: Orientation {
                approach: Z,
                across: X,
            },
        };
        let goal = |x, approach| TipGoal {
            tip: None,
            position: Point { x, y: 0., z: 0. },
            approach,
            speed: 0.1,
        };
        for (distance, angle, count) in [
            (0.014, 0_f64, 4),
            (0.001, 7.9, 4),
            (0., 180., 90),
            (0., 0., 1),
        ] {
            let end = rotate(Z, X, angle.to_radians());
            let line = Line::new(start, &goal(distance, Some(Approach(end))))
                .ok()
                .unwrap();
            assert_eq!(line.count, count);
            for i in 1..=count {
                let t = i as f64 / count as f64;
                let p = line.at(t);
                assert!((p.position[0] - distance * t).abs() < 1e-12);
                assert!(
                    angle_deg(
                        p.orientation.approach,
                        rotate(Z, X, (angle * t).to_radians())
                    ) < 1e-10
                );
                assert!(angle_deg(p.orientation.across, X) < 1e-10);
            }
        }
        assert!(matches!(
            Line::new(start, &goal(f64::MAX, None)),
            Err(PlanError::Refuse("out_of_limits", _))
        ));
    }

    #[test]
    fn equal_tip_endpoints_on_different_turns_do_not_admit_a_joint_sweep() {
        // docs/rcp.md:887-894,913-918. A ten-centimetre lever returns to its
        // start after one turn, but passes 20 cm away at the half turn.
        let origin = Pose {
            position: [0.1, 0., 0.],
            orientation: Orientation::from_approach(X),
        };
        let line = Line {
            start: origin,
            delta: [0.; 3],
            axis: Z,
            angle: 0.,
            count: 1,
        };
        let chain = [Segment {
            joint: Some("turn".into()),
            slide: false,
            axis: Z,
            origin: [0.; 3],
            rotation: [X, Y, Z],
        }];
        let turn = std::f64::consts::TAU;
        assert!(line.contains(forward(origin, &chain, &[turn]), 1.));
        assert!(!line.follows_ramp(1, origin, &chain, &[0.], &[turn]));
        assert!(!line.follows_ramp(1, origin, &chain, &[0.], &[1e9]));
        assert!(line.follows_ramp(1, origin, &chain, &[0.], &[0.]));
    }

    #[test]
    fn a_joint_arc_cannot_exceed_the_tip_speed_even_when_its_chord_is_shorter() {
        // docs/rcp.md, Cartesian tip motion. A half turn of a 0.1 m
        // lever sweeps pi/10 metres, longer than its 0.2 m chord.
        let chain = [Segment {
            joint: Some("pan".into()),
            slide: false,
            axis: Z,
            origin: [0.; 3],
            rotation: [X, Y, Z],
        }];
        let tip = Tip {
            point: [0.1, 0., 0.],
            approach: Z,
            link: "tip".into(),
        };
        let target = |position| JointTarget {
            position,
            speed: 2.,
        };
        let limits = Targets::from_iter([("pan".into(), target(std::f64::consts::PI))]);
        let travel = command_travel(&tip, &chain, &[0.], &limits);
        assert!((travel - std::f64::consts::PI / 10.).abs() < 1e-12);
    }

    #[test]
    fn opposing_axes_share_the_budget_even_if_the_planned_velocities_cancel() {
        // docs/rcp.md, Cartesian tip motion. At 0.05 m/s, two slides
        // each travelling 0.1 m in opposite directions need 4 seconds
        // of shared time to bound their combined speed.
        let tip = Tip {
            point: [0.; 3],
            approach: Z,
            link: "tip".into(),
        };
        let slide = |name: &str| Segment {
            joint: Some(name.into()),
            slide: true,
            axis: X,
            origin: [0.; 3],
            rotation: [X, Y, Z],
        };
        let limits = Targets::from_iter([
            (
                "first".into(),
                JointTarget {
                    position: 0.1,
                    speed: 2.,
                },
            ),
            (
                "second".into(),
                JointTarget {
                    position: -0.1,
                    speed: 2.,
                },
            ),
        ]);
        let travel = command_travel(&tip, &[slide("first"), slide("second")], &[0.; 2], &limits);
        assert!((travel / 0.05 - 4.).abs() < 1e-12);
    }

    #[test]
    fn slow_axis_limits_all_ramps_and_new_feedback_sets_their_start() {
        // docs/rcp.md:909-915. A 0.5 rad/s joint moving 0.25 rad takes half a second.
        let pose = Pose {
            position: [0.; 3],
            orientation: Orientation::from_approach(Z),
        };
        let segment = TipSegment {
            line: Line {
                start: pose,
                delta: [0.; 3],
                axis: X,
                angle: 0.,
                count: 1,
            },
            index: 1,
            speed: 0.1,
            seconds: 0.1,
            limits: Targets::from_iter([
                (
                    "pan".into(),
                    JointTarget {
                        position: 0.5,
                        speed: 0.5,
                    },
                ),
                (
                    "tilt".into(),
                    JointTarget {
                        position: 0.125,
                        speed: 1.,
                    },
                ),
            ]),
        };
        let a = segment
            .timed(0., |n| Some(if n == "pan" { 0.25 } else { 0. }))
            .ok()
            .unwrap();
        assert_eq!(a["pan"].speed, 0.5);
        assert_eq!(a["tilt"].speed, 0.25);
        assert!(matches!(
            segment.timed(0., |_| None),
            Err(("source_stale", _))
        ));
        let slow = TipSegment {
            seconds: f64::MAX,
            ..segment
        };
        assert!(matches!(
            slow.timed(0., |_| Some(0.)),
            Err(("out_of_limits", _))
        ));
    }
}
