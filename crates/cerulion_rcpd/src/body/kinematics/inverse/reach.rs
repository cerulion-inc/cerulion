// SPDX-License-Identifier: AGPL-3.0-only
//! Retry positions on the vertical plane through the requested point and the root.

use super::{unit, xyz, BodyView, Observation, Point, TipGoal, Value};

const STEP_M: f64 = 0.01;
const INWARD_STEPS: i32 = 8;
const HEIGHT_STEPS: i32 = 2;

fn nearby(target: Point) -> impl Iterator<Item = Point> {
    let Point { x, y, z } = target;
    let radius = x.hypot(y);
    let radial = unit([x, y, 0.]).unwrap_or([0.; 3]);
    let mut offsets = Vec::new();
    for r in 0..=INWARD_STEPS {
        if f64::from(r) * STEP_M > radius {
            break;
        }
        for h in -HEIGHT_STEPS..=HEIGHT_STEPS {
            if (r, h) != (0, 0) {
                offsets.push((r, h));
            }
        }
    }
    // Integer distances give equal grid radii the same rank. At a tie,
    // disturb the requested height least, then prefer the higher point.
    offsets.sort_unstable_by_key(|&(r, h)| (r * r + h * h, h.abs(), h < 0));
    offsets.into_iter().filter_map(move |(r, h)| {
        let inward = f64::from(r) * STEP_M;
        let p = Point {
            x: x - radial[0] * inward,
            y: y - radial[1] * inward,
            z: z + f64::from(h) * STEP_M,
        };
        // A centimetre can round away at large coordinates.
        ((r == 0 || p.x != x || p.y != y) && (h == 0 || p.z != z)).then_some(p)
    })
}

impl BodyView {
    pub(crate) fn nearest_reachable_position(
        &self,
        group: &str,
        mut goal: TipGoal,
        obs: &Observation,
        cancelled: impl Fn() -> bool,
    ) -> Option<Value> {
        goal.approach?;
        for position in nearby(goal.position) {
            if cancelled() {
                return None;
            }
            goal.position = position;
            if self
                .solve_tip(group, &goal, obs)
                .is_ok_and(|(targets, _)| self.judge(&targets).is_ok())
            {
                return Some(xyz(position.vector()));
            }
        }
        None
    }
}
