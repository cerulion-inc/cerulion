// SPDX-License-Identifier: AGPL-3.0-only
//! A settled reading belongs to one MCP session and one physical gripper.

use super::*;
use crate::body::{Finger, Gripper};
use std::collections::BTreeMap;
use std::sync::Weak;

const SLIP_FRACTION: f64 = 0.03;
const SLIP_ADVICE: &str = "Set the object down where it is safe and grasp it again.";

pub(super) fn addressed_grippers<'a>(
    body: &'a BodyView,
    targets: &IndexMap<String, JointTarget>,
) -> Vec<&'a str> {
    body.gripper_names()
        .filter(|name| {
            let (gripper, _, _) = body.gripper(name);
            gripper
                .joints()
                .iter()
                .any(|f| targets.contains_key(&f.joint))
        })
        .collect()
}

impl Finger {
    fn holding_at(&self, position: f64) -> bool {
        let stroke = self.open - self.closed;
        stroke != 0.0 && (position - self.closed) * stroke.signum() > stroke.abs() * 0.05
    }

    fn open_at(&self, position: f64) -> bool {
        let tolerance = 0.05 * (self.open - self.closed).abs();
        (self.open - tolerance..=self.open + tolerance).contains(&position)
    }

    fn slip_at(&self, settled: f64, position: f64) -> Option<(f64, bool)> {
        let stroke = self.open - self.closed;
        if stroke == 0.0 {
            return None;
        }
        let change = (settled - position) / stroke;
        let boundary = (self.closed - self.open).mul_add(SLIP_FRACTION, settled);
        let slipping = if self.closed < self.open {
            position < boundary
        } else {
            position > boundary
        };
        Some((change, slipping))
    }

    fn grip_reading(&self, settled: f64, position: Option<f64>, holding: Option<bool>) -> Value {
        let slip = position.and_then(|p| self.slip_at(settled, p));
        let change = slip.map(|(c, _)| c);
        let slipping = slip.map(|(_, s)| s);
        let mut report = json!({"position":position,"settled_position":settled,
            "change_fraction":change,"holding":holding,"slipping":slipping});
        if slipping == Some(true) {
            report["message"] = SLIP_ADVICE.into();
        }
        report
    }
}

impl Gripper {
    pub(super) fn positions(&self, observation: &Observation) -> Option<Vec<f64>> {
        self.joints()
            .iter()
            .map(|f| observation.joints.get(&f.joint).map(|s| s.position))
            .collect()
    }

    fn paired<'a>(&'a self, positions: &'a [f64]) -> impl Iterator<Item = (&'a Finger, f64)> {
        debug_assert_eq!(self.joints().len(), positions.len());
        self.joints().iter().zip(positions.iter().copied())
    }

    fn opening(&self, positions: &[f64]) -> Option<f64> {
        self.paired(positions)
            .try_fold(0.0, |sum, (f, p)| {
                let stroke = f.open - f.closed;
                (stroke != 0.0).then(|| sum + (p - f.closed) / stroke)
            })
            .map(|sum| sum / self.joints().len() as f64)
    }

    fn travel(&self, positions: &[f64]) -> f64 {
        if let [position] = positions {
            return *position;
        }
        self.paired(positions)
            .map(|(f, p)| {
                let stroke = f.open - f.closed;
                if stroke == 0.0 {
                    0.0
                } else {
                    (p - f.closed) * stroke.signum()
                }
            })
            .sum()
    }

    pub(super) fn holding_at(&self, positions: &[f64]) -> bool {
        if let [f] = self.joints() {
            f.holding_at(positions[0])
        } else {
            self.opening(positions).is_some_and(|f| f > 0.05)
        }
    }

    fn open_at(&self, positions: &[f64]) -> bool {
        self.paired(positions).all(|(f, p)| f.open_at(p))
    }

    fn joint_positions(&self, positions: Option<&[f64]>) -> Value {
        json!(positions.map(|p| self
            .paired(p)
            .map(|(f, p)| (f.joint.clone(), json!(p)))
            .collect::<JsonObject>()))
    }

    pub(super) fn add_action_reading(
        &self,
        fields: &mut JsonObject,
        positions: Option<&[f64]>,
        holding: Option<bool>,
    ) {
        fields.insert("holding".into(), json!(holding));
        fields.insert(
            "gripper_position".into(),
            json!(positions.map(|p| self.travel(p))),
        );
        if self.joints().len() > 1 {
            fields.insert("joint_positions".into(), self.joint_positions(positions));
        }
    }

    fn grip_reading(
        &self,
        settled: &[f64],
        positions: Option<&[f64]>,
        holding: Option<bool>,
    ) -> Value {
        if let [f] = self.joints() {
            return f.grip_reading(settled[0], positions.map(|p| p[0]), holding);
        }
        let slip = positions.and_then(|positions| {
            debug_assert_eq!(self.joints().len(), settled.len());
            debug_assert_eq!(self.joints().len(), positions.len());
            let mut max_change = f64::NEG_INFINITY;
            let mut any_slipping = false;
            for ((f, s), p) in self
                .joints()
                .iter()
                .zip(settled.iter().copied())
                .zip(positions.iter().copied())
            {
                let (change, slipping) = f.slip_at(s, p)?;
                if change > max_change {
                    max_change = change;
                }
                any_slipping |= slipping;
            }
            Some((max_change, any_slipping))
        });
        let change = slip.map(|(c, _)| c);
        let slipping = slip.map(|(_, s)| s);
        let mut report = json!({"position":positions.map(|p|self.travel(p)),
            "settled_position":self.travel(settled),"change_fraction":change,"holding":holding,
            "slipping":slipping,"joint_positions":self.joint_positions(positions)});
        if slipping == Some(true) {
            report["message"] = SLIP_ADVICE.into();
        }
        report
    }
}

#[derive(Debug)]
struct Active {
    owner: Weak<Owner>,
    remote: Option<String>,
    jaw: Gripper,
    settled: Vec<f64>,
    seq: u64,
    generation: u64,
    engages: u64,
}

#[derive(Debug, Default)]
struct Owner {
    active: Arc<Mutex<BTreeMap<String, Active>>>,
}

impl Drop for Owner {
    fn drop(&mut self) {
        self.active
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .retain(|_, grip| grip.owner.strong_count() != 0);
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct GripSession(Arc<Owner>);

impl GripSession {
    pub(crate) fn new_session(&self) -> Self {
        Self(Arc::new(Owner {
            active: self.0.active.clone(),
        }))
    }

    fn active(&self) -> std::sync::MutexGuard<'_, BTreeMap<String, Active>> {
        self.0.active.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub(super) fn end_addressed(
        &self,
        names: &[&str],
        release: Option<&str>,
        generation: u64,
        engages: u64,
    ) -> Option<Vec<f64>> {
        if names.is_empty() {
            return None;
        }
        let mut active = self.active();
        let mut settled = None;
        for &name in names {
            let ended = active.remove(name);
            if release == Some(name) {
                settled = ended
                    .filter(|g| {
                        g.owner.ptr_eq(&Arc::downgrade(&self.0))
                            && g.remote == crate::caller::remote()
                            && g.generation == generation
                            && g.engages == engages
                    })
                    .map(|g| g.settled);
            }
        }
        settled
    }

    pub(super) fn start(
        &self,
        name: String,
        jaw: &Gripper,
        positions: &[f64],
        seq: u64,
        generation: u64,
        engages: u64,
    ) {
        self.active().insert(
            name,
            Active {
                owner: Arc::downgrade(&self.0),
                remote: crate::caller::remote(),
                jaw: jaw.clone(),
                settled: positions.to_vec(),
                seq,
                generation,
                engages,
            },
        );
    }

    fn tracking(&self) -> bool {
        let owner = Arc::downgrade(&self.0);
        let remote = crate::caller::remote();
        self.active()
            .values()
            .any(|g| g.owner.ptr_eq(&owner) && g.remote == remote)
    }

    /// Include a lost grip once, in the answer that first measures it.
    pub(super) fn report(
        &self,
        obs: Option<&Observation>,
        engages: u64,
        only: Option<&str>,
    ) -> JsonObject {
        let owner = Arc::downgrade(&self.0);
        let remote = crate::caller::remote();
        let mut groups = JsonObject::new();
        self.active().retain(|name, g| {
            if g.engages < engages || g.owner.strong_count() == 0 {
                return false;
            }
            if g.engages != engages
                || !g.owner.ptr_eq(&owner)
                || g.remote != remote
                || only.is_some_and(|n| n != name)
            {
                return true;
            }
            if obs.is_some_and(|o| {
                o.stop.generation > g.generation
                    || (o.stop.generation == g.generation && o.seq >= g.seq && o.stop.latched)
            }) {
                return false;
            }
            let positions = obs
                .filter(|o| o.seq >= g.seq && o.stop.generation == g.generation)
                .and_then(|o| g.jaw.positions(o));
            let positions = positions.as_deref();
            let holding = positions.map(|p| g.jaw.holding_at(p));
            groups.insert(
                name.clone(),
                g.jaw.grip_reading(&g.settled, positions, holding),
            );
            holding != Some(false)
        });
        groups
    }
}

impl Call<'_> {
    pub(super) fn grip_at(&self, obs: Option<&Observation>, only: Option<&str>) -> JsonObject {
        if self.host.estopped() {
            return JsonObject::new();
        }
        self.grips
            .report(obs, self.host.stops.engages.load(Ordering::SeqCst), only)
    }

    pub(super) fn with_current_grip(&self, mut fields: Value) -> Value {
        if matches!(self.name, STATE | HOLD | MOVE | MOVE_TIP | RELEASE) && self.grips.tracking() {
            if let Ok(sample) = self
                .host
                .driver_observation(crate::caller::remote().is_some())
            {
                let obs = sample
                    .as_ref()
                    .filter(|(_, t)| t.elapsed() < FRESH)
                    .map(|(o, _)| o);
                let groups = self.grip_at(obs, None);
                if !groups.is_empty() {
                    fields["grip"] = groups.into();
                }
            }
        }
        fields
    }

    /// Outcomes and observations arrive on separate subscriptions.
    pub(super) async fn add_grip_after(
        &self,
        fields: &mut JsonObject,
        seq: u64,
        engages: u64,
        released: Option<Released<'_>>,
    ) {
        if let Some(r) = &released {
            r.jaw.add_action_reading(fields, None, None);
        }
        if !self.grips.tracking() && released.is_none() {
            return;
        }
        let until = tokio::time::Instant::now() + FRESH;
        let remote = crate::caller::remote().is_some();
        let stopped =
            || self.host.estopped() || self.host.stops.engages.load(Ordering::SeqCst) != engages;
        loop {
            if stopped() {
                return;
            }
            let Ok(sample) = self.host.driver_observation(remote) else {
                return;
            };
            let obs = sample
                .as_ref()
                .filter(|(o, t)| t.elapsed() < FRESH && o.seq >= seq)
                .map(|(o, _)| o);
            if (obs.is_none()
                || released
                    .as_ref()
                    .is_some_and(|r| r.completed && obs.is_some_and(|o| o.seq <= r.before)))
                && tokio::time::Instant::now() < until
            {
                tokio::time::sleep(Duration::from_millis(10)).await;
                continue;
            }
            let mut groups = self.grip_at(obs, None);
            if stopped() {
                return;
            }
            if let Some(r) = released {
                let positions = obs
                    .filter(|o| {
                        r.completed
                            && o.seq > r.before
                            && !o.stop.latched
                            && o.stop.generation == r.generation
                    })
                    .and_then(|o| r.jaw.positions(o));
                let positions = positions.as_deref();
                // An opening jaw cannot use the closing obstruction test.
                let holding = positions.filter(|p| r.jaw.open_at(p)).map(|_| false);
                r.jaw.add_action_reading(fields, positions, holding);
                if let Some(settled) = r.settled {
                    groups.insert(
                        r.name.into(),
                        r.jaw.grip_reading(&settled, positions, holding),
                    );
                }
            }
            if !groups.is_empty() {
                fields.insert("grip".into(), groups.into());
            }
            return;
        }
    }
}

pub(super) struct Released<'a> {
    pub name: &'a str,
    pub jaw: &'a Gripper,
    pub settled: Option<Vec<f64>>,
    pub before: u64,
    pub generation: u64,
    pub completed: bool,
}

#[cfg(test)]
pub(super) fn test_jaw(fingers: &[(&str, f64, f64)]) -> Gripper {
    let finger = |(joint, open, closed): (&str, f64, f64)| Finger {
        joint: joint.into(),
        open,
        closed,
    };
    let joints = fingers.iter().copied().map(finger).collect();
    Gripper::Coupled { joints }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn observed(position: f64, seq: u64, generation: u64) -> Observation {
        serde_json::from_value(json!({"seq":seq,"observed_at_ns":seq,
            "joints":{"jaw":{"position":position,"velocity":0,"effort":0}},
            "stop":{"latched":false,"generation":generation},"motion":"idle","operation":null}))
        .unwrap()
    }

    #[test]
    fn stroke_fraction_has_a_strict_directional_boundary_in_either_unit() {
        // docs/rcp.md:936-944. In radians the stroke is 25/16, in metres 25/512.
        fn run() -> Vec<String> {
            let mut answers = Vec::new();
            for (open, closed, settled, readings) in [
                (1.5625, 0., 0.5, [0.515625, 0.5, 0.46875, 0.453125, 0.4375]),
                (
                    0.,
                    0.048828125,
                    0.015625,
                    [
                        0.01513671875,
                        0.015625,
                        0.0166015625,
                        0.01708984375,
                        0.017578125,
                    ],
                ),
            ] {
                let grips = GripSession::default();
                let jaw = Gripper::Single(Finger {
                    joint: "jaw".into(),
                    open,
                    closed,
                });
                grips.start("hand".into(), &jaw, &[settled], 1, 2, 0);
                for (position, change) in readings.into_iter().zip([-0.01, 0., 0.02, 0.03, 0.04]) {
                    let value = grips.report(Some(&observed(position, 2, 2)), 0, None);
                    let mut expected = json!({"position":position,"settled_position":settled,
                        "change_fraction":change,"holding":true,"slipping":change == 0.04});
                    if change == 0.04 {
                        expected["message"] =
                            "Set the object down where it is safe and grasp it again.".into();
                    }
                    assert_eq!(value["hand"], expected);
                    answers.push(serde_json::to_string(&value).unwrap());
                }
            }
            answers
        }
        assert_eq!(run(), run());
    }

    #[test]
    fn missing_or_older_feedback_cannot_claim_or_retire_a_grip_but_measured_loss_does() {
        // docs/rcp.md:946-955. At exactly 5% clear of closed there is no measured hold.
        let grips = GripSession::default();
        let jaw = Gripper::Single(Finger {
            joint: "jaw".into(),
            open: 1.25,
            closed: 0.,
        });
        grips.start("hand".into(), &jaw, &[0.25], 4, 2, 0);
        let mut missing = observed(0., 5, 2);
        missing.joints.clear();
        let mut old_stop = observed(0., 3, 2);
        old_stop.stop.latched = true;
        for sample in [
            None,
            Some(missing),
            Some(old_stop),
            Some(observed(0., 3, 2)),
            Some(observed(0., 5, 1)),
        ] {
            let value = grips.report(sample.as_ref(), 0, None);
            assert_eq!(
                value["hand"],
                json!({"position":null,"settled_position":0.25,
                "change_fraction":null,"holding":null,"slipping":null})
            );
        }
        let lost = grips.report(Some(&observed(0.0625, 6, 2)), 0, None);
        assert_eq!(
            lost["hand"],
            json!({"position":0.0625,"settled_position":0.25,
            "change_fraction":0.15,"holding":false,"slipping":true,
            "message":"Set the object down where it is safe and grasp it again."})
        );
        assert!(grips
            .report(Some(&observed(0.25, 7, 2)), 0, None)
            .is_empty());
    }

    #[tokio::test]
    async fn only_the_grasping_session_and_caller_see_the_baseline_and_ending_it_forgets_it() {
        // docs/rcp.md:946-956. Independent MCP sessions share the physical jaw.
        let host = GripSession::default();
        let session = host.new_session();
        let jaw = Gripper::Single(Finger {
            joint: "jaw".into(),
            open: 1.,
            closed: 0.,
        });
        let obs = observed(0.25, 4, 2);
        session.start("hand".into(), &jaw, &[0.25], 4, 2, 0);
        assert!(host.report(Some(&obs), 0, None).is_empty());
        crate::caller::scope("desk".into(), async {
            assert!(session.report(Some(&obs), 0, None).is_empty());
        })
        .await;
        assert_eq!(session.report(Some(&obs), 0, None)["hand"]["holding"], true);
        drop(session);
        assert!(host.active().is_empty());
    }

    #[test]
    fn a_driver_stop_or_new_generation_retires_the_grasp_even_after_clearing() {
        // docs/rcp.md:946-955. A stop must not turn into a stable grip on clear.
        let session = GripSession::default();
        let jaw = Gripper::Single(Finger {
            joint: "jaw".into(),
            open: 1.,
            closed: 0.,
        });
        for (generation, latched) in [(3, false), (2, true)] {
            session.start("hand".into(), &jaw, &[0.25], 4, 2, 0);
            let mut stop = observed(0.25, 5, generation);
            stop.stop.latched = latched;
            assert!(session.report(Some(&stop), 0, None).is_empty());
            assert!(session
                .report(Some(&observed(0.25, 6, 2)), 0, None)
                .is_empty());
        }
        let jaw = Gripper::Single(Finger {
            joint: "jaw".into(),
            open: 0.5,
            closed: 0.5,
        });
        assert!(!jaw.holding_at(&[0.75]));
    }

    #[test]
    fn coupled_grip_reports_signed_motion_and_retires_on_measured_loss_or_stop() {
        let jaw = test_jaw(&[("jaw", 0.04, 0.), ("mirror", -0.04, 0.)]);
        let session = GripSession::default();
        let read = |p, other, seq, generation| {
            let mut obs = observed(p, seq, generation);
            if let Some(position) = other {
                let s = cerulion_rcp::JointSample {
                    position,
                    ..obs.joints["jaw"]
                };
                obs.joints.insert("mirror".into(), s);
            }
            session.report(Some(&obs), 0, None)
        };
        session.start("hand".into(), &jaw, &[0.02, -0.01], 4, 2, 0);
        let missing = json!({"position":null,"settled_position":0.03,
            "change_fraction":null,"holding":null,"slipping":null,"joint_positions":null});
        assert_eq!(read(0.02, None, 5, 2)["hand"], missing);
        let slip = &read(0.02, Some(-0.006), 6, 2)["hand"];
        assert_eq!(slip["joint_positions"], json!({"jaw":0.02,"mirror":-0.006}));
        assert_eq!(slip["slipping"], true);
        for (field, value) in [("position", 0.026), ("change_fraction", 0.10)] {
            assert!((slip[field].as_f64().unwrap() - value).abs() < 1e-12);
        }
        assert_eq!(read(0., Some(0.), 7, 2)["hand"]["holding"], false);
        assert!(read(0.02, Some(-0.01), 8, 2).is_empty());
        session.start("hand".into(), &jaw, &[0.02, -0.01], 8, 2, 0);
        assert!(read(0.02, Some(-0.01), 9, 3).is_empty());
        assert!(read(0.02, Some(-0.01), 10, 2).is_empty());
    }

    #[test]
    fn coupled_open_requires_each_finger_and_degenerate_strokes_cannot_hold() {
        let jaw = test_jaw(&[("jaw", 0.04, 0.), ("mirror", -0.04, 0.)]);
        assert!(!jaw.open_at(&[0.04, -0.037]));
        // Inclusive 5% open boundary and strict > 5% hold boundary on Panda strokes.
        assert!(jaw.open_at(&[0.038, -0.038]));
        assert!(!jaw.holding_at(&[0.002, -0.002]));
        assert!(jaw.holding_at(&[0.00201, -0.00201]));
        let open = [0.04, -0.04];
        let settled = &[0.02, -0.02];
        let holding = jaw.open_at(&open).then_some(false);
        let reading = jaw.grip_reading(settled, Some(&open), holding);
        assert_eq!(reading["change_fraction"], -0.5);
        assert_eq!(reading["slipping"], false);
        assert_eq!(reading, jaw.grip_reading(settled, Some(&open), holding));
        let mut fields = JsonObject::new();
        jaw.add_action_reading(&mut fields, Some(&open), holding);
        let expected = json!({"gripper_position":0.08,"holding":false,
            "joint_positions":{"jaw":0.04,"mirror":-0.04}});
        assert_eq!(json!(fields), expected);
        let flat = test_jaw(&[("jaw", 0.04, 0.), ("mirror", 0., 0.)]);
        assert!(!flat.holding_at(&open));
        assert_eq!(
            flat.grip_reading(settled, Some(&open), None)["slipping"],
            Value::Null
        );
        let unit = test_jaw(&[("jaw", 1., 0.), ("mirror", -1., 0.)]);
        assert!(unit.open_at(&[0.95, -0.95]));
        let boundary = unit.grip_reading(&[0.0625, -0.0625], Some(&[0.0325, -0.0325]), None);
        assert_eq!(boundary["change_fraction"], 0.03);
        assert_eq!(boundary["slipping"], false);
    }

    #[test]
    fn coupled_slip_respects_exact_boundary_and_catches_opposing_or_unequal_finger_loss() {
        let panda = test_jaw(&[("jaw", 0.04, 0.), ("mirror", -0.04, 0.)]);
        let run = || {
            let mut out = Vec::new();
            // Exact 3% closure on Panda and exact-binary strokes must not flag slip.
            for (g, s, p) in [
                (&panda, [0.03, -0.03], [0.0288, -0.0288]),
                (&panda, [0.04, -0.04], [0.0388, -0.0388]),
                (
                    &test_jaw(&[("jaw", 1.5625, 0.), ("mirror", -1.5625, 0.)]),
                    [0.5, -0.5],
                    [0.453125, -0.453125],
                ),
                (
                    &test_jaw(&[("jaw", 0., 0.048828125), ("mirror", 0., -0.048828125)]),
                    [0.015625, -0.015625],
                    [0.01708984375, -0.01708984375],
                ),
            ] {
                let r = g.grip_reading(&s, Some(&p), Some(true));
                assert_eq!(r["slipping"], false, "{r}");
                assert!((r["change_fraction"].as_f64().unwrap() - 0.03).abs() < 1e-12);
                out.push(serde_json::to_string(&r).unwrap());
            }
            // Opposing motion: jaw closes 10%, mirror opens 10%; mean is 0 but slip is caught.
            let opposing = panda.grip_reading(&[0.02, -0.02], Some(&[0.016, -0.024]), Some(true));
            assert_eq!(opposing["slipping"], true);
            assert!((opposing["change_fraction"].as_f64().unwrap() - 0.10).abs() < 1e-12);
            assert_eq!(opposing["message"], SLIP_ADVICE);
            out.push(serde_json::to_string(&opposing).unwrap());
            // Unequal strokes: short finger closes 4% while long finger stays still.
            let unequal = test_jaw(&[("long", 0.04, 0.), ("short", 0.02, 0.)]);
            let short_slip = unequal.grip_reading(&[0.02, 0.01], Some(&[0.02, 0.0092]), Some(true));
            assert_eq!(short_slip["slipping"], true);
            assert!((short_slip["change_fraction"].as_f64().unwrap() - 0.04).abs() < 1e-12);
            out.push(serde_json::to_string(&short_slip).unwrap());
            out
        };
        assert_eq!(run(), run());
    }
}
