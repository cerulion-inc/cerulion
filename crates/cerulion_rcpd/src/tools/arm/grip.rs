// SPDX-License-Identifier: AGPL-3.0-only
//! A settled reading belongs to one MCP session and one physical gripper.

use super::*;
use crate::body::Gripper;
use std::collections::BTreeMap;
use std::sync::Weak;

const SLIP_FRACTION: f64 = 0.03;
const SLIP_ADVICE: &str = "Set the object down where it is safe and grasp it again.";

pub(super) fn addressed_grippers<'a>(
    body: &'a BodyView,
    targets: &IndexMap<String, JointTarget>,
) -> Vec<&'a str> {
    body.gripper_names()
        .filter(|name| targets.contains_key(&body.gripper(name).0.joint))
        .collect()
}

impl Gripper {
    pub(super) fn holding_at(&self, position: f64) -> bool {
        let stroke = self.open - self.closed;
        stroke != 0.0 && (position - self.closed) * stroke.signum() > stroke.abs() * 0.05
    }

    fn open_at(&self, position: f64) -> bool {
        let tolerance = 0.05 * (self.open - self.closed).abs();
        (self.open - tolerance..=self.open + tolerance).contains(&position)
    }

    fn grip_reading(&self, settled: f64, position: Option<f64>, holding: Option<bool>) -> Value {
        let change = position.map(|p| (settled - p) / (self.open - self.closed));
        let boundary = (self.closed - self.open).mul_add(SLIP_FRACTION, settled);
        let slipping = position.map(|p| {
            if self.closed < self.open {
                p < boundary
            } else {
                p > boundary
            }
        });
        let mut report = json!({"position":position,"settled_position":settled,
            "change_fraction":change,"holding":holding,"slipping":slipping});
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
    settled: f64,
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
    ) -> Option<f64> {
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
        settled: f64,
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
                settled,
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
            let position = obs
                .filter(|o| o.seq >= g.seq && o.stop.generation == g.generation)
                .and_then(|o| o.joints.get(&g.jaw.joint))
                .map(|s| s.position);
            let holding = position.map(|p| g.jaw.holding_at(p));
            groups.insert(
                name.clone(),
                g.jaw.grip_reading(g.settled, position, holding),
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
        if released.is_some() {
            fields.insert("holding".into(), Value::Null);
            fields.insert("gripper_position".into(), Value::Null);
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
                let position = obs
                    .filter(|o| {
                        r.completed
                            && o.seq > r.before
                            && !o.stop.latched
                            && o.stop.generation == r.generation
                    })
                    .and_then(|o| o.joints.get(&r.jaw.joint))
                    .map(|j| j.position);
                // An opening jaw cannot use the closing obstruction test.
                let holding = position.filter(|&p| r.jaw.open_at(p)).map(|_| false);
                fields.insert("holding".into(), json!(holding));
                fields.insert("gripper_position".into(), json!(position));
                if let Some(settled) = r.settled {
                    groups.insert(
                        r.name.into(),
                        r.jaw.grip_reading(settled, position, holding),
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
    pub settled: Option<f64>,
    pub before: u64,
    pub generation: u64,
    pub completed: bool,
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
                let jaw = Gripper {
                    joint: "jaw".into(),
                    open,
                    closed,
                };
                grips.start("hand".into(), &jaw, settled, 1, 2, 0);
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
        let jaw = Gripper {
            joint: "jaw".into(),
            open: 1.25,
            closed: 0.,
        };
        grips.start("hand".into(), &jaw, 0.25, 4, 2, 0);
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
        let jaw = Gripper {
            joint: "jaw".into(),
            open: 1.,
            closed: 0.,
        };
        let obs = observed(0.25, 4, 2);
        session.start("hand".into(), &jaw, 0.25, 4, 2, 0);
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
        let jaw = Gripper {
            joint: "jaw".into(),
            open: 1.,
            closed: 0.,
        };
        for (generation, latched) in [(3, false), (2, true)] {
            session.start("hand".into(), &jaw, 0.25, 4, 2, 0);
            let mut stop = observed(0.25, 5, generation);
            stop.stop.latched = latched;
            assert!(session.report(Some(&stop), 0, None).is_empty());
            assert!(session
                .report(Some(&observed(0.25, 6, 2)), 0, None)
                .is_empty());
        }
        let jaw = Gripper {
            joint: "jaw".into(),
            open: 0.5,
            closed: 0.5,
        };
        assert!(!jaw.holding_at(0.75));
    }
}
