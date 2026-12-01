// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, MutexGuard, Weak};

use serde::{Deserialize, Serialize};

use super::cage::JointWatch;
use super::screw::{compose, moved_bodies, sub, PoseExcursion};
use super::{
    Admission, Breach, DeclaredJointSpec, DeclaredReference, DiscoveryRefusal, DiscoverySettings,
    ProbeRequest, ProbeUnit, OBS_PERIOD_MS, STALE_AFTER_NS,
};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointReading {
    pub position: f64,
    pub velocity: f64,
    pub effort: f64,
}

impl JointReading {
    pub(super) fn is_finite(self) -> bool {
        self.position.is_finite() && self.velocity.is_finite() && self.effort.is_finite()
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointFrame {
    pub seq: u64,
    pub observed_at_ns: u64,
    pub idle_or_holding: bool,
    pub has_active_operation: bool,
    pub stop_latched: bool,
    pub stop_generation: u64,
    pub joints: BTreeMap<String, JointReading>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Rigid3 {
    pub p: [f64; 3],
    pub q: [f64; 4],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseSnapshot {
    pub seq: u64,
    pub observed_at_ns: u64,
    pub frame: String,
    pub bodies: BTreeMap<String, Rigid3>,
}

impl PoseSnapshot {
    pub fn matches(&self, joints: &JointFrame) -> bool {
        !self.frame.is_empty()
            && self.observed_at_ns.abs_diff(joints.observed_at_ns) < STALE_AFTER_NS
    }

    pub(crate) fn relative_to(mut self, base: &str) -> Option<Self> {
        if self.frame == base {
            return Some(self);
        }
        let origin = *self.bodies.get(base)?;
        let [w, x, y, z] = origin.q;
        let inverse_rotation = Rigid3 {
            p: [0.0; 3],
            q: [w, -x, -y, -z],
        };
        for pose in self.bodies.values_mut() {
            pose.p = sub(pose.p, origin.p);
            *pose = compose(inverse_rotation, *pose);
            if !pose.p.into_iter().all(f64::is_finite) {
                return None;
            }
        }
        self.frame = base.to_owned();
        Some(self)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceView {
    Passive,
    All,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Layer {
    Passive,
    Probe,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CoupledMotion {
    pub joint: String,
    pub ratio: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProbeOutcome {
    Restored,
    NotRestored {
        reason: String,
        #[serde(
            serialize_with = "serialize_residual",
            deserialize_with = "deserialize_residual"
        )]
        residual: f64,
    },
    AbortedEstopped {
        breach: Breach,
    },
    Unpublished {
        reason: String,
    },
}

fn serialize_residual<S: serde::Serializer>(
    residual: &f64,
    serializer: S,
) -> Result<S::Ok, S::Error> {
    residual
        .is_finite()
        .then_some(*residual)
        .serialize(serializer)
}

fn deserialize_residual<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<f64, D::Error> {
    Option::<f64>::deserialize(deserializer).map(|residual| residual.unwrap_or(f64::NAN))
}

type Sample = (JointFrame, Option<PoseSnapshot>);

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProbeRecord {
    pub joint: String,
    pub unit: ProbeUnit,
    pub anchor_c0: f64,
    pub outbound_target: f64,
    pub delta: f64,
    pub speed: f64,
    pub is_seat_leg: bool,
    pub outcome: ProbeOutcome,
    pub breach: Option<Breach>,
    pub rest_before: JointFrame,
    pub settled_out: Option<Sample>,
    pub settled_back: Option<Sample>,
    pub coupled: Vec<CoupledMotion>,
    pub moved_bodies: Vec<String>,
    pub effort_change_max: f64,
    pub residual: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum Phase {
    Idle,
    Probing { joint: String, start_seq: u64 },
}

#[derive(Debug, Clone, Serialize)]
pub(super) struct JointTrack {
    pub samples: u64,
    pub min_position: f64,
    pub max_position: f64,
    pub last_position: f64,
    pub speed_max: f64,
    pub min_effort: f64,
    pub max_effort: f64,
    #[serde(skip)]
    mean: f64,
    #[serde(skip)]
    m2: f64,
}

impl JointTrack {
    fn new(reading: JointReading) -> Self {
        Self {
            samples: 1,
            min_position: reading.position,
            max_position: reading.position,
            last_position: reading.position,
            speed_max: reading.velocity.abs(),
            min_effort: reading.effort,
            max_effort: reading.effort,
            mean: reading.position,
            m2: 0.0,
        }
    }

    fn add(&mut self, reading: JointReading) {
        self.samples += 1;
        self.min_position = self.min_position.min(reading.position);
        self.max_position = self.max_position.max(reading.position);
        self.last_position = reading.position;
        self.speed_max = self.speed_max.max(reading.velocity.abs());
        self.min_effort = self.min_effort.min(reading.effort);
        self.max_effort = self.max_effort.max(reading.effort);
        let delta = reading.position - self.mean;
        self.mean += delta / self.samples as f64;
        self.m2 += delta * (reading.position - self.mean);
    }

    pub fn noise_std(&self) -> f64 {
        (self.m2.max(0.0) / self.samples as f64).sqrt()
    }
}

#[derive(Debug, Clone)]
pub(super) struct JointSafety {
    pub session_origin_pos: Option<f64>,
    pub anchor_c0: Option<f64>,
    pub quarantined: Option<Breach>,
    seated: bool,
}

#[derive(Debug, Clone)]
pub(super) struct Excursion {
    pub joint: String,
    pub layer: Layer,
    pub pose: Option<PoseExcursion>,
    displacement: f64,
}

#[derive(Debug, Clone)]
struct ActiveProbe {
    id: Arc<()>,
    joint: String,
    epoch: u64,
    start_seq: u64,
    last_seq: u64,
    breach: Option<Breach>,
    effort_change_max: f64,
    rest_pose: Option<PoseSnapshot>,
}

#[derive(Debug, Default, Clone)]
pub(super) struct Ledger {
    pub epoch: u64,
    pub gaps: u64,
    pub resets: u64,
    pub observations_count: u64,
    pub first_seq: Option<u64>,
    pub last_seq: Option<u64>,
    last_stamp_ns: Option<u64>,
    pub tracks: BTreeMap<String, JointTrack>,
    pub safety: BTreeMap<String, JointSafety>,
    pub excursions: Vec<Excursion>,
    pub probe_windows: Vec<(u64, Option<u64>)>,
    pub probes_admitted: u32,
    pub records: Vec<ProbeRecord>,
    pub latest_reference: Option<Sample>,
    passive_origin: Option<Sample>,
    passive_candidate: Option<Excursion>,
    active: Option<ActiveProbe>,
}

impl Ledger {
    fn reset(&mut self) {
        self.epoch += 1;
        self.resets += 1;
        self.gaps = 0;
        self.observations_count = 0;
        self.first_seq = None;
        self.last_seq = None;
        self.last_stamp_ns = None;
        self.tracks.clear();
        for safety in self.safety.values_mut() {
            safety.anchor_c0 = None;
            safety.seated = false;
        }
        // A clock reset does not erase the session travel cage or quarantine.
        self.excursions.clear();
        self.records.clear();
        self.probe_windows.clear();
        self.latest_reference = None;
        self.passive_origin = None;
        self.passive_candidate = None;
    }

    fn finish_passive(&mut self) {
        self.excursions.extend(self.passive_candidate.take());
        self.passive_origin = None;
    }

    fn close_window(&mut self, id: &Arc<()>) -> Option<ActiveProbe> {
        let active = self.active.take_if(|probe| Arc::ptr_eq(&probe.id, id))?;
        if active.epoch == self.epoch {
            if let Some((_, end)) = self.probe_windows.last_mut() {
                *end = Some(active.last_seq);
            }
        }
        Some(active)
    }

    pub fn phase(&self) -> Phase {
        self.active
            .as_ref()
            .map_or(Phase::Idle, |probe| Phase::Probing {
                joint: probe.joint.clone(),
                start_seq: probe.start_seq,
            })
    }

    pub fn excursions(&self) -> impl Iterator<Item = &Excursion> {
        self.excursions.iter().chain(self.passive_candidate.iter())
    }

    pub fn tracks_for(&self, view: EvidenceView) -> BTreeMap<String, JointTrack> {
        let mut result = self.tracks.clone();
        if view == EvidenceView::All {
            for record in &self.records {
                if record.outcome == ProbeOutcome::Restored {
                    if let Some((out, _)) = &record.settled_out {
                        track_frame(&mut result, out);
                    }
                    if let Some((back, _)) = &record.settled_back {
                        track_frame(&mut result, back);
                    }
                }
            }
        }
        result
    }
}

fn lock(ledger: &Mutex<Ledger>) -> MutexGuard<'_, Ledger> {
    ledger
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

#[derive(Debug)]
pub(super) struct ProbeWindow {
    ledger: Weak<Mutex<Ledger>>,
    id: Arc<()>,
}

impl ProbeWindow {
    pub(super) fn note_observation(&self, seq: u64, max_effort: f64) -> (bool, Option<Breach>) {
        let Some(ledger) = self.ledger.upgrade() else {
            return (false, None);
        };
        let mut ledger = lock(&ledger);
        let epoch = ledger.epoch;
        if let Some(active) = ledger
            .active
            .as_mut()
            .filter(|p| Arc::ptr_eq(&p.id, &self.id))
        {
            active.last_seq = active.last_seq.max(seq);
            active.effort_change_max = active.effort_change_max.max(max_effort);
            (active.epoch == epoch, active.breach.clone())
        } else {
            (false, None)
        }
    }

    pub(super) fn note_breach(&self, joint: &str, breach: &Breach) {
        let Some(ledger) = self.ledger.upgrade() else {
            return;
        };
        let mut ledger = lock(&ledger);
        if let Some(active) = ledger
            .active
            .as_mut()
            .filter(|p| Arc::ptr_eq(&p.id, &self.id))
        {
            if active.breach.is_none() {
                active.breach = Some(breach.clone());
            }
            for name in [joint, &breach.joint] {
                ledger
                    .safety
                    .entry(name.to_owned())
                    .or_insert_with(safety_unknown_origin)
                    .quarantined
                    .get_or_insert_with(|| breach.clone());
            }
        }
    }
}

impl Drop for ProbeWindow {
    fn drop(&mut self) {
        if let Some(ledger) = self.ledger.upgrade() {
            lock(&ledger).close_window(&self.id);
        }
    }
}

#[derive(Debug)]
pub struct Discovery {
    settings: DiscoverySettings,
    ledger: Arc<Mutex<Ledger>>,
}

impl Discovery {
    pub fn new(settings: DiscoverySettings) -> Self {
        Self {
            settings,
            ledger: Arc::default(),
        }
    }

    pub fn settings(&self) -> &DiscoverySettings {
        &self.settings
    }

    pub fn phase(&self) -> Phase {
        self.ledger().phase()
    }

    pub(crate) fn probe_counts(&self) -> (u32, u32) {
        let used = self.ledger().probes_admitted;
        (used, self.settings.probe.max_probes.saturating_sub(used))
    }

    pub(super) fn ledger(&self) -> MutexGuard<'_, Ledger> {
        lock(&self.ledger)
    }

    pub fn observe(&self, frame: &JointFrame, pose: Option<&PoseSnapshot>) {
        let mut ledger = self.ledger();
        if ledger.last_seq.is_some_and(|last| frame.seq < last)
            || ledger
                .last_stamp_ns
                .is_some_and(|last| frame.observed_at_ns < last)
        {
            ledger.reset();
        }
        if ledger.last_seq == Some(frame.seq) {
            return;
        }
        if let Some(prev) = ledger.last_seq {
            let gaps = frame.seq.saturating_sub(prev).saturating_sub(1);
            ledger.gaps = ledger.gaps.saturating_add(gaps);
            if gaps != 0 {
                ledger.finish_passive();
            }
        }
        let stale = ledger
            .last_stamp_ns
            .is_some_and(|last| frame.observed_at_ns.saturating_sub(last) >= STALE_AFTER_NS);
        if stale {
            ledger.finish_passive();
        }
        ledger.first_seq.get_or_insert(frame.seq);
        ledger.last_seq = Some(frame.seq);
        ledger.last_stamp_ns = Some(frame.observed_at_ns);
        if let Some(active) = ledger.active.as_mut() {
            active.last_seq = active.last_seq.max(frame.seq);
            return;
        }
        if ledger
            .probe_windows
            .last()
            .is_some_and(|(_, end)| end.is_some_and(|end| frame.seq <= end))
        {
            return;
        }
        ledger.observations_count += 1;
        track_frame(&mut ledger.tracks, frame);
        for (joint, reading) in &frame.joints {
            if reading.is_finite() {
                let safety = ledger
                    .safety
                    .entry(joint.clone())
                    .or_insert_with(|| safety_at(reading.position));
                safety.session_origin_pos.get_or_insert(reading.position);
            }
        }
        let pose = pose.filter(|pose| pose.matches(frame));
        if pose.is_some() {
            ledger.latest_reference = Some((frame.clone(), pose.cloned()));
        }
        self.passive_motion(&mut ledger, frame, pose);
    }

    fn passive_motion(&self, ledger: &mut Ledger, frame: &JointFrame, pose: Option<&PoseSnapshot>) {
        if frame.joints.values().any(|joint| !joint.is_finite()) {
            ledger.finish_passive();
            return;
        }
        if let Some((from, from_pose)) = &ledger.passive_origin {
            let mut motion = frame.joints.iter().filter(|(name, now)| {
                let epsilon = self
                    .settings
                    .probe
                    .joints
                    .get(*name)
                    .map_or(0.0002, |cage| cage.unit.stillness().0);
                from.joints
                    .get(*name)
                    .is_some_and(|start| (now.position - start.position).abs() > epsilon)
            });
            match (motion.next(), motion.next()) {
                (Some((joint, reading)), None) if from.joints.keys().eq(frame.joints.keys()) => {
                    let displacement = reading.position - from.joints[joint].position;
                    let geometry = pose_excursion(joint, from, from_pose.as_ref(), frame, pose);
                    let same_leg = |e: &Excursion| {
                        e.joint == *joint
                            && e.displacement.is_sign_positive() == displacement.is_sign_positive()
                    };
                    if let Some(previous) = ledger.passive_candidate.take_if(|e| !same_leg(e)) {
                        ledger.excursions.push(previous);
                    }
                    if ledger.passive_candidate.as_ref().is_none_or(|before| {
                        (before.pose.is_none() && geometry.is_some())
                            || (before.pose.is_some() == geometry.is_some()
                                && displacement.abs() > before.displacement.abs())
                    }) {
                        ledger.passive_candidate = Some(Excursion {
                            joint: joint.clone(),
                            layer: Layer::Passive,
                            pose: geometry,
                            displacement,
                        });
                    }
                    if from_pose.is_none() && pose.is_some() {
                        ledger.finish_passive();
                        ledger.passive_origin = Some((frame.clone(), pose.cloned()));
                    }
                    return;
                }
                (None, None)
                    if from.joints.keys().eq(frame.joints.keys())
                        && ledger.passive_candidate.is_none()
                        && (from_pose.is_some() || pose.is_none()) =>
                {
                    return
                }
                _ => {}
            }
        }
        ledger.finish_passive();
        ledger.passive_origin = Some((frame.clone(), pose.cloned()));
    }

    pub fn admit(
        &self,
        req: &ProbeRequest,
        declared: Option<&DeclaredReference>,
        at: &JointFrame,
        recent: &[JointFrame],
    ) -> Result<Admission, DiscoveryRefusal> {
        self.admit_with_pose(req, declared, at, recent, None)
    }

    pub(crate) fn admit_with_pose(
        &self,
        req: &ProbeRequest,
        declared: Option<&DeclaredReference>,
        at: &JointFrame,
        recent: &[JointFrame],
        pose: Option<&PoseSnapshot>,
    ) -> Result<Admission, DiscoveryRefusal> {
        use DiscoveryRefusal as Refusal;
        let mut ledger = self.ledger();
        if ledger.active.is_some() {
            return Err(Refusal::Busy);
        }
        if !at.idle_or_holding || at.has_active_operation {
            return Err(Refusal::NotIdle);
        }
        if at.stop_latched {
            return Err(Refusal::StopLatched);
        }
        let reading = at.joints.get(&req.joint).ok_or(Refusal::UnknownJoint)?;
        let safety = ledger.safety.get(&req.joint);
        if safety.is_some_and(|s| s.quarantined.is_some()) {
            return Err(Refusal::Quarantined);
        }
        self.settings
            .validate()
            .map_err(|_| Refusal::InvalidSettings)?;
        if ledger.probes_admitted >= self.settings.probe.max_probes {
            return Err(Refusal::BudgetExhausted);
        }
        if !req.delta.is_finite() || req.delta == 0.0 {
            return Err(Refusal::InvalidDelta);
        }
        if ledger.last_seq.is_some_and(|last| at.seq < last)
            || ledger
                .last_stamp_ns
                .is_some_and(|last| at.observed_at_ns < last)
            || ledger
                .probe_windows
                .last()
                .is_some_and(|(_, end)| end.is_some_and(|end| at.seq <= end))
        {
            return Err(Refusal::OldObservation);
        }
        let spec = declared.and_then(|d| d.joints.get(&req.joint));
        let cage = self
            .settings
            .cage_for(&req.joint, spec)?
            .ok_or(Refusal::MissingCage)?;
        if !reading.is_finite() {
            return Err(Refusal::NotStill);
        }
        let existing_anchor = safety.and_then(|s| s.anchor_c0);
        let is_seat_leg = safety.is_none_or(|s| !s.seated);
        let anchor_c0 = existing_anchor.unwrap_or(reading.position);
        let session_origin = safety
            .and_then(|s| s.session_origin_pos)
            .unwrap_or(reading.position);
        let target = anchor_c0 + req.delta;
        let outbound = (target - reading.position).abs();
        let nominal_return = (target - anchor_c0).abs();
        if req.delta.abs() > cage.max_step || outbound > cage.max_step || !target.is_finite() {
            return Err(Refusal::StepExceeded);
        }
        if outbound == 0.0 || nominal_return == 0.0 {
            return Err(Refusal::TooShort);
        }
        if [target, anchor_c0]
            .into_iter()
            .any(|pos| (pos - session_origin).abs() > cage.max_travel)
        {
            return Err(Refusal::TravelExceeded);
        }
        let speed_limit =
            declared_speed(spec, [reading.position, anchor_c0, target], cage.max_speed)?;
        let duration =
            f64::from(self.settings.probe.min_obs_periods) * OBS_PERIOD_MS as f64 / 1000.0;
        let observation_speed = outbound / duration;
        let speed = req.speed.unwrap_or(speed_limit.min(observation_speed));
        if !(speed.is_finite() && speed > 0.0 && speed <= speed_limit) {
            return Err(Refusal::SpeedExceeded);
        }
        if speed > observation_speed {
            return Err(Refusal::TooShort);
        }
        let mut joint_boxes = BTreeMap::new();
        for (name, rest) in &at.joints {
            let spec = declared.and_then(|d| d.joints.get(name));
            let bystander = self.settings.cage_for(name, spec)?;
            let unit = bystander
                .map(|c| c.unit)
                .or_else(|| spec.and_then(|s| ProbeUnit::from_urdf_kind(&s.kind)))
                .unwrap_or(ProbeUnit::Metre);
            let (center, radius, effort, velocity) = if name == &req.joint {
                (
                    anchor_c0,
                    1.5 * req.delta.abs(),
                    cage.max_effort_delta,
                    (2.0 * speed).max(0.05),
                )
            } else if let Some(other) = bystander {
                let velocity = if other.unit == cage.unit {
                    (2.0 * speed).max(0.05)
                } else {
                    (2.0 * other.max_speed).max(0.05)
                };
                (
                    rest.position,
                    other.max_step,
                    other.max_effort_delta,
                    velocity,
                )
            } else {
                // Uncaged bystanders still tolerate normal encoder/torque jitter without
                // opening an unbounded move box.
                (rest.position, 0.002, cage.max_effort_delta, 0.05)
            };
            let mut bounds = (center - radius, center + radius);
            if name == &req.joint {
                bounds.0 = bounds.0.max(session_origin - cage.max_travel);
                bounds.1 = bounds.1.min(session_origin + cage.max_travel);
            }
            if let Some(spec) = spec {
                if spec.lower.is_some_and(|x| !x.is_finite())
                    || spec.upper.is_some_and(|x| !x.is_finite())
                {
                    return Err(Refusal::DeclaredLimits);
                }
                if let Some(lower) = spec.lower {
                    bounds.0 = bounds.0.max(lower);
                }
                if let Some(upper) = spec.upper {
                    bounds.1 = bounds.1.min(upper);
                }
                if name != &req.joint
                    && rest.position.is_finite()
                    && (bounds.0 > bounds.1 || rest.position < bounds.0 || rest.position > bounds.1)
                {
                    return Err(Refusal::DeclaredLimits);
                }
            }
            joint_boxes.insert(
                name.clone(),
                JointWatch {
                    unit,
                    bounds,
                    max_effort_delta: effort,
                    max_speed: velocity,
                },
            );
        }
        if !still(at, recent, &joint_boxes)
            || joint_boxes.get(&req.joint).is_none_or(|watch| {
                reading.position < watch.bounds.0 || reading.position > watch.bounds.1
            })
        {
            return Err(Refusal::NotStill);
        }
        for (name, rest) in &at.joints {
            let safety = ledger
                .safety
                .entry(name.clone())
                .or_insert_with(|| safety_at(rest.position));
            safety.session_origin_pos.get_or_insert(rest.position);
        }
        if let Some(safety) = ledger.safety.get_mut(&req.joint) {
            safety.anchor_c0 = Some(anchor_c0);
        }
        let cached_pose = ledger
            .latest_reference
            .as_ref()
            .and_then(|(_, pose)| pose.as_ref());
        let rest_pose = pose
            .into_iter()
            .chain(cached_pose)
            .find(|pose| pose.matches(at))
            .cloned();
        let id = Arc::new(());
        let window = ProbeWindow {
            ledger: Arc::downgrade(&self.ledger),
            id: Arc::clone(&id),
        };
        ledger.finish_passive();
        ledger.probes_admitted += 1;
        ledger.probe_windows.push((at.seq, None));
        ledger.active = Some(ActiveProbe {
            id,
            joint: req.joint.clone(),
            epoch: ledger.epoch,
            start_seq: at.seq,
            last_seq: at.seq,
            breach: None,
            effort_change_max: 0.0,
            rest_pose,
        });
        Ok(Admission {
            window,
            joint: req.joint.clone(),
            unit: cage.unit,
            anchor_c0,
            outbound_target: target,
            delta: req.delta,
            speed,
            is_seat_leg,
            baseline: at.clone(),
            joint_boxes,
        })
    }

    pub fn record(
        &self,
        admission: Admission,
        outcome: ProbeOutcome,
        settled_out: Option<Sample>,
        settled_back: Option<Sample>,
    ) -> Result<ProbeRecord, DiscoveryRefusal> {
        if !Weak::ptr_eq(&Arc::downgrade(&self.ledger), &admission.window.ledger) {
            return Err(DiscoveryRefusal::WrongSession);
        }
        if matches!(outcome, ProbeOutcome::Restored) {
            for (frame, _) in [&settled_out, &settled_back].into_iter().flatten() {
                let _ = admission.watch(frame, admission.start_seq(), 0);
            }
        }
        let mut ledger = self.ledger();
        let Some(mut active) = ledger.close_window(&admission.window.id) else {
            return Err(DiscoveryRefusal::WrongSession);
        };
        if active.epoch == ledger.epoch {
            if let Some((_, Some(end))) = ledger.probe_windows.last_mut() {
                for (frame, _) in [&settled_out, &settled_back].into_iter().flatten() {
                    *end = (*end).max(frame.seq);
                }
            }
        }
        if let ProbeOutcome::AbortedEstopped { breach } = &outcome {
            active.breach.get_or_insert_with(|| breach.clone());
        }
        if let Some(breach) = &active.breach {
            for joint in [&admission.joint, &breach.joint] {
                ledger
                    .safety
                    .entry(joint.to_owned())
                    .or_insert_with(safety_unknown_origin)
                    .quarantined
                    .get_or_insert_with(|| breach.clone());
            }
        }
        let same_epoch = active.epoch == ledger.epoch;
        let outcome = if !same_epoch && matches!(outcome, ProbeOutcome::Restored) {
            ProbeOutcome::NotRestored {
                reason: "the observation epoch changed during the probe".to_owned(),
                residual: f64::NAN,
            }
        } else {
            outcome
        };
        let (record, excursion) =
            collect_record(&admission, outcome, &active, settled_out, settled_back);
        if same_epoch {
            if record.outcome == ProbeOutcome::Restored {
                if let Some(safety) = ledger.safety.get_mut(&admission.joint) {
                    safety.seated = true;
                }
            }
            ledger.records.push(record.clone());
            ledger.excursions.extend(excursion);
        }
        Ok(record)
    }
}

fn safety_at(position: f64) -> JointSafety {
    JointSafety {
        session_origin_pos: Some(position),
        anchor_c0: None,
        quarantined: None,
        seated: false,
    }
}

fn safety_unknown_origin() -> JointSafety {
    JointSafety {
        session_origin_pos: None,
        anchor_c0: None,
        quarantined: None,
        seated: false,
    }
}

fn track_frame(tracks: &mut BTreeMap<String, JointTrack>, frame: &JointFrame) {
    for (joint, reading) in &frame.joints {
        if reading.is_finite() {
            tracks
                .entry(joint.clone())
                .and_modify(|track| track.add(*reading))
                .or_insert_with(|| JointTrack::new(*reading));
        }
    }
}

fn declared_speed(
    declared: Option<&DeclaredJointSpec>,
    positions: [f64; 3],
    speed: f64,
) -> Result<f64, DiscoveryRefusal> {
    let Some(spec) = declared else {
        return Ok(speed);
    };
    if spec
        .lower
        .is_some_and(|x| !x.is_finite() || positions.iter().any(|q| *q < x))
        || spec
            .upper
            .is_some_and(|x| !x.is_finite() || positions.iter().any(|q| *q > x))
        || spec.speed_max.is_some_and(|x| !x.is_finite() || x <= 0.0)
    {
        return Err(DiscoveryRefusal::DeclaredLimits);
    }
    Ok(spec.speed_max.map_or(speed, |max| speed.min(max)))
}

fn still(
    at: &JointFrame,
    recent: &[JointFrame],
    joint_boxes: &BTreeMap<String, JointWatch>,
) -> bool {
    let mut bounds = BTreeMap::new();
    let mut previous = None;
    let mut older = false;
    for frame in recent.iter().chain([at]) {
        if frame.seq > at.seq || frame.observed_at_ns > at.observed_at_ns {
            return false;
        }
        if at.observed_at_ns - frame.observed_at_ns >= STALE_AFTER_NS {
            continue;
        }
        if frame.seq == at.seq && frame != at {
            return false;
        }
        if let Some((seq, stamp)) = previous {
            if seq > frame.seq
                || stamp > frame.observed_at_ns
                || (seq == frame.seq && frame.seq != at.seq)
            {
                return false;
            }
        }
        previous = Some((frame.seq, frame.observed_at_ns));
        older |= frame.seq < at.seq && frame.observed_at_ns < at.observed_at_ns;
        if !frame.joints.keys().eq(at.joints.keys())
            || !frame.idle_or_holding
            || frame.has_active_operation
            || frame.stop_latched
            || frame.stop_generation != at.stop_generation
        {
            return false;
        }
        for (joint, reading) in &frame.joints {
            let (position, speed) = joint_boxes[joint].unit.stillness();
            let (lo, hi) = bounds
                .entry(joint)
                .or_insert((reading.position, reading.position));
            *lo = lo.min(reading.position);
            *hi = hi.max(reading.position);
            if !reading.is_finite() || reading.velocity.abs() > speed || *hi - *lo > position {
                return false;
            }
        }
    }
    older
}

fn pose_excursion(
    joint: &str,
    from: &JointFrame,
    before: Option<&PoseSnapshot>,
    to: &JointFrame,
    after: Option<&PoseSnapshot>,
) -> Option<PoseExcursion> {
    let (before, after) = (before?.clone(), after?.clone());
    if !before.matches(from) || !after.matches(to) || before.frame != after.frame {
        return None;
    }
    Some(PoseExcursion {
        joint: joint.to_owned(),
        q_from: from.joints.get(joint)?.position,
        q_to: to.joints.get(joint)?.position,
        rest: from
            .joints
            .iter()
            .map(|(name, reading)| (name.clone(), reading.position))
            .collect(),
        from: before,
        to: after,
    })
}

fn collect_record(
    admission: &Admission,
    outcome: ProbeOutcome,
    active: &ActiveProbe,
    settled_out: Option<Sample>,
    settled_back: Option<Sample>,
) -> (ProbeRecord, Option<Excursion>) {
    let joint = &admission.joint;
    let rest = &admission.baseline;
    let eps = admission.unit.stillness().0;
    let reading = |sample: &Option<Sample>| {
        sample.as_ref().and_then(|(frame, _)| {
            (frame.seq > rest.seq
                && frame.observed_at_ns > rest.observed_at_ns
                && frame.stop_generation == rest.stop_generation
                && !frame.stop_latched
                && frame.idle_or_holding
                && !frame.has_active_operation
                && frame.joints.keys().eq(rest.joints.keys())
                && frame.joints.values().all(|r| r.is_finite()))
            .then(|| frame.joints.get(joint).copied())
            .flatten()
        })
    };
    let actual = reading(&settled_out)
        .zip(rest.joints.get(joint))
        .map(|(now, before)| now.position - before.position);
    let residual = reading(&settled_back).map(|now| now.position - admission.anchor_c0);
    let in_order =
        settled_out
            .as_ref()
            .zip(settled_back.as_ref())
            .is_some_and(|((out, _), (back, _))| {
                back.seq > out.seq && back.observed_at_ns > out.observed_at_ns
            });
    let outcome = if active.breach.is_some()
        && !matches!(outcome, ProbeOutcome::AbortedEstopped { .. })
    {
        ProbeOutcome::NotRestored {
            reason: "the probe breached its cage; emergency stop was not confirmed".to_owned(),
            residual: residual.unwrap_or(f64::NAN),
        }
    } else if matches!(outcome, ProbeOutcome::Restored)
        && !(in_order && actual.is_some() && residual.is_some_and(|r| r.abs() <= eps))
    {
        ProbeOutcome::NotRestored {
            reason: "a fresh return within the position tolerance was not established".to_owned(),
            residual: residual.unwrap_or(f64::NAN),
        }
    } else {
        outcome
    };
    let mut coupled = Vec::new();
    if let Some(((out, _), actual)) = settled_out.as_ref().zip(actual.filter(|dq| dq.abs() > eps)) {
        for (name, before) in &rest.joints {
            if name != joint {
                let threshold = admission.joint_boxes[name].unit.stillness().0;
                if let Some(reading) = out.joints.get(name) {
                    let displacement = reading.position - before.position;
                    if displacement.abs() > threshold {
                        coupled.push(CoupledMotion {
                            joint: name.clone(),
                            ratio: displacement / actual,
                        });
                    }
                }
            }
        }
    }
    let effort_change_max = [&settled_out, &settled_back]
        .into_iter()
        .flatten()
        .map(|(frame, _)| admission.effort_change(frame))
        .fold(active.effort_change_max, f64::max);
    let pose = if let Some((out, out_pose)) = &settled_out {
        pose_excursion(
            joint,
            rest,
            active.rest_pose.as_ref(),
            out,
            out_pose.as_ref(),
        )
        .or_else(|| {
            let (back, back_pose) = settled_back.as_ref()?;
            pose_excursion(joint, back, back_pose.as_ref(), out, out_pose.as_ref())
        })
    } else {
        None
    };
    let moved_bodies = pose
        .as_ref()
        .map(moved_bodies)
        .unwrap_or_default()
        .into_iter()
        .collect();
    let excursion = (outcome == ProbeOutcome::Restored
        && !admission.is_seat_leg
        && actual.is_some_and(|dq| dq.abs() > eps))
    .then_some(Excursion {
        joint: joint.clone(),
        layer: Layer::Probe,
        pose,
        displacement: actual.unwrap_or(0.0),
    });
    (
        ProbeRecord {
            joint: joint.clone(),
            unit: admission.unit,
            anchor_c0: admission.anchor_c0,
            outbound_target: admission.outbound_target,
            delta: admission.delta,
            speed: admission.speed,
            is_seat_leg: admission.is_seat_leg,
            outcome,
            breach: active.breach.clone(),
            rest_before: rest.clone(),
            settled_out,
            settled_back,
            coupled,
            moved_bodies,
            effort_change_max,
            residual,
        },
        excursion,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::discovery::{BreachKind, JointCage};

    pub(super) fn frame(seq: u64, main: f64, follower: f64) -> JointFrame {
        JointFrame {
            seq,
            observed_at_ns: seq * 50_000_000,
            idle_or_holding: true,
            has_active_operation: false,
            stop_latched: false,
            stop_generation: 7,
            joints: [
                ("drive".to_owned(), main),
                ("follower".to_owned(), follower),
            ]
            .into_iter()
            .map(|(name, position)| {
                (
                    name,
                    JointReading {
                        position,
                        velocity: 0.0,
                        effort: 0.0,
                    },
                )
            })
            .collect(),
        }
    }

    fn settings() -> DiscoverySettings {
        let mut settings = DiscoverySettings::default();
        settings.probe.joints = BTreeMap::from([
            ("drive".to_owned(), ProbeUnit::Rad.hard_ceiling()),
            (
                "follower".to_owned(),
                JointCage::new(ProbeUnit::Rad, 0.04, 0.12, 0.12, 0.12).unwrap(),
            ),
        ]);
        settings
    }

    fn request(delta: f64) -> ProbeRequest {
        ProbeRequest {
            joint: "drive".to_owned(),
            delta,
            speed: Some(0.10),
        }
    }

    #[test]
    fn requires_a_declared_unit_and_applies_the_tighter_declared_limits() {
        let at = frame(3, 0.0, 0.0);
        let rest = [frame(2, 0.0, 0.0)];
        let mut settings = settings();
        settings.probe.joints.remove("drive");
        settings
            .unit_defaults
            .insert(ProbeUnit::Metre, ProbeUnit::Metre.hard_ceiling());
        let discovery = Discovery::new(settings);
        assert_eq!(
            discovery
                .admit(&request(0.01), None, &at, &rest)
                .unwrap_err(),
            DiscoveryRefusal::MissingCage,
        );
        let declared = DeclaredReference {
            joints: BTreeMap::from([(
                "drive".to_owned(),
                DeclaredJointSpec {
                    name: "drive".to_owned(),
                    kind: "prismatic".to_owned(),
                    lower: Some(-0.01),
                    upper: Some(0.01),
                    speed_max: Some(0.02),
                },
            )]),
            ..DeclaredReference::default()
        };
        let req = |delta, speed| ProbeRequest {
            joint: "drive".to_owned(),
            delta,
            speed,
        };
        assert_eq!(
            discovery
                .admit(&req(0.011, None), Some(&declared), &at, &rest)
                .unwrap_err(),
            DiscoveryRefusal::DeclaredLimits,
        );
        assert_eq!(
            discovery
                .admit(&req(0.01, Some(0.03)), Some(&declared), &at, &rest)
                .unwrap_err(),
            DiscoveryRefusal::SpeedExceeded,
        );
        assert_eq!(
            discovery
                .admit(&req(0.005, None), Some(&declared), &at, &rest)
                .unwrap()
                .outbound_target(),
            ("drive".to_owned(), 0.005, 0.02),
        );
        let explicit = Discovery::new(self::settings());
        assert_eq!(
            explicit
                .admit(&req(0.005, None), Some(&declared), &at, &rest)
                .unwrap_err(),
            DiscoveryRefusal::UnitMismatch
        );
    }

    #[test]
    fn rejects_busy_latched_unstable_and_short_outbound_legs() {
        let discovery = Discovery::new(settings());
        let at = frame(3, 0.0, 0.0);
        let rest = [frame(2, 0.0, 0.0)];
        for (now, refusal) in [
            (
                JointFrame {
                    idle_or_holding: false,
                    ..at.clone()
                },
                DiscoveryRefusal::NotIdle,
            ),
            (
                JointFrame {
                    has_active_operation: true,
                    ..at.clone()
                },
                DiscoveryRefusal::NotIdle,
            ),
            (
                JointFrame {
                    stop_latched: true,
                    ..at.clone()
                },
                DiscoveryRefusal::StopLatched,
            ),
        ] {
            assert_eq!(
                discovery
                    .admit(&request(0.05), None, &now, &rest)
                    .unwrap_err(),
                refusal
            );
        }
        assert_eq!(
            discovery
                .admit(&request(0.05), None, &at, &[frame(2, 0.0, 0.005)])
                .unwrap_err(),
            DiscoveryRefusal::NotStill,
        );
        assert_eq!(
            discovery
                .admit(&request(0.05), None, &at, &[frame(0, 0.0, 0.0)])
                .unwrap_err(),
            DiscoveryRefusal::NotStill,
        );
        assert_eq!(
            discovery
                .admit(&request(0.01), None, &at, &rest)
                .unwrap_err(),
            DiscoveryRefusal::TooShort,
        );
        for delta in [0.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                discovery
                    .admit(&request(delta), None, &at, &rest)
                    .unwrap_err(),
                DiscoveryRefusal::InvalidDelta,
            );
        }
        let admission = discovery.admit(&request(0.05), None, &at, &rest).unwrap();
        assert_eq!(
            discovery
                .admit(&request(0.05), None, &at, &rest)
                .unwrap_err(),
            DiscoveryRefusal::Busy,
        );
        drop(admission);
        assert_eq!(discovery.phase(), Phase::Idle);
    }

    #[test]
    fn retains_exact_return_anchor_and_checks_real_step_and_session_travel() {
        let discovery = Discovery::new(settings());
        let at = frame(2, -0.0, 0.0);
        discovery.observe(&frame(1, -0.0, 0.0), None);
        let admission = discovery
            .admit(&request(0.05), None, &at, &[frame(1, -0.0, 0.0)])
            .unwrap();
        assert_eq!(admission.return_target().1.to_bits(), (-0.0_f64).to_bits());
        assert!(admission.is_seat_leg());
        let record = discovery
            .record(
                admission,
                ProbeOutcome::Restored,
                Some((frame(4, 0.05, 0.0), None)),
                Some((frame(6, -0.0, 0.0), None)),
            )
            .unwrap();
        assert_eq!(record.residual, Some(0.0));
        assert_eq!(record.outcome, ProbeOutcome::Restored);
        assert_eq!(
            discovery
                .admit(
                    &request(-0.14),
                    None,
                    &frame(8, 0.02, 0.0),
                    &[frame(7, 0.02, 0.0)]
                )
                .unwrap_err(),
            DiscoveryRefusal::StepExceeded,
        );
        let other = Discovery::new(settings());
        other.observe(&frame(1, 0.0, 0.0), None);
        assert_eq!(
            other
                .admit(
                    &request(0.05),
                    None,
                    &frame(4, 0.28, 0.0),
                    &[frame(3, 0.28, 0.0)]
                )
                .unwrap_err(),
            DiscoveryRefusal::TravelExceeded,
        );
    }

    #[test]
    fn breaches_quarantine_even_when_the_caller_drops_the_admission() {
        for (kind, joint, reading, silent) in [
            (BreachKind::EffortDelta, "follower", [0.0, 0.0, 0.121], 0),
            (BreachKind::BoxExceeded, "follower", [0.041, 0.0, 0.0], 0),
            (BreachKind::BoxExceeded, "drive", [0.076, 0.0, 0.0], 0),
            (BreachKind::Overspeed, "drive", [0.01, -0.201, 0.0], 0),
            (BreachKind::Stale, "drive", [0.0, 0.0, 0.0], STALE_AFTER_NS),
        ] {
            let discovery = Discovery::new(settings());
            let at = frame(2, 0.0, 0.0);
            let recent = [frame(1, 0.0, 0.0)];
            let admission = discovery.admit(&request(0.05), None, &at, &recent).unwrap();
            let mut now = frame(3, 0.0, 0.0);
            let [position, velocity, effort] = reading;
            now.joints.insert(
                joint.to_owned(),
                JointReading {
                    position,
                    velocity,
                    effort,
                },
            );
            let breach = admission.watch(&now, 2, silent).unwrap();
            assert_eq!(
                (breach.kind, breach.joint.as_str(), breach.observation_seq),
                (kind, joint, 3)
            );
            drop(admission);
            assert_eq!(discovery.phase(), Phase::Idle);
            assert_eq!(
                discovery
                    .admit(
                        &request(0.05),
                        None,
                        &frame(5, 0.0, 0.0),
                        &[frame(4, 0.0, 0.0)]
                    )
                    .unwrap_err(),
                DiscoveryRefusal::Quarantined,
            );
        }
    }

    #[test]
    fn in_box_follower_motion_is_evidence_and_probe_frames_stay_out_of_passive_stats() {
        let discovery = Discovery::new(settings());
        let at = frame(2, 0.0, 0.0);
        let recent = frame(1, 0.0, 0.0);
        discovery.observe(&recent, None);
        discovery.observe(&at, None);
        let admission = discovery
            .admit(&request(0.05), None, &at, &[recent])
            .unwrap();
        let out = frame(3, 0.05, 0.01);
        let back = frame(4, 0.0, 0.0);
        assert_eq!(admission.watch(&out, 2, 0), None);
        assert_eq!(admission.watch(&back, 3, 0), None);
        discovery.observe(&out, None);
        discovery.observe(&back, None);
        let record = discovery
            .record(
                admission,
                ProbeOutcome::Restored,
                Some((out.clone(), None)),
                Some((back, None)),
            )
            .unwrap();
        assert_eq!(record.coupled[0].joint, "follower");
        assert!((record.coupled[0].ratio - 0.2).abs() < 1e-12);
        discovery.observe(&frame(5, 0.0, 0.0), None);
        let passive = discovery.report(None, EvidenceView::Passive, false, false, "operator");
        let all = discovery.report(None, EvidenceView::All, false, false, "operator");
        assert_eq!(passive["joints"]["follower"]["stats"]["max_position"], 0.0);
        assert_eq!(all["joints"]["follower"]["stats"]["max_position"], 0.01);
        assert_eq!(all["observations"]["count"], 3);
        assert_eq!(all["probes"]["windows"], serde_json::json!([[2, 4]]));
    }

    #[test]
    fn coupling_uses_the_followers_position_tolerance_in_its_own_unit() {
        for (unit, expected_count) in [(ProbeUnit::Rad, 0), (ProbeUnit::Metre, 1)] {
            let mut settings = settings();
            settings
                .probe
                .joints
                .insert("follower".to_owned(), unit.hard_ceiling());
            let discovery = Discovery::new(settings);
            let admission = discovery
                .admit(
                    &request(0.05),
                    None,
                    &frame(2, 0.0, 0.0),
                    &[frame(1, 0.0, 0.0)],
                )
                .unwrap();
            let record = discovery
                .record(
                    admission,
                    ProbeOutcome::Restored,
                    Some((frame(3, 0.05, 0.001), None)),
                    Some((frame(4, 0.0, 0.0), None)),
                )
                .unwrap();
            assert_eq!(record.outcome, ProbeOutcome::Restored);
            assert_eq!(record.coupled.len(), expected_count, "{unit:?}");
        }
    }

    #[test]
    fn discontinuities_reset_observations_but_never_restore_an_active_token() {
        let discovery = Discovery::new(settings());
        discovery.observe(&frame(1, 0.0, 0.0), None);
        discovery.observe(&frame(3, 0.2, 0.0), None);
        assert_eq!(
            discovery.report(None, EvidenceView::Passive, false, false, "operator")["observations"]
                ["gaps"],
            1
        );
        let admission = discovery
            .admit(
                &request(0.05),
                None,
                &frame(4, 0.2, 0.0),
                &[frame(3, 0.2, 0.0)],
            )
            .unwrap();
        discovery.observe(&frame(0, 0.0, 0.0), None);
        assert!(matches!(discovery.phase(), Phase::Probing { .. }));
        assert_eq!(
            admission.watch(&frame(1, 0.0, 0.0), 4, 0).unwrap().kind,
            BreachKind::Stale
        );
        drop(admission);
        discovery.observe(&frame(2, 0.02, 0.0), None);
        discovery.observe(&frame(3, 0.04, 0.0), None);
        let report = discovery.report(None, EvidenceView::Passive, false, false, "operator");
        assert_eq!(report["observations"]["resets"], 1);
        assert_eq!(report["observations"]["count"], 2);
        assert_eq!(report["joints"]["drive"]["stats"]["max_position"], 0.04);
        assert!((report["joints"]["drive"]["noise_std"].as_f64().unwrap() - 0.01).abs() < 1e-12);
        assert_eq!(
            report["joints"]["drive"]["anchor_c0"],
            serde_json::Value::Null
        );
    }

    #[test]
    fn dropping_or_not_publishing_a_probe_does_not_complete_seating() {
        let discovery = Discovery::new(settings());
        let admission = discovery
            .admit(
                &request(0.05),
                None,
                &frame(2, 0.0, 0.0),
                &[frame(1, 0.0, 0.0)],
            )
            .unwrap();
        drop(admission);
        let admission = discovery
            .admit(
                &request(0.05),
                None,
                &frame(4, 0.0, 0.0),
                &[frame(3, 0.0, 0.0)],
            )
            .unwrap();
        assert!(admission.is_seat_leg());
        discovery
            .record(
                admission,
                ProbeOutcome::Unpublished {
                    reason: "no command sent".to_owned(),
                },
                None,
                None,
            )
            .unwrap();
        let admission = discovery
            .admit(
                &request(0.05),
                None,
                &frame(6, 0.0, 0.0),
                &[frame(5, 0.0, 0.0)],
            )
            .unwrap();
        assert!(admission.is_seat_leg());
        let breach = admission.watch(&frame(7, 0.08, 0.0), 6, 0).unwrap();
        assert_eq!(
            admission.watch(&frame(8, 0.0, 0.0), 7, 0),
            Some(breach.clone())
        );
        let record = discovery
            .record(
                admission,
                ProbeOutcome::AbortedEstopped {
                    breach: breach.clone(),
                },
                None,
                None,
            )
            .unwrap();
        assert_eq!(record.outcome, ProbeOutcome::AbortedEstopped { breach });
        assert_eq!(discovery.phase(), Phase::Idle);
    }

    #[test]
    fn bystander_outside_declared_limits_is_refused_at_admission() {
        let discovery = Discovery::new(settings());
        let declared = DeclaredReference {
            joints: BTreeMap::from([
                (
                    "drive".to_owned(),
                    DeclaredJointSpec {
                        name: "drive".to_owned(),
                        kind: "revolute".to_owned(),
                        lower: Some(-1.0),
                        upper: Some(1.0),
                        speed_max: Some(1.0),
                    },
                ),
                (
                    "follower".to_owned(),
                    DeclaredJointSpec {
                        name: "follower".to_owned(),
                        kind: "revolute".to_owned(),
                        lower: Some(0.0),
                        upper: Some(1.0),
                        speed_max: Some(1.0),
                    },
                ),
            ]),
            ..DeclaredReference::default()
        };
        let earlier = frame(1, 0.0, -0.0003);
        let at = frame(2, 0.0, -0.0003);
        assert_eq!(
            discovery
                .admit(&request(0.05), Some(&declared), &at, &[earlier])
                .unwrap_err(),
            DiscoveryRefusal::DeclaredLimits,
        );
        assert_eq!(discovery.phase(), Phase::Idle);
        assert_eq!(discovery.probe_counts().0, 0);
        // Once the bystander is back inside its declared limits, admission succeeds
        // with no spurious quarantine from the prior refusal.
        let ok_earlier = frame(3, 0.0, 0.0);
        let ok_at = frame(4, 0.0, 0.0);
        let admission = discovery
            .admit(&request(0.05), Some(&declared), &ok_at, &[ok_earlier])
            .unwrap();
        drop(admission);
    }

    #[test]
    fn new_joint_quarantined_during_breach_does_not_fabricate_zero_origin() {
        let discovery = Discovery::new(settings());
        let earlier = frame(1, 0.0, 0.0);
        let at = frame(2, 0.0, 0.0);
        discovery.observe(&earlier, None);
        discovery.observe(&at, None);
        let admission = discovery
            .admit(&request(0.05), None, &at, &[earlier])
            .unwrap();
        let mut unexpected = frame(3, 0.02, 0.0);
        unexpected.joints.insert(
            "phantom".to_owned(),
            JointReading {
                position: 1.2,
                velocity: 0.0,
                effort: 0.0,
            },
        );
        let breach = admission.watch(&unexpected, 2, 0).unwrap();
        assert_eq!(breach.joint, "phantom");
        assert_eq!(breach.kind, BreachKind::Stale);
        discovery
            .record(
                admission,
                ProbeOutcome::AbortedEstopped { breach },
                None,
                None,
            )
            .unwrap();
        {
            let ledger = discovery.ledger();
            let safety = &ledger.safety["phantom"];
            assert_eq!(safety.session_origin_pos, None);
            assert!(safety.quarantined.is_some());
        }
        // A non-finite passive reading leaves session_origin_pos unset.
        let mut nan_frame = frame(4, 0.02, 0.0);
        nan_frame.joints.insert(
            "phantom".to_owned(),
            JointReading {
                position: f64::NAN,
                velocity: 0.0,
                effort: 0.0,
            },
        );
        discovery.observe(&nan_frame, None);
        assert_eq!(
            discovery.ledger().safety["phantom"].session_origin_pos,
            None
        );
        // First real passive reading populates the true origin instead of a fabricated 0.0.
        let mut passive = frame(5, 0.02, 0.0);
        passive.joints.insert(
            "phantom".to_owned(),
            JointReading {
                position: 1.2,
                velocity: 0.0,
                effort: 0.0,
            },
        );
        discovery.observe(&passive, None);
        let report = discovery.report(None, EvidenceView::Passive, false, false, "operator");
        assert_eq!(report["joints"]["phantom"]["session_origin_pos"], 1.2);
        assert_eq!(report["joints"]["phantom"]["quarantined"]["kind"], "stale");
    }
}
