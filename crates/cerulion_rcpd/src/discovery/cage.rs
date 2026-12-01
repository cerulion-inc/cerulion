// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use thiserror::Error;

use super::evidence::ProbeWindow;
use super::{DeclaredJointSpec, JointFrame};

pub const MAX_SETTLE_MS: u64 = 2000;
pub const DEFAULT_SETTLE_MS: u64 = 250;
pub const MAX_PROBES_CEILING: u32 = 256;
pub const DEFAULT_MAX_PROBES: u32 = 64;
pub const OBS_PERIOD_MS: u64 = 50;
pub const STALE_AFTER_NS: u64 = 150_000_000;
const MIN_OBS_PERIODS: u32 = 5;
const MAX_OBS_PERIODS: u32 = 100;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProbeUnit {
    Rad,
    Metre,
}

impl ProbeUnit {
    pub fn from_urdf_kind(kind: &str) -> Option<Self> {
        match kind {
            "revolute" | "continuous" => Some(Self::Rad),
            "prismatic" => Some(Self::Metre),
            _ => None,
        }
    }

    pub fn hard_ceiling(self) -> JointCage {
        match self {
            Self::Rad => JointCage {
                unit: self,
                max_step: 0.15,
                max_speed: 0.25,
                max_effort_delta: 10.0,
                max_travel: 0.30,
            },
            Self::Metre => JointCage {
                unit: self,
                max_step: 0.015,
                max_speed: 0.05,
                max_effort_delta: 15.0,
                max_travel: 0.03,
            },
        }
    }

    pub(crate) fn stillness(self) -> (f64, f64) {
        match self {
            Self::Rad => (0.002, 0.01),
            Self::Metre => (0.0002, 0.001),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointCage {
    pub unit: ProbeUnit,
    pub max_step: f64,
    pub max_speed: f64,
    pub max_effort_delta: f64,
    pub max_travel: f64,
}

impl JointCage {
    pub fn new(
        unit: ProbeUnit,
        max_step: f64,
        max_speed: f64,
        max_effort_delta: f64,
        max_travel: f64,
    ) -> Result<Self, String> {
        let cage = Self {
            unit,
            max_step,
            max_speed,
            max_effort_delta,
            max_travel,
        };
        cage.validate()?;
        Ok(cage)
    }

    pub fn validate(&self) -> Result<(), String> {
        let cap = self.unit.hard_ceiling();
        for (field, value, limit) in [
            ("max_step", self.max_step, cap.max_step),
            ("max_speed", self.max_speed, cap.max_speed),
            (
                "max_effort_delta",
                self.max_effort_delta,
                cap.max_effort_delta,
            ),
            ("max_travel", self.max_travel, cap.max_travel),
        ] {
            if !(value.is_finite() && value > 0.0 && value <= limit) {
                return Err(format!(
                    "{field} must be finite, positive, and at most {limit}"
                ));
            }
        }
        if self.max_step > self.max_travel {
            return Err("max_step cannot exceed max_travel".to_owned());
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ProbeCage {
    pub joints: BTreeMap<String, JointCage>,
    pub settle_ms: u64,
    pub max_probes: u32,
    pub min_obs_periods: u32,
}

impl Default for ProbeCage {
    fn default() -> Self {
        Self {
            joints: BTreeMap::new(),
            settle_ms: DEFAULT_SETTLE_MS,
            max_probes: DEFAULT_MAX_PROBES,
            min_obs_periods: MIN_OBS_PERIODS,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DiscoverySettings {
    pub probe: ProbeCage,
    pub unit_defaults: BTreeMap<ProbeUnit, JointCage>,
}

impl DiscoverySettings {
    pub fn validate(&self) -> Result<(), String> {
        if !(1..=MAX_SETTLE_MS).contains(&self.probe.settle_ms) {
            return Err(format!(
                "settle_ms must lie in 1..={MAX_SETTLE_MS} (compiled ceiling)"
            ));
        }
        if self.probe.max_probes > MAX_PROBES_CEILING {
            return Err("max_probes exceeds the compiled ceiling".to_owned());
        }
        if !(MIN_OBS_PERIODS..=MAX_OBS_PERIODS).contains(&self.probe.min_obs_periods) {
            return Err(format!(
                "min_obs_periods must lie in {MIN_OBS_PERIODS}..={MAX_OBS_PERIODS}"
            ));
        }
        for (name, cage) in &self.probe.joints {
            cage.validate()
                .map_err(|reason| format!("{name}: {reason}"))?;
        }
        for (unit, cage) in &self.unit_defaults {
            if *unit != cage.unit {
                return Err("unit default key and cage unit differ".to_owned());
            }
            cage.validate()?;
        }
        Ok(())
    }

    pub(super) fn cage_for(
        &self,
        name: &str,
        declared: Option<&DeclaredJointSpec>,
    ) -> Result<Option<JointCage>, DiscoveryRefusal> {
        let declared_unit = declared
            .map(|spec| {
                ProbeUnit::from_urdf_kind(&spec.kind).ok_or(DiscoveryRefusal::DeclaredLimits)
            })
            .transpose()?;
        if let Some(cage) = self.probe.joints.get(name) {
            if declared_unit.is_some_and(|unit| unit != cage.unit) {
                return Err(DiscoveryRefusal::UnitMismatch);
            }
            return Ok(Some(*cage));
        }
        Ok(declared.zip(declared_unit).and_then(|(spec, unit)| {
            let speed = spec.speed_max.filter(|v| v.is_finite() && *v > 0.0)?;
            let mut cage = *self.unit_defaults.get(&unit)?;
            if spec.kind != "continuous" {
                let (lower, upper) = (spec.lower?, spec.upper?);
                let span = upper - lower;
                if !span.is_finite() || span <= 0.0 {
                    return None;
                }
                cage.max_step = cage.max_step.min(span);
                cage.max_travel = cage.max_travel.min(span);
            }
            cage.max_speed = cage.max_speed.min(speed);
            Some(cage)
        }))
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProbeRequest {
    pub joint: String,
    pub delta: f64,
    pub speed: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BreachKind {
    EffortDelta,
    BoxExceeded,
    Overspeed,
    Stale,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Breach {
    pub kind: BreachKind,
    pub joint: String,
    pub value: f64,
    pub limit: f64,
    pub observation_seq: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub enum DiscoveryRefusal {
    #[error("a probe is already active")]
    Busy,
    #[error("probe admission requires idle or holding with no active operation")]
    NotIdle,
    #[error("the stop latch is engaged")]
    StopLatched,
    #[error("joint was not observed")]
    UnknownJoint,
    #[error("joint is quarantined after a probe breach")]
    Quarantined,
    #[error("probe budget exhausted")]
    BudgetExhausted,
    #[error("probe delta must be finite and nonzero")]
    InvalidDelta,
    #[error("joint has no unit-specific cage")]
    MissingCage,
    #[error("joint cage unit differs from the declared joint kind")]
    UnitMismatch,
    #[error("invalid probe settings")]
    InvalidSettings,
    #[error("probe step exceeds the joint cage")]
    StepExceeded,
    #[error("probe speed is outside the joint cage or declared limit")]
    SpeedExceeded,
    #[error("probe target exceeds the session travel cage")]
    TravelExceeded,
    #[error("probe does not meet declared joint limits")]
    DeclaredLimits,
    #[error("recent observations do not establish stillness")]
    NotStill,
    #[error("the outbound leg is too short for observation")]
    TooShort,
    #[error("observation predates the current ledger")]
    OldObservation,
    #[error("the admission belongs to a different discovery session")]
    WrongSession,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct JointWatch {
    pub unit: ProbeUnit,
    pub bounds: (f64, f64),
    pub max_effort_delta: f64,
    pub max_speed: f64,
}

#[derive(Debug)]
#[must_use]
pub struct Admission {
    pub(super) window: ProbeWindow,
    pub(super) joint: String,
    pub(super) unit: ProbeUnit,
    pub(super) anchor_c0: f64,
    pub(super) outbound_target: f64,
    pub(super) delta: f64,
    pub(super) speed: f64,
    pub(super) is_seat_leg: bool,
    pub(super) baseline: JointFrame,
    pub(super) joint_boxes: BTreeMap<String, JointWatch>,
}

impl Admission {
    pub fn joint(&self) -> &str {
        &self.joint
    }

    pub fn unit(&self) -> ProbeUnit {
        self.unit
    }

    pub fn anchor_c0(&self) -> f64 {
        self.anchor_c0
    }

    pub fn outbound_target(&self) -> (String, f64, f64) {
        (self.joint.clone(), self.outbound_target, self.speed)
    }

    pub fn return_target(&self) -> (String, f64, f64) {
        (self.joint.clone(), self.anchor_c0, self.speed)
    }

    pub fn is_seat_leg(&self) -> bool {
        self.is_seat_leg
    }

    pub fn start_seq(&self) -> u64 {
        self.baseline.seq
    }

    pub fn start_stamp_ns(&self) -> u64 {
        self.baseline.observed_at_ns
    }

    pub(crate) fn note_breach(&self, breach: &Breach) {
        self.window.note_breach(&self.joint, breach);
    }

    pub(super) fn effort_change(&self, now: &JointFrame) -> f64 {
        self.baseline
            .joints
            .iter()
            .filter_map(|(joint, before)| {
                now.joints
                    .get(joint)
                    .map(|reading| (reading.effort - before.effort).abs())
            })
            .filter(|change| change.is_finite())
            .fold(0.0, f64::max)
    }

    pub fn watch(&self, now: &JointFrame, prev_seq: u64, silent_ns: u64) -> Option<Breach> {
        let (current_epoch, prior_breach) = self
            .window
            .note_observation(now.seq, self.effort_change(now));
        if prior_breach.is_some() {
            return prior_breach;
        }
        let make = |kind, joint: &str, value, limit| {
            let breach = Breach {
                kind,
                joint: joint.to_owned(),
                value,
                limit,
                observation_seq: now.seq,
            };
            self.note_breach(&breach);
            breach
        };
        let stale = |joint| {
            make(
                BreachKind::Stale,
                joint,
                silent_ns as f64,
                STALE_AFTER_NS as f64,
            )
        };
        if !current_epoch
            || silent_ns >= STALE_AFTER_NS
            || now.seq < prev_seq.max(self.start_seq())
            || now.observed_at_ns < self.start_stamp_ns()
            || now.stop_latched
            || now.stop_generation != self.baseline.stop_generation
        {
            return Some(stale(&self.joint));
        }
        for (joint, watch) in &self.joint_boxes {
            let (Some(before), Some(reading)) =
                (self.baseline.joints.get(joint), now.joints.get(joint))
            else {
                return Some(stale(joint));
            };
            if !reading.is_finite() {
                return Some(stale(joint));
            }
            let effort = (reading.effort - before.effort).abs();
            if effort > watch.max_effort_delta {
                return Some(make(
                    BreachKind::EffortDelta,
                    joint,
                    effort,
                    watch.max_effort_delta,
                ));
            }
            let (lower, upper) = watch.bounds;
            if reading.position < lower || reading.position > upper {
                let limit = if reading.position < lower {
                    lower
                } else {
                    upper
                };
                return Some(make(
                    BreachKind::BoxExceeded,
                    joint,
                    reading.position,
                    limit,
                ));
            }
            if reading.velocity.abs() > watch.max_speed {
                return Some(make(
                    BreachKind::Overspeed,
                    joint,
                    reading.velocity.abs(),
                    watch.max_speed,
                ));
            }
        }
        if let Some(joint) = now
            .joints
            .keys()
            .find(|joint| !self.joint_boxes.contains_key(*joint))
        {
            return Some(stale(joint));
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_cage_tightens_only_within_its_own_unit() {
        assert!(JointCage::new(ProbeUnit::Rad, 0.15, 0.25, 10.0, 0.30).is_ok());
        assert!(JointCage::new(ProbeUnit::Metre, 0.015, 0.05, 15.0, 0.03).is_ok());
        assert!(JointCage::new(ProbeUnit::Rad, 0.05, 0.1, 0.5, 0.09).is_ok());
        for (step, speed, effort, travel) in [
            (0.016, 0.05, 15.0, 0.03),
            (0.01, 0.051, 15.0, 0.03),
            (0.01, 0.05, 15.1, 0.03),
            (0.01, 0.05, 15.0, 0.031),
            (0.015, 0.05, 15.0, 0.012),
            (f64::NAN, 0.05, 15.0, 0.03),
            (0.01, f64::INFINITY, 15.0, 0.03),
            (0.01, 0.05, -0.0, 0.03),
        ] {
            assert!(JointCage::new(ProbeUnit::Metre, step, speed, effort, travel).is_err());
        }
        assert!(JointCage::new(ProbeUnit::Rad, 0.10, 0.20, 10.1, 0.20).is_err());
        assert!(serde_yaml::from_str::<JointCage>(
            "{max_step: 0.01, max_speed: 0.05, max_effort_delta: 0.5, max_travel: 0.03}",
        )
        .is_err());
    }
}
