// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use super::evidence::{JointTrack, Ledger};
use super::screw::{
    compose, dot, moved_bodies, mul, norm, rotate, spatial_motion, sub, unit, IDENTITY,
};
use super::{
    emit_drafts, fit_screw_from_excursions, infer_chain, ChainInference, Discovery, EvidenceView,
    FittedScrew, Layer, PoseExcursion, ProbeOutcome, Rigid3,
};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DeclaredJointSpec {
    pub name: String,
    pub kind: String,
    pub lower: Option<f64>,
    pub upper: Option<f64>,
    pub speed_max: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DeclaredScrewSpec {
    pub name: String,
    pub kind: String,
    pub parent_joint: Option<String>,
    /// The signed axis at zero encoder positions, in the declared root frame.
    pub axis_root: [f64; 3],
    pub point_root: [f64; 3],
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DeclaredReference {
    pub status: String,
    #[serde(default)]
    pub root_frame: String,
    pub joints: BTreeMap<String, DeclaredJointSpec>,
    pub screws: BTreeMap<String, DeclaredScrewSpec>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Difference {
    ObservedJointNotInBody {
        joint: String,
    },
    BodyJointNotObserved {
        joint: String,
    },
    ObservedOutsideLimits {
        joint: String,
        observed_min: f64,
        observed_max: f64,
        declared_min: Option<f64>,
        declared_max: Option<f64>,
    },
    KindMismatch {
        joint: String,
        observed: String,
        declared: String,
    },
    AxisSignFlipped {
        joint: String,
        angle_deg: f64,
    },
    AxisDrift {
        joint: String,
        angle_deg: f64,
    },
    AnchorOffset {
        joint: String,
        offset_m: f64,
    },
    CoupledJoints {
        joint: String,
        follower: String,
        ratio: f64,
    },
    CommandSignFlipped {
        joint: String,
        command_delta: f64,
        observed_delta: f64,
    },
    Unresponsive {
        joint: String,
        command_delta: f64,
        observed_delta: f64,
    },
    ReturnDrift {
        joint: String,
        residual: f64,
    },
    ChainOrderMismatch {
        joint: String,
        observed_parent: Option<String>,
        declared_parent: Option<String>,
    },
    IdentityUnverified,
}

macro_rules! coverage {
    ($($field:ident),+ $(,)?) => {
        #[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
        pub struct CoverageMetrics { $(pub $field: usize,)+ }

        #[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
        pub struct CoverageDelta { $(pub $field: i64,)+ }

        impl CoverageMetrics {
            pub fn delta_from(&self, baseline: &Self) -> CoverageDelta {
                CoverageDelta { $($field: self.$field as i64 - baseline.$field as i64,)+ }
            }
        }
    };
}

coverage!(
    observed_joints,
    joints_with_excursions,
    pose_excursions,
    joints_with_kind,
    joints_with_axis,
    joints_with_resolved_parent,
    moved_bodies,
);

struct Inference {
    tracks: BTreeMap<String, JointTrack>,
    screws: BTreeMap<String, FittedScrew>,
    chain: ChainInference,
    coverage: CoverageMetrics,
}

#[derive(Serialize)]
struct MissingComparison<'a> {
    joint: &'a str,
    fact: &'static str,
    reason: &'static str,
}

impl Inference {
    fn fold(ledger: &Ledger, view: EvidenceView) -> Self {
        let tracks = ledger.tracks_for(view);
        let mut with_excursions = BTreeSet::new();
        let mut poses = BTreeMap::<&str, Vec<&PoseExcursion>>::new();
        for excursion in ledger.excursions() {
            if view == EvidenceView::Passive && excursion.layer == Layer::Probe {
                continue;
            }
            with_excursions.insert(excursion.joint.as_str());
            if let Some(pose) = &excursion.pose {
                poses.entry(&excursion.joint).or_default().push(pose);
            }
        }
        let mut screws = BTreeMap::new();
        let mut moves = BTreeMap::new();
        for (joint, joint_poses) in &poses {
            if let Some(fit) = fit_screw_from_excursions(joint_poses) {
                let bodies: BTreeSet<_> = joint_poses
                    .iter()
                    .copied()
                    .filter(|p| {
                        p.from.frame == fit.frame
                            && fit.rest.keys().eq(p.rest.keys())
                            && p.rest.iter().all(|(name, q)| {
                                name == joint
                                    || fit.rest.get(name).is_some_and(|r| (r - q).abs() <= 0.01)
                            })
                    })
                    .flat_map(moved_bodies)
                    .collect();
                moves.insert((*joint).to_owned(), bodies);
                screws.insert((*joint).to_owned(), fit);
            }
        }
        let chain = infer_chain(&moves);
        let coverage = CoverageMetrics {
            observed_joints: tracks.len(),
            joints_with_excursions: with_excursions.len(),
            pose_excursions: poses.values().map(Vec::len).sum(),
            joints_with_kind: screws.len(),
            joints_with_axis: screws.len(),
            joints_with_resolved_parent: chain
                .parents
                .iter()
                .filter(|(joint, parent)| parent.is_some() && !chain.ambiguous.contains(*joint))
                .count(),
            moved_bodies: moves.values().flatten().collect::<BTreeSet<_>>().len(),
        };
        Self {
            tracks,
            screws,
            chain,
            coverage,
        }
    }

    fn compare(
        &self,
        declared: Option<&DeclaredReference>,
    ) -> (Vec<Difference>, Vec<MissingComparison<'_>>) {
        let mut differences = Vec::new();
        let mut missing = Vec::new();
        if let Some(declared) = declared {
            for (joint, track) in &self.tracks {
                if let Some(spec) = declared.joints.get(joint) {
                    if spec.lower.is_some_and(|lo| track.min_position < lo)
                        || spec.upper.is_some_and(|hi| track.max_position > hi)
                    {
                        differences.push(Difference::ObservedOutsideLimits {
                            joint: joint.clone(),
                            observed_min: track.min_position,
                            observed_max: track.max_position,
                            declared_min: spec.lower,
                            declared_max: spec.upper,
                        });
                    }
                } else {
                    differences.push(Difference::ObservedJointNotInBody {
                        joint: joint.clone(),
                    });
                }
            }
            for joint in declared
                .joints
                .keys()
                .filter(|name| !self.tracks.contains_key(*name))
            {
                differences.push(Difference::BodyJointNotObserved {
                    joint: joint.clone(),
                });
            }
            for (joint, fit) in &self.screws {
                let geometry = declared.screws.get(joint);
                let kind = declared
                    .joints
                    .get(joint)
                    .map(|spec| spec.kind.as_str())
                    .or_else(|| geometry.map(|spec| spec.kind.as_str()));
                if let Some(kind) = kind {
                    let observed = fit.kind.urdf();
                    if observed != kind && !(observed == "revolute" && kind == "continuous") {
                        differences.push(Difference::KindMismatch {
                            joint: joint.clone(),
                            observed: observed.to_owned(),
                            declared: kind.to_owned(),
                        });
                    }
                }
                if let Some(spec) = geometry {
                    if !declared.root_frame.is_empty() && fit.frame != declared.root_frame {
                        missing.push(MissingComparison {
                            joint,
                            fact: "declared_screw_comparison",
                            reason: "pose_frame_differs_from_root",
                        });
                    } else if let Some(at_rest) =
                        declared_at_rest(spec, &declared.screws, &fit.rest)
                    {
                        compare_screw(&mut differences, joint, fit, &at_rest);
                    }
                    if let Some(parent) = self.chain.parents.get(joint) {
                        let declared_parent_observed = spec.parent_joint.as_ref().is_none_or(|p| {
                            self.chain.parents.contains_key(p) && !self.chain.ambiguous.contains(p)
                        });
                        if *parent != spec.parent_joint
                            && declared_parent_observed
                            && !self.chain.ambiguous.contains(joint)
                        {
                            differences.push(Difference::ChainOrderMismatch {
                                joint: joint.clone(),
                                observed_parent: parent.clone(),
                                declared_parent: spec.parent_joint.clone(),
                            });
                        }
                    }
                }
            }
        }
        (differences, missing)
    }
}

fn declared_at_rest(
    spec: &DeclaredScrewSpec,
    screws: &BTreeMap<String, DeclaredScrewSpec>,
    rest: &BTreeMap<String, f64>,
) -> Option<DeclaredScrewSpec> {
    let mut next = spec.parent_joint.as_deref();
    let mut ancestors = Vec::new();
    let mut seen = BTreeSet::new();
    while let Some(parent) = next {
        if !seen.insert(parent) {
            return None;
        }
        let joint = screws.get(parent)?;
        let q = *rest.get(parent)?;
        if !q.is_finite() {
            return None;
        }
        let point = match joint.kind.as_str() {
            "prismatic" => None,
            "revolute" | "continuous" => Some(joint.point_root),
            _ => return None,
        };
        ancestors.push(spatial_motion(unit(joint.axis_root)?, point, q));
        next = joint.parent_joint.as_deref();
    }
    let transform = ancestors.into_iter().rev().fold(IDENTITY, compose);
    Some(DeclaredScrewSpec {
        axis_root: rotate(transform.q, spec.axis_root),
        point_root: compose(
            transform,
            Rigid3 {
                p: spec.point_root,
                ..IDENTITY
            },
        )
        .p,
        ..spec.clone()
    })
}

fn compare_screw(
    differences: &mut Vec<Difference>,
    joint: &str,
    fit: &FittedScrew,
    spec: &DeclaredScrewSpec,
) {
    let Some(axis) = unit(spec.axis_root) else {
        return;
    };
    let angle_deg = dot(axis, fit.axis).clamp(-1.0, 1.0).acos().to_degrees();
    if angle_deg > 165.0 {
        differences.push(Difference::AxisSignFlipped {
            joint: joint.to_owned(),
            angle_deg,
        });
    } else if angle_deg > 10.0 {
        differences.push(Difference::AxisDrift {
            joint: joint.to_owned(),
            angle_deg,
        });
    }
    if let Some(point) = fit.point {
        let diff = sub(point, spec.point_root);
        let distance = norm(sub(diff, mul(axis, dot(diff, axis))));
        if distance.is_finite() && distance > 0.005 {
            differences.push(Difference::AnchorOffset {
                joint: joint.to_owned(),
                offset_m: distance,
            });
        }
    }
}

fn probe_differences(ledger: &Ledger) -> Vec<Difference> {
    let mut differences = Vec::new();
    let mut coupling = BTreeMap::new();
    for record in &ledger.records {
        for motion in &record.coupled {
            coupling.insert((record.joint.as_str(), motion.joint.as_str()), motion.ratio);
        }
        if let Some(residual) = record
            .residual
            .filter(|r| r.abs() > record.unit.stillness().0)
        {
            differences.push(Difference::ReturnDrift {
                joint: record.joint.clone(),
                residual,
            });
        }
        if record.is_seat_leg || record.outcome != ProbeOutcome::Restored {
            continue;
        }
        let Some(before) = record.rest_before.joints.get(&record.joint) else {
            continue;
        };
        let Some(after) = record
            .settled_out
            .as_ref()
            .and_then(|(frame, _)| frame.joints.get(&record.joint))
        else {
            continue;
        };
        let command_delta = record.outbound_target - before.position;
        let observed_delta = after.position - before.position;
        if observed_delta.abs() <= record.unit.stillness().0.min(command_delta.abs() * 0.1) {
            differences.push(Difference::Unresponsive {
                joint: record.joint.clone(),
                command_delta,
                observed_delta,
            });
        } else if observed_delta.is_sign_positive() != command_delta.is_sign_positive() {
            differences.push(Difference::CommandSignFlipped {
                joint: record.joint.clone(),
                command_delta,
                observed_delta,
            });
        }
    }
    differences.extend(coupling.into_iter().map(|((joint, follower), ratio)| {
        Difference::CoupledJoints {
            joint: joint.to_owned(),
            follower: follower.to_owned(),
            ratio,
        }
    }));
    differences
}

impl Discovery {
    pub fn report(
        &self,
        declared: Option<&DeclaredReference>,
        view: EvidenceView,
        include_draft: bool,
        estopped: bool,
        estop_clear_policy: &'static str,
    ) -> Value {
        let ledger = self.ledger().clone();
        let passive = Inference::fold(&ledger, EvidenceView::Passive);
        let all = Inference::fold(&ledger, EvidenceView::All);
        let selected = match view {
            EvidenceView::Passive => &passive,
            EvidenceView::All => &all,
        };
        let (mut differences, missing) = selected.compare(declared);
        if view == EvidenceView::All {
            differences.extend(probe_differences(&ledger));
        }
        differences.push(Difference::IdentityUnverified);
        let joints: BTreeMap<_, _> = selected
            .tracks
            .iter()
            .map(|(name, track)| {
                let safety = ledger.safety.get(name);
                (
                    name,
                    json!({
                        "stats": track, "noise_std": track.noise_std(),
                        "session_origin_pos": safety.and_then(|s| s.session_origin_pos),
                        "anchor_c0": safety.and_then(|s| s.anchor_c0),
                        "quarantined": safety.and_then(|s| s.quarantined.as_ref()),
                        "screw": selected.screws.get(name),
                    }),
                )
            })
            .collect();
        let draft = include_draft.then(|| {
            let q_ref = ledger.latest_reference.as_ref().map_or_else(
                || {
                    selected.screws.values().next().map_or_else(
                        || {
                            selected
                                .tracks
                                .iter()
                                .map(|(j, t)| (j.clone(), t.last_position))
                                .collect()
                        },
                        |fit| fit.rest.clone(),
                    )
                },
                |(frame, _)| {
                    frame
                        .joints
                        .iter()
                        .map(|(j, r)| (j.clone(), r.position))
                        .collect()
                },
            );
            emit_drafts(
                &selected.chain,
                &selected.screws,
                &q_ref,
                &selected.tracks.keys().cloned().collect::<Vec<_>>(),
            )
        });
        let probes = if view == EvidenceView::All {
            ledger.records.as_slice()
        } else {
            &[]
        };
        json!({
            "schema": "rcp.discovery/1",
            "view": view, "phase": ledger.phase(),
            "estopped": estopped, "estop_clear_policy": estop_clear_policy,
            "declared_status": declared.map(|d| &d.status),
            "observations": {
                "epoch": ledger.epoch, "resets": ledger.resets, "gaps": ledger.gaps,
                "count": ledger.observations_count, "first_seq": ledger.first_seq, "last_seq": ledger.last_seq,
            },
            "joints": joints, "chain": selected.chain, "differences": differences, "missing": missing,
            "probes": { "admitted": ledger.probes_admitted, "windows": ledger.probe_windows, "records": probes },
            "draft": draft,
            "comparison": {
                "passive_only": passive.coverage, "with_probes": all.coverage,
                "delta": all.coverage.delta_from(&passive.coverage),
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::discovery::{
        DiscoverySettings, JointFrame, JointReading, PoseSnapshot, ProbeRequest, ProbeUnit, Rigid3,
    };

    fn frame(seq: u64, q: f64) -> JointFrame {
        JointFrame {
            seq,
            observed_at_ns: seq * 50_000_000,
            idle_or_holding: true,
            has_active_operation: false,
            stop_latched: false,
            stop_generation: 0,
            joints: BTreeMap::from([(
                "yaw".to_owned(),
                JointReading {
                    position: q,
                    velocity: 0.0,
                    effort: 0.0,
                },
            )]),
        }
    }

    fn pose(frame: &JointFrame) -> PoseSnapshot {
        let q = frame.joints["yaw"].position;
        PoseSnapshot {
            seq: frame.seq,
            observed_at_ns: frame.observed_at_ns,
            frame: "root".to_owned(),
            bodies: BTreeMap::from([(
                "tip".to_owned(),
                Rigid3 {
                    p: [0.5 * q.cos(), 0.5 * q.sin(), 0.0],
                    q: [(0.5 * q).cos(), 0.0, 0.0, (0.5 * q).sin()],
                },
            )]),
        }
    }

    fn fold() -> Discovery {
        let mut settings = DiscoverySettings::default();
        settings
            .probe
            .joints
            .insert("yaw".to_owned(), ProbeUnit::Rad.hard_ceiling());
        let discovery = Discovery::new(settings);
        let req = ProbeRequest {
            joint: "yaw".to_owned(),
            delta: 0.05,
            speed: Some(0.1),
        };
        for (start, outbound) in [(1, 0.05), (5, -0.05)] {
            let earlier = frame(start, 0.0);
            discovery.observe(&earlier, Some(&pose(&earlier)));
            let base = frame(start + 1, 0.0);
            discovery.observe(&base, Some(&pose(&base)));
            let admission = discovery.admit(&req, None, &base, &[earlier]).unwrap();
            let out = frame(start + 2, outbound);
            let back = frame(start + 3, 0.0);
            discovery.observe(&out, Some(&pose(&out)));
            discovery.observe(&back, Some(&pose(&back)));
            discovery
                .record(
                    admission,
                    ProbeOutcome::Restored,
                    Some((out.clone(), Some(pose(&out)))),
                    Some((back.clone(), Some(pose(&back)))),
                )
                .unwrap();
        }
        discovery
    }

    #[test]
    fn report_measures_added_probe_coverage_without_rewriting_passive_evidence() {
        let d = fold();
        let passive = d.report(None, EvidenceView::Passive, true, false, "operator");
        let all = d.report(None, EvidenceView::All, true, false, "operator");
        assert_eq!(passive["comparison"], all["comparison"]);
        assert_eq!(passive["comparison"]["passive_only"]["joints_with_axis"], 0);
        assert_eq!(passive["comparison"]["with_probes"]["joints_with_axis"], 1);
        assert_eq!(passive["comparison"]["delta"]["joints_with_axis"], 1);
        assert_eq!(passive["comparison"]["delta"]["observed_joints"], 0);
        assert_eq!(passive["draft"]["card"]["schema"], "rcp.card/1");
        assert_eq!(passive["draft"]["urdf"], Value::Null);
        assert!(passive["draft"]["missing"]
            .as_array()
            .unwrap()
            .contains(&json!("yaw: screw_unresolved")));
        assert!(all["draft"]["urdf"].is_string());
        assert_eq!(passive["probes"]["records"], json!([]));
        assert!(all["differences"].as_array().unwrap().contains(&json!({
            "kind":"command_sign_flipped", "joint":"yaw", "command_delta":0.05, "observed_delta":-0.05
        })));
        assert_eq!(
            serde_json::to_vec(&all).unwrap(),
            serde_json::to_vec(&fold().report(None, EvidenceView::All, true, false, "operator"))
                .unwrap()
        );
    }

    #[test]
    fn declared_axis_disagreements_distinguish_reversed_sign_from_drift() {
        let d = fold();
        for (axis, expected, angle) in [
            ([0.0, 0.0, -1.0], "axis_sign_flipped", 180.0),
            ([0.5, 0.0, 3.0_f64.sqrt() / 2.0], "axis_drift", 30.0),
        ] {
            let declared = DeclaredReference {
                status: "declared".to_owned(),
                root_frame: String::new(),
                joints: BTreeMap::from([(
                    "yaw".to_owned(),
                    DeclaredJointSpec {
                        name: "yaw".to_owned(),
                        kind: "continuous".to_owned(),
                        lower: None,
                        upper: None,
                        speed_max: None,
                    },
                )]),
                screws: BTreeMap::from([(
                    "yaw".to_owned(),
                    DeclaredScrewSpec {
                        name: "yaw".to_owned(),
                        kind: "continuous".to_owned(),
                        parent_joint: None,
                        axis_root: axis,
                        point_root: [0.0; 3],
                    },
                )]),
            };
            let report = d.report(Some(&declared), EvidenceView::All, false, false, "operator");
            let differences = report["differences"].as_array().unwrap();
            let axis = differences
                .iter()
                .find(|diff| diff["kind"] == expected)
                .unwrap();
            assert!((axis["angle_deg"].as_f64().unwrap() - angle).abs() < 1e-9);
            assert!(!differences
                .iter()
                .any(|diff| diff["kind"] == "kind_mismatch"));
        }
    }

    #[test]
    fn passive_motion_alone_can_recover_a_screw() {
        let d = Discovery::new(DiscoverySettings::default());
        for (seq, q, paired) in [
            (1, 0.3, false),
            (2, 0.31, true),
            (3, 0.34, true),
            (4, 0.345, false),
        ] {
            let frame = frame(seq, q);
            d.observe(&frame, paired.then(|| pose(&frame)).as_ref());
        }
        let report = d.report(None, EvidenceView::Passive, true, false, "operator");
        assert_eq!(report["comparison"]["passive_only"]["joints_with_axis"], 1);
        assert_eq!(report["comparison"]["delta"]["joints_with_axis"], 0);
        assert_eq!(
            report["joints"]["yaw"]["screw"]["axis"],
            json!([0.0, 0.0, 1.0])
        );
        assert!(report["draft"]["urdf"].is_string());
    }

    fn assert_vec3(got: [f64; 3], want: [f64; 3], label: &str) {
        for (g, w) in got.into_iter().zip(want) {
            assert!((g - w).abs() < 1e-12, "{label}: {g} != {w}");
        }
    }

    #[test]
    fn declared_at_rest_transforms_child_screws_and_rejects_missing_ancestors() {
        use std::f64::consts::FRAC_PI_2;
        let pan_slide = BTreeMap::from([
            (
                "pan".to_owned(),
                DeclaredScrewSpec {
                    name: "pan".to_owned(),
                    kind: "revolute".to_owned(),
                    parent_joint: None,
                    axis_root: [0.0, 0.0, 1.0],
                    point_root: [1.0, 2.0, 3.0],
                },
            ),
            (
                "slide".to_owned(),
                DeclaredScrewSpec {
                    name: "slide".to_owned(),
                    kind: "prismatic".to_owned(),
                    parent_joint: Some("pan".to_owned()),
                    axis_root: [0.0, 1.0, 0.0],
                    point_root: [1.0, 4.0, 4.0],
                },
            ),
        ]);
        let rotated = declared_at_rest(
            &pan_slide["slide"],
            &pan_slide,
            &BTreeMap::from([("pan".to_owned(), FRAC_PI_2), ("slide".to_owned(), 0.25)]),
        )
        .unwrap();
        assert_vec3(rotated.axis_root, [-1.0, 0.0, 0.0], "slide axis at pi/2");
        assert_vec3(rotated.point_root, [-1.0, 2.0, 4.0], "slide point at pi/2");

        let (sin_q, cos_q) = 0.6_f64.sin_cos();
        let skewed = declared_at_rest(
            &pan_slide["slide"],
            &pan_slide,
            &BTreeMap::from([("pan".to_owned(), 0.6)]),
        )
        .unwrap();
        assert_vec3(skewed.axis_root, [-sin_q, cos_q, 0.0], "slide axis at 0.6");
        assert_vec3(
            skewed.point_root,
            [1.0 - 2.0 * sin_q, 2.0 + 2.0 * cos_q, 4.0],
            "slide point at 0.6",
        );

        assert!(declared_at_rest(&pan_slide["slide"], &pan_slide, &BTreeMap::new()).is_none());
        for bad in [f64::NAN, f64::INFINITY] {
            assert!(declared_at_rest(
                &pan_slide["slide"],
                &pan_slide,
                &BTreeMap::from([("pan".to_owned(), bad)])
            )
            .is_none());
        }

        let jaw_chain = BTreeMap::from([
            (
                "slide".to_owned(),
                DeclaredScrewSpec {
                    name: "slide".to_owned(),
                    kind: "prismatic".to_owned(),
                    parent_joint: None,
                    axis_root: [1.0, 0.0, 0.0],
                    point_root: [-1.0, 0.0, 1.0],
                },
            ),
            (
                "wrist".to_owned(),
                DeclaredScrewSpec {
                    name: "wrist".to_owned(),
                    kind: "continuous".to_owned(),
                    parent_joint: Some("slide".to_owned()),
                    axis_root: [0.0, 0.0, 1.0],
                    point_root: [-1.0, 1.0, 1.0],
                },
            ),
            (
                "jaw".to_owned(),
                DeclaredScrewSpec {
                    name: "jaw".to_owned(),
                    kind: "revolute".to_owned(),
                    parent_joint: Some("wrist".to_owned()),
                    axis_root: [0.0, 1.0, 0.0],
                    point_root: [0.0, 2.0, 1.0],
                },
            ),
        ]);
        let q = BTreeMap::from([("slide".to_owned(), 0.5), ("wrist".to_owned(), FRAC_PI_2)]);
        let wrist = declared_at_rest(&jaw_chain["wrist"], &jaw_chain, &q).unwrap();
        assert_vec3(wrist.axis_root, [0.0, 0.0, 1.0], "wrist axis");
        assert_vec3(wrist.point_root, [-0.5, 1.0, 1.0], "wrist point");
        let jaw = declared_at_rest(&jaw_chain["jaw"], &jaw_chain, &q).unwrap();
        assert_vec3(jaw.axis_root, [-1.0, 0.0, 0.0], "jaw axis");
        assert_vec3(jaw.point_root, [-1.5, 2.0, 1.0], "jaw point");
    }

    #[test]
    fn report_compares_child_screw_at_nonzero_ancestor_configuration() {
        use std::f64::consts::FRAC_PI_2;
        let declared = DeclaredReference {
            status: "declared".to_owned(),
            root_frame: "root".to_owned(),
            joints: BTreeMap::from([
                (
                    "pan".to_owned(),
                    DeclaredJointSpec {
                        name: "pan".to_owned(),
                        kind: "revolute".to_owned(),
                        lower: None,
                        upper: None,
                        speed_max: None,
                    },
                ),
                (
                    "slide".to_owned(),
                    DeclaredJointSpec {
                        name: "slide".to_owned(),
                        kind: "prismatic".to_owned(),
                        lower: None,
                        upper: None,
                        speed_max: None,
                    },
                ),
            ]),
            screws: BTreeMap::from([
                (
                    "pan".to_owned(),
                    DeclaredScrewSpec {
                        name: "pan".to_owned(),
                        kind: "revolute".to_owned(),
                        parent_joint: None,
                        axis_root: [0.0, 0.0, 1.0],
                        point_root: [1.0, 2.0, 3.0],
                    },
                ),
                (
                    "slide".to_owned(),
                    DeclaredScrewSpec {
                        name: "slide".to_owned(),
                        kind: "prismatic".to_owned(),
                        parent_joint: Some("pan".to_owned()),
                        axis_root: [0.0, 1.0, 0.0],
                        point_root: [1.0, 4.0, 4.0],
                    },
                ),
            ]),
        };

        let make_frame = |seq: u64, pan: Option<f64>, slide: f64| {
            let mut joints = BTreeMap::new();
            if let Some(p) = pan {
                joints.insert(
                    "pan".to_owned(),
                    JointReading {
                        position: p,
                        velocity: 0.0,
                        effort: 0.0,
                    },
                );
            }
            joints.insert(
                "slide".to_owned(),
                JointReading {
                    position: slide,
                    velocity: 0.0,
                    effort: 0.0,
                },
            );
            JointFrame {
                seq,
                observed_at_ns: seq * 50_000_000,
                idle_or_holding: true,
                has_active_operation: false,
                stop_latched: false,
                stop_generation: 0,
                joints,
            }
        };
        let make_pose = |frame: &JointFrame, axis: [f64; 3], slide: f64| PoseSnapshot {
            seq: frame.seq,
            observed_at_ns: frame.observed_at_ns,
            frame: "root".to_owned(),
            bodies: BTreeMap::from([(
                "carriage".to_owned(),
                Rigid3 {
                    p: [axis[0] * slide, axis[1] * slide, axis[2] * slide],
                    q: [1.0, 0.0, 0.0, 0.0],
                },
            )]),
        };

        // At pan = 0.6 rad, moving slide along its rotated axis matches with zero axis diffs.
        let (s, c) = 0.6_f64.sin_cos();
        let rotated_axis = [-s, c, 0.0];
        let matched = Discovery::new(DiscoverySettings::default());
        for (seq, slide) in [(1, 0.0), (2, 0.04)] {
            let f = make_frame(seq, Some(0.6), slide);
            matched.observe(&f, Some(&make_pose(&f, rotated_axis, slide)));
        }
        let ok_report = matched.report(
            Some(&declared),
            EvidenceView::Passive,
            false,
            false,
            "operator",
        );
        assert!(!ok_report["differences"]
            .as_array()
            .unwrap()
            .iter()
            .any(|d| matches!(
                d["kind"].as_str(),
                Some("axis_drift" | "axis_sign_flipped" | "anchor_offset")
            )));

        // At pan = pi/2, moving slide along unrotated +Y disagrees by 90 degrees.
        let wrong = Discovery::new(DiscoverySettings::default());
        for (seq, slide) in [(1, 0.0), (2, 0.04)] {
            let f = make_frame(seq, Some(FRAC_PI_2), slide);
            wrong.observe(&f, Some(&make_pose(&f, [0.0, 1.0, 0.0], slide)));
        }
        let bad_report = wrong.report(
            Some(&declared),
            EvidenceView::Passive,
            false,
            false,
            "operator",
        );
        let drift = bad_report["differences"]
            .as_array()
            .unwrap()
            .iter()
            .find(|d| d["kind"] == "axis_drift" && d["joint"] == "slide")
            .unwrap();
        assert!((drift["angle_deg"].as_f64().unwrap() - 90.0).abs() < 1e-9);

        // Missing ancestor skips declared screw comparison rather than assuming pan = 0.
        let missing_ancestor = Discovery::new(DiscoverySettings::default());
        for (seq, slide) in [(1, 0.0), (2, 0.04)] {
            let f = make_frame(seq, None, slide);
            missing_ancestor.observe(&f, Some(&make_pose(&f, [1.0, 0.0, 0.0], slide)));
        }
        let skipped = missing_ancestor.report(
            Some(&declared),
            EvidenceView::Passive,
            false,
            false,
            "operator",
        );
        assert!(!skipped["differences"]
            .as_array()
            .unwrap()
            .iter()
            .any(|d| matches!(
                d["kind"].as_str(),
                Some("axis_drift" | "axis_sign_flipped" | "anchor_offset")
            )));
    }
}
