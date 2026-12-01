// SPDX-License-Identifier: AGPL-3.0-only
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

use serde::Serialize;
use serde_json::{json, Value};

use super::{PoseSnapshot, Rigid3};

type V3 = [f64; 3];
type Mat3 = [V3; 3];

pub(super) const IDENTITY: Rigid3 = Rigid3 {
    p: [0.0; 3],
    q: [1.0, 0.0, 0.0, 0.0],
};
const ANGLE_FLOOR: f64 = 0.015;
const DISTANCE_FLOOR: f64 = 0.001;
const MAX_ROTATION_EXCURSION: f64 = 2.8;
const REST_WINDOW: f64 = 0.01;

#[derive(Debug, Clone, PartialEq)]
pub struct PoseExcursion {
    pub joint: String,
    pub q_from: f64,
    pub q_to: f64,
    pub rest: BTreeMap<String, f64>,
    pub from: PoseSnapshot,
    pub to: PoseSnapshot,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ScrewKind {
    Revolute,
    Prismatic,
}

impl ScrewKind {
    pub fn urdf(self) -> &'static str {
        match self {
            Self::Revolute => "revolute",
            Self::Prismatic => "prismatic",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct FittedScrew {
    pub kind: ScrewKind,
    pub axis: V3,
    pub point: Option<V3>,
    pub residual_deg: f64,
    pub residual_m: f64,
    pub scale: f64,
    pub samples: usize,
    pub body: String,
    pub frame: String,
    pub reference: Rigid3,
    pub rest: BTreeMap<String, f64>,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
pub struct ChainInference {
    pub parents: BTreeMap<String, Option<String>>,
    pub ambiguous: BTreeSet<String>,
    pub moved_bodies: BTreeMap<String, BTreeSet<String>>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DraftArtifacts {
    pub card: Value,
    pub urdf: Option<String>,
    pub missing: Vec<String>,
    pub observed_links: BTreeMap<String, String>,
}

fn add(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] + b[i])
}

pub(super) fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] - b[i])
}

pub(super) fn mul(a: V3, k: f64) -> V3 {
    a.map(|x| x * k)
}

pub(super) fn dot(a: V3, b: V3) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

pub(super) fn norm(a: V3) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}

pub(super) fn unit(a: V3) -> Option<V3> {
    let length = norm(a);
    (length.is_finite() && length > 1e-12).then(|| a.map(|x| x / length))
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn quat_to_rot([w, x, y, z]: [f64; 4]) -> Mat3 {
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

fn rot_to_rpy(r: Mat3) -> V3 {
    let xy = r[0][0].hypot(r[1][0]);
    let pitch = (-r[2][0]).atan2(xy);
    if xy > 1e-12 {
        [r[2][1].atan2(r[2][2]), pitch, r[1][0].atan2(r[0][0])]
    } else {
        [0.0, pitch, (-r[0][1]).atan2(r[1][1])]
    }
}

fn exp_so3(w: V3) -> [f64; 4] {
    let angle = norm(w);
    let k = if angle > 1e-12 {
        (0.5 * angle).sin() / angle
    } else {
        0.5
    };
    [(0.5 * angle).cos(), k * w[0], k * w[1], k * w[2]]
}

fn log_so3(mut q: [f64; 4]) -> V3 {
    if q[0] < 0.0 {
        q = q.map(|x| -x);
    }
    let [w, x, y, z] = q;
    let v = [x, y, z];
    let length = norm(v);
    mul(
        v,
        if length > 1e-12 {
            2.0 * length.atan2(w) / length
        } else {
            2.0
        },
    )
}

pub(super) fn rotate(q: [f64; 4], v: V3) -> V3 {
    quat_to_rot(q).map(|row| dot(row, v))
}

pub(super) fn compose(a: Rigid3, b: Rigid3) -> Rigid3 {
    let [aw, ax, ay, az] = a.q;
    let [bw, bx, by, bz] = b.q;
    let av = [ax, ay, az];
    let bv = [bx, by, bz];
    let [x, y, z] = add(add(mul(av, bw), mul(bv, aw)), cross(av, bv));
    Rigid3 {
        p: add(a.p, rotate(a.q, b.p)),
        q: [aw * bw - dot(av, bv), x, y, z],
    }
}

fn invert(t: Rigid3) -> Rigid3 {
    let [w, x, y, z] = t.q;
    let q = [w, -x, -y, -z];
    Rigid3 {
        p: rotate(q, mul(t.p, -1.0)),
        q,
    }
}

fn rel_transform(from: Rigid3, to: Rigid3) -> Rigid3 {
    compose(invert(from), to)
}

fn validated(t: Rigid3) -> Option<Rigid3> {
    let length = t.q.into_iter().map(|x| x * x).sum::<f64>().sqrt();
    ((length - 1.0).abs() <= 1e-3 && t.p.into_iter().all(f64::is_finite)).then(|| Rigid3 {
        p: t.p,
        q: t.q.map(|x| x / length),
    })
}

#[derive(Clone, Copy)]
struct Sample<'a> {
    excursion: &'a PoseExcursion,
    from: Rigid3,
    change: Rigid3,
    rotation: V3,
    translation: V3,
    dq: f64,
}

impl<'a> Sample<'a> {
    fn read(excursion: &'a PoseExcursion, body: &str) -> Option<Self> {
        let dq = excursion.q_to - excursion.q_from;
        if !dq.is_finite()
            || dq.abs() < 1e-6
            || excursion.from.frame.is_empty()
            || excursion.from.frame != excursion.to.frame
        {
            return None;
        }
        let from = validated(*excursion.from.bodies.get(body)?)?;
        let to = validated(*excursion.to.bodies.get(body)?)?;
        let change = compose(to, invert(from));
        let rotation = log_so3(change.q);
        let translation = sub(to.p, from.p);
        (norm(translation).is_finite() && norm(change.p).is_finite()).then_some(Self {
            excursion,
            from,
            change,
            rotation,
            translation,
            dq,
        })
    }

    fn kind(self) -> Option<ScrewKind> {
        let angle = norm(self.rotation);
        let distance = norm(self.translation);
        let delta = self.dq.abs();
        if angle > ANGLE_FLOOR
            && delta <= MAX_ROTATION_EXCURSION
            && (0.6..=1.5).contains(&(angle / delta))
        {
            Some(ScrewKind::Revolute)
        } else if angle <= ANGLE_FLOOR
            && distance >= DISTANCE_FLOOR
            && (0.6..=1.5).contains(&(distance / delta))
        {
            Some(ScrewKind::Prismatic)
        } else {
            None
        }
    }

    fn snr(self) -> f64 {
        (norm(self.rotation) / ANGLE_FLOOR).max(norm(self.translation) / DISTANCE_FLOOR)
    }
}

pub(super) fn moved_bodies(excursion: &PoseExcursion) -> BTreeSet<String> {
    excursion
        .from
        .bodies
        .keys()
        .filter(|body| Sample::read(excursion, body).is_some_and(|s| s.snr() > 1.0))
        .cloned()
        .collect()
}

fn compatible(a: &PoseExcursion, b: &PoseExcursion) -> bool {
    a.joint == b.joint
        && a.from.frame == b.from.frame
        && a.rest.keys().eq(b.rest.keys())
        && a.rest.iter().all(|(joint, q)| {
            joint == &a.joint
                || b.rest
                    .get(joint)
                    .is_some_and(|x| (x - q).abs() <= REST_WINDOW)
        })
}

pub fn fit_screw_from_excursions(excursions: &[&PoseExcursion]) -> Option<FittedScrew> {
    let by_body =
        excursions
            .iter()
            .fold(BTreeMap::<&str, Vec<Sample<'_>>>::new(), |mut all, ex| {
                for body in ex.from.bodies.keys() {
                    if let Some(sample) = Sample::read(ex, body).filter(|s| s.kind().is_some()) {
                        all.entry(body).or_default().push(sample);
                    }
                }
                all
            });
    let mut best: Option<(f64, FittedScrew)> = None;
    for (body, samples) in by_body {
        for seed in &samples {
            let kind = seed.kind()?;
            let group: Vec<_> = samples
                .iter()
                .copied()
                .filter(|sample| {
                    sample.kind() == Some(kind) && compatible(seed.excursion, sample.excursion)
                })
                .collect();
            let score = group.iter().map(|s| s.snr()).sum::<f64>();
            if best.as_ref().is_some_and(|(snr, fit)| {
                score < *snr || (score == *snr && group.len() <= fit.samples)
            }) {
                continue;
            }
            if let Some(fit) = fit_group(body, kind, *seed, &group) {
                best = Some((score, fit));
            }
        }
    }
    best.map(|(_, fit)| fit)
}

fn fit_group(
    body: &str,
    kind: ScrewKind,
    seed: Sample<'_>,
    group: &[Sample<'_>],
) -> Option<FittedScrew> {
    let estimate = group.iter().fold([0.0; 3], |sum, s| {
        let observed = match kind {
            ScrewKind::Revolute => s.rotation,
            ScrewKind::Prismatic => s.translation,
        };
        add(sum, mul(observed, s.dq))
    });
    let axis = unit(estimate)?;
    let scale = norm(estimate) / group.iter().map(|s| s.dq * s.dq).sum::<f64>();
    let point = match kind {
        ScrewKind::Revolute => Some(axis_point(axis, group)?),
        ScrewKind::Prismatic => None,
    };
    let (rot_error, pos_error) = group.iter().fold((0.0, 0.0), |(rot, pos), s| {
        let prediction = spatial_motion(axis, point, scale * s.dq);
        let error = rel_transform(prediction, s.change);
        let predicted = compose(prediction, s.from).p;
        let actual = compose(s.change, s.from).p;
        (
            rot + dot(log_so3(error.q), log_so3(error.q)),
            pos + dot(sub(actual, predicted), sub(actual, predicted)),
        )
    });
    let n = group.len() as f64;
    Some(FittedScrew {
        kind,
        axis,
        point,
        residual_deg: (rot_error / n).sqrt().to_degrees(),
        residual_m: (pos_error / n).sqrt(),
        scale,
        samples: group.len(),
        body: body.to_owned(),
        frame: seed.excursion.from.frame.clone(),
        reference: seed.from,
        rest: seed.excursion.rest.clone(),
    })
}

fn axis_point(axis: V3, group: &[Sample<'_>]) -> Option<V3> {
    let mut normal = [[0.0; 3]; 3];
    let mut rhs = [0.0; 3];
    for sample in group {
        let mut a = quat_to_rot(sample.change.q).map(|row| mul(row, -1.0));
        for (i, row) in a.iter_mut().enumerate() {
            row[i] += 1.0;
        }
        for i in 0..3 {
            for j in 0..3 {
                normal[i][j] += a.iter().map(|row| row[i] * row[j]).sum::<f64>();
            }
            rhs[i] += a
                .iter()
                .zip(sample.change.p)
                .map(|(row, p)| row[i] * p)
                .sum::<f64>();
        }
    }
    // The null coordinate lies along the axis. Pin it to the nearest point.
    for i in 0..3 {
        for j in 0..3 {
            normal[i][j] += axis[i] * axis[j];
        }
    }
    let a = solve(normal, rhs)?;
    Some(sub(a, mul(axis, dot(a, axis))))
}

fn solve(mut a: Mat3, mut b: V3) -> Option<V3> {
    for i in 0..3 {
        let pivot = (i..3).max_by(|&x, &y| a[x][i].abs().total_cmp(&a[y][i].abs()))?;
        a.swap(i, pivot);
        b.swap(i, pivot);
        let divisor = a[i][i];
        if divisor.abs() < 1e-12 {
            return None;
        }
        b[i] /= divisor;
        a[i] = a[i].map(|v| v / divisor);
        for j in 0..3 {
            if j != i {
                let k = a[j][i];
                a[j] = sub(a[j], mul(a[i], k));
                b[j] -= k * b[i];
            }
        }
    }
    b.into_iter().all(f64::is_finite).then_some(b)
}

pub fn infer_chain(moved_bodies_by_joint: &BTreeMap<String, BTreeSet<String>>) -> ChainInference {
    let mut chain = ChainInference {
        moved_bodies: moved_bodies_by_joint.clone(),
        ..ChainInference::default()
    };
    for (joint, moved) in moved_bodies_by_joint {
        let mut supersets = Vec::new();
        for (other, set) in moved_bodies_by_joint {
            if joint == other {
                continue;
            }
            if moved.len() < set.len() && moved.is_subset(set) {
                supersets.push((set.len(), other));
            } else if moved == set || (!moved.is_disjoint(set) && !set.is_subset(moved)) {
                chain.ambiguous.extend([joint.clone(), other.clone()]);
            }
        }
        supersets.sort_unstable();
        let parent = match supersets.as_slice() {
            [(size, _), (second, _), ..] if size == second => {
                chain.ambiguous.insert(joint.clone());
                None
            }
            [(_, parent), ..] => Some((*parent).clone()),
            [] => None,
        };
        if moved.is_empty() {
            chain.ambiguous.insert(joint.clone());
        }
        chain.parents.insert(joint.clone(), parent);
    }
    chain
}

pub(super) fn spatial_motion(axis: V3, point: Option<V3>, q: f64) -> Rigid3 {
    if let Some(point) = point {
        let orientation = exp_so3(mul(axis, q));
        Rigid3 {
            p: sub(point, rotate(orientation, point)),
            q: orientation,
        }
    } else {
        Rigid3 {
            p: mul(axis, q),
            ..IDENTITY
        }
    }
}

struct DraftJoint {
    link: String,
    axis_root: V3,
    point_root: Option<V3>,
    reference: Rigid3,
}

impl DraftJoint {
    fn new(
        fit: &FittedScrew,
        parent_ref: Rigid3,
        configuration: Rigid3,
        q: f64,
        own_body: bool,
        link: String,
    ) -> Option<(Self, Rigid3)> {
        let inverse = invert(configuration);
        let axis_root = unit(rotate(inverse.q, fit.axis))?;
        let point_root = fit
            .point
            .map(|p| compose(inverse, Rigid3 { p, ..IDENTITY }).p);
        let observed = compose(
            spatial_motion(axis_root, point_root, q),
            compose(inverse, validated(fit.reference)?),
        );
        let reference = Rigid3 {
            p: if let Some(point) = point_root {
                let near = if own_body { observed.p } else { parent_ref.p };
                add(point, mul(axis_root, dot(sub(near, point), axis_root)))
            } else if own_body {
                observed.p
            } else {
                parent_ref.p
            },
            q: if own_body { observed.q } else { parent_ref.q },
        };
        Some((
            Self {
                link,
                axis_root,
                point_root,
                reference,
            },
            observed,
        ))
    }
}

pub fn emit_drafts(
    chain: &ChainInference,
    screws: &BTreeMap<String, FittedScrew>,
    q_ref: &BTreeMap<String, f64>,
    observed_joints: &[String],
) -> DraftArtifacts {
    let joints: BTreeSet<_> = observed_joints.iter().chain(chain.parents.keys()).collect();
    let mut draft = DraftArtifacts {
        card: json!({
            "schema": "rcp.card/1",
            "identity": {"make":"unknown","model":"unknown","serial":"unknown",
                "hardware_revision":"unknown","firmware":"unknown"},
            "embodiment": "arm", "groups": {"arm": joints}, "sensors": []
        }),
        urdf: None,
        missing: Vec::new(),
        observed_links: BTreeMap::new(),
    };
    if joints.is_empty() {
        draft.missing.push("no_observed_joints".to_owned());
    }
    for joint in joints {
        if !screws.contains_key(joint) {
            draft.missing.push(format!("{joint}: screw_unresolved"));
        }
        if !chain.parents.contains_key(joint) || chain.ambiguous.contains(joint) {
            draft.missing.push(format!("{joint}: topology_unresolved"));
        }
        if !q_ref.get(joint).is_some_and(|q| q.is_finite()) {
            draft
                .missing
                .push(format!("{joint}: reference_position_unavailable"));
        }
    }
    if !draft.missing.is_empty() {
        return draft;
    }
    match render_urdf(chain, screws, q_ref) {
        Some((xml, links)) => {
            draft.urdf = Some(xml);
            draft.observed_links = links;
        }
        None => draft
            .missing
            .push("joint_frames_or_references_incompatible".to_owned()),
    }
    draft
}

fn render_urdf(
    chain: &ChainInference,
    screws: &BTreeMap<String, FittedScrew>,
    q_ref: &BTreeMap<String, f64>,
) -> Option<(String, BTreeMap<String, String>)> {
    let root = "discovery_root";
    let expected_frame = &screws.values().next()?.frame;
    let mut xml = format!("<robot name=\"discovered\">\n  <link name=\"{root}\"/>\n");
    let mut rendered = BTreeMap::<&str, DraftJoint>::new();
    let mut observed_links = BTreeMap::new();
    for ordinal in 0..chain.parents.len() {
        let (name, parent) = chain.parents.iter().find(|(name, parent)| {
            !rendered.contains_key(name.as_str())
                && parent.as_deref().is_none_or(|p| rendered.contains_key(p))
        })?;
        if !name.chars().all(|c| c.is_ascii_graphic() || c == ' ') {
            return None;
        }
        let fit = screws.get(name)?;
        if &fit.frame != expected_frame || (fit.kind == ScrewKind::Revolute) != fit.point.is_some()
        {
            return None;
        }
        let (parent_link, parent_ref) = parent
            .as_deref()
            .and_then(|p| rendered.get(p))
            .map_or((root, IDENTITY), |p| (p.link.as_str(), p.reference));
        let mut ancestors = Vec::new();
        let mut next = parent.as_ref();
        while let Some(ancestor) = next {
            ancestors.push(ancestor);
            next = chain.parents.get(ancestor)?.as_ref();
        }
        let mut configuration = IDENTITY;
        for ancestor in ancestors.into_iter().rev() {
            let seen = rendered.get(ancestor.as_str())?;
            let dq = fit.rest.get(ancestor)? - q_ref.get(ancestor)?;
            if !dq.is_finite() {
                return None;
            }
            configuration = compose(
                configuration,
                spatial_motion(seen.axis_root, seen.point_root, dq),
            );
        }
        let own_body = chain.moved_bodies.get(name)?.contains(&fit.body)
            && !chain.parents.iter().any(|(child, p)| {
                p.as_ref() == Some(name)
                    && chain
                        .moved_bodies
                        .get(child)
                        .is_some_and(|b| b.contains(&fit.body))
            });
        let q = *q_ref.get(name)?;
        let offset = q - fit.rest.get(name)?;
        if !offset.is_finite() {
            return None;
        }
        let (joint, observed) = DraftJoint::new(
            fit,
            parent_ref,
            configuration,
            offset,
            own_body,
            format!("discovery_link_{ordinal}"),
        )?;
        let axis = rotate(invert(joint.reference).q, joint.axis_root);
        let zero = compose(
            rel_transform(parent_ref, joint.reference),
            spatial_motion(axis, joint.point_root.map(|_| [0.0; 3]), -q),
        );
        writeln!(&mut xml, "  <link name=\"{}\"/>", joint.link).ok()?;
        write_joint(
            &mut xml,
            &escape(name),
            fit.kind.urdf(),
            parent_link,
            &joint.link,
            zero,
            Some(axis),
        )?;
        if own_body {
            let child = format!("discovery_body_{ordinal}");
            let mut fixed = format!("discovery_mount_{ordinal}");
            while chain.parents.contains_key(&fixed) {
                fixed.push('_');
            }
            writeln!(&mut xml, "  <link name=\"{child}\"/>").ok()?;
            write_joint(
                &mut xml,
                &fixed,
                "fixed",
                &joint.link,
                &child,
                rel_transform(joint.reference, observed),
                None,
            )?;
            observed_links.insert(fit.body.clone(), child);
        }
        rendered.insert(name, joint);
    }
    xml.push_str("</robot>\n");
    Some((xml, observed_links))
}

fn write_joint(
    xml: &mut String,
    name: &str,
    kind: &str,
    parent: &str,
    child: &str,
    origin: Rigid3,
    axis: Option<V3>,
) -> Option<()> {
    let [x, y, z] = origin.p;
    let [r, p, w] = rot_to_rpy(quat_to_rot(origin.q));
    if ![x, y, z, r, p, w].into_iter().all(f64::is_finite) {
        return None;
    }
    writeln!(xml, "  <joint name=\"{name}\" type=\"{kind}\">").ok()?;
    writeln!(
        xml,
        "    <parent link=\"{parent}\"/><child link=\"{child}\"/>"
    )
    .ok()?;
    writeln!(xml, "    <origin xyz=\"{x} {y} {z}\" rpy=\"{r} {p} {w}\"/>").ok()?;
    if let Some([x, y, z]) = axis {
        writeln!(xml, "    <axis xyz=\"{x} {y} {z}\"/>").ok()?;
    }
    writeln!(xml, "  </joint>").ok()
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerulion_rcp::{JointSample, MotionState, Observation, ObservedStop};

    const NAMES: [&str; 3] = ["yaw", "slide", "pitch"];

    fn oracle(q: V3, joints: usize) -> BTreeMap<String, Rigid3> {
        let [a, b, c] = q;
        let (sa, ca) = a.sin_cos();
        let yaw = [(a / 2.0).cos(), 0.0, 0.0, (a / 2.0).sin()];
        let on_arm = |distance, height| [0.22 + distance * ca, -0.13 + distance * sa, height];
        let mut bodies = BTreeMap::from([
            ("base".to_owned(), IDENTITY),
            (
                "arm".to_owned(),
                Rigid3 {
                    p: on_arm(0.4, 0.11),
                    q: yaw,
                },
            ),
            (
                "rail".to_owned(),
                Rigid3 {
                    p: on_arm(0.4 + b, 0.11),
                    q: yaw,
                },
            ),
        ]);
        if joints == 3 {
            let (s, t) = (c / 2.0).sin_cos();
            bodies.insert(
                "tip".to_owned(),
                Rigid3 {
                    p: on_arm(0.4 + b + 0.2 * c.cos(), 0.11 - 0.2 * c.sin()),
                    q: [yaw[0] * t, -yaw[3] * s, yaw[0] * s, yaw[3] * t],
                },
            );
        }
        bodies
    }

    fn snapshots(i: usize, rest: V3, delta: f64, joints: usize) -> PoseExcursion {
        let mut moved = rest;
        moved[i] += delta;
        PoseExcursion {
            joint: NAMES[i].to_owned(),
            q_from: rest[i],
            q_to: moved[i],
            rest: NAMES
                .iter()
                .take(joints)
                .enumerate()
                .map(|(j, name)| ((*name).to_owned(), rest[j]))
                .collect(),
            from: PoseSnapshot {
                seq: 0,
                observed_at_ns: 0,
                frame: "root".to_owned(),
                bodies: oracle(rest, joints),
            },
            to: PoseSnapshot {
                seq: 1,
                observed_at_ns: 50_000_000,
                frame: "root".to_owned(),
                bodies: oracle(moved, joints),
            },
        }
    }

    fn verify_fk(joints: usize) {
        let mut moves = BTreeMap::new();
        let mut screws = BTreeMap::new();
        let observations = [
            ([0.36, 0.012, 0.16], 0.13),
            ([-0.41, 0.022, -0.25], 0.012),
            ([0.18, 0.04, -0.46], -0.11),
        ];
        for (i, (rest, change)) in observations.into_iter().take(joints).enumerate() {
            let a = snapshots(i, rest, change, joints);
            let b = snapshots(i, rest, -change, joints);
            let fit = fit_screw_from_excursions(&[&a, &b]).unwrap();
            assert_eq!(fit.samples, 2);
            assert!((fit.scale - 1.0).abs() < 1e-10);
            assert!(fit.residual_deg < 1e-8 && fit.residual_m < 1e-10);
            match i {
                0 => {
                    assert_eq!(fit.kind, ScrewKind::Revolute);
                    assert!(norm(sub(fit.axis, [0.0, 0.0, 1.0])) < 1e-10);
                    assert!(norm(sub(fit.point.unwrap(), [0.22, -0.13, 0.0])) < 1e-10);
                }
                1 => {
                    assert_eq!(fit.kind, ScrewKind::Prismatic);
                    assert!(norm(sub(fit.axis, [rest[0].cos(), rest[0].sin(), 0.0])) < 1e-10);
                    assert_eq!(fit.point, None);
                }
                2 => {
                    assert_eq!(fit.kind, ScrewKind::Revolute);
                    assert!(norm(sub(fit.axis, [-rest[0].sin(), rest[0].cos(), 0.0])) < 1e-10);
                }
                _ => unreachable!(),
            }
            moves.insert(a.joint.clone(), moved_bodies(&a));
            screws.insert(a.joint, fit);
        }
        let chain = infer_chain(&moves);
        assert_eq!(chain.parents["yaw"], None);
        assert_eq!(chain.parents["slide"].as_deref(), Some("yaw"));
        if joints == 3 {
            assert_eq!(chain.parents["pitch"].as_deref(), Some("slide"));
        }
        let q_ref: BTreeMap<_, _> = NAMES
            .iter()
            .zip([0.62, -0.035, 0.41])
            .take(joints)
            .map(|(name, q)| ((*name).to_owned(), q))
            .collect();
        let mut drafts = emit_drafts(
            &chain,
            &screws,
            &q_ref,
            &q_ref.keys().cloned().collect::<Vec<_>>(),
        );
        let urdf = drafts.urdf.take().expect("resolved joints have a draft");
        assert!(!urdf.contains("<limit"));
        assert!(!urdf.contains("continuous"));
        let terminal = if joints == 3 { "tip" } else { "rail" };
        drafts.card["tips"] = json!({"arm": {"link": drafts.observed_links[terminal],
            "point": [0.0, 0.0, 0.0], "approach": [1.0, 0.0, 0.0]}});
        let tmp = tempfile::tempdir().unwrap();
        std::fs::write(
            tmp.path().join("card.yaml"),
            serde_json::to_vec(&drafts.card).unwrap(),
        )
        .unwrap();
        std::fs::write(tmp.path().join("robot.urdf"), urdf).unwrap();
        let body = crate::BodyView::load(tmp.path(), "card.yaml", "robot.urdf").unwrap();
        assert_eq!(body.body_json()["limits"]["complete"], false);
        let poses = [
            [0.0, 0.0, 0.0],
            [0.62, -0.035, 0.41],
            [-0.51, 0.023, -0.35],
            [1.24, 0.135, 0.12],
            [-1.92, -0.058, 1.6],
            [0.14, 0.011, -1.03],
            [0.37, 0.048, 0.82],
            [2.31, 0.092, -0.15],
        ];
        for q in poses {
            let observation = Observation {
                seq: 0,
                observed_at_ns: 0,
                motion: MotionState::Idle,
                operation: None,
                stop: ObservedStop {
                    latched: false,
                    generation: 0,
                },
                joints: NAMES
                    .iter()
                    .zip(q)
                    .take(joints)
                    .map(|(name, position)| {
                        (
                            (*name).to_owned(),
                            JointSample {
                                position,
                                velocity: 0.0,
                                effort: 0.0,
                            },
                        )
                    })
                    .collect(),
            };
            let tip = body.observed_tips(&observation).unwrap();
            let [a, _, c] = q;
            let expected_p = oracle(q, joints)[terminal].p;
            let expected_a = if joints == 3 {
                [a.cos() * c.cos(), a.sin() * c.cos(), -c.sin()]
            } else {
                [a.cos(), a.sin(), 0.0]
            };
            for (field, expected) in [("position", expected_p), ("approach", expected_a)] {
                let actual = ["x", "y", "z"].map(|axis| tip["arm"][field][axis].as_f64().unwrap());
                assert!(
                    norm(sub(actual, expected)) < 1e-6,
                    "{q:?} {field}: {actual:?} != {expected:?}"
                );
            }
        }
    }

    #[test]
    fn two_joint_draft_preserves_nonzero_encoder_coordinates_in_the_body_loader() {
        verify_fk(2);
    }

    #[test]
    fn three_joint_draft_rebases_screws_across_different_ancestor_configurations() {
        verify_fk(3);
    }

    #[test]
    fn ambiguously_nested_body_sets_cannot_assert_chain_order() {
        let moves = BTreeMap::from([
            ("a".into(), ["arm".into(), "tip".into()].into()),
            ("b".into(), ["arm".into(), "tip".into()].into()),
            ("c".into(), ["tip".into()].into()),
        ]);
        let chain = infer_chain(&moves);
        assert_eq!(
            chain.ambiguous,
            ["a".to_owned(), "b".to_owned(), "c".to_owned()].into()
        );
        assert_eq!(chain.parents["c"], None);
    }

    #[test]
    fn small_and_wrapped_rotations_do_not_produce_a_false_screw() {
        for delta in [0.012, 3.2, -3.2] {
            let excursion = snapshots(0, [0.0; 3], delta, 2);
            assert!(
                fit_screw_from_excursions(&[&excursion]).is_none(),
                "{delta}"
            );
        }
        let excursion = snapshots(0, [0.0; 3], 2.8, 2);
        let fit = fit_screw_from_excursions(&[&excursion]).unwrap();
        assert_eq!(fit.kind, ScrewKind::Revolute);
        assert!(norm(sub(fit.axis, [0.0, 0.0, 1.0])) < 1e-9);
    }

    #[test]
    fn pools_only_excursions_with_the_same_other_joint_configuration() {
        let a = snapshots(1, [0.3, 0.01, 0.0], 0.02, 2);
        let b = snapshots(1, [0.304, 0.01, 0.0], -0.02, 2);
        let c = snapshots(1, [-0.4, 0.01, 0.0], 0.02, 2);
        let fit = fit_screw_from_excursions(&[&a, &b, &c]).unwrap();
        assert_eq!(fit.samples, 2);
        assert!(norm(sub(fit.axis, [0.302_f64.cos(), 0.302_f64.sin(), 0.0])) < 1e-9);
    }
}
