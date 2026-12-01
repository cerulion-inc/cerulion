// SPDX-License-Identifier: AGPL-3.0-only
//! Tool points and orientations fixed to a URDF link.

pub(crate) mod inverse;
pub(crate) mod screws;

use super::{calibration::Mount, urdf::tag, BodyView, RobotCard, Tip};
use cerulion_rcp::Observation;
use roxmltree::Node;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

type V = [f64; 3];
const X: V = [1., 0., 0.];
const Y: V = [0., 1., 0.];
const Z: V = [0., 0., 1.];

fn add(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] + b[i])
}
fn scale(a: V, k: f64) -> V {
    a.map(|x| x * k)
}
fn dot(a: V, b: V) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: V) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
fn angle_deg(from: V, to: V) -> f64 {
    norm(cross(from, to)).atan2(dot(from, to)).to_degrees()
}
fn unit(a: V) -> Option<V> {
    let max = a.into_iter().map(f64::abs).fold(0., f64::max);
    if max == 0. || !a.iter().all(|x| x.is_finite()) {
        return None;
    }
    let a = a.map(|x| x / max);
    Some(scale(a, 1. / norm(a)))
}
fn rotate(v: V, axis: V, angle: f64) -> V {
    let (s, c) = angle.sin_cos();
    add(
        add(scale(v, c), scale(cross(axis, v), s)),
        scale(axis, dot(axis, v) * (1. - c)),
    )
}
fn xyz([x, y, z]: V) -> Value {
    json!({ "x":x, "y":y, "z":z })
}

#[derive(Clone, Copy)]
struct Orientation {
    approach: V,
    across: V,
}

impl Orientation {
    fn from_approach(approach: V) -> Self {
        let approach = unit(approach).expect("validated approach");
        // A transverse vector fixed to the tip lets us compare twist without
        // defining a world up or assigning meaning to any one joint.
        let basis = [X, Y, Z]
            .into_iter()
            .min_by(|a, b| dot(approach, *a).abs().total_cmp(&dot(approach, *b).abs()))
            .expect("three axes");
        let across = unit(cross(approach, basis)).expect("nonparallel axis");
        Self { approach, across }
    }

    fn map(self, f: impl Fn(V) -> V) -> Self {
        Self {
            approach: f(self.approach),
            across: f(self.across),
        }
    }

    fn toward(self, approach: V) -> Self {
        let axis = cross(self.approach, approach);
        let sine = norm(axis);
        let across = if sine > 1e-12 {
            let angle = sine.atan2(dot(self.approach, approach));
            rotate(self.across, scale(axis, 1. / sine), angle)
        } else {
            // A half turn has no unique swing axis; use the transverse vector.
            self.across
        };
        Self { approach, across }
    }

    fn roll_change_deg(self, to: Self) -> f64 {
        angle_deg(self.toward(to.approach).across, to.across)
    }
}

#[derive(Clone, Copy)]
struct Pose {
    position: V,
    orientation: Orientation,
}

impl Pose {
    fn at_tip(tip: &Tip) -> Self {
        Self {
            position: tip.point,
            orientation: Orientation::from_approach(tip.approach),
        }
    }
}

#[derive(Debug, PartialEq)]
struct Segment {
    joint: Option<String>,
    slide: bool,
    axis: V,
    origin: V,
    rotation: [V; 3],
}
#[derive(Debug, PartialEq)]
pub(super) struct Geometry {
    pub(super) frame: Option<String>,
    chains: BTreeMap<String, Vec<Segment>>,
    joint_screws: BTreeMap<String, screws::DeclaredScrew>,
}

fn attr<'a>(node: Node<'a, '_>, child: &str, attr: &str) -> Option<&'a str> {
    node.children().find(|&n| tag(n, child))?.attribute(attr)
}

impl Geometry {
    pub(super) fn load(robot: Node<'_, '_>, card: &RobotCard) -> Result<Self, String> {
        let links: BTreeSet<_> = robot
            .children()
            .filter(|&n| tag(n, "link"))
            .filter_map(|n| n.attribute("name"))
            .collect();
        let geometry_field = if !card.tips.is_empty() {
            Some("tips.link")
        } else if card.sensors.iter().any(|s| s.mount.is_some()) {
            Some("mount.link")
        } else {
            None
        };
        if let Some(field) = geometry_field.filter(|_| {
            links.iter().any(|l| l.trim().is_empty())
                || links.len() != robot.children().filter(|&n| tag(n, "link")).count()
        }) {
            return Err(format!("{field} requires distinct, named URDF links"));
        }
        let mut parents = BTreeMap::new();
        for joint in robot.children().filter(|&n| tag(n, "joint")) {
            if let Some(child) = attr(joint, "child", "link") {
                if let Some(field) = geometry_field.filter(|_| parents.contains_key(child)) {
                    return Err(format!("{field}: {child} has two parent joints"));
                }
                parents.insert(child, joint);
            }
        }
        let mut roots = links.iter().filter(|l| !parents.contains_key(**l));
        let frame = roots
            .next()
            .filter(|_| roots.next().is_none())
            .map(|s| (*s).to_owned());
        let mut chains = BTreeMap::new();
        let mut requested = Vec::new();
        for (group, tip) in &card.tips {
            let fail = |field: &str| format!("tips.{group}.{field}");
            if unit(tip.approach).is_none() {
                return Err(fail("approach must be finite and nonzero"));
            }
            if !tip.point.iter().all(|x| x.is_finite()) {
                return Err(fail("point must be finite"));
            }
            let members = card
                .groups
                .get(group)
                .filter(|names| !names.is_empty())
                .ok_or_else(|| fail("group must name moving joints"))?;
            requested.push((
                format!("tips.{group}"),
                tip.link.as_str(),
                members.as_slice(),
            ));
        }
        for sensor in &card.sensors {
            if let Some(m) = &sensor.mount {
                requested.push((format!("sensors.{}.mount", sensor.name), &m.link, &[]));
            }
        }
        for (field, name, members) in requested {
            let fail = |reason: &str| format!("{field}.{reason}");
            let chain = match chains.entry(name.to_owned()) {
                std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
                std::collections::btree_map::Entry::Vacant(e) => e.insert(chain_to_root(
                    name,
                    &fail,
                    frame.as_deref(),
                    &links,
                    &parents,
                )?),
            };
            if !members
                .iter()
                .all(|m| chain.iter().any(|s| s.joint.as_ref() == Some(m)))
            {
                return Err(fail("link must descend from every joint of the group"));
            }
        }
        Ok(Self {
            frame,
            chains,
            joint_screws: screws::extract_all_joint_screws(robot),
        })
    }

    pub(crate) fn joint_screws(&self) -> &BTreeMap<String, screws::DeclaredScrew> {
        &self.joint_screws
    }
}

fn chain_to_root<'a>(
    name: &'a str,
    fail: &impl Fn(&str) -> String,
    frame: Option<&str>,
    links: &BTreeSet<&str>,
    parents: &BTreeMap<&str, Node<'a, '_>>,
) -> Result<Vec<Segment>, String> {
    let mut chain = Vec::new();
    let mut link = name;
    let mut seen = BTreeSet::new();
    loop {
        if !links.contains(link) || !seen.insert(link) {
            return Err(fail("link must belong to the URDF tree"));
        }
        if Some(link) == frame {
            break;
        }
        let joint = *parents
            .get(link)
            .ok_or_else(|| fail("link must descend from a unique URDF root"))?;
        let vector = |elem, key, default| -> Result<V, String> {
            let Some(raw) = attr(joint, elem, key) else {
                return Ok(default);
            };
            let mut it = raw
                .split_whitespace()
                .map(|v| v.parse::<f64>().ok().filter(|n| n.is_finite()));
            match (it.next(), it.next(), it.next(), it.next()) {
                (Some(Some(x)), Some(Some(y)), Some(Some(z)), None) => Ok([x, y, z]),
                _ => Err(fail(&format!("link: invalid {elem}.{key}"))),
            }
        };
        let [r, p, y] = vector("origin", "rpy", [0.; 3])?;
        let fixed = joint.attribute("type") == Some("fixed");
        let axis = if fixed {
            // Fixed joints contribute only their origin transform.
            X
        } else {
            unit(vector("axis", "xyz", X)?).ok_or_else(|| fail("link: invalid axis.xyz"))?
        };
        chain.push(Segment {
            joint: joint
                .attribute("name")
                .filter(|_| !fixed)
                .map(str::to_owned),
            slide: joint.attribute("type") == Some("prismatic"),
            axis,
            origin: vector("origin", "xyz", [0.; 3])?,
            rotation: [X, Y, Z].map(|v| rotate(rotate(rotate(v, X, r), Y, p), Z, y)),
        });
        link = attr(joint, "parent", "link").ok_or_else(|| fail("link: missing parent"))?;
    }
    Ok(chain)
}

impl Segment {
    fn orient(&self, v: V, angle: f64) -> V {
        let v = if self.slide {
            v
        } else {
            rotate(v, self.axis, angle)
        };
        std::array::from_fn(|i| (0..3).map(|j| v[j] * self.rotation[j][i]).sum())
    }

    fn point_to_parent(&self, p: V, angle: f64) -> V {
        let p = if self.slide {
            add(p, scale(self.axis, angle))
        } else {
            p
        };
        add(self.orient(p, angle), self.origin)
    }
}

fn forward(mut pose: Pose, chain: &[Segment], q: &[f64]) -> Pose {
    for (s, &angle) in chain.iter().zip(q) {
        pose.position = s.point_to_parent(pose.position, angle);
        pose.orientation = pose.orientation.map(|v| s.orient(v, angle));
    }
    pose
}

fn coordinates(chain: &[Segment], obs: &Observation) -> Result<Vec<f64>, &'static str> {
    chain
        .iter()
        .map(|s| match &s.joint {
            None => Ok(0.),
            Some(name) => obs
                .joints
                .get(name)
                .map(|j| j.position)
                .ok_or("Wait for a full joint observation, then call state again."),
        })
        .collect()
}

impl BodyView {
    pub(crate) fn mount_moves(&self, mount: &Mount) -> bool {
        self.geometry.chains[&mount.link]
            .iter()
            .any(|s| s.joint.is_some())
    }

    pub(crate) fn camera_point(
        &self,
        mount: &Mount,
        optical: V,
        obs: Option<&Observation>,
    ) -> Result<(&str, V), (&'static str, &'static str)> {
        let [w, x, y, z] = mount.orientation;
        let u = [x, y, z];
        let rotated = add(
            optical,
            scale(
                cross(u, add(scale(optical, w), cross(u, optical))),
                2. / (w * w + dot(u, u)),
            ),
        );
        let mut point = add(mount.position, rotated);
        for s in &self.geometry.chains[&mount.link] {
            let q = match &s.joint {
                Some(joint) => {
                    let j = obs.and_then(|o| o.joints.get(joint)).ok_or((
                        "source_stale",
                        "Wait for a full observation of the camera's joint chain, then retry.",
                    ))?;
                    if j.velocity.abs() >= 0.02 {
                        return Err(("camera_moving", "The camera's joint chain is moving. Let it settle, look again, then retry locate."));
                    }
                    j.position
                }
                None => 0.,
            };
            point = s.point_to_parent(point, q);
        }
        if !point.into_iter().all(f64::is_finite) {
            return Err((
                "source_stale",
                "Check the camera calibration and joint readings, then retry locate.",
            ));
        }
        Ok((
            self.geometry
                .frame
                .as_deref()
                .expect("validated mount root"),
            point,
        ))
    }

    pub(crate) fn observed_tips(&self, obs: &Observation) -> Result<Value, &'static str> {
        let mut tips = serde_json::Map::new();
        for (name, t) in &self.card.tips {
            let chain = &self.geometry.chains[&t.link];
            let pose = forward(Pose::at_tip(t), chain, &coordinates(chain, obs)?);
            let p = pose.position;
            if !p.into_iter().all(f64::is_finite) {
                return Err("Check the URDF dimensions and joint observations; the tip position is not finite.");
            }
            tips.insert(
                name.clone(),
                json!({"position":xyz(p),"approach":xyz(pose.orientation.approach)}),
            );
        }
        Ok(tips.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roll_is_defined_when_the_approach_reverses() {
        // docs/rcp.md:881-883. Use x as the half-turn axis, then twist
        // 45 degrees about -z. Reversing z itself contributes no roll.
        let observed = Orientation {
            approach: Z,
            across: X,
        };
        let c = std::f64::consts::FRAC_1_SQRT_2;
        let planned = Orientation {
            approach: [0., 0., -1.],
            across: [c, -c, 0.],
        };
        assert!((observed.roll_change_deg(planned) - 45.).abs() < 1e-12);
    }

    #[test]
    fn tip_pose_applies_joint_and_fixed_origins_in_the_root_frame() {
        // docs/rcp.md:772-775. With the pan at 90 degrees, the tip point
        // goes through [0, 0.2, -0.8], [-0.2, 0, -0.8], [-0.8, -0.2, 0].
        let xml = r#"<robot name="arm">
            <link name="base"/><link name="pan_link"/><link name="tip_link"/>
            <joint name="pan" type="revolute">
                <parent link="base"/><child link="pan_link"/>
                <origin xyz="1 2 3" rpy="1.5707963267948966 0 1.5707963267948966"/>
                <axis xyz="0 0 1"/>
                <limit lower="-2" upper="2" velocity="1" effort="1"/>
            </joint>
            <joint name="mount" type="fixed">
                <parent link="pan_link"/><child link="tip_link"/>
                <origin xyz="0 0.2 -0.3" rpy="0 1.5707963267948966 0"/>
            </joint>
        </robot>"#;
        let mut card: RobotCard =
            serde_yaml::from_str(include_str!("../../tests/fixtures/body-arm-card.yaml")).unwrap();
        card.groups = BTreeMap::from([("arm".into(), vec!["pan".into()])]);
        card.tips.insert(
            "arm".into(),
            Tip {
                link: "tip_link".into(),
                point: [0.5, 0., 0.],
                approach: [0., 0., -1.],
            },
        );
        let (_, _, geometry) =
            super::super::urdf::parse(std::path::Path::new("arm.urdf"), xml.as_bytes(), &card)
                .unwrap();
        assert_eq!(geometry.frame.as_deref(), Some("base"));
        let pose = forward(
            Pose::at_tip(&card.tips["arm"]),
            &geometry.chains["tip_link"],
            &[0., std::f64::consts::FRAC_PI_2],
        );
        for (got, want) in [
            (pose.position, [0.2, 1.8, 3.]),
            (pose.orientation.approach, [0., 0., -1.]),
            (pose.orientation.across, [0., 1., 0.]),
        ] {
            for (got, want) in got.into_iter().zip(want) {
                assert!((got - want).abs() < 1e-12);
            }
        }
    }
}
