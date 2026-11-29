// SPDX-License-Identifier: AGPL-3.0-only
//! Tool points and directions fixed to a URDF link.

pub(crate) mod inverse;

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
        Ok(Self { frame, chains })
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
        chain.push(Segment {
            joint: joint
                .attribute("name")
                .filter(|_| joint.attribute("type") != Some("fixed"))
                .map(str::to_owned),
            slide: joint.attribute("type") == Some("prismatic"),
            axis: if joint.attribute("type") == Some("fixed") {
                X
            } else {
                unit(vector("axis", "xyz", X)?).ok_or_else(|| fail("link: invalid axis.xyz"))?
            },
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

fn forward(tip: &Tip, chain: &[Segment], q: &[f64]) -> (V, V) {
    let mut point = tip.point;
    let mut dir = unit(tip.approach).expect("validated approach");
    for (s, &angle) in chain.iter().zip(q) {
        point = s.point_to_parent(point, angle);
        dir = s.orient(dir, angle);
    }
    (point, dir)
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
            let (p, a) = forward(t, chain, &coordinates(chain, obs)?);
            if !p.into_iter().all(f64::is_finite) {
                return Err("Check the URDF dimensions and joint observations; the tip position is not finite.");
            }
            tips.insert(name.clone(), json!({"position":xyz(p),"approach":xyz(a)}));
        }
        Ok(tips.into())
    }
}
