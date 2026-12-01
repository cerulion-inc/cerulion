// SPDX-License-Identifier: AGPL-3.0-only
//! URDF joint declarations and limits.

use std::collections::BTreeSet;
use std::path::Path;

use roxmltree::{Document, Node, ParsingOptions};
use serde_json::{json, Value};

use crate::RcpdError;

const MAX_DEPTH: usize = 128;

#[derive(Debug, PartialEq)]
pub(super) struct Joint {
    pub(super) name: String,
    pub(super) group: Option<String>,
    pub(super) mimic: Option<Mimic>,
    kind: Kind,
    lower: Option<f64>,
    upper: Option<f64>,
    speed: Option<f64>,
    effort: Option<f64>,
}

#[derive(Debug, PartialEq)]
pub(super) struct Mimic {
    pub(super) joint: String,
    multiplier: f64,
    offset: f64,
}

impl Mimic {
    fn parse(node: Node<'_, '_>, follower: &str) -> Result<Self, &'static str> {
        let joint = node
            .attribute("joint")
            .filter(|name| !name.trim().is_empty() && *name != follower)
            .ok_or("mimic joints need a nonempty target other than themselves")?;
        let number = |name, default| match node.attribute(name) {
            Some(raw) => raw.trim().parse::<f64>().ok().filter(|v| v.is_finite()),
            None => Some(default),
        };
        Ok(Self {
            joint: joint.to_owned(),
            multiplier: number("multiplier", 1.0)
                .filter(|&v| v != 0.0)
                .ok_or("mimic joints need a finite nonzero multiplier")?,
            offset: number("offset", 0.0).ok_or("mimic joints need a finite offset")?,
        })
    }

    pub(super) fn apply(&self, position: f64) -> f64 {
        self.multiplier * position + self.offset
    }

    pub(super) fn speed_scale(&self) -> f64 {
        self.multiplier.abs()
    }

    pub(super) fn speed(&self, leader_speed: f64) -> f64 {
        leader_speed * self.speed_scale()
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
enum Kind {
    Revolute,
    Continuous,
    Prismatic,
}

pub(super) struct Actuation {
    pub(super) position: Option<(f64, f64)>,
    pub(super) speed: f64,
}

impl Joint {
    fn units(&self) -> (&'static str, &'static str, &'static str, &'static str) {
        match self.kind {
            Kind::Revolute => ("revolute", "rad", "rad/s", "N*m"),
            Kind::Continuous => ("continuous", "rad", "rad/s", "N*m"),
            Kind::Prismatic => ("prismatic", "m", "m/s", "N"),
        }
    }

    pub(super) fn speed_limit(&self) -> (&'static str, Option<f64>) {
        (self.units().2, self.speed)
    }

    pub(super) fn contains_position(&self, value: f64) -> bool {
        value.is_finite()
            && (self.kind == Kind::Continuous
                || self
                    .lower
                    .zip(self.upper)
                    .is_some_and(|(lo, hi)| (lo..=hi).contains(&value)))
    }

    pub(super) fn actuation(&self) -> Option<Actuation> {
        self.effort?;
        Some(Actuation {
            position: if self.kind == Kind::Continuous {
                None
            } else {
                Some((self.lower?, self.upper?))
            },
            speed: self.speed?,
        })
    }

    pub(super) fn missing_fields(&self) -> Vec<&'static str> {
        let bounded = self.kind != Kind::Continuous;
        [
            (bounded && self.lower.is_none(), "lower"),
            (bounded && self.upper.is_none(), "upper"),
            (self.speed.is_none(), "velocity"),
            (self.effort.is_none(), "effort"),
        ]
        .into_iter()
        .filter_map(|(missing, field)| missing.then_some(field))
        .collect()
    }

    pub(super) fn json(&self) -> Value {
        let (kind, unit, speed, effort) = self.units();
        let position = if self.kind == Kind::Continuous {
            json!({ "unbounded": true, "unit": unit })
        } else {
            json!({ "lower": self.lower, "upper": self.upper, "unit": unit })
        };
        json!({
            "name": self.name, "group": self.group, "kind": kind, "position": position,
            "speed": { "max": self.speed, "unit": speed },
            "effort": { "max": self.effort, "unit": effort },
        })
    }
}

pub(super) fn parse(
    path: &Path,
    bytes: &[u8],
    card: &super::RobotCard,
) -> Result<(Vec<Joint>, BTreeSet<String>, super::kinematics::Geometry), RcpdError> {
    let xml = std::str::from_utf8(bytes).map_err(|err| super::body_error(path, err.to_string()))?;
    if exceeds_depth(xml) {
        return Err(super::body_error(path, "XML nesting exceeds 128 elements"));
    }
    let document = Document::parse_with_options(
        xml,
        ParsingOptions {
            allow_dtd: false,
            nodes_limit: 1024,
        },
    )
    .map_err(|err| super::body_error(path, err.to_string()))?;
    let root = document.root_element();
    if !tag(root, "robot") {
        return Err(super::body_error(path, "expected a robot root element"));
    }
    let mut seen = BTreeSet::new();
    let mut fixed = BTreeSet::new();
    let mut joints = Vec::new();
    // Only direct children are declarations. For example, a transmission may
    // have its own nested <joint> element that names an existing joint.
    for joint in root.children().filter(|&node| tag(node, "joint")) {
        let name = joint
            .attribute("name")
            .filter(|n| !n.trim().is_empty())
            .ok_or_else(|| super::body_error(path, "joint has no name"))?;
        let fail = |reason: &str| super::body_error(path, format!("joint {name:?}: {reason}"));
        if !seen.insert(name) {
            return Err(fail("duplicate name"));
        }
        let mut limits = joint.children().filter(|&node| tag(node, "limit"));
        let [limit, extra] = [limits.next(), limits.next()];
        if extra.is_some() {
            return Err(fail("more than one limit element"));
        }
        let field = |attribute| {
            let Some(raw) = limit.and_then(|node| node.attribute(attribute)) else {
                return Ok(None);
            };
            let number = raw
                .trim()
                .parse::<f64>()
                .map_err(|_| fail(&format!("limit {attribute} is not a number")))?;
            if !number.is_finite() {
                return Err(super::body_error(
                    path,
                    format!("joint {name:?} limit {attribute} is not finite"),
                ));
            }
            Ok(Some(number))
        };
        let (lower, upper) = (field("lower")?, field("upper")?);
        let (speed, effort) = (field("velocity")?, field("effort")?);
        let mut mimics = joint.children().filter(|&node| tag(node, "mimic"));
        let mimic = mimics
            .next()
            .map(|node| Mimic::parse(node, name))
            .transpose()
            .map_err(fail)?;
        if mimics.next().is_some() {
            return Err(fail("mimic joints may have only one mimic element"));
        }
        let kind = match joint.attribute("type") {
            Some("fixed") => {
                if mimic.is_some() {
                    return Err(fail("mimic joints must be actuated"));
                }
                fixed.insert(name.to_owned());
                continue;
            }
            Some("continuous") => Kind::Continuous,
            Some("revolute") => Kind::Revolute,
            Some("prismatic") => Kind::Prismatic,
            Some(other) => return Err(fail(&format!("unsupported joint type {other:?}"))),
            None => return Err(fail("missing joint type")),
        };
        if kind != Kind::Continuous && lower.zip(upper).is_some_and(|(lo, hi)| lo > hi) {
            return Err(fail("lower limit exceeds upper limit"));
        }
        joints.push(Joint {
            name: name.to_owned(),
            group: None,
            mimic,
            kind,
            lower,
            upper,
            speed: speed.filter(|n| *n > 0.0),
            effort: effort.filter(|n| *n > 0.0),
        });
    }
    for joint in &joints {
        if joint.mimic.as_ref().is_some_and(|mimic| {
            !joints
                .iter()
                .any(|leader| leader.name == mimic.joint && leader.mimic.is_none())
        }) {
            return Err(super::body_error(path, format!(
                "joint {:?}: mimic joints need an actuated target that does not mimic another joint",
                joint.name
            )));
        }
    }
    Ok((
        joints,
        fixed,
        super::kinematics::Geometry::load(root, card).map_err(|e| super::body_error(path, e))?,
    ))
}

/// Bound nesting before roxmltree recurses. This counts tags and leaves
/// validation to the parser, which stops at unclosed or invalid markup.
fn exceeds_depth(mut xml: &str) -> bool {
    let mut depth = 0usize;
    while let Some((_, rest)) = xml.split_once('<') {
        if let Some((rest, end)) = rest
            .strip_prefix("!--")
            .map(|s| (s, "-->"))
            .or_else(|| rest.strip_prefix("![CDATA[").map(|s| (s, "]]>")))
            .or_else(|| rest.strip_prefix('?').map(|s| (s, "?>")))
        {
            let Some((_, tail)) = rest.split_once(end) else {
                break;
            };
            xml = tail;
            continue;
        }
        if rest.starts_with('!') {
            // DTDs and other declarations are refused by the parser.
            break;
        }
        let mut quote = None;
        let end = rest.bytes().position(|byte| match (quote, byte) {
            (Some(open), close) if open == close => {
                quote = None;
                false
            }
            (None, b'\'' | b'"') => {
                quote = Some(byte);
                false
            }
            (None, b'>') => true,
            _ => false,
        });
        let Some(end) = end else {
            break;
        };
        if rest.starts_with('/') {
            depth = depth.saturating_sub(1);
        } else if depth == MAX_DEPTH {
            return true;
        } else if !rest[..end].ends_with('/') {
            depth += 1;
        }
        xml = &rest[end + 1..];
    }
    false
}

pub(super) fn tag(node: Node<'_, '_>, name: &str) -> bool {
    node.has_tag_name(name) && node.tag_name().namespace().is_none()
}
