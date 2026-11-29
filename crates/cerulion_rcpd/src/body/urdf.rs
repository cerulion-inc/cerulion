// SPDX-License-Identifier: AGPL-3.0-only
//! URDF joint declarations and limits.

use std::collections::BTreeSet;
use std::path::Path;

use roxmltree::{Document, Node, ParsingOptions};
use serde_json::{json, Value};

use crate::RcpdError;

#[derive(Debug, PartialEq)]
pub(super) struct Joint {
    pub(super) name: String,
    pub(super) group: Option<String>,
    kind: Kind,
    lower: Option<f64>,
    upper: Option<f64>,
    speed: Option<f64>,
    effort: Option<f64>,
}

#[derive(Debug, Copy, Clone, PartialEq)]
enum Kind {
    Revolute,
    Continuous,
    Prismatic,
}

impl Joint {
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
        let (kind, unit, speed, effort) = match self.kind {
            Kind::Revolute => ("revolute", "rad", "rad/s", "N*m"),
            Kind::Continuous => ("continuous", "rad", "rad/s", "N*m"),
            Kind::Prismatic => ("prismatic", "m", "m/s", "N"),
        };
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
) -> Result<(Vec<Joint>, BTreeSet<String>), RcpdError> {
    let xml = std::str::from_utf8(bytes).map_err(|err| super::body_error(path, err.to_string()))?;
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
        let kind = match joint.attribute("type") {
            Some("fixed") => {
                fixed.insert(name.to_owned());
                continue;
            }
            Some("continuous") => Kind::Continuous,
            Some("revolute") => Kind::Revolute,
            Some("prismatic") => Kind::Prismatic,
            Some(other) => return Err(fail(&format!("unsupported joint type {other:?}"))),
            None => return Err(fail("missing joint type")),
        };
        if joint.children().any(|node| tag(node, "mimic")) {
            return Err(fail("mimic joints are not supported"));
        }
        if kind != Kind::Continuous && lower.zip(upper).is_some_and(|(lo, hi)| lo > hi) {
            return Err(fail("lower limit exceeds upper limit"));
        }
        joints.push(Joint {
            name: name.to_owned(),
            group: None,
            kind,
            lower,
            upper,
            speed: speed.filter(|n| *n > 0.0),
            effort: effort.filter(|n| *n > 0.0),
        });
    }
    Ok((joints, fixed))
}

fn tag(node: Node<'_, '_>, name: &str) -> bool {
    node.has_tag_name(name) && node.tag_name().namespace().is_none()
}
