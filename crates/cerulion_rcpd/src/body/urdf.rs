// SPDX-License-Identifier: AGPL-3.0-only
//! URDF joint declarations; complete limits have no absent fields.

use std::collections::BTreeSet;
use std::path::Path;

use roxmltree::{Document, Node, ParsingOptions};
use serde::Serialize;

use crate::RcpdError;

const MAX_DEPTH: usize = 128;

#[derive(Debug, PartialEq)]
pub(super) struct Joint {
    pub(super) name: String,
    pub(super) limits: Limits,
}

pub(super) struct Urdf {
    pub(super) joints: Vec<Joint>,
    pub(super) fixed: BTreeSet<String>,
}

#[derive(Debug, PartialEq)]
pub(super) enum Limits {
    Complete(LimitSet<Finite, Positive>),
    Missing(ReportedLimits),
}

type ReportedLimits = LimitSet<Option<Finite>, Option<Positive>>;

#[derive(Debug, Copy, Clone, PartialEq, PartialOrd, Serialize)]
#[serde(transparent)]
pub(super) struct Finite(f64);

#[derive(Debug, Copy, Clone, PartialEq, Serialize)]
#[serde(transparent)]
pub(super) struct Positive(Finite);

#[derive(Debug, Copy, Clone, PartialEq)]
pub(super) struct LimitSet<P, M> {
    pub(super) position: Position<P>,
    pub(super) speed: M,
    pub(super) effort: M,
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub(super) enum Position<T> {
    Revolute { lower: T, upper: T },
    Continuous,
    Prismatic { lower: T, upper: T },
}

impl<T> Position<T> {
    pub(super) fn kind(&self) -> &'static str {
        match self {
            Self::Revolute { .. } => "revolute",
            Self::Continuous => "continuous",
            Self::Prismatic { .. } => "prismatic",
        }
    }
}

impl Limits {
    fn from_reported(reported: ReportedLimits) -> Self {
        let position = match reported.position {
            Position::Revolute { lower, upper } => lower
                .zip(upper)
                .map(|(lower, upper)| Position::Revolute { lower, upper }),
            Position::Continuous => Some(Position::Continuous),
            Position::Prismatic { lower, upper } => lower
                .zip(upper)
                .map(|(lower, upper)| Position::Prismatic { lower, upper }),
        };
        match (position, reported.speed, reported.effort) {
            (Some(position), Some(speed), Some(effort)) => Self::Complete(LimitSet {
                position,
                speed,
                effort,
            }),
            _ => Self::Missing(reported),
        }
    }

    pub(super) fn reported(&self) -> ReportedLimits {
        match *self {
            Self::Complete(LimitSet {
                position,
                speed,
                effort,
            }) => LimitSet {
                position: match position {
                    Position::Revolute { lower, upper } => Position::Revolute {
                        lower: Some(lower),
                        upper: Some(upper),
                    },
                    Position::Continuous => Position::Continuous,
                    Position::Prismatic { lower, upper } => Position::Prismatic {
                        lower: Some(lower),
                        upper: Some(upper),
                    },
                },
                speed: Some(speed),
                effort: Some(effort),
            },
            Self::Missing(reported) => reported,
        }
    }

    pub(super) fn missing_fields(&self) -> Vec<&'static str> {
        let Self::Missing(limits) = self else {
            return Vec::new();
        };
        let mut fields = Vec::new();
        if let Position::Revolute { lower, upper } | Position::Prismatic { lower, upper } =
            limits.position
        {
            if lower.is_none() {
                fields.push("lower");
            }
            if upper.is_none() {
                fields.push("upper");
            }
        }
        if limits.speed.is_none() {
            fields.push("velocity");
        }
        if limits.effort.is_none() {
            fields.push("effort");
        }
        fields
    }
}

pub(super) fn parse(path: &Path, bytes: &[u8]) -> Result<Urdf, RcpdError> {
    let xml = std::str::from_utf8(bytes).map_err(|err| super::invalid(path, err.to_string()))?;
    if exceeds_depth(xml) {
        return Err(super::invalid(path, "XML nesting exceeds 128 elements"));
    }
    let document = Document::parse_with_options(
        xml,
        ParsingOptions {
            allow_dtd: false,
            nodes_limit: 1024,
        },
    )
    .map_err(|err| super::invalid(path, err.to_string()))?;
    let root = document.root_element();
    if !tag(root, "robot") {
        return Err(super::invalid(path, "expected a robot root element"));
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
            .ok_or_else(|| super::invalid(path, "joint has no name"))?;
        let fail = |reason: &str| super::invalid(path, format!("joint {name:?}: {reason}"));
        if !seen.insert(name) {
            return Err(fail("duplicate name"));
        }
        let mut limits = joint.children().filter(|&node| tag(node, "limit"));
        let limit = limits.next();
        if limits.next().is_some() {
            return Err(fail("more than one limit element"));
        }
        let lower = number(path, name, limit, "lower")?;
        let upper = number(path, name, limit, "upper")?;
        let speed = positive(number(path, name, limit, "velocity")?);
        let effort = positive(number(path, name, limit, "effort")?);
        let kind = joint.attribute("type");
        let position = match kind {
            Some("fixed") => {
                fixed.insert(name.to_owned());
                continue;
            }
            Some("continuous") => Position::Continuous,
            Some("revolute" | "prismatic") => {
                if lower.zip(upper).is_some_and(|(lower, upper)| lower > upper) {
                    return Err(fail("lower limit exceeds upper limit"));
                }
                if kind == Some("revolute") {
                    Position::Revolute { lower, upper }
                } else {
                    Position::Prismatic { lower, upper }
                }
            }
            Some(other) => return Err(fail(&format!("unsupported joint type {other:?}"))),
            None => return Err(fail("missing joint type")),
        };
        if joint.children().any(|node| tag(node, "mimic")) {
            return Err(fail("mimic joints are not supported"));
        }
        joints.push(Joint {
            name: name.to_owned(),
            limits: Limits::from_reported(LimitSet {
                position,
                speed,
                effort,
            }),
        });
    }
    Ok(Urdf { joints, fixed })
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

fn tag(node: Node<'_, '_>, name: &str) -> bool {
    node.has_tag_name(name) && node.tag_name().namespace().is_none()
}

fn positive(number: Option<Finite>) -> Option<Positive> {
    number.filter(|n| n.0 > 0.0).map(Positive)
}

fn number(
    path: &Path,
    joint: &str,
    limit: Option<Node<'_, '_>>,
    attribute: &'static str,
) -> Result<Option<Finite>, RcpdError> {
    let Some(text) = limit.and_then(|node| node.attribute(attribute)) else {
        return Ok(None);
    };
    let number = text.trim().parse::<f64>().map_err(|_| {
        super::invalid(
            path,
            format!("joint {joint:?} limit {attribute} is not a number"),
        )
    })?;
    if !number.is_finite() {
        return Err(RcpdError::NonFiniteJointLimit {
            path: path.to_path_buf(),
            joint: joint.to_owned(),
            attribute,
        });
    }
    Ok(Some(Finite(number)))
}
