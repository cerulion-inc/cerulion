// SPDX-License-Identifier: AGPL-3.0-only
//! One immutable Body built from the Robot card and URDF.

mod urdf;

use std::collections::BTreeMap;
use std::fs::File;
use std::io::Read;
use std::path::Path;

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};

use crate::RcpdError;

const MAX_SOURCE_BYTES: u64 = 1024 * 1024;

/// The parsed Body shared by the resource and tool. Its sources are read once.
#[derive(Debug, PartialEq)]
pub(crate) struct BodyView {
    card: RobotCard,
    joints: Vec<BodyJoint>,
    differences: Vec<Difference>,
    confirmation: Confirmation,
    sources: [Source; 2],
}

#[derive(Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct RobotCard {
    #[serde(rename = "schema")]
    _schema: CardSchema,
    identity: Identity,
    embodiment: String,
    groups: BTreeMap<String, Vec<String>>,
    sensors: Vec<Sensor>,
}

#[derive(Debug, PartialEq, Deserialize)]
enum CardSchema {
    #[serde(rename = "rcp.card/1")]
    V1,
}

#[derive(Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Identity {
    make: String,
    model: String,
    serial: String,
    hardware_revision: String,
    firmware: String,
}

impl Identity {
    fn unavailable(&self) -> impl Iterator<Item = &'static str> + '_ {
        [
            ("identity.make", &self.make),
            ("identity.model", &self.model),
            ("identity.serial", &self.serial),
            ("identity.hardware_revision", &self.hardware_revision),
            ("identity.firmware", &self.firmware),
        ]
        .into_iter()
        .filter_map(|(field, value)| (value == "unknown").then_some(field))
    }
}

#[derive(Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct Sensor {
    name: String,
    kind: String,
}

#[derive(Debug, PartialEq)]
struct BodyJoint {
    declared: urdf::Joint,
    group: Option<String>,
}

#[derive(Debug, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Difference {
    CardJointNotInUrdf { joint: String, group: String },
    FixedJointInCard { joint: String, group: String },
    UrdfJointNotInCard { joint: String },
    MultipleGroupMemberships { joint: String, groups: Vec<String> },
}

#[derive(Debug, PartialEq, Serialize)]
struct Confirmation {
    status: ConfirmationStatus,
    fingerprint: String,
}

#[derive(Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
enum ConfirmationStatus {
    Unconfirmed,
}

#[derive(Debug, PartialEq, Serialize)]
struct Source {
    role: &'static str,
    path: String,
    sha256: String,
}

impl BodyView {
    pub(crate) fn load(base: &Path, card_path: &str, urdf_path: &str) -> Result<Self, RcpdError> {
        let card_file = base.join(card_path);
        let card_bytes = read_source(&card_file)?;
        // Deserialize mappings before the typed card so repeated group keys fail
        // instead of overwriting a group's membership.
        let card: RobotCard = serde_yaml::from_slice(&card_bytes)
            .and_then(serde_yaml::from_value)
            .map_err(|err| invalid(&card_file, err.to_string()))?;
        let urdf_file = base.join(urdf_path);
        let urdf_bytes = read_source(&urdf_file)?;
        let urdf = urdf::parse(&urdf_file, &urdf_bytes)?;
        let (joints, differences) = reconcile(&card.groups, urdf);
        let records = [
            ("robot_card", card_path, card_bytes.as_slice()),
            ("urdf", urdf_path, urdf_bytes.as_slice()),
        ];
        Ok(Self {
            card,
            joints,
            differences,
            confirmation: Confirmation {
                status: ConfirmationStatus::Unconfirmed,
                fingerprint: fingerprint(&records),
            },
            sources: records.map(|(role, path, bytes)| Source {
                role,
                path: path.to_owned(),
                sha256: cerud::hash::sha256_hex(bytes),
            }),
        })
    }

    pub(crate) fn body_json(&self) -> Value {
        let mut joints = Vec::with_capacity(self.joints.len());
        let mut missing = Vec::new();
        for joint in &self.joints {
            let declared = &joint.declared;
            let limits = declared.limits.reported();
            let fields = declared.limits.missing_fields();
            if !fields.is_empty() {
                missing.push(json!({ "joint": declared.name, "fields": fields }));
            }
            let (position, speed_unit, effort_unit) = match limits.position {
                urdf::Position::Revolute { lower, upper } => (
                    json!({ "lower": lower, "upper": upper, "unit": "rad" }),
                    "rad/s",
                    "N*m",
                ),
                urdf::Position::Continuous => {
                    (json!({ "unbounded": true, "unit": "rad" }), "rad/s", "N*m")
                }
                urdf::Position::Prismatic { lower, upper } => (
                    json!({ "lower": lower, "upper": upper, "unit": "m" }),
                    "m/s",
                    "N",
                ),
            };
            joints.push(json!({
                "name": declared.name,
                "group": joint.group,
                "kind": limits.position.kind(),
                "position": position,
                "speed": { "max": limits.speed, "unit": speed_unit },
                "effort": { "max": limits.effort, "unit": effort_unit },
            }));
        }
        let sensors: Vec<_> = self
            .card
            .sensors
            .iter()
            .map(|sensor| json!({ "name": sensor.name, "kind": sensor.kind, "available": false }))
            .collect();
        json!({
            "schema": "rcp.body/1",
            "identity": self.card.identity,
            "embodiment": self.card.embodiment,
            "signature": "absent",
            "confirmation": self.confirmation,
            "joints": joints,
            "limits": { "complete": missing.is_empty(), "missing": missing },
            "sensors": sensors,
            "sources": self.sources,
            "differences": self.differences,
            "unavailable": self.card.identity.unavailable().collect::<Vec<_>>(),
        })
    }
}

fn reconcile(
    groups: &BTreeMap<String, Vec<String>>,
    urdf: urdf::Urdf,
) -> (Vec<BodyJoint>, Vec<Difference>) {
    let mut membership: BTreeMap<&str, Vec<&str>> = urdf
        .joints
        .iter()
        .map(|joint| (joint.name.as_str(), Vec::new()))
        .collect();
    let mut differences = Vec::new();
    for (group, joints) in groups {
        for name in joints {
            match membership.get_mut(name.as_str()) {
                Some(found) => found.push(group),
                None if urdf.fixed.contains(name) => {
                    differences.push(Difference::FixedJointInCard {
                        joint: name.clone(),
                        group: group.clone(),
                    })
                }
                None => differences.push(Difference::CardJointNotInUrdf {
                    joint: name.clone(),
                    group: group.clone(),
                }),
            }
        }
    }
    let assignments: Vec<_> = urdf
        .joints
        .iter()
        .map(|joint| match membership[joint.name.as_str()].as_slice() {
            [group] => Some((*group).to_owned()),
            [] => {
                differences.push(Difference::UrdfJointNotInCard {
                    joint: joint.name.clone(),
                });
                None
            }
            groups => {
                differences.push(Difference::MultipleGroupMemberships {
                    joint: joint.name.clone(),
                    groups: groups.iter().map(|group| (*group).to_owned()).collect(),
                });
                None
            }
        })
        .collect();
    let joints = urdf
        .joints
        .into_iter()
        .zip(assignments)
        .map(|(declared, group)| BodyJoint { declared, group })
        .collect();
    (joints, differences)
}

fn read_source(path: &Path) -> Result<Vec<u8>, RcpdError> {
    let io_error = |source| RcpdError::BodySourceRead {
        path: path.to_path_buf(),
        source,
    };
    let meta = std::fs::metadata(path).map_err(io_error)?;
    if !meta.is_file() {
        return Err(invalid(path, "expected a regular file"));
    }
    let too_large = || invalid(path, "source exceeds 1 MiB");
    if meta.len() > MAX_SOURCE_BYTES {
        return Err(too_large());
    }
    let mut bytes = Vec::new();
    File::open(path)
        .map_err(io_error)?
        .take(MAX_SOURCE_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(io_error)?;
    if bytes.len() as u64 > MAX_SOURCE_BYTES {
        return Err(too_large());
    }
    Ok(bytes)
}

fn invalid(path: &Path, reason: impl AsRef<str>) -> RcpdError {
    RcpdError::BodySourceInvalid {
        path: path.to_path_buf(),
        reason: reason.as_ref().replace(['\r', '\n'], " "),
    }
}

/// SHA-256 of the ASCII domain tag `cerulion.rcp.body\0`, then a big-endian
/// u32 format version (1) and u32 record count. Records are sorted by role:
/// `robot_card`, then `urdf`. Each contains the UTF-8 role, the UTF-8 path as
/// declared relative to the manifest and the exact file bytes, in that order.
/// Each of the three fields starts with its byte length as a big-endian u64.
fn fingerprint(records: &[(&str, &str, &[u8]); 2]) -> String {
    let mut hash = Sha256::new();
    hash.update(b"cerulion.rcp.body\0");
    hash.update(1u32.to_be_bytes());
    hash.update(2u32.to_be_bytes());
    for (role, path, bytes) in records {
        for field in [role.as_bytes(), path.as_bytes(), *bytes] {
            hash.update((field.len() as u64).to_be_bytes());
            hash.update(field);
        }
    }
    let mut text = String::with_capacity(64);
    const HEX: &[u8; 16] = b"0123456789abcdef";
    for byte in hash.finalize() {
        text.push(HEX[(byte >> 4) as usize].into());
        text.push(HEX[(byte & 15) as usize].into());
    }
    text
}

#[cfg(test)]
mod tests;
