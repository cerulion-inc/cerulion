// SPDX-License-Identifier: AGPL-3.0-only
//! One immutable Body built from the Robot card and URDF.

pub(crate) mod calibration;
pub(crate) mod kinematics;
pub(crate) mod release;
mod urdf;

use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::Read;
use std::path::Path;

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::RcpdError;

pub(crate) const BODY_URI: &str = "robot://body";
pub(crate) const DESCRIBE_ROBOT: &str = "describe_robot";
const MAX_SOURCE_BYTES: u64 = 1024 * 1024;

/// The parsed Body shared by the resource and tool. Its sources are read once.
#[derive(Debug, PartialEq)]
pub struct BodyView {
    card: RobotCard,
    geometry: kinematics::Geometry,
    joints: Vec<urdf::Joint>,
    /// Card and URDF disagreements; any one blocks motion.
    differences: Vec<Value>,
    /// `driver.cameras` names the card does not list; listed, never blocking.
    unmapped_cameras: Vec<String>,
    plan: release::Plan,
    fingerprint: String,
    sources: [Source; 2],
    available_cameras: BTreeSet<String>,
    depth_cameras: BTreeSet<String>,
}

#[derive(Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct RobotCard {
    schema: String,
    identity: Identity,
    embodiment: String,
    groups: BTreeMap<String, Vec<String>>,
    sensors: Vec<Sensor>,
    #[serde(default)]
    tips: BTreeMap<String, Tip>,
    #[serde(default)]
    grippers: BTreeMap<String, Gripper>,
}

#[derive(Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct Tip {
    link: String,
    point: [f64; 3],
    approach: [f64; 3],
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Gripper {
    pub(crate) joint: String,
    pub(crate) open: f64,
    pub(crate) closed: f64,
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
    intrinsics: Option<calibration::Intrinsics>,
    mount: Option<calibration::Mount>,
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
        let yaml_error = |err: serde_yaml::Error| body_error(&card_file, err.to_string());
        let yaml: serde_yaml::Value = serde_yaml::from_slice(&card_bytes).map_err(yaml_error)?;
        if let Some(sensors) = yaml["sensors"].as_sequence() {
            for sensor in sensors {
                for field in ["intrinsics", "mount"] {
                    if sensor.get(field).is_some_and(|v| !v.is_mapping()) {
                        return Err(body_error(
                            &card_file,
                            format!("sensors.{field} must be a map"),
                        ));
                    }
                }
            }
        }
        for key in ["groups", "tips", "grippers"] {
            if let Some(groups) = yaml[key].as_mapping() {
                for (group, entry) in groups {
                    // The typed YAML reader coerces scalar keys to strings.
                    let group = group.as_str().ok_or_else(|| {
                        body_error(&card_file, format!("{key} keys must be strings"))
                    })?;
                    if key != "groups" && !entry.is_mapping() {
                        return Err(body_error(
                            &card_file,
                            format!("{key}.{group} must be a map"),
                        ));
                    }
                }
            }
        }
        let card: RobotCard = serde_yaml::from_value(yaml).map_err(|strict| {
            // The source reader can identify the field and line on error.
            // Only the strict value reader is allowed to accept a card.
            let error = serde_yaml::from_slice::<RobotCard>(&card_bytes)
                .err()
                .unwrap_or(strict);
            yaml_error(error)
        })?;
        for sensor in &card.sensors {
            sensor.validate().map_err(|reason| {
                body_error(&card_file, format!("sensor {:?}: {reason}", sensor.name))
            })?;
        }
        if card.schema != "rcp.card/1" {
            return Err(body_error(
                &card_file,
                format!("expected rcp.card/1, got {:?}", card.schema),
            ));
        }
        for (name, populated) in [
            ("tips", !card.tips.is_empty()),
            ("grippers", !card.grippers.is_empty()),
        ] {
            if populated && card.embodiment != "arm" {
                return Err(body_error(
                    &card_file,
                    format!("{name} requires an arm Body"),
                ));
            }
        }
        let urdf_file = base.join(urdf_path);
        let urdf_bytes = read_source(&urdf_file)?;
        let (mut joints, fixed, geometry) = urdf::parse(&urdf_file, &urdf_bytes, &card)?;
        for (group, g) in &card.grippers {
            let fail = |field| body_error(&card_file, format!("grippers.{group}.{field}"));
            if !card
                .groups
                .get(group)
                .is_some_and(|names| names.as_slice() == [g.joint.as_str()])
            {
                return Err(fail("joint must be the only joint in its group"));
            }
            let joint = joints
                .iter()
                .find(|j| j.name == g.joint)
                .ok_or_else(|| fail("joint must be actuated"))?;
            for (field, value) in [("open", g.open), ("closed", g.closed)] {
                if !joint.contains_position(value) {
                    return Err(body_error(
                        &card_file,
                        format!("grippers.{group}.{field} must be inside the joint limits"),
                    ));
                }
            }
        }
        let differences = reconcile(&card.groups, &mut joints, &fixed);
        let records = [
            ("robot_card", card_path, card_bytes.as_slice()),
            ("urdf", urdf_path, urdf_bytes.as_slice()),
        ];
        Ok(Self {
            card,
            geometry,
            joints,
            differences,
            unmapped_cameras: Vec::new(),
            plan: release::Plan::Real("graph_missing"),
            fingerprint: fingerprint(&records),
            sources: records.map(|(role, path, bytes)| Source {
                role,
                path: path.to_owned(),
                sha256: cerud::hash::sha256_hex(bytes),
            }),
            available_cameras: BTreeSet::new(),
            depth_cameras: BTreeSet::new(),
        })
    }

    /// Whether the Body and workspace match a release-listed simulation.
    pub fn is_release_simulation(&self) -> bool {
        self.plan == release::Plan::Simulation
    }

    /// Why the workspace was not recognized as a release-listed simulation.
    pub fn simulation_refusal(&self) -> Option<&'static str> {
        match self.plan {
            release::Plan::Real(reason) => Some(reason),
            release::Plan::Simulation => None,
        }
    }

    pub(crate) fn gripper_names(&self) -> impl ExactSizeIterator<Item = &str> {
        self.card.grippers.keys().map(String::as_str)
    }

    pub(crate) fn gripper(&self, name: &str) -> (&Gripper, &'static str, Option<f64>) {
        let grip = &self.card.grippers[name];
        let joint = self
            .joints
            .iter()
            .find(|j| j.name == grip.joint)
            .expect("validated gripper joint");
        let (unit, max) = joint.speed_limit();
        (grip, unit, max)
    }

    pub(crate) fn tip_names(&self) -> impl ExactSizeIterator<Item = &str> {
        self.card.tips.keys().map(String::as_str)
    }

    pub(crate) fn is_arm(&self) -> bool {
        self.card.embodiment == "arm"
    }

    pub(crate) fn camera_calibration(
        &self,
        name: &str,
    ) -> Option<(calibration::Intrinsics, &calibration::Mount)> {
        if !self.depth_cameras.contains(name) {
            return None;
        }
        let sensor = self.card.sensors.iter().find(|s| s.name == name)?;
        Some((sensor.intrinsics?, sensor.mount.as_ref()?))
    }

    pub(crate) fn reconcile_cameras(
        &mut self,
        cameras: &BTreeMap<String, String>,
        depth: &BTreeMap<String, String>,
    ) -> Result<(), String> {
        for name in depth.keys() {
            let mut sensors = self.card.sensors.iter().filter(|s| &s.name == name);
            if !sensors
                .next()
                .is_some_and(|s| s.kind == "camera" && s.intrinsics.is_some() && s.mount.is_some())
                || sensors.next().is_some()
            {
                return Err(format!(
                    "driver.depth camera {name:?} needs one card camera with intrinsics and mount"
                ));
            }
            self.depth_cameras.insert(name.clone());
        }
        for name in cameras.keys() {
            if self
                .card
                .sensors
                .iter()
                .any(|sensor| sensor.kind == "camera" && sensor.name == *name)
            {
                self.available_cameras.insert(name.clone());
            } else {
                self.unmapped_cameras.push(name.clone());
            }
        }
        Ok(())
    }

    pub(crate) fn motion_ready(&self) -> Result<(), (&'static str, &'static str)> {
        if !self.differences.is_empty() {
            return Err(("body_mismatch", "the Robot card and URDF disagree"));
        }
        if !self.is_release_simulation() {
            return Err(("body_unconfirmed", "the Body is not confirmed for motion"));
        }
        Ok(())
    }

    pub(crate) fn judge(
        &self,
        targets: &cerulion_rcp::IndexMap<String, cerulion_rcp::JointTarget>,
    ) -> Result<(), (&'static str, &'static str)> {
        let joints = targets
            .iter()
            .map(|(name, target)| {
                self.joints
                    .iter()
                    .find(|joint| &joint.name == name)
                    .map(|joint| (joint, target))
                    .ok_or(("unknown_joint", "a target is not an actuated Body joint"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        self.motion_ready()?;
        let complete = joints
            .into_iter()
            .map(|(joint, target)| {
                joint.actuation().map(|limits| (limits, target)).ok_or((
                    "limits_missing",
                    "an actuated joint is missing a URDF limit",
                ))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if complete.into_iter().any(|(limits, target)| {
            limits
                .position
                .is_some_and(|(lo, hi)| !(lo..=hi).contains(&target.position))
                || !(target.speed > 0.0 && target.speed <= limits.speed)
        }) {
            return Err((
                "out_of_limits",
                "a position or speed lies outside the URDF limits",
            ));
        }
        Ok(())
    }

    pub(crate) fn target_schema(&self) -> BTreeMap<&str, Value> {
        self.joints
            .iter()
            .map(|joint| {
                let mut position = json!({"type":"number"});
                let mut speed = json!({"type":"number","exclusiveMinimum":0});
                if let Some(limits) = joint.actuation() {
                    if let Some((lo, hi)) = limits.position {
                        position["minimum"] = json!(lo);
                        position["maximum"] = json!(hi);
                    }
                    speed["maximum"] = json!(limits.speed);
                }
                (
                    joint.name.as_str(),
                    json!({"type":"object","additionalProperties":false,
                "required":["position","speed"],"properties":{"position":position,"speed":speed}}),
                )
            })
            .collect()
    }

    /// Confirm a hand-written Body fixture to exercise motion admission over MCP.
    #[cfg(feature = "test-helpers")]
    #[doc(hidden)]
    pub fn confirm_for_test(&mut self) {
        self.plan = release::Plan::Simulation;
    }

    /// The `rcp.body/1` document sent by both MCP reads.
    pub fn body_json(&self) -> Value {
        let missing: Vec<_> = self
            .joints
            .iter()
            .filter_map(|joint| {
                let fields = joint.missing_fields();
                (!fields.is_empty()).then(|| json!({ "joint": joint.name, "fields": fields }))
            })
            .collect();
        let sensors: Vec<_> = self
            .card
            .sensors
            .iter()
            .map(|sensor| {
                let mut entry = json!({"name":sensor.name, "kind":sensor.kind,
                    "available":self.available_cameras.contains(&sensor.name) && sensor.kind == "camera"});
                if sensor.kind == "camera" {
                    entry["intrinsics"] = json!(sensor.intrinsics);
                    entry["mount"] = json!(sensor.mount);
                    entry["depth"] = json!(self.depth_cameras.contains(&sensor.name));
                }
                entry
            })
            .collect();
        let mut doc = json!({
            "schema": "rcp.body/1",
            "identity": self.card.identity,
            "embodiment": self.card.embodiment,
            "signature": "absent",
            "confirmation": { "status": self.plan.confirmation(), "fingerprint": self.fingerprint },
            "joints": self.joints.iter().map(urdf::Joint::json).collect::<Vec<_>>(),
            "limits": { "complete": missing.is_empty(), "missing": missing },
            "sensors": sensors,
            "sources": self.sources,
            "differences": self.differences.iter().cloned().chain(self.unmapped_cameras.iter()
                .map(|camera| json!({"kind":"camera_not_in_card","camera":camera})))
                .collect::<Vec<_>>(),
            "unavailable": self.card.identity.unavailable().collect::<Vec<_>>(),
        });
        if self.is_arm() {
            doc["frame"] = json!(self.geometry.frame);
            doc["tips"] = self.card.tips.iter().map(|(group,t)| json!({"group":group,"link":t.link,"point":t.point,"approach":t.approach})).collect();
            doc["grippers"] = self.card.grippers.iter().map(|(group,g)| json!({"group":group,"joint":g.joint,"open":g.open,"closed":g.closed})).collect();
        }
        doc
    }
}

fn reconcile(
    groups: &BTreeMap<String, Vec<String>>,
    joints: &mut [urdf::Joint],
    fixed: &BTreeSet<String>,
) -> Vec<Value> {
    let names: BTreeSet<_> = joints.iter().map(|joint| joint.name.as_str()).collect();
    let mut memberships = BTreeMap::<&str, Vec<&str>>::new();
    let mut differences = Vec::new();
    for (group, entries) in groups {
        for name in entries {
            if names.contains(name.as_str()) {
                memberships.entry(name).or_default().push(group);
            } else {
                let kind = if fixed.contains(name) {
                    "fixed_joint_in_card"
                } else {
                    "card_joint_not_in_urdf"
                };
                differences.push(json!({ "kind": kind, "joint": name, "group": group }));
            }
        }
    }
    for joint in joints {
        match memberships.remove(joint.name.as_str()).as_deref() {
            Some([group]) => joint.group = Some((*group).into()),
            None => {
                differences.push(json!({ "kind": "urdf_joint_not_in_card", "joint": joint.name }))
            }
            Some(groups) => differences.push(json!({
                "kind": "multiple_group_memberships", "joint": joint.name, "groups": groups,
            })),
        }
    }
    differences
}

fn read_source(path: &Path) -> Result<Vec<u8>, RcpdError> {
    let io_error = |e| body_error(path, format!("cannot read: {e}"));
    let meta = std::fs::metadata(path).map_err(io_error)?;
    if !meta.is_file() {
        return Err(body_error(path, "expected a regular file"));
    }
    let mut bytes = Vec::new();
    File::open(path)
        .map_err(io_error)?
        .take(MAX_SOURCE_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(io_error)?;
    if bytes.len() as u64 > MAX_SOURCE_BYTES {
        return Err(body_error(path, "source exceeds 1 MiB"));
    }
    Ok(bytes)
}

pub(crate) fn body_error(path: &Path, reason: impl AsRef<str>) -> RcpdError {
    RcpdError::Body {
        path: path.to_path_buf(),
        reason: reason.as_ref().replace(['\r', '\n'], " "),
    }
}

// Domain, big-endian u32 version and count, then role-sorted records of
// role, declared path and bytes, each with its big-endian u64 byte length.
fn fingerprint(records: &[(&str, &str, &[u8])]) -> String {
    let mut preimage = b"cerulion.rcp.body\0".to_vec();
    preimage.extend(1u32.to_be_bytes());
    preimage.extend((records.len() as u32).to_be_bytes());
    for (role, path, bytes) in records {
        for field in [role.as_bytes(), path.as_bytes(), *bytes] {
            preimage.extend((field.len() as u64).to_be_bytes());
            preimage.extend(field);
        }
    }
    cerud::hash::sha256_hex(&preimage)
}

#[cfg(test)]
mod tests;

impl BodyView {
    pub(crate) fn discovery_reference(&self) -> crate::discovery::DeclaredReference {
        use crate::discovery::{DeclaredJointSpec, DeclaredReference, DeclaredScrewSpec};

        let joints = self
            .joints
            .iter()
            .map(|joint| {
                let limits = joint.json();
                let name = joint.name.clone();
                (
                    name.clone(),
                    DeclaredJointSpec {
                        name,
                        kind: limits["kind"]
                            .as_str()
                            .expect("joint kind is a string")
                            .to_owned(),
                        lower: limits["position"]["lower"].as_f64(),
                        upper: limits["position"]["upper"].as_f64(),
                        speed_max: joint.speed_limit().1,
                    },
                )
            })
            .collect();
        let screws = self
            .geometry
            .joint_screws()
            .iter()
            .map(|(name, screw)| {
                (
                    name.clone(),
                    DeclaredScrewSpec {
                        name: screw.name.clone(),
                        kind: screw.kind.to_owned(),
                        parent_joint: screw.parent_joint.clone(),
                        axis_root: screw.axis_root,
                        point_root: screw.point_root,
                    },
                )
            })
            .collect();
        DeclaredReference {
            status: self.plan.confirmation().to_owned(),
            root_frame: self.geometry.frame.clone().unwrap_or_default(),
            joints,
            screws,
        }
    }
}
