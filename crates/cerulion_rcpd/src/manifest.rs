// SPDX-License-Identifier: AGPL-3.0-only
//! The `rcp.yaml` manifest.
//!
//! ```yaml
//! robot: go2            # optional; defaults to the graph prefix, then the host name
//! graph: graphs/go2.yaml # optional; relative to the manifest's directory
//! journal:              # optional; these are the defaults
//!   calls_topic: /rcp/calls
//!   results_topic: /rcp/results
//! state:                # optional; each entry is served as robot://state/{name}
//!   - name: arm
//!     topic: /arm/state
//! limits:               # optional; these are the defaults
//!   estop_clear: agent  # agent | operator
//!   irreversible: allow # allow | refuse
//! eyes:                 # optional; see crate::eye::config
//!   jev: { frame_topic: /wrist/image, question_sets: [ ... ] }
//! tools:                # optional; only listed tools and the built-ins exist
//!   - name: arm.step
//!     description: Advance the arm one control period toward a joint target.
//!     safety_class: reversible # read | reversible | irreversible
//!     timeout_ms: 2000
//!     input_schema: { type: object, properties: { ... }, required: [ ... ] }
//! ```
//!
//! Unknown keys are refused, so a typo never silently drops a setting.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde::Deserialize;

use crate::body::{body_error, release, DESCRIBE_ROBOT};
use crate::discovery::{DiscoverySettings, JointCage, ProbeCage, ProbeUnit};
use crate::eye::config::EyesConfig;
use crate::journal::{DISCOVERY_POSES, DRIVER_OBSERVATION};
use crate::tools::arm::{self, STATE};
use crate::tools::discover::{DISCOVER_BODY, PROBE_JOINT};
use crate::tools::{locate::LOCATE, look::LOOK};
use crate::{BodyView, Rcp, RcpdError};

const BODY_REQUIRES_RCP2: &str = "`body` requires CERULION_RCP=2";
const DRIVER_REQUIRES_RCP2: &str = "`driver` requires CERULION_RCP=2";
const DEFAULT_CARD: &str = "body/robot-card.yaml";
const DEFAULT_URDF: &str = "body/robot.urdf";

/// The manifest as written.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RcpManifest {
    /// The robot identity served in the graph document.
    #[serde(default)]
    pub robot: Option<String>,
    /// The graph YAML whose nodes the graph document lists.
    #[serde(default)]
    pub graph: Option<PathBuf>,
    /// Where tool calls are journaled and answered.
    #[serde(default)]
    pub journal: JournalConfig,
    /// Who may clear the e-stop, and whether irreversible tools load.
    #[serde(default)]
    pub limits: Limits,
    /// String topics served as `robot://state/{name}` resources.
    #[serde(default)]
    pub state: Vec<StateResource>,
    /// The tools an agent may call. Anything not listed does not exist.
    #[serde(default)]
    pub tools: Vec<ToolSpec>,
    /// Instruments that answer the graph's asks; see [`crate::eye`].
    #[serde(default)]
    pub eyes: EyesConfig,
    // Retain explicit null so RCP 1 rejects the key before interpreting its value.
    #[serde(default, deserialize_with = "present_yaml")]
    body: Option<serde_yaml::Value>,
    #[serde(default, deserialize_with = "present_yaml")]
    driver: Option<serde_yaml::Value>,
    #[serde(default, deserialize_with = "present_yaml")]
    discovery: Option<serde_yaml::Value>,
}

fn present_yaml<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<serde_yaml::Value>, D::Error> {
    serde_yaml::Value::deserialize(deserializer).map(Some)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BodyPaths {
    card: String,
    urdf: String,
}

/// Driver connections configured by an RCP 2 manifest.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DriverConfig {
    /// Where command frames are published.
    pub command_topic: String,
    /// Where the driver publishes terminal outcomes.
    pub outcome_topic: String,
    /// Where the driver publishes measured observations.
    pub observation_topic: String,
    /// Experimental map from camera names to compressed image topics.
    #[serde(default)]
    pub cameras: BTreeMap<String, String>,
    /// Registered optical-axis depth topics, keyed by the corresponding colour camera.
    #[serde(default)]
    pub depth: BTreeMap<String, String>,
}

/// The opt-in RCP 2 discovery settings.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DiscoveryConfig {
    /// Allow a driver without a declared Body.
    pub allow_without_body: bool,
    /// The optional calibrated body poses source.
    pub poses: Option<DiscoveryPosesConfig>,
    /// Omit to allow passive discovery only.
    pub probe: Option<DiscoveryProbeConfig>,
}

impl DiscoveryConfig {
    /// The cage settings used by the discovery ledger.
    pub fn settings(&self) -> DiscoverySettings {
        self.probe
            .as_ref()
            .map_or_else(DiscoverySettings::default, |p| DiscoverySettings {
                probe: ProbeCage {
                    joints: p.joints.clone(),
                    settle_ms: p.settle_ms,
                    max_probes: p.max_probes,
                    min_obs_periods: p.min_obs_periods,
                },
                unit_defaults: p
                    .unit_defaults
                    .iter()
                    .map(|(&unit, limits)| {
                        let ProbeLimits {
                            max_step,
                            max_speed,
                            max_effort_delta,
                            max_travel,
                        } = *limits;
                        (
                            unit,
                            JointCage {
                                unit,
                                max_step,
                                max_speed,
                                max_effort_delta,
                                max_travel,
                            },
                        )
                    })
                    .collect(),
            })
    }

    /// Whether the probe tool is available.
    pub fn probing_enabled(&self) -> bool {
        self.probe.is_some()
    }
}

/// The topic and optional reference body for pose evidence.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DiscoveryPosesConfig {
    /// The topic carrying `PoseFrame` JSON in `std_msgs/String`.
    pub topic: String,
    /// Express poses relative to this named body when present.
    pub base: Option<String>,
}

/// Manifest settings for joint probes.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DiscoveryProbeConfig {
    joints: BTreeMap<String, JointCage>,
    unit_defaults: BTreeMap<ProbeUnit, ProbeLimits>,
    settle_ms: u64,
    max_probes: u32,
    min_obs_periods: u32,
}

impl Default for DiscoveryProbeConfig {
    fn default() -> Self {
        let ProbeCage {
            joints,
            settle_ms,
            max_probes,
            min_obs_periods,
        } = ProbeCage::default();
        Self {
            joints,
            unit_defaults: BTreeMap::new(),
            settle_ms,
            max_probes,
            min_obs_periods,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct ProbeLimits {
    max_step: f64,
    max_speed: f64,
    max_effort_delta: f64,
    max_travel: f64,
}

/// The topic pair a tool call travels on.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JournalConfig {
    /// Every tool call is published here as one `std_msgs/String` JSON frame.
    #[serde(default = "default_calls_topic")]
    pub calls_topic: String,
    /// The graph answers each call here, echoing its `call_id`.
    #[serde(default = "default_results_topic")]
    pub results_topic: String,
}

impl Default for JournalConfig {
    fn default() -> Self {
        Self {
            calls_topic: default_calls_topic(),
            results_topic: default_results_topic(),
        }
    }
}

fn default_calls_topic() -> String {
    String::from("/rcp/calls")
}

fn default_results_topic() -> String {
    String::from("/rcp/results")
}

/// The `limits` section: who may clear the e-stop latch, and whether
/// `irreversible` tools load.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    /// Who clears the e-stop latch.
    #[serde(default)]
    pub estop_clear: EstopClear,
    /// Whether a tool whose `safety_class` is `irreversible` loads.
    #[serde(default)]
    pub irreversible: IrreversibleTools,
}

/// Who clears the e-stop latch.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EstopClear {
    /// The built-in `estop_clear` tool is listed and clears the latch; an
    /// operator can also delete the latch file and restart the daemon.
    #[default]
    Agent,
    /// `estop_clear` is not listed and a call to it is refused: only deleting
    /// the latch file and restarting the daemon clears the latch.
    Operator,
}

/// Whether a tool whose `safety_class` is `irreversible` loads.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IrreversibleTools {
    /// The tool loads and is served, labelled irreversible in `tools/list`
    /// and in every call result.
    #[default]
    Allow,
    /// The manifest is refused at load, naming the tool.
    Refuse,
}

/// One `robot://state/{name}` resource: the newest frame on a String topic.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StateResource {
    /// The `{name}` in the resource URI.
    pub name: String,
    /// The `std_msgs/String` topic whose newest frame is served.
    pub topic: String,
}

/// How much a tool can change the robot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SafetyClass {
    /// Reads only: no intent receipt, allowed while e-stopped.
    Read,
    /// Moves the robot in a way a later call can undo.
    Reversible,
    /// Changes the robot or its surroundings in a way no later call undoes.
    /// Served like `reversible` (intent receipt, refused while e-stopped)
    /// with `destructiveHint: true`; refused at load under
    /// `limits.irreversible: refuse`.
    Irreversible,
}

impl SafetyClass {
    /// The class as the manifest spells it.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Read => "read",
            Self::Reversible => "reversible",
            Self::Irreversible => "irreversible",
        }
    }

    /// Whether calls write an intent receipt and are refused while e-stopped.
    pub fn is_mutating(self) -> bool {
        !matches!(self, Self::Read)
    }
}

/// One tool as the manifest declares it.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolSpec {
    /// The MCP tool name, and the `tool` field of the journaled call.
    pub name: String,
    /// What the tool does, shown to the agent.
    pub description: String,
    /// How much the tool can change the robot.
    pub safety_class: SafetyClass,
    /// How long to wait for the graph's answer, milliseconds.
    #[serde(default = "default_timeout_ms")]
    pub timeout_ms: u64,
    /// The arguments' JSON Schema, in the subset [`crate::schema`] checks.
    pub input_schema: serde_json::Value,
}

fn default_timeout_ms() -> u64 {
    2000
}

/// The manifest resolved against the filesystem, with its tool surface.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadedManifest {
    /// What the graph document serves.
    pub identity: RobotIdentity,
    /// The call and result topics.
    pub journal: JournalConfig,
    /// The `limits` section.
    pub limits: Limits,
    /// The state resources.
    pub state: Vec<StateResource>,
    /// The declared tools, in manifest order.
    pub tools: Vec<ToolSpec>,
    /// The `eyes` section.
    pub eyes: EyesConfig,
    /// The parsed RCP 2 Body, when its sources are configured or found.
    pub body: Option<Arc<BodyView>>,
    /// The configured RCP 2 driver, if present.
    pub driver: Option<DriverConfig>,
    /// The configured RCP 2 discovery tools, if present.
    pub discovery: Option<DiscoveryConfig>,
}

impl LoadedManifest {
    /// State inputs for the journal, including the driver observation stream.
    pub fn journal_state(&self) -> Vec<StateResource> {
        let mut state = self.state.clone();
        if let Some(driver) = &self.driver {
            state.push(StateResource {
                name: DRIVER_OBSERVATION.into(),
                topic: driver.observation_topic.clone(),
            });
        }
        if let Some(poses) = self.discovery.as_ref().and_then(|d| d.poses.as_ref()) {
            state.push(StateResource {
                name: DISCOVERY_POSES.into(),
                topic: poses.topic.clone(),
            });
        }
        state
    }
}

/// The manifest as the one-shot commands (`jev`, `--verify-bag`) load it:
/// [`RcpManifest::load_settings`].
#[derive(Debug, Clone, PartialEq)]
pub struct ManifestSettings {
    /// What the graph document serves.
    pub identity: RobotIdentity,
    /// The `eyes` section.
    pub eyes: EyesConfig,
}

/// A node the manifest's graph declares.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeclaredNode {
    /// The node's `id` in the graph YAML.
    pub node_id: String,
    /// The node's `type` in the graph YAML (empty when the YAML omits it).
    pub node_type: String,
}

/// The manifest resolved against the filesystem: what the daemon serves.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RobotIdentity {
    /// The robot identity.
    pub robot: String,
    /// The declared nodes, in graph YAML order.
    pub nodes: Vec<DeclaredNode>,
}

fn resolve_body(
    path: &Path,
    base: &Path,
    section: Option<serde_yaml::Value>,
    rcp: Rcp,
) -> Result<Option<BodyView>, RcpdError> {
    if !rcp.is_v2() {
        return if section.is_some() {
            Err(body_error(path, BODY_REQUIRES_RCP2))
        } else {
            Ok(None)
        };
    }
    if let Some(section) = section {
        let paths: BodyPaths = serde_yaml::from_value(section)
            .map_err(|e| body_error(path, format!("`body` requires card and urdf paths: {e}")))?;
        if [&paths.card, &paths.urdf]
            .iter()
            .any(|s| s.trim().is_empty() || Path::new(s).is_absolute())
        {
            return Err(body_error(
                path,
                "`body.card` and `body.urdf` must be relative file paths",
            ));
        }
        return BodyView::load(base, &paths.card, &paths.urdf).map(Some);
    }

    // A link counts as present even when its target is gone, so a broken
    // link fails the load instead of starting without a Body.
    let exists = |name| {
        let source = base.join(name);
        match std::fs::symlink_metadata(&source) {
            Ok(_) => Ok(true),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
            Err(e) => Err(body_error(&source, format!("cannot check file: {e}"))),
        }
    };
    match (exists(DEFAULT_CARD)?, exists(DEFAULT_URDF)?) {
        (true, true) => BodyView::load(base, DEFAULT_CARD, DEFAULT_URDF).map(Some),
        (false, false) => Ok(None),
        (card_exists, _) => {
            let missing = if card_exists {
                DEFAULT_URDF
            } else {
                DEFAULT_CARD
            };
            Err(body_error(&base.join(missing), "missing default Body file"))
        }
    }
}

impl RcpManifest {
    /// Parse manifest text without resolving version-specific sources.
    ///
    /// # Errors
    ///
    /// The parser's message when the text is not a valid manifest.
    pub fn parse(yaml: &str) -> Result<Self, String> {
        let manifest = Self::parse_yaml(yaml)?;
        manifest.check_discovery_tools()?;
        manifest.check_surface()?;
        Ok(manifest)
    }

    fn parse_yaml(yaml: &str) -> Result<Self, String> {
        let parsed: Option<Self> = serde_yaml::from_str(yaml).map_err(|e| e.to_string())?;
        let manifest = parsed.unwrap_or_default();
        if manifest
            .robot
            .as_deref()
            .is_some_and(|r| r.trim().is_empty())
        {
            return Err(String::from("`robot` must not be blank"));
        }
        Ok(manifest)
    }

    /// Read and parse the manifest at `path`, then resolve its graph.
    ///
    /// # Errors
    ///
    /// [`RcpdError::ManifestRead`] / [`RcpdError::ManifestParse`] for the
    /// manifest, [`RcpdError::GraphRead`] / [`RcpdError::GraphParse`] for the
    /// graph YAML it names.
    pub fn load(path: &Path) -> Result<RobotIdentity, RcpdError> {
        Self::load_full(path).map(|loaded| loaded.identity)
    }

    /// [`Self::load`], keeping the journal, state and tool sections, under RCP 1.
    ///
    /// # Errors
    ///
    /// As [`Self::load`].
    pub fn load_full(path: &Path) -> Result<LoadedManifest, RcpdError> {
        Self::load_full_for(path, Rcp::V1)
    }

    /// Load the manifest and resolve its declared sources for the selected RCP version.
    ///
    /// # Errors
    ///
    /// As [`Self::load`], or a Body error if the section or a source is invalid.
    pub fn load_full_for(path: &Path, rcp: Rcp) -> Result<LoadedManifest, RcpdError> {
        Self::load_with_release_list(path, rcp, release::RELEASE_FIXTURES)
    }

    pub(crate) fn load_with_release_list(
        path: &Path,
        rcp: Rcp,
        list: &str,
    ) -> Result<LoadedManifest, RcpdError> {
        let (text, mut manifest) = Self::read(path)?;
        let invalid = |reason: String| RcpdError::ManifestParse {
            path: path.into(),
            reason,
        };
        manifest.check_discovery_section(rcp).map_err(invalid)?;
        let driver = manifest.resolve_driver(&text, rcp).map_err(invalid)?;
        let discovery = manifest
            .resolve_discovery(driver.as_ref())
            .map_err(invalid)?;
        manifest.check_surface().map_err(invalid)?;
        let base = path.parent().unwrap_or_else(|| Path::new(""));
        let mut body = resolve_body(path, base, manifest.body.take(), rcp)?;
        // A driver without an arm Body can only move through the discovery cage.
        let body_free = body.is_none() && discovery.as_ref().is_some_and(|d| d.allow_without_body);
        if driver.is_some() && !body_free && !body.as_ref().is_some_and(BodyView::is_arm) {
            return Err(body_error(path, "`driver` requires an arm Body"));
        }
        if body.is_some()
            && manifest
                .tools
                .iter()
                .any(|tool| tool.name == DESCRIBE_ROBOT)
        {
            return Err(body_error(
                path,
                "`describe_robot` is built in and cannot be declared with a Body",
            ));
        }
        if let Some(arm_body) = body.as_ref().filter(|b| b.is_arm()) {
            if let Some(tool) = manifest.tools.iter().find(|tool| {
                matches!(tool.name.as_str(), STATE | LOOK | LOCATE)
                    || arm::motion(arm_body, &tool.name)
            }) {
                return Err(body_error(
                    path,
                    format!(
                        "`{}` is built in and cannot be declared with an arm Body",
                        tool.name
                    ),
                ));
            }
        }
        let journal = manifest.journal.clone();
        let limits = manifest.limits;
        let state = manifest.state.clone();
        let tools = manifest.tools.clone();
        let eyes = manifest.eyes.clone();
        let (identity, graph_text) = manifest.resolve(base)?;
        if let (Some(body), Some(graph), Some(graph_text)) =
            (&mut body, &manifest.graph, graph_text)
        {
            release::confirm(body, path, &text, graph, &graph_text, &identity.nodes, list);
        }
        if let (Some(body), Some(driver)) = (&mut body, &driver) {
            body.reconcile_cameras(&driver.cameras, &driver.depth)
                .map_err(invalid)?;
        }
        Ok(LoadedManifest {
            identity,
            journal,
            limits,
            state,
            tools,
            eyes,
            body: body.map(Arc::new),
            driver,
            discovery,
        })
    }

    fn check_discovery_tools(&self) -> Result<(), String> {
        if self.discovery.is_some() {
            if let Some(tool) = self
                .tools
                .iter()
                .find(|tool| matches!(tool.name.as_str(), DISCOVER_BODY | PROBE_JOINT))
            {
                return Err(format!(
                    "`{}` is built in and cannot be declared with `discovery`",
                    tool.name
                ));
            }
        }
        Ok(())
    }

    fn check_discovery_section(&self, rcp: Rcp) -> Result<(), String> {
        if self.discovery.is_some() {
            if !rcp.is_v2() {
                return Err("`discovery` requires CERULION_RCP=2".into());
            }
            if self.driver.is_none() {
                return Err("`discovery` requires `driver`".into());
            }
        }
        self.check_discovery_tools()
    }

    fn resolve_discovery(
        &mut self,
        driver: Option<&DriverConfig>,
    ) -> Result<Option<DiscoveryConfig>, String> {
        let Some(raw) = self.discovery.take() else {
            return Ok(None);
        };
        let driver = driver.ok_or("`discovery` requires `driver`")?;
        let config: DiscoveryConfig = serde_yaml::from_value(raw).map_err(|e| e.to_string())?;
        if let Some(poses) = &config.poses {
            let eye_topics = self
                .eyes
                .jev
                .iter()
                .flat_map(|eye| [&eye.frame_topic, &eye.ask_topic, &eye.answer_topic]);
            if !poses.topic.starts_with('/')
                || poses.topic.len() == 1
                || [
                    &self.journal.calls_topic,
                    &self.journal.results_topic,
                    &driver.observation_topic,
                ]
                .into_iter()
                .chain(driver.cameras.values())
                .chain(driver.depth.values())
                .chain(self.state.iter().map(|s| &s.topic))
                .chain(eye_topics)
                .any(|topic| topic == &poses.topic)
            {
                return Err(format!(
                    "discovery pose topic {:?} must be absolute and used once",
                    poses.topic
                ));
            }
            if poses
                .base
                .as_deref()
                .is_some_and(|base| base.trim().is_empty())
            {
                return Err("discovery pose base must not be blank".into());
            }
        }
        config
            .settings()
            .validate()
            .map_err(|e| format!("discovery.probe: {e}"))?;
        Ok(Some(config))
    }

    fn resolve_driver(&mut self, text: &str, rcp: Rcp) -> Result<Option<DriverConfig>, String> {
        let Some(raw) = self.driver.take() else {
            return Ok(None);
        };
        if !rcp.is_v2() {
            return Err(DRIVER_REQUIRES_RCP2.into());
        }
        let yaml: serde_yaml::Value =
            serde_yaml::from_str(text).map_err(|error| error.to_string())?;
        if yaml.get("journal").is_some() {
            return Err("`driver` and `journal` cannot both be set".into());
        }
        // The driver's command topic carries only typed arm commands, which a
        // manifest tool's frame is not.
        if yaml.get("tools").is_some() {
            return Err("`driver` and `tools` cannot both be set".into());
        }
        let driver: DriverConfig =
            serde_yaml::from_value(raw).map_err(|error| error.to_string())?;
        let mut seen: BTreeSet<&str> = self.state.iter().map(|s| s.topic.as_str()).collect();
        if let Some(jev) = &self.eyes.jev {
            seen.extend([jev.frame_topic.as_str(), &jev.ask_topic, &jev.answer_topic]);
        }
        for topic in [
            &driver.command_topic,
            &driver.outcome_topic,
            &driver.observation_topic,
        ]
        .into_iter()
        .chain(driver.cameras.values())
        .chain(driver.depth.values())
        {
            if !topic.starts_with('/') || topic.len() == 1 || !seen.insert(topic) {
                return Err(format!(
                    "driver topic {topic:?} must be absolute and used once"
                ));
            }
        }
        if driver
            .cameras
            .keys()
            .any(|name| !crate::tools::valid_tool_name(name))
        {
            return Err("driver camera names must use the same characters as tool names".into());
        }
        if let Some(name) = driver
            .depth
            .keys()
            .find(|n| !driver.cameras.contains_key(*n))
        {
            return Err(format!(
                "driver.depth camera {name:?} must also be named in driver.cameras"
            ));
        }
        if driver
            .depth
            .values()
            .any(|t| t.len() > crate::camera::MAX_TOPIC_BYTES)
        {
            return Err("driver.depth topics must be at most 249 bytes".into());
        }
        self.journal = JournalConfig {
            calls_topic: driver.command_topic.clone(),
            results_topic: driver.outcome_topic.clone(),
        };
        Ok(Some(driver))
    }

    /// Load the manifest for a one-shot command (`jev`, `--verify-bag`).
    ///
    /// These commands never act on the Body and do not read `CERULION_RCP`,
    /// so an RCP 2-only section is accepted without reading its sources. A
    /// `driver` section replaces the journal topics as it does for the
    /// daemon under RCP 2, so the same topic checks apply. Every other
    /// section is checked as [`Self::load`] checks it.
    ///
    /// # Errors
    ///
    /// As [`Self::load`].
    pub fn load_settings(path: &Path) -> Result<ManifestSettings, RcpdError> {
        let (text, mut manifest) = Self::read(path)?;
        let invalid = |reason: String| RcpdError::ManifestParse {
            path: path.into(),
            reason,
        };
        manifest.check_discovery_section(Rcp::V2).map_err(invalid)?;
        let driver = manifest.resolve_driver(&text, Rcp::V2).map_err(invalid)?;
        manifest
            .resolve_discovery(driver.as_ref())
            .map_err(invalid)?;
        manifest.check_surface().map_err(invalid)?;
        let (identity, _) = manifest.resolve(path.parent().unwrap_or_else(|| Path::new("")))?;
        Ok(ManifestSettings {
            identity,
            eyes: manifest.eyes,
        })
    }

    /// Read the manifest at `path`: its text and the parsed manifest, before
    /// the driver section is resolved and the surface is checked.
    fn read(path: &Path) -> Result<(String, Self), RcpdError> {
        let text = std::fs::read_to_string(path).map_err(|source| RcpdError::ManifestRead {
            path: path.to_path_buf(),
            source,
        })?;
        let manifest = Self::parse_yaml(&text).map_err(|reason| RcpdError::ManifestParse {
            path: path.to_path_buf(),
            reason,
        })?;
        Ok((text, manifest))
    }

    /// Refuse a tool or state section the daemon could not serve as written.
    fn check_surface(&self) -> Result<(), String> {
        for topic in [&self.journal.calls_topic, &self.journal.results_topic] {
            if !topic.starts_with('/') {
                return Err(format!("journal topic {topic:?} must be absolute"));
            }
        }
        // An answer read from the calls topic would be the daemon's own call.
        if self.journal.calls_topic == self.journal.results_topic {
            return Err(String::from(
                "journal calls_topic and results_topic must differ",
            ));
        }
        let mut names = std::collections::BTreeSet::new();
        for tool in &self.tools {
            if !crate::tools::valid_tool_name(&tool.name) {
                return Err(format!(
                    "tool name {:?} must be 1 to 128 characters from [A-Za-z0-9_.-]",
                    tool.name
                ));
            }
            if tool.name == crate::tools::ESTOP_TOOL {
                return Err(format!(
                    "`{}` is built in and cannot be declared",
                    crate::tools::ESTOP_TOOL
                ));
            }
            if tool.name == crate::tools::ESTOP_CLEAR_TOOL {
                return Err(format!(
                    "`{}` is built in and cannot be declared",
                    crate::tools::ESTOP_CLEAR_TOOL
                ));
            }
            if !names.insert(tool.name.as_str()) {
                return Err(format!("tool {:?} is declared twice", tool.name));
            }
            if tool.safety_class == SafetyClass::Irreversible
                && self.limits.irreversible == IrreversibleTools::Refuse
            {
                return Err(format!(
                    "tool {:?} is irreversible and `limits.irreversible` is `refuse`",
                    tool.name
                ));
            }
            if tool.timeout_ms == 0 || tool.timeout_ms > 60_000 {
                return Err(format!(
                    "tool {:?}: timeout_ms must lie in 1..=60000",
                    tool.name
                ));
            }
            crate::schema::check_schema(&tool.input_schema)
                .map_err(|e| format!("tool {:?}: input_schema: {e}", tool.name))?;
        }
        let mut state_names = std::collections::BTreeSet::new();
        for entry in &self.state {
            if !crate::tools::valid_tool_name(&entry.name) {
                return Err(format!(
                    "state name {:?} must be 1 to 128 characters from [A-Za-z0-9_.-]",
                    entry.name
                ));
            }
            if !entry.topic.starts_with('/') {
                return Err(format!("state topic {:?} must be absolute", entry.topic));
            }
            if entry.topic == self.journal.calls_topic || entry.topic == self.journal.results_topic
            {
                return Err(format!("state topic {:?} is a journal topic", entry.topic));
            }
            if !state_names.insert(entry.name.as_str()) {
                return Err(format!("state {:?} is declared twice", entry.name));
            }
        }
        self.check_eyes()
    }

    /// Refuse an `eyes` section whose topics the journal or a state resource
    /// already uses.
    fn check_eyes(&self) -> Result<(), String> {
        let Some(jev) = &self.eyes.jev else {
            return Ok(());
        };
        jev.check()?;
        let taken: Vec<&String> = [&self.journal.calls_topic, &self.journal.results_topic]
            .into_iter()
            .chain(self.state.iter().map(|s| &s.topic))
            .collect();
        for topic in [&jev.frame_topic, &jev.ask_topic, &jev.answer_topic] {
            if taken.contains(&topic) {
                return Err(format!(
                    "eyes.jev topic {topic:?} is already a journal or state topic"
                ));
            }
        }
        Ok(())
    }

    /// Resolve the graph path against `base_dir` and build the identity.
    fn resolve(&self, base_dir: &Path) -> Result<(RobotIdentity, Option<String>), RcpdError> {
        let Some(graph) = &self.graph else {
            let robot = self
                .robot
                .clone()
                .unwrap_or_else(|| cerulion_core::graph::default_prefix(""));
            return Ok((
                RobotIdentity {
                    robot,
                    nodes: Vec::new(),
                },
                None,
            ));
        };
        let path = base_dir.join(graph);
        let yaml = std::fs::read_to_string(&path).map_err(|source| RcpdError::GraphRead {
            path: path.clone(),
            source,
        })?;
        let config =
            cerulion_core::graph::parse_graph(&yaml).map_err(|e| RcpdError::GraphParse {
                path: path.clone(),
                reason: e.to_string(),
            })?;
        let nodes = config
            .nodes
            .into_iter()
            .map(|node| DeclaredNode {
                node_id: node.id,
                node_type: node.node_type,
            })
            .collect();
        Ok((
            RobotIdentity {
                robot: self.robot.clone().unwrap_or(config.prefix),
                nodes,
            },
            Some(yaml),
        ))
    }
}
