// SPDX-License-Identifier: AGPL-3.0-only
//! RCP 2 driver vectors: the manifest `driver` section, `state`, `hold`,
//! `estop` and `estop_clear` with stop generations, over MCP against a
//! hand-driven stand-in driver. Each test cites the `docs/rcp.md` section it pins.

use std::collections::{BTreeMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use cerulion_core::{
    message::ShmMessage, wire::MaxSliceLen, CerulionPublisher, CerulionSubscriber, TransportManager,
};
use cerulion_rcp::CommandFrame;
use cerulion_rcpd::{
    camera::CameraHost, journal::Journal, manifest::RcpManifest, observer::GraphSource,
    server::RcpServer,
};
use cerulion_rcpd::{
    tools::{ensure_latch_file, latch_path, ReceiptLock, ReceiptSink, ToolHost},
    Rcp,
};
use native_ros2_messages::std_msgs::String as RosString;
use rmcp::{
    model::{CallToolRequest, CallToolRequestParams},
    service::{Peer, PeerRequestOptions, RunningService},
    RoleClient, ServiceExt,
};
use serde_json::{json, Value};

use super::{
    oracle::{manager, publish_json, unique},
    receipt_pairs,
};

pub(crate) const CARD: &str = include_str!("../fixtures/body-arm-card.yaml");
pub(crate) const URDF: &str = include_str!("../fixtures/body-arm.urdf");
pub(crate) const WAIT: Duration = Duration::from_secs(15);
const BODY: &str = include_str!("../fixtures/body-arm-expected.json");

pub(crate) struct Driver {
    commands: CerulionSubscriber,
    outcomes: CerulionPublisher,
    pub(crate) observations: CerulionPublisher,
    pub(crate) observation_topic: String,
    seen: VecDeque<String>,
    seq: u64,
}

impl Driver {
    fn drain(&mut self) {
        self.commands
            .try_receive(|msg| {
                let ros = RosString::build_reader(msg.payload());
                let text = ros.data().unwrap();
                CommandFrame::parse(text).expect("typed command");
                self.seen.push_back(text.to_owned());
            })
            .unwrap();
    }

    /// The next command frame exactly as published.
    pub(crate) async fn next_raw(&mut self) -> String {
        tokio::time::timeout(WAIT, async {
            loop {
                self.drain();
                if let Some(frame) = self.seen.pop_front() {
                    return frame;
                }
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("driver received command")
    }

    pub(crate) async fn next(&mut self) -> Value {
        serde_json::from_str(&self.next_raw().await).unwrap()
    }

    /// Whether no command arrives within `settle`.
    pub(crate) async fn quiet_for(&mut self, settle: Duration) -> bool {
        tokio::time::sleep(settle).await;
        self.drain();
        self.seen.is_empty()
    }

    pub(crate) fn answer(&mut self, frame: &Value) {
        publish_json(&mut self.outcomes, frame);
    }

    pub(crate) fn outcome(
        &mut self,
        command: &Value,
        kind: &str,
        reason: Option<&str>,
        latched: bool,
        generation: u64,
    ) {
        let mut frame = json!({"call_id":command["call_id"],"outcome":kind,"observation_seq":11,
            "stop":{"latched":latched,"generation":generation,"motion":"stopped"}});
        if let Some(reason) = reason {
            frame["reason"] = reason.into();
        }
        self.answer(&frame);
    }

    /// Publish an observation of the shoulder at 0.25; returns its `seq`.
    pub(crate) fn observe(&mut self, generation: u64, latched: bool) -> u64 {
        let seq = self.seq;
        self.seq += 1;
        publish_json(
            &mut self.observations,
            &json!({
                "seq":seq,"observed_at_ns":17,"motion":if latched {"stopped"} else {"idle"},"operation":null,
                "stop":{"latched":latched,"generation":generation},
                "joints":{"shoulder":{"position":0.25,"velocity":0,"effort":0}},
            }),
        );
        seq
    }
}

pub(crate) struct Rig {
    pub(crate) client: RunningService<RoleClient, ()>,
    pub(crate) driver: Driver,
    pub(crate) receipts: PathBuf,
    pub(crate) latch: Arc<AtomicBool>,
    pub(crate) sink: ReceiptSink,
    pub(crate) host: Arc<ToolHost>,
    pub(crate) manager: Arc<TransportManager>,
    pub(crate) cameras: CameraHost,
    /// The `front` camera's publisher, when the rig maps cameras.
    pub(crate) front: Option<CerulionPublisher>,
    pub(crate) depth: Option<[CerulionPublisher; 2]>,
    /// The MCP session as `cerulion-rcpd` serves stdio; it ends when the
    /// client closes.
    pub(crate) session: tokio::task::JoinHandle<Result<(), cerulion_rcpd::RcpdError>>,
    /// The `spare` camera's publisher and the subscribers that hold every
    /// one of its slots, when the rig starts with that topic full.
    _full_spare: Option<(CerulionPublisher, Vec<CerulionSubscriber>)>,
    _dir: tempfile::TempDir,
}

#[derive(PartialEq)]
enum Cameras {
    None,
    Colour,
    FullSpare,
    Depth,
}

impl Rig {
    pub(crate) async fn with_depth(card: &str, urdf: &str) -> Self {
        Self::start_rig(card, urdf, false, true, Cameras::Depth, "agent").await
    }

    pub(crate) async fn start(card: &str, urdf: &str, confirmed: bool, latched: bool) -> Self {
        Self::start_with_cameras(card, urdf, confirmed, latched, false).await
    }

    /// [`Self::start`], mapping `front` (in the card) and `spare` (not in it)
    /// to camera topics when `with_cameras` is set.
    pub(crate) async fn start_with_cameras(
        card: &str,
        urdf: &str,
        confirmed: bool,
        latched: bool,
        with_cameras: bool,
    ) -> Self {
        Self::start_rig(
            card,
            urdf,
            confirmed,
            latched,
            if with_cameras {
                Cameras::Colour
            } else {
                Cameras::None
            },
            "agent",
        )
        .await
    }

    /// [`Self::start_with_cameras`] with cameras, whose `spare` topic has no
    /// free subscriber slot when the daemon starts.
    pub(crate) async fn start_with_full_spare(card: &str, urdf: &str) -> Self {
        Self::start_rig(card, urdf, false, false, Cameras::FullSpare, "agent").await
    }

    async fn start_rig(
        card: &str,
        urdf: &str,
        confirmed: bool,
        latched: bool,
        setup: Cameras,
        clear_policy: &str,
    ) -> Self {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir(dir.path().join("body")).unwrap();
        std::fs::write(dir.path().join("body/robot-card.yaml"), card).unwrap();
        std::fs::write(dir.path().join("body/robot.urdf"), urdf).unwrap();
        let tag = unique("arm_vectors");
        let manifest = dir.path().join("rcp.yaml");
        let with_cameras = setup != Cameras::None;
        let full_spare = setup == Cameras::FullSpare;
        let cameras = if setup == Cameras::Depth {
            format!("  cameras: {{front: /{tag}/front, wrist: /{tag}/wrist, spare: /{tag}/spare}}\n  depth: {{front: /{tag}/front/d, wrist: /{tag}/wrist/d}}\n")
        } else if with_cameras {
            format!("  cameras: {{front: /{tag}/front, spare: /{tag}/spare}}\n")
        } else {
            String::new()
        };
        std::fs::write(&manifest, format!("robot: arm\ndriver:\n  command_topic: /{tag}/commands\n  outcome_topic: /{tag}/outcomes\n  observation_topic: /{tag}/observations\n{cameras}limits:\n  estop_clear: {clear_policy}\n")).unwrap();
        let mut loaded = RcpManifest::load_full_for(&manifest, Rcp::V2).unwrap();
        if confirmed {
            Arc::get_mut(loaded.body.as_mut().unwrap())
                .unwrap()
                .confirm_for_test();
        }
        let receipts = dir.path().join("receipts.jsonl");
        let mgr = manager("arm_vectors");
        let latch = Arc::new(AtomicBool::new(false));
        let lock = ReceiptLock::acquire(&receipts).unwrap();
        ensure_latch_file(&receipts).unwrap();
        let journal = Journal::spawn(
            mgr.clone(),
            loaded.journal.clone(),
            loaded.journal_state(),
            latch.clone(),
        )
        .unwrap();
        let publisher = |topic: &str| {
            mgr.create_publisher_simple(topic, MaxSliceLen::const_new(4096))
                .unwrap()
        };
        let driver = Driver {
            commands: mgr.create_subscriber(&loaded.journal.calls_topic).unwrap(),
            outcomes: publisher(&loaded.journal.results_topic),
            observations: publisher(&loaded.driver.as_ref().unwrap().observation_topic),
            observation_topic: loaded.driver.as_ref().unwrap().observation_topic.clone(),
            seen: VecDeque::new(),
            seq: 11,
        };
        let depth = (setup == Cameras::Depth)
            .then(|| ["front", "wrist"].map(|n| publisher(&format!("/{tag}/{n}/d"))));
        let front = with_cameras.then(|| publisher(&format!("/{tag}/front")));
        let full_spare = full_spare.then(|| {
            let topic = format!("/{tag}/spare");
            let spare = publisher(&topic);
            let held: Vec<_> = (0..1024)
                .map_while(|_| mgr.create_subscriber(&topic).ok())
                .collect();
            assert!(
                mgr.create_subscriber(&topic).is_err(),
                "every slot is taken"
            );
            (spare, held)
        });
        let cameras = CameraHost::for_driver(
            mgr.clone(),
            loaded.driver.as_ref().unwrap(),
            loaded.body.as_deref().unwrap(),
        )
        .unwrap();
        let host = ToolHost::open(loaded.tools, journal, latch.clone(), &receipts, lock)
            .unwrap()
            .with_rcp(Rcp::V2)
            .with_estop_clear(loaded.limits.estop_clear)
            .with_body(loaded.body)
            .with_camera_feed(cameras.feed());
        let sink = host.receipt_sink();
        let host = Arc::new(host);
        latch.store(latched, Ordering::SeqCst);
        let feed = GraphSource::new(mgr.clone(), loaded.identity).feed();
        let server = RcpServer::with_tools(feed, host.clone(), loaded.state);
        let (client, peer) = tokio::io::duplex(65536);
        let session = tokio::spawn(server.serve_session(peer));
        let client = ().serve(client).await.unwrap();
        Self {
            client,
            driver,
            receipts,
            latch,
            sink,
            host,
            manager: mgr,
            cameras,
            front,
            depth,
            session,
            _full_spare: full_spare,
            _dir: dir,
        }
    }

    /// Publish an observation and wait until `state` serves it.
    pub(crate) async fn observe(&mut self, generation: u64, latched: bool) {
        let seq = self.driver.observe(generation, latched);
        tokio::time::timeout(WAIT, async {
            loop {
                let (_, state) = call(&self.client, "state", json!({})).await;
                if state["seq"] == seq {
                    assert_eq!(
                        state["stop"],
                        json!({"generation":generation,"latched":latched})
                    );
                    break;
                }
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap();
    }

    /// `name` called by a remote caller, as its error code or `ok`.
    pub(crate) async fn remote(&self, name: &str, args: Value) -> String {
        let reply = cerulion_rcpd::caller::scope(
            "iroh:arm-oracle".into(),
            self.host
                .call(name, Some(args.as_object().unwrap().clone())),
        )
        .await;
        let body: Value = serde_json::from_str(&reply.content[0].as_text().unwrap().text).unwrap();
        body["error"]["code"].as_str().unwrap_or("ok").to_owned()
    }

    /// The receipt stages written for `verb`, in log order.
    pub(crate) fn stages(&self, verb: &str) -> Vec<String> {
        stages(&self.receipts, verb)
    }

    /// The `{seq, hash}` of the newest receipt, as a terminal result names it.
    pub(crate) fn newest_receipt(&self) -> Value {
        let entries = cerud::receipt::read_all(&self.receipts).unwrap();
        let newest = entries.last().unwrap();
        json!({"seq":newest.seq,"hash":newest.entry_hash})
    }
}

/// The receipt stages written for `verb` in the log at `receipts`, in order.
pub(crate) fn stages(receipts: &Path, verb: &str) -> Vec<String> {
    receipt_pairs(receipts)
        .into_iter()
        .filter(|(v, _)| v == verb)
        .map(|(_, stage)| stage)
        .collect()
}

pub(crate) async fn call(client: &Peer<RoleClient>, name: &str, args: Value) -> (bool, Value) {
    let reply = client
        .call_tool(
            CallToolRequestParams::new(name.to_owned())
                .with_arguments(args.as_object().unwrap().clone()),
        )
        .await
        .unwrap();
    (
        reply.is_error == Some(true),
        serde_json::from_str(&reply.content[0].as_text().unwrap().text).unwrap(),
    )
}

/// A terminal result without its `receipt`, which [`Rig::newest_receipt`] pins.
pub(crate) fn without_receipt(mut result: Value) -> Value {
    result.as_object_mut().unwrap().remove("receipt");
    result
}

/// A workspace with the arm Body files and `manifest` as `rcp.yaml`.
fn workspace(dir: &Path, card: &str, manifest: &str) -> PathBuf {
    std::fs::create_dir_all(dir.join("body")).unwrap();
    std::fs::write(dir.join("body/robot-card.yaml"), card).unwrap();
    std::fs::write(dir.join("body/robot.urdf"), URDF).unwrap();
    let path = dir.join("rcp.yaml");
    std::fs::write(&path, manifest).unwrap();
    path
}

const DRIVER: &str =
    "driver: {command_topic: /cmd, outcome_topic: /out, observation_topic: /obs}\n";

fn read_tool(name: &str) -> String {
    format!(
        "tools:\n  - {{name: {name}, description: d, safety_class: read, input_schema: {{type: object}}}}\n"
    )
}

#[test]
fn the_driver_section_refuses_every_invalid_form() {
    // docs/rcp.md, Arm driver tools: the driver topics, camera names, the
    // arm Body requirement and the RCP number.
    let topic = |t: &str| format!("driver topic {t:?} must be absolute and used once");
    let swap = |from: &str, to: &str| DRIVER.replace(from, to);
    let with = |extra: &str| format!("{DRIVER}{extra}");
    let cameras = |map: &str| swap("/obs}", &format!("/obs, cameras: {map}}}"));
    let builtin =
        |name: &str| format!("`{name}` is built in and cannot be declared with an arm Body");
    let both = String::from("`driver` and `journal` cannot both be set");
    let tools = String::from("`driver` and `tools` cannot both be set");
    let arm = String::from("`driver` requires an arm Body");
    let quadruped = CARD.replace("embodiment: arm", "embodiment: quadruped");
    let mut rows: Vec<(String, &str, Rcp, String)> = vec![
        (
            DRIVER.into(),
            CARD,
            Rcp::V1,
            "`driver` requires CERULION_RCP=2".into(),
        ),
        (DRIVER.into(), &quadruped, Rcp::V2, arm.clone()),
    ];
    for (manifest, expected) in [
        (with("journal: {}\n"), both.clone()),
        (with("journal: {calls_topic: /calls}\n"), both),
        (swap("/cmd", "cmd"), topic("cmd")),
        (swap("/cmd", "/"), topic("/")),
        (swap("/out", "/cmd"), topic("/cmd")),
        (swap("/obs", "/out"), topic("/out")),
        (cameras("{front: /cmd}"), topic("/cmd")),
        (cameras("{front: cam}"), topic("cam")),
        (cameras("{front: /f, wrist: /f}"), topic("/f")),
        (with("state: [{name: arm, topic: /obs}]\n"), topic("/obs")),
        (
            cameras("{front cam: /f}"),
            "driver camera names must use the same characters as tool names".into(),
        ),
        (
            swap("/obs}", "/obs, rate: 20}"),
            "unknown field `rate`".into(),
        ),
        (
            swap(", observation_topic: /obs", ""),
            "missing field `observation_topic`".into(),
        ),
        // The driver's command topic carries only arm commands, so no
        // manifest tool rides beside it, read-only or not.
        (with(&read_tool("arm.peek")), tools.clone()),
        (with("tools: []\n"), tools),
        // Without a driver an arm Body still reserves its tool names.
        (read_tool("state"), builtin("state")),
        (read_tool("move_joints"), builtin("move_joints")),
        (read_tool("hold"), builtin("hold")),
        (read_tool("look"), builtin("look")),
    ] {
        rows.push((manifest, CARD, Rcp::V2, expected));
    }
    for (manifest, card, rcp, expected) in rows {
        let dir = tempfile::tempdir().unwrap();
        let path = workspace(dir.path(), card, &manifest);
        for _ in 0..2 {
            let error = RcpManifest::load_full_for(&path, rcp)
                .unwrap_err()
                .to_string();
            assert!(error.contains(&expected), "{manifest}: {error}");
        }
    }
    // No Body files at all: the driver has no limits to apply.
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("rcp.yaml");
    std::fs::write(&path, DRIVER).unwrap();
    let error = RcpManifest::load_full_for(&path, Rcp::V2)
        .unwrap_err()
        .to_string();
    assert!(error.contains(&arm), "{error}");
}

#[test]
fn a_valid_driver_section_rewires_the_journal_and_adds_the_observation_stream() {
    // docs/rcp.md, Arm driver tools: `driver` replaces `journal`.
    let dir = tempfile::tempdir().unwrap();
    let manifest = format!(
        "{}state: [{{name: arm, topic: /arm}}]\n",
        DRIVER.replace("/obs}", "/obs, cameras: {front: /f, wrist_2: /w}}")
    );
    let path = workspace(dir.path(), CARD, &manifest);
    let loaded = RcpManifest::load_full_for(&path, Rcp::V2).unwrap();
    assert_eq!(loaded.journal.calls_topic, "/cmd");
    assert_eq!(loaded.journal.results_topic, "/out");
    let driver = loaded.driver.as_ref().unwrap();
    assert_eq!(
        (
            driver.command_topic.as_str(),
            driver.outcome_topic.as_str(),
            driver.observation_topic.as_str()
        ),
        ("/cmd", "/out", "/obs")
    );
    assert_eq!(
        driver.cameras,
        BTreeMap::from([
            ("front".into(), "/f".into()),
            ("wrist_2".into(), "/w".into())
        ])
    );
    let topics: Vec<_> = loaded
        .journal_state()
        .into_iter()
        .map(|state| state.topic)
        .collect();
    assert_eq!(topics, ["/arm", "/obs"]);
    assert_eq!(loaded.state.len(), 1, "the observation is not a resource");
}

#[test]
fn one_shot_commands_check_the_driver_topics_in_place_of_the_journal() {
    // docs/rcp.md, Arm driver tools: "`jev` and `--verify-bag` check the
    // `driver` topics in place of the journal topics, as the daemon does,
    // without reading the Body."
    let dir = tempfile::tempdir().unwrap();
    // A state resource on the default results topic, which the driver replaces.
    let accepted = format!("{DRIVER}state: [{{name: arm, topic: /rcp/results}}]\n");
    let path = workspace(dir.path(), CARD, &accepted);
    for _ in 0..2 {
        RcpManifest::load_settings(&path).unwrap();
        RcpManifest::load_full_for(&path, Rcp::V2).unwrap();
    }
    // The one-shot load reads no Body file: with none, only the daemon refuses.
    std::fs::remove_dir_all(dir.path().join("body")).unwrap();
    RcpManifest::load_settings(&path).unwrap();
    let daemon = RcpManifest::load_full_for(&path, Rcp::V2)
        .unwrap_err()
        .to_string();
    assert!(daemon.contains("`driver` requires an arm Body"), "{daemon}");
    for (manifest, expected) in [
        (
            format!("{DRIVER}state: [{{name: arm, topic: /out}}]\n"),
            "driver topic \"/out\" must be absolute and used once",
        ),
        (
            format!("{DRIVER}{}", read_tool("arm.peek")),
            "`driver` and `tools` cannot both be set",
        ),
        (
            format!("{DRIVER}journal: {{}}\n"),
            "`driver` and `journal` cannot both be set",
        ),
    ] {
        let path = workspace(dir.path(), CARD, &manifest);
        for _ in 0..2 {
            let one_shot = RcpManifest::load_settings(&path).unwrap_err().to_string();
            let daemon = RcpManifest::load_full_for(&path, Rcp::V2)
                .unwrap_err()
                .to_string();
            assert!(one_shot.contains(expected), "{manifest}: {one_shot}");
            assert_eq!(one_shot, daemon, "{manifest}");
        }
    }
}

/// A host for `manifest` over the arm card or a non-arm one, without MCP.
fn host_for(dir: &Path, card: &str, manifest: &str, rcp: Rcp) -> ToolHost {
    let path = workspace(dir, card, manifest);
    let loaded = RcpManifest::load_full_for(&path, rcp).unwrap();
    let receipts = dir.join("receipts.jsonl");
    let latch = Arc::new(AtomicBool::new(false));
    let journal = Journal::spawn(
        manager("arm_catalog"),
        loaded.journal.clone(),
        loaded.journal_state(),
        latch.clone(),
    )
    .unwrap();
    let lock = ReceiptLock::acquire(&receipts).unwrap();
    ToolHost::open(loaded.tools, journal, latch, &receipts, lock)
        .unwrap()
        .with_rcp(rcp)
        .with_body(loaded.body)
}

#[tokio::test]
async fn arm_tools_exist_only_for_an_arm_body_under_rcp_2() {
    // docs/rcp.md, Arm driver tools: "An arm Body adds `state {}`,
    // `move_joints {targets}` and `hold {}`." Camera images: "An arm Body
    // under RCP 2 adds `look {camera}`."
    let rig = Rig::start(CARD, URDF, false, false).await;
    let tools = rig.client.list_all_tools().await.unwrap();
    let names: Vec<_> = tools.iter().map(|t| t.name.as_ref()).collect();
    assert_eq!(
        names,
        [
            "estop",
            "estop_clear",
            "describe_robot",
            "state",
            "move_joints",
            "hold",
            "look",
            "locate"
        ]
    );
    // docs/rcp.md:767 and :787: `state` lists `estopped` and
    // `estop_clear` explains the startup latch and the agent policy.
    for (name, description) in [
        (
            "state",
            "Read the newest driver observation, the daemon's estopped flag, and estop_clear_policy.",
        ),
        (
            "estop_clear",
            "Every daemon session starts with the e-stop engaged. This robot lets the agent clear it when the workspace is safe. Waits behind a call in flight.",
        ),
    ] {
        let tool = tools.iter().find(|t| t.name == name).unwrap();
        assert_eq!(tool.description.as_deref(), Some(description));
    }
    for name in ["state", "hold"] {
        let tool = tools.iter().find(|t| t.name == name).unwrap();
        assert_eq!(
            Value::Object((*tool.input_schema).clone()),
            json!({"type":"object","additionalProperties":false})
        );
        let annotations = tool.annotations.as_ref().unwrap();
        assert_eq!(annotations.read_only_hint, Some(name == "state"));
        assert_eq!(annotations.destructive_hint, Some(false));
    }
    let look = tools.iter().find(|t| t.name == "look").unwrap();
    assert_eq!(
        Value::Object((*look.input_schema).clone()),
        json!({"type":"object","additionalProperties":false,"required":["camera"],
            "properties":{"camera":{"type":"string"}}})
    );
    assert_eq!(
        look.annotations.as_ref().unwrap().read_only_hint,
        Some(true)
    );
    let quadruped = CARD.replace("embodiment: arm", "embodiment: quadruped");
    for (card, rcp, listed) in [
        (
            quadruped.as_str(),
            Rcp::V2,
            vec!["estop", "estop_clear", "describe_robot"],
        ),
        (CARD, Rcp::V1, vec!["estop", "estop_clear"]),
    ] {
        let dir = tempfile::tempdir().unwrap();
        let host = host_for(dir.path(), card, "robot: arm\n", rcp);
        let names: Vec<_> = host
            .list()
            .into_iter()
            .map(|t| t.name.into_owned())
            .collect();
        assert_eq!(names, listed);
        for name in ["state", "hold", "move_joints", "look", "locate"] {
            let reply = host.call(name, None).await;
            let body: Value =
                serde_json::from_str(&reply.content[0].as_text().unwrap().text).unwrap();
            assert_eq!(body["error"]["code"], "not_in_manifest", "{name}");
        }
    }
}

#[tokio::test]
async fn describe_robot_serves_the_body_document_beside_the_driver() {
    // docs/rcp.md, The Body: `describe_robot` returns the `robot://body` document.
    let expected: Value = serde_json::from_str(BODY).unwrap();
    for confirmed in [false, true] {
        let rig = Rig::start(CARD, URDF, confirmed, false).await;
        let (error, body) = call(&rig.client, "describe_robot", json!({})).await;
        assert!(!error);
        let mut expected = expected.clone();
        if confirmed {
            expected["confirmation"]["status"] = "confirmed_by_release".into();
        }
        assert_eq!(body, expected);
        assert_eq!(rig.stages("describe_robot"), ["ok"]);
        assert!(rig.stages("state").is_empty());
    }
}

#[tokio::test]
async fn state_serves_the_whole_newest_observation_even_while_latched() {
    // docs/rcp.md, Arm driver tools: "`state` reads the newest driver
    // observation as JSON, even while stopped, or returns `source_stale` if
    // none has arrived." It adds `estopped` and `estop_clear_policy`.
    let mut rig = Rig::start(CARD, URDF, true, true).await;
    for (args, code, message) in [
        (
            json!({}),
            "source_stale",
            "no driver observation has arrived",
        ),
        (
            json!({"x":1}),
            "invalid_args",
            "the tool takes no arguments",
        ),
    ] {
        let (error, reply) = call(&rig.client, "state", args).await;
        assert!(error);
        assert_eq!(reply["error"], json!({"code":code,"message":message}));
    }
    assert_eq!(rig.stages("state"), ["denied", "denied"]);
    rig.observe(2, true).await;
    let (error, state) = call(&rig.client, "state", json!({})).await;
    assert!(!error);
    assert_eq!(
        state,
        json!({"seq":11,"observed_at_ns":17,
            "joints":{"shoulder":{"position":0.25,"velocity":0.0,"effort":0.0}},
            "stop":{"latched":true,"generation":2},"motion":"stopped","operation":null,
            "estopped":true,"estop_clear_policy":"agent"})
    );
    assert_eq!(rig.stages("state").last().unwrap(), "ok");
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}

#[tokio::test]
async fn an_open_driver_stop_does_not_hide_the_daemon_latch_or_clear_policy() {
    // docs/rcp.md:765 and :785: `state` reports both stops and the clear
    // policy. A motion refusal explains the startup latch and who can clear.
    for (policy, guidance, can_clear) in [
        (
            "agent",
            "This robot lets the agent clear it. Call estop_clear when the workspace is safe.",
            true,
        ),
        (
            "operator",
            "Only the operator can clear it on this robot.",
            false,
        ),
    ] {
        let mut rig = Rig::start_rig(CARD, URDF, true, true, Cameras::None, policy).await;
        rig.observe(0, false).await;
        let (error, state) = call(&rig.client, "state", json!({})).await;
        assert!(!error);
        assert_eq!(state["estopped"], true);
        assert_eq!(state["stop"], json!({"latched":false,"generation":0}));
        assert_eq!(state["estop_clear_policy"], policy);
        let tools = rig.client.list_all_tools().await.unwrap();
        assert_eq!(tools.iter().any(|t| t.name == "estop_clear"), can_clear);
        for (name, args) in [
            ("hold", json!({})),
            (
                "move_joints",
                json!({"targets":{"shoulder":{"position":1.0,"speed":0.5}}}),
            ),
        ] {
            let (error, reply) = call(&rig.client, name, args).await;
            assert!(error);
            assert_eq!(
                reply["error"],
                json!({"code":"estopped","message":format!(
                    "the e-stop is engaged. Every daemon session starts with the e-stop engaged. {guidance}"
                )})
            );
            assert_eq!(rig.stages(name), ["denied"]);
        }
        if !can_clear {
            let (error, reply) = call(&rig.client, "estop_clear", json!({})).await;
            assert!(error);
            assert_eq!(reply["error"]["code"], "estop_clear_disabled");
            assert_eq!(rig.stages("estop_clear"), ["denied"]);
        }
        assert!(rig.latch.load(Ordering::SeqCst));
        rig.driver.drain();
        assert!(rig.driver.seen.is_empty());
    }
}

#[tokio::test]
async fn hold_publishes_its_generation_before_its_receipt() {
    // docs/rcp.md, Arm driver tools: `hold` publishes first and writes its
    // intent receipt right after; a failed write leaves the command standing.
    for failed_intent in [false, true] {
        let mut rig = Rig::start(CARD, URDF, false, false).await;
        let (error, reply) = call(&rig.client, "hold", json!({"x":1})).await;
        assert!(error);
        assert_eq!(reply["error"]["code"], "invalid_args");
        if failed_intent {
            rig.sink.fail_next_sync_for_test();
        }
        let (held, id) = tokio::join!(call(&rig.client, "hold", json!({})), async {
            let raw = rig.driver.next_raw().await;
            let frame: Value = serde_json::from_str(&raw).unwrap();
            let id = frame["call_id"].as_u64().unwrap();
            assert_eq!(
                raw,
                format!(r#"{{"call_id":{id},"tool":"hold","args":{{"stop_generation":0}}}}"#)
            );
            rig.driver.outcome(&frame, "completed", None, false, 0);
            id
        });
        assert!(!held.0);
        assert_eq!(held.1["receipt"], rig.newest_receipt());
        assert_eq!(
            without_receipt(held.1),
            json!({"operation_id":id,"outcome":"completed","observation_seq":11,
                "stop":{"latched":false,"generation":0,"motion":"stopped"}})
        );
        let expected: &[&str] = if failed_intent {
            &["denied", "ok"]
        } else {
            &["denied", "intent", "ok"]
        };
        assert_eq!(rig.stages("hold"), expected);
        assert!(!rig.latch.load(Ordering::SeqCst));
    }
}

#[tokio::test]
async fn hold_reports_a_driver_rejection_and_is_refused_while_latched() {
    // docs/rcp.md, Arm driver tools: "`hold` is refused while latched."
    let mut rig = Rig::start(CARD, URDF, false, false).await;
    let (held, id) = tokio::join!(call(&rig.client, "hold", json!({})), async {
        let frame = rig.driver.next().await;
        rig.driver
            .outcome(&frame, "rejected", Some("no pose"), false, 0);
        frame["call_id"].clone()
    });
    assert_eq!(
        without_receipt(held.1),
        json!({"operation_id":id,"outcome":"rejected","reason":"no pose","observation_seq":11,
            "stop":{"latched":false,"generation":0,"motion":"stopped"}})
    );
    rig.latch.store(true, Ordering::SeqCst);
    let (error, refused) = call(&rig.client, "hold", json!({})).await;
    assert!(error);
    assert_eq!(
        refused["error"],
        json!({"code":"estopped","message":"the e-stop is engaged. Every daemon session starts with the e-stop engaged. This robot lets the agent clear it. Call estop_clear when the workspace is safe."})
    );
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
    assert_eq!(rig.stages("hold"), ["intent", "error:rejected", "denied"]);
}

#[tokio::test]
async fn estop_trusts_only_a_latched_acknowledgement_of_its_generation() {
    // docs/rcp.md, Arm driver tools: all four commands carry a stop
    // generation; the latch stays closed whatever the driver answers.
    let untrusted = "the driver did not acknowledge a latched stop";
    for (answer, observed, trusted) in [
        (Some(("completed", true, 1)), None, true),
        (Some(("completed", true, 8)), Some(7), true),
        (Some(("completed", false, 1)), None, false),
        (Some(("completed", true, 0)), None, false),
        (Some(("rejected", true, 1)), None, false),
        (None, None, false),
    ] {
        let mut rig = Rig::start(CARD, URDF, false, false).await;
        if let Some(generation) = observed {
            rig.observe(generation, false).await;
        }
        let expected_generation = observed.map_or(1, |g| g + 1);
        let (stopped, ()) = tokio::join!(
            call(&rig.client, "estop", json!({"reason":"r"})),
            async {
                let raw = rig.driver.next_raw().await;
                let frame: Value = serde_json::from_str(&raw).unwrap();
                let id = &frame["call_id"];
                assert_eq!(
                    raw,
                    format!(
                        r#"{{"call_id":{id},"tool":"estop","args":{{"reason":"r","stop_generation":{expected_generation}}}}}"#
                    )
                );
                assert!(rig.latch.load(Ordering::SeqCst));
                if let Some((kind, latched, generation)) = answer {
                    rig.driver.outcome(&frame, kind, None, latched, generation);
                }
            }
        );
        assert!(!stopped.0);
        let (outcome, terminal) = if trusted {
            ("completed", "ok")
        } else {
            ("unknown", "error:unknown")
        };
        assert_eq!(stopped.1["outcome"], outcome, "{answer:?}");
        let reason = stopped.1["reason"].as_str();
        match (trusted, answer) {
            (true, _) => assert_eq!(reason, None),
            (false, Some(_)) => assert_eq!(reason, Some(untrusted)),
            (false, None) => assert!(reason.unwrap().starts_with("no answer on")),
        }
        assert_eq!(stopped.1.get("may_have_executed").is_some(), !trusted);
        // The operations plane reads these two fields.
        assert_eq!(stopped.1["estopped"], true);
        assert_eq!(stopped.1["graph_acknowledged"], trusted);
        assert_eq!(rig.stages("estop"), ["intent", terminal]);
        assert!(rig.latch.load(Ordering::SeqCst));
    }
}

#[tokio::test]
async fn a_driver_estop_result_keeps_the_fields_the_operations_plane_reads() {
    // docs/rcp.md, Arm driver tools: "`estop` also returns `estopped: true`
    // (the daemon's latch is closed) and `graph_acknowledged`"; One e-stop for
    // the ops and rcp planes: the ops delivery stops once rcpd answers that its
    // latch closed.
    let mut rig = Rig::start(CARD, URDF, false, false).await;
    let (stopped, id) = tokio::join!(call(&rig.client, "estop", json!({"reason":"ops"})), async {
        let frame = rig.driver.next().await;
        rig.driver.outcome(&frame, "completed", None, true, 1);
        frame["call_id"].clone()
    });
    assert!(!stopped.0);
    assert_eq!(stopped.1["receipt"], rig.newest_receipt());
    assert_eq!(
        without_receipt(stopped.1),
        json!({"operation_id":id,"outcome":"completed","observation_seq":11,
            "stop":{"latched":true,"generation":1,"motion":"stopped"},
            "estopped":true,"graph_acknowledged":true})
    );
}

/// Start latched against a driver that observed `generation` latched.
async fn latched_rig(generation: u64) -> Rig {
    let mut rig = Rig::start(CARD, URDF, false, true).await;
    rig.observe(generation, true).await;
    rig
}

#[tokio::test]
async fn estop_clear_opens_the_latch_only_on_an_acknowledged_generation() {
    // docs/rcp.md, Arm driver tools: "`estop_clear` uses the observed stop
    // generation and opens the daemon's latch only after the driver
    // acknowledges that generation and the terminal receipt is durable."
    let unacknowledged = "the driver did not acknowledge the cleared generation";
    for (kind, latched, generation, outcome, reason, terminal) in [
        ("completed", false, 1, "completed", None, "ok"),
        (
            "completed",
            false,
            0,
            "unknown",
            Some(unacknowledged),
            "error:unknown",
        ),
        (
            "completed",
            true,
            1,
            "unknown",
            Some(unacknowledged),
            "error:unknown",
        ),
        ("rejected", true, 1, "rejected", None, "error:rejected"),
    ] {
        let mut rig = latched_rig(1).await;
        let (cleared, ()) = tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
            let raw = rig.driver.next_raw().await;
            let frame: Value = serde_json::from_str(&raw).unwrap();
            let id = &frame["call_id"];
            assert_eq!(
                raw,
                format!(
                    r#"{{"call_id":{id},"tool":"estop_clear","args":{{"reason":"","stop_generation":1}}}}"#
                )
            );
            assert!(rig.latch.load(Ordering::SeqCst));
            rig.driver.outcome(&frame, kind, None, latched, generation);
        });
        assert!(!cleared.0);
        assert_eq!(cleared.1["outcome"], outcome);
        assert_eq!(cleared.1["reason"], json!(reason));
        assert_eq!(rig.latch.load(Ordering::SeqCst), terminal != "ok");
        assert_eq!(rig.stages("estop_clear"), ["intent", terminal]);
        assert!(latch_path(&rig.receipts).exists());
    }
}

#[tokio::test]
async fn estop_clear_keeps_the_latch_closed_when_its_terminal_receipt_fails() {
    // docs/rcp.md, Arm driver tools: the latch opens only once the terminal
    // receipt is durable.
    let mut rig = latched_rig(1).await;
    let (cleared, ()) = tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
        let frame = rig.driver.next().await;
        rig.sink.fail_next_sync_for_test();
        rig.driver.outcome(&frame, "completed", None, false, 1);
    });
    assert_eq!(cleared.1["outcome"], "unknown");
    assert_eq!(
        cleared.1["reason"],
        "the terminal receipt could not be written"
    );
    assert_eq!(cleared.1["receipt"], Value::Null);
    assert!(rig.latch.load(Ordering::SeqCst));
    assert_eq!(rig.stages("estop_clear"), ["intent"]);
}

#[tokio::test]
async fn estop_clear_requires_a_fresh_observation_even_when_both_stops_are_open() {
    // docs/rcp.md:826: `estop_clear` needs a fresh observation
    // before publishing anything; it does not publish when both stops are open.
    let stale = "no driver observation received in the last second";
    // Nothing observed yet.
    let mut rig = Rig::start(CARD, URDF, false, true).await;
    let (_, reply) = call(&rig.client, "estop_clear", json!({})).await;
    assert_eq!(
        reply["error"],
        json!({"code":"source_stale","message":stale})
    );
    // An observation older than one second.
    rig.observe(1, true).await;
    rig.host.journal().age_driver_observation_for_test();
    let (_, reply) = call(&rig.client, "estop_clear", json!({})).await;
    assert_eq!(
        reply["error"],
        json!({"code":"source_stale","message":stale})
    );
    // Both open: nothing to clear and nothing published.
    rig.observe(1, false).await;
    rig.latch.store(false, Ordering::SeqCst);
    let (error, reply) = call(&rig.client, "estop_clear", json!({})).await;
    assert!(!error);
    assert_eq!(reply, json!({"estopped":false,"was_estopped":false}));
    rig.driver.drain();
    assert!(rig.driver.seen.is_empty());
    assert_eq!(rig.stages("estop_clear"), ["denied", "denied", "ok"]);
}

#[tokio::test]
async fn one_startup_clear_synchronizes_then_clears_the_acknowledged_generation() {
    // docs/rcp.md:831: one clear publishes and receipts a stop
    // if the driver's stop is open, then clears that generation.
    for (open_generation, generation) in [(0, 1), (7, 8)] {
        for _ in 0..2 {
            let mut rig = Rig::start(CARD, URDF, false, true).await;
            rig.observe(open_generation, false).await;
            let (cleared, id) = tokio::join!(
                call(&rig.client, "estop_clear", json!({"reason":"start"})),
                async {
                    let sync = rig.driver.next().await;
                    assert_eq!(
                        sync,
                        json!({"call_id":sync["call_id"],"tool":"estop","args":{
                            "reason":"synchronize the e-stop before clearing","stop_generation":generation
                        }})
                    );
                    assert!(rig.latch.load(Ordering::SeqCst));
                    rig.driver.drain();
                    assert!(rig.driver.seen.is_empty());
                    rig.driver
                        .outcome(&sync, "completed", None, true, generation);
                    // The acknowledgement can reach the daemon before the next observation.
                    let clear = rig.driver.next().await;
                    assert_eq!(
                        clear,
                        json!({"call_id":clear["call_id"],"tool":"estop_clear",
                        "args":{"reason":"start","stop_generation":generation}})
                    );
                    assert!(rig.latch.load(Ordering::SeqCst));
                    assert_eq!(stages(&rig.receipts, "estop"), ["intent", "ok"]);
                    assert_eq!(stages(&rig.receipts, "estop_clear"), ["intent"]);
                    rig.driver
                        .outcome(&clear, "completed", None, false, generation);
                    clear["call_id"].clone()
                }
            );
            assert!(!cleared.0);
            assert_eq!(cleared.1["receipt"], rig.newest_receipt());
            assert_eq!(
                without_receipt(cleared.1),
                json!({"operation_id":id,"outcome":"completed","observation_seq":11,
                    "stop":{"latched":false,"generation":generation,"motion":"stopped"}})
            );
            assert_eq!(rig.stages("estop_clear"), ["intent", "ok"]);
            assert!(latch_path(&rig.receipts).exists());
            let (_, state) = call(&rig.client, "state", json!({})).await;
            assert_eq!(state["estopped"], false);
            assert_eq!(state["estop_clear_policy"], "agent");
        }
    }
}

#[tokio::test]
async fn a_startup_clear_accepts_a_latched_observation_at_the_synchronized_generation() {
    // docs/rcp.md:841: the clear uses the synchronized generation; only a
    // newer generation overtakes it, not the driver latched at that one.
    let mut rig = Rig::start(CARD, URDF, false, true).await;
    rig.observe(0, false).await;
    let (cleared, ()) = tokio::join!(
        call(&rig.client, "estop_clear", json!({"reason":"start"})),
        async {
            let sync = rig.driver.next().await;
            rig.driver.observe(1, true);
            tokio::time::sleep(Duration::from_millis(50)).await;
            rig.driver.outcome(&sync, "completed", None, true, 1);
            let clear = rig.driver.next().await;
            assert_eq!(clear["tool"], "estop_clear");
            assert_eq!(clear["args"]["stop_generation"], 1);
            rig.driver.outcome(&clear, "completed", None, false, 1);
        }
    );
    assert!(!cleared.0);
    assert_eq!(cleared.1["outcome"], "completed");
    assert_eq!(cleared.1["stop"]["generation"], 1);
}

#[tokio::test]
async fn a_startup_clear_completes_when_the_synchronizing_stop_is_answered_late() {
    // docs/rcp.md:833 and :836: the driver has 2 s to acknowledge, and the
    // clear needs a fresh observation after it, not the one it started from.
    let mut rig = Rig::start(CARD, URDF, false, true).await;
    rig.observe(0, false).await;
    let (cleared, ()) = tokio::join!(
        call(&rig.client, "estop_clear", json!({"reason":"start"})),
        async {
            let sync = rig.driver.next().await;
            for _ in 0..3 {
                tokio::time::sleep(Duration::from_millis(400)).await;
                rig.driver.observe(1, true);
            }
            rig.driver.outcome(&sync, "completed", None, true, 1);
            let clear = rig.driver.next().await;
            assert_eq!(clear["args"]["stop_generation"], 1);
            rig.driver.outcome(&clear, "completed", None, false, 1);
        }
    );
    assert!(!cleared.0, "{}", cleared.1);
    assert_eq!(cleared.1["outcome"], "completed");
}

#[tokio::test]
async fn an_out_of_step_driver_stop_refusal_gives_no_clear_advice() {
    // docs/rcp.md:785: only a refusal caused by the daemon's latch explains
    // the startup latch and who can clear it.
    let mut rig = Rig::start(CARD, URDF, true, false).await;
    rig.observe(0, true).await;
    let (error, refused) = call(
        &rig.client,
        "move_joints",
        json!({"targets":{"shoulder":{"position":1.0,"speed":0.5}}}),
    )
    .await;
    assert!(error);
    assert_eq!(
        refused["error"],
        json!({"code":"estopped","message":"the driver stop is engaged or its generation changed"})
    );
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}

#[tokio::test]
async fn an_unacknowledged_or_newer_driver_stop_never_leads_to_a_startup_clear() {
    // docs/rcp.md:834 and :843: a missing or mismatched acknowledgement
    // returns `estop_sync_failed`; a newer generation returns `estop_overtaken`.
    for (response, code, reason, receipt) in [
        (None, "estop_sync_failed", "no answer on", "error:unknown"),
        (
            Some(("completed", false, 1)),
            "estop_sync_failed",
            "did not acknowledge a latched stop",
            "error:unknown",
        ),
        (
            Some(("completed", true, 0)),
            "estop_sync_failed",
            "did not acknowledge a latched stop",
            "error:unknown",
        ),
        (
            Some(("rejected", true, 1)),
            "estop_sync_failed",
            "did not acknowledge a latched stop",
            "error:unknown",
        ),
        (
            Some(("completed", true, 2)),
            "estop_overtaken",
            "a newer stop is pending",
            "ok",
        ),
    ] {
        let mut rig = Rig::start(CARD, URDF, false, true).await;
        rig.observe(0, false).await;
        let ((error, reply), ()) =
            tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
                let sync = rig.driver.next().await;
                assert_eq!(sync["tool"], "estop");
                if let Some((kind, latched, generation)) = response {
                    rig.driver.outcome(&sync, kind, None, latched, generation);
                }
            });
        assert!(error);
        assert_eq!(reply["error"]["code"], code);
        assert!(reply["error"]["message"].as_str().unwrap().contains(reason));
        assert_eq!(rig.stages("estop"), ["intent", receipt]);
        assert_eq!(rig.stages("estop_clear"), ["denied"]);
        rig.driver.drain();
        assert!(rig.driver.seen.is_empty());
        assert!(rig.latch.load(Ordering::SeqCst));
    }
}

#[tokio::test]
async fn a_newer_estop_while_startup_clear_waits_keeps_the_latch_closed() {
    // docs/rcp.md:843: a newer stop during synchronization
    // overtakes the clear even when the synchronization stop is acknowledged.
    let mut rig = Rig::start(CARD, URDF, false, true).await;
    rig.observe(0, false).await;
    let ((error, reply), ()) = tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
        let sync = rig.driver.next().await;
        assert_eq!(sync["tool"], "estop");
        assert_eq!(sync["args"]["stop_generation"], 1);
        let (manual, ()) = tokio::join!(
            call(&rig.client, "estop", json!({"reason":"stop now"})),
            async {
                let stop = rig.driver.next().await;
                assert_eq!(stop["tool"], "estop");
                assert_eq!(
                    stop["args"],
                    json!({"reason":"stop now","stop_generation":2})
                );
                rig.driver.outcome(&stop, "completed", None, true, 2);
            }
        );
        assert_eq!(manual.1["graph_acknowledged"], true);
        rig.driver.outcome(&sync, "completed", None, true, 1);
    });
    assert!(error);
    assert_eq!(reply["error"]["code"], "estop_overtaken");
    assert_eq!(rig.stages("estop"), ["intent", "intent", "ok", "ok"]);
    assert_eq!(rig.stages("estop_clear"), ["denied"]);
    rig.driver.drain();
    assert!(rig.driver.seen.is_empty());
    assert!(rig.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn startup_clear_rechecks_the_observation_after_the_stop_acknowledgement() {
    // docs/rcp.md:836 and :843: the clear still needs a fresh observation
    // after synchronization and will not clear a newer driver generation.
    for code in ["source_stale", "estop_overtaken"] {
        let mut rig = Rig::start(CARD, URDF, false, true).await;
        rig.observe(0, false).await;
        let ((error, reply), ()) =
            tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
                let sync = rig.driver.next().await;
                assert_eq!(sync["tool"], "estop");
                if code == "source_stale" {
                    rig.host.journal().age_driver_observation_for_test();
                } else {
                    let seq = rig.driver.observe(2, true);
                    tokio::time::timeout(WAIT, async {
                        while call(&rig.client, "state", json!({})).await.1["seq"] != seq {
                            tokio::task::yield_now().await;
                        }
                    })
                    .await
                    .unwrap();
                }
                rig.driver.outcome(&sync, "completed", None, true, 1);
            });
        assert!(error);
        assert_eq!(reply["error"]["code"], code);
        assert_eq!(rig.stages("estop"), ["intent", "ok"]);
        assert_eq!(rig.stages("estop_clear"), ["denied"]);
        rig.driver.drain();
        assert!(rig.driver.seen.is_empty());
        assert!(rig.latch.load(Ordering::SeqCst));
    }
}

#[tokio::test]
async fn a_stop_that_cannot_be_receipted_is_not_cleared_during_startup() {
    // docs/rcp.md:835: the synchronization stop needs both
    // receipts before a clear can be sent.
    for fail_intent in [true, false] {
        let mut rig = Rig::start(CARD, URDF, false, true).await;
        rig.observe(0, false).await;
        if fail_intent {
            rig.sink.fail_next_sync_for_test();
        }
        let ((error, reply), ()) =
            tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
                let sync = rig.driver.next().await;
                if !fail_intent {
                    tokio::time::timeout(WAIT, async {
                        while stages(&rig.receipts, "estop") != ["intent"] {
                            tokio::task::yield_now().await;
                        }
                    })
                    .await
                    .unwrap();
                    rig.sink.fail_next_sync_for_test();
                }
                rig.driver.outcome(&sync, "completed", None, true, 1);
            });
        assert!(error);
        assert_eq!(
            reply["error"],
            json!({"code":"receipt_failed",
            "message":"the e-stop stays engaged: the synchronization stop could not be receipted"})
        );
        assert_eq!(
            rig.stages("estop"),
            [if fail_intent { "ok" } else { "intent" }]
        );
        assert_eq!(rig.stages("estop_clear"), ["denied"]);
        rig.driver.drain();
        assert!(rig.driver.seen.is_empty());
        assert!(rig.latch.load(Ordering::SeqCst));
    }
}

#[tokio::test]
async fn a_cancelled_startup_clear_finishes_only_its_dispatched_stop() {
    // docs/rcp.md:837: cancellation leaves a published
    // synchronization stop standing and prevents the clear.
    let mut rig = Rig::start(CARD, URDF, false, true).await;
    rig.observe(0, false).await;
    let request = CallToolRequest::new(CallToolRequestParams::new("estop_clear"));
    let handle = rig
        .client
        .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
        .await
        .unwrap();
    let sync = rig.driver.next().await;
    assert_eq!(sync["tool"], "estop");
    handle.cancel(None).await.unwrap();
    call(&rig.client, "state", json!({})).await;
    rig.driver.outcome(&sync, "completed", None, true, 1);
    tokio::time::timeout(WAIT, async {
        while rig.stages("estop_clear").is_empty() {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    assert_eq!(rig.stages("estop"), ["intent", "ok"]);
    assert_eq!(rig.stages("estop_clear"), ["denied"]);
    rig.driver.drain();
    assert!(rig.driver.seen.is_empty());
    assert!(rig.latch.load(Ordering::SeqCst));
}

async fn acknowledge_stop_without_observation(rig: &mut Rig) {
    rig.observe(0, false).await;
    let (stopped, ()) = tokio::join!(call(&rig.client, "estop", json!({})), async {
        let stop = rig.driver.next().await;
        assert_eq!(stop["tool"], "estop");
        assert_eq!(stop["args"]["stop_generation"], 1);
        rig.driver.outcome(&stop, "completed", None, true, 1);
    });
    assert_eq!(stopped.1["stop"]["generation"], 1);
}

#[tokio::test]
async fn clear_waits_for_the_latched_generation_after_the_stop_acknowledgement() {
    // docs/rcp.md, Arm driver tools: a clear waits for lagging stop state.
    for _ in 0..2 {
        let mut rig = latched_rig(0).await;
        acknowledge_stop_without_observation(&mut rig).await;
        // The outcome has arrived, but the newest observation still shows 0.
        let host = rig.host.clone();
        let clear = host.call("estop_clear", None);
        tokio::pin!(clear);
        // Drive the wait once, then make the observation visible before
        // polling it again. Transport scheduling must not pick the winner.
        tokio::select! {
            biased;
            reply = &mut clear => panic!("clear completed before its observation: {reply:?}"),
            () = std::future::ready(()) => {}
        }
        rig.driver.drain();
        assert!(rig.driver.seen.is_empty());
        assert!(rig.stages("estop_clear").is_empty());

        rig.observe(1, true).await;
        let (reply, ()) = tokio::join!(clear, async {
            let command = rig.driver.next().await;
            assert_eq!(command["tool"], "estop_clear");
            assert_eq!(command["args"]["stop_generation"], 1);
            rig.driver.outcome(&command, "completed", None, false, 1);
        });
        assert_ne!(reply.is_error, Some(true));
        let body: Value = serde_json::from_str(&reply.content[0].as_text().unwrap().text).unwrap();
        assert_eq!(body["stop"]["generation"], 1);
        assert!(!rig.latch.load(Ordering::SeqCst));
        assert_eq!(rig.stages("estop_clear"), ["intent", "ok"]);
    }
}

#[tokio::test]
async fn clear_never_publishes_if_stop_feedback_stays_behind_or_jumps_past() {
    // docs/rcp.md, Arm driver tools: a missing fresh generation is stale;
    // a newer stop during the wait overtakes the clear.
    for (fresh, code) in [(None, "source_stale"), (Some(2), "estop_overtaken")] {
        let mut rig = latched_rig(0).await;
        acknowledge_stop_without_observation(&mut rig).await;
        let clear = rig.host.call("estop_clear", None);
        tokio::pin!(clear);
        // Poll into the wait before changing the snapshot. This local call
        // does not run on a spawned MCP task while the test updates state.
        tokio::select! {
            biased;
            reply = &mut clear => panic!("clear completed before its observation: {reply:?}"),
            () = std::future::ready(()) => {}
        }
        if let Some(generation) = fresh {
            let seq = rig.driver.observe(generation, true);
            tokio::time::timeout(WAIT, async {
                while call(&rig.client, "state", json!({})).await.1["seq"] != seq {
                    tokio::task::yield_now().await;
                }
            })
            .await
            .unwrap();
        }
        let result = tokio::time::timeout(WAIT, clear).await.unwrap();
        let reply: Value =
            serde_json::from_str(&result.content[0].as_text().unwrap().text).unwrap();
        assert_eq!(result.is_error, Some(true));
        assert_eq!(reply["error"]["code"], code, "{reply}");
        assert!(rig.latch.load(Ordering::SeqCst));
        rig.driver.drain();
        assert!(rig.driver.seen.is_empty());
        assert_eq!(rig.stages("estop_clear"), ["denied"]);
    }
}

#[tokio::test]
async fn estop_clear_is_overtaken_by_a_newer_stop() {
    // docs/rcp.md, Arm driver tools: "A newer stop wins, and the latch file
    // stays on disk."
    let overtaken = json!({"code":"estop_overtaken","message":"a newer stop is pending"});
    // During dispatch: an estop lands after the clear frame and before its
    // acknowledgement.
    let mut rig = latched_rig(1).await;
    let (cleared, ()) = tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
        let clear = rig.driver.next().await;
        assert_eq!(clear["tool"], "estop_clear");
        let (stopped, ()) = tokio::join!(call(&rig.client, "estop", json!({})), async {
            let stop = rig.driver.next().await;
            assert_eq!(stop["args"]["stop_generation"], 2);
            rig.driver.outcome(&stop, "completed", None, true, 2);
        });
        assert_eq!(stopped.1["outcome"], "completed");
        rig.driver.outcome(&clear, "completed", None, false, 1);
    });
    assert!(cleared.0);
    assert_eq!(cleared.1["error"], overtaken);
    assert!(rig.latch.load(Ordering::SeqCst));
    assert_eq!(rig.stages("estop_clear"), ["intent", "denied"]);
    assert_eq!(rig.stages("estop"), ["intent", "ok"]);
}

#[tokio::test]
async fn a_remote_caller_never_reads_an_observation_captured_while_private() {
    // docs/rcp.md, scope: "Cached private state stays local after its
    // producer exits."
    let mut rig = Rig::start(CARD, URDF, false, false).await;
    let private = rig
        .manager
        .exclude_remote_topic(&rig.driver.observation_topic)
        .unwrap();
    rig.observe(0, false).await;
    assert_eq!(rig.remote("state", json!({})).await, "local_only");
    drop(private);
    assert_eq!(rig.remote("state", json!({})).await, "local_only");
    rig.latch.store(true, Ordering::SeqCst);
    assert_eq!(rig.remote("estop_clear", json!({})).await, "local_only");
    rig.observe(0, false).await;
    assert_eq!(rig.remote("state", json!({})).await, "ok");
    assert_eq!(rig.stages("state").last().unwrap(), "ok");
    assert_eq!(rig.stages("estop_clear"), ["denied"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(50)).await);
}

#[tokio::test]
async fn a_remote_caller_loses_a_public_observation_once_its_topic_turns_local_only() {
    // docs/rcp.md, Arm driver tools: a remote `state` needs the observation
    // captured from an admitted producer and its topic admitting remote
    // access now; scope: remote state respects producer scope.
    let mut rig = Rig::start(CARD, URDF, false, false).await;
    rig.observe(0, true).await;
    let before = rig.stages("state").len();
    assert_eq!(rig.remote("state", json!({})).await, "ok");
    // A local-only producer claims the topic after the frame was captured.
    let claimed = rig
        .manager
        .exclude_remote_topic(&rig.driver.observation_topic)
        .unwrap();
    for _ in 0..2 {
        assert_eq!(rig.remote("state", json!({})).await, "local_only");
    }
    rig.latch.store(true, Ordering::SeqCst);
    assert_eq!(rig.remote("estop_clear", json!({})).await, "local_only");
    drop(claimed);
    assert_eq!(rig.remote("state", json!({})).await, "ok");
    assert_eq!(
        rig.stages("state")[before..],
        ["ok", "denied", "denied", "ok"]
    );
    assert_eq!(rig.stages("estop_clear"), ["denied"]);
    assert!(rig.driver.quiet_for(Duration::from_millis(50)).await);
}

#[tokio::test]
async fn an_array_in_an_argument_is_refused_unpublished_but_never_stops_an_estop() {
    // docs/rcp.md, Arm driver tools: "`state` and `hold` take no arguments:
    // any argument, an array included, returns `invalid_args` and publishes
    // nothing. `estop` never refuses its arguments: a `reason` that is not a
    // string is sent as an empty one." The Body: `describe_robot` extra
    // arguments return `invalid_args`; E-stop: any other `estop_clear`
    // argument is refused as `invalid_args`.
    let mut rig = latched_rig(1).await;
    let pair = json!([0.5, 0.25]);
    for (tool, args, stage) in [
        ("state", json!({ "x": pair }), "denied"),
        ("hold", json!({ "x": pair }), "denied"),
        ("describe_robot", json!({ "x": pair }), "error:invalid_args"),
        (
            "estop_clear",
            json!({ "reason": ["r"] }),
            "error:invalid_args",
        ),
    ] {
        // `latched_rig` read `state` until the observation arrived.
        let before = rig.stages(tool).len();
        for _ in 0..2 {
            let (error, reply) = call(&rig.client, tool, args.clone()).await;
            assert!(error, "{tool}");
            assert_eq!(reply["error"]["code"], "invalid_args", "{tool}");
        }
        assert_eq!(rig.stages(tool)[before..], [stage, stage], "{tool}");
    }
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
    let (stopped, frame) =
        tokio::join!(call(&rig.client, "estop", json!({"reason":["r"]})), async {
            let frame = rig.driver.next().await;
            rig.driver.outcome(&frame, "completed", None, true, 2);
            frame
        });
    assert_eq!(frame["args"], json!({"reason":"","stop_generation":2}));
    assert_eq!(stopped.1["estopped"], true);
}

#[tokio::test]
async fn estop_publishes_before_its_intent_receipt() {
    // docs/rcp.md, Arm driver tools: `estop` publishes first; a receipt that
    // cannot be written leaves the published command standing.
    let mut rig = Rig::start(CARD, URDF, false, false).await;
    rig.sink.fail_next_sync_for_test();
    let (stopped, ()) = tokio::join!(call(&rig.client, "estop", json!({})), async {
        let frame = rig.driver.next().await;
        rig.driver.outcome(&frame, "completed", None, true, 1);
    });
    assert_eq!(stopped.1["outcome"], "completed");
    assert!(rig.latch.load(Ordering::SeqCst));
    assert_eq!(rig.stages("estop"), ["ok"]);
}

#[tokio::test]
async fn estop_clear_without_an_answer_stays_latched() {
    // docs/rcp.md, Arm driver tools: the latch opens only after the driver
    // acknowledges the generation.
    let mut rig = latched_rig(1).await;
    let (cleared, ()) = tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
        assert_eq!(rig.driver.next().await["tool"], "estop_clear");
    });
    assert_eq!(cleared.1["outcome"], "unknown");
    assert!(cleared.1["reason"]
        .as_str()
        .unwrap()
        .starts_with("no answer on"));
    assert!(rig.latch.load(Ordering::SeqCst));
    assert_eq!(rig.stages("estop_clear"), ["intent", "error:unknown"]);
}

#[tokio::test]
async fn a_clear_cancelled_while_it_waits_for_the_call_lock_is_never_published() {
    // docs/rcp.md, Arm driver tools: "A `move_joints`, `hold` or
    // `estop_clear` whose MCP request is cancelled or dropped before it is
    // published is never published and is receipted `denied`."
    let mut rig = latched_rig(1).await;
    let (first, ()) = tokio::join!(call(&rig.client, "estop_clear", json!({})), async {
        let frame = rig.driver.next().await;
        // The first clear holds the call lock until the driver answers.
        let request = CallToolRequest::new(CallToolRequestParams::new("estop_clear"));
        let queued = rig
            .client
            .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
            .await
            .unwrap();
        queued.cancel(None).await.unwrap();
        // The server reads messages in order: an answer to a later request
        // means it has read the cancellation.
        call(&rig.client, "state", json!({})).await;
        // The driver stays latched, so the queued clear would still apply.
        rig.driver
            .outcome(&frame, "rejected", Some("busy"), true, 1);
    });
    assert_eq!(first.1["outcome"], "rejected");
    tokio::time::timeout(WAIT, async {
        while rig.stages("estop_clear").len() < 3 {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    assert_eq!(
        rig.stages("estop_clear"),
        ["intent", "error:rejected", "denied"]
    );
    assert!(rig.driver.quiet_for(Duration::from_millis(200)).await);
    assert!(rig.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn a_hold_cancelled_after_dispatch_still_records_its_outcome() {
    // docs/rcp.md, Arm driver tools: a published `hold` stands, and its
    // receipts follow the driver's answer even when the client cancels.
    let mut rig = Rig::start(CARD, URDF, false, false).await;
    let request = CallToolRequest::new(CallToolRequestParams::new("hold"));
    let handle = rig
        .client
        .send_cancellable_request(request.into(), PeerRequestOptions::no_options())
        .await
        .unwrap();
    let frame = rig.driver.next().await;
    assert_eq!(frame["tool"], "hold");
    handle.cancel(None).await.unwrap();
    rig.driver.outcome(&frame, "completed", None, false, 0);
    tokio::time::timeout(WAIT, async {
        while rig.stages("hold") != ["intent", "ok"] {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    assert!(rig.driver.quiet_for(Duration::from_millis(100)).await);
}
