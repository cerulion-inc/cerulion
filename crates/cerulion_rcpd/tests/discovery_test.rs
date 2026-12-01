// SPDX-License-Identifier: AGPL-3.0-only

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use cerulion_core::{
    message::ShmMessage, testing::IsolatedRoot, transport::TransportConfig, wire::MaxSliceLen,
    CerulionPublisher, CerulionSubscriber, TransportManager,
};
use cerulion_rcp::{
    Command, CommandFrame, IndexMap, JointSample, MotionState, Observation, ObservedStop, Outcome,
    OutcomeKind, PoseFrame, RigidPose, StopMotion, StopStatus, Wxyz, Xyz,
};
use cerulion_rcpd::{
    journal::Journal,
    manifest::{LoadedManifest, RcpManifest},
    observer::GraphSource,
    server::RcpServer,
    tools::{ensure_latch_file, ReceiptLock, ToolHost},
    Rcp,
};
use native_ros2_messages::std_msgs::String as RosString;
use rmcp::{
    model::{CallToolRequest, CallToolRequestParams, CallToolResult},
    service::{Peer, PeerRequestOptions, RunningService},
    RoleClient, ServiceExt,
};
use serde_json::{json, Value};

const WAIT: Duration = Duration::from_secs(10);
const SAMPLE: Duration = Duration::from_millis(12);
const HEARTBEAT: Duration = Duration::from_millis(25);
const SOURCE_PERIOD: u64 = 50_000_000;
static NEXT: AtomicU64 = AtomicU64::new(0);

const TWO_JOINT_CAGES: &str = "  probe:
    max_probes: 8
    joints:
      yaw: {unit: rad, max_step: 0.12, max_speed: 0.2, max_effort_delta: 4.0, max_travel: 0.25}
      slide: {unit: metre, max_step: 0.012, max_speed: 0.04, max_effort_delta: 5.0, max_travel: 0.025}
";

const DECLARED_CAGES: &str = "  probe:
    unit_defaults:
      rad: {max_step: 0.12, max_speed: 0.2, max_effort_delta: 4.0, max_travel: 0.25}
      metre: {max_step: 0.012, max_speed: 0.04, max_effort_delta: 5.0, max_travel: 0.025}
";

const CARD: &str = "schema: rcp.card/1
identity: {make: Example, model: Clamp, serial: unknown, hardware_revision: unknown, firmware: unknown}
embodiment: arm
groups: {arm: [yaw, missing], fingers: [finger_1], mirror: [finger_2]}
sensors: []
grippers: {fingers: {joint: finger_1, open: 0.04, closed: 0.0}}
";

const URDF: &str = r#"<robot name="clamp">
  <link name="base"/><link name="wrist"/><link name="left"/><link name="right"/><link name="spare"/>
  <joint name="yaw" type="revolute">
    <parent link="base"/><child link="wrist"/><axis xyz="0 0 -1"/>
    <limit lower="-1" upper="1" effort="10" velocity="0.4"/>
  </joint>
  <joint name="finger_1" type="prismatic">
    <parent link="wrist"/><child link="left"/><axis xyz="0 1 0"/>
    <limit lower="0" upper="0.04" effort="10" velocity="0.05"/>
  </joint>
  <joint name="finger_2" type="prismatic">
    <parent link="wrist"/><child link="right"/><axis xyz="0 -1 0"/>
    <limit lower="0" upper="0.04" effort="10" velocity="0.05"/>
  </joint>
  <joint name="missing" type="revolute">
    <parent link="base"/><child link="spare"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" effort="10" velocity="0.4"/>
  </joint>
</robot>"#;

fn unique() -> String {
    format!(
        "discovery_{}_{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    )
}

fn driver_yaml(tag: &str) -> String {
    format!("robot: test_arm\ndriver:\n  command_topic: /{tag}/cmd\n  outcome_topic: /{tag}/ack\n  observation_topic: /{tag}/obs\n")
}

fn write_manifest(dir: &Path, text: &str) -> PathBuf {
    let path = dir.join("rcp.yaml");
    std::fs::write(&path, text).unwrap();
    path
}

fn write_body(dir: &Path, card: &str, urdf: &str) {
    let body = dir.join("body");
    std::fs::create_dir_all(&body).unwrap();
    std::fs::write(body.join("robot-card.yaml"), card).unwrap();
    std::fs::write(body.join("robot.urdf"), urdf).unwrap();
}

fn manager(root: &IsolatedRoot) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: unique(),
            ..Default::default()
        },
        root.config(),
    )
    .unwrap()
}

fn publish(port: &mut CerulionPublisher, text: &str) {
    let mut proxy = port.loan_proxy::<RosString>().unwrap();
    proxy.set_data(text).unwrap();
}

fn publisher(manager: &TransportManager, topic: &str) -> CerulionPublisher {
    manager
        .create_publisher_simple(topic, MaxSliceLen::const_new(4096))
        .unwrap()
}

async fn boot(
    mgr: &Arc<TransportManager>,
    receipts: &Path,
    loaded: &LoadedManifest,
    version: Rcp,
) -> (Arc<ToolHost>, RunningService<RoleClient, ()>) {
    let latch = Arc::new(AtomicBool::new(false));
    let lock = ReceiptLock::acquire(receipts).unwrap();
    if version == Rcp::V2 {
        ensure_latch_file(receipts).unwrap();
    }
    let journal = Journal::spawn(
        mgr.clone(),
        loaded.journal.clone(),
        loaded.journal_state(),
        latch.clone(),
    )
    .unwrap();
    let host = Arc::new(
        ToolHost::open(loaded.tools.clone(), journal, latch, receipts, lock)
            .unwrap()
            .with_rcp(version)
            .with_estop_clear(loaded.limits.estop_clear)
            .with_body(loaded.body.clone())
            .with_discovery(loaded.discovery.clone()),
    );
    let graph = GraphSource::new(mgr.clone(), loaded.identity.clone()).feed();
    let server = RcpServer::with_tools(graph, host.clone(), loaded.state.clone());
    let (client, channel) = tokio::io::duplex(64 * 1024);
    tokio::spawn(async move {
        server.serve_session(channel).await.unwrap();
    });
    let client = ().serve(client).await.unwrap();
    (host, client)
}

fn params(name: &str, args: &Value) -> CallToolRequestParams {
    CallToolRequestParams::new(name.to_owned()).with_arguments(args.as_object().unwrap().clone())
}

fn response(result: CallToolResult) -> (bool, Value) {
    let text = &result.content.first().unwrap().as_text().unwrap().text;
    (
        result.is_error.unwrap_or(false),
        serde_json::from_str(text).unwrap(),
    )
}

async fn call(peer: &Peer<RoleClient>, name: &str, args: Value) -> (bool, Value) {
    let result = tokio::time::timeout(WAIT, peer.call_tool(params(name, &args)))
        .await
        .unwrap()
        .unwrap();
    response(result)
}

async fn ok(peer: &Peer<RoleClient>, name: &str, args: Value) -> Value {
    let (error, result) = call(peer, name, args).await;
    assert!(!error, "{name}: {result}");
    result
}

async fn denied(peer: &Peer<RoleClient>, name: &str, args: Value, code: &str) {
    let (error, result) = call(peer, name, args).await;
    assert!(error, "{result}");
    assert_eq!(result["error"]["code"], code, "{result}");
    assert!(result["receipt"]["seq"].is_number(), "{result}");
}

async fn names(peer: &Peer<RoleClient>) -> Vec<String> {
    peer.list_all_tools()
        .await
        .unwrap()
        .into_iter()
        .map(|tool| tool.name.into_owned())
        .collect()
}

#[derive(Clone, Copy)]
enum Model {
    Serial,
    Fingers,
}

#[derive(Clone, Copy)]
enum Poses {
    Off,
    Base,
    World,
}

struct Rig {
    _dir: tempfile::TempDir,
    receipts: PathBuf,
    client: RunningService<RoleClient, ()>,
    host: Arc<ToolHost>,
    driver: Driver,
    _root: IsolatedRoot,
}

impl Rig {
    async fn start(model: Model, poses: Poses, cages: &str) -> Self {
        Self::start_rig(model, poses, cages, false).await
    }

    async fn start_rig(model: Model, poses: Poses, cages: &str, confirmed: bool) -> Self {
        let dir = tempfile::tempdir().unwrap();
        if matches!(model, Model::Fingers) {
            write_body(dir.path(), CARD, URDF);
        }
        let tag = unique();
        let pose_yaml = match poses {
            Poses::Off => String::new(),
            Poses::Base => format!("  poses: {{topic: /{tag}/poses, base: base}}\n"),
            Poses::World => format!("  poses: {{topic: /{tag}/poses}}\n"),
        };
        let path = write_manifest(
            dir.path(),
            &format!(
                "{}discovery:\n  allow_without_body: true\n{pose_yaml}{cages}",
                driver_yaml(&tag)
            ),
        );
        let mut loaded = RcpManifest::load_full_for(&path, Rcp::V2).unwrap();
        if confirmed {
            Arc::get_mut(loaded.body.as_mut().unwrap())
                .unwrap()
                .confirm_for_test();
        }
        let drv = loaded.driver.as_ref().unwrap();
        let root = IsolatedRoot::mint("rcpd_disc");
        let mgr = manager(&root);
        let receipts = dir.path().join("receipts.jsonl");
        let state = Arc::new(Mutex::new(MockState {
            observations: publisher(&mgr, &drv.observation_topic),
            poses: (!matches!(poses, Poses::Off))
                .then(|| publisher(&mgr, &format!("/{tag}/poses"))),
            model,
            stop: ObservedStop {
                latched: true,
                generation: 0,
            },
            seq: 0,
            motion: MotionState::Stopped,
            moving: None,
            finger_ratio: 1.0,
            joints: match model {
                Model::Serial => {
                    IndexMap::from([("yaw".to_owned(), 0.0), ("slide".to_owned(), 0.0)])
                }
                Model::Fingers => IndexMap::from([
                    ("yaw".to_owned(), 0.0),
                    ("finger_1".to_owned(), 0.02),
                    ("finger_2".to_owned(), 0.02),
                    ("extra".to_owned(), 0.0),
                ]),
            },
        }));
        let mut driver = Driver {
            commands: mgr.create_subscriber(&drv.command_topic).unwrap(),
            outcomes: publisher(&mgr, &drv.outcome_topic),
            heartbeat: None,
            state,
            seen: Vec::new(),
        };
        let (host, client) = boot(&mgr, &receipts, &loaded, Rcp::V2).await;
        driver.sample(None);
        wait_for_observation(&host, driver.seq()).await;
        driver.heartbeat = Some(Heartbeat::start(&driver.state));
        Self {
            _dir: dir,
            receipts,
            client,
            host,
            driver,
            _root: root,
        }
    }

    async fn clear(&mut self) {
        self.driver.idle(3).await;
        wait_for_observation(&self.host, self.driver.seq()).await;
        let (result, ()) = tokio::join!(
            ok(&self.client, "estop_clear", json!({})),
            self.driver.clear()
        );
        assert_eq!(result["outcome"], "completed", "{result}");
        assert!(!self.host.estopped());
        self.driver.idle(4).await;
        wait_for_observation(&self.host, self.driver.seq()).await;
        assert_eq!(
            ok(&self.client, "state", json!({})).await["motion"],
            "holding"
        );
    }

    async fn probe(&mut self, joint: &str, delta: f64, speed: f64, start: f64) -> Value {
        self.driver.idle(4).await;
        wait_for_observation(&self.host, self.driver.seq()).await;
        let (value, ()) = tokio::join!(
            ok(
                &self.client,
                "probe_joint",
                json!({"joint":joint,"delta":delta,"speed":speed})
            ),
            self.driver.round_trip(joint, start, delta, speed),
        );
        assert_eq!(value["outcome"], "restored", "{value}");
        assert_eq!(value["anchor_c0"], start);
        assert_eq!(value["residual"], 0.0);
        assert!(value["receipt"]["seq"].is_number());
        value
    }

    fn assert_audited(&self) {
        let rows = cerud::receipt::read_all(&self.receipts).unwrap();
        assert_eq!(
            cerulion_rcpd::audit::verify_log(&self.receipts)
                .unwrap()
                .entries,
            rows.len()
        );
    }
}

async fn wait_for_observation(host: &ToolHost, seq: u64) {
    tokio::time::timeout(WAIT, async {
        loop {
            if host
                .journal()
                .state("\0driver.observation")
                .and_then(|raw| Observation::parse(&raw).ok())
                .is_some_and(|observation| observation.seq >= seq)
            {
                return;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("journal captured the published observation");
}

struct Driver {
    commands: CerulionSubscriber,
    outcomes: CerulionPublisher,
    heartbeat: Option<Heartbeat>,
    state: Arc<Mutex<MockState>>,
    seen: Vec<CommandFrame>,
}

struct Heartbeat {
    done: mpsc::Sender<()>,
    worker: Option<JoinHandle<()>>,
}

impl Heartbeat {
    fn start(state: &Arc<Mutex<MockState>>) -> Self {
        let state = Arc::clone(state);
        let (done, wait) = mpsc::channel();
        let worker = thread::spawn(move || {
            while wait.recv_timeout(HEARTBEAT) == Err(mpsc::RecvTimeoutError::Timeout) {
                state.lock().unwrap().sample();
            }
        });
        Self {
            done,
            worker: Some(worker),
        }
    }
}

impl Drop for Heartbeat {
    fn drop(&mut self) {
        let _ = self.done.send(());
        self.worker.take().unwrap().join().unwrap();
    }
}

struct MockState {
    observations: CerulionPublisher,
    poses: Option<CerulionPublisher>,
    model: Model,
    stop: ObservedStop,
    seq: u64,
    motion: MotionState,
    moving: Option<(String, f64, f64, u64)>,
    finger_ratio: f64,
    joints: IndexMap<String, f64>,
}

impl Driver {
    fn state(&self) -> MutexGuard<'_, MockState> {
        self.state.lock().unwrap()
    }

    fn seq(&self) -> u64 {
        self.state().seq
    }

    fn sample(&mut self, moving: Option<(&str, f64, f64, u64)>) {
        self.state().update(moving);
    }

    fn set_position(&mut self, joint: &str, position: f64) {
        let mut state = self.state();
        state.joints[joint] = position;
        state.update(None);
    }

    fn drain(&mut self) {
        self.commands
            .try_receive(|msg| {
                let reader = RosString::build_reader(msg.payload());
                let text = reader.data().unwrap();
                self.seen.push(CommandFrame::parse(text).unwrap());
            })
            .unwrap();
    }

    async fn next(&mut self) -> CommandFrame {
        let before = self.seen.len();
        tokio::time::timeout(WAIT, async {
            loop {
                self.drain();
                if let Some(command) = self.seen.get(before) {
                    return command.clone();
                }
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("driver received command")
    }
}

impl MockState {
    fn observation(&self) -> Observation {
        let moving = self.moving.as_ref();
        Observation {
            seq: self.seq,
            observed_at_ns: self.seq * SOURCE_PERIOD,
            joints: self
                .joints
                .iter()
                .map(|(joint, &position)| {
                    let active = moving.filter(|(name, _, _, _)| {
                        name == joint || name == "finger_1" && joint == "finger_2"
                    });
                    (
                        joint.clone(),
                        JointSample {
                            position,
                            velocity: active.map_or(0.0, |(_, velocity, _, _)| *velocity),
                            effort: active.map_or(1.0, |(_, _, effort, _)| *effort),
                        },
                    )
                })
                .collect(),
            stop: self.stop,
            motion: moving.map_or(self.motion, |_| MotionState::Moving),
            operation: moving.map(|(_, _, _, id)| *id),
        }
    }

    fn update(&mut self, moving: Option<(&str, f64, f64, u64)>) {
        self.moving = moving.map(|(name, speed, effort, id)| (name.to_owned(), speed, effort, id));
        self.sample();
    }

    fn sample(&mut self) {
        self.seq += 1;
        let observation = self.observation();
        if let Some(pose) = self.pose() {
            publish(self.poses.as_mut().unwrap(), &pose.to_json().unwrap());
        }
        publish(&mut self.observations, &observation.to_json().unwrap());
    }

    fn pose(&self) -> Option<PoseFrame> {
        self.poses.as_ref()?;
        let yaw = self.joints["yaw"];
        let angle = std::f64::consts::FRAC_PI_2;
        let world = |x: f64, y: f64, heading: f64| RigidPose {
            position: Xyz {
                x: 2.0 - y,
                y: -3.0 + x,
                z: 0.5,
            },
            orientation: Wxyz {
                w: -((heading + angle) / 2.0).cos(),
                x: 0.0,
                y: 0.0,
                z: -((heading + angle) / 2.0).sin(),
            },
        };
        let mut bodies = IndexMap::from([("base".to_owned(), world(0.0, 0.0, 0.0))]);
        bodies.insert(
            "wrist".to_owned(),
            world(0.25 * yaw.cos(), 0.25 * yaw.sin(), yaw),
        );
        match self.model {
            Model::Serial => {
                let ext = 0.5 + self.joints["slide"];
                bodies.insert(
                    "tip".to_owned(),
                    world(ext * yaw.cos(), ext * yaw.sin(), yaw),
                );
            }
            Model::Fingers => {
                for (body, joint, sign) in [("left", "finger_1", 1.0), ("right", "finger_2", -1.0)]
                {
                    let side = sign * self.joints[joint];
                    bodies.insert(
                        body.to_owned(),
                        world(
                            0.4 * yaw.cos() - side * yaw.sin(),
                            0.4 * yaw.sin() + side * yaw.cos(),
                            yaw,
                        ),
                    );
                }
            }
        }
        Some(PoseFrame {
            seq: 10_000 + 3 * self.seq,
            observed_at_ns: self.seq * SOURCE_PERIOD,
            frame: "world".to_owned(),
            bodies,
        })
    }
}

impl Driver {
    async fn idle(&mut self, count: usize) {
        for _ in 0..count {
            self.sample(None);
        }
        tokio::task::yield_now().await;
    }

    fn answer(&mut self, command: &CommandFrame, kind: OutcomeKind) {
        let answer = {
            let state = self.state();
            Outcome {
                call_id: command.call_id,
                outcome: kind,
                reason: None,
                observation_seq: state.seq,
                joints: None,
                stop: StopStatus {
                    latched: state.stop.latched,
                    generation: state.stop.generation,
                    motion: StopMotion::Stopped,
                },
            }
        };
        publish(&mut self.outcomes, &answer.to_json().unwrap());
    }

    async fn clear(&mut self) {
        let command = self.next().await;
        let Command::EstopClear {
            stop_generation, ..
        } = command.command
        else {
            panic!("{command:?}")
        };
        {
            let mut state = self.state();
            assert_eq!(stop_generation, state.stop.generation);
            state.stop.latched = false;
            state.motion = MotionState::Holding;
            state.update(None);
        }
        self.answer(&command, OutcomeKind::Completed);
    }

    async fn acknowledge_stop(&mut self) {
        let command = self.next().await;
        self.acknowledge_stop_frame(&command);
    }

    fn acknowledge_stop_frame(&mut self, command: &CommandFrame) {
        let Command::Estop {
            stop_generation: Some(generation),
            ..
        } = command.command
        else {
            panic!("expected stop, got {command:?}")
        };
        {
            let mut state = self.state();
            assert!(generation > state.stop.generation);
            state.stop = ObservedStop {
                latched: true,
                generation,
            };
            state.motion = MotionState::Stopped;
            state.update(None);
        }
        self.answer(command, OutcomeKind::Completed);
    }

    fn target(&self, command: &CommandFrame, joint: &str, target: f64, speed: f64) {
        let Command::MoveJoints {
            targets,
            stop_generation,
        } = &command.command
        else {
            panic!("{command:?}")
        };
        assert_eq!(*stop_generation, self.state().stop.generation);
        assert_eq!(targets.len(), 1);
        assert!(
            (targets[joint].position - target).abs() < 1e-12,
            "{command:?}"
        );
        assert_eq!(targets[joint].speed, speed);
    }

    async fn complete(&mut self, command: &CommandFrame, joint: &str, target: f64, speed: f64) {
        let start = self.state().joints[joint];
        for step in 1..=6 {
            let at = if step == 6 {
                target
            } else {
                start + (target - start) * f64::from(step) / 6.0
            };
            {
                let mut state = self.state();
                state.joints[joint] = at;
                if joint == "finger_1" {
                    state.joints["finger_2"] = 0.02 + (at - 0.02) * state.finger_ratio;
                }
                let moving = (step < 6).then_some((
                    joint,
                    speed.copysign(target - start),
                    1.0,
                    command.call_id,
                ));
                state.update(moving);
            }
            tokio::task::yield_now().await;
        }
        self.answer(command, OutcomeKind::Completed);
    }

    async fn round_trip(&mut self, joint: &str, start: f64, delta: f64, speed: f64) {
        let command = self.next().await;
        self.target(&command, joint, start + delta, speed);
        self.complete(&command, joint, start + delta, speed).await;
        let back = self.next().await;
        if matches!(back.command, Command::Estop { .. }) {
            self.acknowledge_stop_frame(&back);
            return;
        }
        self.target(&back, joint, start, speed);
        self.complete(&back, joint, start, speed).await;
    }

    async fn quiet(&mut self, before: usize) {
        tokio::time::sleep(SAMPLE + SAMPLE).await;
        self.drain();
        assert_eq!(self.seen.len(), before, "{:?}", self.seen);
    }
}

#[test]
fn discovery_manifest_refuses_wrong_version_missing_driver_and_invalid_cages_or_body() {
    let dir = tempfile::tempdir().unwrap();
    let driver = driver_yaml("manifest_discovery");
    let config = format!("{driver}discovery:\n  allow_without_body: true\n{TWO_JOINT_CAGES}");
    let failure = |text: &str, version, expected| {
        let path = write_manifest(dir.path(), text);
        let error = RcpManifest::load_full_for(&path, version)
            .unwrap_err()
            .to_string();
        assert!(error.contains(expected), "{error}");
    };
    failure(&config, Rcp::V1, "`discovery` requires CERULION_RCP=2");
    failure("discovery: {}\n", Rcp::V2, "`discovery` requires `driver`");
    failure(&driver, Rcp::V2, "`driver` requires an arm Body");
    failure(
        &format!("{driver}discovery: {{}}\n"),
        Rcp::V2,
        "`driver` requires an arm Body",
    );
    failure(
        &config.replace("unit: rad, ", ""),
        Rcp::V2,
        "missing field `unit`",
    );
    for (before, after, error) in [
        ("max_step: 0.12,", "max_step: 0.16,", "max_step"),
        ("max_speed: 0.04,", "max_speed: 0.06,", "max_speed"),
        ("max_probes: 8", "max_probes: 257", "compiled ceiling"),
        ("max_probes: 8", "settle_ms: 2001", "compiled ceiling"),
        ("max_probes: 8", "settle_ms: 0", "settle_ms"),
        ("max_probes: 8", "min_obs_periods: 0", "min_obs_periods"),
        ("max_probes: 8", "min_obs_periods: 101", "min_obs_periods"),
    ] {
        failure(&config.replace(before, after), Rcp::V2, error);
    }
    for topic in [
        "/manifest_discovery/obs",
        "/manifest_discovery/cmd",
        "poses",
        "/",
    ] {
        failure(
            &format!("{config}  poses: {{topic: {topic}}}\n"),
            Rcp::V2,
            "must be absolute and used once",
        );
    }
    for tool in ["discover_body", "probe_joint"] {
        failure(&format!("{config}tools:\n  - {{name: {tool}, description: test, safety_class: read, input_schema: {{type: object}}}}\n"),
            Rcp::V2, "is built in and cannot be declared");
    }
    std::fs::create_dir(dir.path().join("body")).unwrap();
    std::fs::write(dir.path().join("body/robot-card.yaml"), CARD).unwrap();
    failure(&config, Rcp::V2, "missing default Body file");
    failure(
        &format!("{config}body: {{card: does-not-exist, urdf: also-missing}}\n"),
        Rcp::V2,
        "cannot read",
    );
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink("gone", dir.path().join("body/robot.urdf")).unwrap();
        failure(&config, Rcp::V2, "cannot read");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_list_and_body_are_unchanged_and_passive_mode_has_no_probe() {
    let dir = tempfile::tempdir().unwrap();
    let path = write_manifest(dir.path(), "robot: legacy\ntools:\n  - {name: echo, description: test, safety_class: read, input_schema: {type: object}}\n");
    let loaded = RcpManifest::load_full_for(&path, Rcp::V1).unwrap();
    let legacy_root = IsolatedRoot::mint("rcpd_disc");
    let (_, client) = boot(
        &manager(&legacy_root),
        &dir.path().join("legacy.jsonl"),
        &loaded,
        Rcp::V1,
    )
    .await;
    assert_eq!(names(&client).await, ["echo", "estop", "estop_clear"]);
    for tool in ["discover_body", "probe_joint"] {
        denied(&client, tool, json!({}), "not_in_manifest").await;
    }

    write_body(
        dir.path(),
        include_str!("fixtures/body-arm-card.yaml"),
        include_str!("fixtures/body-arm.urdf"),
    );
    let tag = unique();
    let path = write_manifest(dir.path(), &driver_yaml(&tag));
    let before = RcpManifest::load_full_for(&path, Rcp::V2).unwrap();
    let arm_root = IsolatedRoot::mint("rcpd_disc");
    let (_, old) = boot(
        &manager(&arm_root),
        &dir.path().join("arm.jsonl"),
        &before,
        Rcp::V2,
    )
    .await;
    let old_names = names(&old).await;
    assert!(old_names.iter().any(|name| name == "move_joints"));
    let body = ok(&old, "describe_robot", json!({})).await;
    assert_eq!(body["schema"], "rcp.body/1");
    let path = write_manifest(
        dir.path(),
        &format!("{}discovery: {{}}\n", driver_yaml(&tag)),
    );
    let after = RcpManifest::load_full_for(&path, Rcp::V2).unwrap();
    let passive_root = IsolatedRoot::mint("rcpd_disc");
    let (_, passive) = boot(
        &manager(&passive_root),
        &dir.path().join("passive.jsonl"),
        &after,
        Rcp::V2,
    )
    .await;
    assert_eq!(
        names(&passive).await,
        old_names
            .into_iter()
            .chain(["discover_body".to_owned()])
            .collect::<Vec<_>>()
    );
    assert_eq!(ok(&passive, "describe_robot", json!({})).await, body);
    denied(&passive, "probe_joint", json!({}), "not_in_manifest").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn unknown_robot_observes_when_stopped_and_only_probes_after_clear() {
    let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
    assert_eq!(
        names(&rig.client).await,
        [
            "estop",
            "estop_clear",
            "state",
            "discover_body",
            "probe_joint"
        ]
    );
    let (result, ()) = tokio::join!(
        ok(&rig.client, "discover_body", json!({"window_ms":600})),
        async {
            for _ in 0..20 {
                rig.driver.idle(4).await;
                wait_for_observation(&rig.host, rig.driver.seq()).await;
                tokio::time::sleep(Duration::from_millis(4)).await;
            }
        },
    );
    assert_eq!(result["estopped"], true);
    assert_eq!(result["declared_status"], Value::Null);
    assert!(result["observations"]["count"].as_u64().unwrap() >= 81);
    let state = ok(&rig.client, "state", json!({})).await;
    assert_eq!(state["estopped"], true);
    assert_eq!(state["estop_clear_policy"], "agent");
    assert_eq!(state["joints"]["yaw"]["position"], 0.0);
    for tool in ["move_joints", "move_tip", "grasp", "release", "hold"] {
        denied(&rig.client, tool, json!({}), "body_unconfirmed").await;
    }
    denied(
        &rig.client,
        "probe_joint",
        json!({"joint":"yaw","delta":0.06}),
        "estopped",
    )
    .await;
    for (tool, args) in [
        ("discover_body", json!({"window_ms":10_001})),
        ("discover_body", json!({"draft":[]})),
        ("probe_joint", json!({"joint":"yaw","delta":0.06,"other":0})),
    ] {
        denied(&rig.client, tool, args, "invalid_args").await;
    }
    for tool in ["discover_body", "probe_joint"] {
        let args = json!({"joint":"yaw","delta":0.06});
        let (error, reply) = response(
            cerulion_rcpd::caller::scope(
                "remote-test".into(),
                rig.host.call(tool, args.as_object().cloned()),
            )
            .await,
        );
        assert!(error);
        assert_eq!(reply["error"]["code"], "local_only");
        assert!(reply["receipt"]["seq"].is_number());
    }
    rig.driver.quiet(0).await;
    rig.clear().await;
    let result = rig.probe("yaw", 0.06, 0.18, 0.0).await;
    assert_eq!(result["is_seat_leg"], true);
    assert_eq!(result["probes_used"], 1);
    assert_eq!(result["probes_remaining"], 7);
    assert_eq!(result["moved_bodies"], json!([]));
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn calibrated_wiggles_add_two_axes_and_export_a_loadable_draft_with_no_limits() {
    let mut rig = Rig::start(Model::Serial, Poses::Base, TWO_JOINT_CAGES).await;
    rig.clear().await;
    assert!(rig
        .client
        .list_all_resources()
        .await
        .unwrap()
        .iter()
        .all(|resource| !resource.uri.contains("discovery")));
    let passive = ok(&rig.client, "discover_body", json!({"evidence":"passive"})).await;
    assert_eq!(passive["comparison"]["passive_only"]["joints_with_axis"], 0);
    assert!(passive["draft"]["urdf"].is_null());
    for (joint, delta, speed) in [("yaw", 0.06, 0.18), ("slide", 0.009, 0.03)] {
        let seat = rig.probe(joint, delta, speed, 0.0).await;
        let measure = rig.probe(joint, -delta, speed, 0.0).await;
        assert_eq!(seat["is_seat_leg"], true);
        assert_eq!(measure["is_seat_leg"], false);
        assert!(measure["moved_bodies"]
            .as_array()
            .unwrap()
            .iter()
            .any(|name| name == "tip"));
    }
    let report = ok(
        &rig.client,
        "discover_body",
        json!({"evidence":"all","draft":true}),
    )
    .await;
    assert_eq!(report["comparison"]["passive_only"]["joints_with_axis"], 0);
    assert_eq!(
        report["comparison"]["with_probes"]["joints_with_axis"], 2,
        "{report}"
    );
    assert_eq!(report["comparison"]["delta"]["joints_with_axis"], 2);
    assert_eq!(report["joints"]["yaw"]["screw"]["kind"], "revolute");
    assert_eq!(report["joints"]["slide"]["screw"]["kind"], "prismatic");
    for (joint, axis) in [("yaw", [0.0, 0.0, 1.0]), ("slide", [1.0, 0.0, 0.0])] {
        let screw = &report["joints"][joint]["screw"];
        assert_eq!(screw["frame"], "base");
        assert_vector(&screw["axis"], axis);
    }
    assert_vector(&report["joints"]["yaw"]["screw"]["point"], [0.0; 3]);
    let record = &report["probes"]["records"][1];
    assert_ne!(
        record["settled_out"][0]["seq"],
        record["settled_out"][1]["seq"]
    );
    assert_eq!(record["settled_out"][1]["frame"], "base");
    let draft = tempfile::tempdir().unwrap();
    write_body(
        draft.path(),
        &report["draft"]["card"].to_string(),
        report["draft"]["urdf"].as_str().unwrap(),
    );
    let path = write_manifest(draft.path(), "robot: draft\n");
    let loaded = RcpManifest::load_full_for(&path, Rcp::V2).unwrap();
    assert_eq!(
        loaded.body.unwrap().body_json()["limits"]["complete"],
        false
    );
    rig.assert_audited();
}

fn assert_vector(value: &Value, expected: [f64; 3]) {
    let measured = value.as_array().unwrap();
    assert_eq!(measured.len(), expected.len());
    for (component, expected) in measured.iter().zip(expected) {
        assert!(
            (component.as_f64().unwrap() - expected).abs() < 1e-9,
            "{value}"
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn declared_panda_like_fingers_allow_coupling_and_report_body_differences() {
    let mut rig = Rig::start(Model::Fingers, Poses::Base, DECLARED_CAGES).await;
    rig.clear().await;
    for (delta, ratio) in [(0.009, 1.0), (-0.009, 0.5)] {
        rig.driver.state().finger_ratio = ratio;
        let result = rig.probe("finger_1", delta, 0.03, 0.02).await;
        assert_eq!(result["coupled"].as_array().unwrap().len(), 1);
        assert_eq!(result["coupled"][0]["joint"], "finger_2");
        assert!((result["coupled"][0]["ratio"].as_f64().unwrap() - ratio).abs() < 1e-12);
    }
    rig.probe("yaw", 0.06, 0.18, 0.0).await;
    rig.probe("yaw", -0.06, 0.18, 0.0).await;
    let report = ok(&rig.client, "discover_body", json!({})).await;
    let screw = &report["joints"]["finger_1"]["screw"];
    assert_eq!(screw["kind"], "prismatic");
    assert_vector(&screw["axis"], [0.0, 1.0, 0.0]);
    let coupling: Vec<_> = report["differences"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|diff| diff["kind"] == "coupled_joints")
        .cloned()
        .collect();
    assert_eq!(coupling.len(), 1, "{coupling:?}");
    assert_eq!(coupling[0]["joint"], "finger_1");
    assert_eq!(coupling[0]["follower"], "finger_2");
    assert!((coupling[0]["ratio"].as_f64().unwrap() - 0.5).abs() < 1e-12);
    for (kind, joint) in [
        ("axis_sign_flipped", "yaw"),
        ("body_joint_not_observed", "missing"),
        ("observed_joint_not_in_body", "extra"),
    ] {
        assert!(
            report["differences"]
                .as_array()
                .unwrap()
                .iter()
                .any(|diff| diff["kind"] == kind && diff["joint"] == joint),
            "missing {kind} for {joint}: {report}"
        );
    }
    assert!(!rig.host.estopped());
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn screw_comparison_requires_the_declared_root_frame() {
    let mut rig = Rig::start(Model::Fingers, Poses::World, DECLARED_CAGES).await;
    rig.clear().await;
    rig.driver.state().finger_ratio = 0.5;
    rig.probe("finger_1", 0.009, 0.03, 0.02).await;
    rig.probe("finger_1", -0.009, 0.03, 0.02).await;
    rig.probe("yaw", 0.06, 0.18, 0.0).await;
    rig.probe("yaw", -0.06, 0.18, 0.0).await;
    let report = ok(&rig.client, "discover_body", json!({"draft":false})).await;
    assert_eq!(report["joints"]["yaw"]["screw"]["frame"], "world");
    assert_vector(
        &report["joints"]["finger_1"]["screw"]["axis"],
        [-1.0, 0.0, 0.0],
    );
    assert_eq!(
        report["missing"],
        json!([
            {"joint":"finger_1", "fact":"declared_screw_comparison", "reason":"pose_frame_differs_from_root"},
            {"joint":"yaw", "fact":"declared_screw_comparison", "reason":"pose_frame_differs_from_root"}
        ])
    );
    assert!(report["differences"]
        .as_array()
        .unwrap()
        .iter()
        .all(|diff| {
            !matches!(
                diff["kind"].as_str(),
                Some("axis_drift" | "axis_sign_flipped" | "anchor_offset")
            )
        }));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_published_gripper_probe_ends_the_active_grip() {
    let mut rig = Rig::start_rig(Model::Fingers, Poses::Off, DECLARED_CAGES, true).await;
    rig.clear().await;
    let (grasp, ()) = tokio::join!(ok(&rig.client, "grasp", json!({"speed":0.03})), async {
        let close = rig.driver.next().await;
        rig.driver.target(&close, "finger_1", 0.0, 0.03);
        rig.driver.sample(None);
        rig.driver.answer(&close, OutcomeKind::Completed);
    },);
    assert_eq!(grasp["holding"], true, "{grasp}");
    let state = ok(&rig.client, "state", json!({})).await;
    assert_eq!(state["grip"]["fingers"]["holding"], true, "{state}");
    rig.probe("finger_1", 0.009, 0.03, 0.02).await;
    let state = ok(&rig.client, "state", json!({})).await;
    assert_eq!(state["joints"]["finger_1"]["position"], 0.02);
    assert!(state["grip"].get("fingers").is_none(), "{state}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn unknown_and_exhausted_probes_send_nothing_and_outbound_rejection_keeps_stop_open() {
    let cages = TWO_JOINT_CAGES.replace("max_probes: 8", "max_probes: 1");
    let mut rig = Rig::start(Model::Serial, Poses::Off, &cages).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    denied(
        &rig.client,
        "probe_joint",
        json!({"joint":"missing","delta":0.06}),
        "unknown_joint",
    )
    .await;
    rig.driver.quiet(before).await;
    let ((error, value), ()) = tokio::join!(
        call(
            &rig.client,
            "probe_joint",
            json!({"joint":"yaw","delta":0.06,"speed":0.18})
        ),
        async {
            let out = rig.driver.next().await;
            rig.driver.target(&out, "yaw", 0.06, 0.18);
            rig.driver.answer(&out, OutcomeKind::Rejected);
        },
    );
    assert!(error, "{value}");
    assert_eq!(value["error"]["code"], "driver_rejected");
    assert_eq!(value["outcome"], "unpublished");
    denied(
        &rig.client,
        "probe_joint",
        json!({"joint":"yaw","delta":0.06}),
        "probe_budget_exhausted",
    )
    .await;
    assert!(!rig.host.estopped());
    rig.driver.quiet(before + 1).await;
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cage_refusal_writes_no_command_and_transient_effort_breach_stops_without_return() {
    let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    denied(
        &rig.client,
        "probe_joint",
        json!({"joint":"yaw","delta":0.13}),
        "out_of_cage",
    )
    .await;
    rig.driver.quiet(before).await;
    rig.driver.idle(3).await;
    wait_for_observation(&rig.host, rig.driver.seq()).await;
    let driver = async {
        let command = rig.driver.next().await;
        rig.driver.target(&command, "yaw", 0.06, 0.18);
        rig.driver.sample(Some(("yaw", 0.18, 6.0, command.call_id)));
        rig.driver.sample(Some(("yaw", 0.18, 1.0, command.call_id)));
        rig.driver.acknowledge_stop().await;
    };
    let ((error, value), ()) = tokio::join!(
        call(
            &rig.client,
            "probe_joint",
            json!({"joint":"yaw","delta":0.06,"speed":0.18})
        ),
        driver
    );
    assert!(error, "{value}");
    assert_eq!(value["outcome"], "aborted_estopped");
    assert_eq!(value["breach"]["kind"], "effort_delta");
    assert_eq!(value["effort_change_max"], 5.0);
    assert!(rig.host.estopped());
    rig.driver.quiet(before + 2).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    denied(
        &rig.client,
        "probe_joint",
        json!({"joint":"yaw","delta":0.06}),
        "joint_quarantined",
    )
    .await;
    rig.driver.quiet(before).await;
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn repeated_driver_sequence_is_stale_and_stops_without_return() {
    let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
    rig.clear().await;
    drop(rig.driver.heartbeat.take());
    let before = rig.driver.seen.len();
    let driver = async {
        let command = rig.driver.next().await;
        rig.driver.target(&command, "yaw", 0.06, 0.18);
        for _ in 0..14 {
            {
                let mut state = rig.driver.state();
                let duplicate = state.observation().to_json().unwrap();
                publish(&mut state.observations, &duplicate);
            }
            tokio::time::sleep(SAMPLE).await;
        }
        rig.driver.acknowledge_stop().await;
    };
    let ((error, value), ()) = tokio::join!(
        call(
            &rig.client,
            "probe_joint",
            json!({"joint":"yaw","delta":0.06,"speed":0.18})
        ),
        driver
    );
    assert!(error, "{value}");
    assert_eq!(value["outcome"], "aborted_estopped");
    assert_eq!(value["breach"]["kind"], "stale");
    assert!(rig.host.estopped());
    rig.driver.quiet(before + 2).await;
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_malformed_observation_stops_the_probe_despite_fresh_valid_feedback() {
    let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    let ((error, value), ()) = tokio::join!(
        call(
            &rig.client,
            "probe_joint",
            json!({"joint":"yaw","delta":0.06,"speed":0.18})
        ),
        async {
            let out = rig.driver.next().await;
            rig.driver.target(&out, "yaw", 0.06, 0.18);
            {
                let mut state = rig.driver.state();
                let mut malformed = serde_json::to_value(state.observation()).unwrap();
                malformed["motion"] = json!("invalid_motion_state");
                publish(&mut state.observations, &malformed.to_string());
            }
            rig.driver.complete(&out, "yaw", 0.06, 0.18).await;
            let next = rig.driver.next().await;
            if matches!(next.command, Command::Estop { .. }) {
                rig.driver.acknowledge_stop_frame(&next);
            } else {
                rig.driver.target(&next, "yaw", 0.0, 0.18);
                rig.driver.complete(&next, "yaw", 0.0, 0.18).await;
            }
        },
    );
    assert!(error, "{value}");
    assert_eq!(value["outcome"], "aborted_estopped");
    assert_eq!(value["breach"]["kind"], "stale");
    assert_eq!(value["breach"]["value"], 0.0);
    assert!(rig.host.estopped());
    rig.driver.quiet(before + 2).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    denied(
        &rig.client,
        "probe_joint",
        json!({"joint":"yaw","delta":0.06}),
        "joint_quarantined",
    )
    .await;
    rig.driver.quiet(before).await;
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_joint_first_seen_during_a_probe_is_quarantined_and_the_stop_stays_in_its_window() {
    let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    let ((error, value), last_during_stop) = tokio::join!(
        call(
            &rig.client,
            "probe_joint",
            json!({"joint":"yaw","delta":0.06,"speed":0.18})
        ),
        async {
            let out = rig.driver.next().await;
            rig.driver.target(&out, "yaw", 0.06, 0.18);
            {
                let mut state = rig.driver.state();
                state.joints.insert("late".to_owned(), 0.0);
                state.update(None);
            }
            let stop = rig.driver.next().await;
            rig.driver.set_position("late", 0.5);
            let seq = rig.driver.seq();
            wait_for_observation(&rig.host, seq).await;
            rig.driver.set_position("late", 0.0);
            rig.driver.acknowledge_stop_frame(&stop);
            seq
        },
    );
    assert!(error, "{value}");
    assert_eq!(value["outcome"], "aborted_estopped");
    assert_eq!(value["breach"]["joint"], "late");
    assert!(rig.host.estopped());
    rig.driver.quiet(before + 2).await;
    let report = ok(&rig.client, "discover_body", json!({"evidence":"passive"})).await;
    assert!(report["probes"]["windows"][0][1].as_u64().unwrap() >= last_during_stop);
    assert_ne!(report["joints"]["late"]["stats"]["max_position"], 0.5);
    rig.clear().await;
    let before = rig.driver.seen.len();
    denied(
        &rig.client,
        "probe_joint",
        json!({"joint":"late","delta":0.06}),
        "joint_quarantined",
    )
    .await;
    rig.driver.quiet(before).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_driver_preempting_the_return_engages_the_stop() {
    let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    let (error, value) = {
        let probe = call(
            &rig.client,
            "probe_joint",
            json!({"joint":"yaw","delta":0.06,"speed":0.18}),
        );
        tokio::pin!(probe);
        let driver = async {
            let out = rig.driver.next().await;
            rig.driver.target(&out, "yaw", 0.06, 0.18);
            rig.driver.complete(&out, "yaw", 0.06, 0.18).await;
            let back = rig.driver.next().await;
            rig.driver.target(&back, "yaw", 0.0, 0.18);
            rig.driver.answer(&back, OutcomeKind::Preempted);
            rig.driver.acknowledge_stop().await;
        };
        tokio::select! {
            result = &mut probe => result,
            () = driver => probe.await,
        }
    };
    assert!(error, "{value}");
    assert_eq!(value["outcome"], "not_restored");
    assert_eq!(value["error"]["code"], "preempted");
    assert!(rig.host.estopped());
    rig.driver.quiet(before + 3).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn repeated_physical_probes_produce_identical_inferences() {
    async fn report() -> Value {
        let mut rig = Rig::start(Model::Serial, Poses::Base, TWO_JOINT_CAGES).await;
        rig.clear().await;
        rig.probe("yaw", 0.06, 0.18, 0.0).await;
        rig.probe("yaw", -0.06, 0.18, 0.0).await;
        assert_eq!(rig.driver.seen.len(), 5);
        ok(&rig.client, "discover_body", json!({})).await
    }
    let first = report().await;
    let second = report().await;
    assert_eq!(first["comparison"]["with_probes"]["joints_with_axis"], 1);
    for field in ["chain", "differences", "draft", "comparison"] {
        assert_eq!(first[field], second[field], "{field}");
    }
    assert_eq!(
        first["joints"]["yaw"]["screw"],
        second["joints"]["yaw"]["screw"]
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cancellation_after_outbound_dispatch_still_restores_the_joint() {
    let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
    rig.clear().await;
    let request = rig
        .client
        .send_cancellable_request(
            CallToolRequest::new(params(
                "probe_joint",
                &json!({"joint":"yaw","delta":0.06,"speed":0.18}),
            ))
            .into(),
            PeerRequestOptions::default(),
        )
        .await
        .unwrap();
    let command = rig.driver.next().await;
    rig.driver.target(&command, "yaw", 0.06, 0.18);
    request
        .cancel(Some("test cancellation".into()))
        .await
        .unwrap();
    rig.driver.complete(&command, "yaw", 0.06, 0.18).await;
    let back = rig.driver.next().await;
    rig.driver.target(&back, "yaw", 0.0, 0.18);
    rig.driver.complete(&back, "yaw", 0.0, 0.18).await;
    tokio::time::timeout(WAIT, async {
        loop {
            let report = ok(&rig.client, "discover_body", json!({})).await;
            if report["probes"]["records"][0]["outcome"] == "restored" {
                break;
            }
            tokio::time::sleep(SAMPLE).await;
        }
    })
    .await
    .unwrap();
    assert!(!rig.host.estopped());
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_hold_before_the_outbound_ack_fences_the_return() {
    let mut rig = Rig::start(Model::Fingers, Poses::Base, DECLARED_CAGES).await;
    rig.clear().await;
    let before = rig.driver.seen.len();
    let peer = &rig.client;
    let driver = async {
        let out = rig.driver.next().await;
        rig.driver.target(&out, "yaw", 0.06, 0.18);
        let (hold, ()) = tokio::join!(ok(peer, "hold", json!({})), async {
            let hold = rig.driver.next().await;
            assert!(matches!(hold.command, Command::Hold { .. }));
            rig.driver.set_position("yaw", 0.06);
            rig.driver.answer(&hold, OutcomeKind::Completed);
            rig.driver.answer(&out, OutcomeKind::Completed);
        });
        assert_eq!(hold["outcome"], "completed");
    };
    let ((error, value), ()) = tokio::join!(
        call(
            peer,
            "probe_joint",
            json!({"joint":"yaw","delta":0.06,"speed":0.18})
        ),
        driver,
    );
    assert!(error, "{value}");
    assert_eq!(value["error"]["code"], "preempted");
    assert_eq!(value["outcome"], "not_restored");
    assert!(!rig.host.estopped());
    rig.driver.quiet(before + 2).await;
    rig.assert_audited();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn unknown_or_unreceipted_outbound_completion_stops_without_a_return() {
    for kind in [OutcomeKind::Unknown, OutcomeKind::Completed] {
        let mut rig = Rig::start(Model::Serial, Poses::Off, TWO_JOINT_CAGES).await;
        rig.clear().await;
        let before = rig.driver.seen.len();
        let driver = async {
            let out = rig.driver.next().await;
            rig.driver.target(&out, "yaw", 0.06, 0.18);
            if kind == OutcomeKind::Completed {
                rig.host.receipt_sink().fail_next_sync_for_test();
            }
            rig.driver.set_position("yaw", 0.06);
            rig.driver.answer(&out, kind);
            rig.driver.acknowledge_stop().await;
        };
        let ((error, value), ()) = tokio::join!(
            call(
                &rig.client,
                "probe_joint",
                json!({"joint":"yaw","delta":0.06,"speed":0.18})
            ),
            driver,
        );
        assert!(error, "{value}");
        assert_eq!(value["outcome"], "not_restored");
        assert_eq!(
            value["error"]["code"],
            if kind == OutcomeKind::Unknown {
                "unknown"
            } else {
                "receipt_failed"
            }
        );
        assert!(rig.host.estopped());
        rig.driver.quiet(before + 2).await;
        rig.assert_audited();
    }
}
