// SPDX-License-Identifier: AGPL-3.0-only
//! Headless MuJoCo + CycloneDDS -> `dds_bridge` live end-to-end tests for
//! Unitree Go2 (`go2.mujoco.bridge.yaml`) and G1 (`g1.bridge.yaml`).
//!
//! Gated behind `#[ignore]` so normal `cargo test -p dds_bridge` stays fast
//! and dependency-free. Run via:
//!
//! ```bash
//! cd examples/go2
//! CERULION_MUJOCO_PYTHON=/path/to/venv/bin/python \
//!   cargo test -p dds_bridge --test mujoco_dds_e2e_test -- --ignored --test-threads=1 --nocapture
//! ```

use std::io::{BufRead, BufReader};
use std::net::{IpAddr, Ipv4Addr};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::clock::{RealClock, VirtualClock};
use cerulion_core::codegen::{parse_rosmsg, FrameValueKind, FrameWalker, MessageSchema};
use cerulion_core::graph::config::{GraphConfig, NodeDef, OutputDef};
use cerulion_core::graph::node::NodeEntry;
use cerulion_core::graph::node_plugin_abi::RawIngress;
use cerulion_core::graph::GraphRuntime;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::WireHeader;
use indexmap::IndexMap;
use native_ros2_messages::nav_msgs::Odometry;

use dds_bridge::config::BridgeConfig;
use dds_bridge::generic::bridge_codec_with_store;
use dds_bridge::pump::BridgePump;
use dds_bridge::queue::SampleQueue;
use dds_bridge::{DdsBridge, DdsBridgeEntry};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn schemas_dir() -> PathBuf {
    workspace_root().join("schemas")
}

fn sim_script_path() -> PathBuf {
    workspace_root().join("sim/mujoco_dds_sim.py")
}

fn python_bin() -> String {
    std::env::var("CERULION_MUJOCO_PYTHON").unwrap_or_else(|_| "python3".to_string())
}

struct SimChildGuard {
    child: Child,
}

impl SimChildGuard {
    fn spawn(robot: &str, domain_id: u16) -> Self {
        let py = python_bin();
        let script = sim_script_path();
        assert!(
            script.exists(),
            "simulator script missing at {}",
            script.display()
        );
        let child = Command::new(&py)
            .arg(&script)
            .arg("--robot")
            .arg(robot)
            .arg("--domain-id")
            .arg(domain_id.to_string())
            .arg("--iface")
            .arg("127.0.0.1")
            .arg("--rate")
            .arg("50")
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .unwrap_or_else(|e| {
                panic!(
                    "failed to spawn `{py} {}`: {e} (set CERULION_MUJOCO_PYTHON to a venv with mujoco + cyclonedds)",
                    script.display()
                )
            });

        let mut guard = Self { child };
        let stdout = guard.child.stdout.take().expect("sim stdout piped");
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let mut reader = BufReader::new(stdout);
            let mut line = String::new();
            let res = reader.read_line(&mut line).map(|n| (n, line));
            let _ = tx.send(res);
        });

        let (n, line) = rx
            .recv_timeout(Duration::from_secs(20))
            .expect("timed out after 20s waiting for READY from mujoco_dds_sim.py")
            .expect("failed reading READY line from mujoco_dds_sim.py");
        assert!(
            n > 0 && line.starts_with("READY "),
            "mujoco_dds_sim.py exited before READY (got {line:?})"
        );
        guard
    }
}

impl Drop for SimChildGuard {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

struct PumpThreadGuard {
    stop: Arc<AtomicBool>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl PumpThreadGuard {
    fn stop_and_join(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(h) = self.handle.take() {
            h.join().expect("pump thread joins");
        }
    }
}

impl Drop for PumpThreadGuard {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn load_unitree_schemas_for_walker() -> Vec<MessageSchema> {
    let dir = schemas_dir();
    let mut out = Vec::new();
    for (pkg, names) in [
        (
            "unitree_go",
            &[
                "IMUState",
                "MotorState",
                "MotorCmd",
                "BmsState",
                "BmsCmd",
                "LowState",
                "LowCmd",
            ][..],
        ),
        (
            "unitree_hg",
            &["IMUState", "MotorState", "MotorCmd", "LowState", "LowCmd"][..],
        ),
    ] {
        for &name in names {
            let p = dir.join(pkg).join("msg").join(format!("{name}.msg"));
            let text = std::fs::read_to_string(&p)
                .unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()));
            out.push(
                parse_rosmsg(&text, name, Some(pkg))
                    .unwrap_or_else(|e| panic!("failed to parse {pkg}/{name}: {e:?}")),
            );
        }
    }
    out
}

fn build_bridge_graph(
    tag: &str,
    odom_topic: &str,
    queue: Arc<Mutex<SampleQueue>>,
    mgr: &Arc<TransportManager>,
) -> GraphRuntime {
    let clock = Arc::new(VirtualClock::new());
    let config = GraphConfig {
        level_assignments: None,
        network: None,
        process_groups: Default::default(),
        process_group_order: Default::default(),
        multi_publisher_topics: Vec::new(),
        name: None,
        identity: format!("dds_bridge_mujoco_{tag}"),
        prefix: format!("mj_{tag}"),
        nodes: vec![NodeDef {
            isolate: None,
            params: Default::default(),
            ros2: None,
            id: "bridge".to_string(),
            node_type: "dds_bridge".to_string(),
            inputs: vec![],
            outputs: [
                ("cloud", "sensor_msgs/PointCloud2", Some(1024 * 1024), None),
                ("odom", "nav_msgs/Odometry", None, Some(odom_topic)),
                ("twist", "geometry_msgs/TwistStamped", None, None),
                ("request_json", "std_msgs/String", None, None),
            ]
            .into_iter()
            .map(|(name, schema, max_slice_len, topic)| OutputDef {
                name: name.to_string(),
                schema: schema.to_string(),
                max_slice_len,
                history_size: 0,
                topic: topic.map(str::to_string),
            })
            .collect(),
        }],
    };
    let mut factories: IndexMap<String, Box<dyn NodeEntry>> = IndexMap::new();
    factories.insert(
        "bridge".to_string(),
        Box::new(DdsBridgeEntry::with_state(DdsBridge::with_shared_queue(
            queue,
        ))),
    );
    GraphRuntime::build(config, factories, mgr, clock).expect("bridge graph builds")
}

struct OdomSnapshot {
    pos: [f64; 3],
    quat_xyzw: [f64; 4],
}

fn run_mujoco_bridge_capture(
    robot: &str,
    config_rel_path: &str,
    domain_id: u16,
    odom_topic: &str,
    lowstate_topic: &str,
) -> (OdomSnapshot, Vec<Vec<u8>>) {
    let _ = tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .try_init();

    let _sim = SimChildGuard::spawn(robot, domain_id);

    let mgr = TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("dds_bridge_mujoco_{robot}"),
            clock: Arc::new(RealClock),
            subscriber_buffer_size: 32,
            network: None,
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("init isolated transport");

    let queue = Arc::new(Mutex::new(SampleQueue::default()));
    let mut rt = build_bridge_graph(robot, odom_topic, Arc::clone(&queue), &mgr);

    let mut odom_sub = mgr.create_subscriber(odom_topic).expect("odom subscriber");
    let low_sub = mgr
        .create_subscriber(lowstate_topic)
        .expect("lowstate subscriber");

    let mut bridge_cfg = BridgeConfig::from_file(&workspace_root().join(config_rel_path))
        .expect("bridge config validates");
    bridge_cfg.domain_id = domain_id;
    bridge_cfg.only_networks = vec![IpAddr::V4(Ipv4Addr::LOCALHOST)];

    let stop = Arc::new(AtomicBool::new(false));
    let pump_stop = Arc::clone(&stop);
    let mut pump = BridgePump::with_transport(
        bridge_cfg,
        Arc::clone(&queue),
        RawIngress::native(Arc::clone(&mgr)),
    );
    let pump_stats = pump.stats();
    let pump_thread = std::thread::spawn(move || {
        while !pump_stop.load(Ordering::SeqCst) {
            pump.run_helper_iteration();
        }
    });
    let pump_guard = PumpThreadGuard {
        stop,
        handle: Some(pump_thread),
    };

    let deadline = Instant::now() + Duration::from_secs(20);
    let mut odom_seen: Option<OdomSnapshot> = None;
    let mut low_frames: Vec<Vec<u8>> = Vec::new();

    while Instant::now() < deadline && (odom_seen.is_none() || low_frames.len() < 3) {
        rt.trigger_external("bridge").expect("trigger bridge");
        rt.step(Duration::from_millis(20));

        if odom_seen.is_none() {
            if let Some(snap) = odom_sub
                .try_view::<Odometry, _>(|v| OdomSnapshot {
                    pos: [
                        v.pose.pose.position.x,
                        v.pose.pose.position.y,
                        v.pose.pose.position.z,
                    ],
                    quat_xyzw: [
                        v.pose.pose.orientation.x,
                        v.pose.pose.orientation.y,
                        v.pose.pose.orientation.z,
                        v.pose.pose.orientation.w,
                    ],
                })
                .expect("try_view odom")
            {
                odom_seen = Some(snap);
            }
        }

        low_sub
            .try_receive(|msg| {
                if low_frames.len() < 5 {
                    let mut f = vec![0u8; WireHeader::SIZE];
                    msg.header().write_to_buf(&mut f);
                    f.extend_from_slice(msg.payload());
                    low_frames.push(f);
                }
            })
            .expect("try_receive lowstate");

        std::thread::sleep(Duration::from_millis(20));
    }

    pump_guard.stop_and_join();

    let odom = odom_seen.unwrap_or_else(|| {
        panic!(
            "[{robot}] no /odom frame arrived within 20 s; pump[{}]",
            pump_stats.render()
        )
    });
    assert!(
        low_frames.len() >= 2,
        "[{robot}] expected >=2 lowstate frames within 20 s, got {}; pump[{}]",
        low_frames.len(),
        pump_stats.render()
    );

    (odom, low_frames)
}

fn nested_elem_field<'a>(v: &'a FrameValueKind<'a>, name: &str) -> Option<&'a FrameValueKind<'a>> {
    match v {
        FrameValueKind::Nested(n) => n.field(name),
        other => panic!("expected Nested array element, got {other:?}"),
    }
}

#[test]
#[ignore] // Requires Python venv with mujoco + cyclonedds (run in dedicated MuJoCo CI job)
fn go2_mujoco_sportmodestate_and_lowstate_bridge_e2e() {
    let (odom, low_frames) = run_mujoco_bridge_capture(
        "go2",
        "graphs/go2.mujoco.bridge.yaml",
        71,
        "/go2/odom",
        "/go2/lowstate",
    );

    let qnorm = odom.quat_xyzw.iter().map(|v| v * v).sum::<f64>().sqrt();
    assert!(
        (qnorm - 1.0).abs() < 1e-2,
        "go2 odom quaternion not unit-length: {:?} (norm={qnorm})",
        odom.quat_xyzw
    );
    // Upright standing Go2 has w component dominant after [w,x,y,z] -> [x,y,z,w] reorder.
    assert!(
        odom.quat_xyzw[3].abs() > 0.7,
        "go2 odom quaternion w should be dominant for upright stance: {:?}",
        odom.quat_xyzw
    );
    assert!(
        odom.pos[2] > 0.1 && odom.pos[2] < 1.0,
        "go2 odom standing height z out of physical range: {:?}",
        odom.pos
    );

    let codec = bridge_codec_with_store(&[schemas_dir()]);
    let expected_hash = codec
        .schema_hash("unitree_go/LowState")
        .expect("unitree_go/LowState hash");
    let (walker, warnings) = FrameWalker::new(load_unitree_schemas_for_walker());
    assert!(warnings.is_empty(), "walker warnings: {warnings:?}");

    let mut ticks = Vec::new();
    for frame in &low_frames {
        let hdr = WireHeader::read_from_buf(frame).expect("header parses");
        assert_eq!(hdr.schema_hash, expected_hash, "go2 lowstate schema hash");
        assert!(hdr.timestamp_ns > 0, "real transport clock stamp");

        let fv = walker.walk_by_hash(frame).expect("walk go2 lowstate");
        let tick = match fv.field("tick") {
            Some(FrameValueKind::U32(t)) => *t,
            other => panic!("tick: {other:?}"),
        };
        ticks.push(tick);

        match fv.field("imu_state") {
            Some(FrameValueKind::Nested(imu)) => {
                match imu.field("quaternion") {
                    Some(FrameValueKind::PrimArray(q)) => {
                        let qv: Vec<f32> = q.iter_f32().collect();
                        let n = qv.iter().map(|v| v * v).sum::<f32>().sqrt();
                        assert!((n - 1.0).abs() < 1e-2, "go2 imu quat norm={n}");
                    }
                    other => panic!("imu.quaternion: {other:?}"),
                }
                match imu.field("accelerometer") {
                    Some(FrameValueKind::PrimArray(a)) => {
                        let av: Vec<f32> = a.iter_f32().collect();
                        let mag = av.iter().map(|v| v * v).sum::<f32>().sqrt();
                        assert!(
                            mag > 1.0,
                            "go2 imu accel magnitude should be non-zero: {av:?}"
                        );
                    }
                    other => panic!("imu.accelerometer: {other:?}"),
                }
            }
            other => panic!("imu_state: {other:?}"),
        }

        match fv.field("motor_state") {
            Some(FrameValueKind::Array(motors)) => {
                assert_eq!(motors.len(), 20);
                for (i, m) in motors.iter().enumerate() {
                    let expected_mode = if i < 12 { 1 } else { 0 };
                    assert_eq!(
                        nested_elem_field(m, "mode"),
                        Some(&FrameValueKind::U8(expected_mode)),
                        "go2 motor[{i}].mode"
                    );
                }
            }
            other => panic!("motor_state: {other:?}"),
        }
    }

    assert!(
        ticks.last().unwrap() > ticks.first().unwrap(),
        "go2 lowstate tick must progress across frames: {ticks:?}"
    );
}

#[test]
#[ignore] // Requires Python venv with mujoco + cyclonedds (run in dedicated MuJoCo CI job)
fn g1_mujoco_sportmodestate_and_lowstate_bridge_e2e() {
    let (odom, low_frames) = run_mujoco_bridge_capture(
        "g1",
        "graphs/g1.bridge.yaml",
        72,
        "/g1/odom",
        "/g1/lowstate",
    );

    let qnorm = odom.quat_xyzw.iter().map(|v| v * v).sum::<f64>().sqrt();
    assert!(
        (qnorm - 1.0).abs() < 1e-2,
        "g1 odom quaternion not unit-length: {:?} (norm={qnorm})",
        odom.quat_xyzw
    );
    assert!(
        odom.quat_xyzw[3].abs() > 0.7,
        "g1 odom quaternion w should be dominant for upright stance: {:?}",
        odom.quat_xyzw
    );
    assert!(
        odom.pos[2] > 0.3 && odom.pos[2] < 1.5,
        "g1 odom standing height z out of physical range: {:?}",
        odom.pos
    );

    let codec = bridge_codec_with_store(&[schemas_dir()]);
    let expected_hash = codec
        .schema_hash("unitree_hg/LowState")
        .expect("unitree_hg/LowState hash");
    let (walker, warnings) = FrameWalker::new(load_unitree_schemas_for_walker());
    assert!(warnings.is_empty(), "walker warnings: {warnings:?}");

    let mut ticks = Vec::new();
    for frame in &low_frames {
        let hdr = WireHeader::read_from_buf(frame).expect("header parses");
        assert_eq!(hdr.schema_hash, expected_hash, "g1 lowstate schema hash");
        assert!(hdr.timestamp_ns > 0, "real transport clock stamp");

        let fv = walker.walk_by_hash(frame).expect("walk g1 lowstate");
        assert_eq!(
            fv.field("mode_machine"),
            Some(&FrameValueKind::U8(5)),
            "g1 mode_machine"
        );
        let tick = match fv.field("tick") {
            Some(FrameValueKind::U32(t)) => *t,
            other => panic!("tick: {other:?}"),
        };
        ticks.push(tick);

        match fv.field("imu_state") {
            Some(FrameValueKind::Nested(imu)) => {
                assert_eq!(
                    imu.field("temperature"),
                    Some(&FrameValueKind::I16(310)),
                    "g1 imu int16 temperature"
                );
                match imu.field("quaternion") {
                    Some(FrameValueKind::PrimArray(q)) => {
                        let qv: Vec<f32> = q.iter_f32().collect();
                        let n = qv.iter().map(|v| v * v).sum::<f32>().sqrt();
                        assert!((n - 1.0).abs() < 1e-2, "g1 imu quat norm={n}");
                    }
                    other => panic!("imu.quaternion: {other:?}"),
                }
            }
            other => panic!("imu_state: {other:?}"),
        }

        match fv.field("motor_state") {
            Some(FrameValueKind::Array(motors)) => {
                assert_eq!(motors.len(), 35);
                for (i, m) in motors.iter().enumerate() {
                    let expected_mode = if i < 29 { 1 } else { 0 };
                    assert_eq!(
                        nested_elem_field(m, "mode"),
                        Some(&FrameValueKind::U8(expected_mode)),
                        "g1 motor[{i}].mode"
                    );
                }
            }
            other => panic!("motor_state: {other:?}"),
        }
    }

    assert!(
        ticks.last().unwrap() > ticks.first().unwrap(),
        "g1 lowstate tick must progress across frames: {ticks:?}"
    );
}
