// SPDX-License-Identifier: AGPL-3.0-only
//! Remote recipe-3 attach tests through real `cerulion_vizd` instances.
//!
//! Covers:
//! - catalog `schema_hash` selection (single demand, never try-one-then-other);
//! - two viewers simultaneously open on a 2.1.0 (recipe-3) robot;
//! - a 2.1.0 robot viewed while another local program already uses the topic;
//! - refusal of a recipe-3 type whose nested definition differs between robot
//!   and viewer;
//! - fallback to recipe 4 when catalog `schema_hash` is missing, 0, or foreign.

#![cfg(unix)]

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::clock::VirtualClock;
use cerulion_core::message::ShmMessage;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::{MaxPayloadCapacity, MaxSliceLen, StepTag, WireHeader};
use cerulion_core::{CatalogEntry, CatalogReply, SchemaDoc, SchemaEncoding, SchemaReply};
use cerulion_viz::schema_registry::VizWalker;
use cerulion_viz::sink::SinkState;
use cerulion_viz::worker::VizLogWorker;
use cerulion_vizd::{
    start_on_socket_with_viz_walker, ControlSocket, DemandPlane, NoCatalogEventSource,
    RunningDaemon, DEFAULT_POLL_INTERVAL,
};
use native_ros2_messages::builtin_interfaces::TimeSnapshot;
use native_ros2_messages::geometry_msgs::{QuaternionSnapshot, Vector3Snapshot};
use native_ros2_messages::sensor_msgs::{Imu, ImuSnapshot};
use native_ros2_messages::std_msgs::{Header, HeaderSnapshot};
use serde_json::{json, Value};

const BOUND: Duration = Duration::from_secs(15);

/// Strict netd-like DemandPlane: pins the first `schema_hash` demanded for
/// `(robot, topic)` and refuses any subsequent demand for the same
/// `(robot, topic)` with a different hash.
struct StrictNetdPlane {
    catalogs: Vec<CatalogReply>,
    schemas: BTreeMap<String, Vec<SchemaReply>>,
    catalog_error: Option<String>,
    active: Mutex<BTreeMap<(String, String), (u64, usize)>>,
    demand_log: Mutex<Vec<(String, String, u64)>>,
}

impl StrictNetdPlane {
    fn new(catalogs: Vec<CatalogReply>, schemas: BTreeMap<String, Vec<SchemaReply>>) -> Self {
        Self {
            catalogs,
            schemas,
            catalog_error: None,
            active: Mutex::new(BTreeMap::new()),
            demand_log: Mutex::new(Vec::new()),
        }
    }

    fn with_catalog_error(mut self, err: impl Into<String>) -> Self {
        self.catalog_error = Some(err.into());
        self
    }

    fn pre_register_local_program(&self, robot: &str, topic: &str, schema_hash: u64) {
        let mut active = self.active.lock().unwrap();
        active.insert((robot.to_string(), topic.to_string()), (schema_hash, 1));
    }

    fn demands(&self) -> Vec<(String, String, u64)> {
        self.demand_log.lock().unwrap().clone()
    }
}

impl DemandPlane for StrictNetdPlane {
    fn demand(&self, robot: &str, topic: &str, schema_hash: u64) -> Result<(), String> {
        self.demand_log
            .lock()
            .unwrap()
            .push((robot.to_string(), topic.to_string(), schema_hash));
        let mut active = self.active.lock().unwrap();
        let key = (robot.to_string(), topic.to_string());
        if let Some((existing_hash, count)) = active.get_mut(&key) {
            if *existing_hash != schema_hash {
                return Err(format!(
                    "netd refused conflicting schema_hash 0x{schema_hash:016X} for ({robot}, {topic}); \
                     already pinned at 0x{existing_hash:016X}"
                ));
            }
            *count += 1;
        } else {
            active.insert(key, (schema_hash, 1));
        }
        Ok(())
    }

    fn release(&self, robot: &str, topic: &str) -> Result<(), String> {
        let mut active = self.active.lock().unwrap();
        let key = (robot.to_string(), topic.to_string());
        if let Some((_, count)) = active.get_mut(&key) {
            *count = count.saturating_sub(1);
            if *count == 0 {
                active.remove(&key);
            }
        }
        Ok(())
    }

    fn query_catalog(&self, robot: &str) -> Result<Vec<CatalogReply>, String> {
        if let Some(err) = &self.catalog_error {
            return Err(err.clone());
        }
        Ok(self
            .catalogs
            .iter()
            .filter(|c| c.robot == robot)
            .cloned()
            .collect())
    }

    fn query_catalog_all(&self) -> Result<Vec<CatalogReply>, String> {
        Ok(self.catalogs.clone())
    }

    fn query_schema(&self, _robot: &str, requested: &str) -> Result<Vec<SchemaReply>, String> {
        Ok(self.schemas.get(requested).cloned().unwrap_or_default())
    }
}

struct Client {
    writer: UnixStream,
    reader: BufReader<UnixStream>,
}

impl Client {
    fn connect(socket: &Path) -> Self {
        let writer = UnixStream::connect(socket).expect("connect test daemon");
        writer.set_read_timeout(Some(BOUND)).unwrap();
        writer.set_write_timeout(Some(BOUND)).unwrap();
        let mut reader = BufReader::new(writer.try_clone().unwrap());
        let mut hello = String::new();
        reader.read_line(&mut hello).expect("read hello");
        let _: Value = serde_json::from_str(&hello).expect("hello JSON");
        Self { writer, reader }
    }

    fn request(&mut self, request: Value) -> Value {
        writeln!(self.writer, "{request}").expect("write request");
        let mut reply = String::new();
        self.reader.read_line(&mut reply).expect("read reply");
        serde_json::from_str(&reply).expect("reply JSON")
    }
}

struct TestDir(PathBuf);

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn unique_dir(tag: &str) -> TestDir {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let n = NEXT.fetch_add(1, Ordering::Relaxed);
    let dir = PathBuf::from(format!("/tmp/cer-viz-r3-{tag}-{}-{n}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("create test dir");
    TestDir(dir)
}

fn spawn_daemon(
    dir: &Path,
    name: &str,
    manager: Arc<TransportManager>,
    walker: VizWalker,
    plane: Arc<dyn DemandPlane>,
) -> (PathBuf, RunningDaemon) {
    let sock_path = dir.join(format!("{name}.sock"));
    let control = ControlSocket::acquire(sock_path.clone()).expect("acquire socket");
    let (rec, _storage) = rerun::RecordingStreamBuilder::new(name)
        .memory()
        .expect("memory rerun stream");
    let worker =
        VizLogWorker::spawn_with_viz_walker(rec, walker.clone(), SinkState::new()).expect("worker");
    let daemon = start_on_socket_with_viz_walker(
        control,
        DEFAULT_POLL_INTERVAL,
        manager,
        worker,
        walker,
        None,
        plane,
        Arc::new(NoCatalogEventSource),
    )
    .expect("start daemon");
    (sock_path, daemon)
}

fn imu_frame(hash: u64, accel_z: f64) -> Vec<u8> {
    let cap = MaxPayloadCapacity::try_new(16 * 1024).unwrap();
    let hdr_snap = HeaderSnapshot {
        stamp: TimeSnapshot { sec: 5, nanosec: 0 },
        frame_id: "imu_link".to_string(),
    };
    let mut hdr_buf = vec![0u8; 4096];
    let hdr_len = {
        let mut w = Header::build_writer(&mut hdr_buf, cap, Arc::from("hdr"));
        w.write_from_snapshot(&hdr_snap).unwrap();
        Header::payload_wire_size(&w)
    };
    hdr_buf.truncate(hdr_len);

    let snap = ImuSnapshot {
        header: hdr_buf,
        orientation: QuaternionSnapshot {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        },
        linear_acceleration: Vector3Snapshot {
            x: 0.0,
            y: 0.0,
            z: accel_z,
        },
        ..Default::default()
    };
    let mut payload = vec![0u8; 16 * 1024];
    let len = {
        let mut w = Imu::build_writer(&mut payload, cap, Arc::from("imu"));
        w.write_from_snapshot(&snap).unwrap();
        Imu::payload_wire_size(&w)
    };
    payload.truncate(len);
    let mut frame = vec![0u8; WireHeader::SIZE];
    WireHeader {
        schema_hash: hash,
        total_size: (WireHeader::SIZE + payload.len()) as u32,
        offset_table_offset: (WireHeader::SIZE + Imu::WIRE_FIXED_SIZE) as u32,
        offset_table_count: Imu::VARIABLE_FIELD_COUNT as u32,
        sequence: 1,
        timestamp_ns: 10_000,
        step_tag: StepTag::UNTAGGED,
    }
    .write_to_buf(&mut frame);
    frame.extend_from_slice(&payload);
    frame
}

fn catalog_reply(
    robot: &str,
    topic: &str,
    schema_name: &str,
    schema_hash: Option<u64>,
) -> CatalogReply {
    CatalogReply {
        version: 1,
        robot: robot.to_string(),
        entries: vec![CatalogEntry {
            topic: topic.to_string(),
            schema_name: Some(schema_name.to_string()),
            schema_hash,
            egress_qos: None,
            provenance: cerulion_core::CatalogProvenance::Runtime,
            producer_count: None,
            liveness: None,
        }],
        error: None,
        wire_header_version: 1,
    }
}

fn wait_for_imu_sample(client: &mut Client, local_channel: &str, expected_z: f64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let resp = client.request(json!({
            "id": 99,
            "method": "sample",
            "topic": local_channel,
            "n": 5,
        }));
        if resp["ok"] == json!(true) {
            if let Some(rows) = resp["rows"].as_array() {
                if let Some(z) = rows
                    .iter()
                    .find_map(|r| r["fields"]["linear_acceleration"]["z"].as_f64())
                {
                    assert!(
                        (z - expected_z).abs() < 1e-6,
                        "expected linear_acceleration.z={expected_z}, got {z}"
                    );
                    return;
                }
            }
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for decoded recipe-3 Imu sample; last resp={resp}"
        );
        std::thread::sleep(Duration::from_millis(25));
    }
}

#[test]
fn remote_recipe3_attach_uses_catalog_hash_in_single_demand_and_decodes_field_values() {
    let dir = unique_dir("single");
    let walker = VizWalker::builtin();
    let r3 = walker.recipe3_hash_for("sensor_msgs/Imu").unwrap();
    let r4 = walker.schema_hash_for("sensor_msgs/Imu").unwrap();
    assert_ne!(r3, r4);

    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/robot/imu",
            "sensor_msgs/Imu",
            Some(r3),
        )],
        BTreeMap::new(),
    ));
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r3_single_viz".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("manager");

    let local_channel = plane.local_channel("bot210", "/robot/imu").unwrap();
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut raw_pub = manager
        .create_publisher(&local_channel, slice, 8)
        .expect("raw pub");

    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), walker, plane.clone());
    let mut client = Client::connect(&sock);

    let attach = client.request(json!({
        "id": 1,
        "method": "attach",
        "topic": "/robot/imu",
        "robot": "bot210",
    }));
    assert_eq!(attach["ok"], json!(true), "attach failed: {attach}");
    assert_eq!(
        plane.demands(),
        vec![("bot210".into(), "/robot/imu".into(), r3)]
    );

    let _ = client.request(json!({ "id": 2, "method": "sample", "topic": local_channel, "n": 5 }));
    let frame = imu_frame(r3, 9.81);
    for _ in 0..3 {
        raw_pub.publish_raw(&frame).expect("publish raw");
        std::thread::sleep(Duration::from_millis(20));
    }

    wait_for_imu_sample(&mut client, &local_channel, 9.81);
    drop(client);
    daemon.shutdown();
}

#[test]
fn two_viewers_on_same_recipe3_robot_both_succeed_without_hash_conflict() {
    let dir = unique_dir("two_viewers");
    let walker = VizWalker::builtin();
    let r3 = walker.recipe3_hash_for("sensor_msgs/Imu").unwrap();

    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/robot/imu",
            "sensor_msgs/Imu",
            Some(r3),
        )],
        BTreeMap::new(),
    ));
    let iox_cfg = cerulion_core::testing::iceoryx_test_config();
    let manager1 = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r3_two_viz_1".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        iox_cfg.clone(),
    )
    .expect("manager1");
    let manager2 = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r3_two_viz_2".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        iox_cfg,
    )
    .expect("manager2");

    let local_channel = plane.local_channel("bot210", "/robot/imu").unwrap();
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut raw_pub = manager1
        .create_publisher(&local_channel, slice, 8)
        .expect("raw pub");

    let (sock1, mut daemon1) = spawn_daemon(
        &dir.0,
        "viz1",
        Arc::clone(&manager1),
        walker.clone(),
        plane.clone(),
    );
    let (sock2, mut daemon2) = spawn_daemon(&dir.0, "viz2", manager2, walker, plane.clone());

    let mut c1 = Client::connect(&sock1);
    let mut c2 = Client::connect(&sock2);

    let a1 = c1
        .request(json!({ "id": 1, "method": "attach", "topic": "/robot/imu", "robot": "bot210" }));
    let a2 = c2
        .request(json!({ "id": 1, "method": "attach", "topic": "/robot/imu", "robot": "bot210" }));
    assert_eq!(a1["ok"], json!(true), "viewer 1 attach failed: {a1}");
    assert_eq!(a2["ok"], json!(true), "viewer 2 attach failed: {a2}");
    assert_eq!(
        plane.demands(),
        vec![
            ("bot210".into(), "/robot/imu".into(), r3),
            ("bot210".into(), "/robot/imu".into(), r3),
        ]
    );

    let _ = c1.request(json!({ "id": 2, "method": "sample", "topic": local_channel, "n": 5 }));
    let _ = c2.request(json!({ "id": 2, "method": "sample", "topic": local_channel, "n": 5 }));

    let frame = imu_frame(r3, 9.81);
    for _ in 0..3 {
        raw_pub.publish_raw(&frame).expect("publish raw");
        std::thread::sleep(Duration::from_millis(20));
    }

    wait_for_imu_sample(&mut c1, &local_channel, 9.81);
    wait_for_imu_sample(&mut c2, &local_channel, 9.81);
    drop(c1);
    drop(c2);
    daemon1.shutdown();
    daemon2.shutdown();
}

#[test]
fn viewer_attaches_recipe3_robot_while_another_local_program_already_uses_topic() {
    let dir = unique_dir("coexist");
    let walker = VizWalker::builtin();
    let r3 = walker.recipe3_hash_for("sensor_msgs/Imu").unwrap();

    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/robot/imu",
            "sensor_msgs/Imu",
            Some(r3),
        )],
        BTreeMap::new(),
    ));
    // Another program on the viewing computer already holds an active netd demand at r3.
    plane.pre_register_local_program("bot210", "/robot/imu", r3);

    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r3_coexist_viz".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("manager");

    let local_channel = plane.local_channel("bot210", "/robot/imu").unwrap();
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut raw_pub = manager
        .create_publisher(&local_channel, slice, 8)
        .expect("raw pub");

    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), walker, plane.clone());
    let mut client = Client::connect(&sock);

    let attach = client.request(json!({
        "id": 1,
        "method": "attach",
        "topic": "/robot/imu",
        "robot": "bot210",
    }));
    assert_eq!(
        attach["ok"],
        json!(true),
        "viewer must coexist with existing local program: {attach}"
    );
    assert_eq!(
        plane.demands(),
        vec![("bot210".into(), "/robot/imu".into(), r3)]
    );

    let _ = client.request(json!({ "id": 2, "method": "sample", "topic": local_channel, "n": 5 }));
    let frame = imu_frame(r3, 9.81);
    for _ in 0..3 {
        raw_pub.publish_raw(&frame).expect("publish raw");
        std::thread::sleep(Duration::from_millis(20));
    }

    wait_for_imu_sample(&mut client, &local_channel, 9.81);
    drop(client);
    daemon.shutdown();
}

#[test]
fn remote_recipe3_with_differing_nested_definition_is_refused_before_demanding() {
    let dir = unique_dir("nested_mismatch");
    let local_docs = vec![
        SchemaDoc {
            qualified: "custom_msgs/Inner".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "string tag\nfloat64 x\n".to_string(),
            deps: Vec::new(),
        },
        SchemaDoc {
            qualified: "custom_msgs/Envelope".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "custom_msgs/Inner inner\n".to_string(),
            deps: vec!["custom_msgs/Inner".to_string()],
        },
    ];
    let walker = VizWalker::with_store_and_docs(&[], &local_docs);
    let r3 = walker.recipe3_hash_for("custom_msgs/Envelope").unwrap();

    // Robot serves a DIFFERENT nested `custom_msgs/Inner` (extra field) — same recipe-3 hash!
    let robot_reply = SchemaReply {
        version: 1,
        robot: "bot210".to_string(),
        requested: "custom_msgs/Envelope".to_string(),
        docs: vec![
            SchemaDoc {
                qualified: "custom_msgs/Inner".to_string(),
                encoding: SchemaEncoding::Msg,
                text: "string tag\nfloat64 x\nfloat64 extra\n".to_string(),
                deps: Vec::new(),
            },
            SchemaDoc {
                qualified: "custom_msgs/Envelope".to_string(),
                encoding: SchemaEncoding::Msg,
                text: "custom_msgs/Inner inner\n".to_string(),
                deps: vec!["custom_msgs/Inner".to_string()],
            },
        ],
        error: None,
    };
    let mut schemas = BTreeMap::new();
    schemas.insert("custom_msgs/Envelope".to_string(), vec![robot_reply]);

    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/robot/env",
            "custom_msgs/Envelope",
            Some(r3),
        )],
        schemas,
    ));
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r3_mismatch_viz".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("manager");

    let (sock, mut daemon) = spawn_daemon(&dir.0, "viz1", manager, walker, plane.clone());
    let mut client = Client::connect(&sock);

    let attach = client.request(json!({
        "id": 1,
        "method": "attach",
        "topic": "/robot/env",
        "robot": "bot210",
    }));
    assert_eq!(
        attach["ok"],
        json!(false),
        "mismatched nested recipe-3 definition must be refused: {attach}"
    );
    let err = attach["error"].as_str().unwrap_or("");
    assert_eq!(
        err,
        "'custom_msgs/Envelope' from robot 'bot210' can't be shown because the robot and this computer define it, or a type inside it, differently. Use the same message definitions on both, then attach again.",
        "expected exact approved nested-definition mismatch error, got: {err}"
    );
    assert!(
        plane.demands().is_empty(),
        "must not issue any netd demand when nested definition differs: {:?}",
        plane.demands()
    );
    drop(client);
    daemon.shutdown();
}

#[test]
fn missing_zero_or_foreign_catalog_hash_demands_recipe4_without_retrying() {
    let walker = VizWalker::builtin();
    let r4 = walker.schema_hash_for("sensor_msgs/Imu").unwrap();

    for (tag, catalog_hash) in [
        ("missing", None),
        ("zero", Some(0)),
        ("foreign", Some(0xDEAD_BEEF_1234_5678)),
    ] {
        let dir = unique_dir(tag);
        let plane = Arc::new(StrictNetdPlane::new(
            vec![catalog_reply(
                "bot220",
                "/robot/imu",
                "sensor_msgs/Imu",
                catalog_hash,
            )],
            BTreeMap::new(),
        ));
        let manager = TransportManager::init_for_test(
            TransportConfig {
                node_name: format!("r3_fallback_{tag}"),
                clock: Arc::new(VirtualClock::new()),
                network: Some(cerulion_core::transport::network::NetworkConfig::default()),
                ..TransportConfig::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("manager");
        let local_channel = plane.local_channel("bot220", "/robot/imu").unwrap();
        let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
        let _raw_pub = manager
            .create_publisher(&local_channel, slice, 8)
            .expect("raw pub");
        let (sock, mut daemon) =
            spawn_daemon(&dir.0, "viz1", manager, walker.clone(), plane.clone());
        let mut client = Client::connect(&sock);

        let attach = client.request(json!({
            "id": 1,
            "method": "attach",
            "topic": "/robot/imu",
            "robot": "bot220",
        }));
        assert_eq!(attach["ok"], json!(true), "case {tag}: {attach}");
        assert_eq!(
            plane.demands(),
            vec![("bot220".into(), "/robot/imu".into(), r4)],
            "case {tag} must demand recipe 4 exactly once"
        );
        drop(client);
        daemon.shutdown();
    }
}

#[test]
fn finding2_named_type_attach_matrix_recipe3_and_recipe4() {
    let custom_doc = SchemaDoc {
        qualified: "custom_msgs/StampedReading".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "std_msgs/Header header\nfloat64 value\n".to_string(),
        deps: vec!["std_msgs/Header".to_string()],
    };
    let custom_walker = VizWalker::with_store_and_docs(&[], std::slice::from_ref(&custom_doc));
    let imu_r3 = custom_walker.recipe3_hash_for("sensor_msgs/Imu").unwrap();
    let imu_r4 = custom_walker.schema_hash_for("sensor_msgs/Imu").unwrap();
    let custom_r3 = custom_walker
        .recipe3_hash_for("custom_msgs/StampedReading")
        .unwrap();
    let custom_r4 = custom_walker
        .schema_hash_for("custom_msgs/StampedReading")
        .unwrap();
    assert_ne!(imu_r3, imu_r4);
    assert_ne!(custom_r3, custom_r4);

    // 8 cases: {known, unknown_custom, catalog_unavailable, catalog_other_type} x {recipe3, recipe4}
    struct Case {
        tag: &'static str,
        robot: &'static str,
        topic: &'static str,
        pinned_schema: &'static str,
        catalog_schema: &'static str,
        catalog_hash: Option<u64>,
        catalog_unavailable: bool,
        expected_hash: u64,
    }

    let cases = [
        // Known built-in type pinned
        Case {
            tag: "known_r3",
            robot: "bot210",
            topic: "/imu",
            pinned_schema: "sensor_msgs/Imu",
            catalog_schema: "sensor_msgs/Imu",
            catalog_hash: Some(imu_r3),
            catalog_unavailable: false,
            expected_hash: imu_r3,
        },
        Case {
            tag: "known_r4",
            robot: "bot220",
            topic: "/imu",
            pinned_schema: "sensor_msgs/Imu",
            catalog_schema: "sensor_msgs/Imu",
            catalog_hash: Some(imu_r4),
            catalog_unavailable: false,
            expected_hash: imu_r4,
        },
        // Unknown custom type pinned
        Case {
            tag: "custom_r3",
            robot: "bot210",
            topic: "/reading",
            pinned_schema: "custom_msgs/StampedReading",
            catalog_schema: "custom_msgs/StampedReading",
            catalog_hash: Some(custom_r3),
            catalog_unavailable: false,
            expected_hash: custom_r3,
        },
        Case {
            tag: "custom_r4",
            robot: "bot220",
            topic: "/reading",
            pinned_schema: "custom_msgs/StampedReading",
            catalog_schema: "custom_msgs/StampedReading",
            catalog_hash: Some(custom_r4),
            catalog_unavailable: false,
            expected_hash: custom_r4,
        },
        // Catalog unavailable -> falls back to recipe 4 (main behavior)
        Case {
            tag: "cat_unavail_r3",
            robot: "bot210",
            topic: "/imu",
            pinned_schema: "sensor_msgs/Imu",
            catalog_schema: "sensor_msgs/Imu",
            catalog_hash: Some(imu_r3),
            catalog_unavailable: true,
            expected_hash: imu_r4,
        },
        Case {
            tag: "cat_unavail_r4",
            robot: "bot220",
            topic: "/imu",
            pinned_schema: "sensor_msgs/Imu",
            catalog_schema: "sensor_msgs/Imu",
            catalog_hash: Some(imu_r4),
            catalog_unavailable: true,
            expected_hash: imu_r4,
        },
        // Catalog names another type -> ignores catalog hash, falls back to recipe 4
        Case {
            tag: "cat_other_r3",
            robot: "bot210",
            topic: "/imu",
            pinned_schema: "sensor_msgs/Imu",
            catalog_schema: "std_msgs/String",
            catalog_hash: Some(imu_r3),
            catalog_unavailable: false,
            expected_hash: imu_r4,
        },
        Case {
            tag: "cat_other_r4",
            robot: "bot220",
            topic: "/imu",
            pinned_schema: "sensor_msgs/Imu",
            catalog_schema: "std_msgs/String",
            catalog_hash: Some(imu_r4),
            catalog_unavailable: false,
            expected_hash: imu_r4,
        },
    ];

    for case in cases {
        let dir = unique_dir(case.tag);
        let mut schemas = BTreeMap::new();
        schemas.insert(
            "custom_msgs/StampedReading".to_string(),
            vec![SchemaReply {
                version: 1,
                robot: case.robot.to_string(),
                requested: "custom_msgs/StampedReading".to_string(),
                docs: vec![custom_doc.clone()],
                error: None,
            }],
        );
        let mut plane = StrictNetdPlane::new(
            vec![catalog_reply(
                case.robot,
                case.topic,
                case.catalog_schema,
                case.catalog_hash,
            )],
            schemas,
        );
        if case.catalog_unavailable {
            plane = plane.with_catalog_error("netd catalog unavailable");
        }
        let plane = Arc::new(plane);

        let manager = TransportManager::init_for_test(
            TransportConfig {
                node_name: format!("r3_f2_{}", case.tag),
                clock: Arc::new(VirtualClock::new()),
                network: Some(cerulion_core::transport::network::NetworkConfig::default()),
                ..TransportConfig::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("manager");
        let local_channel = plane.local_channel(case.robot, case.topic).unwrap();
        let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
        let _raw_pub = manager
            .create_publisher(&local_channel, slice, 8)
            .expect("raw pub");

        let (sock, mut daemon) =
            spawn_daemon(&dir.0, "viz1", manager, VizWalker::builtin(), plane.clone());
        let mut client = Client::connect(&sock);
        let attach = client.request(json!({
            "id": 1,
            "method": "attach",
            "topic": case.topic,
            "robot": case.robot,
            "schema": case.pinned_schema,
        }));
        assert_eq!(attach["ok"], json!(true), "case {}: {attach}", case.tag);
        assert_eq!(
            plane.demands(),
            vec![(
                case.robot.to_string(),
                case.topic.to_string(),
                case.expected_hash
            )],
            "case {} demanded wrong hash",
            case.tag
        );
        drop(client);
        daemon.shutdown();
    }
}

#[test]
fn finding1_daemon_invalidates_recipe3_after_nested_or_builtin_conflict_and_keeps_comment_reoffer()
{
    let dir = unique_dir("finding1_e2e");
    let info_v1 = SchemaDoc {
        qualified: "my_msgs/Info".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "string label\nfloat64 score\n".to_string(),
        deps: Vec::new(),
    };
    let info_v1_comment = SchemaDoc {
        qualified: "my_msgs/Info".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "# comment\nstring label\n\nfloat64 score\n".to_string(),
        deps: Vec::new(),
    };
    let info_v2 = SchemaDoc {
        qualified: "my_msgs/Info".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "string label\nfloat64 score\nfloat64 extra\n".to_string(),
        deps: Vec::new(),
    };
    let track = SchemaDoc {
        qualified: "my_msgs/Track".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "my_msgs/Info info\nint32 id\n".to_string(),
        deps: vec!["my_msgs/Info".to_string()],
    };
    let w_v1 = VizWalker::with_store_and_docs(&[], &[info_v1.clone(), track.clone()]);
    let imu_r3 = w_v1.recipe3_hash_for("sensor_msgs/Imu").unwrap();

    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/robot/imu",
            "sensor_msgs/Imu",
            Some(imu_r3),
        )],
        BTreeMap::new(),
    ));
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r3_f1_e2e".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("manager");
    let local_channel = plane.local_channel("bot210", "/robot/imu").unwrap();
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut raw_pub = manager
        .create_publisher(&local_channel, slice, 8)
        .expect("raw pub");

    let (sock, mut daemon) = spawn_daemon(
        &dir.0,
        "viz1",
        Arc::clone(&manager),
        VizWalker::builtin(),
        plane.clone(),
    );
    let mut client = Client::connect(&sock);

    // 1. Attach recipe-3 Imu and verify values decode.
    let attach = client.request(json!({
        "id": 1,
        "method": "attach",
        "topic": "/robot/imu",
        "robot": "bot210",
    }));
    assert_eq!(attach["ok"], json!(true), "attach failed: {attach}");
    let _ = client.request(json!({ "id": 2, "method": "sample", "topic": local_channel, "n": 5 }));
    for _ in 0..3 {
        raw_pub.publish_raw(&imu_frame(imu_r3, 9.81)).expect("pub");
        std::thread::sleep(Duration::from_millis(20));
    }
    wait_for_imu_sample(&mut client, &local_channel, 9.81);

    // 2. Seed Info v1 + Track, then re-offer comment-only variant: Track stays decodable.
    let s1 = client.request(json!({
        "id": 3,
        "method": "schemas",
        "docs": [info_v1, track],
    }));
    assert_eq!(s1["ok"], json!(true), "s1: {s1}");
    let s2 = client.request(json!({
        "id": 4,
        "method": "schemas",
        "docs": [info_v1_comment],
    }));
    assert_eq!(s2["ok"], json!(true), "s2: {s2}");

    // 3. Offer conflicting Info v2 (replaces v1) and conflicting std_msgs/Header (refused as built-in shadow).
    let s3 = client.request(json!({
        "id": 5,
        "method": "schemas",
        "docs": [
            info_v2,
            SchemaDoc {
                qualified: "std_msgs/Header".to_string(),
                encoding: SchemaEncoding::Msg,
                text: "builtin_interfaces/Time stamp\nstring frame_id\nuint32 extra_seq\n".to_string(),
                deps: vec!["builtin_interfaces/Time".to_string()],
            },
        ],
    }));
    assert_eq!(s3["ok"], json!(true), "s3: {s3}");

    // 4. Subsequent recipe-3 Imu frames must be REFUSED (decoded rows must not contain the new value 4.44).
    for _ in 0..5 {
        raw_pub.publish_raw(&imu_frame(imu_r3, 4.44)).expect("pub");
        std::thread::sleep(Duration::from_millis(25));
    }
    let sample = client.request(json!({
        "id": 6,
        "method": "sample",
        "topic": local_channel,
        "n": 10,
    }));
    assert_eq!(sample["ok"], json!(true));
    let rows = sample["rows"].as_array().expect("rows");
    for row in rows {
        let s = row.to_string();
        assert!(
            !s.contains("4.44"),
            "recipe-3 Imu frame must be refused after conflicting std_msgs/Header, got: {s}"
        );
    }

    drop(client);
    daemon.shutdown();
}
