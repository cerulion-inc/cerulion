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

use std::collections::{BTreeMap, VecDeque};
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
    catalog_sequence: Mutex<VecDeque<Vec<CatalogReply>>>,
    schemas: Mutex<BTreeMap<String, Vec<SchemaReply>>>,
    catalog_error: Option<String>,
    active: Mutex<BTreeMap<(String, String), (u64, usize)>>,
    demand_log: Mutex<Vec<(String, String, u64)>>,
}

impl StrictNetdPlane {
    fn new(catalogs: Vec<CatalogReply>, schemas: BTreeMap<String, Vec<SchemaReply>>) -> Self {
        Self {
            catalogs,
            catalog_sequence: Mutex::new(VecDeque::new()),
            schemas: Mutex::new(schemas),
            catalog_error: None,
            active: Mutex::new(BTreeMap::new()),
            demand_log: Mutex::new(Vec::new()),
        }
    }

    fn with_catalog_sequence(mut self, seq: Vec<Vec<CatalogReply>>) -> Self {
        self.catalog_sequence = Mutex::new(seq.into());
        self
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
        let next = self.catalog_sequence.lock().unwrap().pop_front();
        let source = next.as_deref().unwrap_or(&self.catalogs);
        Ok(source
            .iter()
            .filter(|c| c.robot == robot)
            .cloned()
            .collect())
    }

    fn query_catalog_all(&self) -> Result<Vec<CatalogReply>, String> {
        Ok(self.catalogs.clone())
    }

    fn query_schema(&self, _robot: &str, requested: &str) -> Result<Vec<SchemaReply>, String> {
        Ok(self
            .schemas
            .lock()
            .unwrap()
            .get(requested)
            .cloned()
            .unwrap_or_default())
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
    imu_frame_seq(hash, accel_z, 1)
}

fn imu_frame_seq(hash: u64, accel_z: f64, seq: u32) -> Vec<u8> {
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
        sequence: seq,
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
                    .rev()
                    .find_map(|r| r["fields"]["linear_acceleration"]["z"].as_f64())
                {
                    if (z - expected_z).abs() < 1e-6 {
                        return;
                    }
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

    // Robot serves a DIFFERENT nested `custom_msgs/Inner` (extra field), same recipe-3 hash!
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

    // 2. Seed Info v1 + Track, attach Track and verify it decodes before and after
    // the comment-only Info re-offer (as well as Imu).
    let track_r3 = w_v1.recipe3_hash_for("my_msgs/Track").unwrap();
    let mut track_pub = manager
        .create_publisher("/local/track_comment_reoffer", slice, 8)
        .expect("track pub");
    let s1 = client.request(json!({
        "id": 3,
        "method": "schemas",
        "docs": [info_v1, track],
    }));
    assert_eq!(s1["ok"], json!(true), "s1: {s1}");
    let att_track = client.request(json!({
        "id": 31,
        "method": "attach",
        "topic": "/local/track_comment_reoffer",
    }));
    assert_eq!(att_track["ok"], json!(true), "attach track: {att_track}");
    let before_track = publish_and_wait(
        &mut track_pub,
        &mut client,
        "/local/track_comment_reoffer",
        &track_frame(track_r3, 11, 2.5, 1),
        1,
    );
    assert_eq!(
        before_track["fields"]["id"],
        json!(11),
        "Track before comment-only re-offer must decode: {before_track}"
    );
    let s2 = client.request(json!({
        "id": 4,
        "method": "schemas",
        "docs": [info_v1_comment],
    }));
    assert_eq!(s2["ok"], json!(true), "s2: {s2}");
    let after_track = publish_and_wait(
        &mut track_pub,
        &mut client,
        "/local/track_comment_reoffer",
        &track_frame(track_r3, 22, 3.5, 2),
        2,
    );
    assert_eq!(
        after_track["fields"]["id"],
        json!(22),
        "Track after comment-only re-offer must still decode: {after_track}"
    );
    // Verify Imu STILL decodes after the comment-only re-offer.
    for seq in 50u32..53 {
        raw_pub
            .publish_raw(&imu_frame_seq(imu_r3, 8.88, seq))
            .expect("pub");
        std::thread::sleep(Duration::from_millis(20));
    }
    wait_for_imu_sample(&mut client, &local_channel, 8.88);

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

    // 4. Subsequent recipe-3 Imu frames must ARRIVE (checked by sequence number)
    // and be REFUSED (null fields, never decoding 4.44).
    for seq in 100u32..105 {
        raw_pub
            .publish_raw(&imu_frame_seq(imu_r3, 4.44, seq))
            .expect("pub");
        std::thread::sleep(Duration::from_millis(25));
    }
    let deadline = Instant::now() + BOUND;
    let post_rows: Vec<serde_json::Value> = loop {
        let sample = client.request(json!({
            "id": 6,
            "method": "sample",
            "topic": local_channel,
            "n": 15,
        }));
        assert_eq!(sample["ok"], json!(true));
        let rows = sample["rows"].as_array().expect("rows");
        let matching: Vec<_> = rows
            .iter()
            .filter(|r| r["seq"].as_u64().is_some_and(|s| s >= 100))
            .cloned()
            .collect();
        if !matching.is_empty() {
            break matching;
        }
        assert!(
            Instant::now() < deadline,
            "post-conflict frames (seq >= 100) never arrived in sample ring"
        );
        std::thread::sleep(Duration::from_millis(20));
    };
    for row in &post_rows {
        assert!(
            row["fields"].is_null(),
            "post-conflict recipe-3 Imu row must have null fields, got: {row}"
        );
        assert!(
            !row.to_string().contains("4.44"),
            "recipe-3 Imu frame must be refused after conflicting std_msgs/Header, got: {row}"
        );
    }

    drop(client);
    daemon.shutdown();
}

#[test]
fn item1_conflict_sets_undecodable_on_status_and_list_while_recipe4_stays_healthy() {
    let dir = unique_dir("item1_undecodable");
    let builtin = VizWalker::builtin();
    let imu_r3 = builtin.recipe3_hash_for("sensor_msgs/Imu").unwrap();
    let imu_r4 = builtin.schema_hash_for("sensor_msgs/Imu").unwrap();

    let plane = Arc::new(StrictNetdPlane::new(
        vec![
            catalog_reply("bot210", "/r3/imu", "sensor_msgs/Imu", Some(imu_r3)),
            catalog_reply("bot220", "/r4/imu", "sensor_msgs/Imu", Some(imu_r4)),
        ],
        BTreeMap::new(),
    ));
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r3_item1_repro".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("manager");
    let r3_chan = plane.local_channel("bot210", "/r3/imu").unwrap();
    let r4_chan = plane.local_channel("bot220", "/r4/imu").unwrap();
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut r3_pub = manager
        .create_publisher(&r3_chan, slice, 8)
        .expect("r3 pub");
    let mut r4_pub = manager
        .create_publisher(&r4_chan, slice, 8)
        .expect("r4 pub");

    let (sock, mut daemon) = spawn_daemon(
        &dir.0,
        "viz1",
        Arc::clone(&manager),
        VizWalker::builtin(),
        plane.clone(),
    );
    let mut client = Client::connect(&sock);

    assert_eq!(
        client.request(json!({"id": 1, "method": "attach", "topic": "/r3/imu", "robot": "bot210"}))
            ["ok"],
        json!(true)
    );
    assert_eq!(
        client.request(json!({"id": 2, "method": "attach", "topic": "/r4/imu", "robot": "bot220"}))
            ["ok"],
        json!(true)
    );

    let _ = client.request(json!({"id": 3, "method": "sample", "topic": r3_chan, "n": 10}));
    let _ = client.request(json!({"id": 4, "method": "sample", "topic": r4_chan, "n": 10}));
    for seq in 1..=3 {
        r3_pub
            .publish_raw(&imu_frame_seq(imu_r3, 9.81, seq))
            .expect("pub r3");
        r4_pub
            .publish_raw(&imu_frame_seq(imu_r4, 9.81, seq))
            .expect("pub r4");
        std::thread::sleep(Duration::from_millis(25));
    }
    wait_for_imu_sample(&mut client, &r3_chan, 9.81);
    wait_for_imu_sample(&mut client, &r4_chan, 9.81);

    // Cause a built-in Header conflict.
    let conflict = client.request(json!({
        "id": 5,
        "method": "schemas",
        "docs": [SchemaDoc {
            qualified: "std_msgs/Header".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "builtin_interfaces/Time stamp\nstring frame_id\nuint32 extra_seq\n".to_string(),
            deps: vec!["builtin_interfaces/Time".to_string()],
        }],
    }));
    assert_eq!(conflict["ok"], json!(true));

    // Publish NEW frames (seq 100..=104) on both topics.
    for seq in 100..=104 {
        r3_pub
            .publish_raw(&imu_frame_seq(imu_r3, 4.44, seq))
            .expect("pub r3 post");
        r4_pub
            .publish_raw(&imu_frame_seq(imu_r4, 7.77, seq))
            .expect("pub r4 post");
        std::thread::sleep(Duration::from_millis(25));
    }

    // Verify new frames ARRIVED on r3 with null fields.
    let r3_sample = client.request(json!({"id": 6, "method": "sample", "topic": r3_chan, "n": 20}));
    let r3_rows = r3_sample["rows"].as_array().expect("r3 rows");
    let post_rows: Vec<_> = r3_rows
        .iter()
        .filter(|r| r["seq"].as_u64().unwrap_or(0) >= 100)
        .collect();
    assert!(
        !post_rows.is_empty(),
        "post-conflict frames must have arrived on r3: {r3_rows:?}"
    );
    for row in &post_rows {
        assert!(
            row["fields"].is_null(),
            "post-conflict r3 row must have null fields: {row}"
        );
    }

    // Verify unaffected r4 topic still decodes 7.77.
    wait_for_imu_sample(&mut client, &r4_chan, 7.77);

    // Check status AND list for BOTH topics.
    let expected_detail = "'sensor_msgs/Imu' stopped showing because this viewer has received two different definitions of it, or of a type inside it, and Cerulion 2.1.0 messages don't say which one they use. Use the same message definitions everywhere, then restart the viewer.";
    for (id, method, key) in [(7, "list", "attached"), (8, "status", "topics")] {
        let resp = client.request(json!({"id": id, "method": method}));
        assert_eq!(resp["ok"], json!(true));
        let arr = resp[key].as_array().expect(key);
        let r3_row = arr
            .iter()
            .find(|e| e["topic"].as_str() == Some(r3_chan.as_str()))
            .expect("r3 row");
        assert!(
            r3_row["schema"].is_null(),
            "{method}: undecodable r3 topic must not carry a resolved schema: {r3_row}"
        );
        assert_eq!(
            r3_row["undecodable"]["reason"],
            json!("schema_version_skew"),
            "{method}: expected schema_version_skew on r3 row: {r3_row}"
        );
        assert_eq!(
            r3_row["undecodable"]["detail"],
            json!(expected_detail),
            "{method}: expected exact conflict detail on r3 row: {r3_row}"
        );

        let r4_row = arr
            .iter()
            .find(|e| e["topic"].as_str() == Some(r4_chan.as_str()))
            .expect("r4 row");
        assert_eq!(
            r4_row["schema"],
            json!("sensor_msgs/Imu"),
            "{method}: r4 topic must remain resolved: {r4_row}"
        );
        assert!(
            r4_row.get("undecodable").is_none() || r4_row["undecodable"].is_null(),
            "{method}: r4 topic must not be undecodable: {r4_row}"
        );
    }

    drop(client);
    daemon.shutdown();
}

#[test]
fn item2_reattach_and_first_attach_after_conflict_are_refused_with_zero_demands() {
    let expected_err = |name: &str, robot: &str| {
        format!(
            "'{name}' from robot '{robot}' can't be shown because this viewer has received two different definitions of it, or of a type inside it, and Cerulion 2.1.0 messages don't say which one they use. Use the same message definitions everywhere, then restart the viewer."
        )
    };

    // Subcase A: detach and re-attach after a conflict on a nested type.
    {
        let dir = unique_dir("item2_reattach");
        let info_v1 = SchemaDoc {
            qualified: "my_msgs/Info".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "string label\nfloat64 score\n".to_string(),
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
        let track_r3 = w_v1.recipe3_hash_for("my_msgs/Track").unwrap();

        let mut schemas = BTreeMap::new();
        schemas.insert(
            "my_msgs/Track".to_string(),
            vec![SchemaReply {
                version: 1,
                robot: "bot210".to_string(),
                requested: "my_msgs/Track".to_string(),
                docs: vec![info_v1.clone(), track.clone()],
                error: None,
            }],
        );
        let plane = Arc::new(StrictNetdPlane::new(
            vec![catalog_reply(
                "bot210",
                "/a/track",
                "my_msgs/Track",
                Some(track_r3),
            )],
            schemas,
        ));
        let manager = TransportManager::init_for_test(
            TransportConfig {
                node_name: "r3_item2_reattach".into(),
                clock: Arc::new(VirtualClock::new()),
                network: Some(cerulion_core::transport::network::NetworkConfig::default()),
                ..TransportConfig::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("manager");
        let local_chan = plane.local_channel("bot210", "/a/track").unwrap();
        let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
        let _pub = manager
            .create_publisher(&local_chan, slice, 8)
            .expect("pub");

        let (sock, mut daemon) =
            spawn_daemon(&dir.0, "viz1", manager, VizWalker::builtin(), plane.clone());
        let mut client = Client::connect(&sock);

        // First attach succeeds and demands track_r3.
        let a1 = client
            .request(json!({"id": 1, "method": "attach", "topic": "/a/track", "robot": "bot210"}));
        assert_eq!(a1["ok"], json!(true), "initial attach: {a1}");
        assert_eq!(plane.demands().len(), 1);

        // Conflict on nested my_msgs/Info, then detach.
        let s = client.request(json!({"id": 2, "method": "schemas", "docs": [info_v2]}));
        assert_eq!(s["ok"], json!(true));
        let d = client.request(json!({"id": 3, "method": "detach", "topic": local_chan}));
        assert_eq!(d["ok"], json!(true));

        // Re-attach MUST be refused with exact Text 1 and ZERO additional demands.
        let a2 = client
            .request(json!({"id": 4, "method": "attach", "topic": "/a/track", "robot": "bot210"}));
        assert_eq!(
            a2["ok"],
            json!(false),
            "re-attach after conflict must fail: {a2}"
        );
        assert_eq!(
            a2["error"].as_str().unwrap_or(""),
            expected_err("my_msgs/Track", "bot210")
        );
        assert_eq!(
            plane.demands().len(),
            1,
            "refused re-attach must make zero new demands"
        );

        drop(client);
        daemon.shutdown();
    }

    // Subcase B: FIRST attach of an unknown custom type whose served closure carries an altered std_msgs/Header.
    {
        let dir = unique_dir("item2_first_attach");
        let alt_header = SchemaDoc {
            qualified: "std_msgs/Header".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "builtin_interfaces/Time stamp\nstring frame_id\nuint32 extra_seq\n".to_string(),
            deps: vec!["builtin_interfaces/Time".to_string()],
        };
        let custom_doc = SchemaDoc {
            qualified: "custom_msgs/AltStamped".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "std_msgs/Header header\nfloat64 value\n".to_string(),
            deps: vec!["std_msgs/Header".to_string()],
        };
        let w_clean = VizWalker::with_store_and_docs(&[], std::slice::from_ref(&custom_doc));
        let custom_r3 = w_clean.recipe3_hash_for("custom_msgs/AltStamped").unwrap();

        let mut schemas = BTreeMap::new();
        schemas.insert(
            "custom_msgs/AltStamped".to_string(),
            vec![SchemaReply {
                version: 1,
                robot: "bot210".to_string(),
                requested: "custom_msgs/AltStamped".to_string(),
                docs: vec![alt_header, custom_doc],
                error: None,
            }],
        );
        let plane = Arc::new(StrictNetdPlane::new(
            vec![catalog_reply(
                "bot210",
                "/alt/reading",
                "custom_msgs/AltStamped",
                Some(custom_r3),
            )],
            schemas,
        ));
        let manager = TransportManager::init_for_test(
            TransportConfig {
                node_name: "r3_item2_first".into(),
                clock: Arc::new(VirtualClock::new()),
                network: Some(cerulion_core::transport::network::NetworkConfig::default()),
                ..TransportConfig::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("manager");
        let (sock, mut daemon) =
            spawn_daemon(&dir.0, "viz1", manager, VizWalker::builtin(), plane.clone());
        let mut client = Client::connect(&sock);

        let a1 = client.request(json!({
            "id": 1,
            "method": "attach",
            "topic": "/alt/reading",
            "robot": "bot210",
        }));
        assert_eq!(
            a1["ok"],
            json!(false),
            "first attach with conflicting Header must fail: {a1}"
        );
        assert_eq!(
            a1["error"].as_str().unwrap_or(""),
            expected_err("custom_msgs/AltStamped", "bot210")
        );
        assert!(
            plane.demands().is_empty(),
            "refused first attach must make zero demands: {:?}",
            plane.demands()
        );

        drop(client);
        daemon.shutdown();
    }
}

#[test]
fn item1_recipe4_replaced_definition_marks_old_stream_undecodable_and_recovers() {
    let dir = unique_dir("item1_r4_replaced");
    let v1 = SchemaDoc {
        qualified: "custom_msgs/Metric".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "float64 value\n".to_string(),
        deps: Vec::new(),
    };
    let v2 = SchemaDoc {
        qualified: "custom_msgs/Metric".to_string(),
        encoding: SchemaEncoding::Msg,
        text: "float64 value\nfloat64 extra\n".to_string(),
        deps: Vec::new(),
    };
    let w_v1 = VizWalker::with_store_and_docs(&[], std::slice::from_ref(&v1));
    let h_v1 = w_v1.schema_hash_for("custom_msgs/Metric").unwrap();

    let make_v1_frame = |val: f64, seq: u32| -> Vec<u8> {
        let payload = val.to_le_bytes();
        let mut frame = vec![0u8; WireHeader::SIZE + payload.len()];
        WireHeader {
            schema_hash: h_v1,
            total_size: frame.len() as u32,
            offset_table_offset: frame.len() as u32,
            offset_table_count: 0,
            sequence: seq,
            timestamp_ns: 10_000,
            step_tag: StepTag::UNTAGGED,
        }
        .write_to_buf(&mut frame);
        frame[WireHeader::SIZE..].copy_from_slice(&payload);
        frame
    };

    let plane = Arc::new(StrictNetdPlane::new(Vec::new(), BTreeMap::new()));
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "r4_replaced".into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("manager");
    let topic = "/local/metric";
    let slice = MaxSliceLen::try_new(1024).unwrap();
    let mut pub_m = manager.create_publisher(topic, slice, 8).expect("pub");

    let (sock, mut daemon) = spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), w_v1, plane);
    let mut client = Client::connect(&sock);

    let att = client.request(json!({ "id": 1, "method": "attach", "topic": topic }));
    assert_eq!(att["ok"], json!(true), "attach: {att}");
    for seq in 1u32..4 {
        pub_m.publish_raw(&make_v1_frame(1.25, seq)).expect("pub");
        std::thread::sleep(Duration::from_millis(20));
    }
    let deadline = Instant::now() + BOUND;
    loop {
        let s = client.request(json!({ "id": 2, "method": "list" }));
        if s["attached"][0]["schema"] == json!("custom_msgs/Metric") {
            break;
        }
        assert!(Instant::now() < deadline, "v1 never resolved: {s}");
        std::thread::sleep(Duration::from_millis(20));
    }

    // Replace custom_msgs/Metric with v2 (different recipe-4 hash).
    let rep = client.request(json!({ "id": 3, "method": "schemas", "docs": [v2] }));
    assert_eq!(rep["ok"], json!(true), "replace: {rep}");

    // Publish more v1 frames: they must now be marked undecodable, clear schema,
    // and sample with null fields (never decoding under the old v1 layout).
    let _ = client.request(json!({ "id": 39, "method": "sample", "topic": topic, "n": 10 }));
    for seq in 50u32..54 {
        pub_m.publish_raw(&make_v1_frame(2.5, seq)).expect("pub");
        std::thread::sleep(Duration::from_millis(20));
    }
    let deadline = Instant::now() + BOUND;
    loop {
        let s = client.request(json!({ "id": 4, "method": "list" }));
        let entry = &s["attached"][0];
        if entry["undecodable"].is_object() {
            assert!(
                entry["schema"].is_null(),
                "undecodable r4 topic must clear resolved schema: {entry}"
            );
            break;
        }
        assert!(
            Instant::now() < deadline,
            "r4 topic never marked undecodable: {s}"
        );
        std::thread::sleep(Duration::from_millis(20));
    }
    let post_replace_row =
        publish_and_wait(&mut pub_m, &mut client, topic, &make_v1_frame(2.5, 55), 55);
    assert!(
        post_replace_row["fields"].is_null(),
        "post-replace v1 frame must not decode with old v1 fields: {post_replace_row}"
    );

    // Re-seed v1: a later walker that resolves it again must clear `undecodable`.
    let restore = client.request(json!({ "id": 5, "method": "schemas", "docs": [v1] }));
    assert_eq!(restore["ok"], json!(true), "restore: {restore}");
    for seq in 100u32..104 {
        pub_m.publish_raw(&make_v1_frame(3.75, seq)).expect("pub");
        std::thread::sleep(Duration::from_millis(20));
    }
    let deadline = Instant::now() + BOUND;
    loop {
        let s = client.request(json!({ "id": 6, "method": "list" }));
        let entry = &s["attached"][0];
        if entry["schema"] == json!("custom_msgs/Metric") && entry["undecodable"].is_null() {
            break;
        }
        assert!(Instant::now() < deadline, "r4 topic never recovered: {s}");
        std::thread::sleep(Duration::from_millis(20));
    }

    drop(client);
    daemon.shutdown();
}

impl StrictNetdPlane {
    fn set_schema(&self, requested: &str, reply: SchemaReply) {
        self.schemas
            .lock()
            .unwrap()
            .insert(requested.to_string(), vec![reply]);
    }
}

fn track_docs(inner_extra: bool) -> Vec<SchemaDoc> {
    let inner = if inner_extra {
        "string tag\nfloat64 x\nfloat64 extra\n"
    } else {
        "string tag\nfloat64 x\n"
    };
    vec![
        SchemaDoc {
            qualified: "my_msgs/Info".to_string(),
            encoding: SchemaEncoding::Msg,
            text: inner.to_string(),
            deps: Vec::new(),
        },
        SchemaDoc {
            qualified: "my_msgs/Track".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "my_msgs/Info info\nint32 id\n".to_string(),
            deps: vec!["my_msgs/Info".to_string()],
        },
    ]
}

fn track_reply(inner_extra: bool) -> SchemaReply {
    SchemaReply {
        version: 1,
        robot: "bot210".to_string(),
        requested: "my_msgs/Track".to_string(),
        docs: track_docs(inner_extra),
        error: None,
    }
}

fn track_frame(hash: u64, id: i32, x: f64, seq: u32) -> Vec<u8> {
    // my_msgs/Track { my_msgs/Info info; int32 id }, my_msgs/Info { string tag; float64 x }.
    // Track: id at 0, info offset entry at 4, info bytes at 12.
    // Info: x at 0, tag offset entry at 8, empty tag at 16 (16 bytes).
    let mut payload = vec![0u8; 28];
    payload[0..4].copy_from_slice(&id.to_le_bytes());
    payload[4..8].copy_from_slice(&12u32.to_le_bytes());
    payload[8..12].copy_from_slice(&16u32.to_le_bytes());
    payload[12..20].copy_from_slice(&x.to_le_bytes());
    payload[20..24].copy_from_slice(&16u32.to_le_bytes());
    payload[24..28].copy_from_slice(&0u32.to_le_bytes());
    let mut frame = vec![0u8; WireHeader::SIZE];
    WireHeader {
        schema_hash: hash,
        total_size: (WireHeader::SIZE + payload.len()) as u32,
        offset_table_offset: (WireHeader::SIZE + 4) as u32,
        offset_table_count: 1,
        sequence: seq,
        timestamp_ns: 10_000,
        step_tag: StepTag::UNTAGGED,
    }
    .write_to_buf(&mut frame);
    frame.extend_from_slice(&payload);
    frame
}

fn network_manager(node: &str) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: node.into(),
            clock: Arc::new(VirtualClock::new()),
            network: Some(cerulion_core::transport::network::NetworkConfig::default()),
            ..TransportConfig::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("manager")
}

/// Poll sample until a row with seq arrives (bounded), returning that row.
fn wait_for_seq_row(client: &mut Client, topic: &str, seq: u32) -> Value {
    let deadline = Instant::now() + BOUND;
    loop {
        let resp = client.request(json!({ "id": 90, "method": "sample", "topic": topic, "n": 30 }));
        if let Some(row) = resp["rows"].as_array().and_then(|rows| {
            rows.iter()
                .find(|r| r["seq"].as_u64() == Some(u64::from(seq)))
        }) {
            return row.clone();
        }
        assert!(
            Instant::now() < deadline,
            "seq {seq} never arrived on {topic}; last resp={resp}"
        );
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// Re-attaching a seeded custom recipe-3 topic after the
/// robot changed a nested definition is refused, and the tap that is still
/// attached must stop decoding that topic with the old definition.
#[test]
fn p1_reattach_after_robot_changes_nested_definition_stops_existing_tap_decoding() {
    let dir = unique_dir("p1_reattach_nested");
    let w = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = w.recipe3_hash_for("my_msgs/Track").unwrap();

    let mut schemas = BTreeMap::new();
    schemas.insert("my_msgs/Track".to_string(), vec![track_reply(false)]);
    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/a/track",
            "my_msgs/Track",
            Some(track_r3),
        )],
        schemas,
    ));
    let manager = network_manager("r3_p1_reattach");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut raw_pub = manager.create_publisher("/a/track", slice, 8).expect("pub");

    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", manager, VizWalker::builtin(), plane.clone());
    let mut client = Client::connect(&sock);

    let a1 = client
        .request(json!({"id": 1, "method": "attach", "topic": "/a/track", "robot": "bot210"}));
    assert_eq!(a1["ok"], json!(true), "initial attach: {a1}");
    let _ = client.request(json!({"id": 2, "method": "sample", "topic": "/a/track", "n": 5}));
    let row = publish_and_wait(
        &mut raw_pub,
        &mut client,
        "/a/track",
        &track_frame(track_r3, 7, 1.5, 1),
        1,
    );
    assert_eq!(row["fields"]["id"], json!(7), "baseline decode: {row}");
    assert_eq!(
        row["fields"]["info"]["x"],
        json!(1.5),
        "baseline decode: {row}"
    );

    // The robot redeploys with a changed nested my_msgs/Info.
    plane.set_schema("my_msgs/Track", track_reply(true));
    let a2 = client
        .request(json!({"id": 3, "method": "attach", "topic": "/a/track", "robot": "bot210"}));
    assert_eq!(
        a2["ok"],
        json!(false),
        "re-attach after nested change must be refused: {a2}"
    );

    // The still-attached tap must not keep decoding recipe-3 Track frames.
    publish_until_undecoded(
        &mut raw_pub,
        &mut client,
        "/a/track",
        &track_frame(track_r3, 8, 2.5, 100),
        100,
        "existing tap kept decoding recipe-3 Track after the nested-definition conflict",
    );
    let status = client.request(json!({"id": 4, "method": "status"}));
    let srow = status["topics"]
        .as_array()
        .and_then(|t| t.iter().find(|e| e["topic"] == json!("/a/track")))
        .cloned()
        .unwrap_or(Value::Null);
    assert_eq!(
        srow["undecodable"]["reason"],
        json!("schema_version_skew"),
        "status must report the conflicted topic as undecodable: {status}"
    );

    drop(client);
    daemon.shutdown();
}

/// A recipe-3 custom topic whose netd mirror is already
/// live locally, attached WITHOUT a robot, must still be checked against the
/// robot's definitions.
#[test]
fn p1_local_attach_of_existing_mirror_checks_robot_recipe3_definitions() {
    let dir = unique_dir("p1_mirror_local");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();

    let mut schemas = BTreeMap::new();
    schemas.insert("my_msgs/Track".to_string(), vec![track_reply(true)]);
    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/m/track",
            "my_msgs/Track",
            Some(track_r3),
        )],
        schemas,
    ));
    let manager = network_manager("r3_p1_mirror");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    // Another local program already holds the netd mirror, registered with provenance.
    let _mirror = manager
        .create_publisher("/m/track", slice, 8)
        .expect("mirror");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));

    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    let mut client = Client::connect(&sock);

    let a = client.request(json!({"id": 1, "method": "attach", "topic": "/m/track"}));
    assert_eq!(
        a["ok"],
        json!(false),
        "local attach of a mirror whose robot defines a nested type differently must be refused: {a}"
    );
    assert!(
        plane.demands().is_empty(),
        "a local attach of an existing mirror must not demand: {:?}",
        plane.demands()
    );

    drop(client);
    daemon.shutdown();
}

fn publish_seq(
    publisher: &mut cerulion_core::transport::publisher::CerulionPublisher,
    frame: &[u8],
) {
    publisher.publish_raw(frame).expect("publish raw");
}

/// Publish `frame` once, then wait until `seq` shows up in `topic`'s sample rows.
fn publish_and_wait(
    publisher: &mut cerulion_core::transport::publisher::CerulionPublisher,
    client: &mut Client,
    topic: &str,
    frame: &[u8],
    seq: u32,
) -> Value {
    // Open the topic's sample ring before publishing so the poll thread cannot
    // drain and discard the frame before the first `sample` request arrives.
    let _ = client.request(json!({"id": 70, "method": "sample", "topic": topic, "n": 1}));
    publish_seq(publisher, frame);
    wait_for_seq_row(client, topic, seq)
}

/// Keep publishing `frame` (one frame, then a check, bounded by BOUND) until the
/// row for `seq` has no decoded fields.
fn publish_until_undecoded(
    publisher: &mut cerulion_core::transport::publisher::CerulionPublisher,
    client: &mut Client,
    topic: &str,
    frame: &[u8],
    seq: u32,
    why: &str,
) {
    let deadline = Instant::now() + BOUND;
    loop {
        let row = publish_and_wait(publisher, client, topic, frame, seq);
        if row["fields"].is_null() {
            return;
        }
        assert!(Instant::now() < deadline, "{why}: {row}");
    }
}

fn mirror_plane(catalog_hash: Option<u64>, robot_inner_extra: bool) -> Arc<StrictNetdPlane> {
    let mut schemas = BTreeMap::new();
    schemas.insert(
        "my_msgs/Track".to_string(),
        vec![track_reply(robot_inner_extra)],
    );
    Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/m/track",
            "my_msgs/Track",
            catalog_hash,
        )],
        schemas,
    ))
}

/// Attach `/m/track` without a robot, publish a recipe-3 Track frame (seq 1) and a
/// recipe-4 Track frame (seq 2), and return (attach reply, recipe-3 row or Null,
/// recipe-4 row).
fn local_mirror_attach_and_sample(
    client: &mut Client,
    publisher: &mut cerulion_core::transport::publisher::CerulionPublisher,
    track_r3: u64,
    track_r4: u64,
) -> (Value, Value, Value) {
    let a = client.request(json!({"id": 1, "method": "attach", "topic": "/m/track"}));
    if a["ok"] != json!(true) {
        return (a, Value::Null, Value::Null);
    }
    let _ = client.request(json!({"id": 2, "method": "sample", "topic": "/m/track", "n": 5}));
    publish_seq(publisher, &track_frame(track_r3, 7, 1.5, 1));
    let r4_row = publish_and_wait(
        publisher,
        client,
        "/m/track",
        &track_frame(track_r4, 9, 2.5, 2),
        2,
    );
    let resp =
        client.request(json!({ "id": 90, "method": "sample", "topic": "/m/track", "n": 30 }));
    let r3_row = resp["rows"]
        .as_array()
        .and_then(|rows| rows.iter().find(|r| r["seq"].as_u64() == Some(1)))
        .cloned()
        .unwrap_or(Value::Null);
    (a, r3_row, r4_row)
}

/// (a) The mirror registry cannot be read: a no-robot attach still works and
/// recipe-4 frames decode, but recipe-3 frames are not decoded, because the
/// topic might be a mirror whose robot was never checked.
#[test]
fn local_attach_withholds_recipe3_frames_when_mirror_provenance_gather_fails() {
    let dir = unique_dir("r3_gather_fail");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    let plane = mirror_plane(Some(track_r3), true);
    let manager = network_manager("r3_gather_fail");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    daemon.fail_next_provenance_gathers_for_test(1_000_000);
    let mut client = Client::connect(&sock);

    let (a, r3_row, r4_row) =
        local_mirror_attach_and_sample(&mut client, &mut publisher, track_r3, track_r4);
    assert_eq!(a["ok"], json!(true), "attach: {a}");
    assert_eq!(
        r4_row["fields"]["id"],
        json!(9),
        "recipe-4 frames from a local topic must keep decoding: {r4_row}"
    );
    assert!(
        r3_row["fields"].is_null(),
        "recipe-3 frame decoded although mirror provenance could not be read: {r3_row}"
    );
    drop(client);
    daemon.shutdown();
}

/// (b) The mirror's origin robot catalog cannot be read: recipe-3 frames are not
/// decoded, recipe-4 frames are.
#[test]
fn local_mirror_attach_withholds_recipe3_frames_when_robot_catalog_fails() {
    let dir = unique_dir("r3_catalog_fail");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    let mut plane = StrictNetdPlane::new(Vec::new(), BTreeMap::new());
    plane = plane.with_catalog_error("netd catalog unavailable");
    let plane = Arc::new(plane);
    let manager = network_manager("r3_catalog_fail");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    let mut client = Client::connect(&sock);

    let (a, r3_row, r4_row) =
        local_mirror_attach_and_sample(&mut client, &mut publisher, track_r3, track_r4);
    assert_eq!(a["ok"], json!(true), "attach: {a}");
    assert_eq!(
        r4_row["fields"]["id"],
        json!(9),
        "recipe-4 frames from a local topic must keep decoding: {r4_row}"
    );
    assert!(
        r3_row["fields"].is_null(),
        "recipe-3 frame decoded although the robot's catalog could not be read: {r3_row}"
    );
    drop(client);
    daemon.shutdown();
}

/// (c) The catalog hash is missing, zero or matches neither recipe, so the
/// remote resolution falls back to recipe 4 without comparing definitions. A
/// no-robot attach of the mirror must still compare them and refuse a mismatch.
#[test]
fn local_mirror_attach_checks_definitions_when_catalog_hash_falls_back_to_recipe4() {
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    for (tag, catalog_hash) in [
        ("missing", None),
        ("zero", Some(0)),
        ("foreign", Some(0xDEAD_BEEF_1234_5678)),
    ] {
        let dir = unique_dir(tag);
        let plane = mirror_plane(catalog_hash, true);
        let manager = network_manager(&format!("r3_mirror_{tag}"));
        let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
        let mut publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
        assert!(manager
            .register_mirror_provenance("/m/track", "bot210")
            .expect("register mirror provenance"));
        let (sock, mut daemon) = spawn_daemon(
            &dir.0,
            "viz1",
            Arc::clone(&manager),
            viewer.clone(),
            plane.clone(),
        );
        let mut client = Client::connect(&sock);
        let (a, r3_row, _) =
            local_mirror_attach_and_sample(&mut client, &mut publisher, track_r3, track_r4);
        assert!(
            a["ok"] != json!(true) || r3_row["fields"].is_null(),
            "case {tag}: mirror whose robot defines a nested type differently was attached and decoded: {a} {r3_row}"
        );
        assert!(
            plane.demands().is_empty(),
            "case {tag}: a local attach of an existing mirror must not demand: {:?}",
            plane.demands()
        );
        drop(client);
        daemon.shutdown();
    }
}

/// A provenance entry left by an earlier mirror must not refuse a genuine local
/// topic that reuses the name once the mirror is gone.
#[test]
fn stale_mirror_provenance_does_not_refuse_a_local_topic_reusing_the_name() {
    let dir = unique_dir("r3_stale_prov");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let plane = mirror_plane(Some(track_r3), true);
    let manager = network_manager("r3_stale_prov");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    // An earlier mirror of /m/track, attached without a robot, fills the cache.
    let mirror = manager
        .create_publisher("/m/track", slice, 8)
        .expect("mirror");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    let mut client = Client::connect(&sock);
    let first = client.request(json!({"id": 1, "method": "list"}));
    assert_eq!(first["ok"], json!(true), "list: {first}");

    // The mirror goes away and a genuine local publisher takes the name.
    assert!(manager
        .unregister_mirror_provenance("/m/track")
        .expect("unregister mirror provenance"));
    drop(mirror);
    let mut publisher = manager
        .create_publisher("/m/track", slice, 8)
        .expect("local pub");

    let a = client.request(json!({"id": 2, "method": "attach", "topic": "/m/track"}));
    assert_eq!(
        a["ok"],
        json!(true),
        "a genuine local topic reusing a former mirror's name must attach: {a}"
    );
    let _ = client.request(json!({"id": 3, "method": "sample", "topic": "/m/track", "n": 5}));
    let row = publish_and_wait(
        &mut publisher,
        &mut client,
        "/m/track",
        &track_frame(track_r3, 7, 1.5, 1),
        1,
    );
    assert_eq!(
        row["fields"]["id"],
        json!(7),
        "a genuine local recipe-3 topic must decode: {row}"
    );
    drop(client);
    daemon.shutdown();
}

/// Known gap: a tap attached without a robot that withholds recipe-3 frames
/// stays withheld when a remote attach names the robot, because that attach is
/// refused while the topic is attached from another source. Detaching and
/// attaching again without a robot, once provenance can be read, checks it.
#[test]
fn remote_attach_on_a_withholding_local_tap_is_refused_and_the_withhold_stays() {
    let dir = unique_dir("r3_lift");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    let plane = mirror_plane(Some(track_r3), false);
    let manager = network_manager("r3_lift");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    daemon.fail_next_provenance_gathers_for_test(1);
    let mut client = Client::connect(&sock);

    let (a, r3_row, r4_row) =
        local_mirror_attach_and_sample(&mut client, &mut publisher, track_r3, track_r4);
    assert_eq!(a["ok"], json!(true), "local attach: {a}");
    assert_eq!(r4_row["fields"]["id"], json!(9), "recipe-4 row: {r4_row}");
    assert!(
        r3_row["fields"].is_null(),
        "recipe-3 frame decoded although provenance could not be read: {r3_row}"
    );

    let remote = client
        .request(json!({"id": 10, "method": "attach", "topic": "/m/track", "robot": "bot210"}));
    assert_eq!(remote["ok"], json!(false), "remote attach: {remote}");
    assert!(
        remote["error"]
            .as_str()
            .is_some_and(|e| e.contains("already attached from another source")),
        "remote attach: {remote}"
    );

    let d = client.request(json!({"id": 11, "method": "detach", "topic": "/m/track"}));
    assert_eq!(d["ok"], json!(true), "detach: {d}");
    let again = client.request(json!({"id": 12, "method": "attach", "topic": "/m/track"}));
    assert_eq!(again["ok"], json!(true), "local re-attach: {again}");
    let row = publish_and_wait(
        &mut publisher,
        &mut client,
        "/m/track",
        &track_frame(track_r3, 11, 3.5, 3),
        3,
    );
    assert_eq!(
        row["fields"]["id"],
        json!(11),
        "recipe-3 frame withheld after detach and a checked local re-attach: {row}"
    );
    drop(client);
    daemon.shutdown();
}

/// The `status` row for `topic`, or `Value::Null` when there is none.
fn status_row(client: &mut Client, topic: &str) -> Value {
    let status = client.request(json!({"id": 80, "method": "status"}));
    status["topics"]
        .as_array()
        .and_then(|t| t.iter().find(|e| e["topic"] == json!(topic)))
        .cloned()
        .unwrap_or(Value::Null)
}

/// Poll `status` (bounded by BOUND) until `topic` reports at least `frames`
/// drained frames, returning that row.
fn wait_for_status_frames(client: &mut Client, topic: &str, frames: u64, why: &str) -> Value {
    let deadline = Instant::now() + BOUND;
    loop {
        let row = status_row(client, topic);
        if row["frames"].as_u64().is_some_and(|n| n >= frames) {
            return row;
        }
        assert!(
            Instant::now() < deadline,
            "{why}: status never counted {frames} frames on {topic}; row={row}"
        );
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// Arm (or re-arm) `topic`'s sample ring and assert it holds no row for any
/// of `seqs`, returning the reply.
fn sample_without_rows_for(client: &mut Client, topic: &str, seqs: &[u32], why: &str) -> Value {
    let resp = client.request(json!({"id": 92, "method": "sample", "topic": topic, "n": 30}));
    assert_eq!(resp["ok"], json!(true), "sample: {resp}");
    let rows = resp["rows"].as_array().cloned().unwrap_or_default();
    for &seq in seqs {
        assert!(
            !rows
                .iter()
                .any(|r| r["seq"].as_u64() == Some(u64::from(seq))),
            "{why}: seq {seq} was sampled: {resp}"
        );
    }
    resp
}

/// A tap that withholds recipe-3 frames still counts them as ARRIVALS: `status`
/// reports their frame count, rate and sequence loss, and the topic is never
/// `no_data` while it keeps publishing. The withheld frames are still never
/// sampled or decoded, and recipe-4 frames on the same topic still decode,
/// including one published right behind a withheld frame.
#[test]
fn withheld_recipe3_frames_still_count_as_arrivals_and_keep_the_topic_live() {
    let dir = unique_dir("r3_withheld_live");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    let plane = mirror_plane(Some(track_r3), true);
    let manager = network_manager("r3_withheld_live");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    daemon.fail_next_provenance_gathers_for_test(1_000_000);
    let mut client = Client::connect(&sock);

    let a = client.request(json!({"id": 1, "method": "attach", "topic": "/m/track"}));
    assert_eq!(a["ok"], json!(true), "attach: {a}");

    // Recipe-3 frames one at a time (each waits until status counts it): seq 1,
    // 2, 3, then a jump to 10, so the frames 4..=9 were never delivered. The
    // sample ring is re-armed before each one, so it is live while each drains.
    let withheld = [1u32, 2, 3, 10, 11];
    for (i, &seq) in withheld[..4].iter().enumerate() {
        sample_without_rows_for(&mut client, "/m/track", &withheld, "withheld recipe-3");
        publish_seq(&mut publisher, &track_frame(track_r3, 7, 1.5, seq));
        wait_for_status_frames(
            &mut client,
            "/m/track",
            i as u64 + 1,
            &format!("withheld recipe-3 frame seq {seq}"),
        );
    }
    let row = status_row(&mut client, "/m/track");
    assert_eq!(
        row["frames"],
        json!(4),
        "status must count every withheld recipe-3 frame: {row}"
    );
    assert_eq!(
        row["frames_missed"],
        json!(6),
        "sequence tracking must see withheld frames (seq 3 -> 10 skips 6): {row}"
    );
    assert!(
        row["hz"].as_f64().is_some_and(|hz| hz > 0.0),
        "the rate window must see withheld frames: {row}"
    );
    assert_eq!(
        row["schema"],
        Value::Null,
        "withheld frames resolve nothing: {row}"
    );

    // Watched for longer than the no-data threshold, a topic that delivered
    // withheld frames is idle, never no_data.
    assert!(
        daemon.age_tap_observation_for_test("/m/track", Duration::from_secs(11)),
        "the tap is observing"
    );
    let row = status_row(&mut client, "/m/track");
    assert_eq!(
        row["liveness_state"],
        json!("idle"),
        "a topic that keeps publishing withheld frames must not be no_data: {row}"
    );
    assert_eq!(row["liveness"]["frames_observed"], json!(4), "{row}");

    // A withheld recipe-3 frame (seq 11) and a recipe-4 frame (seq 12) back to
    // back: drained in one batch or in two, both count, and only the recipe-4
    // frame is sampled, resolved and decoded.
    sample_without_rows_for(&mut client, "/m/track", &withheld, "withheld recipe-3");
    publish_seq(&mut publisher, &track_frame(track_r3, 7, 1.5, 11));
    let r4_row = publish_and_wait(
        &mut publisher,
        &mut client,
        "/m/track",
        &track_frame(track_r4, 9, 2.5, 12),
        12,
    );
    assert_eq!(r4_row["fields"]["id"], json!(9), "recipe-4 row: {r4_row}");
    assert_eq!(
        r4_row["fields"]["info"]["x"],
        json!(2.5),
        "recipe-4 row: {r4_row}"
    );
    let row = wait_for_status_frames(
        &mut client,
        "/m/track",
        6,
        "recipe-3 seq 11 + recipe-4 seq 12",
    );
    assert_eq!(row["frames"], json!(6), "{row}");
    assert_eq!(
        row["frames_missed"],
        json!(6),
        "seq 10 -> 11 -> 12 skips none: {row}"
    );
    assert_eq!(row["schema"], json!("my_msgs/Track"), "{row}");
    assert_eq!(row["liveness_state"], json!("streaming"), "{row}");

    // The withheld frames were never sampled, so none of them was decoded.
    let resp = sample_without_rows_for(&mut client, "/m/track", &withheld, "withheld recipe-3");
    assert!(
        resp["rows"]
            .as_array()
            .is_some_and(|rows| rows.iter().any(|r| r["seq"].as_u64() == Some(12))),
        "the recipe-4 row is sampled in the same ring: {resp}"
    );
    drop(client);
    daemon.shutdown();
}

/// A withheld tap whose custom type is still unknown keeps those frames out of
/// `sample` even after a later `schemas` request makes them decode only
/// through recipe 3.
#[test]
fn withheld_frames_of_a_type_unknown_at_drain_stay_unsampled_after_schemas_load() {
    let dir = unique_dir("r3_withheld_unknown");
    let known = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = known.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = known.schema_hash_for("my_msgs/Track").unwrap();
    let viewer = VizWalker::with_store_and_docs(&[], &[]);
    assert!(
        viewer.recipe3_hash_for("my_msgs/Track").is_none(),
        "the viewer must not know my_msgs/Track yet"
    );
    let plane = mirror_plane(Some(track_r3), false);
    let manager = network_manager("r3_withheld_unknown");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    daemon.fail_next_provenance_gathers_for_test(1_000_000);
    let mut client = Client::connect(&sock);

    let a = client.request(json!({"id": 1, "method": "attach", "topic": "/m/track"}));
    assert_eq!(a["ok"], json!(true), "attach: {a}");
    // Arm the ring before the frames drain.
    let _ = client.request(json!({"id": 2, "method": "sample", "topic": "/m/track", "n": 30}));
    publish_seq(&mut publisher, &track_frame(track_r3, 7, 1.5, 1));
    publish_seq(&mut publisher, &track_frame(track_r3, 8, 1.5, 2));
    wait_for_status_frames(&mut client, "/m/track", 2, "unknown-type frames");

    let docs: Vec<Value> = track_docs(false)
        .iter()
        .map(|d| {
            json!({"qualified": d.qualified, "encoding": "msg", "text": d.text, "deps": d.deps})
        })
        .collect();
    let s = client.request(json!({"id": 3, "method": "schemas", "docs": docs}));
    assert_eq!(s["ok"], json!(true), "schemas: {s}");

    let resp = client.request(json!({"id": 4, "method": "sample", "topic": "/m/track", "n": 30}));
    let rows = resp["rows"].as_array().cloned().unwrap_or_default();
    for row in &rows {
        assert!(
            row["fields"].is_null(),
            "a withheld frame of a type unknown at drain decoded after schemas loaded: {resp}"
        );
    }
    assert!(
        !rows
            .iter()
            .any(|r| matches!(r["seq"].as_u64(), Some(1) | Some(2))),
        "withheld frames of a type unknown at drain were sampled after schemas loaded: {resp}"
    );

    // Recipe-4 frames of the now-known type still decode on the same tap.
    let r4 = publish_and_wait(
        &mut publisher,
        &mut client,
        "/m/track",
        &track_frame(track_r4, 9, 2.5, 3),
        3,
    );
    assert_eq!(r4["fields"]["id"], json!(9), "recipe-4 row: {r4}");
    drop(client);
    daemon.shutdown();
}

/// Spin (bounded by BOUND) until the frame-drain loop has run `passes` more
/// passes. No sleep: the loop iterations are counted.
fn spin_poll_passes(daemon: &RunningDaemon, passes: u64) {
    let start = daemon.poll_loop_iterations();
    let deadline = Instant::now() + BOUND;
    while daemon.poll_loop_iterations() < start + passes {
        assert!(
            Instant::now() < deadline,
            "poll loop did not advance {passes} passes"
        );
        std::hint::spin_loop();
    }
}

/// While a walker swap is retained because the worker queue is full, the poll
/// loop still drains taps, so arrivals keep counting, but it sends no render
/// batch: a freed queue slot could otherwise take this pass's frames ahead of
/// the swap, and they would render against the old schema set.
#[test]
fn arrivals_keep_counting_and_render_drops_are_counted_while_a_walker_swap_is_deferred() {
    let dir = unique_dir("r3_swap_deferred");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    let manager = network_manager("r3_swap_deferred");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut publisher = manager.create_publisher("/s/track", slice, 8).expect("pub");
    let (sock, mut daemon) = spawn_daemon(
        &dir.0,
        "viz1",
        Arc::clone(&manager),
        viewer,
        mirror_plane(None, false),
    );
    let mut client = Client::connect(&sock);
    let a = client.request(json!({"id": 1, "method": "attach", "topic": "/s/track"}));
    assert_eq!(a["ok"], json!(true), "attach: {a}");

    let park = daemon.park_worker_for_test();
    let mut filled = 0;
    while daemon.try_enqueue_worker_noop_for_test() {
        filled += 1;
        assert!(filled < 10_000, "worker queue never reported full");
    }
    assert!(filled > 0, "worker queue took no filler");

    // A new definition of my_msgs/Info changes my_msgs/Track's recipe-4 hash and
    // queues a walker swap for the worker; the full queue makes the poll loop retain it.
    let viewer_v2 = VizWalker::with_store_and_docs(&[], &track_docs(true));
    let track_v2_r4 = viewer_v2.schema_hash_for("my_msgs/Track").unwrap();
    assert_ne!(
        track_v2_r4, track_r4,
        "queued schema change must alter Track's recipe-4 hash"
    );
    let s = client.request(json!({
        "id": 2,
        "method": "schemas",
        "docs": [
            {"qualified": "my_msgs/Info", "encoding": "msg", "text": "string tag\nfloat64 x\nfloat64 extra\n", "deps": []},
            {"qualified": "my_msgs/Track", "encoding": "msg", "text": "my_msgs/Info info\nint32 id\n", "deps": ["my_msgs/Info"]},
        ],
    }));
    assert_eq!(s["ok"], json!(true), "schemas: {s}");
    spin_poll_passes(&daemon, 5);

    let before = daemon.poll_loop_frames_drained();
    for seq in 1..=3u32 {
        publish_seq(&mut publisher, &track_frame(track_r4, 7, 1.5, seq));
    }
    spin_poll_passes(&daemon, 20);
    let drained_while_deferred = daemon.poll_loop_frames_drained() - before;
    assert_eq!(
        drained_while_deferred, 3,
        "arrivals stopped counting while a walker swap was deferred behind a full worker queue"
    );
    let row = status_row(&mut client, "/s/track");
    assert_eq!(
        row["frames"],
        json!(3),
        "status stopped counting arrivals while a walker swap was deferred: {row}"
    );

    // The batches drained while the swap was deferred were dropped, not held,
    // and the drop is counted where status reports the worker's drops.
    let status = client.request(json!({"id": 81, "method": "status"}));
    assert!(
        status["worker"]["dropped_frames"]
            .as_u64()
            .is_some_and(|n| n >= 3),
        "render frames dropped while a walker swap was deferred are not counted: {status}"
    );
    assert!(
        status["worker"]["dropped_batches"]
            .as_u64()
            .is_some_and(|n| n >= 1),
        "render batches dropped while a walker swap was deferred are not counted: {status}"
    );

    // Once the worker drains, the swap lands first and a post-release frame using
    // the new Track v2 layout decodes with the added field.
    drop(park);
    let mut v2_payload = vec![0u8; 36];
    v2_payload[0..4].copy_from_slice(&8i32.to_le_bytes());
    v2_payload[4..8].copy_from_slice(&12u32.to_le_bytes());
    v2_payload[8..12].copy_from_slice(&24u32.to_le_bytes());
    v2_payload[12..20].copy_from_slice(&1.5f64.to_le_bytes());
    v2_payload[20..28].copy_from_slice(&9.25f64.to_le_bytes());
    v2_payload[28..32].copy_from_slice(&24u32.to_le_bytes());
    v2_payload[32..36].copy_from_slice(&0u32.to_le_bytes());
    let mut v2_frame = vec![0u8; WireHeader::SIZE];
    WireHeader {
        schema_hash: track_v2_r4,
        total_size: (WireHeader::SIZE + v2_payload.len()) as u32,
        offset_table_offset: (WireHeader::SIZE + 4) as u32,
        offset_table_count: 1,
        sequence: 4,
        timestamp_ns: 10_000,
        step_tag: StepTag::UNTAGGED,
    }
    .write_to_buf(&mut v2_frame);
    v2_frame.extend_from_slice(&v2_payload);
    let row = publish_and_wait(&mut publisher, &mut client, "/s/track", &v2_frame, 4);
    assert_eq!(row["fields"]["id"], json!(8), "row after release: {row}");
    assert_eq!(
        row["fields"]["info"]["extra"],
        json!(9.25),
        "post-release frame must decode under swapped Track v2 walker: {row}"
    );
    drop(client);
    daemon.shutdown();
}

/// Spin (bounded by BOUND) until topic's sample ring holds a row for seq,
/// returning that row. Re-arms the ring on every call. No sleep.
fn spin_for_seq_row(client: &mut Client, topic: &str, seq: u32) -> Value {
    let deadline = Instant::now() + BOUND;
    loop {
        let resp = client.request(json!({ "id": 91, "method": "sample", "topic": topic, "n": 30 }));
        if let Some(row) = resp["rows"].as_array().and_then(|rows| {
            rows.iter()
                .find(|r| r["seq"].as_u64() == Some(u64::from(seq)))
        }) {
            return row.clone();
        }
        assert!(
            Instant::now() < deadline,
            "seq {seq} never arrived on {topic}; last resp={resp}"
        );
        std::hint::spin_loop();
    }
}

/// A track_frame padded with zeros to size bytes in total.
fn padded_track_frame(hash: u64, id: i32, seq: u32, size: usize) -> Vec<u8> {
    let mut frame = track_frame(hash, id, 1.5, seq);
    assert!(frame.len() < size);
    frame.resize(size, 0);
    let total = size as u32;
    // total_size follows schema_hash in the wire header.
    frame[8..12].copy_from_slice(&total.to_le_bytes());
    frame
}

/// On a withheld tap, sample decides by the frame's schema hash, which the
/// ring keeps even when the body is over the sampling limit. A recipe-4 frame
/// over 16 KiB keeps its seq, timestamp, size and summary row; a recipe-3 frame
/// over 16 KiB stays withheld.
#[test]
fn withheld_tap_keeps_large_recipe4_sample_rows_and_withholds_large_recipe3_frames() {
    let dir = unique_dir("r3_withheld_large");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    let plane = mirror_plane(Some(track_r3), false);
    let manager = network_manager("r3_withheld_large");
    let slice = MaxSliceLen::try_new(64 * 1024).unwrap();
    let mut publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    daemon.fail_next_provenance_gathers_for_test(1_000_000);
    let mut client = Client::connect(&sock);

    let a = client.request(json!({"id": 1, "method": "attach", "topic": "/m/track"}));
    assert_eq!(a["ok"], json!(true), "attach: {a}");
    let _ = client.request(json!({"id": 2, "method": "sample", "topic": "/m/track", "n": 30}));

    let big = 20 * 1024;
    publish_seq(&mut publisher, &padded_track_frame(track_r3, 7, 1, big));
    publish_seq(&mut publisher, &padded_track_frame(track_r4, 9, 2, big));
    wait_for_status_frames(&mut client, "/m/track", 2, "large frames");
    let row = spin_for_seq_row(&mut client, "/m/track", 2);
    assert_eq!(row["size"], json!(big), "large recipe-4 row: {row}");
    assert_eq!(row["ts_ns"], json!(10_000), "large recipe-4 row: {row}");
    assert!(
        row["summary"]
            .as_str()
            .is_some_and(|s| s.contains("larger than")),
        "large recipe-4 row keeps its header-only summary: {row}"
    );
    let resp = client.request(json!({"id": 4, "method": "sample", "topic": "/m/track", "n": 30}));
    assert!(
        !resp["rows"]
            .as_array()
            .is_some_and(|rows| rows.iter().any(|r| r["seq"].as_u64() == Some(1))),
        "a large withheld recipe-3 frame was sampled: {resp}"
    );
    drop(client);
    daemon.shutdown();
}

/// Finding 1: a local mirror attach must reuse a single catalog lookup for both
/// recipe selection and definition verification. If the robot's catalog changes
/// from recipe 3 to recipe 4 between two lookups while its served definition
/// mismatches, a second lookup would skip verification and still return Decode.
#[test]
fn local_mirror_attach_reuses_single_catalog_lookup_when_recipe_changes() {
    let dir = unique_dir("r3_mirror_single_cat");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let track_r4 = viewer.schema_hash_for("my_msgs/Track").unwrap();
    let mut schemas = BTreeMap::new();
    schemas.insert(
        "my_msgs/Track".to_string(),
        vec![SchemaReply::found(
            "bot210",
            "my_msgs/Track",
            track_docs(true),
        )],
    );
    let plane = Arc::new(
        StrictNetdPlane::new(
            vec![catalog_reply(
                "bot210",
                "/m/track",
                "my_msgs/Track",
                Some(track_r4),
            )],
            schemas,
        )
        .with_catalog_sequence(vec![
            vec![catalog_reply(
                "bot210",
                "/m/track",
                "my_msgs/Track",
                Some(track_r3),
            )],
            vec![catalog_reply(
                "bot210",
                "/m/track",
                "my_msgs/Track",
                Some(track_r4),
            )],
        ]),
    );
    let manager = network_manager("r3_mirror_single_cat");
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let _publisher = manager.create_publisher("/m/track", slice, 8).expect("pub");
    assert!(manager
        .register_mirror_provenance("/m/track", "bot210")
        .expect("register mirror provenance"));
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    let mut client = Client::connect(&sock);
    let att = client.request(json!({"id": 1, "method": "attach", "topic": "/m/track"}));
    assert_eq!(
        att["ok"],
        json!(false),
        "mirror attach must refuse mismatched recipe-3 definition from the single catalog lookup, not skip verification on a second lookup: {att}"
    );
    drop(client);
    daemon.shutdown();
}

/// Finding 2: if a concurrent seed queues a conflict walker after the poll loop
/// has already taken `pending_worker_swap` (so `swap_deferred` was false), the
/// poll loop must still defer sending render batches until that queued swap has
/// been delivered to the worker.
#[test]
fn concurrent_seed_after_swap_take_defers_render_batch_until_swap_lands() {
    let dir = unique_dir("r3_concurrent_seed_race");
    let viewer = VizWalker::with_store_and_docs(&[], &track_docs(false));
    let track_r3 = viewer.recipe3_hash_for("my_msgs/Track").unwrap();
    let mut schemas = BTreeMap::new();
    schemas.insert(
        "my_msgs/Track".to_string(),
        vec![SchemaReply::found(
            "bot210",
            "my_msgs/Track",
            track_docs(false),
        )],
    );
    let plane = Arc::new(StrictNetdPlane::new(
        vec![catalog_reply(
            "bot210",
            "/robot/track",
            "my_msgs/Track",
            Some(track_r3),
        )],
        schemas,
    ));
    let manager = network_manager("r3_concurrent_seed_race");
    let local_channel = plane.local_channel("bot210", "/robot/track").unwrap();
    let slice = MaxSliceLen::try_new(16 * 1024).unwrap();
    let mut publisher = manager
        .create_publisher(&local_channel, slice, 8)
        .expect("pub");
    let (sock, mut daemon) =
        spawn_daemon(&dir.0, "viz1", Arc::clone(&manager), viewer, plane.clone());
    let mut client = Client::connect(&sock);
    let att = client.request(json!({
        "id": 1,
        "method": "attach",
        "topic": "/robot/track",
        "robot": "bot210",
    }));
    assert_eq!(att["ok"], json!(true), "initial attach: {att}");
    let r0 = publish_and_wait(
        &mut publisher,
        &mut client,
        &local_channel,
        &track_frame(track_r3, 1, 1.5, 1),
        1,
    );
    assert_eq!(r0["fields"]["id"], json!(1), "initial frame: {r0}");

    // Pause the poll loop right after it takes `pending_worker_swap` (which is None).
    let hold = daemon.hold_poll_after_swap_take_for_test();
    assert!(
        hold.wait_parked(1, BOUND),
        "poll loop did not reach post-swap-take gate"
    );

    // While paused, flip the robot's definition of my_msgs/Info and re-attach so
    // the daemon records the conflict and queues a conflict walker swap.
    plane.schemas.lock().unwrap().insert(
        "my_msgs/Track".to_string(),
        vec![SchemaReply::found(
            "bot210",
            "my_msgs/Track",
            track_docs(true),
        )],
    );
    let reatt = client.request(json!({
        "id": 2,
        "method": "attach",
        "topic": "/robot/track",
        "robot": "bot210",
    }));
    assert_eq!(
        reatt["ok"],
        json!(false),
        "conflict re-attach must refuse: {reatt}"
    );

    let status_before = client.request(json!({"id": 3, "method": "status"}));
    let dropped_before = status_before["worker"]["dropped_frames"].as_u64().unwrap();
    let absorbed_before = status_before["worker"]["absorbed_batches"]
        .as_u64()
        .unwrap();

    // Publish a conflicting recipe-3 frame while the poll loop is still on the
    // pre-swap pass (where `swap_deferred` was false).
    publish_seq(&mut publisher, &track_frame(track_r3, 2, 1.5, 2));

    // Release the poll loop and let that pass finish + the next pass apply the swap.
    drop(hold);
    spin_poll_passes(&daemon, 3);

    let status_after = client.request(json!({"id": 4, "method": "status"}));
    let dropped_after = status_after["worker"]["dropped_frames"].as_u64().unwrap();
    let absorbed_after = status_after["worker"]["absorbed_batches"].as_u64().unwrap();
    assert!(
        dropped_after > dropped_before,
        "batch drained after a concurrent seed queued a conflict swap must be dropped, not sent to the worker's old walker: before={status_before} after={status_after}"
    );
    assert_eq!(
        absorbed_after, absorbed_before,
        "worker must not absorb a batch ahead of the concurrently queued conflict swap: before={status_before} after={status_after}"
    );
    drop(client);
    daemon.shutdown();
}
