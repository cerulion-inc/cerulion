// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end verification of the 8 Phase 1B merge-gating invariants over a
//! real iroh QUIC remote plane (`cerulion/ops/1`), `EmbeddedRuntime`,
//! `TemiSafetyGateNode`, and `cerulion_bag::BagReader`.

use std::future::Future;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerud::client::OpsClient;
use cerulion_android::{codes, EmbeddedRuntime, RuntimeState};
use cerulion_bag::BagReader;
use cerulion_link::{
    alpn, build_endpoint, dial, direct_addr, open_frame_stream, Endpoint, EndpointAddr,
    EndpointConfig, EndpointId, QuicOpsStream, RelayConfig,
};
use cerulion_pairing::format::{AccountId, PrincipalKind, PublicKey, RobotId, RootSet};
use cerulion_pairing::verify::TrustStore;
use cerulion_remoted::{DeviceAccountIndex, EmbeddedTeleopProfile};
use ed25519_dalek::SigningKey;
use serde_json::{json, Value};
use temi_safety_gate::{
    ManualClock, PrecedenceLevel, SafetyGate, SafetyGateHandle, TeleopCommandApplied,
    TeleopCommandRequested, TOPIC_CMD_APPLIED, TOPIC_CMD_REQUESTED, TOPIC_TEMI_STATE,
};
use tempfile::tempdir;

static HOOK_ESTOP_ENGAGED: AtomicBool = AtomicBool::new(false);

fn make_teleop_host() -> cerulion_android_remote::TeleopHost {
    cerulion_android_remote::TeleopHost::with_estop_hook(Arc::new(|engaged| {
        HOOK_ESTOP_ENGAGED.store(engaged, Ordering::SeqCst);
        temi_safety_gate::set_remote_estop_engaged(engaged);
    }))
}

cerulion_android::embed_nodes! {
    remote: make_teleop_host(),
    "temi_safety_gate" => temi_safety_gate::TemiSafetyGateNodeEntry,
}

const JNI_VERSION_1_6: i32 = 0x0001_0006;
const ROBOT: &str = "temi_v3_gate_test";
const DEVICE_SEED: u8 = 91;
const DESK_SEED: u8 = 92;
const STRANGER_SEED: u8 = 93;
const OWNER: AccountId = AccountId([11; 32]);
const ROBOT_ID: RobotId = RobotId([6; 32]);
const CHASSIS: &[u8] = b"temi-v3-merge-gate-chassis-secret";
const MAC_KEY: &[u8] = b"temi-v3-merge-gate-trust-store-mac-key";
const CLAIMED_AT: u64 = 1_000_000_000_000;
const STEP: Duration = Duration::from_secs(20);

fn public(seed: u8) -> PublicKey {
    PublicKey(
        SigningKey::from_bytes(&[seed; 32])
            .verifying_key()
            .to_bytes(),
    )
}

fn provision(state_root: &Path) {
    let remoted = state_root.join("remoted");
    std::fs::create_dir_all(&remoted).unwrap();
    std::fs::write(remoted.join("device_key"), [DEVICE_SEED; 32]).unwrap();
    std::fs::write(remoted.join("trust_store.mac_key"), MAC_KEY).unwrap();
    let mut store = TrustStore::provision(
        ROBOT_ID,
        public(DEVICE_SEED),
        RootSet::new(vec![public(1)], 1).unwrap(),
        CHASSIS,
        0,
    )
    .unwrap()
    .with_path(remoted.join("trust_store"));
    store
        .claim(OWNER, CHASSIS, PrincipalKind::Human, CLAIMED_AT)
        .unwrap();
    store.save(MAC_KEY).unwrap();
    let mut index = DeviceAccountIndex::new().with_path(remoted.join("device_index.json"));
    index.bind(public(DESK_SEED), OWNER);
    index.save(MAC_KEY).unwrap();
}

fn plane_address(endpoint_id: &str, sockets: &[String]) -> EndpointAddr {
    let id: EndpointId = endpoint_id.parse().expect("endpoint id");
    let sockets =
        sockets.iter().map(
            |socket| match socket.parse::<SocketAddr>().expect("socket addr") {
                SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
                    SocketAddr::from((Ipv4Addr::LOCALHOST, v4.port()))
                }
                SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
                    SocketAddr::from((Ipv6Addr::LOCALHOST, v6.port()))
                }
                other => other,
            },
        );
    direct_addr(id, sockets)
}

async fn bounded<F: Future>(what: &str, future: F) -> F::Output {
    tokio::time::timeout(STEP, future)
        .await
        .unwrap_or_else(|_| panic!("{what} took longer than {STEP:?}"))
}

async fn desk(seed: u8) -> Endpoint {
    bounded(
        "desk endpoint",
        build_endpoint(EndpointConfig::new([seed; 32]).with_relay(RelayConfig::Disabled)),
    )
    .await
    .unwrap()
}

async fn ops_call(
    desk: &Endpoint,
    addr: EndpointAddr,
    verb: &str,
    args: Value,
) -> Result<Value, String> {
    let conn = bounded("dial ops", dial(desk, addr, alpn::OPS))
        .await
        .expect("dial ops");
    let (send, recv) = bounded("open ops stream", open_frame_stream(&conn))
        .await
        .expect("open ops stream");
    let verb = verb.to_string();
    let resp = tokio::task::spawn_blocking(move || {
        let mut client =
            OpsClient::connect_current(QuicOpsStream::new(send, recv)).expect("ops handshake");
        client.call(&verb, args).map_err(|err| err.to_string())
    })
    .await
    .expect("ops blocking task");
    conn.close(0u32.into(), b"done");
    resp
}

fn poll_applied_until(
    runtime: &mut EmbeddedRuntime,
    topic: &str,
    predicate: impl Fn(&TeleopCommandApplied) -> bool,
) -> TeleopCommandApplied {
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut last = None;
    while Instant::now() < deadline {
        match runtime.poll(topic) {
            Ok(Some(json_str)) => {
                let outer: Value = serde_json::from_str(json_str).expect("outer std_msgs/String");
                if let Some(inner) = outer.get("data").and_then(Value::as_str) {
                    if let Ok(applied) = serde_json::from_str::<TeleopCommandApplied>(inner) {
                        if predicate(&applied) {
                            return applied;
                        }
                        last = Some(applied);
                    }
                }
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(15)),
            Err(err) => panic!("poll failed: {err}"),
        }
    }
    let status = runtime.status_handle().lock().unwrap().clone();
    panic!(
        "timed out waiting for expected applied command; last={last:?}; ticks={}; status={status:?}",
        temi_safety_gate::node_tick_count()
    );
}

#[test]
fn phase1b_eight_merge_gating_invariants_end_to_end() {
    assert_eq!(
        JNI_OnLoad(std::ptr::null_mut(), std::ptr::null_mut()),
        JNI_VERSION_1_6
    );
    HOOK_ESTOP_ENGAGED.store(false, Ordering::SeqCst);
    temi_safety_gate::set_remote_estop_engaged(false);

    let files = tempdir().unwrap();
    let state_root = files.path().join("plane");
    provision(&state_root);

    let graph_yaml = r#"
prefix: temi
nodes:
  - id: safety_gate
    type: temi_safety_gate
    inputs:
      - name: cmd_requested
        source: /teleop/cmd_requested
    outputs:
      - name: cmd_applied
        schema: std_msgs/String
        topic: /teleop/cmd_applied
        max_slice_len: 4096
      - name: temi_state
        schema: std_msgs/String
        topic: /temi/state
        max_slice_len: 4096
"#;

    let mut runtime = EmbeddedRuntime::new(files.path().to_path_buf(), ROBOT.into()).unwrap();

    // Gate 2a: lan_access: open MUST be rejected at config/startup when teleop is enabled.
    let open_config = json!({
        "graph_yaml": graph_yaml,
        "lan_access": "open",
        "remote": {
            "enabled": true,
            "relay": "disabled",
            "state_dir": "plane",
            "teleop": {
                "enabled": true,
                "allowed_topics": [TOPIC_CMD_REQUESTED]
            }
        }
    })
    .to_string();
    let err = runtime
        .start(&open_config)
        .expect_err("lan_access: open must be rejected for teleop");
    assert_eq!(err.code(), codes::INVALID_ARGUMENT, "{err}");
    assert!(err.to_string().contains("open"), "{err}");
    assert!(EmbeddedTeleopProfile::validate_lan_access(cerulion_core::LanAccess::Open).is_err());

    // Start with authenticated paired teleop + MCAP recording of all 3 topics.
    let paired_config = json!({
        "graph_yaml": graph_yaml,
        "lan_access": "paired",
        "publish": [
            {"topic": TOPIC_CMD_REQUESTED, "schema": "std_msgs/String"}
        ],
        "record": {
            "file": "phase1b_teleop.mcap",
            "topics": [TOPIC_CMD_REQUESTED, TOPIC_CMD_APPLIED, TOPIC_TEMI_STATE]
        },
        "subscribe": [
            {"topic": TOPIC_CMD_APPLIED, "schema": "std_msgs/String", "depth": 16},
            {"topic": TOPIC_TEMI_STATE, "schema": "std_msgs/String", "depth": 16}
        ],
        "remote": {
            "enabled": true,
            "relay": "disabled",
            "state_dir": "plane",
            "teleop": {
                "enabled": true,
                "allowed_topics": [TOPIC_CMD_REQUESTED]
            }
        }
    })
    .to_string();
    runtime
        .start(&paired_config)
        .expect("paired teleop runtime starts");

    let running = runtime.status_handle().lock().unwrap().clone();
    assert_eq!(running.state, RuntimeState::Running);
    let remote = running.remote.expect("remote status present");
    let address = plane_address(&remote.endpoint_id, &remote.bound_sockets);

    let rt = tokio::runtime::Runtime::new().unwrap();
    let paired = rt.block_on(desk(DESK_SEED));
    let stranger = rt.block_on(desk(STRANGER_SEED));

    // Gate 2b: unpaired caller rejected on paired plane.
    let stranger_resp = rt.block_on(ops_call(
        &stranger,
        address.clone(),
        "topic-publish",
        json!({
            "topic": TOPIC_CMD_REQUESTED,
            "type": "std_msgs/String",
            "message": {"data": "{\"x\":0.2,\"y\":0.0,\"smart\":true,\"seq\":99}"},
            "wait_subscribers_s": 0.0
        }),
    ));
    assert!(
        stranger_resp.is_err(),
        "unpaired caller must be rejected: {stranger_resp:?}"
    );

    // Gate 1 & Gate 3: paired teleop happy path + pilot clamps (x -> 0.50, y -> -0.50, smart=true, tilt -> 50).
    let clamped_req = json!({
        "x": 1.25,
        "y": -2.0,
        "smart": false,
        "tilt_angle_deg": 75.0,
        "seq": 1
    })
    .to_string();
    let pub_resp = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "topic-publish",
        json!({
            "topic": TOPIC_CMD_REQUESTED,
            "type": "std_msgs/String",
            "message": {"data": clamped_req},
            "wait_subscribers_s": 0.0
        }),
    ));
    assert!(
        pub_resp.is_ok(),
        "paired teleop publish failed: {pub_resp:?}"
    );

    let applied = poll_applied_until(&mut runtime, TOPIC_CMD_APPLIED, |a| {
        a.seq == 1 && !a.stop_movement
    });
    assert_eq!(applied.x, 0.50);
    assert_eq!(applied.y, -0.50);
    assert!(applied.smart);
    assert_eq!(applied.tilt_angle_deg, Some(50));
    assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);

    // Gate 4: 300 ms monotonic deadman watchdog expiry emits stop / zero velocity.
    let expired = poll_applied_until(&mut runtime, TOPIC_CMD_APPLIED, |a| {
        a.stop_movement && a.precedence == PrecedenceLevel::DeadmanWatchdogTimeout
    });
    assert_eq!(expired.x, 0.0);
    assert_eq!(expired.y, 0.0);
    assert!(expired.smart);

    // Gate 3b (deterministic NaN/Inf) & Gate 5 (6-level precedence) verified via SafetyGateHandle.
    let clock = Arc::new(ManualClock::new(10_000_000_000));
    let gate_handle = SafetyGateHandle::new(clock.clone());
    gate_handle.on_teleop_command(TeleopCommandRequested {
        x: f64::NAN,
        y: f64::INFINITY,
        smart: false,
        tilt_angle_deg: Some(f64::NEG_INFINITY),
        tilt_speed: None,
        seq: 2,
    });
    let (nan_applied, _) = gate_handle.evaluate();
    assert_eq!(nan_applied.x, 0.0);
    assert_eq!(nan_applied.y, 0.0);
    assert!(nan_applied.smart);
    assert_eq!(nan_applied.tilt_angle_deg, Some(0));

    let mut prec_gate = SafetyGate::new();
    prec_gate.set_safety_interlock(true);
    prec_gate.set_local_user_override(true);
    prec_gate.set_remote_opshost_estop(true);
    prec_gate.set_physical_hardware_estop(true);
    assert_eq!(
        prec_gate.evaluate(100).0.precedence,
        PrecedenceLevel::PhysicalHardwareEstop
    );
    prec_gate.set_physical_hardware_estop(false);
    assert_eq!(
        prec_gate.evaluate(100).0.precedence,
        PrecedenceLevel::RemoteOpsHostEstop
    );
    prec_gate.set_remote_opshost_estop(false);
    assert_eq!(
        prec_gate.evaluate(100).0.precedence,
        PrecedenceLevel::LocalUserOverride
    );
    prec_gate.set_local_user_override(false);
    assert_eq!(
        prec_gate.evaluate(100).0.precedence,
        PrecedenceLevel::SafetyInterlock
    );
    prec_gate.set_safety_interlock(false);
    assert_eq!(
        prec_gate.evaluate(100).0.precedence,
        PrecedenceLevel::DeadmanWatchdogTimeout
    );

    // Gate 6: Remote OpsHost engage-estop / clear-estop round-trip halts robot & gates topic-publish.
    let engage_resp = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "engage-estop",
        json!({"reason": "pilot emergency stop"}),
    ));
    assert!(engage_resp.is_ok(), "engage-estop failed: {engage_resp:?}");
    assert!(HOOK_ESTOP_ENGAGED.load(Ordering::SeqCst));

    let estopped = poll_applied_until(&mut runtime, TOPIC_CMD_APPLIED, |a| {
        a.stop_movement && a.precedence == PrecedenceLevel::RemoteOpsHostEstop
    });
    assert_eq!(estopped.x, 0.0);
    assert_eq!(estopped.y, 0.0);

    let blocked_pub = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "topic-publish",
        json!({
            "topic": TOPIC_CMD_REQUESTED,
            "type": "std_msgs/String",
            "message": {"data": "{\"x\":0.2,\"y\":0.0,\"smart\":true,\"seq\":2}"},
            "wait_subscribers_s": 0.0
        }),
    ));
    assert!(
        blocked_pub.is_err(),
        "topic-publish must be blocked while e-stop is engaged: {blocked_pub:?}"
    );

    let clear_resp = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "clear-estop",
        json!({"reason": "all clear"}),
    ));
    assert!(clear_resp.is_ok(), "clear-estop failed: {clear_resp:?}");
    assert!(!HOOK_ESTOP_ENGAGED.load(Ordering::SeqCst));

    let resumed_pub = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "topic-publish",
        json!({
            "topic": TOPIC_CMD_REQUESTED,
            "type": "std_msgs/String",
            "message": {"data": "{\"x\":0.25,\"y\":0.1,\"smart\":false,\"tilt_angle_deg\":-10.0,\"seq\":3}"},
            "wait_subscribers_s": 0.0
        }),
    ));
    assert!(
        resumed_pub.is_ok(),
        "topic-publish should resume after clear-estop: {resumed_pub:?}"
    );
    let resumed = poll_applied_until(&mut runtime, TOPIC_CMD_APPLIED, |a| {
        a.seq == 3 && !a.stop_movement
    });
    assert_eq!(resumed.x, 0.25);
    assert_eq!(resumed.y, 0.1);
    assert!(resumed.smart);
    assert_eq!(resumed.tilt_angle_deg, Some(-10));

    // Gate 8: Non-allowlisted OpsHost verbs (restart, service-call) & non-allowlisted topics refused.
    let restart_resp = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "restart",
        json!({"unit": "cerulion.service"}),
    ));
    assert!(
        restart_resp.is_err(),
        "restart must be refused under embedded teleop profile: {restart_resp:?}"
    );

    let svc_resp = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "service-call",
        json!({"service": "/robot/reset", "type": "std_srvs/Trigger"}),
    ));
    assert!(
        svc_resp.is_err(),
        "service-call must be refused under embedded teleop profile: {svc_resp:?}"
    );

    let bad_topic_resp = rt.block_on(ops_call(
        &paired,
        address.clone(),
        "topic-publish",
        json!({
            "topic": "/unauthorized/cmd",
            "type": "std_msgs/String",
            "message": {"data": "nope"},
            "wait_subscribers_s": 0.0
        }),
    ));
    assert!(
        bad_topic_resp.is_err(),
        "non-allowlisted topic must be refused: {bad_topic_resp:?}"
    );

    // Stop runtime to finalize the MCAP bag.
    runtime.stop().expect("runtime stop");

    // Gate 7: 3 MCAP topics (/teleop/cmd_requested, /teleop/cmd_applied, /temi/state)
    // written to MCAP bag and verified readable.
    let bag_path = files.path().join("bags").join("phase1b_teleop.mcap");
    assert!(
        bag_path.exists(),
        "MCAP bag missing at {}",
        bag_path.display()
    );
    let reader = BagReader::open(&bag_path).expect("open MCAP bag");
    let channels: Vec<String> = reader
        .channels()
        .expect("read channels")
        .into_iter()
        .map(|c| c.topic)
        .collect();
    for expected in [TOPIC_CMD_REQUESTED, TOPIC_CMD_APPLIED, TOPIC_TEMI_STATE] {
        assert!(
            channels.iter().any(|topic| topic == expected),
            "MCAP bag missing channel {expected}; found {channels:?}"
        );
    }
    let mut msg_counts = std::collections::BTreeMap::new();
    for msg in reader.messages().expect("iterate MCAP messages") {
        let msg = msg.expect("read MCAP message");
        *msg_counts.entry(msg.topic).or_insert(0usize) += 1;
    }
    for expected in [TOPIC_CMD_REQUESTED, TOPIC_CMD_APPLIED, TOPIC_TEMI_STATE] {
        assert!(
            msg_counts.get(expected).copied().unwrap_or(0) >= 1,
            "MCAP bag had zero frames on {expected}; counts={msg_counts:?}"
        );
    }
}
