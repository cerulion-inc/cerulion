// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end control-lease verification across ops verbs, act verbs, RCP
//! forwarding, and `cerulion-rcpd` fencing-token enforcement.
//!
//! Parallel-safe: every test uses loopback iroh with relays disabled, a fixed
//! advanceable [`RemotedClock`], a per-test tempdir, and an isolated
//! `TransportManager::init_for_test` root.

use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use cerud::client::OpsClient;
use cerud::lease::{ControlLease, LeaseRole};
use cerud::receipt::{read_all, ReceiptOutcome};
use cerud::transport::CallerIdentity;
use cerud::verbs::VerbHandler;
use cerud::CerudError;
use cerulion_core::message::ShmMessage;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{TransportConfig, TransportManager};
use cerulion_link::{
    alpn, build_endpoint, dial, direct_addr, open_frame_stream, read_frame, write_frame, Endpoint,
    EndpointAddr, EndpointConfig, EndpointId, QuicOpsStream, RecvStream, RelayConfig, SendStream,
};
use cerulion_pairing::format::{
    AccountId, DeviceCert, Grant, IntermediateCert, PrincipalKind, PublicKey, RobotId, Role,
    RootSet, Scope, Validity, FORMAT_VERSION,
};
use cerulion_pairing::verify::{PairingPresentation, TrustStore};
use cerulion_rcpd::http::{BearerToken, HttpServer};
use cerulion_rcpd::journal::Journal;
use cerulion_rcpd::manifest::{JournalConfig, RobotIdentity, SafetyClass, ToolSpec};
use cerulion_rcpd::observer::GraphSource;
use cerulion_rcpd::server::RcpServer;
use cerulion_rcpd::tools::{ReceiptLock, ToolHost};
use cerulion_remoted::act_verbs::{ServiceCallVerb, TopicPublishVerb};
use cerulion_remoted::lease_verbs::{AcquireLeaseVerb, LeaseStatusVerb, RenewLeaseVerb};
use cerulion_remoted::pairing_verbs::SharedCodePairSessions;
use cerulion_remoted::rcp::{
    serve_rcp_connection, RcpLimits, RcpLink, RcpPlane, FENCING_TOKEN_HEADER, LEASE_BLOCKED_HEADER,
    LEASE_CLEAR_GEN_HEADER, LEASE_ID_HEADER, LEASE_REMAINING_MS_HEADER, MAX_RESPONSE_MESSAGE,
};
use cerulion_remoted::{
    serve_planes, verbs, DeviceAccountIndex, EstopLease, MonotonicClock, OpsServing,
    PairingAuthorizer, RemotedClock, RemotedConfig, SharedTrust,
};
use ed25519_dalek::SigningKey;
use http_body_util::{BodyExt, Full};
use hyper::body::Bytes;
use hyper::header::{ACCEPT, AUTHORIZATION, CONTENT_TYPE, HOST};
use hyper::{Method, Request};
use hyper_util::rt::TokioIo;
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};
use tokio::net::TcpStream;
use tokio::sync::oneshot;

const STEP: Duration = Duration::from_secs(20);
const T_NOW: u64 = 1_000_000_000_000;
const ISSUED: u64 = 500_000_000_000;
const CHASSIS: &[u8] = b"control-lease-e2e-chassis-secret-not-serial-derived";
const MAC_KEY: &[u8] = b"control-lease-e2e-mac-key";
const RCP_TOKEN: &str = "control-lease-e2e-rcp-token";
const ROBOT_ID: RobotId = RobotId([0x44; 32]);
const OWNER_ACCT: AccountId = AccountId([10; 32]);
const OP_A_ACCT: AccountId = AccountId([31; 32]);
const OP_B_ACCT: AccountId = AccountId([32; 32]);
const VIEWER_ACCT: AccountId = AccountId([21; 32]);

static COUNTER: AtomicU64 = AtomicU64::new(0);

async fn bounded<F: std::future::Future>(what: &str, fut: F) -> F::Output {
    tokio::time::timeout(STEP, fut)
        .await
        .unwrap_or_else(|_| panic!("'{what}' timed out after {STEP:?}"))
}

fn sk(seed: u8) -> SigningKey {
    SigningKey::from_bytes(&[seed; 32])
}

fn pk(k: &SigningKey) -> PublicKey {
    PublicKey(k.verifying_key().to_bytes())
}

fn wide() -> Validity {
    Validity {
        not_before_ns: 0,
        not_after_ns: 100_000_000_000_000,
    }
}

async fn disabled_endpoint(seed: u8) -> Endpoint {
    build_endpoint(EndpointConfig::new([seed; 32]).with_relay(RelayConfig::Disabled))
        .await
        .expect("endpoint binds")
}

fn loopback_addr(id: EndpointId, bound: &[SocketAddr]) -> EndpointAddr {
    let dialable = bound.iter().map(|s| match s {
        SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
            SocketAddr::from((Ipv4Addr::LOCALHOST, v4.port()))
        }
        SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
            SocketAddr::from((Ipv6Addr::LOCALHOST, v6.port()))
        }
        other => *other,
    });
    direct_addr(id, dialable)
}

#[allow(clippy::too_many_arguments)]
fn establish_via_chain(
    store: &mut TrustStore,
    root: &SigningKey,
    intermediate: &SigningKey,
    account: AccountId,
    device: &SigningKey,
    scope: Scope,
    name: &str,
) -> PublicKey {
    let device_key = pk(device);
    let int_pk = pk(intermediate);
    let int_cert = IntermediateCert {
        version: FORMAT_VERSION,
        intermediate_key: int_pk,
        validity: wide(),
        issued_at_ns: ISSUED,
        max_scope: Scope::OWNER_FULL,
    }
    .sign_by_roots(&[root]);
    let device_cert = DeviceCert {
        version: FORMAT_VERSION,
        device_key,
        account,
        principal_kind: PrincipalKind::Human,
        scope,
        validity: wide(),
        issued_at_ns: ISSUED,
        issuer_key: int_pk,
    }
    .sign(intermediate);
    let grant = Grant {
        version: FORMAT_VERSION,
        subject: account,
        robot: ROBOT_ID,
        scope,
        principal_kind: PrincipalKind::Human,
        delegation_depth: 0,
        validity: wide(),
        issued_at_ns: ISSUED,
        issuer: AccountId([2; 32]),
        issuer_key: int_pk,
    }
    .sign(intermediate);
    let pres = PairingPresentation {
        intermediate: int_cert,
        device_cert,
        grant,
        delegation: None,
    };
    store
        .verify_and_establish(&pres, &device_key, T_NOW, Some(name.into()))
        .expect("chain verifies");
    device_key
}

struct DeskFixtures {
    owner_seed: u8,
    op_a_seed: u8,
    op_b_seed: u8,
    viewer_seed: u8,
}

fn build_trust(robot_seed: u8) -> (TrustStore, DeviceAccountIndex, DeskFixtures) {
    let root = sk(1);
    let intermediate = sk(2);
    let robot_pk = pk(&sk(robot_seed));
    let owner_seed = 71;
    let op_a_seed = 72;
    let op_b_seed = 73;
    let viewer_seed = 74;

    let root_set = RootSet::new(vec![pk(&root)], 1).unwrap();
    let mut store = TrustStore::provision(ROBOT_ID, robot_pk, root_set, CHASSIS, 0).unwrap();
    store
        .claim(OWNER_ACCT, CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();

    let op_scope = Scope {
        role: Role::OPERATOR,
        caps: Scope::CAP_TELEOP | Scope::CAP_OBSERVE,
    };
    let viewer_scope = Scope {
        role: Role::VIEWER,
        caps: Scope::CAP_OBSERVE,
    };

    let op_a_pk = establish_via_chain(
        &mut store,
        &root,
        &intermediate,
        OP_A_ACCT,
        &sk(op_a_seed),
        op_scope,
        "op-a",
    );
    let op_b_pk = establish_via_chain(
        &mut store,
        &root,
        &intermediate,
        OP_B_ACCT,
        &sk(op_b_seed),
        op_scope,
        "op-b",
    );
    let viewer_pk = establish_via_chain(
        &mut store,
        &root,
        &intermediate,
        VIEWER_ACCT,
        &sk(viewer_seed),
        viewer_scope,
        "viewer",
    );

    let mut index = DeviceAccountIndex::new();
    index.bind(pk(&sk(owner_seed)), OWNER_ACCT);
    index.bind(op_a_pk, OP_A_ACCT);
    index.bind(op_b_pk, OP_B_ACCT);
    index.bind(viewer_pk, VIEWER_ACCT);

    (
        store,
        index,
        DeskFixtures {
            owner_seed,
            op_a_seed,
            op_b_seed,
            viewer_seed,
        },
    )
}

async fn ops_call(
    desk: &Endpoint,
    robot: &EndpointAddr,
    verb: &'static str,
    args: Value,
) -> Result<Value, CerudError> {
    let conn = bounded("dial ops", dial(desk, robot.clone(), alpn::OPS))
        .await
        .expect("ops dial");
    let (send, recv) = bounded("open ops stream", open_frame_stream(&conn))
        .await
        .expect("ops stream");
    let stream = QuicOpsStream::new(send, recv);
    let res = bounded(
        "ops call",
        tokio::task::spawn_blocking(move || {
            let mut client = OpsClient::connect_current(stream).expect("ops handshake");
            client.call(verb, args)
        }),
    )
    .await
    .expect("join ops call");
    drop(conn);
    res
}

fn remote_err(res: Result<Value, CerudError>) -> (String, String) {
    match res {
        Err(CerudError::Remote { kind, message }) => (kind, message),
        other => panic!("expected CerudError::Remote, got {other:?}"),
    }
}

#[test]
fn header_constants_match_rcpd() {
    assert_eq!(LEASE_ID_HEADER, cerulion_rcpd::caller::LEASE_ID_HEADER);
    assert_eq!(
        FENCING_TOKEN_HEADER,
        cerulion_rcpd::caller::FENCING_TOKEN_HEADER
    );
    assert_eq!(
        LEASE_REMAINING_MS_HEADER,
        cerulion_rcpd::caller::LEASE_REMAINING_MS_HEADER
    );
    assert_eq!(
        LEASE_CLEAR_GEN_HEADER,
        cerulion_rcpd::caller::LEASE_CLEAR_GEN_HEADER
    );
    assert_eq!(
        LEASE_BLOCKED_HEADER,
        cerulion_rcpd::caller::LEASE_BLOCKED_HEADER
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn ops_control_lease_lifecycle_preempt_expiry_and_act_gating() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir_all(dir.path().join("remoted")).unwrap();
    let robot_seed = 61;
    let (store, index, desks) = build_trust(robot_seed);
    let clock = RemotedClock::fixed(T_NOW);
    let mono = MonotonicClock::fixed(10_000_000_000);
    let config = RemotedConfig::from_state_root(dir.path(), RelayConfig::Disabled, false);
    let robot_ep = disabled_endpoint(robot_seed).await;
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());

    let shared = SharedTrust::new_with_clock(store, index, MAC_KEY.to_vec(), clock.clone());
    let classify = Arc::new(PairingAuthorizer::from_shared(shared.clone()));
    let lease = EstopLease::open(
        Arc::new(Mutex::new(ControlLease::with_default_window())),
        config.estop_latch_file.clone(),
        clock.clone(),
    )
    .with_monotonic_clock(mono.clone());
    let ops = Arc::new(
        OpsServing::new(
            shared,
            lease,
            SharedCodePairSessions::new(),
            clock.clone(),
            &config.receipt_file,
            config.log_root.clone(),
            "cerulion-remoted",
        )
        .expect("ops serving"),
    );

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_ep = robot_ep.clone();
    let server_task = tokio::spawn(async move {
        serve_planes(
            &serve_ep,
            classify,
            Some(ops),
            None,
            None,
            None,
            async move {
                let _ = stop_rx.await;
            },
        )
        .await
    });

    let owner = disabled_endpoint(desks.owner_seed).await;
    let op_a = disabled_endpoint(desks.op_a_seed).await;
    let op_b = disabled_endpoint(desks.op_b_seed).await;
    let viewer = disabled_endpoint(desks.viewer_seed).await;

    let op_a_id = hex::encode(op_a.id().as_bytes());
    let op_b_id = hex::encode(op_b.id().as_bytes());
    let owner_id = hex::encode(owner.id().as_bytes());

    // 1. Initial lease-status: unheld, fencing_token 0.
    let status = ops_call(&viewer, &robot_addr, verbs::LEASE_STATUS, json!({}))
        .await
        .expect("viewer can read lease-status");
    assert_eq!(status["held"], json!(false));
    assert_eq!(status["fencing_token"], json!(0));

    // Viewer cannot acquire a lease.
    let (kind, _) =
        remote_err(ops_call(&viewer, &robot_addr, verbs::ACQUIRE_LEASE, json!({})).await);
    assert_eq!(kind, "denied");

    // 2. Operator A acquires lease with 5s TTL -> token 1.
    let granted = ops_call(
        &op_a,
        &robot_addr,
        verbs::ACQUIRE_LEASE,
        json!({ "ttl_ms": 5_000 }),
    )
    .await
    .expect("op A acquires lease");
    assert_eq!(granted["status"], json!("granted"));
    assert_eq!(granted["lease_id"], json!("lease-1"));
    assert_eq!(granted["fencing_token"], json!(1));
    assert_eq!(granted["holder"], json!(op_a_id));
    assert_eq!(granted["role"], json!("operator"));
    assert_eq!(granted["expires_at_ns"], json!(T_NOW + 5_000_000_000));

    // 3. Operator B cannot acquire (lease_held naming A) or preempt (denied).
    let (kind, msg) =
        remote_err(ops_call(&op_b, &robot_addr, verbs::ACQUIRE_LEASE, json!({})).await);
    assert_eq!(kind, "lease_error");
    assert!(msg.contains("lease_held"), "{msg}");
    assert!(msg.contains(&op_a_id), "{msg}");

    let (kind, msg) = remote_err(
        ops_call(
            &op_b,
            &robot_addr,
            verbs::ACQUIRE_LEASE,
            json!({ "preempt": true }),
        )
        .await,
    );
    assert_eq!(kind, "denied");
    assert!(msg.contains("OWNER"), "{msg}");

    // 4. Operator B's mutating topic-publish & service-call are refused with
    //    lease_held naming A, while read-only topic-snapshot & topic-echo-once
    //    bypass the control lease and reach their own arg validation.
    let (kind, msg) = remote_err(
        ops_call(
            &op_b,
            &robot_addr,
            cerulion_remoted::act_verbs::TOPIC_PUBLISH,
            json!({ "topic": "/cmd", "type": "std_msgs/String", "message": {} }),
        )
        .await,
    );
    assert_eq!(kind, "lease_error");
    assert!(msg.contains("lease_held"), "{msg}");
    assert!(msg.contains(&op_a_id), "{msg}");

    let (kind, msg) = remote_err(
        ops_call(
            &op_b,
            &robot_addr,
            cerulion_remoted::act_verbs::SERVICE_CALL,
            json!({ "service": "/srv", "type": "std_srvs/srv/Trigger" }),
        )
        .await,
    );
    assert_eq!(kind, "lease_error");
    assert!(msg.contains("lease_held"), "{msg}");
    assert!(msg.contains(&op_a_id), "{msg}");

    for read_verb in [
        cerulion_remoted::act_verbs::TOPIC_SNAPSHOT,
        cerulion_remoted::act_verbs::TOPIC_ECHO_ONCE,
    ] {
        let (kind, msg) = remote_err(ops_call(&op_b, &robot_addr, read_verb, json!({})).await);
        assert_eq!(kind, "verb_error", "{read_verb} should bypass lease: {msg}");
        assert!(
            msg.contains("missing string argument"),
            "{read_verb}: {msg}"
        );
    }

    // 5. Operator A renews: fencing_token stays 1, expiry extends.
    clock.set(T_NOW + 2_000_000_000);
    let renewed = ops_call(
        &op_a,
        &robot_addr,
        verbs::RENEW_LEASE,
        json!({ "lease_id": "lease-1", "fencing_token": 1 }),
    )
    .await
    .expect("op A renews");
    assert_eq!(renewed["status"], json!("renewed"));
    assert_eq!(renewed["fencing_token"], json!(1));
    assert_eq!(renewed["expires_at_ns"], json!(T_NOW + 7_000_000_000));

    // 6. Owner with preempt=false gets lease_held; with preempt=true steals and bumps token to 2.
    let (kind, msg) = remote_err(
        ops_call(
            &owner,
            &robot_addr,
            verbs::ACQUIRE_LEASE,
            json!({ "preempt": false }),
        )
        .await,
    );
    assert_eq!(kind, "lease_error");
    assert!(msg.contains("lease_held"), "{msg}");

    let preempted = ops_call(
        &owner,
        &robot_addr,
        verbs::ACQUIRE_LEASE,
        json!({ "ttl_ms": 4_000, "preempt": true }),
    )
    .await
    .expect("owner preempts");
    assert_eq!(preempted["status"], json!("preempted"));
    assert_eq!(preempted["preempted"], json!(op_a_id));
    assert_eq!(preempted["holder"], json!(owner_id));
    assert_eq!(preempted["lease_id"], json!("lease-2"));
    assert_eq!(preempted["fencing_token"], json!(2));

    // 7. Operator A's stale fencing_token=1 is refused everywhere with stale_fencing_token.
    for (verb, args) in [
        (verbs::RENEW_LEASE, json!({ "fencing_token": 1 })),
        (verbs::RELEASE_LEASE, json!({ "fencing_token": 1 })),
        (
            cerulion_remoted::act_verbs::TOPIC_PUBLISH,
            json!({ "topic": "/cmd", "type": "std_msgs/String", "fencing_token": 1 }),
        ),
        (
            cerulion_remoted::act_verbs::SERVICE_CALL,
            json!({ "service": "/srv", "type": "std_srvs/srv/Trigger", "fencing_token": 1 }),
        ),
    ] {
        let (kind, msg) = remote_err(ops_call(&op_a, &robot_addr, verb, args).await);
        assert_eq!(kind, "lease_error", "{verb}: {msg}");
        assert!(
            msg.contains("stale_fencing_token"),
            "{verb} should report stale_fencing_token: {msg}"
        );
    }

    // 8. E-stop takes strict priority over control lease and stale fencing token.
    ops_call(&viewer, &robot_addr, verbs::ENGAGE_ESTOP, json!({}))
        .await
        .expect("viewer can engage e-stop while owner holds lease");
    let (kind, msg) = remote_err(
        ops_call(
            &op_a,
            &robot_addr,
            cerulion_remoted::act_verbs::TOPIC_PUBLISH,
            json!({ "topic": "/cmd", "type": "std_msgs/String", "fencing_token": 1 }),
        )
        .await,
    );
    assert_eq!(kind, "verb_error");
    assert!(
        msg.contains("e-stop is engaged"),
        "e-stop must win over lease refusal: {msg}"
    );
    ops_call(&owner, &robot_addr, verbs::CLEAR_ESTOP, json!({}))
        .await
        .expect("owner clears e-stop");

    // 9. Advance monotonic clock past Owner's 4s TTL -> lease expires deterministically,
    //    Operator B acquires token 3.
    mono.advance(4_000_000_001);
    let expired_status = ops_call(&viewer, &robot_addr, verbs::LEASE_STATUS, json!({}))
        .await
        .expect("lease-status after expiry");
    assert_eq!(expired_status["held"], json!(false));
    assert_eq!(expired_status["fencing_token"], json!(2));

    let b_granted = ops_call(
        &op_b,
        &robot_addr,
        verbs::ACQUIRE_LEASE,
        json!({ "ttl_ms": 5_000 }),
    )
    .await
    .expect("op B acquires after expiry");
    assert_eq!(b_granted["status"], json!("granted"));
    assert_eq!(b_granted["holder"], json!(op_b_id));
    assert_eq!(b_granted["lease_id"], json!("lease-3"));
    assert_eq!(b_granted["fencing_token"], json!(3));

    // 10. Operator B releases lease -> held=false.
    let released = ops_call(
        &op_b,
        &robot_addr,
        verbs::RELEASE_LEASE,
        json!({ "lease_id": "lease-3", "fencing_token": 3 }),
    )
    .await
    .expect("op B releases");
    assert_eq!(released["status"], json!("released"));
    let final_status = ops_call(&viewer, &robot_addr, verbs::LEASE_STATUS, json!({}))
        .await
        .expect("final lease-status");
    assert_eq!(final_status["held"], json!(false));
    assert_eq!(final_status["fencing_token"], json!(3));

    let _ = stop_tx.send(());
    bounded("server joins", server_task)
        .await
        .expect("task joins")
        .expect("serve_endpoint returns Ok");
    robot_ep.close().await;
}

/// Stand-in graph responder for `cerulion-rcpd` journaled tool calls.
fn spawn_graph_responder(
    mgr: Arc<TransportManager>,
    calls_topic: String,
    results_topic: String,
    stop: Arc<AtomicBool>,
) -> std::thread::JoinHandle<()> {
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let handle = std::thread::spawn(move || {
        let sub = mgr.create_subscriber(&calls_topic).expect("calls sub");
        let mut pub_res = mgr
            .create_publisher_simple(&results_topic, MaxSliceLen::const_new(4096))
            .expect("results pub");
        ready_tx.send(()).expect("ready");
        while !stop.load(Ordering::Relaxed) {
            let mut handled = false;
            let _ = sub.try_receive(|msg| {
                let text = RosString::build_reader(msg.payload())
                    .data()
                    .expect("utf8")
                    .to_owned();
                let call: Value = serde_json::from_str(&text).expect("call json");
                let call_id = call["call_id"].as_u64().expect("call_id");
                let tool = call["tool"].as_str().unwrap_or("");
                let reply = json!({
                    "call_id": call_id,
                    "ok": true,
                    "result": { "ran": tool }
                })
                .to_string();
                let mut proxy = pub_res.loan_proxy::<RosString>().expect("loan");
                proxy.set_data(&reply).expect("write result");
                handled = true;
            });
            if !handled {
                std::thread::yield_now();
            }
        }
    });
    ready_rx.recv().expect("graph ready");
    handle
}

async fn rcp_round_trip(send: &mut SendStream, recv: &mut RecvStream, msg: Value) -> Value {
    let bytes = serde_json::to_vec(&msg).unwrap();
    bounded("rcp write", write_frame(send, &bytes))
        .await
        .expect("write_frame");
    let reply = bounded("rcp read", read_frame(recv, MAX_RESPONSE_MESSAGE))
        .await
        .expect("read_frame");
    serde_json::from_slice(&reply).expect("reply json")
}

async fn rcp_init(send: &mut SendStream, recv: &mut RecvStream) {
    let init = rcp_round_trip(
        send,
        recv,
        json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2025-06-18",
                "capabilities": {},
                "clientInfo": { "name": "lease-test", "version": "1.0" }
            }
        }),
    )
    .await;
    assert!(init.get("result").is_some(), "initialize failed: {init}");
    let notif = serde_json::to_vec(&json!({
        "jsonrpc": "2.0",
        "method": "notifications/initialized"
    }))
    .unwrap();
    bounded("rcp initialized", write_frame(send, &notif))
        .await
        .expect("write initialized");
}

async fn direct_http_post(
    addr: SocketAddr,
    token: &str,
    session_id: Option<&str>,
    extra_headers: &[(&str, &str)],
    body: Value,
) -> (Option<String>, Value) {
    let stream = TcpStream::connect(addr).await.expect("tcp connect");
    let (mut sender, conn) = hyper::client::conn::http1::handshake(TokioIo::new(stream))
        .await
        .expect("http handshake");
    tokio::spawn(async move {
        let _ = conn.await;
    });
    let mut b = Request::builder()
        .method(Method::POST)
        .uri("/mcp")
        .header(HOST, addr.to_string())
        .header(AUTHORIZATION, format!("Bearer {token}"))
        .header(ACCEPT, "application/json, text/event-stream")
        .header(CONTENT_TYPE, "application/json");
    if let Some(sid) = session_id {
        b = b.header("mcp-session-id", sid);
    }
    for (k, v) in extra_headers {
        b = b.header(*k, *v);
    }
    let req = b
        .body(Full::new(Bytes::from(serde_json::to_vec(&body).unwrap())))
        .unwrap();
    let resp = sender.send_request(req).await.expect("send request");
    let sid = resp
        .headers()
        .get("mcp-session-id")
        .and_then(|v| v.to_str().ok())
        .map(str::to_string);
    let raw = resp.into_body().collect().await.unwrap().to_bytes();
    let text = String::from_utf8(raw.to_vec()).unwrap();
    let json_line = text
        .lines()
        .find_map(|l| {
            l.strip_prefix("data:")
                .map(str::trim)
                .filter(|s| !s.is_empty())
        })
        .unwrap_or(text.trim());
    let parsed: Value = serde_json::from_str(json_line).unwrap_or_else(|_| json!({ "raw": text }));
    (sid, parsed)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn rcp_forwarding_enforces_control_lease_forwards_headers_and_rejects_stale_tokens() {
    let dir = tempfile::tempdir().unwrap();
    let receipts_path = dir.path().join("rcpd_receipts.log");
    let token_path = dir.path().join("rcp.token");
    std::fs::write(&token_path, format!("CERULION_RCP_TOKEN={RCP_TOKEN}\n")).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&token_path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }

    let tag = format!(
        "lease_rcp_{}_{}",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    );
    let mgr = TransportManager::init_for_test(
        TransportConfig {
            node_name: tag.clone(),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("transport");
    let calls_topic = format!("/{tag}/calls");
    let results_topic = format!("/{tag}/results");

    let stop_graph = Arc::new(AtomicBool::new(false));
    let graph_thread = spawn_graph_responder(
        mgr.clone(),
        calls_topic.clone(),
        results_topic.clone(),
        stop_graph.clone(),
    );

    let latch = Arc::new(AtomicBool::new(false));
    let journal = Journal::spawn(
        mgr.clone(),
        JournalConfig {
            calls_topic,
            results_topic,
        },
        Vec::new(),
        latch.clone(),
    )
    .expect("journal");
    let lock = ReceiptLock::acquire(&receipts_path).expect("receipt lock");
    let tools = vec![
        ToolSpec {
            name: "move_arm".to_string(),
            description: "Move arm".to_string(),
            safety_class: SafetyClass::Reversible,
            timeout_ms: 5_000,
            input_schema: json!({
                "type": "object",
                "properties": {},
                "additionalProperties": false
            }),
        },
        ToolSpec {
            name: "read_pose".to_string(),
            description: "Read pose".to_string(),
            safety_class: SafetyClass::Read,
            timeout_ms: 5_000,
            input_schema: json!({
                "type": "object",
                "properties": {},
                "additionalProperties": false
            }),
        },
    ];
    let tool_host =
        Arc::new(ToolHost::open(tools, journal, latch, &receipts_path, lock).expect("tool host"));
    let feed = GraphSource::new(
        mgr,
        RobotIdentity {
            robot: tag,
            nodes: Vec::new(),
        },
    )
    .feed();
    let http_feed = feed.clone();
    let http_host = tool_host.clone();
    let http = HttpServer::bind_serving(
        SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
        BearerToken::from_env_value(Some(RCP_TOKEN.into())).expect("token"),
        move || RcpServer::with_tools(http_feed.clone(), http_host.clone(), Vec::new()),
    )
    .await
    .expect("rcpd http bind");
    let rcpd_addr = http.local_addr().expect("rcpd local addr");
    let (stop_http, stop_http_rx) = oneshot::channel::<()>();
    tokio::spawn(http.serve(async move {
        let _ = stop_http_rx.await;
    }));

    let robot_seed = 62;
    let (store, index, desks) = build_trust(robot_seed);
    let clock = RemotedClock::fixed(T_NOW);
    let mono = MonotonicClock::fixed(10_000_000_000);
    let shared = SharedTrust::new_with_clock(store, index, MAC_KEY.to_vec(), clock.clone());
    let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(5_000_000_000))))
        .with_clock(clock.clone())
        .with_monotonic_clock(mono.clone());

    let plane = Arc::new(RcpPlane::new(
        RcpLink {
            addr: rcpd_addr,
            token_file: token_path,
            limits: RcpLimits::default(),
        },
        shared,
        lease.clone(),
    ));

    let robot_ep = disabled_endpoint(robot_seed).await;
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());
    let accept_plane = plane.clone();
    let accept_ep = robot_ep.clone();
    let accept_task = tokio::spawn(async move {
        while let Ok(Some(accepted)) = cerulion_link::accept_one(&accept_ep).await {
            let key = *accepted.remote_id.as_bytes();
            let p = accept_plane.clone();
            tokio::spawn(serve_rcp_connection(accepted.connection, key, p));
        }
    });

    let owner = disabled_endpoint(desks.owner_seed).await;
    let op_a = disabled_endpoint(desks.op_a_seed).await;
    let op_b = disabled_endpoint(desks.op_b_seed).await;
    let op_a_id = hex::encode(op_a.id().as_bytes());
    let op_b_id = hex::encode(op_b.id().as_bytes());
    let owner_id = hex::encode(owner.id().as_bytes());

    // Operator A acquires control lease -> lease-1, token 1.
    lease.lock().unwrap().acquire_with_ttl(
        &op_a_id,
        LeaseRole::Operator,
        mono.now_ns(),
        Some(10_000_000_000),
        false,
    );

    // Open RCP sessions for Op A, Op B, and Owner.
    let conn_a = bounded("dial a", dial(&op_a, robot_addr.clone(), alpn::RCP))
        .await
        .unwrap();
    let (mut send_a, mut recv_a) = bounded("stream a", open_frame_stream(&conn_a))
        .await
        .unwrap();
    rcp_init(&mut send_a, &mut recv_a).await;

    let conn_b = bounded("dial b", dial(&op_b, robot_addr.clone(), alpn::RCP))
        .await
        .unwrap();
    let (mut send_b, mut recv_b) = bounded("stream b", open_frame_stream(&conn_b))
        .await
        .unwrap();
    rcp_init(&mut send_b, &mut recv_b).await;

    let conn_o = bounded("dial owner", dial(&owner, robot_addr.clone(), alpn::RCP))
        .await
        .unwrap();
    let (mut send_o, mut recv_o) = bounded("stream owner", open_frame_stream(&conn_o))
        .await
        .unwrap();
    rcp_init(&mut send_o, &mut recv_o).await;

    // 1. Operator A (lease holder) calls mutating tool -> forwarded with headers, succeeds!
    let res_a = rcp_round_trip(
        &mut send_a,
        &mut recv_a,
        json!({
            "jsonrpc": "2.0",
            "id": 10,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(
        res_a["result"]["isError"],
        json!(false),
        "op A call: {res_a}"
    );
    assert_eq!(tool_host.max_fencing_token(), 1);

    // 2. Operator B (non-holder) calling mutating tool -> forwarded with
    //    x-cerulion-lease-blocked and refused by ToolHost with lease_held naming A!
    let res_b_act = rcp_round_trip(
        &mut send_b,
        &mut recv_b,
        json!({
            "jsonrpc": "2.0",
            "id": 20,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(res_b_act["result"]["isError"], json!(true), "{res_b_act}");
    let err_msg = res_b_act["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or("");
    assert!(err_msg.contains("lease_held"), "{res_b_act}");
    assert!(err_msg.contains(&op_a_id), "{res_b_act}");

    // 3. Operator B calling Observe (`tools/list`) AND read-only manifest tool
    //    (`read_pose`) -> BOTH SUCCEED while A holds the control lease!
    let res_b_obs = rcp_round_trip(
        &mut send_b,
        &mut recv_b,
        json!({
            "jsonrpc": "2.0",
            "id": 21,
            "method": "tools/list"
        }),
    )
    .await;
    assert!(
        res_b_obs.get("result").is_some(),
        "op B Observe must succeed while A holds lease: {res_b_obs}"
    );

    let res_b_read = rcp_round_trip(
        &mut send_b,
        &mut recv_b,
        json!({
            "jsonrpc": "2.0",
            "id": 22,
            "method": "tools/call",
            "params": { "name": "read_pose", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(
        res_b_read["result"]["isError"],
        json!(false),
        "non-holder read-only manifest tool must succeed: {res_b_read}"
    );
    assert!(
        res_b_read["result"]["content"][0]["text"]
            .as_str()
            .unwrap_or("")
            .contains("read_pose"),
        "{res_b_read}"
    );

    // 4. Hold Op A's next call after connect, preempt as Owner (token 2), then
    //    release -> SendCheck rebuilds headers as Blocked(lease_held:<owner>),
    //    so ToolHost refuses move_arm with lease_held naming Owner!
    let hold = plane.hold_after_connect_for_test(json!(11));
    let bytes_11 = serde_json::to_vec(&json!({
        "jsonrpc": "2.0",
        "id": 11,
        "method": "tools/call",
        "params": { "name": "move_arm", "arguments": {} }
    }))
    .unwrap();
    bounded("send 11", write_frame(&mut send_a, &bytes_11))
        .await
        .unwrap();
    bounded("wait connected 11", hold.connected()).await;

    // Owner preempts -> token bumps to 2!
    lease.lock().unwrap().acquire_with_ttl(
        &owner_id,
        LeaseRole::Supervisor,
        mono.now_ns(),
        Some(10_000_000_000),
        true,
    );
    hold.release();

    let reply_11: Value = serde_json::from_slice(
        &bounded("read 11", read_frame(&mut recv_a, MAX_RESPONSE_MESSAGE))
            .await
            .unwrap(),
    )
    .unwrap();
    assert_eq!(reply_11["result"]["isError"], json!(true), "{reply_11}");
    let reply_11_text = reply_11["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or("");
    assert!(
        reply_11_text.contains("lease_held") && reply_11_text.contains(&owner_id),
        "preempted in-flight call must be blocked naming owner: {reply_11}"
    );

    // 5. Owner calls move_arm over RCP -> forwarded with token 2, advances rcpd high-water to 2!
    let res_owner = rcp_round_trip(
        &mut send_o,
        &mut recv_o,
        json!({
            "jsonrpc": "2.0",
            "id": 30,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(
        res_owner["result"]["isError"],
        json!(false),
        "owner call: {res_owner}"
    );
    assert_eq!(tool_host.max_fencing_token(), 2);

    // 6. Direct HTTP request to rcpd carrying stale fencing token 1 is rejected
    //    by rcpd itself with stale_fencing_token and receipted Denied.
    let (sid, _) = direct_http_post(
        rcpd_addr,
        RCP_TOKEN,
        None,
        &[],
        json!({
            "jsonrpc": "2.0",
            "id": 100,
            "method": "initialize",
            "params": {
                "protocolVersion": "2025-06-18",
                "capabilities": {},
                "clientInfo": { "name": "direct-stale", "version": "1.0" }
            }
        }),
    )
    .await;
    let sid = sid.expect("mcp-session-id");
    let (_, stale_resp) = direct_http_post(
        rcpd_addr,
        RCP_TOKEN,
        Some(&sid),
        &[(LEASE_ID_HEADER, "lease-1"), (FENCING_TOKEN_HEADER, "1")],
        json!({
            "jsonrpc": "2.0",
            "id": 101,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(stale_resp["result"]["isError"], json!(true), "{stale_resp}");
    let stale_text = stale_resp["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or("");
    assert!(
        stale_text.contains("stale_fencing_token"),
        "rcpd must reject stale fencing token: {stale_resp}"
    );

    // 7. Owner RELEASES lease -> lease-free mutating call from Op B over RCP
    //    carries x-cerulion-lease-clear-gen: 2 and SUCCEEDS against the SAME ToolHost!
    lease.lock().unwrap().release(&owner_id).unwrap();
    let res_after_release = rcp_round_trip(
        &mut send_b,
        &mut recv_b,
        json!({
            "jsonrpc": "2.0",
            "id": 23,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(
        res_after_release["result"]["isError"],
        json!(false),
        "lease-free mutating call after release must succeed: {res_after_release}"
    );

    // 8. Op B acquires lease (token 3), runs move_arm, then lease EXPIRES ->
    //    lease-free mutating call from Op A SUCCEEDS against the SAME ToolHost!
    lease.lock().unwrap().acquire_with_ttl(
        &op_b_id,
        LeaseRole::Operator,
        mono.now_ns(),
        Some(5_000_000_000),
        false,
    );
    let res_b_tok3 = rcp_round_trip(
        &mut send_b,
        &mut recv_b,
        json!({
            "jsonrpc": "2.0",
            "id": 24,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(
        res_b_tok3["result"]["isError"],
        json!(false),
        "{res_b_tok3}"
    );
    assert_eq!(tool_host.max_fencing_token(), 3);

    mono.advance(5_000_000_001);
    let res_after_expiry = rcp_round_trip(
        &mut send_a,
        &mut recv_a,
        json!({
            "jsonrpc": "2.0",
            "id": 12,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(
        res_after_expiry["result"]["isError"],
        json!(false),
        "lease-free mutating call after TTL expiry must succeed: {res_after_expiry}"
    );

    // 9. Call admitted while unleased (Clear(3)), held after connect while SAME device (Op A)
    //    acquires lease (token 4) -> SendCheck detects the lease change and marks the stale
    //    queued call Blocked(lease_changed), so ToolHost refuses move_arm while still allowing
    //    read-only read_pose!
    let hold_13 = plane.hold_after_connect_for_test(json!(13));
    let bytes_13 = serde_json::to_vec(&json!({
        "jsonrpc": "2.0",
        "id": 13,
        "method": "tools/call",
        "params": { "name": "move_arm", "arguments": {} }
    }))
    .unwrap();
    bounded("send 13", write_frame(&mut send_a, &bytes_13))
        .await
        .unwrap();
    bounded("wait connected 13", hold_13.connected()).await;

    lease.lock().unwrap().acquire_with_ttl(
        &op_a_id,
        LeaseRole::Operator,
        mono.now_ns(),
        Some(5_000_000_000),
        false,
    );
    hold_13.release();

    let reply_13: Value = serde_json::from_slice(
        &bounded("read 13", read_frame(&mut recv_a, MAX_RESPONSE_MESSAGE))
            .await
            .unwrap(),
    )
    .unwrap();
    assert_eq!(
        reply_13["result"]["isError"],
        json!(true),
        "queued unleased mutation must be refused when lease state changed: {reply_13}"
    );
    let reply_13_text = reply_13["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or("");
    assert!(
        reply_13_text.contains("stale_fencing_token") && reply_13_text.contains("lease_changed"),
        "expected stale_fencing_token/lease_changed, got: {reply_13}"
    );
    assert_eq!(tool_host.max_fencing_token(), 3);

    // 10. Queued calls admitted under active lease 4 when lease 4 is RELEASED before send:
    //     mutating move_arm is refused with lease_expired (never downgraded to Clear(4)),
    //     while read-only read_pose still succeeds!
    let hold_14 = plane.hold_after_connect_for_test(json!(14));
    let bytes_14 = serde_json::to_vec(&json!({
        "jsonrpc": "2.0",
        "id": 14,
        "method": "tools/call",
        "params": { "name": "move_arm", "arguments": {} }
    }))
    .unwrap();
    bounded("send 14", write_frame(&mut send_a, &bytes_14))
        .await
        .unwrap();
    bounded("wait connected 14", hold_14.connected()).await;

    let hold_15 = plane.hold_after_connect_for_test(json!(15));
    let bytes_15 = serde_json::to_vec(&json!({
        "jsonrpc": "2.0",
        "id": 15,
        "method": "tools/call",
        "params": { "name": "read_pose", "arguments": {} }
    }))
    .unwrap();
    bounded("send 15", write_frame(&mut send_a, &bytes_15))
        .await
        .unwrap();
    bounded("wait connected 15", hold_15.connected()).await;

    lease.lock().unwrap().release(&op_a_id).unwrap();
    hold_14.release();
    hold_15.release();

    let mut replies_14_15 = Vec::new();
    for _ in 0..2 {
        let frame: Value = serde_json::from_slice(
            &bounded("read 14/15", read_frame(&mut recv_a, MAX_RESPONSE_MESSAGE))
                .await
                .unwrap(),
        )
        .unwrap();
        replies_14_15.push(frame);
    }
    let reply_14 = replies_14_15
        .iter()
        .find(|v| v["id"] == json!(14))
        .expect("reply 14");
    assert_eq!(
        reply_14["result"]["isError"],
        json!(true),
        "queued mutation whose lease was released must be blocked: {reply_14}"
    );
    assert!(
        reply_14["result"]["content"][0]["text"]
            .as_str()
            .unwrap_or("")
            .contains("lease_expired"),
        "expected lease_expired for released lease: {reply_14}"
    );
    let reply_15 = replies_14_15
        .iter()
        .find(|v| v["id"] == json!(15))
        .expect("reply 15");
    assert_eq!(
        reply_15["result"]["isError"],
        json!(false),
        "queued read-only tool must still succeed after lease release: {reply_15}"
    );

    // 11. Queued calls admitted under active lease 5 when SAME device releases 5 and
    //     acquires lease 6 before send: queued move_arm must NOT inherit token 6 (refused
    //     with lease_expired), while queued read_pose still succeeds and a fresh move_arm
    //     under token 6 advances high-water to 6!
    lease.lock().unwrap().acquire_with_ttl(
        &op_a_id,
        LeaseRole::Operator,
        mono.now_ns(),
        Some(5_000_000_000),
        false,
    );
    let res_tok5 = rcp_round_trip(
        &mut send_a,
        &mut recv_a,
        json!({
            "jsonrpc": "2.0",
            "id": 16,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(res_tok5["result"]["isError"], json!(false), "{res_tok5}");
    assert_eq!(tool_host.max_fencing_token(), 5);

    let hold_17 = plane.hold_after_connect_for_test(json!(17));
    let bytes_17 = serde_json::to_vec(&json!({
        "jsonrpc": "2.0",
        "id": 17,
        "method": "tools/call",
        "params": { "name": "move_arm", "arguments": {} }
    }))
    .unwrap();
    bounded("send 17", write_frame(&mut send_a, &bytes_17))
        .await
        .unwrap();
    bounded("wait connected 17", hold_17.connected()).await;

    let hold_18 = plane.hold_after_connect_for_test(json!(18));
    let bytes_18 = serde_json::to_vec(&json!({
        "jsonrpc": "2.0",
        "id": 18,
        "method": "tools/call",
        "params": { "name": "read_pose", "arguments": {} }
    }))
    .unwrap();
    bounded("send 18", write_frame(&mut send_a, &bytes_18))
        .await
        .unwrap();
    bounded("wait connected 18", hold_18.connected()).await;

    // Same device releases lease 5 and acquires lease 6.
    lease.lock().unwrap().release(&op_a_id).unwrap();
    lease.lock().unwrap().acquire_with_ttl(
        &op_a_id,
        LeaseRole::Operator,
        mono.now_ns(),
        Some(5_000_000_000),
        false,
    );
    hold_17.release();
    hold_18.release();

    let mut replies_17_18 = Vec::new();
    for _ in 0..2 {
        let frame: Value = serde_json::from_slice(
            &bounded("read 17/18", read_frame(&mut recv_a, MAX_RESPONSE_MESSAGE))
                .await
                .unwrap(),
        )
        .unwrap();
        replies_17_18.push(frame);
    }
    let reply_17 = replies_17_18
        .iter()
        .find(|v| v["id"] == json!(17))
        .expect("reply 17");
    assert_eq!(
        reply_17["result"]["isError"],
        json!(true),
        "queued mutation admitted under lease 5 must not inherit lease 6: {reply_17}"
    );
    assert!(
        reply_17["result"]["content"][0]["text"]
            .as_str()
            .unwrap_or("")
            .contains("lease_expired"),
        "expected lease_expired when token changed 5 -> 6: {reply_17}"
    );
    assert_eq!(tool_host.max_fencing_token(), 5);
    let reply_18 = replies_17_18
        .iter()
        .find(|v| v["id"] == json!(18))
        .expect("reply 18");
    assert_eq!(
        reply_18["result"]["isError"],
        json!(false),
        "queued read-only tool must still succeed when token changed 5 -> 6: {reply_18}"
    );

    let res_tok6 = rcp_round_trip(
        &mut send_a,
        &mut recv_a,
        json!({
            "jsonrpc": "2.0",
            "id": 19,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(res_tok6["result"]["isError"], json!(false), "{res_tok6}");
    assert_eq!(tool_host.max_fencing_token(), 6);

    // 12. Verify rcpd audit log chain integrity and fencing_token entries!
    let entries = read_all(&receipts_path).expect("read rcpd receipts");
    for tok in [1u64, 2, 3, 5, 6] {
        assert!(
            entries.iter().any(|r| {
                r.verb == "move_arm"
                    && r.outcome == ReceiptOutcome::Intent
                    && r.fencing_token == Some(tok)
            }),
            "missing Intent receipt for fencing_token {tok}"
        );
    }
    assert!(entries.iter().any(|r| {
        r.verb == "move_arm" && r.outcome == ReceiptOutcome::Denied && r.fencing_token == Some(1)
    }));
    cerulion_rcpd::audit::verify_log(&receipts_path).expect("rcpd audit chain verifies");

    drop(conn_a);
    drop(conn_b);
    drop(conn_o);
    robot_ep.close().await;
    accept_task.abort();
    let _ = stop_http.send(());
    stop_graph.store(true, Ordering::Relaxed);
    graph_thread.join().unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn restarting_remoted_preserves_monotonic_fencing_token_against_running_rcpd() {
    let dir = tempfile::tempdir().unwrap();
    let receipts_path = dir.path().join("restart_rcpd_receipts.log");
    let token_path = dir.path().join("rcp.token");
    let latch_path = dir.path().join("estop.latch");
    std::fs::write(&token_path, format!("CERULION_RCP_TOKEN={RCP_TOKEN}\n")).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&token_path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }

    let tag = format!(
        "lease_restart_{}_{}",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    );
    let mgr = TransportManager::init_for_test(
        TransportConfig {
            node_name: tag.clone(),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("transport");
    let calls_topic = format!("/{tag}/calls");
    let results_topic = format!("/{tag}/results");

    let stop_graph = Arc::new(AtomicBool::new(false));
    let graph_thread = spawn_graph_responder(
        mgr.clone(),
        calls_topic.clone(),
        results_topic.clone(),
        stop_graph.clone(),
    );

    let latch = Arc::new(AtomicBool::new(false));
    let journal = Journal::spawn(
        mgr.clone(),
        JournalConfig {
            calls_topic,
            results_topic,
        },
        Vec::new(),
        latch.clone(),
    )
    .expect("journal");
    let lock = ReceiptLock::acquire(&receipts_path).expect("receipt lock");
    let tools = vec![ToolSpec {
        name: "move_arm".to_string(),
        description: "Move arm".to_string(),
        safety_class: SafetyClass::Reversible,
        timeout_ms: 5_000,
        input_schema: json!({
            "type": "object",
            "properties": {},
            "additionalProperties": false
        }),
    }];
    let tool_host =
        Arc::new(ToolHost::open(tools, journal, latch, &receipts_path, lock).expect("tool host"));
    let feed = GraphSource::new(
        mgr,
        RobotIdentity {
            robot: tag,
            nodes: Vec::new(),
        },
    )
    .feed();
    let http = HttpServer::bind_serving(
        SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
        BearerToken::from_env_value(Some(RCP_TOKEN.into())).expect("token"),
        {
            let (feed, host) = (feed.clone(), tool_host.clone());
            move || RcpServer::with_tools(feed.clone(), host.clone(), Vec::new())
        },
    )
    .await
    .expect("rcpd http bind");
    let rcpd_addr = http.local_addr().expect("rcpd local addr");
    let (stop_http, stop_http_rx) = oneshot::channel::<()>();
    tokio::spawn(http.serve(async move {
        let _ = stop_http_rx.await;
    }));

    // Instance 1 of remoted: acquire token 1, preempt to token 2, run move_arm on rcpd.
    let (store1, index1, desks) = build_trust(63);
    let clock = RemotedClock::fixed(T_NOW);
    let shared1 = SharedTrust::new_with_clock(store1, index1, MAC_KEY.to_vec(), clock.clone());
    let lease1 = EstopLease::open(
        Arc::new(Mutex::new(ControlLease::new(5_000_000_000))),
        latch_path.clone(),
        clock.clone(),
    );
    let op_a = disabled_endpoint(desks.op_a_seed).await;
    let owner = disabled_endpoint(desks.owner_seed).await;
    let op_a_id = hex::encode(op_a.id().as_bytes());
    let owner_id = hex::encode(owner.id().as_bytes());

    let (out1, _, _) = lease1
        .acquire_control_lease(&op_a_id, LeaseRole::Operator, 5_000_000_000, false)
        .unwrap();
    assert!(matches!(
        out1,
        cerud::lease::AcquireOutcome::Granted {
            fencing_token: 1,
            ..
        }
    ));
    let (out2, _, _) = lease1
        .acquire_control_lease(&owner_id, LeaseRole::Supervisor, 5_000_000_000, true)
        .unwrap();
    assert!(matches!(
        out2,
        cerud::lease::AcquireOutcome::Stolen {
            fencing_token: 2,
            ..
        }
    ));

    let plane1 = Arc::new(RcpPlane::new(
        RcpLink {
            addr: rcpd_addr,
            token_file: token_path.clone(),
            limits: RcpLimits::default(),
        },
        shared1,
        lease1,
    ));
    let ep1 = disabled_endpoint(63).await;
    let addr1 = loopback_addr(ep1.id(), &ep1.bound_sockets());
    let accept1 = tokio::spawn({
        let (ep, plane) = (ep1.clone(), plane1.clone());
        async move {
            while let Ok(Some(accepted)) = cerulion_link::accept_one(&ep).await {
                let key = *accepted.remote_id.as_bytes();
                tokio::spawn(serve_rcp_connection(
                    accepted.connection,
                    key,
                    plane.clone(),
                ));
            }
        }
    });
    let conn1 = bounded("dial owner 1", dial(&owner, addr1, alpn::RCP))
        .await
        .unwrap();
    let (mut s1, mut r1) = bounded("stream 1", open_frame_stream(&conn1))
        .await
        .unwrap();
    rcp_init(&mut s1, &mut r1).await;
    let resp1 = rcp_round_trip(
        &mut s1,
        &mut r1,
        json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(resp1["result"]["isError"], json!(false), "{resp1}");
    assert_eq!(tool_host.max_fencing_token(), 2);
    drop(conn1);
    ep1.close().await;
    accept1.abort();

    // Instance 2 of remoted (simulating remoted restart alone while SAME rcpd stays up):
    // reloads lease.fencing (2) and mints token 3 on the very first acquire!
    let (store2, index2, _) = build_trust(64);
    let shared2 = SharedTrust::new_with_clock(store2, index2, MAC_KEY.to_vec(), clock.clone());
    let lease2 = EstopLease::open(
        Arc::new(Mutex::new(ControlLease::new(5_000_000_000))),
        latch_path,
        clock,
    );
    let (out3, _, _) = lease2
        .acquire_control_lease(&op_a_id, LeaseRole::Operator, 5_000_000_000, false)
        .unwrap();
    assert_eq!(
        out3,
        cerud::lease::AcquireOutcome::Granted {
            lease_id: "lease-3".to_string(),
            fencing_token: 3,
        }
    );

    let plane2 = Arc::new(RcpPlane::new(
        RcpLink {
            addr: rcpd_addr,
            token_file: token_path,
            limits: RcpLimits::default(),
        },
        shared2,
        lease2,
    ));
    let ep2 = disabled_endpoint(64).await;
    let addr2 = loopback_addr(ep2.id(), &ep2.bound_sockets());
    let accept2 = tokio::spawn({
        let (ep, plane) = (ep2.clone(), plane2.clone());
        async move {
            while let Ok(Some(accepted)) = cerulion_link::accept_one(&ep).await {
                let key = *accepted.remote_id.as_bytes();
                tokio::spawn(serve_rcp_connection(
                    accepted.connection,
                    key,
                    plane.clone(),
                ));
            }
        }
    });
    let conn2 = bounded("dial op_a 2", dial(&op_a, addr2, alpn::RCP))
        .await
        .unwrap();
    let (mut s2, mut r2) = bounded("stream 2", open_frame_stream(&conn2))
        .await
        .unwrap();
    rcp_init(&mut s2, &mut r2).await;
    let resp2 = rcp_round_trip(
        &mut s2,
        &mut r2,
        json!({
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": { "name": "move_arm", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(
        resp2["result"]["isError"],
        json!(false),
        "first mutating call after remoted restart must succeed: {resp2}"
    );
    assert_eq!(tool_host.max_fencing_token(), 3);

    drop(conn2);
    ep2.close().await;
    accept2.abort();
    let _ = stop_http.send(());
    stop_graph.store(true, Ordering::Relaxed);
    graph_thread.join().unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn queued_rcp_mutation_expires_behind_slow_call_before_intent() {
    let dir = tempfile::tempdir().unwrap();
    let receipts_path = dir.path().join("queued_rcpd_receipts.log");

    let tag = format!(
        "lease_queue_{}_{}",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    );
    let mgr = TransportManager::init_for_test(
        TransportConfig {
            node_name: tag.clone(),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("transport");
    let calls_topic = format!("/{tag}/calls");
    let results_topic = format!("/{tag}/results");

    let stop_graph = Arc::new(AtomicBool::new(false));
    let seen_second = Arc::new(AtomicBool::new(false));
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let (slow_entered_tx, slow_entered_rx) = oneshot::channel::<()>();
    let (release_slow_tx, release_slow_rx) = std::sync::mpsc::channel::<()>();
    let graph_thread = {
        let (mgr, calls_topic, results_topic, stop, seen_second) = (
            mgr.clone(),
            calls_topic.clone(),
            results_topic.clone(),
            stop_graph.clone(),
            seen_second.clone(),
        );
        std::thread::spawn(move || {
            let sub = mgr.create_subscriber(&calls_topic).expect("calls sub");
            let mut pub_res = mgr
                .create_publisher_simple(&results_topic, MaxSliceLen::const_new(4096))
                .expect("results pub");
            let mut slow_entered_tx = Some(slow_entered_tx);
            ready_tx.send(()).unwrap();
            while !stop.load(Ordering::Relaxed) {
                let mut handled = false;
                let _ = sub.try_receive(|msg| {
                    let text = RosString::build_reader(msg.payload())
                        .data()
                        .expect("utf8")
                        .to_owned();
                    let call: Value = serde_json::from_str(&text).expect("call json");
                    let call_id = call["call_id"].as_u64().expect("call_id");
                    let tool = call["tool"].as_str().unwrap_or("");
                    if tool == "slow_move" {
                        if let Some(tx) = slow_entered_tx.take() {
                            let _ = tx.send(());
                        }
                        let _ = release_slow_rx.recv();
                    } else if tool == "move_arm" {
                        seen_second.store(true, Ordering::SeqCst);
                    }
                    let reply = json!({
                        "call_id": call_id,
                        "ok": true,
                        "result": { "ran": tool }
                    })
                    .to_string();
                    let mut proxy = pub_res.loan_proxy::<RosString>().expect("loan");
                    proxy.set_data(&reply).expect("write result");
                    handled = true;
                });
                if !handled {
                    std::thread::yield_now();
                }
            }
        })
    };
    ready_rx.recv().unwrap();

    let latch = Arc::new(AtomicBool::new(false));
    let journal = Journal::spawn(
        mgr.clone(),
        JournalConfig {
            calls_topic,
            results_topic,
        },
        Vec::new(),
        latch.clone(),
    )
    .expect("journal");
    let lock = ReceiptLock::acquire(&receipts_path).expect("receipt lock");
    let tools = vec![
        ToolSpec {
            name: "slow_move".to_string(),
            description: "Slow move".to_string(),
            safety_class: SafetyClass::Reversible,
            timeout_ms: 5_000,
            input_schema: json!({
                "type": "object",
                "properties": {},
                "additionalProperties": false
            }),
        },
        ToolSpec {
            name: "move_arm".to_string(),
            description: "Move arm".to_string(),
            safety_class: SafetyClass::Reversible,
            timeout_ms: 5_000,
            input_schema: json!({
                "type": "object",
                "properties": {},
                "additionalProperties": false
            }),
        },
    ];
    let lease_clock = Arc::new(AtomicU64::new(10_000_000_000));
    let (queued_tx, queued_rx) = oneshot::channel::<()>();
    let queued_slot = Arc::new(Mutex::new(Some(queued_tx)));
    let tool_host = Arc::new(
        ToolHost::open(tools, journal, latch, &receipts_path, lock)
            .expect("tool host")
            .with_lease_clock_for_test(lease_clock.clone())
            .with_on_call_lock_wait_for_test({
                let queued_slot = queued_slot.clone();
                move |tool_name| {
                    if tool_name == "move_arm" {
                        if let Some(tx) = queued_slot.lock().unwrap().take() {
                            let _ = tx.send(());
                        }
                    }
                }
            }),
    );
    let feed = GraphSource::new(
        mgr,
        RobotIdentity {
            robot: tag,
            nodes: Vec::new(),
        },
    )
    .feed();
    let http = HttpServer::bind_serving(
        SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
        BearerToken::from_env_value(Some(RCP_TOKEN.into())).expect("token"),
        {
            let (feed, host) = (feed.clone(), tool_host.clone());
            move || RcpServer::with_tools(feed.clone(), host.clone(), Vec::new())
        },
    )
    .await
    .expect("rcpd http bind");
    let rcpd_addr = http.local_addr().expect("rcpd local addr");
    let (stop_http, stop_http_rx) = oneshot::channel::<()>();
    tokio::spawn(http.serve(async move {
        let _ = stop_http_rx.await;
    }));

    let (sid, _) = direct_http_post(
        rcpd_addr,
        RCP_TOKEN,
        None,
        &[],
        json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2025-06-18",
                "capabilities": {},
                "clientInfo": { "name": "queue-ttl", "version": "1.0" }
            }
        }),
    )
    .await;
    let sid = sid.expect("mcp-session-id");

    // 1. Start slow_move and wait deterministically until it holds call_lock and reaches the graph.
    let slow_task = tokio::spawn({
        let sid = sid.clone();
        async move {
            direct_http_post(
                rcpd_addr,
                RCP_TOKEN,
                Some(&sid),
                &[
                    (LEASE_ID_HEADER, "lease-1"),
                    (FENCING_TOKEN_HEADER, "1"),
                    (LEASE_REMAINING_MS_HEADER, "5000"),
                ],
                json!({
                    "jsonrpc": "2.0",
                    "id": 2,
                    "method": "tools/call",
                    "params": { "name": "slow_move", "arguments": {} }
                }),
            )
            .await
        }
    });
    bounded("slow_move reaches graph", slow_entered_rx)
        .await
        .expect("slow_move entered");

    // 2. Queue move_arm with remaining_ms=50 and wait until it stamps arrival and enters call_lock wait.
    let queued_task = tokio::spawn({
        let sid = sid.clone();
        async move {
            direct_http_post(
                rcpd_addr,
                RCP_TOKEN,
                Some(&sid),
                &[
                    (LEASE_ID_HEADER, "lease-1"),
                    (FENCING_TOKEN_HEADER, "1"),
                    (LEASE_REMAINING_MS_HEADER, "50"),
                ],
                json!({
                    "jsonrpc": "2.0",
                    "id": 3,
                    "method": "tools/call",
                    "params": { "name": "move_arm", "arguments": {} }
                }),
            )
            .await
        }
    });
    bounded("move_arm queues on call_lock", queued_rx)
        .await
        .expect("move_arm queued");

    // 3. Advance the deterministic lease clock past 50ms and release slow_move.
    lease_clock.fetch_add(50_000_001, Ordering::SeqCst);
    release_slow_tx.send(()).expect("release slow_move");

    let (_, slow_resp) = bounded("slow_move finishes", slow_task).await.unwrap();
    let (_, queued_resp) = bounded("queued move_arm finishes", queued_task)
        .await
        .unwrap();
    assert_eq!(slow_resp["result"]["isError"], json!(false), "{slow_resp}");
    assert_eq!(
        queued_resp["result"]["isError"],
        json!(true),
        "queued call past remaining_ms must fail: {queued_resp}"
    );
    let queued_text = queued_resp["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or("");
    assert!(
        queued_text.contains("lease_expired"),
        "expected lease_expired for queued call: {queued_resp}"
    );
    assert!(
        !seen_second.load(Ordering::SeqCst),
        "expired queued call must never publish to the graph"
    );

    let entries = read_all(&receipts_path).expect("read receipts");
    assert!(entries
        .iter()
        .any(|r| r.verb == "move_arm" && r.outcome == ReceiptOutcome::Denied));
    assert!(!entries
        .iter()
        .any(|r| r.verb == "move_arm" && r.outcome == ReceiptOutcome::Intent));

    let _ = stop_http.send(());
    stop_graph.store(true, Ordering::Relaxed);
    graph_thread.join().unwrap();
}

#[test]
fn wall_clock_steps_do_not_affect_lease_verbs_and_status_evicts_lapsed_holder() {
    let (store, index, desks) = build_trust(65);
    let base_wall = 10_000_000_000_000u64;
    let wall = RemotedClock::fixed(base_wall);
    let mono = MonotonicClock::fixed(10_000_000_000);
    let shared = SharedTrust::new_with_clock(store, index, MAC_KEY.to_vec(), wall.clone());
    let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(5_000_000_000))))
        .with_clock(wall.clone())
        .with_monotonic_clock(mono.clone());

    let acquire = AcquireLeaseVerb::new(lease.clone(), shared, wall.clone());
    let renew = RenewLeaseVerb::new(lease.clone(), wall.clone());
    let status = LeaseStatusVerb::new(lease.clone(), wall.clone());

    let op_a_id = hex::encode(pk(&sk(desks.op_a_seed)).0);
    let op_a = CallerIdentity::verified(&op_a_id);

    let granted = acquire
        .execute_with_caller(&op_a, &json!({ "ttl_ms": 5_000 }))
        .expect("acquire");
    assert_eq!(granted["fencing_token"], json!(1));

    // Step wall clock forward +1 hour and backward -1 hour without moving monotonic clock.
    wall.set(base_wall + 3_600_000_000_000);
    let st_fwd = status.execute(&json!({})).expect("status forward");
    assert_eq!(st_fwd["held"], json!(true));
    assert_eq!(st_fwd["remaining_ms"], json!(5_000));
    let ren_fwd = renew
        .execute_with_caller(&op_a, &json!({ "fencing_token": 1 }))
        .expect("renew succeeds after forward wall step");
    assert_eq!(ren_fwd["fencing_token"], json!(1));

    wall.set(base_wall - 3_600_000_000_000);
    let st_back = status.execute(&json!({})).expect("status backward");
    assert_eq!(st_back["held"], json!(true));
    assert_eq!(st_back["remaining_ms"], json!(5_000));

    // Advance monotonic clock past TTL -> LeaseStatusVerb lazily evicts holder.
    mono.advance(5_000_000_001);
    let st_exp = status.execute(&json!({})).expect("status expired");
    assert_eq!(st_exp["held"], json!(false));
    assert!(
        lease.lock().unwrap().holder().is_none(),
        "lease-status must lazily evict lapsed holder"
    );

    // Stepping wall clock backward after expiry cannot revive the evicted lease.
    wall.set(base_wall - 7_200_000_000_000);
    let st_still_exp = status.execute(&json!({})).expect("status still expired");
    assert_eq!(st_still_exp["held"], json!(false));
}

#[test]
fn strict_require_lease_mode_refuses_unleased_act_verbs() {
    let clock = RemotedClock::fixed(T_NOW);
    let mono = MonotonicClock::fixed(10_000_000_000);
    let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(5_000_000_000))))
        .with_clock(clock)
        .with_monotonic_clock(mono.clone())
        .with_require_lease(true);
    let caller_id = hex::encode([0xAAu8; 32]);
    let caller = CallerIdentity::verified(&caller_id);

    let publish = TopicPublishVerb::new(lease.clone());
    let call = ServiceCallVerb::new(lease.clone());

    for verb in [&publish as &dyn VerbHandler, &call as &dyn VerbHandler] {
        let err = verb.execute_with_caller(&caller, &json!({})).unwrap_err();
        assert!(
            matches!(err, CerudError::Lease(ref m) if m.contains("lease_required")),
            "{}: {err}",
            verb.name()
        );
    }

    // Acquire lease -> now passes lease check and reaches usage arg validation.
    lease
        .lock()
        .unwrap()
        .acquire(&caller_id, LeaseRole::Operator, mono.now_ns());
    let err = publish
        .execute_with_caller(&caller, &json!({ "fencing_token": 1 }))
        .unwrap_err();
    assert!(
        matches!(err, CerudError::Verb(ref m) if m.contains("missing string argument")),
        "expected arg usage error after passing lease check, got: {err}"
    );

    // Release lease -> supplying old fencing_token=1 fails with stale_fencing_token.
    lease.lock().unwrap().release(&caller_id).unwrap();
    let err = publish
        .execute_with_caller(&caller, &json!({ "fencing_token": 1 }))
        .unwrap_err();
    assert!(
        matches!(err, CerudError::Lease(ref m) if m.contains("stale_fencing_token")),
        "expected stale_fencing_token after release, got: {err}"
    );
}
