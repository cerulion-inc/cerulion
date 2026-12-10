// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end persistence and authorization tests for `<data_dir>/estop.latch`
//! and the `clear-estop` ops verb across `cerulion-remoted` restarts and a real
//! local `cerulion-rcpd`.

use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use cerud::client::OpsClient;
use cerud::receipt::{read_all, ReceiptOutcome};
use cerud::CerudError;
use cerulion_core::message::ShmMessage;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{TransportConfig, TransportManager};
use cerulion_link::{
    alpn, build_endpoint, dial, direct_addr, open_frame_stream, read_frame, write_frame,
    Connection, Endpoint, EndpointAddr, EndpointConfig, EndpointId, QuicOpsStream, RecvStream,
    RelayConfig, SendStream,
};
use cerulion_pairing::format::{
    AccountId, DeviceCert, Grant, IntermediateCert, PrincipalKind, PublicKey, RobotId, Role,
    RootSet, Scope, Validity, FORMAT_VERSION,
};
use cerulion_pairing::verify::{PairingPresentation, TrustStore};
use cerulion_rcpd::http::{BearerToken, HttpServer};
use cerulion_rcpd::journal::Journal;
use cerulion_rcpd::manifest::RcpManifest;
use cerulion_rcpd::observer::GraphSource;
use cerulion_rcpd::server::RcpServer;
use cerulion_rcpd::tools::{ReceiptLock, ToolHost};
use cerulion_remoted::estop_lease::{EstopLatchRecord, ESTOP_LATCH_SCHEMA_VERSION};
use cerulion_remoted::rcp::{ESTOP_CLEAR_REFUSAL, ESTOP_ENGAGED_REFUSAL};
use cerulion_remoted::{
    serve_endpoint, DeviceAccountIndex, RemotedClock, RemotedConfig, RemotedError,
};
use ed25519_dalek::SigningKey;
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};

const STEP: Duration = Duration::from_secs(20);
const T_NOW: u64 = 1_700_000_000_000_000_000;
const ISSUED: u64 = 500_000_000_000;
const CHASSIS: &[u8] = b"persisted-estop-chassis-secret";
const MAC_KEY: &[u8] = b"persisted-estop-mac-key";
const TOKEN: &str = "persisted-estop-rcp-token";
const ROBOT_SEED: u8 = 80;
const OWNER: AccountId = AccountId([10; 32]);
const ROBOT_ID: RobotId = RobotId([5; 32]);

const OPERATOR: (u8, AccountId, Scope) = (
    81,
    AccountId([30; 32]),
    Scope {
        role: Role::OPERATOR,
        caps: Scope::CAP_TELEOP | Scope::CAP_OBSERVE,
    },
);
const VIEWER: (u8, AccountId, Scope) = (
    82,
    AccountId([20; 32]),
    Scope {
        role: Role::VIEWER,
        caps: Scope::CAP_OBSERVE,
    },
);
const CLOUD_OWNER: (u8, AccountId, Scope) = (83, OWNER, Scope::OWNER_FULL);
const UNPAIRED_SEED: u8 = 84;

const PUBLISH_ESTOP_REFUSAL: &str =
    "verb error: unavailable: the robot's e-stop is engaged, so topic-publish is refused";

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
        not_after_ns: u64::MAX / 2,
    }
}

fn intermediate_cert() -> cerulion_pairing::format::SignedIntermediateCert {
    IntermediateCert {
        version: FORMAT_VERSION,
        intermediate_key: pk(&sk(2)),
        validity: wide(),
        issued_at_ns: ISSUED,
        max_scope: Scope::OWNER_FULL,
    }
    .sign_by_roots(&[&sk(1)])
}

fn establish_with_kind(
    store: &mut TrustStore,
    seed: u8,
    account: AccountId,
    scope: Scope,
    principal_kind: PrincipalKind,
) -> PublicKey {
    let intermediate = sk(2);
    let int_pk = pk(&intermediate);
    let device_key = pk(&sk(seed));
    let device_cert = DeviceCert {
        version: FORMAT_VERSION,
        device_key,
        account,
        principal_kind,
        scope,
        validity: wide(),
        issued_at_ns: ISSUED,
        issuer_key: int_pk,
    }
    .sign(&intermediate);
    let grant = Grant {
        version: FORMAT_VERSION,
        subject: account,
        robot: ROBOT_ID,
        scope,
        principal_kind,
        delegation_depth: 0,
        validity: wide(),
        issued_at_ns: ISSUED,
        issuer: AccountId([2; 32]),
        issuer_key: int_pk,
    }
    .sign(&intermediate);
    let presentation = PairingPresentation {
        intermediate: intermediate_cert(),
        device_cert,
        grant,
        delegation: None,
    };
    store
        .verify_and_establish(
            &presentation,
            &device_key,
            T_NOW,
            Some(format!("desk-{seed}")),
        )
        .expect("fixture pairing chain verifies");
    device_key
}

fn provision_robot_state(state_root: &Path, robot_key: [u8; 32]) {
    let remoted_dir = state_root.join("remoted");
    std::fs::create_dir_all(&remoted_dir).unwrap();
    let root_set = RootSet::new(vec![pk(&sk(1))], 1).unwrap();
    let mut store = TrustStore::provision(ROBOT_ID, PublicKey(robot_key), root_set, CHASSIS, T_NOW)
        .unwrap()
        .with_path(remoted_dir.join("trust_store"));
    store
        .claim(OWNER, CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();
    let mut index = DeviceAccountIndex::new().with_path(remoted_dir.join("device_index.json"));
    for (seed, account, scope) in [OPERATOR, VIEWER] {
        let key = establish_with_kind(&mut store, seed, account, scope, PrincipalKind::Human);
        index.bind(key, account);
    }
    let cloud_key = establish_with_kind(
        &mut store,
        CLOUD_OWNER.0,
        CLOUD_OWNER.1,
        CLOUD_OWNER.2,
        PrincipalKind::Cloud,
    );
    index.bind(cloud_key, CLOUD_OWNER.1);
    store.save(MAC_KEY).unwrap();
    index.save(MAC_KEY).unwrap();
}

fn write_token_file(dir: &Path) -> PathBuf {
    let path = dir.join("rcp.token");
    std::fs::write(&path, format!("CERULION_RCP_TOKEN={TOKEN}\n")).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt as _;
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }
    path
}

fn loopback_addr(id: EndpointId, bound: &[SocketAddr]) -> EndpointAddr {
    direct_addr(
        id,
        bound.iter().map(|s| match s {
            SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
                SocketAddr::from((Ipv4Addr::LOCALHOST, v4.port()))
            }
            SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
                SocketAddr::from((Ipv6Addr::LOCALHOST, v6.port()))
            }
            other => *other,
        }),
    )
}

async fn endpoint(seed: u8) -> Endpoint {
    bounded(
        "build_endpoint",
        build_endpoint(EndpointConfig::new([seed; 32]).with_relay(RelayConfig::Disabled)),
    )
    .await
    .expect("endpoint binds")
}

struct RcpdSide {
    mgr: Arc<TransportManager>,
    rcpd_addr: SocketAddr,
    token_file: PathBuf,
    seen: Arc<Mutex<Vec<Value>>>,
    stop_graph: Arc<AtomicBool>,
    graph: Option<std::thread::JoinHandle<()>>,
    stop_rcpd: Option<tokio::sync::oneshot::Sender<()>>,
}

impl RcpdSide {
    async fn start(dir: &Path) -> Self {
        let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
        let prefix = format!("estop_latch_test_{}_{seq}", std::process::id());
        let manifest = format!(
            "robot: test-robot
journal:
  calls_topic: /{prefix}/calls
  results_topic: /{prefix}/results
tools:
  - name: arm.step
    description: single motion step
    safety_class: reversible
    timeout_ms: 5000
    input_schema:
      type: object
      properties:
        q: {{ type: array, items: {{ type: number }}, minItems: 2, maxItems: 2 }}
      required: [q]
"
        );
        let manifest_path = dir.join("rcp.yaml");
        std::fs::write(&manifest_path, manifest).unwrap();
        let loaded = RcpManifest::load_full(&manifest_path).expect("manifest loads");
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: prefix.clone(),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("isolated transport");
        let stop_graph = Arc::new(AtomicBool::new(false));
        let seen = Arc::new(Mutex::new(Vec::new()));
        let graph = {
            let (mgr, prefix, stop, seen) = (
                mgr.clone(),
                prefix.clone(),
                stop_graph.clone(),
                seen.clone(),
            );
            let (ready_tx, ready_rx) = std::sync::mpsc::channel();
            let handle = std::thread::spawn(move || {
                let calls = mgr
                    .create_subscriber(&format!("/{prefix}/calls"))
                    .expect("calls subscriber");
                let mut results = mgr
                    .create_publisher_simple(
                        &format!("/{prefix}/results"),
                        MaxSliceLen::const_new(4096),
                    )
                    .expect("results publisher");
                ready_tx.send(()).expect("graph ready");
                while !stop.load(Ordering::Relaxed) {
                    let mut batch = Vec::new();
                    calls
                        .try_receive(|m| {
                            let text = RosString::build_reader(m.payload())
                                .data()
                                .expect("utf-8")
                                .to_owned();
                            batch.push(serde_json::from_str::<Value>(&text).expect("JSON call"));
                        })
                        .expect("receive");
                    if batch.is_empty() {
                        std::thread::sleep(Duration::from_millis(1));
                        continue;
                    }
                    for call in batch {
                        seen.lock().unwrap().push(call.clone());
                        let answer = json!({ "call_id": call["call_id"], "ok": true });
                        let mut proxy = results.loan_proxy::<RosString>().expect("loan");
                        proxy.set_data(&answer.to_string()).expect("set");
                    }
                }
            });
            ready_rx.recv().expect("graph thread started");
            handle
        };

        let receipts = dir.join("rcp/receipts.jsonl");
        let lock = ReceiptLock::acquire(&receipts).expect("receipt lock");
        let latch = Arc::new(AtomicBool::new(false));
        let journal = Journal::spawn(
            mgr.clone(),
            loaded.journal.clone(),
            loaded.state.clone(),
            latch.clone(),
        )
        .expect("journal");
        let host = Arc::new(
            ToolHost::open(loaded.tools.clone(), journal, latch, &receipts, lock).expect("host"),
        );
        let feed = GraphSource::new(mgr.clone(), loaded.identity.clone()).feed();
        let state = loaded.state.clone();
        let token = BearerToken::from_env_value(Some(TOKEN.into())).unwrap();
        let http = HttpServer::bind_serving("127.0.0.1:0".parse().unwrap(), token, move || {
            RcpServer::with_tools(feed.clone(), host.clone(), state.clone())
        })
        .await
        .expect("rcpd http binds");
        let rcpd_addr = http.local_addr().unwrap();
        let (stop_rcpd, rx) = tokio::sync::oneshot::channel::<()>();
        tokio::spawn(http.serve(async {
            let _ = rx.await;
        }));
        let token_file = write_token_file(dir);
        RcpdSide {
            mgr,
            rcpd_addr,
            token_file,
            seen,
            stop_graph,
            graph: Some(graph),
            stop_rcpd: Some(stop_rcpd),
        }
    }
}

impl Drop for RcpdSide {
    fn drop(&mut self) {
        if let Some(stop) = self.stop_rcpd.take() {
            let _ = stop.send(());
        }
        self.stop_graph.store(true, Ordering::Relaxed);
        if let Some(handle) = self.graph.take() {
            let _ = handle.join();
        }
    }
}

struct RunningDaemon {
    endpoint: Endpoint,
    robot: EndpointAddr,
    stop: Option<tokio::sync::oneshot::Sender<()>>,
    task: Option<tokio::task::JoinHandle<Result<(), RemotedError>>>,
}

impl RunningDaemon {
    async fn start(state_root: &Path, side: &RcpdSide) -> Self {
        let robot_endpoint = endpoint(ROBOT_SEED).await;
        let robot = loopback_addr(robot_endpoint.id(), &robot_endpoint.bound_sockets());
        let mut config = RemotedConfig::from_state_root(state_root, RelayConfig::Disabled, false);
        std::fs::create_dir_all(&config.log_root).unwrap();
        config.rcp.addr = side.rcpd_addr;
        config.rcp.token_file = side.token_file.clone();
        let store = TrustStore::load(&config.store_file, MAC_KEY).expect("load store");
        let index = DeviceAccountIndex::load(&config.index_file, MAC_KEY).expect("load index");
        let (stop, stopped) = tokio::sync::oneshot::channel::<()>();
        let (serving, manager) = (robot_endpoint.clone(), side.mgr.clone());
        let task = tokio::spawn(async move {
            serve_endpoint(
                &config,
                store,
                index,
                MAC_KEY.to_vec(),
                &serving,
                RemotedClock::fixed(T_NOW),
                None,
                Some(manager),
                async {
                    let _ = stopped.await;
                },
            )
            .await
        });
        RunningDaemon {
            endpoint: robot_endpoint,
            robot,
            stop: Some(stop),
            task: Some(task),
        }
    }

    async fn stop(mut self) {
        if let Some(stop) = self.stop.take() {
            let _ = stop.send(());
        }
        if let Some(task) = self.task.take() {
            bounded("daemon stops", task)
                .await
                .expect("serve task joins")
                .expect("serve returns Ok");
        }
        self.endpoint.close().await;
    }
}

impl Drop for RunningDaemon {
    fn drop(&mut self) {
        if let Some(stop) = self.stop.take() {
            let _ = stop.send(());
        }
    }
}

async fn ops_call(
    desk: &Endpoint,
    robot: EndpointAddr,
    verb: &'static str,
    args: Value,
) -> Result<Value, CerudError> {
    let conn = bounded("dial ops", dial(desk, robot, alpn::OPS))
        .await
        .expect("ops dial");
    let (send, recv) = bounded("open ops stream", open_frame_stream(&conn))
        .await
        .expect("ops stream");
    let stream = QuicOpsStream::new(send, recv);
    let result = bounded(
        "ops call",
        tokio::task::spawn_blocking(move || {
            let mut client = OpsClient::connect_current(stream).expect("ops handshake");
            client.call(verb, args)
        }),
    )
    .await
    .expect("ops task joins");
    conn.close(0u32.into(), b"done");
    result
}

struct RcpSession {
    _conn: Connection,
    send: SendStream,
    recv: RecvStream,
}

impl RcpSession {
    async fn open(desk: &Endpoint, robot: EndpointAddr) -> Self {
        let conn = bounded("dial rcp", dial(desk, robot, alpn::RCP))
            .await
            .expect("rcp dial");
        let (send, recv) = bounded("open rcp stream", open_frame_stream(&conn))
            .await
            .expect("rcp stream");
        let mut session = RcpSession {
            _conn: conn,
            send,
            recv,
        };
        let init = session
            .request(
                1,
                "initialize",
                json!({
                    "protocolVersion": "2025-06-18",
                    "capabilities": {},
                    "clientInfo": { "name": "test-client", "version": "0.1.0" },
                }),
            )
            .await;
        assert!(init.get("result").is_some(), "initialize failed: {init}");
        let notif = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
        bounded(
            "send initialized",
            write_frame(&mut session.send, notif.to_string().as_bytes()),
        )
        .await
        .unwrap();
        session
    }

    async fn request(&mut self, id: i64, method: &str, params: Value) -> Value {
        let body = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params,
        });
        bounded(
            "write rcp request",
            write_frame(&mut self.send, body.to_string().as_bytes()),
        )
        .await
        .unwrap();
        let frame = bounded("read rcp response", read_frame(&mut self.recv, 1 << 20))
            .await
            .unwrap();
        serde_json::from_slice(&frame).expect("JSON-RPC response")
    }

    async fn call_step(&mut self, id: i64) -> Value {
        self.request(
            id,
            "tools/call",
            json!({ "name": "arm.step", "arguments": { "q": [1.0, 2.0] } }),
        )
        .await
    }
}

async fn topic_publish_error(desk: &Endpoint, robot: EndpointAddr) -> String {
    let args = json!({
        "topic": "/estop_latch/test",
        "type": "nope_msgs/msg/Nope",
        "message": {},
    });
    match ops_call(desk, robot, "topic-publish", args).await {
        Err(CerudError::Remote { kind, message }) if kind == "verb_error" => message,
        other => panic!("expected verb_error from topic-publish, got {other:?}"),
    }
}

async fn wait_for_graph_tool(side: &RcpdSide, tool_name: &str) {
    bounded("wait for graph tool frame", async {
        loop {
            if side
                .seen
                .lock()
                .unwrap()
                .iter()
                .any(|call| call["tool"] == json!(tool_name))
            {
                return;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn engage_persists_0600_latch_survives_restart_and_authorized_clear_reenables_act_and_rcp() {
    let dir = tempfile::tempdir().unwrap();
    let robot_key = pk(&sk(ROBOT_SEED)).0;
    provision_robot_state(dir.path(), robot_key);
    let side = RcpdSide::start(dir.path()).await;
    let latch_path = dir.path().join("remoted").join("estop.latch");
    let receipts_path = dir.path().join("remoted").join("receipts.log");

    let operator = endpoint(OPERATOR.0).await;
    let viewer = endpoint(VIEWER.0).await;
    let cloud_owner = endpoint(CLOUD_OWNER.0).await;
    let unpaired = endpoint(UNPAIRED_SEED).await;

    // 1. Start daemon #1 and engage e-stop with a reason.
    let daemon1 = RunningDaemon::start(dir.path(), &side).await;
    let engaged = ops_call(
        &viewer,
        daemon1.robot.clone(),
        "engage-estop",
        json!({ "reason": "operator emergency halt" }),
    )
    .await
    .expect("viewer may engage safety floor");
    assert_eq!(engaged["engaged"], json!(true));

    // Verify <data_dir>/estop.latch exists, has 0600 mode, and strict schema.
    assert!(latch_path.exists(), "estop.latch must be persisted");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt as _;
        let mode = std::fs::metadata(&latch_path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600, "estop.latch must be 0600");
    }
    let record = EstopLatchRecord::parse_strict(&std::fs::read(&latch_path).unwrap()).unwrap();
    assert_eq!(record.schema_version, ESTOP_LATCH_SCHEMA_VERSION);
    assert_eq!(record.engaged_at_unix_ms, T_NOW / 1_000_000);
    assert_eq!(record.reason, "operator emergency halt");
    assert_eq!(record.actor, hex::encode(pk(&sk(VIEWER.0)).0));

    // Wait for engage-estop to sync to rcpd before restarting daemon #1.
    wait_for_graph_tool(&side, "estop").await;
    daemon1.stop().await;

    // 2. Restart daemon #2 from the same data directory.
    let daemon2 = RunningDaemon::start(dir.path(), &side).await;

    // Act topic-publish is refused because persisted latch started ENGAGED.
    let pub_err = topic_publish_error(&operator, daemon2.robot.clone()).await;
    assert_eq!(pub_err, PUBLISH_ESTOP_REFUSAL);

    // RCP tool calls and RCP estop_clear are refused before reaching rcpd.
    let mut rcp = RcpSession::open(&operator, daemon2.robot.clone()).await;
    let step_refused = rcp.call_step(2).await;
    assert_eq!(step_refused["error"]["code"], json!(-32001));
    assert_eq!(
        step_refused["error"]["message"],
        json!(ESTOP_ENGAGED_REFUSAL)
    );

    let rcp_clear_refused = rcp
        .request(
            3,
            "tools/call",
            json!({ "name": "estop_clear", "arguments": {} }),
        )
        .await;
    assert_eq!(rcp_clear_refused["error"]["code"], json!(-32001));
    assert_eq!(
        rcp_clear_refused["error"]["message"],
        json!(ESTOP_CLEAR_REFUSAL)
    );

    // 3. Unauthorized callers (viewer, unpaired, cloud principal) are rejected
    //    and leave estop.latch intact.
    for (label, desk) in [
        ("viewer", &viewer),
        ("unpaired", &unpaired),
        ("cloud_owner", &cloud_owner),
    ] {
        let err = ops_call(desk, daemon2.robot.clone(), "clear-estop", json!({}))
            .await
            .unwrap_err();
        assert!(
            matches!(&err, CerudError::Remote { kind, .. } if kind == "denied"),
            "{label} clear-estop must be denied, got {err:?}"
        );
        assert!(
            latch_path.exists(),
            "{label} rejected clear-estop must leave estop.latch intact"
        );
    }

    // Still refused after unauthorized attempts.
    assert_eq!(
        topic_publish_error(&operator, daemon2.robot.clone()).await,
        PUBLISH_ESTOP_REFUSAL
    );

    // 4. Authorized operator clears the e-stop.
    let cleared = ops_call(
        &operator,
        daemon2.robot.clone(),
        "clear-estop",
        json!({ "reason": "workspace inspected" }),
    )
    .await
    .expect("authorized operator clear-estop succeeds");
    assert_eq!(cleared["cleared"], json!(true));
    assert_eq!(cleared["was_engaged"], json!(true));
    assert_eq!(cleared["rcpd_cleared"], json!(true));
    assert!(
        !latch_path.exists(),
        "estop.latch must be removed after clear-estop"
    );

    // Audit log recorded intent + ok for clear-estop.
    let clear_receipts: Vec<_> = read_all(&receipts_path)
        .unwrap()
        .into_iter()
        .filter(|r| r.verb == "clear-estop")
        .map(|r| r.outcome)
        .collect();
    assert!(
        clear_receipts.contains(&ReceiptOutcome::Intent)
            && clear_receipts.contains(&ReceiptOutcome::Ok),
        "expected intent + ok receipts for clear-estop, got {clear_receipts:?}"
    );

    // Act topic-publish now passes the e-stop gate (reaches unknown-type usage error).
    let after_clear_pub = topic_publish_error(&operator, daemon2.robot.clone()).await;
    assert!(
        after_clear_pub.contains("usage:"),
        "topic-publish should pass e-stop gate after clear, got {after_clear_pub}"
    );

    // RCP tool call now succeeds through real cerulion-rcpd!
    let step_ok = rcp.call_step(4).await;
    assert!(
        step_ok.get("error").is_none(),
        "arm.step should succeed after clear-estop, got {step_ok}"
    );
    let body: Value =
        serde_json::from_str(step_ok["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(body["result"]["ok"], json!(true));

    drop(rcp);
    daemon2.stop().await;

    // 5. Restart daemon #3 after clear: must stay CLEAR across restart.
    let daemon3 = RunningDaemon::start(dir.path(), &side).await;
    let after_restart_pub = topic_publish_error(&operator, daemon3.robot.clone()).await;
    assert!(
        after_restart_pub.contains("usage:"),
        "topic-publish should stay clear after restart, got {after_restart_pub}"
    );
    let mut rcp3 = RcpSession::open(&operator, daemon3.robot.clone()).await;
    let step_after_restart = rcp3.call_step(5).await;
    assert!(
        step_after_restart.get("error").is_none(),
        "arm.step should stay enabled after restart, got {step_after_restart}"
    );
    drop(rcp3);
    daemon3.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn corrupt_latch_on_startup_fails_closed_for_act_and_rcp_and_syncs_rcpd() {
    let dir = tempfile::tempdir().unwrap();
    let robot_key = pk(&sk(ROBOT_SEED)).0;
    provision_robot_state(dir.path(), robot_key);
    let side = RcpdSide::start(dir.path()).await;
    let latch_path = dir.path().join("remoted").join("estop.latch");

    // Truncated corrupt latch file on disk before startup.
    std::fs::write(&latch_path, b"{\"schema_version\":1,\"actor\":").unwrap();

    let operator = endpoint(OPERATOR.0).await;
    let daemon = RunningDaemon::start(dir.path(), &side).await;

    // Startup must fail closed and also sync estop into rcpd.
    wait_for_graph_tool(&side, "estop").await;

    // Act topic-publish is refused.
    assert_eq!(
        topic_publish_error(&operator, daemon.robot.clone()).await,
        PUBLISH_ESTOP_REFUSAL
    );

    // RCP tool call is refused with ESTOP_ENGAGED_REFUSAL.
    let mut rcp = RcpSession::open(&operator, daemon.robot.clone()).await;
    let refused = rcp.call_step(2).await;
    assert_eq!(refused["error"]["code"], json!(-32001));
    assert_eq!(refused["error"]["message"], json!(ESTOP_ENGAGED_REFUSAL));

    // Authorized clear-estop recovers cleanly from the corrupt regular file.
    let cleared = ops_call(&operator, daemon.robot.clone(), "clear-estop", json!({}))
        .await
        .expect("authorized clear-estop clears corrupt regular latch file");
    assert_eq!(cleared["cleared"], json!(true));
    assert_eq!(cleared["rcpd_cleared"], json!(true));
    assert!(!latch_path.exists());

    // RCP tool call succeeds after authorized clear.
    let ok = rcp.call_step(3).await;
    assert!(
        ok.get("error").is_none(),
        "arm.step should succeed after clearing corrupt latch, got {ok}"
    );

    drop(rcp);
    daemon.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn directory_at_latch_path_fails_closed_and_clear_fails_without_opening_latch() {
    let dir = tempfile::tempdir().unwrap();
    let robot_key = pk(&sk(ROBOT_SEED)).0;
    provision_robot_state(dir.path(), robot_key);
    let side = RcpdSide::start(dir.path()).await;
    let latch_path = dir.path().join("remoted").join("estop.latch");

    // Directory at estop.latch path: wrong file type + cannot be unlinked.
    std::fs::create_dir(&latch_path).unwrap();

    let operator = endpoint(OPERATOR.0).await;
    let daemon = RunningDaemon::start(dir.path(), &side).await;

    assert_eq!(
        topic_publish_error(&operator, daemon.robot.clone()).await,
        PUBLISH_ESTOP_REFUSAL
    );

    // Even an authorized operator clear-estop must fail because remove_file fails.
    let clear_err = ops_call(&operator, daemon.robot.clone(), "clear-estop", json!({}))
        .await
        .unwrap_err();
    assert!(
        matches!(&clear_err, CerudError::Remote { kind, message }
            if kind == "verb_error" && message.contains("e-stop remains engaged")),
        "expected internal error keeping e-stop engaged, got {clear_err:?}"
    );

    // E-stop must STILL be engaged for both Act and RCP!
    assert_eq!(
        topic_publish_error(&operator, daemon.robot.clone()).await,
        PUBLISH_ESTOP_REFUSAL
    );
    let mut rcp = RcpSession::open(&operator, daemon.robot.clone()).await;
    let refused = rcp.call_step(2).await;
    assert_eq!(refused["error"]["code"], json!(-32001));
    assert_eq!(refused["error"]["message"], json!(ESTOP_ENGAGED_REFUSAL));

    drop(rcp);
    daemon.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn long_clear_reason_is_rejected_before_touching_either_latch_and_200_unicode_chars_succeeds()
{
    let dir = tempfile::tempdir().unwrap();
    let robot_key = pk(&sk(ROBOT_SEED)).0;
    provision_robot_state(dir.path(), robot_key);
    let side = RcpdSide::start(dir.path()).await;
    let latch_path = dir.path().join("remoted").join("estop.latch");
    let operator = endpoint(OPERATOR.0).await;
    let daemon = RunningDaemon::start(dir.path(), &side).await;

    ops_call(&operator, daemon.robot.clone(), "engage-estop", json!({}))
        .await
        .expect("engage succeeds");
    wait_for_graph_tool(&side, "estop").await;
    assert!(latch_path.exists());

    // 201 ASCII chars and 201 multi-byte Unicode chars must both be rejected
    // BEFORE clearing either remoted's latch or rcpd's latch.
    for too_long in ["a".repeat(201), "é".repeat(201)] {
        let err = ops_call(
            &operator,
            daemon.robot.clone(),
            "clear-estop",
            json!({ "reason": too_long }),
        )
        .await
        .unwrap_err();
        assert!(
            matches!(&err, CerudError::Remote { kind, message }
                if kind == "verb_error" && message.contains("usage:") && message.contains("200")),
            "expected usage error for >200 char reason, got {err:?}"
        );
        assert!(
            latch_path.exists(),
            "overlong clear-estop must leave estop.latch intact"
        );
        assert_eq!(
            topic_publish_error(&operator, daemon.robot.clone()).await,
            PUBLISH_ESTOP_REFUSAL
        );
    }

    // Exactly 200 multi-byte Unicode characters (400 bytes, 200 chars) passes
    // validation and clears BOTH remoted and rcpd.
    let exact_200 = format!("  {}  ", "é".repeat(200));
    let cleared = ops_call(
        &operator,
        daemon.robot.clone(),
        "clear-estop",
        json!({ "reason": exact_200 }),
    )
    .await
    .expect("200 Unicode characters after trim succeeds");
    assert_eq!(cleared["cleared"], json!(true));
    assert_eq!(cleared["rcpd_cleared"], json!(true));
    assert!(!latch_path.exists());

    let mut rcp = RcpSession::open(&operator, daemon.robot.clone()).await;
    let step_ok = rcp.call_step(2).await;
    assert!(
        step_ok.get("error").is_none(),
        "arm.step should succeed after 200-char clear, got {step_ok}"
    );
    drop(rcp);
    daemon.stop().await;
}
