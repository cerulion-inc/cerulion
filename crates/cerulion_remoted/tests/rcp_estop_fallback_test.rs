// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end tests for rcp-plane e-stop fallback delivery when the desk's
//! stream cannot forward an authorized `estop` to `cerulion-rcpd`.

use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use cerud::client::OpsClient;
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
use cerulion_rcpd::observer::{GraphFeed, GraphSource};
use cerulion_rcpd::rcp::Rcp;
use cerulion_rcpd::server::RcpServer;
use cerulion_rcpd::tools::{ensure_latch_file, latch_path, ReceiptLock, ToolHost};
use cerulion_remoted::rcp::{caller_identity, RcpLimits};
use cerulion_remoted::{serve_endpoint, DeviceAccountIndex, RemotedClock, RemotedConfig};
use ed25519_dalek::SigningKey;
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};
use serial_test::serial;

const STEP: Duration = Duration::from_secs(20);
const T_NOW: u64 = 1_000_000_000_000;
const ISSUED: u64 = 500_000_000_000;
const CHASSIS: &[u8] = b"rcp-fb-chassis-secret-not-serial-derived";
const MAC_KEY: &[u8] = b"rcp-fb-firmware-mac-key";
const TOKEN: &str = "rcp-fb-fixture-token";
const ROBOT_SEED: u8 = 70;
const OWNER: AccountId = AccountId([11; 32]);
const ROBOT_ID: RobotId = RobotId([6; 32]);

const OPERATOR: (u8, AccountId, Scope) = (
    41,
    AccountId([40; 32]),
    Scope {
        role: Role::OPERATOR,
        caps: Scope::CAP_TELEOP | Scope::CAP_OBSERVE,
    },
);
const VIEWER: (u8, AccountId, Scope) = (
    42,
    AccountId([43; 32]),
    Scope {
        role: Role::VIEWER,
        caps: Scope::CAP_OBSERVE,
    },
);
const UNPAIRED_SEED: u8 = 98;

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

fn presentation(seed: u8, account: AccountId, scope: Scope) -> PairingPresentation {
    let intermediate = sk(2);
    let int_pk = pk(&intermediate);
    let device_key = pk(&sk(seed));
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
    .sign(&intermediate);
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
    .sign(&intermediate);
    PairingPresentation {
        intermediate: intermediate_cert(),
        device_cert,
        grant,
        delegation: None,
    }
}

fn establish(store: &mut TrustStore, seed: u8, account: AccountId, scope: Scope) -> PublicKey {
    let device_key = pk(&sk(seed));
    store
        .verify_and_establish(
            &presentation(seed, account, scope),
            &device_key,
            T_NOW,
            Some(format!("desk-{seed}")),
        )
        .expect("the fixture chain verifies");
    device_key
}

fn robot_store(dir: &Path, robot_key: [u8; 32]) -> (TrustStore, DeviceAccountIndex) {
    let root_set = RootSet::new(vec![pk(&sk(1))], 1).unwrap();
    let mut store = TrustStore::provision(ROBOT_ID, PublicKey(robot_key), root_set, CHASSIS, T_NOW)
        .unwrap()
        .with_path(dir.join("trust_store"));
    store
        .claim(OWNER, CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();
    let mut index = DeviceAccountIndex::new().with_path(dir.join("device_index.json"));
    for (seed, account, scope) in [OPERATOR, VIEWER] {
        let key = establish(&mut store, seed, account, scope);
        index.bind(key, account);
    }
    store.save(MAC_KEY).unwrap();
    index.save(MAC_KEY).unwrap();
    (store, index)
}

fn expected_caller(seed: u8, account: AccountId) -> String {
    caller_identity(&pk(&sk(seed)).0, Some(account))
}

fn write_token_file(dir: &Path) -> PathBuf {
    let path = dir.join("rcp.token");
    std::fs::write(&path, format!("{TOKEN}\n")).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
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

/// Stand-in graph answering every journaled call except `estop` with reason
/// `"hold"` (which stays in flight to spend `--rcp-estops-in-flight`).
fn spawn_graph(
    mgr: Arc<TransportManager>,
    prefix: String,
    stop: Arc<AtomicBool>,
    seen: Arc<Mutex<Vec<Value>>>,
) -> std::thread::JoinHandle<()> {
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let handle = std::thread::spawn(move || {
        let calls = mgr
            .create_subscriber(&format!("/{prefix}/calls"))
            .expect("calls subscriber");
        let mut results = mgr
            .create_publisher_simple(&format!("/{prefix}/results"), MaxSliceLen::const_new(4096))
            .expect("results publisher");
        let mut answer = |call: &Value| {
            let answer = json!({ "call_id": call["call_id"], "ok": true });
            let mut proxy = results.loan_proxy::<RosString>().expect("loan");
            proxy.set_data(&answer.to_string()).expect("set");
        };
        ready_tx.send(()).expect("ready");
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
                if call["tool"] == json!("estop") && call["args"]["reason"] == json!("hold") {
                    continue;
                }
                answer(&call);
            }
        }
    });
    ready_rx.recv().expect("graph ready");
    handle
}

struct RcpdInstance {
    host: Arc<ToolHost>,
    stop_http: Option<tokio::sync::oneshot::Sender<()>>,
    rt: Option<tokio::runtime::Runtime>,
}

struct RcpdHarness {
    dir: PathBuf,
    mgr: Arc<TransportManager>,
    loaded: cerulion_rcpd::manifest::LoadedManifest,
    receipts: PathBuf,
    rcp: Rcp,
    seen: Arc<Mutex<Vec<Value>>>,
    stop_graph: Arc<AtomicBool>,
    graph: Option<std::thread::JoinHandle<()>>,
    feed: GraphFeed,
    instance: Option<RcpdInstance>,
    addr: SocketAddr,
}

impl RcpdHarness {
    async fn start(dir: &Path, rcp: Rcp) -> Self {
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let prefix = format!("rcp_fb_{}_{n}", std::process::id());
        let manifest = format!(
            "robot: rcp_fb
journal:
  calls_topic: /{prefix}/calls
  results_topic: /{prefix}/results
tools:
  - name: arm.step
    description: one step
    safety_class: reversible
    timeout_ms: 5000
    input_schema:
      type: object
      properties: {{}}
"
        );
        let manifest_path = dir.join("rcp.yaml");
        std::fs::write(&manifest_path, manifest).unwrap();
        let loaded = RcpManifest::load_full(&manifest_path).expect("manifest");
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
        let graph = spawn_graph(mgr.clone(), prefix, stop_graph.clone(), seen.clone());
        let feed = GraphSource::new(mgr.clone(), loaded.identity.clone()).feed();
        let receipts = dir.join("rcp/receipts.jsonl");
        let mut harness = Self {
            dir: dir.to_path_buf(),
            mgr,
            loaded,
            receipts,
            rcp,
            seen,
            stop_graph,
            graph: Some(graph),
            feed,
            instance: None,
            addr: "127.0.0.1:0".parse().unwrap(),
        };
        harness.start_instance("127.0.0.1:0".parse().unwrap()).await;
        harness
    }

    async fn start_instance(&mut self, bind_addr: SocketAddr) {
        let lock = ReceiptLock::acquire(&self.receipts).expect("receipt lock");
        if self.rcp.is_v2() {
            ensure_latch_file(&self.receipts).expect("ensure latch file for RCP 2");
        }
        let latch = Arc::new(AtomicBool::new(false));
        let journal = Journal::spawn(
            self.mgr.clone(),
            self.loaded.journal.clone(),
            self.loaded.state.clone(),
            latch.clone(),
        )
        .expect("journal");
        let host = Arc::new(
            ToolHost::open(
                self.loaded.tools.clone(),
                journal,
                latch,
                &self.receipts,
                lock,
            )
            .expect("host")
            .with_rcp(self.rcp),
        );
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .expect("rcpd runtime");
        let handle = rt.handle().clone();
        let feed = self.feed.clone();
        let state = self.loaded.state.clone();
        let host_for_http = host.clone();
        let (addr, stop_http) = bounded("rcpd binds", async move {
            loop {
                let token = BearerToken::from_env_value(Some(TOKEN.into())).unwrap();
                let feed = feed.clone();
                let state = state.clone();
                let h = host_for_http.clone();
                let bind_res = handle
                    .spawn(async move {
                        let http = HttpServer::bind_serving(bind_addr, token, move || {
                            RcpServer::with_tools(feed.clone(), h.clone(), state.clone())
                        })
                        .await
                        .map_err(|e| e.to_string())?;
                        let bound = http.local_addr().map_err(|e| e.to_string())?;
                        let (tx, rx) = tokio::sync::oneshot::channel::<()>();
                        tokio::spawn(async move {
                            let _ = http
                                .serve(async {
                                    let _ = rx.await;
                                })
                                .await;
                        });
                        Ok::<_, String>((bound, tx))
                    })
                    .await
                    .expect("bind task");
                match bind_res {
                    Ok((bound, tx)) => break (bound, tx),
                    Err(_) => tokio::time::sleep(Duration::from_millis(20)).await,
                }
            }
        })
        .await;
        self.addr = addr;
        self.instance = Some(RcpdInstance {
            host,
            stop_http: Some(stop_http),
            rt: Some(rt),
        });
    }

    async fn stop_rcpd(&mut self) {
        if let Some(mut inst) = self.instance.take() {
            if let Some(tx) = inst.stop_http.take() {
                let _ = tx.send(());
            }
            let rt = inst.rt.take();
            drop(inst);
            if let Some(rt) = rt {
                let _ = tokio::task::spawn_blocking(move || {
                    rt.shutdown_timeout(Duration::from_secs(2));
                })
                .await;
            }
        }
    }

    async fn restart_rcpd(&mut self) {
        self.stop_rcpd().await;
        let addr = self.addr;
        self.start_instance(addr).await;
    }

    fn host(&self) -> &Arc<ToolHost> {
        &self.instance.as_ref().expect("rcpd running").host
    }

    fn estop_frames(&self) -> Vec<Value> {
        self.seen
            .lock()
            .unwrap()
            .iter()
            .filter(|c| c["tool"] == json!("estop"))
            .cloned()
            .collect()
    }

    async fn wait_for_estop_frames(&self, count: usize) -> Vec<Value> {
        bounded("graph receives estop frame", async {
            loop {
                let frames = self.estop_frames();
                if frames.len() >= count {
                    return frames;
                }
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
    }

    async fn wait_for_rcpd_latched(&self) {
        bounded("rcpd latch closes", async {
            while !self.host().estopped() {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await;
    }

    fn latch_file_exists(&self) -> bool {
        latch_path(&self.receipts).exists()
    }

    fn dir(&self) -> &Path {
        &self.dir
    }
}

impl Drop for RcpdHarness {
    fn drop(&mut self) {
        if let Some(mut inst) = self.instance.take() {
            if let Some(tx) = inst.stop_http.take() {
                let _ = tx.send(());
            }
            if let Some(rt) = inst.rt.take() {
                rt.shutdown_background();
            }
        }
        self.stop_graph.store(true, Ordering::Relaxed);
        if let Some(g) = self.graph.take() {
            let _ = g.join();
        }
    }
}

struct Session {
    _desk: Endpoint,
    _conn: Connection,
    send: SendStream,
    recv: RecvStream,
}

impl Session {
    async fn open(robot_addr: EndpointAddr, seed: u8) -> Self {
        let desk = endpoint(seed).await;
        let conn = bounded("dial rcp", dial(&desk, robot_addr, alpn::RCP))
            .await
            .expect("dial rcp");
        let (send, recv) = bounded("open bi", open_frame_stream(&conn))
            .await
            .expect("open bi");
        Self {
            _desk: desk,
            _conn: conn,
            send,
            recv,
        }
    }

    async fn send_raw(&mut self, frame: &[u8]) {
        bounded("write frame", write_frame(&mut self.send, frame))
            .await
            .expect("write");
    }

    async fn recv_json(&mut self) -> Value {
        let bytes = bounded("read frame", read_frame(&mut self.recv, 1 << 20))
            .await
            .expect("read");
        serde_json::from_slice(&bytes).expect("json frame")
    }

    async fn request(&mut self, id: i64, method: &str, params: Value) -> Value {
        let req = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params,
        });
        self.send_raw(req.to_string().as_bytes()).await;
        loop {
            let msg = self.recv_json().await;
            if msg.get("id") == Some(&json!(id)) {
                return msg;
            }
        }
    }

    async fn initialize(&mut self) {
        let init = self
            .request(
                1,
                "initialize",
                json!({
                    "protocolVersion": "2025-03-26",
                    "capabilities": {},
                    "clientInfo": { "name": "rcp-fb-test", "version": "0.1" }
                }),
            )
            .await;
        assert!(init.get("result").is_some(), "initialize failed: {init}");
        let notif = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
        self.send_raw(notif.to_string().as_bytes()).await;
    }

    async fn call_tool(&mut self, id: i64, name: &str, arguments: Value) -> Value {
        self.request(
            id,
            "tools/call",
            json!({ "name": name, "arguments": arguments }),
        )
        .await
    }
}

async fn ops_call(
    desk: &Endpoint,
    addr: EndpointAddr,
    verb: &'static str,
    args: Value,
) -> Result<Value, CerudError> {
    let conn = bounded("dial ops", dial(desk, addr, alpn::OPS))
        .await
        .expect("dial ops");
    let (send, recv) = bounded("open ops bi", open_frame_stream(&conn))
        .await
        .expect("open ops bi");
    let result = bounded(
        "ops call",
        tokio::task::spawn_blocking(move || {
            let mut client =
                OpsClient::connect_current(QuicOpsStream::new(send, recv)).expect("handshake");
            client.call(verb, args)
        }),
    )
    .await
    .expect("ops task");
    conn.close(0u32.into(), b"done");
    result
}

struct DaemonFixture {
    _dir: tempfile::TempDir,
    rcpd: RcpdHarness,
    robot_addr: EndpointAddr,
    stop: Option<tokio::sync::oneshot::Sender<()>>,
    daemon_task: Option<tokio::task::JoinHandle<()>>,
    token_file: PathBuf,
}

impl DaemonFixture {
    async fn start(rcp: Rcp, write_token: bool, adjust: impl FnOnce(&mut RcpLimits)) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let rcpd = RcpdHarness::start(dir.path(), rcp).await;
        let robot_endpoint = endpoint(ROBOT_SEED).await;
        let robot_addr = loopback_addr(robot_endpoint.id(), &robot_endpoint.bound_sockets());
        let (store, index) = robot_store(dir.path(), *robot_endpoint.id().as_bytes());
        std::fs::create_dir_all(dir.path().join("remoted")).unwrap();
        let mut config = RemotedConfig::from_state_root(dir.path(), RelayConfig::Disabled, false);
        std::fs::create_dir_all(&config.log_root).unwrap();
        config.rcp.addr = rcpd.addr;
        let token_file = dir.path().join("rcp.token");
        if write_token {
            write_token_file(dir.path());
        }
        config.rcp.token_file = token_file.clone();
        adjust(&mut config.rcp.limits);
        let (stop, stopped) = tokio::sync::oneshot::channel::<()>();
        let mgr = rcpd.mgr.clone();
        let daemon_task = tokio::spawn(async move {
            let _ = serve_endpoint(
                &config,
                store,
                index,
                MAC_KEY.to_vec(),
                &robot_endpoint,
                RemotedClock::fixed(T_NOW),
                None,
                Some(mgr),
                async {
                    let _ = stopped.await;
                },
            )
            .await;
        });
        Self {
            _dir: dir,
            rcpd,
            robot_addr,
            stop: Some(stop),
            daemon_task: Some(daemon_task),
            token_file,
        }
    }

    async fn shutdown(mut self) {
        if let Some(tx) = self.stop.take() {
            let _ = tx.send(());
        }
        if let Some(task) = self.daemon_task.take() {
            let _ = bounded("daemon shuts down", task).await;
        }
    }
}

impl Drop for DaemonFixture {
    fn drop(&mut self) {
        if let Some(tx) = self.stop.take() {
            let _ = tx.send(());
        }
    }
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn rcp1_restart_first_desk_estop_reaches_rcpd_and_graph() {
    let mut f = DaemonFixture::start(Rcp::V1, true, |_| {}).await;
    let mut s = Session::open(f.robot_addr.clone(), OPERATOR.0).await;
    s.initialize().await;

    let step = s.call_tool(2, "arm.step", json!({})).await;
    assert!(step.get("result").is_some(), "baseline step failed: {step}");
    assert!(
        !f.rcpd.host().estopped(),
        "rcpd starts unlatched under RCP 1"
    );

    // Restart rcpd under the live desk stream: rcpd forgets the MCP session.
    f.rcpd.restart_rcpd().await;
    assert!(
        !f.rcpd.host().estopped(),
        "fresh RCP 1 rcpd starts unlatched"
    );

    // First desk estop after restart gets 404 on the stream and must start the
    // retrying ops delivery to rcpd.
    let reply = s.call_tool(3, "estop", json!({})).await;
    assert_eq!(reply["error"]["code"], json!(-32603), "{reply}");
    let msg = reply["error"]["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("did not reach") && msg.contains("pending"),
        "first estop after restart must plainly report pending delivery, got: {msg}"
    );
    assert!(
        !msg.contains("rcpd latched"),
        "reply must not claim rcpd latched before it does: {msg}"
    );

    f.rcpd.wait_for_rcpd_latched().await;
    let frames = f.rcpd.wait_for_estop_frames(1).await;
    // rcpd writes the latch file before it queues the estop frame, while
    // wait_for_rcpd_latched only observes the in-memory latch.
    assert!(
        f.rcpd.latch_file_exists(),
        "rcpd latch file must be written"
    );
    assert_eq!(
        frames.len(),
        1,
        "expected 1 estop frame on graph: {frames:?}"
    );
    assert_eq!(
        frames[0]["caller"],
        json!(expected_caller(OPERATOR.0, OPERATOR.1))
    );

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn rcp1_restart_later_desk_estop_on_lost_session_reaches_rcpd_and_graph() {
    let mut f = DaemonFixture::start(Rcp::V1, true, |_| {}).await;
    let mut s = Session::open(f.robot_addr.clone(), OPERATOR.0).await;
    s.initialize().await;

    f.rcpd.restart_rcpd().await;

    // Trigger session loss with a non-estop request first.
    let lost = s.call_tool(2, "arm.step", json!({})).await;
    assert_eq!(lost["error"]["code"], json!(-32603), "{lost}");

    // Send a later desk estop with a custom reason on the already-lost session.
    let reply = s
        .call_tool(3, "estop", json!({ "reason": "desk lost-session stop" }))
        .await;
    assert_eq!(reply["error"]["code"], json!(-32603), "{reply}");
    let msg = reply["error"]["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("did not reach") && msg.contains("pending"),
        "later estop on lost session must report pending delivery, got: {msg}"
    );

    f.rcpd.wait_for_rcpd_latched().await;
    let frames = f.rcpd.wait_for_estop_frames(1).await;
    // rcpd writes the latch file before it queues the estop frame, while
    // wait_for_rcpd_latched only observes the in-memory latch.
    assert!(f.rcpd.latch_file_exists());
    assert_eq!(frames.len(), 1, "{frames:?}");
    assert_eq!(
        frames[0]["args"]["reason"],
        json!("desk lost-session stop"),
        "fallback delivery after lost session must carry the desk's reason to rcpd"
    );

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn rcp2_restart_already_latched_desk_estop_sends_frame_to_graph() {
    let mut f = DaemonFixture::start(Rcp::V2, true, |_| {}).await;
    assert!(f.rcpd.host().estopped(), "RCP 2 starts latched");
    let mut s = Session::open(f.robot_addr.clone(), OPERATOR.0).await;
    s.initialize().await;

    // Clear the startup latch and verify motion works.
    let cleared = s.call_tool(2, "estop_clear", json!({})).await;
    assert!(
        cleared.get("result").is_some(),
        "estop_clear failed: {cleared}"
    );
    let step = s.call_tool(3, "arm.step", json!({})).await;
    assert!(
        step.get("result").is_some(),
        "step after clear failed: {step}"
    );
    assert_eq!(f.rcpd.estop_frames().len(), 0);

    // Restart rcpd under RCP 2: it restores its startup latch without sending
    // an estop frame to the graph.
    f.rcpd.restart_rcpd().await;
    assert!(
        f.rcpd.host().estopped(),
        "restarted RCP 2 rcpd restores startup latch"
    );
    assert_eq!(
        f.rcpd.estop_frames().len(),
        0,
        "startup latch restore must not publish an estop frame"
    );

    // Desk estop on the stale stream must still deliver to rcpd and cause rcpd
    // to publish the estop frame to the graph even though its latch is closed.
    let reply = s.call_tool(4, "estop", json!({})).await;
    assert_eq!(reply["error"]["code"], json!(-32603), "{reply}");
    let msg = reply["error"]["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("did not reach") && msg.contains("pending"),
        "{msg}"
    );

    let frames = f.rcpd.wait_for_estop_frames(1).await;
    assert_eq!(
        frames.len(),
        1,
        "graph must receive estop frame under RCP 2 even when rcpd restarted latched: {frames:?}"
    );

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn healthy_stream_forwarded_estop_reaches_rcpd_exactly_once() {
    let f = DaemonFixture::start(Rcp::V1, true, |_| {}).await;
    let mut s = Session::open(f.robot_addr.clone(), VIEWER.0).await;
    s.initialize().await;

    let reply = s
        .call_tool(2, "estop", json!({ "reason": "healthy stop" }))
        .await;
    let text = reply["result"]["content"][0]["text"]
        .as_str()
        .expect("estop result text");
    let body: Value = serde_json::from_str(text).unwrap();
    assert_eq!(body["estopped"], json!(true), "{reply}");
    assert!(f.rcpd.host().estopped());

    // Wait briefly to confirm no second delivery fires.
    tokio::time::sleep(Duration::from_millis(250)).await;
    let frames = f.rcpd.estop_frames();
    assert_eq!(
        frames.len(),
        1,
        "healthy forwarded estop must reach rcpd exactly once, got: {frames:?}"
    );
    assert_eq!(frames[0]["args"]["reason"], json!("healthy stop"));

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn no_upstream_estop_starts_delivery_and_reaches_rcpd_when_token_appears() {
    // Start with no token file so the stream has no upstream.
    let f = DaemonFixture::start(Rcp::V1, false, |_| {}).await;
    let mut s = Session::open(f.robot_addr.clone(), OPERATOR.0).await;

    let reply = s.call_tool(2, "estop", json!({})).await;
    assert_eq!(reply["error"]["code"], json!(-32603), "{reply}");
    let msg = reply["error"]["message"].as_str().unwrap_or("");
    assert!(msg.contains("pending"), "expected pending delivery: {msg}");

    // Now write the token file: the retrying ops delivery must pick it up and
    // deliver the estop to rcpd.
    write_token_file(f.rcpd.dir());
    assert!(f.token_file.exists());

    f.rcpd.wait_for_rcpd_latched().await;
    let frames = f.rcpd.wait_for_estop_frames(1).await;
    assert_eq!(frames.len(), 1, "{frames:?}");

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn spent_estop_in_flight_bound_starts_delivery() {
    let f = DaemonFixture::start(Rcp::V1, true, |l| l.estops_in_flight = 1).await;
    let mut s = Session::open(f.robot_addr.clone(), VIEWER.0).await;
    s.initialize().await;

    // First estop with reason "hold" is held by the graph, spending the bound.
    let held = json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "tools/call",
        "params": { "name": "estop", "arguments": { "reason": "hold" } }
    });
    s.send_raw(held.to_string().as_bytes()).await;
    f.rcpd.wait_for_estop_frames(1).await;

    // Second estop hits the spent estop-in-flight bound and must trigger the
    // retrying ops delivery (which sends a non-"hold" reason that completes).
    let reply = s.call_tool(3, "estop", json!({ "reason": "second" })).await;
    assert_eq!(reply["error"]["code"], json!(-32603), "{reply}");
    let msg = reply["error"]["message"].as_str().unwrap_or("");
    assert!(msg.contains("pending"), "expected pending delivery: {msg}");

    // The fallback delivery sends a second estop frame to the graph.
    let frames = f.rcpd.wait_for_estop_frames(2).await;
    assert_eq!(frames.len(), 2, "{frames:?}");
    assert_eq!(frames[0]["args"]["reason"], json!("hold"));
    assert_ne!(frames[1]["args"]["reason"], json!("hold"));

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn connect_failure_starts_delivery_and_reaches_rcpd_when_it_returns() {
    let mut f = DaemonFixture::start(Rcp::V1, true, |_| {}).await;
    let mut s = Session::open(f.robot_addr.clone(), OPERATOR.0).await;
    s.initialize().await;

    // Stop rcpd so TCP connect fails with ECONNREFUSED.
    f.rcpd.stop_rcpd().await;

    let reply = s.call_tool(2, "estop", json!({})).await;
    assert_eq!(reply["error"]["code"], json!(-32603), "{reply}");
    let msg = reply["error"]["message"].as_str().unwrap_or("");
    assert!(msg.contains("pending"), "expected pending delivery: {msg}");

    // Bring rcpd back on the same address: the retrying delivery must reach it.
    let addr = f.rcpd.addr;
    f.rcpd.start_instance(addr).await;

    f.rcpd.wait_for_rcpd_latched().await;
    let frames = f.rcpd.wait_for_estop_frames(1).await;
    assert_eq!(frames.len(), 1, "{frames:?}");

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn clear_estop_cancels_pending_rcp_fallback_delivery() {
    let mut f = DaemonFixture::start(Rcp::V1, true, |_| {}).await;
    let mut s = Session::open(f.robot_addr.clone(), OPERATOR.0).await;
    s.initialize().await;

    // Stop rcpd so the desk estop fails to connect and starts a retrying delivery.
    f.rcpd.stop_rcpd().await;
    let reply = s.call_tool(2, "estop", json!({})).await;
    assert_eq!(reply["error"]["code"], json!(-32603), "{reply}");

    // Clear the ops latch while the delivery is retrying.
    let op_desk = endpoint(OPERATOR.0).await;
    let cleared = ops_call(
        &op_desk,
        f.robot_addr.clone(),
        "clear-estop",
        json!({ "reason": "operator cleared" }),
    )
    .await
    .expect("clear-estop succeeds");
    assert_eq!(cleared["cleared"], json!(true), "{cleared}");

    // Bring rcpd back: the cancelled delivery must NOT latch rcpd.
    let addr = f.rcpd.addr;
    f.rcpd.start_instance(addr).await;
    tokio::time::sleep(Duration::from_millis(350)).await;
    assert!(
        !f.rcpd.host().estopped(),
        "cancelled delivery must not close rcpd latch after clear-estop"
    );
    assert_eq!(
        f.rcpd.estop_frames().len(),
        0,
        "cancelled delivery must not send an estop frame to the graph"
    );

    f.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
async fn unauthorized_estop_starts_no_delivery() {
    let f = DaemonFixture::start(Rcp::V1, true, |_| {}).await;
    let unpaired = endpoint(UNPAIRED_SEED).await;
    let dial_res = dial(&unpaired, f.robot_addr.clone(), alpn::RCP).await;
    if let Ok(conn) = dial_res {
        if let Ok((mut send, mut recv)) = open_frame_stream(&conn).await {
            let estop = json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/call",
                "params": { "name": "estop", "arguments": {} }
            });
            let _ = write_frame(&mut send, estop.to_string().as_bytes()).await;
            let _ =
                tokio::time::timeout(Duration::from_millis(300), read_frame(&mut recv, 1 << 20))
                    .await;
        }
        conn.close(0u32.into(), b"done");
    }
    tokio::time::sleep(Duration::from_millis(250)).await;
    assert!(
        !f.rcpd.host().estopped(),
        "unauthorized estop must not close rcpd latch"
    );
    assert_eq!(
        f.rcpd.estop_frames().len(),
        0,
        "unauthorized estop must not send an estop frame to the graph"
    );

    f.shutdown().await;
}
