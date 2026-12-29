// SPDX-License-Identifier: AGPL-3.0-only
//! Regression tests for rcp-plane e-stop fallback persistence gating,
//! non-blocking deferred fallback replies, admission tracking from frame read,
//! and latch persistence surviving teardown.

use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use cerud::lease::ControlLease;
use cerulion_link::{
    alpn, build_endpoint, dial, direct_addr, open_frame_stream, read_frame, write_frame, Endpoint,
    EndpointAddr, EndpointConfig, EndpointId, RelayConfig,
};
use cerulion_pairing::format::{
    AccountId, DeviceCert, Grant, IntermediateCert, PrincipalKind, PublicKey, RobotId, RootSet,
    Scope, Validity, FORMAT_VERSION,
};
use cerulion_pairing::verify::{PairingPresentation, TrustStore};
use ed25519_dalek::SigningKey;
use serde_json::{json, Value};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;
use tokio::sync::Notify;

use super::*;
use crate::device_index::DeviceAccountIndex;

const TEST_STEP: Duration = Duration::from_secs(10);
const LONG_PERSIST_WAIT: Duration = Duration::from_secs(60);
const TEST_TOKEN: &str = "rcp-persist-test-token";
const T_NOW: u64 = 1_000_000_000_000;
const ISSUED: u64 = 500_000_000_000;

fn write_unit_token(dir: &Path) -> PathBuf {
    let path = dir.join("rcp.token");
    std::fs::write(&path, format!("{TEST_TOKEN}\n")).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }
    path
}

fn sk(seed: u8) -> SigningKey {
    SigningKey::from_bytes(&[seed; 32])
}

fn pk(k: &SigningKey) -> PublicKey {
    PublicKey(k.verifying_key().to_bytes())
}

fn paired_trust_parts(
    robot_seed: u8,
    desk_seed: u8,
) -> (TrustStore, DeviceAccountIndex, Vec<u8>, [u8; 32]) {
    let root = sk(1);
    let inter = sk(2);
    let robot_key = sk(robot_seed);
    let desk_key = sk(desk_seed);
    let account = AccountId([40; 32]);
    let robot_id = RobotId([6; 32]);
    let validity = Validity {
        not_before_ns: 0,
        not_after_ns: u64::MAX / 2,
    };
    let inter_cert = IntermediateCert {
        version: FORMAT_VERSION,
        intermediate_key: pk(&inter),
        validity,
        issued_at_ns: ISSUED,
        max_scope: Scope::OWNER_FULL,
    }
    .sign_by_roots(&[&root]);
    let int_pk = pk(&inter);
    let device_cert = DeviceCert {
        version: FORMAT_VERSION,
        device_key: pk(&desk_key),
        account,
        principal_kind: PrincipalKind::Human,
        scope: Scope::OWNER_FULL,
        validity,
        issued_at_ns: ISSUED,
        issuer_key: int_pk,
    }
    .sign(&inter);
    let grant = Grant {
        version: FORMAT_VERSION,
        subject: account,
        robot: robot_id,
        scope: Scope::OWNER_FULL,
        principal_kind: PrincipalKind::Human,
        delegation_depth: 0,
        validity,
        issued_at_ns: ISSUED,
        issuer: AccountId([2; 32]),
        issuer_key: int_pk,
    }
    .sign(&inter);
    let pres = PairingPresentation {
        intermediate: inter_cert,
        device_cert,
        grant,
        delegation: None,
    };
    let root_set = RootSet::new(vec![pk(&root)], 1).unwrap();
    let mut store = TrustStore::provision(
        robot_id,
        pk(&robot_key),
        root_set,
        b"persist-test-chassis-secret-32b!",
        T_NOW,
    )
    .unwrap();
    store
        .claim(
            AccountId([11; 32]),
            b"persist-test-chassis-secret-32b!",
            PrincipalKind::Human,
            T_NOW,
        )
        .unwrap();
    store
        .verify_and_establish(&pres, &pk(&desk_key), T_NOW, Some("desk".into()))
        .unwrap();
    let mut index = DeviceAccountIndex::new();
    index.bind(pk(&desk_key), account);
    (
        store,
        index,
        b"persist-test-mac-key".to_vec(),
        pk(&desk_key).0,
    )
}

fn paired_shared_trust(robot_seed: u8, desk_seed: u8) -> (SharedTrust, [u8; 32]) {
    let (store, index, mac_key, desk_key) = paired_trust_parts(robot_seed, desk_seed);
    (SharedTrust::new(store, index, mac_key), desk_key)
}

/// Deterministic blocking gate for `EstopLease::with_on_persist_for_test`
/// (which runs on Tokio's blocking pool). Automatically releases on drop so a
/// panicking test can never hang the blocking pool.
struct PersistGateInner {
    state: Mutex<(usize, bool)>,
    cv: Condvar,
    entered: Notify,
    hold_only_first: bool,
}

struct PersistGate {
    inner: Arc<PersistGateInner>,
}

impl Drop for PersistGate {
    fn drop(&mut self) {
        self.release();
    }
}

impl PersistGate {
    fn new(hold_only_first: bool) -> Self {
        Self {
            inner: Arc::new(PersistGateInner {
                state: Mutex::new((0, false)),
                cv: Condvar::new(),
                entered: Notify::new(),
                hold_only_first,
            }),
        }
    }

    fn hook(&self) -> impl Fn() + Send + Sync + 'static {
        let gate = Arc::clone(&self.inner);
        move || {
            let mut st = gate.state.lock().unwrap();
            st.0 += 1;
            let count = st.0;
            gate.entered.notify_waiters();
            if gate.hold_only_first && count > 1 {
                return;
            }
            while !st.1 {
                st = gate.cv.wait(st).unwrap();
            }
        }
    }

    async fn wait_entered(&self) {
        tokio::time::timeout(TEST_STEP, async {
            loop {
                let notified = self.inner.entered.notified();
                tokio::pin!(notified);
                notified.as_mut().enable();
                if self.inner.state.lock().unwrap().0 > 0 {
                    return;
                }
                notified.await;
            }
        })
        .await
        .expect("persist hook did not enter within TEST_STEP");
    }

    fn release(&self) {
        let mut st = self.inner.state.lock().unwrap();
        st.1 = true;
        self.inner.cv.notify_all();
    }
}

#[derive(Clone, Copy)]
enum MockMode {
    /// Return HTTP 500 on desk `estop` calls (with `x-cerulion-caller` not
    /// carrying ops `initialize` first), and 200 on `RcpdEstop` ops sessions
    /// (identified by `id == 0` initialize + `id == 1` estop).
    DeskEstop500OpsOk,
    /// Return HTTP 404 on any request carrying `mcp-session-id: desk-sess`,
    /// and 200 on `initialize` (issuing `desk-sess` or `ops-sess`) and ops
    /// `estop`.
    DeskSessionLost404OpsOk,
    /// Always 200 OK for both desk and ops `estop`.
    AcceptAll,
}

struct MockRcpd {
    addr: SocketAddr,
    estop_calls: Arc<AtomicUsize>,
    estop_notify: Arc<Notify>,
    ping_calls: Arc<AtomicUsize>,
    ping_entered: Arc<Notify>,
    ping_release: Arc<Notify>,
    _task: AbortOnDrop<()>,
}

impl MockRcpd {
    async fn start(mode: MockMode) -> Self {
        Self::start_inner(mode, false).await
    }

    async fn start_with_held_ping(mode: MockMode) -> Self {
        Self::start_inner(mode, true).await
    }

    async fn start_inner(mode: MockMode, hold_ping: bool) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let estop_calls = Arc::new(AtomicUsize::new(0));
        let estop_notify = Arc::new(Notify::new());
        let ping_calls = Arc::new(AtomicUsize::new(0));
        let ping_entered = Arc::new(Notify::new());
        let ping_release = Arc::new(Notify::new());
        let calls = Arc::clone(&estop_calls);
        let notify = Arc::clone(&estop_notify);
        let pings = Arc::clone(&ping_calls);
        let p_entered = Arc::clone(&ping_entered);
        let p_release = Arc::clone(&ping_release);
        let task = tokio::spawn(async move {
            loop {
                let Ok((mut stream, _)) = listener.accept().await else {
                    break;
                };
                let calls = Arc::clone(&calls);
                let notify = Arc::clone(&notify);
                let pings = Arc::clone(&pings);
                let p_entered = Arc::clone(&p_entered);
                let p_release = Arc::clone(&p_release);
                tokio::spawn(async move {
                    let mut buf = Vec::new();
                    let mut tmp = [0u8; 4096];
                    let header_end = loop {
                        let Ok(n) = stream.read(&mut tmp).await else {
                            return;
                        };
                        if n == 0 {
                            return;
                        }
                        buf.extend_from_slice(&tmp[..n]);
                        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                            break pos + 4;
                        }
                    };
                    let head = String::from_utf8_lossy(&buf[..header_end]).to_string();
                    let content_len = head
                        .lines()
                        .find_map(|l| {
                            let (k, v) = l.split_once(':')?;
                            if k.eq_ignore_ascii_case("content-length") {
                                v.trim().parse::<usize>().ok()
                            } else {
                                None
                            }
                        })
                        .unwrap_or(0);
                    while buf.len() < header_end + content_len {
                        let Ok(n) = stream.read(&mut tmp).await else {
                            return;
                        };
                        if n == 0 {
                            break;
                        }
                        buf.extend_from_slice(&tmp[..n]);
                    }
                    let body = &buf[header_end..buf.len().min(header_end + content_len)];
                    if head.starts_with("DELETE ") {
                        let _ = stream
                            .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")
                            .await;
                        return;
                    }
                    let req: Value = serde_json::from_slice(body).unwrap_or(Value::Null);
                    let method = req.get("method").and_then(Value::as_str).unwrap_or("");
                    let id = req.get("id").cloned();
                    let is_ops_session = head.lines().any(|l| {
                        l.to_ascii_lowercase()
                            .starts_with("mcp-session-id: ops-sess")
                    });
                    let is_desk_session = head.lines().any(|l| {
                        l.to_ascii_lowercase()
                            .starts_with("mcp-session-id: desk-sess")
                    });
                    let is_estop = method == "tools/call"
                        && req.pointer("/params/name").and_then(Value::as_str) == Some("estop");

                    if method == "initialize" {
                        let sid = if id == Some(json!(OPS_ESTOP_INITIALIZE_ID)) {
                            "ops-sess"
                        } else {
                            "desk-sess"
                        };
                        let resp_body = json!({
                            "jsonrpc": "2.0",
                            "id": id,
                            "result": {
                                "protocolVersion": "2025-06-18",
                                "capabilities": {},
                                "serverInfo": { "name": "mock-rcpd", "version": "0.1" }
                            }
                        })
                        .to_string();
                        let frame = format!(
                            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nMcp-Session-Id: {sid}\r\nContent-Length: {}\r\n\r\n{resp_body}",
                            resp_body.len()
                        );
                        let _ = stream.write_all(frame.as_bytes()).await;
                        return;
                    }
                    if method == "notifications/initialized" {
                        let _ = stream
                            .write_all(b"HTTP/1.1 202 Accepted\r\nContent-Length: 0\r\n\r\n")
                            .await;
                        return;
                    }
                    if method == "ping" {
                        pings.fetch_add(1, Ordering::AcqRel);
                        p_entered.notify_waiters();
                        if hold_ping {
                            p_release.notified().await;
                        }
                        if matches!(mode, MockMode::DeskSessionLost404OpsOk) && is_desk_session {
                            let _ = stream
                                .write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n")
                                .await;
                            return;
                        }
                        let resp_body = json!({
                            "jsonrpc": "2.0",
                            "id": id,
                            "result": {}
                        })
                        .to_string();
                        let frame = format!(
                            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{resp_body}",
                            resp_body.len()
                        );
                        let _ = stream.write_all(frame.as_bytes()).await;
                        return;
                    }
                    if is_estop {
                        match mode {
                            MockMode::DeskEstop500OpsOk if !is_ops_session => {
                                let _ = stream
                                    .write_all(
                                        b"HTTP/1.1 500 Internal Server Error\r\nContent-Length: 0\r\n\r\n",
                                    )
                                    .await;
                                return;
                            }
                            MockMode::DeskSessionLost404OpsOk if is_desk_session => {
                                let _ = stream
                                    .write_all(
                                        b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n",
                                    )
                                    .await;
                                return;
                            }
                            _ => {}
                        }
                        calls.fetch_add(1, Ordering::AcqRel);
                        notify.notify_waiters();
                        let resp_body = json!({
                            "jsonrpc": "2.0",
                            "id": id,
                            "result": {
                                "content": [{
                                    "type": "text",
                                    "text": json!({
                                        "estopped": true,
                                        "graph_acknowledged": true
                                    }).to_string()
                                }]
                            }
                        })
                        .to_string();
                        let frame = format!(
                            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{resp_body}",
                            resp_body.len()
                        );
                        let _ = stream.write_all(frame.as_bytes()).await;
                    }
                });
            }
        });
        Self {
            addr,
            estop_calls,
            estop_notify,
            ping_calls,
            ping_entered,
            ping_release,
            _task: AbortOnDrop(Some(task)),
        }
    }

    async fn wait_estop_count(&self, at_least: usize) {
        tokio::time::timeout(TEST_STEP, async {
            loop {
                let notified = self.estop_notify.notified();
                tokio::pin!(notified);
                notified.as_mut().enable();
                if self.estop_calls.load(Ordering::Acquire) >= at_least {
                    return;
                }
                notified.await;
            }
        })
        .await
        .expect("timed out waiting for mock rcpd estop delivery");
    }
}

fn open_test_lease(dir: &Path) -> EstopLease {
    EstopLease::open(
        Arc::new(Mutex::new(ControlLease::new(60_000_000_000))),
        dir.join("estop.latch"),
        crate::clock::RemotedClock::fixed(1_000_000),
    )
}

fn new_test_rcpd_estop(link: &RcpLink, shared: SharedTrust, lease: &EstopLease) -> Arc<RcpdEstop> {
    Arc::new(RcpdEstop::new_with_epoch(
        link,
        shared,
        tokio::runtime::Handle::current(),
        lease.epoch(),
    ))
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

async fn connect_rcp_pair(
    plane: Arc<RcpPlane>,
    robot_seed: u8,
    desk_seed: u8,
    desk_key: [u8; 32],
) -> (
    Endpoint,
    Endpoint,
    cerulion_link::SendStream,
    cerulion_link::RecvStream,
    tokio::task::JoinHandle<()>,
) {
    let server_ep = build_endpoint(
        EndpointConfig::new([robot_seed; 32])
            .with_relay(RelayConfig::Disabled)
            .with_alpns(vec![alpn::RCP.to_vec()]),
    )
    .await
    .unwrap();
    let client_ep =
        build_endpoint(EndpointConfig::new([desk_seed; 32]).with_relay(RelayConfig::Disabled))
            .await
            .unwrap();
    let server_addr: EndpointAddr = loopback_addr(server_ep.id(), &server_ep.bound_sockets());
    let accept_ep = server_ep.clone();
    let server_task = tokio::spawn(async move {
        if let Some(incoming) = accept_ep.accept().await {
            if let Ok(conn) = incoming.await {
                serve_rcp_connection(conn, desk_key, plane).await;
            }
        }
    });
    let conn = tokio::time::timeout(TEST_STEP, dial(&client_ep, server_addr, alpn::RCP))
        .await
        .unwrap()
        .unwrap();
    let (send, recv) = tokio::time::timeout(TEST_STEP, open_frame_stream(&conn))
        .await
        .unwrap()
        .unwrap();
    (server_ep, client_ep, send, recv, server_task)
}

async fn send_json(send: &mut cerulion_link::SendStream, v: &Value) {
    let bytes = serde_json::to_vec(v).unwrap();
    tokio::time::timeout(TEST_STEP, write_frame(send, &bytes))
        .await
        .unwrap()
        .unwrap();
}

async fn recv_json(recv: &mut cerulion_link::RecvStream) -> Value {
    let frame = tokio::time::timeout(TEST_STEP, read_frame(recv, MAX_RESPONSE_MESSAGE))
        .await
        .unwrap()
        .unwrap();
    serde_json::from_slice(&frame).unwrap()
}

fn initialize_req(id: i64) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "method": "initialize",
        "params": {
            "protocolVersion": "2025-06-18",
            "capabilities": {},
            "clientInfo": { "name": "test-desk", "version": "0.1" }
        }
    })
}

fn ping_req(id: i64) -> Value {
    json!({ "jsonrpc": "2.0", "id": id, "method": "ping", "params": {} })
}

fn estop_req(id: i64, reason: &str) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "method": "tools/call",
        "params": { "name": "estop", "arguments": { "reason": reason } }
    })
}

#[tokio::test]
async fn fallback_reply_withheld_while_persist_held_delivery_proceeds_and_latch_present_on_reply() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskEstop500OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(81, 82);
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd_estop))
            .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
    );

    let (server_ep, client_ep, mut send, mut recv, _server_task) =
        connect_rcp_pair(plane, 81, 82, desk_key).await;

    // Estop triggers HTTP 500 on desk stream -> fallback delivery starts at once,
    // while reply must wait for estop.latch persistence.
    send_json(&mut send, &estop_req(1, "hold-persist")).await;
    gate.wait_entered().await;
    mock.wait_estop_count(1).await;

    // Send a ping on the same stream: its reply arrives BEFORE estop id 1's
    // reply, proving with zero sleeps that id 1 was withheld while persist was
    // held and that the stream reader was not blocked.
    send_json(&mut send, &ping_req(2)).await;
    let first = recv_json(&mut recv).await;
    assert_eq!(
        first.get("id"),
        Some(&json!(2)),
        "expected ping reply (id=2) while estop persist is held, got: {first}"
    );

    let latch_path = lease.latch_file().unwrap().to_path_buf();
    assert!(
        !latch_path.exists(),
        "latch file should not exist yet while persist hook is held"
    );

    gate.release();
    let estop_reply = recv_json(&mut recv).await;
    assert_eq!(estop_reply.get("id"), Some(&json!(1)));
    assert_eq!(
        estop_reply.pointer("/error/code"),
        Some(&json!(UPSTREAM_CODE))
    );
    assert_eq!(
        estop_reply.pointer("/error/message"),
        Some(&json!(ESTOP_HTTP_REJECTED_PENDING))
    );
    assert!(
        latch_path.exists(),
        "estop.latch must exist on disk when the durable fallback reply arrives"
    );

    client_ep.close().await;
    server_ep.close().await;
    rcpd_estop.shut_down().await;
}

#[tokio::test]
async fn standalone_session_lost_waits_for_persist_and_keeps_existing_text() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskSessionLost404OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(83, 84);
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    // Standalone plane: no RcpdEstop attached.
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
    );

    let (server_ep, client_ep, mut send, mut recv, _server_task) =
        connect_rcp_pair(plane.clone(), 83, 84, desk_key).await;

    send_json(&mut send, &initialize_req(1)).await;
    let init_reply = recv_json(&mut recv).await;
    assert_eq!(init_reply.get("id"), Some(&json!(1)));

    // Trigger session loss via ping -> 404.
    send_json(&mut send, &ping_req(2)).await;
    let lost_reply = recv_json(&mut recv).await;
    assert_eq!(lost_reply.get("id"), Some(&json!(2)));
    assert_eq!(
        lost_reply.pointer("/error/message"),
        Some(&json!(SESSION_LOST))
    );
    plane.session_loss_seen_for_test().await;

    // Now on lost_at.is_some(): estop claims ops e-stop is engaged (ESTOP_SESSION_LOST),
    // so it must wait for persistence off the reader loop.
    send_json(&mut send, &estop_req(3, "standalone-lost")).await;
    gate.wait_entered().await;

    // Another ping on the lost session answers SESSION_LOST immediately, before
    // estop id 3's withheld reply.
    send_json(&mut send, &ping_req(4)).await;
    let ping_reply = recv_json(&mut recv).await;
    assert_eq!(
        ping_reply.get("id"),
        Some(&json!(4)),
        "expected ping reply (id=4) before withheld standalone ESTOP_SESSION_LOST reply, got: {ping_reply}"
    );

    gate.release();
    let estop_reply = recv_json(&mut recv).await;
    assert_eq!(estop_reply.get("id"), Some(&json!(3)));
    assert_eq!(
        estop_reply.pointer("/error/code"),
        Some(&json!(UPSTREAM_CODE))
    );
    assert_eq!(
        estop_reply.pointer("/error/message"),
        Some(&json!(ESTOP_SESSION_LOST))
    );
    assert!(lease.latch_file().unwrap().exists());

    client_ep.close().await;
    server_ep.close().await;
}

#[tokio::test]
async fn later_estop_on_same_stream_admitted_and_delivered_while_earlier_fallback_reply_waits() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskSessionLost404OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(85, 86);
    let gate = PersistGate::new(true);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd_estop))
            .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
    );

    let (server_ep, client_ep, mut send, mut recv, _server_task) =
        connect_rcp_pair(plane.clone(), 85, 86, desk_key).await;

    send_json(&mut send, &initialize_req(1)).await;
    let _ = recv_json(&mut recv).await;
    send_json(&mut send, &ping_req(2)).await;
    let _ = recv_json(&mut recv).await;
    plane.session_loss_seen_for_test().await;

    // Estop #1 enters lost-session fallback; persist is held, delivery reaches rcpd.
    send_json(&mut send, &estop_req(10, "first-stop")).await;
    gate.wait_entered().await;
    mock.wait_estop_count(1).await;
    assert_eq!(lease.engage_seq(), 1);

    // While estop #1's reply is still waiting for persist, send estop #2 on the
    // SAME stream. It must be admitted and delivered to rcpd without blocking.
    send_json(&mut send, &estop_req(11, "second-stop")).await;
    mock.wait_estop_count(2).await;
    assert_eq!(lease.engage_seq(), 2);

    // Ping proves neither reply arrived before persist completed.
    send_json(&mut send, &ping_req(12)).await;
    let ping_reply = recv_json(&mut recv).await;
    assert_eq!(
        ping_reply.get("id"),
        Some(&json!(12)),
        "expected ping reply while both estop replies wait on persist, got: {ping_reply}"
    );

    gate.release();
    let r1 = recv_json(&mut recv).await;
    let r2 = recv_json(&mut recv).await;
    let ids = [r1.get("id").cloned(), r2.get("id").cloned()];
    assert!(ids.contains(&Some(json!(10))));
    assert!(ids.contains(&Some(json!(11))));
    for r in [&r1, &r2] {
        assert_eq!(r.pointer("/error/code"), Some(&json!(UPSTREAM_CODE)));
        assert_eq!(
            r.pointer("/error/message"),
            Some(&json!(ESTOP_SESSION_LOST_PENDING))
        );
    }
    assert!(lease.latch_file().unwrap().exists());

    client_ep.close().await;
    server_ep.close().await;
    rcpd_estop.shut_down().await;
}

#[tokio::test]
async fn failed_persist_reports_unpersisted_without_raw_io_or_paths() {
    let dir = tempfile::tempdir().unwrap();
    let latch_dir = dir.path().join("latch_state");
    std::fs::create_dir_all(&latch_dir).unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskEstop500OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(87, 88);
    let lease = open_test_lease(&latch_dir);
    // Make writing estop.latch fail portably on both Linux and macOS (even as root):
    // replacing the parent path with a regular file causes `create_dir_all` / atomic
    // write to fail with ENOTDIR/EEXIST without relying on chmod.
    std::fs::remove_dir_all(&latch_dir).unwrap();
    std::fs::write(&latch_dir, b"not-a-directory").unwrap();
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(Arc::clone(&rcpd_estop)),
    );

    let (server_ep, client_ep, mut send, mut recv, _server_task) =
        connect_rcp_pair(plane, 87, 88, desk_key).await;

    send_json(&mut send, &estop_req(1, "failed-disk")).await;
    let reply = recv_json(&mut recv).await;
    assert_eq!(reply.get("id"), Some(&json!(1)));
    assert_eq!(reply.pointer("/error/code"), Some(&json!(UPSTREAM_CODE)));
    let msg = reply
        .pointer("/error/message")
        .and_then(Value::as_str)
        .unwrap_or("");
    assert!(
        msg.contains("may not survive a restart"),
        "expected unpersisted warning in reply, got: {msg}"
    );
    assert!(
        msg.contains("delivery to rcpd is pending"),
        "expected pending delivery info in reply, got: {msg}"
    );
    assert!(
        !msg.contains(latch_dir.to_string_lossy().as_ref()),
        "reply must not leak filesystem paths: {msg}"
    );
    assert!(
        !msg.contains("No such file") && !msg.contains("os error"),
        "reply must not leak raw I/O errors: {msg}"
    );
    assert!(lease.holds(), "in-memory e-stop must remain engaged");
    mock.wait_estop_count(1).await;

    client_ep.close().await;
    server_ep.close().await;
    rcpd_estop.shut_down().await;
}

#[tokio::test]
async fn expired_persist_wait_reports_unpersisted_without_cancelling_write() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskEstop500OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(89, 90);
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd_estop))
            .with_estop_persist_wait_for_test(Duration::from_millis(60)),
    );

    let (server_ep, client_ep, mut send, mut recv, _server_task) =
        connect_rcp_pair(plane, 89, 90, desk_key).await;

    send_json(&mut send, &estop_req(1, "stalled-disk")).await;
    gate.wait_entered().await;
    let reply = recv_json(&mut recv).await;
    assert_eq!(reply.get("id"), Some(&json!(1)));
    assert_eq!(reply.pointer("/error/code"), Some(&json!(UPSTREAM_CODE)));
    let msg = reply
        .pointer("/error/message")
        .and_then(Value::as_str)
        .unwrap_or("");
    assert!(
        msg.contains("may not survive a restart"),
        "expected unpersisted reply on expired bound, got: {msg}"
    );
    assert!(
        msg.contains("delivery to rcpd is pending"),
        "expected pending delivery info in reply, got: {msg}"
    );
    let latch_path = lease.latch_file().unwrap().to_path_buf();
    assert!(!latch_path.exists());

    // Releasing the stalled disk must still complete the background write.
    let seq = lease.engage_seq();
    gate.release();
    tokio::time::timeout(TEST_STEP, lease.wait_for_persist(seq))
        .await
        .unwrap()
        .unwrap();
    assert!(
        latch_path.exists(),
        "expiring the reply wait must not cancel the latch write"
    );

    client_ep.close().await;
    server_ep.close().await;
    rcpd_estop.shut_down().await;
}

#[tokio::test]
async fn clear_during_persist_wait_returns_superseded_and_never_resurrects_latch() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskSessionLost404OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(91, 92);
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd_estop))
            .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
    );

    let (server_ep, client_ep, mut send, mut recv, _server_task) =
        connect_rcp_pair(plane.clone(), 91, 92, desk_key).await;

    // Put the stream on the lost-session path so fallback runs in the reader loop.
    send_json(&mut send, &initialize_req(1)).await;
    let _ = recv_json(&mut recv).await;
    send_json(&mut send, &ping_req(2)).await;
    let lost_reply = recv_json(&mut recv).await;
    assert_eq!(
        lost_reply.pointer("/error/message"),
        Some(&json!(SESSION_LOST))
    );
    plane.session_loss_seen_for_test().await;

    send_json(&mut send, &estop_req(3, "will-be-cleared")).await;
    gate.wait_entered().await;
    mock.wait_estop_count(1).await;

    // Send a ping before clearing and assert its reply arrives first, proving
    // estop id 3 was admitted, its fallback was triggered, and its reply is
    // being withheld waiting on persistence.
    send_json(&mut send, &ping_req(4)).await;
    let ping_reply = recv_json(&mut recv).await;
    assert_eq!(
        ping_reply.get("id"),
        Some(&json!(4)),
        "expected ping reply (id=4) while estop id=3 reply is withheld on persist, got: {ping_reply}"
    );
    assert_eq!(
        ping_reply.pointer("/error/message"),
        Some(&json!(SESSION_LOST))
    );

    // Authorized clear lands while the fallback reply is waiting on persistence.
    lease.clear().expect("clear during persist wait succeeds");
    assert!(!lease.holds());

    gate.release();
    let reply = recv_json(&mut recv).await;
    assert_eq!(reply.get("id"), Some(&json!(3)));
    assert_eq!(
        reply.pointer("/error/code"),
        Some(&json!(DENIED_CODE)),
        "expected superseded refusal after clear during wait, got: {reply}"
    );
    assert_eq!(
        reply.pointer("/error/message"),
        Some(&json!(ESTOP_SUPERSEDED_REFUSAL))
    );
    assert!(!lease.holds(), "late write must not re-engage memory latch");
    assert!(
        !lease.latch_file().unwrap().exists(),
        "late write must not resurrect estop.latch on disk"
    );

    client_ep.close().await;
    server_ep.close().await;
    rcpd_estop.shut_down().await;
}

#[tokio::test]
async fn deferred_reply_cap_never_blocks_reader_and_never_claims_durability() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskSessionLost404OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(93, 94);
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd_estop))
            .with_max_deferred_estop_replies_for_test(1)
            .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
    );

    let (server_ep, client_ep, mut send, mut recv, _server_task) =
        connect_rcp_pair(plane.clone(), 93, 94, desk_key).await;

    send_json(&mut send, &initialize_req(1)).await;
    let _ = recv_json(&mut recv).await;
    send_json(&mut send, &ping_req(2)).await;
    let _ = recv_json(&mut recv).await;
    plane.session_loss_seen_for_test().await;

    // Estop #1 occupies the single deferred reply slot.
    send_json(&mut send, &estop_req(10, "slot-1")).await;
    gate.wait_entered().await;
    mock.wait_estop_count(1).await;

    // Estop #2 hits the deferred reply cap -> must reply immediately without
    // blocking the reader and without claiming durability.
    send_json(&mut send, &estop_req(11, "over-cap")).await;
    let immediate = recv_json(&mut recv).await;
    assert_eq!(immediate.get("id"), Some(&json!(11)));
    assert_eq!(
        immediate.pointer("/error/code"),
        Some(&json!(UPSTREAM_CODE))
    );
    let msg = immediate
        .pointer("/error/message")
        .and_then(Value::as_str)
        .unwrap_or("");
    assert!(
        msg.contains("may not survive a restart"),
        "over-cap reply must not claim durability for an unpersisted latch, got: {msg}"
    );

    gate.release();
    let deferred = recv_json(&mut recv).await;
    assert_eq!(deferred.get("id"), Some(&json!(10)));
    assert_eq!(
        deferred.pointer("/error/message"),
        Some(&json!(ESTOP_SESSION_LOST_PENDING))
    );
    assert!(lease.latch_file().unwrap().exists());

    client_ep.close().await;
    server_ep.close().await;
    rcpd_estop.shut_down().await;
}

#[tokio::test]
async fn shutdown_drain_waits_for_frame_held_between_read_and_engage_live_path() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::AcceptAll).await;
    let (shared, desk_key) = paired_shared_trust(95, 96);
    let lease = open_test_lease(dir.path());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(Arc::clone(&rcpd_estop)),
    );

    let (server_ep, client_ep, mut send, _recv, server_task) =
        connect_rcp_pair(plane.clone(), 95, 96, desk_key).await;

    let hold = plane.hold_before_engage_for_test();
    send_json(&mut send, &estop_req(1, "live-shutdown-race")).await;
    tokio::time::timeout(TEST_STEP, hold.connected())
        .await
        .expect("frame reached serve_session before engage");

    // Start RcpdEstop::shut_down() while the already-read frame is held before
    // engage: the drain must wait on the reader-acquired InFlightGuard, then
    // closing the endpoint aborts the session and ReadFrame::drop admits the
    // estop without dropping the guard first.
    let (drain_tx, drain_rx) = tokio::sync::oneshot::channel();
    rcpd_estop.set_on_drain_start_for_test(drain_tx);

    let rcpd_for_shutdown = Arc::clone(&rcpd_estop);
    let shutdown_task = tokio::spawn(async move {
        rcpd_for_shutdown.shut_down().await;
    });
    tokio::time::timeout(TEST_STEP, drain_rx)
        .await
        .expect("drain started")
        .unwrap();
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    assert!(
        !shutdown_task.is_finished(),
        "shutdown drain must wait while an already-read frame is held before engage"
    );

    server_ep.close().await;
    hold.release();
    tokio::time::timeout(TEST_STEP, shutdown_task)
        .await
        .expect("shutdown finished after releasing held frame")
        .unwrap();
    assert!(lease.holds(), "held estop must engage the local latch");
    assert!(
        mock.estop_calls.load(Ordering::Acquire) >= 1,
        "rcpd must receive the held estop before shutdown drain finishes"
    );
    lease.drain_persist(ESTOP_PERSIST_SHUTDOWN_DRAIN).await;
    assert!(
        lease.latch_file().unwrap().exists(),
        "estop.latch must be persisted before teardown finishes"
    );

    client_ep.close().await;
    let _ = tokio::time::timeout(TEST_STEP, server_task).await;
}

#[tokio::test]
async fn shutdown_drain_waits_for_frame_held_between_read_and_engage_lost_session_path() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskSessionLost404OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(97, 98);
    let lease = open_test_lease(dir.path());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(Arc::clone(&rcpd_estop)),
    );

    let (server_ep, client_ep, mut send, mut recv, server_task) =
        connect_rcp_pair(plane.clone(), 97, 98, desk_key).await;

    send_json(&mut send, &initialize_req(1)).await;
    let _ = recv_json(&mut recv).await;
    send_json(&mut send, &ping_req(2)).await;
    let _ = recv_json(&mut recv).await;
    plane.session_loss_seen_for_test().await;

    let hold = plane.hold_before_engage_for_test();
    send_json(&mut send, &estop_req(3, "lost-session-shutdown-race")).await;
    tokio::time::timeout(TEST_STEP, hold.connected())
        .await
        .expect("frame reached serve_session before engage");

    let (drain_tx, drain_rx) = tokio::sync::oneshot::channel();
    rcpd_estop.set_on_drain_start_for_test(drain_tx);

    let rcpd_for_shutdown = Arc::clone(&rcpd_estop);
    let shutdown_task = tokio::spawn(async move {
        rcpd_for_shutdown.shut_down().await;
    });
    tokio::time::timeout(TEST_STEP, drain_rx)
        .await
        .expect("drain started")
        .unwrap();
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    assert!(
        !shutdown_task.is_finished(),
        "shutdown drain must wait while a lost-session frame is held before engage"
    );

    server_ep.close().await;
    hold.release();
    tokio::time::timeout(TEST_STEP, shutdown_task)
        .await
        .expect("shutdown finished after releasing held frame")
        .unwrap();
    assert!(
        lease.holds(),
        "held lost-session estop must engage local latch"
    );
    assert!(
        mock.estop_calls.load(Ordering::Acquire) >= 1,
        "rcpd must receive the held lost-session estop before shutdown drain finishes"
    );

    client_ep.close().await;
    let _ = tokio::time::timeout(TEST_STEP, server_task).await;
}

#[tokio::test]
async fn latch_write_survives_teardown_when_held_across_rcpd_answer() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::AcceptAll).await;
    let (shared, desk_key) = paired_shared_trust(99, 100);
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(Arc::clone(&rcpd_estop)),
    );

    let (server_ep, client_ep, mut send, _recv, server_task) =
        connect_rcp_pair(plane.clone(), 99, 100, desk_key).await;

    let hold = plane.hold_before_engage_for_test();
    send_json(&mut send, &estop_req(1, "teardown-latch")).await;
    tokio::time::timeout(TEST_STEP, hold.connected())
        .await
        .expect("frame reached serve_session");

    // Close endpoint while frame is held before engage, start rcpd_estop drain
    // and wait until the drain has observed the close before releasing the
    // frame while persist is still held behind `gate`.
    let (drain_tx, drain_rx) = tokio::sync::oneshot::channel();
    rcpd_estop.set_on_drain_start_for_test(drain_tx);
    server_ep.close().await;

    let rcpd_for_shutdown = Arc::clone(&rcpd_estop);
    let shutdown_task = tokio::spawn(async move {
        rcpd_for_shutdown.shut_down().await;
    });
    tokio::time::timeout(TEST_STEP, drain_rx)
        .await
        .expect("rcpd_estop drain started after endpoint close")
        .unwrap();

    hold.release();

    // Wait for persist worker to start (proving the frame was not aborted by
    // serve_rcp_connection's sessions.shutdown()), then release it.
    gate.wait_entered().await;
    gate.release();

    tokio::time::timeout(TEST_STEP, shutdown_task)
        .await
        .expect("rcpd_estop shutdown finished")
        .unwrap();
    lease.drain_persist(ESTOP_PERSIST_SHUTDOWN_DRAIN).await;
    assert!(
        lease.latch_file().unwrap().exists(),
        "estop.latch must exist on disk after teardown"
    );

    client_ep.close().await;
    let _ = tokio::time::timeout(TEST_STEP, server_task).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn half_close_delivers_deferred_estop_fallback_reply() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskSessionLost404OpsOk).await;
    let (shared, desk_key) = paired_shared_trust(97, 98);
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(Arc::clone(&rcpd_estop))
            .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
    );

    let (server_ep, client_ep, mut send, mut recv, server_task) =
        connect_rcp_pair(plane.clone(), 97, 98, desk_key).await;

    send_json(&mut send, &initialize_req(1)).await;
    let _ = recv_json(&mut recv).await;
    send_json(&mut send, &ping_req(2)).await;
    let lost_reply = recv_json(&mut recv).await;
    assert_eq!(
        lost_reply.pointer("/error/message"),
        Some(&json!(SESSION_LOST))
    );

    // Send estop on the lost session (creating a deferred reply waiting on
    // persist) and immediately half-close the desk's write side.
    send_json(&mut send, &estop_req(3, "half-close")).await;
    gate.wait_entered().await;
    let _ = send.finish();

    // Release persistence after half-close; the deferred reply must still be
    // delivered instead of aborted when serve_session exits its read loop.
    gate.release();
    let reply = recv_json(&mut recv).await;
    assert_eq!(reply.get("id"), Some(&json!(3)));
    assert_eq!(
        reply.pointer("/error/message"),
        Some(&json!(ESTOP_SESSION_LOST_PENDING))
    );
    assert!(lease.latch_file().unwrap().exists());

    rcpd_estop.shut_down().await;
    client_ep.close().await;
    server_ep.close().await;
    let _ = server_task.await;
}

#[tokio::test(flavor = "multi_thread")]
async fn ordinary_disconnect_returns_immediately_and_closed_conn_skips_non_estop_forward() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::AcceptAll).await;
    let (shared, desk_key) = paired_shared_trust(99, 100);
    let lease = open_test_lease(dir.path());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(Arc::clone(&rcpd_estop)),
    );

    // 1. Ordinary disconnect with no pending frame must finish immediately.
    let (server_ep, client_ep, _send, _recv, server_task) =
        connect_rcp_pair(plane.clone(), 99, 100, desk_key).await;
    let start = tokio::time::Instant::now();
    client_ep.close().await;
    server_ep.close().await;
    tokio::time::timeout(TEST_STEP, server_task)
        .await
        .expect("ordinary disconnect must finish without waiting for OPS_ESTOP_SHUTDOWN_DRAIN")
        .unwrap();
    assert!(
        start.elapsed() < OPS_ESTOP_SHUTDOWN_DRAIN,
        "ordinary disconnect took {:?}, must not stall on shutdown drain",
        start.elapsed()
    );

    // 2. A non-estop frame held while the connection closes must not be
    // forwarded to rcpd.
    let (server_ep2, client_ep2, mut send2, _recv2, server_task2) =
        connect_rcp_pair(plane.clone(), 101, 102, desk_key).await;
    let hold = plane.hold_before_engage_for_test();
    send_json(&mut send2, &ping_req(77)).await;
    tokio::time::timeout(TEST_STEP, hold.connected())
        .await
        .expect("ping reached before_engage_for_test");
    server_ep2.close().await;
    hold.release();
    tokio::time::timeout(TEST_STEP, server_task2)
        .await
        .expect("connection closed cleanly after non-estop released")
        .unwrap();
    assert!(!lease.holds(), "non-estop must not engage estop");
    assert_eq!(mock.estop_calls.load(Ordering::Acquire), 0);
    assert_eq!(
        mock.ping_calls.load(Ordering::Acquire),
        0,
        "non-estop frame held across connection close must not be forwarded to rcpd"
    );

    rcpd_estop.shut_down().await;
    client_ep2.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn dropped_spawn_blocking_recovers_pending_write_and_waiters_do_not_hang() {
    let dir = tempfile::tempdir().unwrap();
    let lease = open_test_lease(dir.path());
    let (_, seq) = lease.engage_in_memory("desk-dropped-rt");

    // Shut down a separate Tokio runtime before calling `schedule_persist` on
    // its handle so `spawn_blocking` drops the closure without running it.
    let doomed_rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();
    let doomed_handle = doomed_rt.handle().clone();
    doomed_rt.shutdown_background();

    lease.schedule_persist("desk-dropped-rt", "fallback-os-thread", seq, &doomed_handle);

    // Neither `wait_for_persist` nor `drain_persist` may hang, and the latch
    // file must still be written by the fallback OS thread.
    tokio::time::timeout(TEST_STEP, lease.wait_for_persist(seq))
        .await
        .expect("wait_for_persist must not hang when spawn_blocking drops unrun")
        .expect("fallback OS thread must persist estop.latch");
    tokio::time::timeout(TEST_STEP, lease.drain_persist(TEST_STEP))
        .await
        .expect("drain_persist must return once fallback finishes");
    assert!(
        lease.latch_file().unwrap().exists(),
        "estop.latch must be persisted even when spawn_blocking dropped unrun"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn drain_persist_respects_short_embedded_bound_when_disk_stalls() {
    let dir = tempfile::tempdir().unwrap();
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let (_, seq) = lease.engage_in_memory("desk-embedded-bound");
    lease.schedule_persist(
        "desk-embedded-bound",
        "stalled-disk",
        seq,
        &tokio::runtime::Handle::current(),
    );
    gate.wait_entered().await;

    let bound = Duration::from_millis(80);
    let start = tokio::time::Instant::now();
    lease.drain_persist(bound).await;
    assert!(
        start.elapsed() < Duration::from_secs(3),
        "drain_persist must respect the caller's bound when disk stalls, took {:?}",
        start.elapsed()
    );

    gate.release();
    lease.drain_persist(TEST_STEP).await;
    assert!(lease.latch_file().unwrap().exists());
}

#[tokio::test(flavor = "multi_thread")]
async fn frame_after_read_loop_exit_during_drain_does_not_stall_close_or_shutdown() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start_with_held_ping(MockMode::AcceptAll).await;
    let (shared, desk_key) = paired_shared_trust(103, 104);
    let lease = open_test_lease(dir.path());
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(Arc::clone(&rcpd_estop)),
    );

    let (server_ep, client_ep, mut send, recv, server_task) =
        connect_rcp_pair(plane.clone(), 103, 104, desk_key).await;

    // Start a ping whose HTTP response head is held in MockRcpd, keeping
    // `forwarding.join()` blocked after `serve_session` leaves its read loop.
    send_json(&mut send, &ping_req(1)).await;
    tokio::time::timeout(TEST_STEP, async {
        loop {
            let notified = mock.ping_entered.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();
            if mock.ping_calls.load(Ordering::Acquire) >= 1 {
                return;
            }
            notified.await;
        }
    })
    .await
    .expect("ping reached mock rcpd");

    // Drop the desk's receive side and nudge the server writer with local
    // refusals until `serve_session` deterministically exits its read loop into
    // `forwarding.join()` (which stays blocked on the held ping).
    drop(recv);
    let exited = plane.read_loop_exited_for_test();
    tokio::pin!(exited);
    let mut nudge_id = 2u64;
    tokio::time::timeout(TEST_STEP, async {
        loop {
            let bytes = serde_json::to_vec(&json!({"jsonrpc": "2.0", "id": nudge_id})).unwrap();
            nudge_id += 1;
            let _ = write_frame(&mut send, &bytes).await;
            tokio::select! {
                () = &mut exited => return,
                () = tokio::time::sleep(Duration::from_millis(5)) => {}
            }
        }
    })
    .await
    .expect("serve_session exited read loop after desk recv dropped");

    // Now `serve_session` has exited its read loop and is blocked draining the
    // held ping. Send another frame (tolerating a stopped/failed write because
    // the server has already dropped `reader` and `frames`). Without the
    // post-loop reader cleanup, `_reader` stays alive, reads this frame, and
    // holds `InFlightGuard` + `PendingReadGuard`, stalling close and shutdown
    // for the full `OPS_ESTOP_SHUTDOWN_DRAIN` (3 s).
    let post_exit = serde_json::to_vec(&ping_req(999)).unwrap();
    let _ = write_frame(&mut send, &post_exit).await;
    // With the post-loop reader cleanup, dropping `reader` drops the server's
    // `RecvStream`, so `send.stopped()` resolves immediately. Without it,
    // `_reader` stays alive and reads `post_exit`, holding `InFlightGuard` and
    // `PendingReadGuard` and stalling close + shutdown for 3 s.
    let _ = tokio::time::timeout(Duration::from_millis(200), send.stopped()).await;

    let start = tokio::time::Instant::now();
    server_ep.close().await;
    tokio::time::timeout(TEST_STEP, server_task)
        .await
        .expect("serve_rcp_connection must not stall on post-loop reader guards")
        .unwrap();
    tokio::time::timeout(TEST_STEP, rcpd_estop.shut_down())
        .await
        .expect("rcpd_estop.shut_down must not stall on post-loop reader guards");
    assert!(
        start.elapsed() < OPS_ESTOP_SHUTDOWN_DRAIN,
        "close + shutdown stalled for {:?} (>= OPS_ESTOP_SHUTDOWN_DRAIN)",
        start.elapsed()
    );

    mock.ping_release.notify_waiters();
    client_ep.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn core_teardown_drains_held_estop_latch_persist() {
    use crate::daemon::serve_core;
    use crate::host::{OpsHost, PlaneFiles};
    use crate::wire::WirePlane;

    let dir = tempfile::tempdir().unwrap();
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());

    let robot_seed = 105u8;
    let desk_seed = 106u8;
    let (store, index, mac_key, _) = paired_trust_parts(robot_seed, desk_seed);
    let ep =
        build_endpoint(EndpointConfig::new([robot_seed; 32]).with_relay(RelayConfig::Disabled))
            .await
            .unwrap();
    let files = PlaneFiles {
        store_file: dir.path().join("trust.bin"),
        index_file: dir.path().join("index.bin"),
        receipt_file: dir.path().join("receipts.log"),
        log_root: dir.path().join("logs"),
        beacon_facts_file: dir.path().join("beacon.json"),
        estop_latch_file: lease.latch_file().unwrap().to_path_buf(),
    };
    let ops_host = OpsHost::Daemon {
        lease: lease.clone(),
        rcpd: None,
        shutdown: None,
    };
    let robot = cerulion_core::graph::robot_identity_from_env();
    let base = WirePlane::lazy(robot);

    let (served, teardown) = serve_core(
        &files,
        ops_host,
        "cerulion-remoted-test",
        store,
        index,
        mac_key,
        &ep,
        crate::RemotedClock::wall(),
        None,
        base,
        None,
        None,
        None,
        std::future::ready(()),
    )
    .await;
    served.expect("serve_core exits cleanly on ready shutdown");
    let teardown = teardown.expect("serve_core returns CoreTeardown");
    ep.close().await;

    // Schedule a latch write held behind `gate`, then run `CoreTeardown::finish`.
    // If `CoreTeardown::finish_with_embedded_drain_bound` stopped calling
    // `lease.drain_persist`, `finish_task` would complete immediately while
    // `estop.latch` does not exist.
    let (_, seq) = lease.engage_in_memory("core-teardown-test");
    lease.schedule_persist(
        "core-teardown-test",
        "teardown-wiring",
        seq,
        &tokio::runtime::Handle::current(),
    );
    gate.wait_entered().await;

    let finish_task = tokio::spawn(async move {
        teardown.finish().await;
    });
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    assert!(
        !finish_task.is_finished(),
        "CoreTeardown::finish must wait for held estop.latch persistence"
    );
    assert!(
        !lease.latch_file().unwrap().exists(),
        "estop.latch must not exist yet while PersistGate is held"
    );

    gate.release();
    tokio::time::timeout(TEST_STEP, finish_task)
        .await
        .expect("CoreTeardown::finish completed after gate release")
        .unwrap();
    assert!(
        lease.latch_file().unwrap().exists(),
        "estop.latch must exist on disk once CoreTeardown::finish returns"
    );
}

/// HTTP 404 on an `estop` must trigger the fallback and notify session loss
/// before awaiting `estop.latch` persistence, so a stalled disk never delays
/// marking the session lost.
#[tokio::test]
async fn http_404_notifies_session_loss_before_persist_wait() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::DeskSessionLost404OpsOk).await;
    let gate = PersistGate::new(false);
    let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
    let (shared, desk_key) = paired_shared_trust(0x71, 0x72);
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(rcpd_estop.clone())
            .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
    );

    let (server_ep, client_ep, mut send, mut recv, server_task) =
        connect_rcp_pair(plane.clone(), 0x71, 0x72, desk_key).await;

    send_json(
        &mut send,
        &json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {} }),
    )
    .await;
    let init = recv_json(&mut recv).await;
    assert_eq!(init["id"], 1);
    send_json(
        &mut send,
        &json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
    )
    .await;

    let plane_for_loss = Arc::clone(&plane);
    let loss_task = tokio::spawn(async move {
        plane_for_loss.session_loss_seen_for_test().await;
    });

    send_json(&mut send, &estop_req(3, "404-loss-order")).await;
    gate.wait_entered().await;

    // Even though persistence is held behind `gate`, session loss must already
    // be notified and observed promptly.
    tokio::time::timeout(TEST_STEP, loss_task)
        .await
        .expect("HTTP 404 must notify session loss before awaiting persistence")
        .unwrap();
    mock.wait_estop_count(1).await;

    // A subsequent ping must immediately get SESSION_LOST from the reader loop
    // (proving `lost_at` is set) without being forwarded to rcpd.
    send_json(&mut send, &ping_req(4)).await;
    let ping_reply = recv_json(&mut recv).await;
    assert_eq!(ping_reply["id"], 4);
    assert_eq!(ping_reply["error"]["code"], UPSTREAM_CODE);
    assert_eq!(ping_reply["error"]["message"], SESSION_LOST);
    assert_eq!(mock.ping_calls.load(Ordering::Acquire), 0);

    gate.release();
    let estop_reply = recv_json(&mut recv).await;
    assert_eq!(estop_reply["id"], 3);
    assert_eq!(estop_reply["error"]["code"], UPSTREAM_CODE);
    assert!(
        estop_reply["error"]["message"]
            .as_str()
            .unwrap()
            .contains("delivery to rcpd is pending"),
        "expected durable pending fallback reply after gate release, got {estop_reply}"
    );

    client_ep.close().await;
    server_ep.close().await;
    let _ = tokio::time::timeout(TEST_STEP, server_task).await;
    rcpd_estop.shut_down().await;
    lease.drain_persist(ESTOP_PERSIST_SHUTDOWN_DRAIN).await;
}

/// A fully read `estop` frame blocked inside `frame_tx.send()` when the reader
/// task is aborted must still be admitted (with `InFlightGuard` held) rather
/// than silently dropped.
#[tokio::test]
async fn fully_read_frame_blocked_in_channel_send_is_admitted_on_reader_abort() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::AcceptAll).await;
    let lease = open_test_lease(dir.path());
    let (shared, desk_key) = paired_shared_trust(0x73, 0x74);
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane =
        Arc::new(RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(rcpd_estop.clone()));

    let (server_ep, client_ep, mut send, mut _recv, server_task) =
        connect_rcp_pair(plane.clone(), 0x73, 0x74, desk_key).await;

    // Hold frame 1 in `serve_session` so `frames` (capacity 1) fills with
    // frame 2 and the reader task blocks in `frame_tx.send()` on frame 3.
    let engage_hold = plane.hold_before_engage_for_test();
    send_json(&mut send, &ping_req(1)).await;
    tokio::time::timeout(TEST_STEP, engage_hold.connected())
        .await
        .expect("serve_session held on frame 1");

    send_json(&mut send, &ping_req(2)).await;
    send_json(&mut send, &estop_req(3, "blocked-in-send")).await;
    tokio::time::timeout(TEST_STEP, plane.wait_frames_read_for_test(3))
        .await
        .expect("reader fully read frame 3 and is blocked in frame_tx.send()");

    // Close the connection while frame 3 is blocked in `frame_tx.send()`.
    // `serve_rcp_connection` aborts `serve_session`, which aborts the reader;
    // `ReadFrame::drop` must admit frame 3 while still holding `InFlightGuard`.
    server_ep.close().await;
    engage_hold.release();
    tokio::time::timeout(TEST_STEP, server_task)
        .await
        .expect("server task finished after close")
        .unwrap();

    rcpd_estop.shut_down().await;
    lease.drain_persist(ESTOP_PERSIST_SHUTDOWN_DRAIN).await;

    assert!(
        lease.holds(),
        "estop blocked in frame_tx.send() must be engaged on reader abort"
    );
    mock.wait_estop_count(1).await;
    assert!(
        lease.latch_file().unwrap().exists(),
        "estop.latch must survive teardown for a frame blocked in frame_tx.send()"
    );
    client_ep.close().await;
}

/// Closing the connection must immediately abort sessions and stop forwarding
/// already-admitted non-estop requests even while another frame is pending in
/// `serve_session`.
#[tokio::test]
async fn close_stops_forwarding_held_non_estop_while_another_frame_is_pending() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path());
    let mock = MockRcpd::start(MockMode::AcceptAll).await;
    let lease = open_test_lease(dir.path());
    let (shared, desk_key) = paired_shared_trust(0x75, 0x76);
    let link = RcpLink {
        addr: mock.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
    let plane =
        Arc::new(RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(rcpd_estop.clone()));

    let (server_ep, client_ep, mut send, mut recv, server_task) =
        connect_rcp_pair(plane.clone(), 0x75, 0x76, desk_key).await;

    send_json(
        &mut send,
        &json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {} }),
    )
    .await;
    let init = recv_json(&mut recv).await;
    assert_eq!(init["id"], 1);
    send_json(
        &mut send,
        &json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
    )
    .await;

    // Hold an already-admitted non-estop (`ping(3)`) right before it is sent
    // to rcpd, and simultaneously hold a pending `estop(4)` in `serve_session`.
    let forward_hold = plane.hold_after_connect_for_test(json!(3));
    send_json(&mut send, &ping_req(3)).await;
    tokio::time::timeout(TEST_STEP, forward_hold.connected())
        .await
        .expect("ping(3) admitted and held before sending to rcpd");

    let engage_hold = plane.hold_before_engage_for_test();
    send_json(&mut send, &estop_req(4, "pending-during-close")).await;
    tokio::time::timeout(TEST_STEP, engage_hold.connected())
        .await
        .expect("estop(4) held before engage");

    // Closing the server endpoint must abort the session immediately (dropping
    // the held ping forward task before it sends) while admitting `estop(4)`.
    server_ep.close().await;
    tokio::time::timeout(TEST_STEP, server_task)
        .await
        .expect("server task aborted immediately on close without waiting on holds")
        .unwrap();

    forward_hold.release();
    engage_hold.release();

    rcpd_estop.shut_down().await;
    lease.drain_persist(ESTOP_PERSIST_SHUTDOWN_DRAIN).await;

    assert_eq!(
        mock.ping_calls.load(Ordering::Acquire),
        0,
        "held non-estop request must not be sent to rcpd after connection close"
    );
    assert!(
        lease.holds(),
        "pending estop must still be admitted via ReadFrame::drop on session abort"
    );
    mock.wait_estop_count(1).await;
    assert!(lease.latch_file().unwrap().exists());
    client_ep.close().await;
}

/// With `--rcp-drain-ms 0` (`RcpLimits::drain == 0`), neither deferred fallback
/// replies nor forwarded tasks waiting on persistence are silently dropped when
/// the desk half-closes its stream: both flush an immediate non-durable reply
/// before the output stream closes.
#[tokio::test]
async fn drain_zero_flushes_deferred_and_forwarded_estop_replies_instead_of_dropping() {
    // Part A: deferred reply (no-upstream path) with drain == 0.
    {
        let dir = tempfile::tempdir().unwrap();
        let gate = PersistGate::new(false);
        let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
        let (shared, desk_key) = paired_shared_trust(0x77, 0x78);
        let limits = RcpLimits {
            drain: Duration::ZERO,
            ..RcpLimits::default()
        };
        let link = RcpLink {
            addr: SocketAddr::from((Ipv4Addr::LOCALHOST, 1)),
            token_file: dir.path().join("missing-token"),
            limits,
        };
        let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
        let plane = Arc::new(
            RcpPlane::new(link, shared, lease.clone())
                .with_rcpd_estop(rcpd_estop.clone())
                .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
        );

        let (server_ep, client_ep, mut send, mut recv, server_task) =
            connect_rcp_pair(plane, 0x77, 0x78, desk_key).await;

        send_json(&mut send, &estop_req(3, "drain-zero-deferred")).await;
        gate.wait_entered().await;
        send.finish().unwrap();

        let reply = recv_json(&mut recv).await;
        assert_eq!(reply["id"], 3);
        assert_eq!(reply["error"]["code"], UPSTREAM_CODE);
        let text = reply["error"]["message"].as_str().unwrap();
        assert!(
            text.contains("may not survive a restart")
                && text.contains("delivery to rcpd is pending"),
            "drain=0 deferred reply must flush non-durable pending wording, got: {text}"
        );

        gate.release();
        client_ep.close().await;
        server_ep.close().await;
        let _ = tokio::time::timeout(TEST_STEP, server_task).await;
        rcpd_estop.shut_down().await;
        lease.drain_persist(ESTOP_PERSIST_SHUTDOWN_DRAIN).await;
    }

    // Part B: forwarded task waiting on persistence (HTTP 500 fallback) with
    // drain == 0.
    {
        let dir = tempfile::tempdir().unwrap();
        let token_file = write_unit_token(dir.path());
        let mock = MockRcpd::start(MockMode::DeskEstop500OpsOk).await;
        let gate = PersistGate::new(false);
        let lease = open_test_lease(dir.path()).with_on_persist_for_test(gate.hook());
        let (shared, desk_key) = paired_shared_trust(0x79, 0x7a);
        let limits = RcpLimits {
            drain: Duration::ZERO,
            ..RcpLimits::default()
        };
        let link = RcpLink {
            addr: mock.addr,
            token_file,
            limits,
        };
        let rcpd_estop = new_test_rcpd_estop(&link, shared.clone(), &lease);
        let plane = Arc::new(
            RcpPlane::new(link, shared, lease.clone())
                .with_rcpd_estop(rcpd_estop.clone())
                .with_estop_persist_wait_for_test(LONG_PERSIST_WAIT),
        );

        let (server_ep, client_ep, mut send, mut recv, server_task) =
            connect_rcp_pair(plane, 0x79, 0x7a, desk_key).await;

        send_json(
            &mut send,
            &json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {} }),
        )
        .await;
        let init = recv_json(&mut recv).await;
        assert_eq!(init["id"], 1);
        send_json(
            &mut send,
            &json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
        )
        .await;

        send_json(&mut send, &estop_req(3, "drain-zero-forward")).await;
        gate.wait_entered().await;
        // Wait until HTTP 500 has triggered the fallback (ops delivery reached
        // mock) so the forward task is now waiting on persistence.
        mock.wait_estop_count(1).await;
        send.finish().unwrap();

        let reply = recv_json(&mut recv).await;
        assert_eq!(reply["id"], 3);
        assert_eq!(reply["error"]["code"], UPSTREAM_CODE);
        let text = reply["error"]["message"].as_str().unwrap();
        assert!(
            text.contains("may not survive a restart")
                && text.contains("delivery to rcpd is pending"),
            "drain=0 forwarded reply must flush non-durable pending wording, got: {text}"
        );

        gate.release();
        client_ep.close().await;
        server_ep.close().await;
        let _ = tokio::time::timeout(TEST_STEP, server_task).await;
        rcpd_estop.shut_down().await;
        lease.drain_persist(ESTOP_PERSIST_SHUTDOWN_DRAIN).await;
    }
}
