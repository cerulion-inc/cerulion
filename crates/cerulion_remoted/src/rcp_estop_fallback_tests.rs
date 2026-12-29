// SPDX-License-Identifier: AGPL-3.0-only
//! Internal unit tests for rcp-plane e-stop fallback delivery covering failure
//! modes that require crate internals (full forward queue, stopped outbound
//! writer, aborted stream before/after 2xx head, 4xx and 5xx HTTP rejections,
//! post-send connection drop, post-send head timeout, and clear-estop races).

use std::convert::Infallible;
use std::net::SocketAddr;
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use cerud::lease::ControlLease;
use cerulion_pairing::format::{AccountId, PublicKey, RobotId, RootSet};
use cerulion_pairing::verify::TrustStore;
use http_body_util::{BodyExt, Full};
use hyper::body::{Bytes, Incoming};
use hyper::service::service_fn;
use hyper::{Method, Request, Response, StatusCode};
use hyper_util::rt::TokioIo;
use serde_json::{json, Value};
use tokio::io::AsyncReadExt;
use tokio::net::TcpListener;
use tokio::sync::{mpsc, Notify, Semaphore};

use super::*;
use crate::device_index::DeviceAccountIndex;

const TEST_STEP: Duration = Duration::from_secs(10);
const TEST_TOKEN: &str = "rcp-fb-unit-token";
const ROTATED_TOKEN: &str = "rcp-fb-unit-token-rotated";

fn write_unit_token(dir: &Path, token: &str) -> PathBuf {
    let path = dir.join("rcp.token");
    std::fs::write(&path, format!("{token}\n")).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }
    path
}

fn empty_shared_trust() -> SharedTrust {
    let root_set = RootSet::new(vec![PublicKey([1; 32])], 1).unwrap();
    let store = TrustStore::provision(
        RobotId([2; 32]),
        PublicKey([3; 32]),
        root_set,
        b"unit-chassis-secret-for-fallback",
        1_000,
    )
    .unwrap();
    SharedTrust::new(store, DeviceAccountIndex::new(), b"unit-mac-key".to_vec())
}

fn estop_message(id: i64) -> RcpMessage {
    let raw = json!({
        "jsonrpc": "2.0",
        "id": id,
        "method": "tools/call",
        "params": { "name": "estop", "arguments": {} }
    })
    .to_string();
    classify_message(raw.as_bytes()).expect("valid estop message")
}

#[derive(Clone, Copy)]
enum FirstConnBehavior {
    Normal,
    FailFirstStatus(StatusCode),
    DropAfterRead,
    HoldHeadAfterRead,
}

/// Stand-in HTTP server recording every `estop` call it accepts.
struct StandInRcpd {
    addr: SocketAddr,
    estop_calls: Arc<AtomicUsize>,
    estop_notified: Arc<Notify>,
    stop: Option<tokio::sync::oneshot::Sender<()>>,
}

impl StandInRcpd {
    async fn start(expected_token: &'static str, first_conn: FirstConnBehavior) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let estop_calls = Arc::new(AtomicUsize::new(0));
        let estop_notified = Arc::new(Notify::new());
        let first_handled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (stop_tx, mut stop_rx) = tokio::sync::oneshot::channel::<()>();

        let calls = estop_calls.clone();
        let notified = estop_notified.clone();
        tokio::spawn(async move {
            let mut held_streams = Vec::new();
            loop {
                tokio::select! {
                    _ = &mut stop_rx => break,
                    accepted = listener.accept() => {
                        let Ok((mut stream, _)) = accepted else { break };
                        let is_first = !first_handled.swap(true, Ordering::AcqRel);
                        if is_first
                            && matches!(
                                first_conn,
                                FirstConnBehavior::DropAfterRead
                                    | FirstConnBehavior::HoldHeadAfterRead
                            )
                        {
                            // Read request bytes so the client has definitely
                            // sent the HTTP request over TCP before we drop or
                            // stall the response head.
                            let mut buf = [0u8; 4096];
                            let _ = stream.read(&mut buf).await;
                            if matches!(first_conn, FirstConnBehavior::HoldHeadAfterRead) {
                                held_streams.push(stream);
                            }
                            continue;
                        }
                        let forced_status = match (is_first, first_conn) {
                            (true, FirstConnBehavior::FailFirstStatus(status)) => Some(status),
                            _ => None,
                        };
                        let calls = calls.clone();
                        let notified = notified.clone();
                        tokio::spawn(async move {
                            let svc = service_fn(move |req: Request<Incoming>| {
                                let calls = calls.clone();
                                let notified = notified.clone();
                                async move {
                                    let auth = req
                                        .headers()
                                        .get(AUTHORIZATION)
                                        .and_then(|v| v.to_str().ok())
                                        .unwrap_or("")
                                        .to_string();
                                    if req.method() == Method::DELETE {
                                        return Ok::<_, Infallible>(
                                            Response::builder()
                                                .status(StatusCode::OK)
                                                .body(Full::new(Bytes::new()))
                                                .unwrap(),
                                        );
                                    }
                                    if let Some(status) = forced_status {
                                        return Ok(Response::builder()
                                            .status(status)
                                            .body(Full::new(Bytes::new()))
                                            .unwrap());
                                    }
                                    if auth != format!("Bearer {expected_token}") {
                                        return Ok(Response::builder()
                                            .status(StatusCode::UNAUTHORIZED)
                                            .body(Full::new(Bytes::new()))
                                            .unwrap());
                                    }
                                    let body = req
                                        .into_body()
                                        .collect()
                                        .await
                                        .unwrap()
                                        .to_bytes();
                                    let v: Value = serde_json::from_slice(&body).unwrap_or(Value::Null);
                                    let method = v.get("method").and_then(Value::as_str).unwrap_or("");
                                    let id = v.get("id").cloned().unwrap_or(Value::Null);
                                    if method == "initialize" {
                                        let resp = json!({
                                            "jsonrpc": "2.0",
                                            "id": id,
                                            "result": {
                                                "protocolVersion": "2025-03-26",
                                                "capabilities": {},
                                                "serverInfo": { "name": "stand-in", "version": "0.1" }
                                            }
                                        });
                                        return Ok(Response::builder()
                                            .status(StatusCode::OK)
                                            .header(CONTENT_TYPE, "application/json")
                                            .header("mcp-session-id", "sid-unit")
                                            .body(Full::new(Bytes::from(resp.to_string())))
                                            .unwrap());
                                    }
                                    if method == "notifications/initialized" {
                                        return Ok(Response::builder()
                                            .status(StatusCode::ACCEPTED)
                                            .body(Full::new(Bytes::new()))
                                            .unwrap());
                                    }
                                    if method == "tools/call"
                                        && v.pointer("/params/name").and_then(Value::as_str)
                                            == Some("estop")
                                    {
                                        calls.fetch_add(1, Ordering::AcqRel);
                                        notified.notify_waiters();
                                        let resp = json!({
                                            "jsonrpc": "2.0",
                                            "id": id,
                                            "result": {
                                                "content": [{
                                                    "type": "text",
                                                    "text": "{\"estopped\":true}"
                                                }]
                                            }
                                        });
                                        return Ok(Response::builder()
                                            .status(StatusCode::OK)
                                            .header(CONTENT_TYPE, "application/json")
                                            .body(Full::new(Bytes::from(resp.to_string())))
                                            .unwrap());
                                    }
                                    Ok(Response::builder()
                                        .status(StatusCode::OK)
                                        .body(Full::new(Bytes::new()))
                                        .unwrap())
                                }
                            });
                            let _ = hyper::server::conn::http1::Builder::new()
                                .serve_connection(TokioIo::new(stream), svc)
                                .await;
                        });
                    }
                }
            }
        });
        Self {
            addr,
            estop_calls,
            estop_notified,
            stop: Some(stop_tx),
        }
    }

    async fn wait_for_estop_calls(&self, expected: usize) {
        tokio::time::timeout(TEST_STEP, async {
            loop {
                if self.estop_calls.load(Ordering::Acquire) >= expected {
                    return;
                }
                self.estop_notified.notified().await;
            }
        })
        .await
        .expect("stand-in rcpd receives estop");
    }
}

impl Drop for StandInRcpd {
    fn drop(&mut self) {
        if let Some(tx) = self.stop.take() {
            let _ = tx.send(());
        }
    }
}

fn build_plane(
    addr: SocketAddr,
    token_file: PathBuf,
    dir: &Path,
) -> (Arc<RcpPlane>, Arc<RcpdEstop>, EstopLease) {
    let link = RcpLink {
        addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let shared = empty_shared_trust();
    let lease = EstopLease::open(
        Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
        dir.join("estop.latch"),
        crate::clock::RemotedClock::fixed(1_000_000),
    );
    let rcpd_estop = Arc::new(RcpdEstop::new_with_epoch(
        &link,
        shared.clone(),
        tokio::runtime::Handle::current(),
        lease.epoch(),
    ));
    let plane =
        Arc::new(RcpPlane::new(link, shared, lease.clone()).with_rcpd_estop(rcpd_estop.clone()));
    (plane, rcpd_estop, lease)
}

#[tokio::test(flavor = "multi_thread")]
async fn failed_handoff_queue_full_starts_delivery_and_reports_pending() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::Normal).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [7u8; 32];
    let caller = caller_identity(&device_key, Some(AccountId([8u8; 32])));
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(plane.clone(), device_key, seq);

    // A capacity-1 channel already full forces `hand_off` to fail.
    let (to_forwarder, _rx) = mpsc::channel::<Admitted>(1);
    to_forwarder
        .try_send(Admitted {
            message: estop_message(1),
            permit: None,
            estop_gen: None,
            estop_fallback: None,
            admitted_lease: None,
        })
        .unwrap();

    let (out_tx, mut out_rx) = mpsc::channel::<Outbound>(4);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(65_536)),
        capacity: 65_536,
    };

    let queued = hand_off(
        &to_forwarder,
        &out,
        estop_message(2),
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    );
    assert!(!queued, "full queue must reject hand_off");

    let reply_frame = out_rx.try_recv().expect("error reply queued");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_QUEUE_FULL_PENDING));

    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn stopped_outbound_writer_starts_delivery_for_queued_estop() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::Normal).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [9u8; 32];
    let caller = caller_identity(&device_key, Some(AccountId([10u8; 32])));
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(plane.clone(), device_key, seq);

    let (to_forwarder, admitted_rx) = mpsc::channel::<Admitted>(4);
    to_forwarder
        .send(Admitted {
            message: estop_message(3),
            permit: None,
            estop_gen: Some((epoch, seq)),
            estop_fallback: Some(guard),
            admitted_lease: None,
        })
        .await
        .unwrap();
    drop(to_forwarder);

    // Drop out_rx so `out.is_closed()` is true when `forwarder` reads the queued estop.
    let (out_tx, out_rx) = mpsc::channel::<Outbound>(4);
    drop(out_rx);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(65_536)),
        capacity: 65_536,
    };

    let upstream = Arc::new(Upstream {
        addr: server.addr,
        head_timeout: Duration::from_secs(5),
        token: TEST_TOKEN.to_string(),
        caller: caller.clone(),
        session_id: Mutex::new(None),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let _ = forwarder(admitted_rx, upstream, out, check).await;

    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn aborted_stream_guard_delivers_when_armed_and_skips_when_disarmed() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::Normal).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [11u8; 32];
    let caller = caller_identity(&device_key, None);
    let (_, seq1) = engage_estop_for_rcp(&lease, &caller);

    // Disarmed guard (simulating abort after `send_request` started) must NOT deliver.
    {
        let mut guard = EstopFallbackGuard::new(plane.clone(), device_key, seq1);
        guard.disarm();
    }
    assert!(
        !rcpd_estop.is_owing(),
        "disarmed guard must not start delivery"
    );
    assert_eq!(server.estop_calls.load(Ordering::Acquire), 0);

    // Armed guard dropped (simulating aborted stream before `send_request`) MUST deliver.
    let (_, seq2) = engage_estop_for_rcp(&lease, &caller);
    {
        let _guard = EstopFallbackGuard::new(plane.clone(), device_key, seq2);
    }
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn http_401_and_500_rejections_both_start_delivery() {
    // Part 1: stream holds stale token -> rcpd answers 401 -> fallback re-reads
    // rotated token file and succeeds.
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), ROTATED_TOKEN);
    let server = StandInRcpd::start(ROTATED_TOKEN, FirstConnBehavior::Normal).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [12u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(plane.clone(), device_key, seq);

    let (out_tx, mut out_rx) = mpsc::channel::<Outbound>(4);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(65_536)),
        capacity: 65_536,
    };
    let stale_upstream = Arc::new(Upstream {
        addr: server.addr,
        head_timeout: Duration::from_secs(5),
        token: TEST_TOKEN.to_string(),
        caller: caller.clone(),
        session_id: Mutex::new(Some("sid-stale".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller: caller.clone(),
    });

    let _ = forward(
        stale_upstream,
        estop_message(4),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await;

    let reply_frame = out_rx.recv().await.expect("401 error reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(
        reply["error"]["message"],
        json!(ESTOP_HTTP_REJECTED_PENDING)
    );

    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;

    // Part 2: HTTP 500 does not confirm rcpd dispatched the estop, so fallback
    // starts under the same generation and reaches rcpd on retry.
    let dir500 = tempfile::tempdir().unwrap();
    let token_file_500 = write_unit_token(dir500.path(), TEST_TOKEN);
    let server500 = StandInRcpd::start(
        TEST_TOKEN,
        FirstConnBehavior::FailFirstStatus(StatusCode::INTERNAL_SERVER_ERROR),
    )
    .await;
    let (plane500, rcpd_estop_500, lease500) =
        build_plane(server500.addr, token_file_500, dir500.path());
    let (epoch500, seq500) = engage_estop_for_rcp(&lease500, &caller);
    let guard500 = EstopFallbackGuard::new(plane500.clone(), device_key, seq500);
    let (out_tx, mut out_rx) = mpsc::channel::<Outbound>(4);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(65_536)),
        capacity: 65_536,
    };
    let up500 = Arc::new(Upstream {
        addr: server500.addr,
        head_timeout: Duration::from_secs(5),
        token: TEST_TOKEN.to_string(),
        caller: caller.clone(),
        session_id: Mutex::new(Some("sid-500".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check500 = Arc::new(SendCheck {
        plane: plane500.clone(),
        device_key,
        caller,
    });

    let _ = forward(
        up500,
        estop_message(5),
        out,
        false,
        check500,
        None,
        Some((epoch500, seq500)),
        Some(guard500),
        None,
    )
    .await;

    let reply_frame = out_rx.recv().await.expect("500 error reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(
        reply["error"]["message"],
        json!(ESTOP_HTTP_REJECTED_PENDING)
    );
    server500.wait_for_estop_calls(1).await;
    rcpd_estop_500.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn post_send_connection_drop_starts_delivery_and_reports_pending() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::DropAfterRead).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [14u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(plane.clone(), device_key, seq);

    let (out_tx, mut out_rx) = mpsc::channel::<Outbound>(4);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(65_536)),
        capacity: 65_536,
    };
    let upstream = Arc::new(Upstream {
        addr: server.addr,
        head_timeout: Duration::from_secs(5),
        token: TEST_TOKEN.to_string(),
        caller: caller.clone(),
        session_id: Mutex::new(Some("sid-drop".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let _ = forward(
        upstream,
        estop_message(6),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await;

    let reply_frame = out_rx.recv().await.expect("post-send drop reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(
        reply["error"]["message"],
        json!(ESTOP_FORWARD_FAILED_PENDING)
    );
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn post_send_head_timeout_starts_delivery_and_reports_pending() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::HoldHeadAfterRead).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [15u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(plane.clone(), device_key, seq);

    let (out_tx, mut out_rx) = mpsc::channel::<Outbound>(4);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(65_536)),
        capacity: 65_536,
    };
    let upstream = Arc::new(Upstream {
        addr: server.addr,
        head_timeout: Duration::from_millis(80),
        token: TEST_TOKEN.to_string(),
        caller: caller.clone(),
        session_id: Mutex::new(Some("sid-timeout".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let _ = forward(
        upstream,
        estop_message(7),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await;

    let reply_frame = out_rx.recv().await.expect("post-send head timeout reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(
        reply["error"]["message"],
        json!(ESTOP_FORWARD_FAILED_PENDING)
    );
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn clear_estop_race_before_fallback_decision_suppresses_stale_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::Normal).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [13u8; 32];
    let caller = caller_identity(&device_key, None);
    let (_, seq1) = engage_estop_for_rcp(&lease, &caller);

    // Case 1: clear-estop already committed in EstopLease before fallback runs.
    lease.clear().expect("clear-estop commits");
    assert_eq!(
        plane.deliver_estop_fallback(&device_key, seq1),
        FallbackStatus::Superseded
    );
    assert!(!rcpd_estop.is_owing());

    // Case 2: even if lease check passed, RcpdEstop's generation fence stops
    // stale seq <= cleared_through_gen.
    let (_, seq2) = engage_estop_for_rcp(&lease, &caller);
    rcpd_estop
        .fence
        .cleared_through_gen
        .fetch_max(seq2, Ordering::AcqRel);
    assert_eq!(
        plane.deliver_estop_fallback(&device_key, seq2),
        FallbackStatus::Superseded
    );
    assert!(!rcpd_estop.is_owing());
    assert_eq!(server.estop_calls.load(Ordering::Acquire), 0);
    rcpd_estop.shut_down().await;
}
