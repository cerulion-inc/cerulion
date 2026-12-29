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
use tokio::io::{AsyncReadExt, AsyncWriteExt};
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
    SseTruncatedAfterHead,
    SseEmptyBody,
    SseHoldAfterHead,
    SseJsonRpcError(i64),
    SseJsonRpcErrorThenTruncate(i64),
    SseHealthyEstop(i64),
    SseSupersededEstop(i64),
    SseHoldUntilReleased,
}

async fn write_sse_single_event(
    stream: &mut tokio::net::TcpStream,
    event_json: &str,
    truncate_after: bool,
) {
    let chunk = format!("data: {event_json}\n\n");
    let frame = if truncate_after {
        format!(
            "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nTransfer-Encoding: chunked\r\n\r\n{:x}\r\n{}\r\n",
            chunk.len(),
            chunk
        )
    } else {
        format!(
            "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nContent-Length: {}\r\n\r\n{}",
            chunk.len(),
            chunk
        )
    };
    let _ = stream.write_all(frame.as_bytes()).await;
    let _ = stream.flush().await;
}

/// Stand-in HTTP server recording every `estop` call it accepts.
struct StandInRcpd {
    addr: SocketAddr,
    estop_calls: Arc<AtomicUsize>,
    estop_notified: Arc<Notify>,
    release_first_body: Arc<Notify>,
    stop: Option<tokio::sync::oneshot::Sender<()>>,
}

impl StandInRcpd {
    async fn start(expected_token: &'static str, first_conn: FirstConnBehavior) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let estop_calls = Arc::new(AtomicUsize::new(0));
        let estop_notified = Arc::new(Notify::new());
        let release_first_body = Arc::new(Notify::new());
        let first_handled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (stop_tx, mut stop_rx) = tokio::sync::oneshot::channel::<()>();

        let calls = estop_calls.clone();
        let notified = estop_notified.clone();
        let release = release_first_body.clone();
        tokio::spawn(async move {
            let mut held_streams = Vec::new();
            loop {
                tokio::select! {
                    _ = &mut stop_rx => break,
                    accepted = listener.accept() => {
                        let Ok((mut stream, _)) = accepted else { break };
                        let is_first = !first_handled.swap(true, Ordering::AcqRel);
                        if is_first
                            && !matches!(
                                first_conn,
                                FirstConnBehavior::Normal | FirstConnBehavior::FailFirstStatus(_)
                            )
                        {
                            // Read request bytes so the client has definitely
                            // sent the HTTP request over TCP before we respond,
                            // drop, or stall.
                            let mut buf = [0u8; 4096];
                            let _ = stream.read(&mut buf).await;
                            match first_conn {
                                FirstConnBehavior::HoldHeadAfterRead => {
                                    held_streams.push(stream);
                                }
                                FirstConnBehavior::SseTruncatedAfterHead => {
                                    let _ = stream
                                        .write_all(
                                            b"HTTP/1.1 200 OK\r\n\
                                              Content-Type: text/event-stream\r\n\
                                              Transfer-Encoding: chunked\r\n\r\n",
                                        )
                                        .await;
                                    let _ = stream.flush().await;
                                    drop(stream);
                                }
                                FirstConnBehavior::SseEmptyBody => {
                                    let _ = stream
                                        .write_all(
                                            b"HTTP/1.1 200 OK\r\n\
                                              Content-Type: text/event-stream\r\n\
                                              Content-Length: 0\r\n\r\n",
                                        )
                                        .await;
                                    let _ = stream.flush().await;
                                    drop(stream);
                                }
                                FirstConnBehavior::SseHoldAfterHead => {
                                    let _ = stream
                                        .write_all(
                                            b"HTTP/1.1 200 OK\r\n\
                                              Content-Type: text/event-stream\r\n\
                                              Transfer-Encoding: chunked\r\n\r\n",
                                        )
                                        .await;
                                    let _ = stream.flush().await;
                                    held_streams.push(stream);
                                }
                                FirstConnBehavior::SseHoldUntilReleased => {
                                    let _ = stream
                                        .write_all(
                                            b"HTTP/1.1 200 OK\r\n\
                                              Content-Type: text/event-stream\r\n\
                                              Transfer-Encoding: chunked\r\n\r\n",
                                        )
                                        .await;
                                    let _ = stream.flush().await;
                                    let release = release.clone();
                                    tokio::spawn(async move {
                                        release.notified().await;
                                        drop(stream);
                                    });
                                }
                                FirstConnBehavior::SseJsonRpcError(id) => {
                                    let payload = json!({
                                        "jsonrpc": "2.0",
                                        "id": id,
                                        "error": { "code": -32000, "message": "rcpd worker failed" }
                                    })
                                    .to_string();
                                    write_sse_single_event(&mut stream, &payload, false).await;
                                    drop(stream);
                                }
                                FirstConnBehavior::SseJsonRpcErrorThenTruncate(id) => {
                                    let payload = json!({
                                        "jsonrpc": "2.0",
                                        "id": id,
                                        "error": { "code": -32000, "message": "rcpd worker failed" }
                                    })
                                    .to_string();
                                    write_sse_single_event(&mut stream, &payload, true).await;
                                    drop(stream);
                                }
                                FirstConnBehavior::SseHealthyEstop(id) => {
                                    calls.fetch_add(1, Ordering::AcqRel);
                                    notified.notify_waiters();
                                    let payload = json!({
                                        "jsonrpc": "2.0",
                                        "id": id,
                                        "result": {
                                            "content": [{
                                                "type": "text",
                                                "text": "{\"estopped\":true}"
                                            }]
                                        }
                                    })
                                    .to_string();
                                    write_sse_single_event(&mut stream, &payload, false).await;
                                    drop(stream);
                                }
                                FirstConnBehavior::SseSupersededEstop(id) => {
                                    let payload = json!({
                                        "jsonrpc": "2.0",
                                        "id": id,
                                        "result": {
                                            "isError": true,
                                            "content": [{
                                                "type": "text",
                                                "text": "{\"error\":{\"code\":\"estop_superseded\",\"message\":\"this e-stop was superseded by a newer clear-estop\"},\"estopped\":false}"
                                            }]
                                        }
                                    })
                                    .to_string();
                                    write_sse_single_event(&mut stream, &payload, false).await;
                                    drop(stream);
                                }
                                _ => {}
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
            release_first_body,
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

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_truncated_body_before_estop_response_starts_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseTruncatedAfterHead).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [16u8; 32];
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
        session_id: Mutex::new(Some("sid-sse-trunc".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(10),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("truncated SSE body reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert!(
        reply["error"]["message"]
            .as_str()
            .unwrap_or("")
            .contains("delivery to rcpd is pending"),
        "truncated 200 SSE body must report pending delivery, got: {reply}"
    );
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_empty_body_without_estop_response_starts_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseEmptyBody).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [17u8; 32];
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
        session_id: Mutex::new(Some("sid-sse-empty".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(11),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("empty SSE body reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_json_rpc_error_response_starts_delivery_without_duplicate_reply() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseJsonRpcError(12)).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [18u8; 32];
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
        session_id: Mutex::new(Some("sid-sse-err".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(12),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("relayed JSON-RPC error");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(12));
    assert_eq!(reply["error"]["code"], json!(-32000));
    // Must not send a second reply for an id that already got one.
    assert!(out_rx.try_recv().is_err());
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_body_timeout_without_estop_response_starts_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseHoldAfterHead).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [19u8; 32];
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
        session_id: Mutex::new(Some("sid-sse-timeout".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(13),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("SSE body timeout reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_desk_disconnect_before_estop_response_starts_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseHoldAfterHead).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [20u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(plane.clone(), device_key, seq);

    let (out_tx, out_rx) = mpsc::channel::<Outbound>(4);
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
        session_id: Mutex::new(Some("sid-sse-disc".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(14),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");

    // Simulate desk disconnect after the 200 head and before the estop response.
    drop(out_rx);
    tokio::time::timeout(Duration::from_secs(2), relay)
        .await
        .expect("relay must exit promptly on desk disconnect");

    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_healthy_estop_response_delivers_once_without_fallback() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseHealthyEstop(15)).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [21u8; 32];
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
        session_id: Mutex::new(Some("sid-sse-ok".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(15),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("healthy SSE estop reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(15));
    assert!(reply.get("result").is_some(), "expected result: {reply}");
    assert!(
        !rcpd_estop.is_owing(),
        "healthy SSE estop must not start fallback delivery"
    );
    assert_eq!(
        server.estop_calls.load(Ordering::Acquire),
        1,
        "rcpd must receive the healthy estop exactly once"
    );
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn fallback_guard_is_single_shot_across_multiple_relay_failures() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(
        TEST_TOKEN,
        FirstConnBehavior::SseJsonRpcErrorThenTruncate(16),
    )
    .await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [22u8; 32];
    let caller = caller_identity(&device_key, None);

    // Combined relay failures (JSON-RPC error followed by truncated chunked
    // body and guard drop): triggers fallback once, relays error once, sends no
    // duplicate reply.
    let (epoch, seq_relay) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(plane.clone(), device_key, seq_relay);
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
        session_id: Mutex::new(Some("sid-sse-multi".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller: caller.clone(),
    });

    let relay = forward(
        upstream,
        estop_message(16),
        out,
        false,
        check,
        None,
        Some((epoch, seq_relay)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("relayed JSON-RPC error");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(16));
    assert_eq!(reply["error"]["code"], json!(-32000));
    assert!(out_rx.try_recv().is_err());
    server.wait_for_estop_calls(1).await;

    // Direct single-shot guard check: second trigger_once and Drop are no-ops.
    let (_, seq_direct) = engage_estop_for_rcp(&lease, &caller);
    let mut direct_guard = EstopFallbackGuard::new(plane.clone(), device_key, seq_direct);
    assert_eq!(direct_guard.trigger_once(), Some(FallbackStatus::Pending));
    assert_eq!(direct_guard.trigger_once(), None);
    drop(direct_guard);

    server.wait_for_estop_calls(2).await;
    rcpd_estop.shut_down().await;
    assert_eq!(
        server.estop_calls.load(Ordering::Acquire),
        2,
        "each estop must trigger at most one fallback delivery"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn clear_estop_before_delayed_body_failure_suppresses_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseHoldUntilReleased).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [23u8; 32];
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
        session_id: Mutex::new(Some("sid-sse-clear".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(17),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");

    // clear-estop commits while the SSE body is still in flight.
    lease.clear().expect("clear-estop commits");
    // Now the delayed SSE body fails (closes without a response).
    server.release_first_body.notify_one();
    relay.await;

    let reply_frame = out_rx.recv().await.expect("superseded reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["error"]["code"], json!(DENIED_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_SUPERSEDED_REFUSAL));
    assert!(!rcpd_estop.is_owing());
    assert_eq!(server.estop_calls.load(Ordering::Acquire), 0);
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_superseded_estop_result_starts_no_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseSupersededEstop(18)).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [24u8; 32];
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
        session_id: Mutex::new(Some("sid-sse-sup".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    let relay = forward(
        upstream,
        estop_message(18),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("superseded SSE result");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(18));
    assert_eq!(reply["result"]["isError"], json!(true));
    assert!(
        !rcpd_estop.is_owing(),
        "estop_superseded result must not start fallback delivery"
    );
    assert_eq!(server.estop_calls.load(Ordering::Acquire), 0);
    rcpd_estop.shut_down().await;
}
