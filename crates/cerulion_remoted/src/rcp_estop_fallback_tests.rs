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
    SseDelayedHealthyEstop(i64, Duration),
    SseSupersededEstop(i64),
    SseIsErrorEstop(i64),
    SseJsonRpcErrorAfterRelease(i64),
    JsonRpcErrorAfterRelease(i64),
    StatusAfterRelease(StatusCode),
    JsonRpcError(i64),
    JsonIsErrorEstop(i64),
    SseHoldUntilReleased,
}

async fn write_json_response(stream: &mut tokio::net::TcpStream, body: &str) {
    let frame = format!(
        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
        body.len(),
        body
    );
    let _ = stream.write_all(frame.as_bytes()).await;
    let _ = stream.flush().await;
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
    estop_reasons: Arc<Mutex<Vec<String>>>,
    estop_notified: Arc<Notify>,
    first_conn_read: Arc<Notify>,
    release_first_body: Arc<Notify>,
    stop: Option<tokio::sync::oneshot::Sender<()>>,
}

impl StandInRcpd {
    async fn start(expected_token: &'static str, first_conn: FirstConnBehavior) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let estop_calls = Arc::new(AtomicUsize::new(0));
        let estop_reasons = Arc::new(Mutex::new(Vec::new()));
        let estop_notified = Arc::new(Notify::new());
        let first_conn_read = Arc::new(Notify::new());
        let release_first_body = Arc::new(Notify::new());
        let first_handled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (stop_tx, mut stop_rx) = tokio::sync::oneshot::channel::<()>();

        let calls = estop_calls.clone();
        let reasons = estop_reasons.clone();
        let notified = estop_notified.clone();
        let first_read = first_conn_read.clone();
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
                            first_read.notify_one();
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
                                FirstConnBehavior::SseDelayedHealthyEstop(id, delay) => {
                                    let _ = stream
                                        .write_all(
                                            b"HTTP/1.1 200 OK\r\n\
                                              Content-Type: text/event-stream\r\n\
                                              Transfer-Encoding: chunked\r\n\r\n",
                                        )
                                        .await;
                                    let _ = stream.flush().await;
                                    let calls = calls.clone();
                                    let notified = notified.clone();
                                    tokio::spawn(async move {
                                        tokio::time::sleep(delay).await;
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
                                        let chunk = format!("data: {payload}\n\n");
                                        let frame = format!(
                                            "{:x}\r\n{}\r\n0\r\n\r\n",
                                            chunk.len(),
                                            chunk
                                        );
                                        let _ = stream.write_all(frame.as_bytes()).await;
                                        let _ = stream.flush().await;
                                        drop(stream);
                                    });
                                }
                                FirstConnBehavior::SseIsErrorEstop(id) => {
                                    let payload = json!({
                                        "jsonrpc": "2.0",
                                        "id": id,
                                        "result": {
                                            "isError": true,
                                            "content": [{
                                                "type": "text",
                                                "text": "{\"error\":{\"code\":\"journal_busy\",\"message\":\"busy\"},\"estopped\":false}"
                                            }]
                                        }
                                    })
                                    .to_string();
                                    write_sse_single_event(&mut stream, &payload, false).await;
                                    drop(stream);
                                }
                                FirstConnBehavior::SseJsonRpcErrorAfterRelease(id) => {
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
                                        let payload = json!({
                                            "jsonrpc": "2.0",
                                            "id": id,
                                            "error": { "code": -32000, "message": "late error" }
                                        })
                                        .to_string();
                                        let chunk = format!("data: {payload}\n\n");
                                        let frame = format!(
                                            "{:x}\r\n{}\r\n0\r\n\r\n",
                                            chunk.len(),
                                            chunk
                                        );
                                        let _ = stream.write_all(frame.as_bytes()).await;
                                        let _ = stream.flush().await;
                                        drop(stream);
                                    });
                                }
                                FirstConnBehavior::JsonRpcErrorAfterRelease(id) => {
                                    let release = release.clone();
                                    tokio::spawn(async move {
                                        release.notified().await;
                                        let payload = json!({
                                            "jsonrpc": "2.0",
                                            "id": id,
                                            "error": { "code": -32000, "message": "late json error" }
                                        })
                                        .to_string();
                                        write_json_response(&mut stream, &payload).await;
                                        drop(stream);
                                    });
                                }
                                FirstConnBehavior::StatusAfterRelease(status) => {
                                    let release = release.clone();
                                    tokio::spawn(async move {
                                        release.notified().await;
                                        let frame = format!(
                                            "HTTP/1.1 {} {}\r\nContent-Length: 0\r\n\r\n",
                                            status.as_u16(),
                                            status.canonical_reason().unwrap_or("Status")
                                        );
                                        let _ = stream.write_all(frame.as_bytes()).await;
                                        let _ = stream.flush().await;
                                        drop(stream);
                                    });
                                }
                                FirstConnBehavior::JsonRpcError(id) => {
                                    let payload = json!({
                                        "jsonrpc": "2.0",
                                        "id": id,
                                        "error": { "code": -32000, "message": "json worker failed" }
                                    })
                                    .to_string();
                                    write_json_response(&mut stream, &payload).await;
                                    drop(stream);
                                }
                                FirstConnBehavior::JsonIsErrorEstop(id) => {
                                    let payload = json!({
                                        "jsonrpc": "2.0",
                                        "id": id,
                                        "result": {
                                            "isError": true,
                                            "content": [{
                                                "type": "text",
                                                "text": "{\"error\":{\"code\":\"journal_busy\",\"message\":\"busy\"},\"estopped\":false}"
                                            }]
                                        }
                                    })
                                    .to_string();
                                    write_json_response(&mut stream, &payload).await;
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
                        let reasons = reasons.clone();
                        let notified = notified.clone();
                        tokio::spawn(async move {
                            let svc = service_fn(move |req: Request<Incoming>| {
                                let calls = calls.clone();
                                let reasons = reasons.clone();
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
                                        if let Some(reason) = v
                                            .pointer("/params/arguments/reason")
                                            .and_then(Value::as_str)
                                        {
                                            reasons
                                                .lock()
                                                .unwrap_or_else(PoisonError::into_inner)
                                                .push(reason.to_string());
                                        }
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
            estop_reasons,
            estop_notified,
            first_conn_read,
            release_first_body,
            stop: Some(stop_tx),
        }
    }

    fn estop_reasons(&self) -> Vec<String> {
        self.estop_reasons
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    async fn wait_for_first_conn_read(&self) {
        tokio::time::timeout(TEST_STEP, self.first_conn_read.notified())
            .await
            .expect("stand-in rcpd reads first connection request");
    }

    async fn wait_for_estop_calls(&self, expected: usize) {
        tokio::time::timeout(TEST_STEP, async {
            loop {
                let notified = self.estop_notified.notified();
                tokio::pin!(notified);
                notified.as_mut().enable();
                if self.estop_calls.load(Ordering::Acquire) >= expected {
                    return;
                }
                notified.await;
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
    build_plane_with_body_timeout(addr, token_file, dir, OPS_ESTOP_ANSWER)
}

fn build_plane_with_body_timeout(
    addr: SocketAddr,
    token_file: PathBuf,
    dir: &Path,
    estop_body_timeout: Duration,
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
    let plane = Arc::new(
        RcpPlane::new(link, shared, lease.clone())
            .with_rcpd_estop(rcpd_estop.clone())
            .with_estop_body_timeout_for_test(estop_body_timeout),
    );
    (plane, rcpd_estop, lease)
}

fn test_guard(plane: Arc<RcpPlane>, device_key: [u8; 32], seq: u64) -> EstopFallbackGuard {
    EstopFallbackGuard::new(plane, device_key, seq, Cow::Borrowed(OPS_ESTOP_REASON))
        .expect("plane with RcpdEstop must create an EstopFallbackGuard")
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
    lease.wait_for_persist(seq).await.unwrap();
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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
        let mut guard = test_guard(plane.clone(), device_key, seq1);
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
        let _guard = test_guard(plane.clone(), device_key, seq2);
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
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard500 = test_guard(plane500.clone(), device_key, seq500);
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
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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
        plane.deliver_estop_fallback(&device_key, seq1, Cow::Borrowed(OPS_ESTOP_REASON)),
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
        plane.deliver_estop_fallback(&device_key, seq2, Cow::Borrowed(OPS_ESTOP_REASON)),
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
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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

    let reply_frame = out_rx.recv().await.expect("fallback pending reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(12));
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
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
    let (plane, rcpd_estop, lease) = build_plane_with_body_timeout(
        server.addr,
        token_file,
        dir.path(),
        Duration::from_millis(80),
    );

    let device_key = [19u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq_relay);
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

    let reply_frame = out_rx.recv().await.expect("fallback pending reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(16));
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
    assert!(out_rx.try_recv().is_err());
    server.wait_for_estop_calls(1).await;

    // Direct single-shot guard check: second trigger_once returns the stored
    // winning status without starting a second delivery, and Drop is a no-op.
    let (_, seq_direct) = engage_estop_for_rcp(&lease, &caller);
    let mut direct_guard = test_guard(plane.clone(), device_key, seq_direct);
    assert_eq!(direct_guard.trigger_once(), Some(FallbackStatus::Pending));
    assert_eq!(direct_guard.trigger_once(), Some(FallbackStatus::Pending));
    drop(direct_guard);

    // A disarmed guard still returns None from trigger_once.
    let (_, seq_disarmed) = engage_estop_for_rcp(&lease, &caller);
    let mut disarmed_guard = test_guard(plane.clone(), device_key, seq_disarmed);
    disarmed_guard.disarm();
    assert_eq!(disarmed_guard.trigger_once(), None);
    drop(disarmed_guard);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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
    let guard = test_guard(plane.clone(), device_key, seq);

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

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_slow_healthy_estop_past_head_timeout_delivers_once_unchanged() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    // SSE head arrives immediately; confirming result arrives after 400 ms,
    // well past the 80 ms head_timeout but far below OPS_ESTOP_ANSWER (10 s).
    let server = StandInRcpd::start(
        TEST_TOKEN,
        FirstConnBehavior::SseDelayedHealthyEstop(20, Duration::from_millis(400)),
    )
    .await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [25u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);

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
        session_id: Mutex::new(Some("sid-sse-slow-ok".into())),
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
        estop_message(20),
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

    let reply_frame = out_rx
        .recv()
        .await
        .expect("confirming SSE estop result must be relayed unchanged");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(20));
    assert!(
        reply.get("error").is_none(),
        "got unexpected error: {reply}"
    );
    assert_eq!(
        reply
            .pointer("/result/content/0/text")
            .and_then(Value::as_str),
        Some("{\"estopped\":true}")
    );
    assert!(out_rx.try_recv().is_err());
    assert!(
        !rcpd_estop.is_owing(),
        "slow healthy estop must not start fallback"
    );
    assert_eq!(
        server.estop_calls.load(Ordering::Acquire),
        1,
        "stand-in must see only the forwarded estop, no fallback"
    );
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_drains_held_rcp_estop_and_delivers_fallback() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseHoldUntilReleased).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [26u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);

    let (out_tx, _out_rx) = mpsc::channel::<Outbound>(4);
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
        session_id: Mutex::new(Some("sid-shutdown-drain".into())),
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
        estop_message(21),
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
    let relay_task = tokio::spawn(relay);

    let (drain_tx, drain_rx) = tokio::sync::oneshot::channel();
    rcpd_estop.set_on_drain_start_for_test(drain_tx);
    let rcpd_for_shutdown = rcpd_estop.clone();
    let shutdown_task = tokio::spawn(async move {
        rcpd_for_shutdown.shut_down().await;
    });

    tokio::time::timeout(TEST_STEP, drain_rx)
        .await
        .expect("drain start seam")
        .expect("drain sender");
    // Fail the held stream while drain is running.
    server.release_first_body.notify_one();
    tokio::time::timeout(TEST_STEP, shutdown_task)
        .await
        .expect("shutdown completes within bound")
        .expect("shutdown join");
    assert!(
        server.estop_calls.load(Ordering::Acquire) >= 1,
        "shutdown must wait for the fallback estop to reach rcpd before returning"
    );
    let _ = relay_task.await;
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_hands_off_held_rcp_estop_before_connection_ends() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseHoldAfterHead).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [27u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);

    let (out_tx, _out_rx) = mpsc::channel::<Outbound>(4);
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
        session_id: Mutex::new(Some("sid-shutdown-handoff".into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });

    // Keep the relay task alive and held throughout `shut_down()` (matching
    // daemon.rs where `RcpdEstop::shut_down` runs before detached connection
    // tasks are dropped).
    let relay = forward(
        upstream,
        estop_message(22),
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
    let relay_task = tokio::spawn(relay);

    let started = tokio::time::Instant::now();
    rcpd_estop.shut_down().await;
    assert!(
        started.elapsed() < Duration::from_secs(2),
        "shutdown should hand off and deliver fallback promptly, took {:?}",
        started.elapsed()
    );
    assert_eq!(
        server.estop_calls.load(Ordering::Acquire),
        1,
        "stand-in must receive the handed-off fallback estop before shutdown returns"
    );
    relay_task.abort();
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_does_not_wait_after_confirmed_rcp_estop() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseHealthyEstop(23)).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [28u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);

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
        session_id: Mutex::new(Some("sid-shutdown-confirmed".into())),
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
        estop_message(23),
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
    let _ = out_rx.recv().await.expect("confirming reply");

    let started = tokio::time::Instant::now();
    rcpd_estop.shut_down().await;
    assert!(
        started.elapsed() < Duration::from_millis(500),
        "confirmed estop must release shutdown accounting immediately, took {:?}",
        started.elapsed()
    );
    assert_eq!(server.estop_calls.load(Ordering::Acquire), 1);
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_is_error_result_replies_pending_and_starts_delivery() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseIsErrorEstop(24)).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [29u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);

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
        session_id: Mutex::new(Some("sid-sse-iserr".into())),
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
        estop_message(24),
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

    let reply_frame = out_rx.recv().await.expect("fallback pending reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(24));
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
    assert!(out_rx.try_recv().is_err());
    server.wait_for_estop_calls(1).await;
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn json_200_error_and_is_error_reply_pending_and_start_delivery() {
    for (id, behavior) in [
        (25, FirstConnBehavior::JsonRpcError(25)),
        (26, FirstConnBehavior::JsonIsErrorEstop(26)),
    ] {
        let dir = tempfile::tempdir().unwrap();
        let token_file = write_unit_token(dir.path(), TEST_TOKEN);
        let server = StandInRcpd::start(TEST_TOKEN, behavior).await;
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

        let device_key = [30u8; 32];
        let caller = caller_identity(&device_key, None);
        let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
        let guard = test_guard(plane.clone(), device_key, seq);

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
            session_id: Mutex::new(Some("sid-json-err".into())),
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
            estop_message(id),
            out,
            false,
            check,
            None,
            Some((epoch, seq)),
            Some(guard),
            None,
        )
        .await
        .expect("200 JSON head must return a relay future");
        relay.await;

        let reply_frame = out_rx.recv().await.expect("fallback pending reply");
        let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
        assert_eq!(reply["id"], json!(id));
        assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
        assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
        assert!(out_rx.try_recv().is_err());
        server.wait_for_estop_calls(1).await;
        rcpd_estop.shut_down().await;
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn sse_200_error_after_clear_estop_replies_superseded_without_fallback() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(
        TEST_TOKEN,
        FirstConnBehavior::SseJsonRpcErrorAfterRelease(27),
    )
    .await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [31u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);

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
        session_id: Mutex::new(Some("sid-sse-err-sup".into())),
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
        estop_message(27),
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

    lease.clear().expect("clear-estop commits");
    server.release_first_body.notify_one();
    relay.await;

    let reply_frame = out_rx.recv().await.expect("superseded refusal reply");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(27));
    assert_eq!(reply["error"]["code"], json!(DENIED_CODE));
    assert_eq!(reply["error"]["message"], json!(ESTOP_SUPERSEDED_REFUSAL));
    assert!(out_rx.try_recv().is_err());
    assert!(!rcpd_estop.is_owing());
    assert_eq!(server.estop_calls.load(Ordering::Acquire), 0);
    rcpd_estop.shut_down().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn standalone_plane_relays_rcpd_error_unchanged_without_body_cutoff() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::SseJsonRpcError(28)).await;
    let link = RcpLink {
        addr: server.addr,
        token_file,
        limits: RcpLimits::default(),
    };
    let shared = empty_shared_trust();
    let lease = EstopLease::open(
        Arc::new(Mutex::new(ControlLease::new(1_000_000_000))),
        dir.path().join("estop.latch"),
        crate::clock::RemotedClock::fixed(1_000_000),
    );
    // Standalone plane: no `with_rcpd_estop`.
    let plane = Arc::new(RcpPlane::new(link, shared, lease.clone()));

    let device_key = [32u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = EstopFallbackGuard::new(
        plane.clone(),
        device_key,
        seq,
        Cow::Borrowed(OPS_ESTOP_REASON),
    );
    assert!(
        guard.is_none(),
        "standalone plane without RcpdEstop must not create EstopFallbackGuard"
    );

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
        session_id: Mutex::new(Some("sid-standalone".into())),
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
        estop_message(28),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        guard,
        None,
    )
    .await
    .expect("200 SSE head must return a relay future");
    relay.await;

    let reply_frame = out_rx.recv().await.expect("relayed original error");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(28));
    assert_eq!(reply["error"]["code"], json!(-32000));
    assert_eq!(reply["error"]["message"], json!("rcpd worker failed"));
    assert!(out_rx.try_recv().is_err());
}

#[tokio::test(flavor = "multi_thread")]
async fn fallback_carries_desk_estop_reason_and_handles_overlong_or_non_string_reason() {
    let overlong = "x".repeat(260);
    let overlong_msg = json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": "tools/call",
        "params": { "name": "estop", "arguments": { "reason": overlong } }
    })
    .to_string();
    let extracted_overlong = extract_estop_reason(overlong_msg.as_bytes());
    assert_eq!(extracted_overlong.chars().count(), ESTOP_REASON_MAX_CHARS);

    let non_string_msg = json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "tools/call",
        "params": { "name": "estop", "arguments": { "reason": 12345 } }
    })
    .to_string();
    assert_eq!(
        extract_estop_reason(non_string_msg.as_bytes()),
        OPS_ESTOP_REASON
    );

    let empty_msg = json!({
        "jsonrpc": "2.0",
        "id": 3,
        "method": "tools/call",
        "params": { "name": "estop", "arguments": { "reason": "   \n\t" } }
    })
    .to_string();
    assert_eq!(extract_estop_reason(empty_msg.as_bytes()), OPS_ESTOP_REASON);

    let control_msg = json!({
        "jsonrpc": "2.0",
        "id": 4,
        "method": "tools/call",
        "params": { "name": "estop", "arguments": { "reason": "arm\x1b[2Jhit" } }
    })
    .to_string();
    let sanitized = extract_estop_reason(control_msg.as_bytes());
    assert!(!sanitized.contains('\x1b'));
    assert!(sanitized.contains("arm"));
    assert!(sanitized.contains("hit"));

    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::Normal).await;
    let device_key = [33u8; 32];
    let caller = caller_identity(&device_key, None);

    // 1. Custom desk reason reaches rcpd.
    {
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file.clone(), dir.path());
        let (_, seq) = engage_estop_for_rcp(&lease, &caller);
        assert_eq!(
            plane.deliver_estop_fallback(
                &device_key,
                seq,
                Cow::Owned("operator panic button".into()),
            ),
            FallbackStatus::Pending
        );
        server.wait_for_estop_calls(1).await;
        rcpd_estop.shut_down().await;
    }

    // 2. Overlong desk reason is bounded to ESTOP_REASON_MAX_CHARS and delivered.
    {
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file.clone(), dir.path());
        let (_, seq) = engage_estop_for_rcp(&lease, &caller);
        assert_eq!(
            plane.deliver_estop_fallback(&device_key, seq, extracted_overlong.clone()),
            FallbackStatus::Pending
        );
        server.wait_for_estop_calls(2).await;
        rcpd_estop.shut_down().await;
    }

    // 3. Non-string reason falls back to OPS_ESTOP_REASON and still delivers.
    {
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());
        let (_, seq) = engage_estop_for_rcp(&lease, &caller);
        assert_eq!(
            plane.deliver_estop_fallback(
                &device_key,
                seq,
                extract_estop_reason(non_string_msg.as_bytes()),
            ),
            FallbackStatus::Pending
        );
        server.wait_for_estop_calls(3).await;
        rcpd_estop.shut_down().await;
    }

    let reasons = server.estop_reasons();
    assert_eq!(reasons.len(), 3);
    assert_eq!(reasons[0], "operator panic button");
    assert_eq!(reasons[1], extracted_overlong);
    assert_eq!(reasons[2], OPS_ESTOP_REASON);
}

fn test_forward_ctx(
    plane: &Arc<RcpPlane>,
    addr: SocketAddr,
    device_key: [u8; 32],
    caller: String,
    sid: &str,
) -> (
    Outlet,
    mpsc::Receiver<Outbound>,
    Arc<Upstream>,
    Arc<SendCheck>,
) {
    let (out_tx, out_rx) = mpsc::channel::<Outbound>(8);
    let out = Outlet {
        tx: out_tx,
        budget: Arc::new(Semaphore::new(65_536)),
        capacity: 65_536,
    };
    let upstream = Arc::new(Upstream {
        addr,
        head_timeout: Duration::from_secs(2),
        token: TEST_TOKEN.to_string(),
        caller: caller.clone(),
        session_id: Mutex::new(Some(sid.into())),
        protocol: Mutex::new(None),
        lost: Notify::new(),
    });
    let check = Arc::new(SendCheck {
        plane: plane.clone(),
        device_key,
        caller,
    });
    (out, out_rx, upstream, check)
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_handoff_preserves_pending_and_superseded_replies_for_sse_json_and_202() {
    // (a) Held SSE response: shutdown hands off first, then rcpd sends a
    // JSON-RPC error over SSE. Desk must get the pending reply, not rcpd's
    // original error or the unavailable text.
    {
        let dir = tempfile::tempdir().unwrap();
        let token_file = write_unit_token(dir.path(), TEST_TOKEN);
        let server = StandInRcpd::start(
            TEST_TOKEN,
            FirstConnBehavior::SseJsonRpcErrorAfterRelease(40),
        )
        .await;
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

        let device_key = [40u8; 32];
        let caller = caller_identity(&device_key, None);
        let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
        let guard = test_guard(plane.clone(), device_key, seq);
        let (out, mut out_rx, upstream, check) =
            test_forward_ctx(&plane, server.addr, device_key, caller, "sid-sh-sse");

        let relay = forward(
            upstream,
            estop_message(40),
            out,
            false,
            check,
            None,
            Some((epoch, seq)),
            Some(guard),
            None,
        )
        .await
        .expect("200 SSE head returns a relay future");

        // Shutdown hands off the armed slot before rcpd writes the SSE error.
        rcpd_estop.shut_down().await;
        server.wait_for_estop_calls(1).await;

        server.release_first_body.notify_one();
        relay.await;

        let reply_frame = tokio::time::timeout(TEST_STEP, out_rx.recv())
            .await
            .expect("desk reply arrives")
            .expect("desk reply frame");
        let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
        assert_eq!(reply["id"], json!(40));
        assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
        assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
        assert!(out_rx.try_recv().is_err(), "exactly one reply to desk");
        assert_eq!(server.estop_calls.load(Ordering::Acquire), 1);
    }

    // (b) Held JSON response: shutdown hands off first, then rcpd sends a
    // JSON-RPC error over application/json. Desk must get the pending reply.
    {
        let dir = tempfile::tempdir().unwrap();
        let token_file = write_unit_token(dir.path(), TEST_TOKEN);
        let server =
            StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::JsonRpcErrorAfterRelease(41)).await;
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

        let device_key = [41u8; 32];
        let caller = caller_identity(&device_key, None);
        let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
        let guard = test_guard(plane.clone(), device_key, seq);
        let (out, mut out_rx, upstream, check) =
            test_forward_ctx(&plane, server.addr, device_key, caller, "sid-sh-json");

        let forward_task = tokio::spawn(async move {
            if let Some(relay) = forward(
                upstream,
                estop_message(41),
                out,
                false,
                check,
                None,
                Some((epoch, seq)),
                Some(guard),
                None,
            )
            .await
            {
                relay.await;
            }
        });

        server.wait_for_first_conn_read().await;
        rcpd_estop.shut_down().await;
        server.wait_for_estop_calls(1).await;

        server.release_first_body.notify_one();
        forward_task.await.unwrap();

        let reply_frame = tokio::time::timeout(TEST_STEP, out_rx.recv())
            .await
            .expect("desk reply arrives")
            .expect("desk reply frame");
        let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
        assert_eq!(reply["id"], json!(41));
        assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
        assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
        assert!(out_rx.try_recv().is_err(), "exactly one reply to desk");
        assert_eq!(server.estop_calls.load(Ordering::Acquire), 1);
    }

    // (c) Held head: shutdown hands off first, then rcpd answers HTTP 202.
    // Desk must get the pending reply (not silence and not unavailable).
    {
        let dir = tempfile::tempdir().unwrap();
        let token_file = write_unit_token(dir.path(), TEST_TOKEN);
        let server = StandInRcpd::start(
            TEST_TOKEN,
            FirstConnBehavior::StatusAfterRelease(StatusCode::ACCEPTED),
        )
        .await;
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

        let device_key = [42u8; 32];
        let caller = caller_identity(&device_key, None);
        let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
        let guard = test_guard(plane.clone(), device_key, seq);
        let (out, mut out_rx, upstream, check) =
            test_forward_ctx(&plane, server.addr, device_key, caller, "sid-sh-202");

        let forward_task = tokio::spawn(async move {
            let relay = forward(
                upstream,
                estop_message(42),
                out,
                false,
                check,
                None,
                Some((epoch, seq)),
                Some(guard),
                None,
            )
            .await;
            assert!(relay.is_none(), "HTTP 202 returns no relay future");
        });

        server.wait_for_first_conn_read().await;
        rcpd_estop.shut_down().await;
        server.wait_for_estop_calls(1).await;

        server.release_first_body.notify_one();
        forward_task.await.unwrap();

        let reply_frame = tokio::time::timeout(TEST_STEP, out_rx.recv())
            .await
            .expect("desk reply arrives")
            .expect("desk reply frame");
        let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
        assert_eq!(reply["id"], json!(42));
        assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
        assert_eq!(reply["error"]["message"], json!(ESTOP_BODY_FAILED_PENDING));
        assert!(out_rx.try_recv().is_err(), "exactly one reply to desk");
        assert_eq!(server.estop_calls.load(Ordering::Acquire), 1);
    }

    // (d) Newer clear-estop supersedes the generation before shutdown hands off
    // the slot: desk must receive the superseded refusal and no fallback runs.
    {
        let dir = tempfile::tempdir().unwrap();
        let token_file = write_unit_token(dir.path(), TEST_TOKEN);
        let server = StandInRcpd::start(
            TEST_TOKEN,
            FirstConnBehavior::SseJsonRpcErrorAfterRelease(43),
        )
        .await;
        let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

        let device_key = [43u8; 32];
        let caller = caller_identity(&device_key, None);
        let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
        let guard = test_guard(plane.clone(), device_key, seq);
        let (out, mut out_rx, upstream, check) = test_forward_ctx(
            &plane,
            server.addr,
            device_key,
            caller.clone(),
            "sid-sh-sup",
        );

        let relay = forward(
            upstream,
            estop_message(43),
            out,
            false,
            check,
            None,
            Some((epoch, seq)),
            Some(guard),
            None,
        )
        .await
        .expect("200 SSE head returns a relay future");

        // Clear the latch before shutdown hands off the slot.
        let cleared = lease.clear().expect("clear succeeds");
        assert!(cleared.previous_by.is_some());

        rcpd_estop.shut_down().await;
        server.release_first_body.notify_one();
        relay.await;

        let reply_frame = tokio::time::timeout(TEST_STEP, out_rx.recv())
            .await
            .expect("desk reply arrives")
            .expect("desk reply frame");
        let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
        assert_eq!(reply["id"], json!(43));
        assert_eq!(reply["error"]["code"], json!(DENIED_CODE));
        assert_eq!(reply["error"]["message"], json!(ESTOP_SUPERSEDED_REFUSAL));
        assert!(out_rx.try_recv().is_err(), "exactly one reply to desk");
        assert_eq!(
            server.estop_calls.load(Ordering::Acquire),
            0,
            "superseded generation must not start fallback delivery"
        );
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn admit_estop_while_draining_sends_only_fallback_and_not_forwarded_original() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::Normal).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    // Pin shutdown inside its drain window via a second in-flight guard so
    // pending_rcp_estops.draining is true when our estop is admitted.
    let (drain_tx, drain_rx) = tokio::sync::oneshot::channel();
    rcpd_estop.set_on_drain_start_for_test(drain_tx);
    let pin = rcpd_estop.in_flight_guard();
    let shutdown_task = {
        let rcpd_estop = rcpd_estop.clone();
        tokio::spawn(async move {
            rcpd_estop.shut_down().await;
        })
    };
    tokio::time::timeout(TEST_STEP, drain_rx)
        .await
        .expect("shutdown enters drain window")
        .unwrap();

    let device_key = [44u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    // Admitting while draining hands off fallback immediately and marks the
    // slot Triggered(Pending).
    let guard = test_guard(plane.clone(), device_key, seq);
    let (out, mut out_rx, upstream, check) =
        test_forward_ctx(&plane, server.addr, device_key, caller, "sid-sh-drain");

    let relay = forward(
        upstream,
        estop_message(44),
        out,
        false,
        check,
        None,
        Some((epoch, seq)),
        Some(guard),
        None,
    )
    .await;
    assert!(
        relay.is_none(),
        "already-handed-off estop must not be forwarded"
    );

    drop(pin);
    tokio::time::timeout(TEST_STEP, shutdown_task)
        .await
        .expect("shutdown completes")
        .unwrap();

    let reply_frame = tokio::time::timeout(TEST_STEP, out_rx.recv())
        .await
        .expect("desk reply arrives")
        .expect("desk reply frame");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(44));
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(
        reply["error"]["message"],
        json!(ESTOP_FORWARD_FAILED_PENDING)
    );
    assert!(out_rx.try_recv().is_err(), "exactly one reply to desk");
    assert_eq!(
        server.estop_calls.load(Ordering::Acquire),
        1,
        "stand-in must see only the fallback estop, not the forwarded original"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_handoff_before_send_skips_original_forward_and_replies_pending() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = write_unit_token(dir.path(), TEST_TOKEN);
    let server = StandInRcpd::start(TEST_TOKEN, FirstConnBehavior::Normal).await;
    let (plane, rcpd_estop, lease) = build_plane(server.addr, token_file, dir.path());

    let device_key = [45u8; 32];
    let caller = caller_identity(&device_key, None);
    let (epoch, seq) = engage_estop_for_rcp(&lease, &caller);
    let guard = test_guard(plane.clone(), device_key, seq);
    let hold = plane.hold_after_connect_for_test(json!(45));
    let (out, mut out_rx, upstream, check) =
        test_forward_ctx(&plane, server.addr, device_key, caller, "sid-sh-hold");

    let forward_task = tokio::spawn(async move {
        let relay = forward(
            upstream,
            estop_message(45),
            out,
            false,
            check,
            None,
            Some((epoch, seq)),
            Some(guard),
            None,
        )
        .await;
        assert!(
            relay.is_none(),
            "handoff before send must skip forwarding the original request"
        );
    });

    tokio::time::timeout(TEST_STEP, hold.connected())
        .await
        .expect("estop connects and pauses at after_connect_for_test");

    // Shutdown sweep takes over the unsent slot and delivers via fallback.
    rcpd_estop.shut_down().await;
    server.wait_for_estop_calls(1).await;

    // Release the held forward; begin_send must see Triggered(Pending) and
    // skip sender.send_request.
    hold.release();
    tokio::time::timeout(TEST_STEP, forward_task)
        .await
        .expect("forward task exits cleanly")
        .unwrap();

    let reply_frame = tokio::time::timeout(TEST_STEP, out_rx.recv())
        .await
        .expect("desk reply arrives")
        .expect("desk reply frame");
    let reply: Value = serde_json::from_slice(&reply_frame.frame).unwrap();
    assert_eq!(reply["id"], json!(45));
    assert_eq!(reply["error"]["code"], json!(UPSTREAM_CODE));
    assert_eq!(
        reply["error"]["message"],
        json!(ESTOP_FORWARD_FAILED_PENDING)
    );
    assert!(out_rx.try_recv().is_err(), "exactly one reply to desk");
    assert_eq!(
        server.estop_calls.load(Ordering::Acquire),
        1,
        "stand-in must see only the fallback estop, never the forwarded original"
    );
}
