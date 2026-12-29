// SPDX-License-Identifier: AGPL-3.0-only
//! Public HTTP acceptance tests for `estop` with malformed or repeated optional
//! headers (`x-cerulion-caller`, `x-cerulion-estop-gen`, and control-lease
//! headers).

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use cerulion_core::message::ShmMessage;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{TransportConfig, TransportManager};
use cerulion_rcpd::caller::{
    CALLER_HEADER, ESTOP_GEN_HEADER, FENCING_TOKEN_HEADER, LEASE_BLOCKED_HEADER,
    LEASE_CLEAR_GEN_HEADER, LEASE_ID_HEADER, LEASE_REMAINING_MS_HEADER,
};
use cerulion_rcpd::http::{BearerToken, HttpServer};
use cerulion_rcpd::journal::Journal;
use cerulion_rcpd::manifest::RcpManifest;
use cerulion_rcpd::observer::GraphSource;
use cerulion_rcpd::server::RcpServer;
use cerulion_rcpd::tools::{latch_path, ReceiptLock, ToolHost, ESTOP_CLEAR_TOOL, ESTOP_TOOL};
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

const TOKEN: &str = "fixture-token-estop-headers";
const TIMEOUT: Duration = Duration::from_secs(15);
const INITIALIZE: &str = r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"probe","version":"0"}}}"#;
const INITIALIZED: &str = r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#;

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct StandInGraph {
    stop: Arc<AtomicBool>,
    frames: Arc<Mutex<Vec<Value>>>,
    thread: Option<JoinHandle<()>>,
}

impl StandInGraph {
    fn spawn(mgr: Arc<TransportManager>, calls_topic: String, results_topic: String) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let frames = Arc::new(Mutex::new(Vec::new()));
        let (stop_c, frames_c) = (Arc::clone(&stop), Arc::clone(&frames));
        let (ready_tx, ready_rx) = mpsc::channel();
        let thread = std::thread::spawn(move || {
            let calls = mgr.create_subscriber(&calls_topic).expect("sub calls");
            let mut results = mgr
                .create_publisher_simple(&results_topic, MaxSliceLen::const_new(4096))
                .expect("pub results");
            ready_tx.send(()).expect("ready");
            while !stop_c.load(Ordering::Relaxed) {
                let mut got = false;
                calls
                    .try_receive(|msg| {
                        got = true;
                        let reader = RosString::build_reader(msg.payload());
                        let frame: Value =
                            serde_json::from_str(reader.data().expect("utf8")).expect("json");
                        let reply = json!({
                            "call_id": frame["call_id"],
                            "ok": true,
                            "tool": frame["tool"],
                        });
                        frames_c.lock().expect("lock").push(frame);
                        let mut proxy = results.loan_proxy::<RosString>().expect("loan");
                        proxy.set_data(&reply.to_string()).expect("set_data");
                    })
                    .expect("try_receive");
                if !got {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
        });
        ready_rx.recv_timeout(TIMEOUT).expect("graph ready");
        Self {
            stop,
            frames,
            thread: Some(thread),
        }
    }

    fn frames(&self) -> Vec<Value> {
        self.frames.lock().expect("lock").clone()
    }

    fn estop_frames(&self) -> Vec<Value> {
        self.frames()
            .into_iter()
            .filter(|f| f["tool"] == ESTOP_TOOL)
            .collect()
    }
}

impl Drop for StandInGraph {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

struct Harness {
    _dir: tempfile::TempDir,
    addr: std::net::SocketAddr,
    session_id: String,
    receipts: PathBuf,
    latch: PathBuf,
    graph: StandInGraph,
    stop_tx: Option<tokio::sync::oneshot::Sender<()>>,
    serving: Option<tokio::task::JoinHandle<()>>,
}

impl Harness {
    async fn start(tag: &str) -> Self {
        let dir = tempfile::tempdir().expect("tempdir");
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let prefix = format!("rcpd_estop_hdr_{tag}_{}_{n}", std::process::id());
        let calls_topic = format!("/{prefix}/calls");
        let results_topic = format!("/{prefix}/results");
        let yaml = format!(
            "robot: test_bot\n\
journal:\n  calls_topic: {calls_topic}\n  results_topic: {results_topic}\n\
tools:\n  - name: arm.step\n    description: Step.\n    safety_class: reversible\n    timeout_ms: 5000\n    input_schema:\n      type: object\n      properties:\n        q: {{ type: number }}\n      required: [q]\n"
        );
        let manifest_path = dir.path().join("rcp.yaml");
        std::fs::write(&manifest_path, &yaml).expect("write manifest");
        let manifest = RcpManifest::load_full(&manifest_path).expect("manifest");
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: prefix,
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("init isolated transport manager");

        let graph = StandInGraph::spawn(mgr.clone(), calls_topic, results_topic);

        let receipts = dir.path().join("state/receipts.jsonl");
        let latch = latch_path(&receipts);
        let latch_flag = Arc::new(AtomicBool::new(false));
        let lock = ReceiptLock::acquire(&receipts).expect("receipt lock");
        let journal = Journal::spawn(
            mgr.clone(),
            manifest.journal.clone(),
            manifest.state.clone(),
            latch_flag.clone(),
        )
        .expect("journal");
        let host = Arc::new(
            ToolHost::open(manifest.tools.clone(), journal, latch_flag, &receipts, lock)
                .expect("host"),
        );
        let feed = GraphSource::new(mgr, manifest.identity).feed();
        let state = manifest.state;

        let token = BearerToken::from_env_value(Some(TOKEN.into())).expect("token");
        let server =
            HttpServer::bind_serving("127.0.0.1:0".parse().expect("addr"), token, move || {
                RcpServer::with_tools(feed.clone(), host.clone(), state.clone())
            })
            .await
            .expect("bind");
        let addr = server.local_addr().expect("local_addr");
        let (stop_tx, stop_rx) = tokio::sync::oneshot::channel::<()>();
        let serving = tokio::spawn(server.serve(async {
            let _ = stop_rx.await;
        }));

        let init = raw_post(addr, Some(TOKEN), None, &[], INITIALIZE).await;
        assert_eq!(init.status, 200, "initialize failed: {init:?}");
        let session_id = init
            .header("mcp-session-id")
            .expect("mcp-session-id header")
            .to_string();

        let note = raw_post(addr, Some(TOKEN), Some(&session_id), &[], INITIALIZED).await;
        assert!(
            note.status == 200 || note.status == 202,
            "notifications/initialized failed: {note:?}"
        );

        Self {
            _dir: dir,
            addr,
            session_id,
            receipts,
            latch,
            graph,
            stop_tx: Some(stop_tx),
            serving: Some(serving),
        }
    }

    async fn call_raw_with_headers(
        &self,
        bearer: Option<&str>,
        extra_headers: &[(&str, &str)],
        body: &str,
    ) -> HttpReply {
        raw_post(
            self.addr,
            bearer,
            Some(&self.session_id),
            extra_headers,
            body,
        )
        .await
    }

    async fn call_tool(
        &self,
        id: u64,
        name: &str,
        arguments: Value,
        extra_headers: &[(&str, &str)],
    ) -> HttpReply {
        let body = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": {
                "name": name,
                "arguments": arguments,
            }
        })
        .to_string();
        self.call_raw_with_headers(Some(TOKEN), extra_headers, &body)
            .await
    }

    async fn shutdown(mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(());
        }
        if let Some(handle) = self.serving.take() {
            let _ = handle.await;
        }
    }
}

#[derive(Debug)]
struct HttpReply {
    status: u16,
    headers: Vec<(String, String)>,
    body: String,
}

impl HttpReply {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(name))
            .map(|(_, v)| v.as_str())
    }

    fn jsonrpc(&self) -> Value {
        let content_type = self.header("content-type").unwrap_or("");
        if content_type.contains("text/event-stream") {
            let mut last = None;
            for line in self.body.lines() {
                if let Some(data) = line.strip_prefix("data:") {
                    let trimmed = data.trim();
                    if !trimmed.is_empty() {
                        last = Some(
                            serde_json::from_str::<Value>(trimmed)
                                .unwrap_or_else(|e| panic!("invalid SSE JSON {trimmed:?}: {e}")),
                        );
                    }
                }
            }
            last.unwrap_or_else(|| panic!("no SSE data frame in body: {:?}", self.body))
        } else {
            serde_json::from_str(&self.body)
                .unwrap_or_else(|e| panic!("invalid JSON body {:?}: {e}", self.body))
        }
    }
}

async fn raw_post(
    addr: std::net::SocketAddr,
    bearer: Option<&str>,
    session_id: Option<&str>,
    extra_headers: &[(&str, &str)],
    body: &str,
) -> HttpReply {
    let mut stream = TcpStream::connect(addr).await.expect("connect");
    let mut req = format!(
        "POST /mcp HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\
         Content-Type: application/json\r\nAccept: application/json, text/event-stream\r\n"
    );
    if let Some(tok) = bearer {
        req.push_str(&format!("Authorization: Bearer {tok}\r\n"));
    }
    if let Some(sid) = session_id {
        req.push_str(&format!("Mcp-Session-Id: {sid}\r\n"));
    }
    for (k, v) in extra_headers {
        req.push_str(&format!("{k}: {v}\r\n"));
    }
    req.push_str(&format!("Content-Length: {}\r\n\r\n{body}", body.len()));
    stream.write_all(req.as_bytes()).await.expect("write");

    let mut raw = Vec::new();
    tokio::time::timeout(TIMEOUT, stream.read_to_end(&mut raw))
        .await
        .expect("read timeout")
        .expect("read");

    let split = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .expect("HTTP header separator");
    let head = String::from_utf8_lossy(&raw[..split]);
    let mut lines = head.split("\r\n");
    let status_line = lines.next().expect("status line");
    let status = status_line
        .split_whitespace()
        .nth(1)
        .expect("status code")
        .parse::<u16>()
        .expect("u16 status");
    let mut headers = Vec::new();
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            headers.push((k.trim().to_string(), v.trim().to_string()));
        }
    }
    let body_bytes = &raw[split + 4..];
    let is_chunked = headers.iter().any(|(k, v)| {
        k.eq_ignore_ascii_case("transfer-encoding") && v.to_ascii_lowercase().contains("chunked")
    });
    let body = if is_chunked {
        decode_chunked(body_bytes)
    } else {
        String::from_utf8_lossy(body_bytes).into_owned()
    };
    HttpReply {
        status,
        headers,
        body,
    }
}

fn decode_chunked(mut bytes: &[u8]) -> String {
    let mut out = Vec::new();
    while let Some(pos) = bytes.windows(2).position(|w| w == b"\r\n") {
        let size_str = std::str::from_utf8(&bytes[..pos])
            .expect("chunk size utf8")
            .split(';')
            .next()
            .unwrap_or("")
            .trim();
        let size = usize::from_str_radix(size_str, 16).expect("hex chunk size");
        bytes = &bytes[pos + 2..];
        if size == 0 {
            break;
        }
        out.extend_from_slice(&bytes[..size]);
        bytes = &bytes[size + 2..];
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn tool_result_payload(rpc: &Value) -> Value {
    assert!(
        rpc.get("error").is_none(),
        "expected JSON-RPC result, got error: {rpc}"
    );
    let text = rpc["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or_else(|| panic!("missing text content in {rpc}"));
    serde_json::from_str(text).unwrap_or_else(|e| panic!("invalid tool JSON {text:?}: {e}"))
}

fn assert_invalid_params(reply: &HttpReply, context: &str) {
    assert_eq!(
        reply.status, 200,
        "{context}: expected HTTP 200, got {reply:?}"
    );
    let rpc = reply.jsonrpc();
    assert_eq!(
        rpc["error"]["code"].as_i64(),
        Some(-32602),
        "{context}: expected JSON-RPC -32602 invalid_params, got {rpc}"
    );
}

async fn assert_estop_latches_with_headers(tag: &str, headers: &[(&str, &str)]) {
    let h = Harness::start(tag).await;
    let reply = h
        .call_tool(10, ESTOP_TOOL, json!({ "reason": tag }), headers)
        .await;
    assert_eq!(reply.status, 200, "{tag}: expected HTTP 200, got {reply:?}");
    let rpc = reply.jsonrpc();
    assert_ne!(
        rpc["result"]["isError"].as_bool(),
        Some(true),
        "{tag}: estop returned tool error: {rpc}"
    );
    let payload = tool_result_payload(&rpc);
    assert_eq!(payload["estopped"], Value::Bool(true), "{tag}: {payload}");
    assert_eq!(
        payload["graph_acknowledged"],
        Value::Bool(true),
        "{tag}: {payload}"
    );
    assert!(
        h.latch.exists(),
        "{tag}: latch file {} must exist after estop",
        h.latch.display()
    );
    assert_eq!(
        h.graph.estop_frames().len(),
        1,
        "{tag}: expected 1 estop frame published to graph"
    );

    // Motion must be refused while latched.
    let step = h.call_tool(11, "arm.step", json!({ "q": 1.0 }), &[]).await;
    let step_rpc = step.jsonrpc();
    assert_eq!(step_rpc["result"]["isError"], Value::Bool(true));
    let step_payload = tool_result_payload(&step_rpc);
    assert_eq!(step_payload["error"]["code"], json!("estopped"));

    h.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn authenticated_estop_latches_with_malformed_or_repeated_caller_header() {
    assert_estop_latches_with_headers("caller_bad", &[(CALLER_HEADER, "bad caller value")]).await;
    assert_estop_latches_with_headers(
        "caller_dup",
        &[
            (CALLER_HEADER, "iroh:ab/account:cd"),
            (CALLER_HEADER, "iroh:ef"),
        ],
    )
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn authenticated_estop_latches_with_malformed_or_repeated_estop_gen_header() {
    assert_estop_latches_with_headers("gen_bad", &[(ESTOP_GEN_HEADER, "not-a-gen")]).await;
    assert_estop_latches_with_headers(
        "gen_dup",
        &[
            (ESTOP_GEN_HEADER, "0000000000000001:1"),
            (ESTOP_GEN_HEADER, "0000000000000001:2"),
        ],
    )
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn authenticated_estop_latches_with_malformed_or_repeated_lease_headers() {
    // Fencing token 0.
    assert_estop_latches_with_headers(
        "lease_zero",
        &[(LEASE_ID_HEADER, "lease-1"), (FENCING_TOKEN_HEADER, "0")],
    )
    .await;

    // Non-numeric fencing token.
    assert_estop_latches_with_headers(
        "lease_nonnum",
        &[
            (LEASE_ID_HEADER, "lease-1"),
            (FENCING_TOKEN_HEADER, "not-a-number"),
        ],
    )
    .await;

    // "/" in lease id.
    assert_estop_latches_with_headers(
        "lease_slash",
        &[(LEASE_ID_HEADER, "bad/lease"), (FENCING_TOKEN_HEADER, "1")],
    )
    .await;

    // Repeated lease header.
    assert_estop_latches_with_headers(
        "lease_dup",
        &[
            (LEASE_ID_HEADER, "lease-1"),
            (LEASE_ID_HEADER, "lease-2"),
            (FENCING_TOKEN_HEADER, "1"),
        ],
    )
    .await;

    // Malformed remaining_ms, clear_gen, blocked, and conflicting lease headers.
    assert_estop_latches_with_headers(
        "lease_rem_bad",
        &[
            (LEASE_ID_HEADER, "lease-1"),
            (FENCING_TOKEN_HEADER, "1"),
            (LEASE_REMAINING_MS_HEADER, "not-ms"),
        ],
    )
    .await;
    assert_estop_latches_with_headers("lease_clear_bad", &[(LEASE_CLEAR_GEN_HEADER, "not-a-u64")])
        .await;
    assert_estop_latches_with_headers(
        "lease_blocked_bad",
        &[(LEASE_BLOCKED_HEADER, "bad reason with spaces")],
    )
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn valid_caller_and_valid_lease_on_estop_keep_current_behavior() {
    let h = Harness::start("valid_caller_lease").await;
    let reply = h
        .call_tool(
            10,
            ESTOP_TOOL,
            json!({ "reason": "valid-headers" }),
            &[
                (CALLER_HEADER, "iroh:ab/account:cd"),
                (LEASE_ID_HEADER, "lease-1"),
                (FENCING_TOKEN_HEADER, "1"),
            ],
        )
        .await;
    assert_eq!(reply.status, 200);
    let payload = tool_result_payload(&reply.jsonrpc());
    assert_eq!(payload["estopped"], Value::Bool(true));
    assert!(h.latch.exists());

    let estop_frames = h.graph.estop_frames();
    assert_eq!(estop_frames.len(), 1);
    assert_eq!(estop_frames[0]["caller"], json!("iroh:ab/account:cd"));

    let entries = cerud::receipt::read_all(&h.receipts).expect("receipts");
    assert!(
        entries
            .iter()
            .any(|e| e.verb == ESTOP_TOOL && e.caller == "iroh:ab/account:cd"),
        "expected estop receipt under valid caller"
    );

    h.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn estop_with_valid_stale_generation_is_still_superseded() {
    let h = Harness::start("stale_gen").await;

    // Engage at epoch 1, seq 1.
    let engage = h
        .call_tool(
            10,
            ESTOP_TOOL,
            json!({ "reason": "first" }),
            &[(ESTOP_GEN_HEADER, "0000000000000001:1")],
        )
        .await;
    assert_eq!(
        tool_result_payload(&engage.jsonrpc())["estopped"],
        json!(true)
    );
    assert!(h.latch.exists());

    // Clear at epoch 1, seq 2.
    let clear = h
        .call_tool(
            11,
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "clear" }),
            &[(ESTOP_GEN_HEADER, "0000000000000001:2")],
        )
        .await;
    assert_eq!(
        tool_result_payload(&clear.jsonrpc())["estopped"],
        json!(false)
    );
    assert!(!h.latch.exists());

    // Stale estop at epoch 1, seq 1 must be refused as superseded and not re-latch.
    let stale = h
        .call_tool(
            12,
            ESTOP_TOOL,
            json!({ "reason": "stale" }),
            &[(ESTOP_GEN_HEADER, "0000000000000001:1")],
        )
        .await;
    let stale_rpc = stale.jsonrpc();
    assert_eq!(stale_rpc["result"]["isError"], Value::Bool(true));
    let stale_payload = tool_result_payload(&stale_rpc);
    assert_eq!(stale_payload["error"]["code"], json!("estop_superseded"));
    assert_eq!(stale_payload["estopped"], Value::Bool(false));
    assert!(
        !h.latch.exists(),
        "stale estop must not recreate latch file"
    );
    assert_eq!(
        h.graph.estop_frames().len(),
        1,
        "stale estop must not publish a second estop frame"
    );

    // Motion still succeeds because rcpd is not latched.
    let step = h.call_tool(13, "arm.step", json!({ "q": 2.0 }), &[]).await;
    let step_rpc = step.jsonrpc();
    assert_ne!(step_rpc["result"]["isError"].as_bool(), Some(true));

    h.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn unauthenticated_estop_is_refused_with_401_and_does_not_latch() {
    let h = Harness::start("unauth").await;
    let body = json!({
        "jsonrpc": "2.0",
        "id": 10,
        "method": "tools/call",
        "params": {
            "name": ESTOP_TOOL,
            "arguments": { "reason": "unauth" },
        }
    })
    .to_string();

    let missing = h
        .call_raw_with_headers(None, &[(CALLER_HEADER, "bad caller value")], &body)
        .await;
    assert_eq!(missing.status, 401);

    let wrong = h
        .call_raw_with_headers(
            Some("wrong-token"),
            &[(LEASE_ID_HEADER, "bad/lease"), (FENCING_TOKEN_HEADER, "0")],
            &body,
        )
        .await;
    assert_eq!(wrong.status, 401);

    assert!(!h.latch.exists(), "unauthenticated estop must not latch");
    assert_eq!(
        h.graph.estop_frames().len(),
        0,
        "unauthenticated estop must not publish frames"
    );

    // Authenticated motion still works.
    let step = h.call_tool(11, "arm.step", json!({ "q": 1.0 }), &[]).await;
    assert_ne!(step.jsonrpc()["result"]["isError"].as_bool(), Some(true));

    h.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn other_tools_and_non_exact_estop_names_still_reject_malformed_headers() {
    let h = Harness::start("other_tools").await;

    // estop_clear still rejects malformed caller, estop-gen, and lease headers.
    for (label, headers) in [
        (
            "estop_clear bad caller",
            vec![(CALLER_HEADER, "bad caller")],
        ),
        ("estop_clear bad gen", vec![(ESTOP_GEN_HEADER, "not-a-gen")]),
        (
            "estop_clear bad lease",
            vec![(LEASE_ID_HEADER, "bad/lease"), (FENCING_TOKEN_HEADER, "0")],
        ),
    ] {
        let reply = h
            .call_tool(20, ESTOP_CLEAR_TOOL, json!({ "reason": "x" }), &headers)
            .await;
        assert_invalid_params(&reply, label);
    }

    // Manifest tool arm.step still rejects malformed caller, estop-gen, and lease headers.
    for (label, headers) in [
        ("arm.step bad caller", vec![(CALLER_HEADER, "bad caller")]),
        ("arm.step bad gen", vec![(ESTOP_GEN_HEADER, "not-a-gen")]),
        (
            "arm.step bad lease",
            vec![(LEASE_ID_HEADER, "lease-1"), (FENCING_TOKEN_HEADER, "0")],
        ),
    ] {
        let reply = h
            .call_tool(21, "arm.step", json!({ "q": 1.0 }), &headers)
            .await;
        assert_invalid_params(&reply, label);
    }

    // Tool names that differ in case, prefix, or contain "estop" must not relax header checks.
    for name in ["ESTOP", "Estop", "estop_other", "my_estop", "estop "] {
        let reply = h
            .call_tool(22, name, json!({}), &[(CALLER_HEADER, "bad caller value")])
            .await;
        assert_invalid_params(&reply, name);
    }

    // Missing or non-string tool name is rejected by JSON-RPC deserialization before call_tool.
    let missing_name = json!({
        "jsonrpc": "2.0",
        "id": 23,
        "method": "tools/call",
        "params": { "arguments": {} }
    })
    .to_string();
    let reply = h
        .call_raw_with_headers(
            Some(TOKEN),
            &[(CALLER_HEADER, "bad caller value")],
            &missing_name,
        )
        .await;
    assert_eq!(reply.status, 200);
    assert!(
        reply.jsonrpc()["error"]["code"].is_i64(),
        "missing tool name must return a JSON-RPC error: {}",
        reply.jsonrpc()
    );

    let non_string_name = json!({
        "jsonrpc": "2.0",
        "id": 24,
        "method": "tools/call",
        "params": { "name": 123, "arguments": {} }
    })
    .to_string();
    let reply = h
        .call_raw_with_headers(
            Some(TOKEN),
            &[(CALLER_HEADER, "bad caller value")],
            &non_string_name,
        )
        .await;
    assert_eq!(reply.status, 200);
    assert!(
        reply.jsonrpc()["error"]["code"].is_i64(),
        "non-string tool name must return a JSON-RPC error: {}",
        reply.jsonrpc()
    );

    assert!(!h.latch.exists());
    assert_eq!(h.graph.frames().len(), 0);

    h.shutdown().await;
}

type Headers<'a> = &'a [(&'a str, &'a str)];

const DESK: (&str, &str) = (CALLER_HEADER, "iroh:ab12/account:cd34");
const OPAQUE: Headers = &[(ESTOP_GEN_HEADER, "not-a-gen")];

fn gen_header(epoch: u64, seq: u64) -> String {
    format!("{epoch:016x}:{seq}")
}

impl Harness {
    async fn payload(&self, tool: &str, headers: Headers<'_>) -> Value {
        let reply = self
            .call_tool(30, tool, json!({ "reason": "order" }), headers)
            .await;
        tool_result_payload(&reply.jsonrpc())
    }

    async fn engage(&self, headers: Headers<'_>) {
        let payload = self.payload(ESTOP_TOOL, headers).await;
        assert_eq!(payload["estopped"], json!(true), "{payload}");
    }

    async fn assert_clears(&self, headers: Headers<'_>) {
        let payload = self.payload(ESTOP_CLEAR_TOOL, headers).await;
        assert_eq!(payload["estopped"], json!(false), "{headers:?}: {payload}");
        assert!(!self.latch.exists());
    }

    /// The clear is refused as overtaken and changes neither the latch, its
    /// file, nor what the graph has received.
    async fn assert_held(&self, headers: Headers<'_>) {
        let frames = self.graph.frames();
        let payload = self.payload(ESTOP_CLEAR_TOOL, headers).await;
        assert_eq!(
            payload["error"]["code"],
            json!("estop_overtaken"),
            "{headers:?}: {payload}"
        );
        let message = payload["error"]["message"].as_str().expect("message");
        for needed in [
            "local estop_clear",
            "x-cerulion-estop-gen",
            "x-cerulion-caller",
            "restart",
        ] {
            assert!(message.contains(needed), "{needed} missing: {message}");
        }
        assert_eq!(payload["estopped"], json!(true), "{payload}");
        assert!(self.latch.exists(), "{headers:?}: latch file must stay");
        assert_eq!(self.graph.frames(), frames, "{headers:?}: no clear frame");
        let entries = cerud::receipt::read_all(&self.receipts).expect("receipts");
        let last = entries.last().expect("clear receipt");
        assert_eq!(last.verb, ESTOP_CLEAR_TOOL);
        assert_eq!(
            last.outcome,
            cerud::receipt::ReceiptOutcome::Error("estop_overtaken".into())
        );
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn tagged_clear_cannot_open_a_latch_engaged_with_unreadable_generation() {
    let (one, two, three) = (gen_header(1, 1), gen_header(1, 2), gen_header(1, 3));
    let (one, two, three) = (one.as_str(), two.as_str(), three.as_str());
    let cases: [Headers; 4] = [
        OPAQUE,
        &[(ESTOP_GEN_HEADER, "0000000000000000:2")],
        &[(ESTOP_GEN_HEADER, two), (ESTOP_GEN_HEADER, two)],
        &[(ESTOP_GEN_HEADER, two), (ESTOP_GEN_HEADER, three)],
    ];
    for headers in cases {
        let h = Harness::start("held_stale").await;
        h.engage(&[(ESTOP_GEN_HEADER, one)]).await;
        h.engage(headers).await;
        h.assert_held(&[(ESTOP_GEN_HEADER, one)]).await;
        h.assert_held(&[(ESTOP_GEN_HEADER, three)]).await;
        h.shutdown().await;
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn clear_hold_survives_a_tagged_estop_in_another_epoch() {
    let h = Harness::start("held_epoch").await;
    h.engage(OPAQUE).await;
    // With no generation seen before, any epoch's tagged clear is refused.
    h.assert_held(&[(ESTOP_GEN_HEADER, &gen_header(7, 0))])
        .await;

    let next = gen_header(8, 1);
    h.engage(&[(ESTOP_GEN_HEADER, &next)]).await;
    h.assert_held(&[(ESTOP_GEN_HEADER, &next)]).await;
    h.engage(&[]).await;
    h.assert_held(&[(ESTOP_GEN_HEADER, &gen_header(9, 1))])
        .await;
    h.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn untagged_clear_naming_a_caller_cannot_end_the_hold() {
    let h = Harness::start("held_caller").await;
    h.engage(OPAQUE).await;
    // What cerulion-remoted forwards for a desk while its own latch is clear.
    h.assert_held(&[DESK, (LEASE_CLEAR_GEN_HEADER, "0")]).await;
    h.assert_held(&[(CALLER_HEADER, "iroh:ab12")]).await;
    h.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn local_clear_ends_the_hold_and_restores_remote_clears() {
    let h = Harness::start("held_recover").await;
    let tag = gen_header(5, 4);
    let remote: Headers = &[DESK, (ESTOP_GEN_HEADER, &tag)];

    h.engage(OPAQUE).await;
    h.assert_held(remote).await;

    // A failed local clear leaves the hold in place.
    let bad = h
        .call_tool(40, ESTOP_CLEAR_TOOL, json!({ "unknown": 1 }), &[])
        .await;
    assert_eq!(
        tool_result_payload(&bad.jsonrpc())["error"]["code"],
        json!("invalid_args")
    );
    std::fs::remove_file(&h.latch).expect("remove latch file");
    std::fs::create_dir(&h.latch).expect("undeletable latch path");
    let failed = h.payload(ESTOP_CLEAR_TOOL, &[]).await;
    assert_eq!(failed["error"]["code"], json!("clear_failed"), "{failed}");
    std::fs::remove_dir(&h.latch).expect("remove directory");
    std::fs::write(&h.latch, "order\n").expect("restore latch file");
    h.assert_held(remote).await;

    h.assert_clears(&[]).await;
    let frames = h.graph.frames();
    assert_eq!(frames.last().expect("frame")["tool"], json!("estop_clear"));

    // The refused clears recorded nothing, so the same generation now engages.
    h.engage(remote).await;
    h.assert_clears(remote).await;

    // An ordinary untagged estop sets no hold.
    h.engage(&[(CALLER_HEADER, "bad caller value")]).await;
    h.assert_clears(&[DESK]).await;
    h.engage(&[]).await;
    h.assert_clears(&[(ESTOP_GEN_HEADER, &gen_header(5, 5))])
        .await;
    h.shutdown().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn estop_with_unreadable_caller_is_recorded_as_unknown() {
    let too_long = "c".repeat(201);
    let cases: [Headers; 5] = [
        &[(CALLER_HEADER, "leaked marker")],
        &[(CALLER_HEADER, "leaked;marker")],
        &[(CALLER_HEADER, too_long.as_str())],
        &[(CALLER_HEADER, "leaked-one"), (CALLER_HEADER, "leaked-two")],
        &[(CALLER_HEADER, "leaked-one"), (CALLER_HEADER, "leaked-one")],
    ];
    for headers in cases {
        let h = Harness::start("unknown_caller").await;
        let reply = h.call_tool(10, ESTOP_TOOL, json!({}), headers).await;
        let payload = tool_result_payload(&reply.jsonrpc());
        assert_eq!(payload["graph_acknowledged"], json!(true), "{payload}");

        let entries = cerud::receipt::read_all(&h.receipts).expect("receipts");
        let seen: Vec<_> = entries
            .iter()
            .map(|e| (e.verb.as_str(), e.caller.as_str(), e.outcome.clone()))
            .collect();
        assert_eq!(
            seen,
            [
                (
                    "estop",
                    "http:unknown",
                    cerud::receipt::ReceiptOutcome::Intent
                ),
                ("estop", "http:unknown", cerud::receipt::ReceiptOutcome::Ok),
            ]
        );
        let frames = h.graph.estop_frames();
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0]["caller"], json!("http:unknown"));
        let log = std::fs::read_to_string(&h.receipts).expect("receipt log");
        for text in [reply.body, log, frames[0].to_string()] {
            assert!(!text.contains("leaked"), "raw caller echoed: {text}");
            assert!(!text.contains(&too_long), "raw caller echoed: {text}");
        }
        h.shutdown().await;
    }

    // An absent caller keeps the local default.
    let h = Harness::start("absent_caller").await;
    h.engage(&[]).await;
    let entries = cerud::receipt::read_all(&h.receipts).expect("receipts");
    assert!(entries.iter().all(|e| e.caller == "rcp-agent"));
    assert!(h.graph.estop_frames()[0].get("caller").is_none());
    h.shutdown().await;
}
