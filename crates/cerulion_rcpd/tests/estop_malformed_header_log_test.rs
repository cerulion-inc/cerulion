// SPDX-License-Identifier: AGPL-3.0-only
//! An authenticated `estop` with a malformed or repeated optional header
//! closes the latch before it writes the warning about that header, so a log
//! writer that blocks on the warning cannot hold the e-stop open.
//!
//! The warning line is held by a process-global subscriber, so this lives in
//! its own test binary, apart from the other header tests.

use std::io::Write;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use cerulion_core::message::ShmMessage;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{TransportConfig, TransportManager};
use cerulion_rcpd::caller::{
    estop_gen_scope, EstopGeneration, CALLER_HEADER, ESTOP_GEN_HEADER, FENCING_TOKEN_HEADER,
    LEASE_ID_HEADER,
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
const TIMEOUT: Duration = Duration::from_secs(90);
const INITIALIZE: &str = r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"probe","version":"0"}}}"#;
const INITIALIZED: &str = r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#;

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct StandInGraph {
    stop: Arc<AtomicBool>,
    _frames: Arc<Mutex<Vec<Value>>>,
    thread: Option<JoinHandle<()>>,
}

impl StandInGraph {
    fn spawn(mgr: Arc<TransportManager>, calls_topic: String, results_topic: String) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let _frames = Arc::new(Mutex::new(Vec::new()));
        let (stop_c, frames_c) = (Arc::clone(&stop), Arc::clone(&_frames));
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
            _frames,
            thread: Some(thread),
        }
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
    _receipts: PathBuf,
    latch: PathBuf,
    _graph: StandInGraph,
    host: Arc<ToolHost>,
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
        let served = Arc::clone(&host);
        let feed = GraphSource::new(mgr, manifest.identity).feed();
        let state = manifest.state;

        let token = BearerToken::from_env_value(Some(TOKEN.into())).expect("token");
        let server =
            HttpServer::bind_serving("127.0.0.1:0".parse().expect("addr"), token, move || {
                RcpServer::with_tools(feed.clone(), served.clone(), state.clone())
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
            _receipts: receipts,
            latch,
            _graph: graph,
            host,
            stop_tx: Some(stop_tx),
            serving: Some(serving),
        }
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
}

impl HttpReply {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(name))
            .map(|(_, v)| v.as_str())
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
    let _body = if is_chunked {
        decode_chunked(body_bytes)
    } else {
        String::from_utf8_lossy(body_bytes).into_owned()
    };
    HttpReply { status, headers }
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

/// How long the test waits for the held warning line, and for the latch file
/// once the line is held.
const OBSERVE: Duration = Duration::from_secs(30);

/// How long the writer holds the warning if the test never releases it.
const HOLD_BOUND: Duration = Duration::from_secs(120);

#[derive(Default)]
struct Held {
    reached: bool,
    released: bool,
}

/// A log writer that holds the first line containing `needle` until released.
#[derive(Clone)]
struct HeldLine {
    needle: Arc<Mutex<&'static str>>,
    state: Arc<(Mutex<Held>, Condvar)>,
}

impl HeldLine {
    fn new(needle: &'static str) -> Self {
        Self {
            needle: Arc::new(Mutex::new(needle)),
            state: Arc::default(),
        }
    }

    fn wait_reached(&self) -> bool {
        let (state, wake) = &*self.state;
        let held = state.lock().unwrap();
        let (held, _) = wake
            .wait_timeout_while(held, OBSERVE, |h| !h.reached)
            .unwrap();
        held.reached
    }

    fn release(&self) {
        let (state, wake) = &*self.state;
        state.lock().unwrap().released = true;
        wake.notify_all();
    }

    /// Let the next matching line be held again.
    fn rearm(&self) {
        let (state, _) = &*self.state;
        let mut held = state.lock().unwrap();
        held.reached = false;
        held.released = false;
    }
}

impl Write for HeldLine {
    fn write(&mut self, line: &[u8]) -> std::io::Result<usize> {
        let text = String::from_utf8_lossy(line);
        let needle = *self.needle.lock().unwrap();
        let (state, wake) = &*self.state;
        let mut held = state.lock().unwrap();
        if !held.reached && text.contains(needle) {
            held.reached = true;
            wake.notify_all();
            let _ = wake
                .wait_timeout_while(held, HOLD_BOUND, |h| !h.released)
                .unwrap();
        }
        Ok(line.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Releases the held line if the test panics.
struct Release(HeldLine);

impl Drop for Release {
    fn drop(&mut self) {
        self.0.release();
    }
}

async fn latch_closed_while_warning_held(
    tag: &str,
    headers: &[(&str, &str)],
    line: &HeldLine,
) -> bool {
    let h = Harness::start(tag).await;
    let addr = h.addr;
    let session = h.session_id.clone();
    let body = json!({
        "jsonrpc": "2.0",
        "id": 10,
        "method": "tools/call",
        "params": { "name": ESTOP_TOOL, "arguments": { "reason": tag } }
    })
    .to_string();
    let headers: Vec<(String, String)> = headers
        .iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect();
    let call = tokio::spawn(async move {
        let borrowed: Vec<(&str, &str)> = headers
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
            .collect();
        raw_post(addr, Some(TOKEN), Some(&session), &borrowed, &body).await
    });
    let line_wait = line.clone();
    let reached = tokio::task::spawn_blocking(move || line_wait.wait_reached())
        .await
        .expect("wait thread");
    assert!(
        reached,
        "{tag}: the dropped-header warning was never written"
    );
    let deadline = std::time::Instant::now() + OBSERVE;
    let mut latched = h.latch.exists();
    while !latched && std::time::Instant::now() < deadline && !call.is_finished() {
        tokio::time::sleep(Duration::from_millis(20)).await;
        latched = h.latch.exists();
    }
    line.release();
    let reply = call.await.expect("estop task");
    assert_eq!(reply.status, 200, "{tag}: {reply:?}");
    let latched_after = h.latch.exists();
    h.shutdown().await;
    line.rearm();
    assert!(latched_after, "{tag}: estop did not latch after release");
    latched
}

#[tokio::test(flavor = "multi_thread")]
async fn estop_latches_before_dropped_header_warnings_are_written() {
    let line = HeldLine::new("ignoring malformed or repeated");
    let subscriber = tracing_subscriber::fmt()
        .without_time()
        .with_ansi(false)
        .with_writer({
            let line = line.clone();
            move || line.clone()
        })
        .finish();
    tracing::subscriber::set_global_default(subscriber).expect("global subscriber");
    let _release = Release(line.clone());

    let caller = latch_closed_while_warning_held(
        "held_caller",
        &[(CALLER_HEADER, "bad caller value")],
        &line,
    )
    .await;
    let generation =
        latch_closed_while_warning_held("held_gen", &[(ESTOP_GEN_HEADER, "not-a-gen")], &line)
            .await;
    let lease = latch_closed_while_warning_held(
        "held_lease",
        &[(LEASE_ID_HEADER, "lease-1"), (FENCING_TOKEN_HEADER, "0")],
        &line,
    )
    .await;
    assert!(
        caller && generation && lease,
        "latch must be closed while the dropped-header warning is held: caller={caller} generation={generation} lease={lease}"
    );

    *line.needle.lock().unwrap() = "overtake-this-clear";
    local_clear_hold_survives_an_overtaken_local_clear(&line).await;
}

async fn call(host: &ToolHost, tool: &str, reason: &str) -> Value {
    let args = json!({ "reason": reason }).as_object().cloned();
    let result = host.call(tool, args).await;
    let text = &result.content[0].as_text().expect("text").text;
    serde_json::from_str(text).expect("json")
}

async fn tagged_clear(host: &ToolHost) -> Value {
    let generation = EstopGeneration { epoch: 1, seq: 1 };
    estop_gen_scope(generation, call(host, ESTOP_CLEAR_TOOL, "remote")).await
}

/// An estop lands after a local clear opened the latch and before its frame
/// is queued, which is where the clear writes its log line.
async fn local_clear_hold_survives_an_overtaken_local_clear(line: &HeldLine) {
    let h = Harness::start("overtaken_clear").await;
    let body = json!({
        "jsonrpc": "2.0",
        "id": 10,
        "method": "tools/call",
        "params": { "name": ESTOP_TOOL, "arguments": {} }
    })
    .to_string();
    let headers = [(ESTOP_GEN_HEADER, "not-a-gen")];
    let reply = raw_post(h.addr, Some(TOKEN), Some(&h.session_id), &headers, &body).await;
    assert_eq!(reply.status, 200, "{reply:?}");
    assert!(h.host.estopped());

    let host = Arc::clone(&h.host);
    let clear =
        tokio::spawn(async move { call(&host, ESTOP_CLEAR_TOOL, "overtake-this-clear").await });
    let line_wait = line.clone();
    let reached = tokio::task::spawn_blocking(move || line_wait.wait_reached())
        .await
        .expect("wait thread");
    assert!(reached, "the clear never wrote its line");
    assert!(!h.host.estopped(), "the clear has opened the latch");
    assert_eq!(call(&h.host, ESTOP_TOOL, "newer").await["estopped"], true);
    line.release();

    let overtaken = clear.await.expect("clear task");
    assert_eq!(
        overtaken["error"]["message"],
        "an estop engaged before the clear reached the graph; the e-stop is engaged"
    );
    let refused = tagged_clear(&h.host).await;
    assert_eq!(refused["error"]["code"], "estop_overtaken", "{refused}");
    assert!(h.latch.exists());

    let retried = call(&h.host, ESTOP_CLEAR_TOOL, "retry").await;
    assert_eq!(retried["estopped"], false, "{retried}");
    call(&h.host, ESTOP_TOOL, "later").await;
    let cleared = tagged_clear(&h.host).await;
    assert_eq!(cleared["estopped"], false, "{cleared}");
    h.shutdown().await;
}
