// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end HTTP acceptance tests for RCP 2 arm-driver `estop` and
//! `estop_clear` generation ordering, unreadable-generation local-clear hold,
//! malformed caller sanitization, and `estopped` result reporting through
//! `server.rs` -> `call_mcp` -> `tokio::spawn`.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use cerulion_core::message::ShmMessage;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{TransportConfig, TransportManager};
use cerulion_rcp::CommandFrame;
use cerulion_rcpd::caller::{CALLER_HEADER, ESTOP_GEN_HEADER};
use cerulion_rcpd::http::{BearerToken, HttpServer};
use cerulion_rcpd::journal::Journal;
use cerulion_rcpd::manifest::RcpManifest;
use cerulion_rcpd::observer::GraphSource;
use cerulion_rcpd::server::RcpServer;
use cerulion_rcpd::tools::{
    ensure_latch_file, ReceiptLock, ToolHost, ESTOP_CLEAR_TOOL, ESTOP_TOOL,
};
use cerulion_rcpd::Rcp;
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

const CARD: &str = include_str!("fixtures/body-arm-card.yaml");
const URDF: &str = include_str!("fixtures/body-arm.urdf");
const TOKEN: &str = "fixture-token-driver-estop-gen";
const TIMEOUT: Duration = Duration::from_secs(15);
const INITIALIZE: &str = r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"probe","version":"0"}}}"#;
const INITIALIZED: &str = r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#;

static COUNTER: AtomicU64 = AtomicU64::new(0);

#[derive(Clone)]
enum ClearReply {
    Acknowledge,
    Reject,
    WrongGeneration(u64),
}

type ClearPark = (tokio::sync::oneshot::Sender<()>, mpsc::Receiver<()>);

struct StandInDriver {
    stop: Arc<AtomicBool>,
    frames: Arc<Mutex<Vec<Value>>>,
    clear_replies: Arc<Mutex<VecDeque<ClearReply>>>,
    clear_park: Arc<Mutex<Option<ClearPark>>>,
    obs_tx: mpsc::Sender<(u64, bool)>,
    thread: Option<JoinHandle<()>>,
}

impl StandInDriver {
    fn spawn(
        mgr: Arc<TransportManager>,
        command_topic: String,
        outcome_topic: String,
        observation_topic: String,
    ) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let frames = Arc::new(Mutex::new(Vec::new()));
        let clear_replies = Arc::new(Mutex::new(VecDeque::new()));
        let clear_park: Arc<Mutex<Option<ClearPark>>> = Arc::new(Mutex::new(None));
        let (obs_tx, obs_rx) = mpsc::channel::<(u64, bool)>();
        let (stop_c, frames_c, replies_c, park_c) = (
            Arc::clone(&stop),
            Arc::clone(&frames),
            Arc::clone(&clear_replies),
            Arc::clone(&clear_park),
        );
        let (ready_tx, ready_rx) = mpsc::channel();
        let thread = std::thread::spawn(move || {
            let commands = mgr.create_subscriber(&command_topic).expect("sub commands");
            let mut outcomes = mgr
                .create_publisher_simple(&outcome_topic, MaxSliceLen::const_new(4096))
                .expect("pub outcomes");
            let mut observations = mgr
                .create_publisher_simple(&observation_topic, MaxSliceLen::const_new(4096))
                .expect("pub observations");
            let mut obs_seq = 1u64;
            let mut parked_clear: Option<(Value, mpsc::Receiver<()>)> = None;
            ready_tx.send(()).expect("ready");
            while !stop_c.load(Ordering::Relaxed) {
                let mut did_work = false;
                if let Some((reply, release_rx)) = parked_clear.take() {
                    match release_rx.try_recv() {
                        Ok(()) => {
                            did_work = true;
                            let mut proxy =
                                outcomes.loan_proxy::<RosString>().expect("loan outcome");
                            proxy.set_data(&reply.to_string()).expect("set outcome");
                        }
                        Err(mpsc::TryRecvError::Empty) => {
                            parked_clear = Some((reply, release_rx));
                        }
                        Err(mpsc::TryRecvError::Disconnected) => {}
                    }
                }
                while let Ok((generation, latched)) = obs_rx.try_recv() {
                    did_work = true;
                    let obs = json!({
                        "seq": obs_seq,
                        "observed_at_ns": 17,
                        "motion": if latched { "stopped" } else { "idle" },
                        "operation": null,
                        "stop": { "latched": latched, "generation": generation },
                        "joints": { "shoulder": { "position": 0.25, "velocity": 0.0, "effort": 0.0 } }
                    });
                    obs_seq += 1;
                    let mut proxy = observations.loan_proxy::<RosString>().expect("loan obs");
                    proxy.set_data(&obs.to_string()).expect("set obs");
                }
                commands
                    .try_receive(|msg| {
                        did_work = true;
                        let reader = RosString::build_reader(msg.payload());
                        let raw = reader.data().expect("utf8");
                        CommandFrame::parse(raw).expect("typed driver command");
                        let frame: Value = serde_json::from_str(raw).expect("json");
                        let tool = frame["tool"].as_str().unwrap_or("");
                        let generation = frame["args"]["stop_generation"].as_u64().unwrap_or(1);
                        let reply = match tool {
                            ESTOP_TOOL => json!({
                                "call_id": frame["call_id"],
                                "outcome": "completed",
                                "observation_seq": obs_seq,
                                "stop": {
                                    "latched": true,
                                    "generation": generation,
                                    "motion": "stopped",
                                },
                            }),
                            ESTOP_CLEAR_TOOL => {
                                let mode = replies_c
                                    .lock()
                                    .expect("lock")
                                    .pop_front()
                                    .unwrap_or(ClearReply::Acknowledge);
                                match mode {
                                    ClearReply::Acknowledge => json!({
                                        "call_id": frame["call_id"],
                                        "outcome": "completed",
                                        "observation_seq": obs_seq,
                                        "stop": {
                                            "latched": false,
                                            "generation": generation,
                                            "motion": "stopped",
                                        },
                                    }),
                                    ClearReply::Reject => json!({
                                        "call_id": frame["call_id"],
                                        "outcome": "rejected",
                                        "reason": "busy",
                                        "observation_seq": obs_seq,
                                        "stop": {
                                            "latched": true,
                                            "generation": generation,
                                            "motion": "stopped",
                                        },
                                    }),
                                    ClearReply::WrongGeneration(wrong) => json!({
                                        "call_id": frame["call_id"],
                                        "outcome": "completed",
                                        "observation_seq": obs_seq,
                                        "stop": {
                                            "latched": false,
                                            "generation": wrong,
                                            "motion": "stopped",
                                        },
                                    }),
                                }
                            }
                            _ => json!({
                                "call_id": frame["call_id"],
                                "outcome": "completed",
                                "observation_seq": obs_seq,
                                "stop": {
                                    "latched": false,
                                    "generation": generation,
                                    "motion": "stopped",
                                },
                            }),
                        };
                        let is_clear = tool == ESTOP_CLEAR_TOOL;
                        frames_c.lock().expect("lock").push(frame);
                        if is_clear {
                            if let Some((arrived_tx, release_rx)) =
                                park_c.lock().expect("lock").take()
                            {
                                parked_clear = Some((reply, release_rx));
                                let _ = arrived_tx.send(());
                                return;
                            }
                        }
                        let mut proxy = outcomes.loan_proxy::<RosString>().expect("loan outcome");
                        proxy.set_data(&reply.to_string()).expect("set outcome");
                    })
                    .expect("try_receive");
                if !did_work {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
        });
        ready_rx.recv_timeout(TIMEOUT).expect("driver ready");
        Self {
            stop,
            frames,
            clear_replies,
            clear_park,
            obs_tx,
            thread: Some(thread),
        }
    }

    fn park_next_clear(&self) -> (tokio::sync::oneshot::Receiver<()>, mpsc::Sender<()>) {
        let (arrived_tx, arrived_rx) = tokio::sync::oneshot::channel();
        let (release_tx, release_rx) = mpsc::channel();
        *self.clear_park.lock().expect("lock") = Some((arrived_tx, release_rx));
        (arrived_rx, release_tx)
    }

    fn push_clear_reply(&self, reply: ClearReply) {
        self.clear_replies.lock().expect("lock").push_back(reply);
    }

    fn publish_observation(&self, generation: u64, latched: bool) {
        self.obs_tx.send((generation, latched)).expect("send obs");
    }

    fn frames(&self) -> Vec<Value> {
        self.frames.lock().expect("lock").clone()
    }

    fn count_tool(&self, tool: &str) -> usize {
        self.frames().iter().filter(|f| f["tool"] == tool).count()
    }
}

impl Drop for StandInDriver {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

struct DriverHarness {
    _dir: tempfile::TempDir,
    addr: std::net::SocketAddr,
    session_id: String,
    receipts: PathBuf,
    latch: Arc<AtomicBool>,
    driver: StandInDriver,
    stop_tx: Option<tokio::sync::oneshot::Sender<()>>,
    serving: Option<tokio::task::JoinHandle<()>>,
}

impl DriverHarness {
    async fn start(tag: &str, start_latched: bool) -> Self {
        let dir = tempfile::tempdir().expect("tempdir");
        std::fs::create_dir(dir.path().join("body")).expect("body dir");
        std::fs::write(dir.path().join("body/robot-card.yaml"), CARD).expect("card");
        std::fs::write(dir.path().join("body/robot.urdf"), URDF).expect("urdf");

        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let prefix = format!("rcpd_drv_gen_{tag}_{}_{n}", std::process::id());
        let command_topic = format!("/{prefix}/commands");
        let outcome_topic = format!("/{prefix}/outcomes");
        let observation_topic = format!("/{prefix}/observations");
        let yaml = format!(
            "robot: arm\n\
driver:\n  command_topic: {command_topic}\n  outcome_topic: {outcome_topic}\n  observation_topic: {observation_topic}\n"
        );
        let manifest_path = dir.path().join("rcp.yaml");
        std::fs::write(&manifest_path, &yaml).expect("write manifest");
        let manifest = RcpManifest::load_full_for(&manifest_path, Rcp::V2).expect("manifest");
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: prefix,
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("init isolated transport manager");

        let driver =
            StandInDriver::spawn(mgr.clone(), command_topic, outcome_topic, observation_topic);

        let receipts = dir.path().join("state/receipts.jsonl");
        let latch = Arc::new(AtomicBool::new(start_latched));
        let lock = ReceiptLock::acquire(&receipts).expect("receipt lock");
        ensure_latch_file(&receipts).expect("ensure latch file");
        let journal = Journal::spawn(
            mgr.clone(),
            manifest.journal.clone(),
            manifest.journal_state(),
            latch.clone(),
        )
        .expect("journal");
        let host = Arc::new(
            ToolHost::open(
                manifest.tools.clone(),
                journal,
                latch.clone(),
                &receipts,
                lock,
            )
            .expect("host")
            .with_rcp(Rcp::V2)
            .with_body(manifest.body.clone()),
        );
        latch.store(start_latched, Ordering::SeqCst);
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
            driver,
            stop_tx: Some(stop_tx),
            serving: Some(serving),
        }
    }

    async fn observe_and_wait(&self, generation: u64, latched: bool) {
        self.driver.publish_observation(generation, latched);
        let deadline = tokio::time::Instant::now() + TIMEOUT;
        loop {
            let (is_error, body) = self.call_tool("state", json!({}), &[]).await;
            if !is_error
                && body["stop"]["generation"] == json!(generation)
                && body["stop"]["latched"] == json!(latched)
            {
                return;
            }
            assert!(
                tokio::time::Instant::now() < deadline,
                "timed out waiting for observation ({generation}, {latched}); last={body}"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    async fn call_tool(
        &self,
        name: &str,
        args: Value,
        extra_headers: &[(&str, &str)],
    ) -> (bool, Value) {
        let id = COUNTER.fetch_add(1, Ordering::Relaxed) + 100;
        let payload = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": { "name": name, "arguments": args }
        })
        .to_string();
        let resp = raw_post(
            self.addr,
            Some(TOKEN),
            Some(&self.session_id),
            extra_headers,
            &payload,
        )
        .await;
        assert_eq!(resp.status, 200, "unexpected HTTP status: {resp:?}");
        let rpc = parse_rpc_body(&resp.body);
        let result = rpc
            .get("result")
            .unwrap_or_else(|| panic!("expected JSON-RPC result, got {rpc}"));
        let is_error = result
            .get("isError")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let text = result
            .pointer("/content/0/text")
            .and_then(Value::as_str)
            .expect("content[0].text");
        let parsed: Value = serde_json::from_str(text).expect("tool JSON text");
        (is_error, parsed)
    }

    fn receipts(&self) -> Vec<Value> {
        let raw = std::fs::read_to_string(&self.receipts).unwrap_or_default();
        raw.lines()
            .filter(|line| !line.trim().is_empty())
            .map(|line| serde_json::from_str(line).expect("receipt json"))
            .collect()
    }
}

impl Drop for DriverHarness {
    fn drop(&mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(());
        }
        if let Some(handle) = self.serving.take() {
            handle.abort();
        }
    }
}

#[derive(Debug)]
struct RawResponse {
    status: u16,
    headers: Vec<(String, String)>,
    body: String,
}

impl RawResponse {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(name))
            .map(|(_, v)| v.as_str())
    }
}

async fn raw_post(
    addr: std::net::SocketAddr,
    token: Option<&str>,
    session_id: Option<&str>,
    extra_headers: &[(&str, &str)],
    body: &str,
) -> RawResponse {
    let mut stream = TcpStream::connect(addr).await.expect("connect");
    let mut req = format!(
        "POST /mcp HTTP/1.1\r\nHost: {addr}\r\nAccept: application/json, text/event-stream\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: {}\r\n",
        body.len()
    );
    if let Some(t) = token {
        req.push_str(&format!("Authorization: Bearer {t}\r\n"));
    }
    if let Some(s) = session_id {
        req.push_str(&format!("mcp-session-id: {s}\r\n"));
    }
    for (k, v) in extra_headers {
        req.push_str(&format!("{k}: {v}\r\n"));
    }
    req.push_str("\r\n");
    req.push_str(body);
    stream.write_all(req.as_bytes()).await.expect("write");
    let mut raw = Vec::new();
    tokio::time::timeout(TIMEOUT, stream.read_to_end(&mut raw))
        .await
        .expect("read timeout")
        .expect("read");
    let text = String::from_utf8_lossy(&raw).into_owned();
    let (head, rest) = text.split_once("\r\n\r\n").expect("HTTP separator");
    let mut lines = head.split("\r\n");
    let status_line = lines.next().expect("status line");
    let status = status_line
        .split_whitespace()
        .nth(1)
        .expect("status code")
        .parse::<u16>()
        .expect("u16 status");
    let headers = lines
        .filter_map(|line| {
            let (k, v) = line.split_once(':')?;
            Some((k.trim().to_string(), v.trim().to_string()))
        })
        .collect::<Vec<_>>();
    let is_chunked = headers.iter().any(|(k, v)| {
        k.eq_ignore_ascii_case("transfer-encoding") && v.to_lowercase().contains("chunked")
    });
    let body = if is_chunked {
        decode_chunked(rest)
    } else {
        rest.to_string()
    };
    RawResponse {
        status,
        headers,
        body,
    }
}

fn decode_chunked(mut input: &str) -> String {
    let mut out = String::new();
    while let Some((size_line, rest)) = input.split_once("\r\n") {
        let size = usize::from_str_radix(size_line.trim(), 16).unwrap_or(0);
        if size == 0 {
            break;
        }
        out.push_str(&rest[..size]);
        input = &rest[size + 2..];
    }
    out
}

fn parse_rpc_body(body: &str) -> Value {
    let trimmed = body.trim();
    if trimmed.starts_with('{') {
        return serde_json::from_str(trimmed).expect("json body");
    }
    for line in trimmed.lines() {
        if let Some(data) = line.strip_prefix("data:") {
            let data = data.trim();
            if !data.is_empty() {
                if let Ok(v) = serde_json::from_str::<Value>(data) {
                    return v;
                }
            }
        }
    }
    panic!("could not parse JSON-RPC body: {body:?}");
}

#[tokio::test]
async fn driver_estop_with_unreadable_generation_holds_tagged_and_caller_bearing_clears() {
    let h = DriverHarness::start("unreadable_hold", false).await;
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "bad gen" }),
            &[(ESTOP_GEN_HEADER, "not-a-valid-gen")],
        )
        .await;
    assert!(!err, "unreadable estop must still latch: {reply}");
    assert_eq!(reply["estopped"], true);
    assert_eq!(reply["graph_acknowledged"], true);
    assert!(h.latch.load(Ordering::SeqCst));
    assert_eq!(h.driver.count_tool(ESTOP_TOOL), 1);

    // Even with a fresh latched observation at the driver's stop generation,
    // both a tagged clear and an untagged caller-bearing clear must be refused
    // with `estop_overtaken` and publish nothing.
    h.observe_and_wait(1, true).await;

    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "tagged" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:99")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_overtaken");
    assert_eq!(
        reply["error"]["message"],
        "an estop arrived with a repeated or malformed x-cerulion-estop-gen header; \
         a local estop_clear over stdio or loopback without x-cerulion-estop-gen or \
         x-cerulion-caller is required, or a restart of cerulion-rcpd"
    );
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), 0);
    assert!(h.latch.load(Ordering::SeqCst));

    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "caller-bearing" }),
            &[(CALLER_HEADER, "iroh:desk-a")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_overtaken");
    assert_eq!(
        reply["error"]["message"],
        "an estop arrived with a repeated or malformed x-cerulion-estop-gen header; \
         a local estop_clear over stdio or loopback without x-cerulion-estop-gen or \
         x-cerulion-caller is required, or a restart of cerulion-rcpd"
    );
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), 0);
    assert!(h.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn driver_unreadable_generation_hold_survives_tagged_estop_in_another_epoch() {
    let h = DriverHarness::start("hold_epoch", false).await;
    let (err, _) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "bad gen" }),
            &[(ESTOP_GEN_HEADER, "malformed")],
        )
        .await;
    assert!(!err);
    assert!(h.latch.load(Ordering::SeqCst));

    // A later tagged estop in a fresh epoch must not lift the local-clear hold.
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "new epoch" }),
            &[(ESTOP_GEN_HEADER, "fedcba9876543210:1")],
        )
        .await;
    assert!(!err, "tagged estop should succeed: {reply}");
    assert_eq!(h.driver.count_tool(ESTOP_TOOL), 2);
    h.observe_and_wait(2, true).await;

    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "clear new epoch" }),
            &[(ESTOP_GEN_HEADER, "fedcba9876543210:1")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_overtaken");
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), 0);
    assert!(h.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn driver_local_untagged_clear_recovers_hold_only_on_success() {
    let h = DriverHarness::start("local_recover", false).await;
    let (err, _) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "bad gen" }),
            &[(ESTOP_GEN_HEADER, "bad")],
        )
        .await;
    assert!(!err);
    h.observe_and_wait(1, true).await;

    // 1. A rejected local clear must keep the latch closed and NOT end the hold.
    h.driver.push_clear_reply(ClearReply::Reject);
    let (err, reply) = h
        .call_tool(ESTOP_CLEAR_TOOL, json!({ "reason": "local reject" }), &[])
        .await;
    assert!(!err);
    assert_eq!(reply["outcome"], "rejected");
    assert_eq!(reply["estopped"], true);
    assert!(h.latch.load(Ordering::SeqCst));

    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "remote after reject" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:1")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_overtaken");
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), 1);

    // 2. An unacknowledged local clear (wrong generation) must NOT end the hold.
    h.driver.push_clear_reply(ClearReply::WrongGeneration(0));
    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "local wrong gen" }),
            &[],
        )
        .await;
    assert!(!err);
    assert_eq!(reply["outcome"], "unknown");
    assert_eq!(reply["estopped"], true);
    assert!(h.latch.load(Ordering::SeqCst));

    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "remote after wrong gen" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:2")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_overtaken");
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), 2);

    // 3. A successful local untagged clear opens the latch and lifts the hold.
    h.driver.push_clear_reply(ClearReply::Acknowledge);
    let (err, reply) = h
        .call_tool(ESTOP_CLEAR_TOOL, json!({ "reason": "local ok" }), &[])
        .await;
    assert!(!err);
    assert_eq!(reply["outcome"], "completed");
    assert_eq!(reply["estopped"], false);
    assert!(!h.latch.load(Ordering::SeqCst));

    // 4. A later remote tagged estop + tagged clear works again.
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "tagged engage" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:5")],
        )
        .await;
    assert!(!err, "{reply}");
    assert!(h.latch.load(Ordering::SeqCst));
    h.observe_and_wait(2, true).await;

    h.driver.push_clear_reply(ClearReply::Acknowledge);
    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "tagged clear" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:5")],
        )
        .await;
    assert!(!err, "{reply}");
    assert_eq!(reply["outcome"], "completed");
    assert_eq!(reply["estopped"], false);
    assert!(!h.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn driver_valid_generation_crosses_spawned_task() {
    let h = DriverHarness::start("valid_gen", false).await;

    // Engage at seq 5 in epoch 0123456789abcdef.
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "seq5" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:5")],
        )
        .await;
    assert!(!err, "{reply}");
    assert_eq!(reply["estopped"], true);
    h.observe_and_wait(1, true).await;

    // Stale tagged clear (seq 4 < max_engage_seq 5) is refused without publishing.
    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "stale clear" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:4")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_overtaken");
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), 0);
    assert!(h.latch.load(Ordering::SeqCst));

    // Matching tagged clear (seq 5) succeeds and records cleared_through_seq = 5.
    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "clear5" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:5")],
        )
        .await;
    assert!(!err, "{reply}");
    assert_eq!(reply["outcome"], "completed");
    assert_eq!(reply["estopped"], false);
    assert!(!h.latch.load(Ordering::SeqCst));

    // Stale tagged estop (seq 5 <= cleared_through_seq 5) is superseded without
    // latching or publishing a driver frame.
    let estops_before = h.driver.count_tool(ESTOP_TOOL);
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "stale engage" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:5")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_superseded");
    assert_eq!(reply["estopped"], false);
    assert!(!h.latch.load(Ordering::SeqCst));
    assert_eq!(h.driver.count_tool(ESTOP_TOOL), estops_before);

    // Fresh tagged estop (seq 6) engages, and a subsequent ordinary untagged
    // clear still works.
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "seq6" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:6")],
        )
        .await;
    assert!(!err, "{reply}");
    assert!(h.latch.load(Ordering::SeqCst));
    h.observe_and_wait(2, true).await;

    let (err, reply) = h
        .call_tool(ESTOP_CLEAR_TOOL, json!({ "reason": "ordinary clear" }), &[])
        .await;
    assert!(!err, "{reply}");
    assert_eq!(reply["outcome"], "completed");
    assert_eq!(reply["estopped"], false);
    assert!(!h.latch.load(Ordering::SeqCst));
}

#[tokio::test]
async fn driver_estop_with_malformed_caller_records_http_unknown_and_omits_raw_value() {
    let h = DriverHarness::start("malformed_caller", false).await;
    let raw_bad_caller = "bad caller/secret-raw-value";
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "bad caller" }),
            &[(CALLER_HEADER, raw_bad_caller)],
        )
        .await;
    assert!(!err, "{reply}");
    assert_eq!(reply["estopped"], true);
    assert_eq!(reply["graph_acknowledged"], true);
    assert!(h.latch.load(Ordering::SeqCst));

    let frames = h.driver.frames();
    assert_eq!(frames.len(), 1);
    assert_eq!(frames[0]["tool"], ESTOP_TOOL);
    assert_eq!(frames[0]["caller"], "http:unknown");
    assert!(!frames[0].to_string().contains("secret-raw-value"));

    let receipts = h.receipts();
    let estop_receipts: Vec<_> = receipts
        .iter()
        .filter(|r| r["verb"] == ESTOP_TOOL)
        .collect();
    assert_eq!(estop_receipts.len(), 2);
    for r in estop_receipts {
        assert_eq!(r["caller"], "http:unknown");
    }
    let raw_receipts = std::fs::read_to_string(&h.receipts).expect("read receipts");
    assert!(!raw_receipts.contains("secret-raw-value"));
}

#[tokio::test]
async fn driver_already_open_tagged_clear_records_cleared_through_seq() {
    let h = DriverHarness::start("already_open_gen", false).await;
    h.observe_and_wait(0, false).await;

    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "already open" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:10")],
        )
        .await;
    assert!(!err, "{reply}");
    assert_eq!(reply["estopped"], false);
    assert_eq!(reply["was_estopped"], false);
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), 0);

    // A stale tagged estop at seq <= 10 must now be superseded.
    let (err, reply) = h
        .call_tool(
            ESTOP_TOOL,
            json!({ "reason": "stale after already-open clear" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:10")],
        )
        .await;
    assert!(err);
    assert_eq!(reply["error"]["code"], "estop_superseded");
    assert!(!h.latch.load(Ordering::SeqCst));
    assert_eq!(h.driver.count_tool(ESTOP_TOOL), 0);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn driver_inflight_local_clear_overtaken_by_unreadable_estop_keeps_latch_and_hold() {
    let h = DriverHarness::start("inflight_unreadable_estop", false).await;

    // Start from a clean, ordinary estop with no earlier unreadable-header hold.
    let (err, reply) = h
        .call_tool(ESTOP_TOOL, json!({ "reason": "initial stop" }), &[])
        .await;
    assert!(!err, "{reply}");
    assert_eq!(reply["estopped"], true);
    assert!(h.latch.load(Ordering::SeqCst));
    h.observe_and_wait(1, true).await;

    // Park a local untagged estop_clear at the stand-in driver so it is in
    // flight through the spawned call_mcp path while withholding its reply,
    // then admit an estop with an unreadable header before releasing the ack.
    let (arrived_rx, release_tx) = h.driver.park_next_clear();
    let ((clear_err, clear_reply), (estop_err, estop_reply)) = tokio::join!(
        h.call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "in-flight local clear" }),
            &[],
        ),
        async {
            tokio::time::timeout(TIMEOUT, arrived_rx)
                .await
                .expect("timed out waiting for clear at driver")
                .expect("driver arrived channel closed");
            let res = h
                .call_tool(
                    ESTOP_TOOL,
                    json!({ "reason": "unreadable while clear in flight" }),
                    &[(ESTOP_GEN_HEADER, "not-a-valid-gen")],
                )
                .await;
            release_tx.send(()).expect("release parked clear");
            res
        }
    );
    assert!(!estop_err, "{estop_reply}");
    assert_eq!(estop_reply["estopped"], true);
    assert_eq!(estop_reply["graph_acknowledged"], true);
    assert!(
        clear_err,
        "overtaken in-flight clear must not report success: {clear_reply}"
    );
    assert_eq!(clear_reply["error"]["code"], "estop_overtaken");

    // The latch must remain closed: observable refusal of hold.
    assert!(h.latch.load(Ordering::SeqCst));
    let (hold_err, hold_reply) = h.call_tool("hold", json!({}), &[]).await;
    assert!(hold_err, "hold must be refused while latched: {hold_reply}");
    assert_eq!(hold_reply["error"]["code"], "estopped");

    // The unreadable-header local-clear hold must still be active: both a
    // tagged clear and a caller-bearing clear get estop_overtaken with the
    // held message and publish nothing to the driver.
    h.observe_and_wait(2, true).await;
    let clears_before = h.driver.count_tool(ESTOP_CLEAR_TOOL);
    let held_message =
        "an estop arrived with a repeated or malformed x-cerulion-estop-gen header; \
         a local estop_clear over stdio or loopback without x-cerulion-estop-gen or \
         x-cerulion-caller is required, or a restart of cerulion-rcpd";
    for (header_name, header_val) in [
        (ESTOP_GEN_HEADER, "0123456789abcdef:9"),
        (CALLER_HEADER, "remoted:operator-1"),
    ] {
        let (err, reply) = h
            .call_tool(
                ESTOP_CLEAR_TOOL,
                json!({ "reason": "remote clear while held" }),
                &[(header_name, header_val)],
            )
            .await;
        assert!(err, "held clear with {header_name} must fail: {reply}");
        assert_eq!(reply["error"]["code"], "estop_overtaken");
        assert_eq!(reply["error"]["message"], held_message);
    }
    assert_eq!(h.driver.count_tool(ESTOP_CLEAR_TOOL), clears_before);
    assert!(h.latch.load(Ordering::SeqCst));

    // A fresh local untagged estop_clear recovers both the latch and the hold.
    let (err, reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "fresh local recovery" }),
            &[],
        )
        .await;
    assert!(!err, "fresh local clear must recover: {reply}");
    assert_eq!(reply["outcome"], "completed");
    assert_eq!(reply["estopped"], false);
    assert!(!h.latch.load(Ordering::SeqCst));

    let (hold_err, hold_reply) = h.call_tool("hold", json!({}), &[]).await;
    assert!(!hold_err, "hold must succeed after recovery: {hold_reply}");
    assert_eq!(hold_reply["outcome"], "completed");

    // Confirm the unreadable-header hold actually ended: a tagged clear now succeeds.
    let (tagged_err, tagged_reply) = h
        .call_tool(
            ESTOP_CLEAR_TOOL,
            json!({ "reason": "tagged clear after recovery" }),
            &[(ESTOP_GEN_HEADER, "0123456789abcdef:10")],
        )
        .await;
    assert!(
        !tagged_err,
        "tagged clear must succeed once hold ended: {tagged_reply}"
    );
    assert_eq!(tagged_reply["estopped"], false);
}
