// SPDX-License-Identifier: AGPL-3.0-only
//! Binary acceptance tests for the `CERULION_RCP` version switch.
//!
//! Every test launches the real `cerulion-rcpd` binary on journal topics
//! unique to the test and process, and explicitly sets or clears
//! `CERULION_RCP` so the parent environment never leaks into the child.
//! Each test cites the `docs/rcp.md` section ("RCP version switch") it pins.

use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use cerulion_core::message::ShmMessage;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::TransportManager;
use cerulion_rcpd::tools::{latch_path, ReceiptLock, ESTOP_CLEAR_TOOL};
use cerulion_rcpd::{RCP_CAPABILITY_KEY, RCP_ENV, SERVER_NAME};
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};

const REPLY_TIMEOUT: Duration = Duration::from_secs(60);
const GRAPH_READY_TIMEOUT: Duration = Duration::from_secs(30);

static COUNTER: AtomicU64 = AtomicU64::new(0);

fn unique_prefix(tag: &str) -> String {
    format!(
        "rcpd_switch_{tag}_{}_{}",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    )
}

fn manifest_yaml(prefix: &str, extra: &str) -> String {
    format!(
        "robot: switch_bot
journal:
  calls_topic: /{prefix}/calls
  results_topic: /{prefix}/results
tools:
  - name: arm.step
    description: Advance one step.
    safety_class: reversible
    timeout_ms: 5000
    input_schema:
      type: object
      properties:
        q: {{ type: number }}
      required: [q]
  - name: arm.peek
    description: Read current status.
    safety_class: read
    timeout_ms: 5000
    input_schema:
      type: object
      properties: {{}}
{extra}"
    )
}

fn write_manifest(dir: &Path, prefix: &str, extra: &str) -> PathBuf {
    let path = dir.join("rcp.yaml");
    std::fs::write(&path, manifest_yaml(prefix, extra)).expect("write manifest");
    path
}

fn receipt_pairs(path: &Path) -> Vec<(String, String)> {
    let entries = cerud::receipt::read_all(path).expect("read receipts");
    if !entries.is_empty() {
        let report = cerulion_rcpd::audit::verify_log(path).expect("receipt chain intact");
        assert_eq!(report.entries, entries.len());
    }
    entries
        .iter()
        .map(|r| {
            let outcome = serde_json::to_value(&r.outcome).expect("outcome JSON");
            let tag = match outcome.get("detail").and_then(Value::as_str) {
                Some(detail) => format!("error:{detail}"),
                None => outcome["outcome"].as_str().unwrap_or("").to_string(),
            };
            (r.verb.clone(), tag)
        })
        .collect()
}

/// Stand-in graph on the default shared-memory root that answers every frame
/// on `/{prefix}/calls` with `{"call_id", "ok": true, "tool"}` on
/// `/{prefix}/results` and records every frame it received.
struct StandInGraph {
    stop: Arc<AtomicBool>,
    frames: Arc<Mutex<Vec<Value>>>,
    handle: Option<JoinHandle<()>>,
}

impl StandInGraph {
    fn spawn(prefix: &str) -> Self {
        let mgr = TransportManager::init_default().expect("default transport manager");
        let calls_topic = format!("/{prefix}/calls");
        let results_topic = format!("/{prefix}/results");
        let stop = Arc::new(AtomicBool::new(false));
        let frames = Arc::new(Mutex::new(Vec::new()));
        let stopping = Arc::clone(&stop);
        let recorded = Arc::clone(&frames);
        let (ready_tx, ready_rx) = mpsc::channel();
        let handle = std::thread::spawn(move || {
            let calls = mgr
                .create_subscriber(&calls_topic)
                .expect("calls subscriber");
            let mut results = mgr
                .create_publisher_simple(&results_topic, MaxSliceLen::const_new(4096))
                .expect("results publisher");
            ready_tx.send(()).expect("graph ready");
            while !stopping.load(Ordering::Relaxed) {
                let mut batch = Vec::new();
                calls
                    .try_receive(|m| {
                        let text = RosString::build_reader(m.payload())
                            .data()
                            .expect("utf-8")
                            .to_owned();
                        batch.push(serde_json::from_str::<Value>(&text).expect("call JSON"));
                    })
                    .expect("receive");
                if batch.is_empty() {
                    std::thread::sleep(Duration::from_millis(1));
                    continue;
                }
                for call in batch {
                    recorded.lock().expect("frames lock").push(call.clone());
                    let reply = json!({
                        "call_id": call["call_id"],
                        "ok": true,
                        "tool": call["tool"],
                    });
                    let mut proxy = results.loan_proxy::<RosString>().expect("loan");
                    proxy.set_data(&reply.to_string()).expect("set reply");
                }
            }
        });
        ready_rx
            .recv_timeout(GRAPH_READY_TIMEOUT)
            .expect("stand-in graph ready");
        Self {
            stop,
            frames,
            handle: Some(handle),
        }
    }

    fn received_tools(&self) -> Vec<String> {
        self.frames
            .lock()
            .expect("frames lock")
            .iter()
            .filter_map(|f| f["tool"].as_str().map(str::to_owned))
            .collect()
    }

    fn stop(mut self) -> Vec<Value> {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            handle.join().expect("join stand-in graph");
        }
        self.frames.lock().expect("frames lock").clone()
    }
}

impl Drop for StandInGraph {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

/// One live `cerulion-rcpd` binary speaking MCP over stdio. Kills and reaps
/// the child on drop so a failing assertion never leaves a process behind.
struct StdioDaemon {
    child: Child,
    stdin: Option<ChildStdin>,
    rx: mpsc::Receiver<String>,
    stderr_path: PathBuf,
    next_id: u64,
    init_reply: Value,
}

impl StdioDaemon {
    fn spawn(manifest: &Path, receipts: &Path, rcp_env: Option<&str>) -> Self {
        // Keep the test's stderr capture beside the manifest so the daemon
        // itself creates the receipts directory when absent.
        let stderr_path = manifest
            .parent()
            .unwrap_or_else(|| Path::new("."))
            .join(format!(
                "stderr_{}.log",
                COUNTER.fetch_add(1, Ordering::Relaxed)
            ));
        let stderr = std::fs::File::create(&stderr_path).expect("stderr file");
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"));
        cmd.arg("--manifest")
            .arg(manifest)
            .arg("--receipts")
            .arg(receipts)
            .env_remove(cerulion_rcpd::eye::JEV_KEY_FILE_ENV)
            .env_remove("RUST_LOG")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(stderr);
        match rcp_env {
            Some(val) => {
                cmd.env(RCP_ENV, val);
            }
            None => {
                cmd.env_remove(RCP_ENV);
            }
        }
        let mut child = cmd.spawn().expect("spawn cerulion-rcpd");
        let stdin = child.stdin.take().expect("stdin");
        let stdout = child.stdout.take().expect("stdout");
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { return };
                if tx.send(line).is_err() {
                    return;
                }
            }
        });
        let mut daemon = Self {
            child,
            stdin: Some(stdin),
            rx,
            stderr_path,
            next_id: 1,
            init_reply: Value::Null,
        };
        let init = daemon.request(
            "initialize",
            json!({
                "protocolVersion": "2025-06-18",
                "capabilities": {},
                "clientInfo": { "name": "rcp-switch-test", "version": "0" }
            }),
        );
        daemon.notify("notifications/initialized", None);
        daemon.init_reply = init;
        daemon
    }

    fn send_line(&mut self, value: &Value) {
        let stdin = self.stdin.as_mut().expect("stdin open");
        let line = value.to_string();
        stdin
            .write_all(line.as_bytes())
            .and_then(|()| stdin.write_all(b"\n"))
            .and_then(|()| stdin.flush())
            .expect("write JSON-RPC line");
    }

    fn notify(&mut self, method: &str, params: Option<Value>) {
        let msg = match params {
            Some(p) => json!({ "jsonrpc": "2.0", "method": method, "params": p }),
            None => json!({ "jsonrpc": "2.0", "method": method }),
        };
        self.send_line(&msg);
    }

    fn request(&mut self, method: &str, params: Value) -> Value {
        let id = self.next_id;
        self.next_id += 1;
        let msg = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params,
        });
        self.send_line(&msg);
        loop {
            let line = self.rx.recv_timeout(REPLY_TIMEOUT).unwrap_or_else(|e| {
                panic!(
                    "no reply to {method} (id {id}): {e}; stderr:\n{}",
                    self.stderr()
                )
            });
            let reply: Value = serde_json::from_str(&line).expect("JSON-RPC reply");
            if reply["id"] == id {
                return reply;
            }
        }
    }

    fn list_tools(&mut self) -> Vec<String> {
        let reply = self.request("tools/list", json!({}));
        reply["result"]["tools"]
            .as_array()
            .expect("tools array")
            .iter()
            .filter_map(|t| t["name"].as_str().map(str::to_owned))
            .collect()
    }

    fn call_tool(&mut self, name: &str, arguments: Value) -> (bool, Value) {
        let reply = self.request(
            "tools/call",
            json!({ "name": name, "arguments": arguments }),
        );
        let result = &reply["result"];
        let is_error = result["isError"].as_bool().unwrap_or(false);
        let text = result["content"][0]["text"]
            .as_str()
            .unwrap_or_else(|| panic!("expected text block in {reply}"));
        let body: Value = serde_json::from_str(text).expect("tool JSON body");
        (is_error, body)
    }

    fn initialize_result(&self) -> &Value {
        &self.init_reply["result"]
    }

    fn stderr(&self) -> String {
        std::fs::read_to_string(&self.stderr_path).unwrap_or_default()
    }

    fn stop(mut self) -> String {
        self.stdin.take();
        let _ = self.child.kill();
        let _ = self.child.wait();
        self.stderr()
    }
}

impl Drop for StdioDaemon {
    fn drop(&mut self) {
        self.stdin.take();
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn strip_ansi(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut chars = input.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\x1b' && chars.peek() == Some(&'[') {
            chars.next();
            for ch in chars.by_ref() {
                if ch.is_ascii_alphabetic() {
                    break;
                }
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// docs/rcp.md, RCP version switch: unset or `1` selects RCP 1, `2` selects
/// RCP 2; launch logs the resolved `rcp` at `info` level and reports
/// `capabilities.experimental["cerulion.rcp"] = {"number": 1 | 2}`; only RCP 2
/// creates `<receipts>.estop` at start.
#[test]
fn unset_one_and_two_start_and_report_rcp_in_initialize_and_start_log() {
    for (env_value, expected_number, expect_estop_file) in [
        (None, 1u64, false),
        (Some("1"), 1u64, false),
        (Some("2"), 2u64, true),
    ] {
        let dir = tempfile::tempdir().expect("tempdir");
        let prefix = unique_prefix(&format!("start_{expected_number}"));
        let manifest = write_manifest(dir.path(), &prefix, "");
        let receipts = dir.path().join("state/receipts.jsonl");
        let daemon = StdioDaemon::spawn(&manifest, &receipts, env_value);

        let init = daemon.initialize_result();
        assert_eq!(init["serverInfo"]["name"], json!(SERVER_NAME), "{init}");
        assert_eq!(
            init["capabilities"]["experimental"][RCP_CAPABILITY_KEY],
            json!({ "number": expected_number }),
            "env={env_value:?}: {init}"
        );
        assert_eq!(
            latch_path(&receipts).exists(),
            expect_estop_file,
            "env={env_value:?}: latch file presence"
        );
        let stderr = strip_ansi(&daemon.stop());
        let expected_field = format!("rcp={expected_number}");
        assert!(
            stderr.lines().any(|l| l.contains("INFO")
                && l.contains("cerulion-rcpd starting")
                && l.contains(&expected_field)),
            "expected info start log with {expected_field} in stderr:\n{stderr}"
        );
    }
}

/// docs/rcp.md, RCP version switch: any value other than `1`, `2` or unset,
/// including the empty string, refuses to start with one stderr line naming
/// the allowed values and the given value, exiting with status 2 before
/// opening the manifest, the transport or the receipt lock.
#[test]
fn invalid_and_empty_values_refuse_in_one_line_with_exit_2_before_lock_or_transport() {
    for bad in ["3", "", "two", " 2", "2 ", "0", "v2", "2\n3"] {
        let dir = tempfile::tempdir().expect("tempdir");
        // An intentionally broken manifest proves refusal happens before load.
        let manifest = dir.path().join("rcp.yaml");
        std::fs::write(&manifest, "not: [valid: yaml").expect("write broken manifest");
        let receipts_dir = dir.path().join("never_created");
        let receipts = receipts_dir.join("receipts.jsonl");

        let out = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"))
            .arg("--manifest")
            .arg(&manifest)
            .arg("--receipts")
            .arg(&receipts)
            .env(RCP_ENV, bad)
            .env_remove("RUST_LOG")
            .stdin(Stdio::null())
            .output()
            .expect("run cerulion-rcpd");

        assert_eq!(out.status.code(), Some(2), "bad={bad:?}: {:?}", out.status);
        assert!(out.stdout.is_empty(), "bad={bad:?}: stdout stays clean");
        let stderr = String::from_utf8_lossy(&out.stderr);
        let expected_line =
            format!("invalid {RCP_ENV} value {bad:?}: allowed values are 1, 2 (or unset for 1)");
        assert_eq!(
            stderr.lines().collect::<Vec<_>>(),
            vec![expected_line.as_str()],
            "bad={bad:?}: exact single refusal line"
        );
        assert!(
            !receipts_dir.exists(),
            "bad={bad:?}: refusal must not create the receipts directory or lock"
        );
        assert!(!latch_path(&receipts).exists());
    }

    // Even when another holder owns the receipt lock, an invalid CERULION_RCP
    // refuses with exit 2 and the env refusal rather than the lock error.
    let dir = tempfile::tempdir().expect("tempdir");
    let prefix = unique_prefix("bad_with_lock");
    let manifest = write_manifest(dir.path(), &prefix, "");
    let receipts = dir.path().join("locked/receipts.jsonl");
    let _lock = ReceiptLock::acquire(&receipts).expect("hold receipt lock");
    let out = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"))
        .arg("--manifest")
        .arg(&manifest)
        .arg("--receipts")
        .arg(&receipts)
        .env(RCP_ENV, "3")
        .stdin(Stdio::null())
        .output()
        .expect("run cerulion-rcpd");
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(
        stderr.lines().collect::<Vec<_>>(),
        vec!["invalid CERULION_RCP value \"3\": allowed values are 1, 2 (or unset for 1)"]
    );
    assert!(!latch_path(&receipts).exists());
}

/// docs/rcp.md, RCP version switch: non-UTF-8 values are refused with one
/// stderr line and exit status 2 rather than treated as unset.
#[cfg(unix)]
#[test]
fn non_utf8_value_refuses_in_one_line_with_exit_2() {
    use std::ffi::OsStr;
    use std::os::unix::ffi::OsStrExt;

    let dir = tempfile::tempdir().expect("tempdir");
    let manifest = dir.path().join("missing.yaml");
    let receipts_dir = dir.path().join("never_created");
    let receipts = receipts_dir.join("receipts.jsonl");

    let out = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"))
        .arg("--manifest")
        .arg(&manifest)
        .arg("--receipts")
        .arg(&receipts)
        .env(RCP_ENV, OsStr::from_bytes(b"\xff"))
        .stdin(Stdio::null())
        .output()
        .expect("run cerulion-rcpd");

    assert_eq!(out.status.code(), Some(2));
    assert!(out.stdout.is_empty());
    let stderr = String::from_utf8_lossy(&out.stderr);
    let lines: Vec<&str> = stderr.lines().collect();
    assert_eq!(lines.len(), 1, "{stderr:?}");
    assert!(lines[0].contains(RCP_ENV), "{stderr}");
    assert!(lines[0].contains("1, 2"), "{stderr}");
    assert!(!receipts_dir.exists());
}

/// docs/rcp.md, RCP version switch: under RCP 2 the binary reports number 2 in
/// `initialize`, creates `<receipts>.estop`, refuses mutating calls as
/// `estopped` until `estop_clear`, keeps `<receipts>.estop` after
/// `estop_clear`, and admits mutating calls after `estop_clear`.
#[test]
fn rcp2_starts_latched_refuses_mutation_until_clear_keeps_estop_file_and_admits_after_clear() {
    let dir = tempfile::tempdir().expect("tempdir");
    let prefix = unique_prefix("rcp2_flow");
    let manifest = write_manifest(dir.path(), &prefix, "");
    let receipts = dir.path().join("state/receipts.jsonl");
    let estop_file = latch_path(&receipts);

    let graph = StandInGraph::spawn(&prefix);
    let mut daemon = StdioDaemon::spawn(&manifest, &receipts, Some("2"));

    assert_eq!(
        daemon.initialize_result()["capabilities"]["experimental"][RCP_CAPABILITY_KEY],
        json!({ "number": 2 })
    );
    assert!(
        estop_file.exists(),
        ".estop must exist right after RCP 2 start"
    );

    // Read-only tools still run while latched.
    let (read_err, read_body) = daemon.call_tool("arm.peek", json!({}));
    assert!(!read_err, "read tool runs while latched: {read_body}");
    assert_eq!(read_body["result"]["ok"], json!(true), "{read_body}");
    assert_eq!(graph.received_tools(), vec!["arm.peek"]);

    // Mutating tool is refused `estopped` and never reaches the graph.
    let (denied_err, denied_body) = daemon.call_tool("arm.step", json!({ "q": 0.5 }));
    assert!(
        denied_err,
        "mutation must be refused while latched: {denied_body}"
    );
    assert_eq!(
        denied_body["error"]["code"],
        json!("estopped"),
        "{denied_body}"
    );
    let denied_msg = denied_body["error"]["message"].as_str().unwrap_or("");
    assert!(
        !denied_msg.contains("delete the latch file"),
        "RCP 2 refusal must not promise deleting the latch file clears it: {denied_msg}"
    );
    assert_eq!(
        graph.received_tools(),
        vec!["arm.peek"],
        "refused mutation must never reach the graph"
    );

    // `estop_clear` opens the in-memory latch and leaves `<receipts>.estop` on disk.
    let (clear_err, clear_body) = daemon.call_tool(ESTOP_CLEAR_TOOL, json!({ "reason": "ready" }));
    assert!(!clear_err, "estop_clear must succeed: {clear_body}");
    assert_eq!(clear_body["estopped"], json!(false), "{clear_body}");
    assert_eq!(clear_body["was_estopped"], json!(true), "{clear_body}");
    assert_eq!(
        clear_body["graph_acknowledged"],
        json!(true),
        "{clear_body}"
    );
    assert!(
        estop_file.exists(),
        "RCP 2 estop_clear must never delete <receipts>.estop"
    );

    // After `estop_clear`, mutating calls are admitted and delivered to the graph.
    let (ok_err, ok_body) = daemon.call_tool("arm.step", json!({ "q": 0.5 }));
    assert!(
        !ok_err,
        "mutation must succeed after estop_clear: {ok_body}"
    );
    assert_eq!(ok_body["result"]["ok"], json!(true), "{ok_body}");
    assert_eq!(ok_body["result"]["tool"], json!("arm.step"), "{ok_body}");
    assert!(
        estop_file.exists(),
        "<receipts>.estop stays on disk after admitted mutation"
    );

    let _stderr = daemon.stop();
    let frames = graph.stop();
    let tools: Vec<&str> = frames.iter().filter_map(|f| f["tool"].as_str()).collect();
    assert_eq!(tools, vec!["arm.peek", "estop_clear", "arm.step"]);
    assert_eq!(
        receipt_pairs(&receipts),
        vec![
            ("arm.peek".to_string(), "ok".to_string()),
            ("arm.step".to_string(), "denied".to_string()),
            ("estop_clear".to_string(), "intent".to_string()),
            ("estop_clear".to_string(), "ok".to_string()),
            ("arm.step".to_string(), "intent".to_string()),
            ("arm.step".to_string(), "ok".to_string()),
        ]
    );
}

/// docs/rcp.md, RCP version switch: after an RCP 2 run (even one that called
/// `estop_clear`), `<receipts>.estop` remains on disk so a subsequent RCP 1
/// launch on the same receipt log starts latched, and RCP 1 `estop_clear`
/// deletes the file and admits mutations.
#[test]
fn rcp1_after_rcp2_starts_latched_and_clears_by_deleting_estop_file() {
    let dir = tempfile::tempdir().expect("tempdir");
    let prefix = unique_prefix("cross_switch");
    let manifest = write_manifest(dir.path(), &prefix, "");
    let receipts = dir.path().join("state/receipts.jsonl");
    let estop_file = latch_path(&receipts);

    let graph = StandInGraph::spawn(&prefix);

    // First run: RCP 2 starts latched, clears in memory, exits with file kept.
    {
        let mut rcp2 = StdioDaemon::spawn(&manifest, &receipts, Some("2"));
        let (err, body) = rcp2.call_tool(ESTOP_CLEAR_TOOL, json!({}));
        assert!(!err, "{body}");
        assert!(estop_file.exists(), "RCP 2 keeps .estop after clear");
        let _ = rcp2.stop();
    }

    // Second run: RCP 1 on the same receipts path starts latched because .estop exists.
    let mut rcp1 = StdioDaemon::spawn(&manifest, &receipts, Some("1"));
    assert_eq!(
        rcp1.initialize_result()["capabilities"]["experimental"][RCP_CAPABILITY_KEY],
        json!({ "number": 1 })
    );
    let (denied_err, denied_body) = rcp1.call_tool("arm.step", json!({ "q": 1.0 }));
    assert!(
        denied_err,
        "RCP 1 after RCP 2 must start latched: {denied_body}"
    );
    assert_eq!(
        denied_body["error"]["code"],
        json!("estopped"),
        "{denied_body}"
    );

    let (clear_err, clear_body) = rcp1.call_tool(ESTOP_CLEAR_TOOL, json!({}));
    assert!(!clear_err, "{clear_body}");
    assert_eq!(clear_body["estopped"], json!(false), "{clear_body}");
    assert!(!estop_file.exists(), "RCP 1 estop_clear deletes .estop");

    let (ok_err, ok_body) = rcp1.call_tool("arm.step", json!({ "q": 1.0 }));
    assert!(!ok_err, "{ok_body}");
    assert_eq!(ok_body["result"]["ok"], json!(true), "{ok_body}");

    let _ = rcp1.stop();
    let frames = graph.stop();
    let tools: Vec<&str> = frames.iter().filter_map(|f| f["tool"].as_str()).collect();
    assert_eq!(tools, vec!["estop_clear", "estop_clear", "arm.step"]);
}

/// docs/rcp.md, RCP version switch: deleting `<receipts>.estop` clears only
/// RCP 1 and never releases RCP 2 on restart.
#[test]
fn deleting_estop_file_never_releases_rcp2_on_restart() {
    let dir = tempfile::tempdir().expect("tempdir");
    let prefix = unique_prefix("rcp2_restart");
    let manifest = write_manifest(dir.path(), &prefix, "");
    let receipts = dir.path().join("state/receipts.jsonl");
    let estop_file = latch_path(&receipts);

    {
        let first = StdioDaemon::spawn(&manifest, &receipts, Some("2"));
        assert!(estop_file.exists());
        let _ = first.stop();
    }
    std::fs::remove_file(&estop_file).expect("delete .estop between runs");
    assert!(!estop_file.exists());

    let mut second = StdioDaemon::spawn(&manifest, &receipts, Some("2"));
    assert!(estop_file.exists(), "RCP 2 recreates .estop on restart");
    let (denied_err, denied_body) = second.call_tool("arm.step", json!({ "q": 0.0 }));
    assert!(denied_err, "{denied_body}");
    assert_eq!(
        denied_body["error"]["code"],
        json!("estopped"),
        "{denied_body}"
    );
    let _ = second.stop();
}

/// docs/rcp.md, RCP version switch: under RCP 1 (unset or `1`), behaviour is
/// unchanged; a fresh workspace starts unlatched with no `.estop` file and
/// admits mutating calls immediately.
#[test]
fn rcp1_starts_unlatched_and_admits_mutation_without_clear() {
    for env_value in [None, Some("1")] {
        let dir = tempfile::tempdir().expect("tempdir");
        let prefix = unique_prefix(if env_value.is_some() {
            "rcp1_one"
        } else {
            "rcp1_unset"
        });
        let manifest = write_manifest(dir.path(), &prefix, "");
        let receipts = dir.path().join("state/receipts.jsonl");

        let graph = StandInGraph::spawn(&prefix);
        let mut daemon = StdioDaemon::spawn(&manifest, &receipts, env_value);
        assert!(!latch_path(&receipts).exists());

        let (err, body) = daemon.call_tool("arm.step", json!({ "q": 0.25 }));
        assert!(!err, "env={env_value:?}: {body}");
        assert_eq!(body["result"]["ok"], json!(true), "{body}");

        let _ = daemon.stop();
        let frames = graph.stop();
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0]["tool"], json!("arm.step"));
    }
}

/// docs/rcp.md, RCP version switch: under RCP 2, `<receipts>.estop` is created
/// only after `<receipts>.lock` is acquired, so a second daemon refused on the
/// lock creates no `.estop` file.
#[test]
fn rcp2_held_lock_refuses_before_creating_estop_file() {
    let dir = tempfile::tempdir().expect("tempdir");
    let prefix = unique_prefix("rcp2_lock");
    let manifest = write_manifest(dir.path(), &prefix, "");
    let receipts = dir.path().join("state/receipts.jsonl");
    let _lock = ReceiptLock::acquire(&receipts).expect("hold receipt lock");

    let out = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"))
        .arg("--manifest")
        .arg(&manifest)
        .arg("--receipts")
        .arg(&receipts)
        .env(RCP_ENV, "2")
        .stdin(Stdio::null())
        .output()
        .expect("run cerulion-rcpd");

    assert_eq!(out.status.code(), Some(1), "{:?}", out.status);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("another cerulion-rcpd"), "{stderr}");
    assert!(
        !latch_path(&receipts).exists(),
        "a daemon refused on the lock must not create .estop"
    );
}

/// docs/rcp.md, RCP version switch: under RCP 2, an existing `<receipts>.estop`
/// file is left untouched at start, and an uncreatable latch file fails closed.
#[test]
fn rcp2_preserves_existing_estop_file_and_fails_closed_on_dangling_symlink() {
    let dir = tempfile::tempdir().expect("tempdir");
    let prefix = unique_prefix("rcp2_existing");
    let manifest = write_manifest(dir.path(), &prefix, "");
    let receipts = dir.path().join("state/receipts.jsonl");
    std::fs::create_dir_all(receipts.parent().expect("state dir")).expect("mkdir");
    let estop_file = latch_path(&receipts);
    std::fs::write(&estop_file, "operator hold\n").expect("write existing .estop");

    let daemon = StdioDaemon::spawn(&manifest, &receipts, Some("2"));
    assert_eq!(
        std::fs::read_to_string(&estop_file).expect("read .estop"),
        "operator hold\n"
    );
    let _ = daemon.stop();

    #[cfg(unix)]
    {
        let sym_dir = tempfile::tempdir().expect("tempdir");
        let sym_prefix = unique_prefix("rcp2_dangling");
        let sym_manifest = write_manifest(sym_dir.path(), &sym_prefix, "");
        let sym_receipts = sym_dir.path().join("state/receipts.jsonl");
        std::fs::create_dir_all(sym_receipts.parent().expect("state dir")).expect("mkdir");
        std::os::unix::fs::symlink(
            sym_dir.path().join("missing/target"),
            latch_path(&sym_receipts),
        )
        .expect("dangling symlink");

        let out = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"))
            .arg("--manifest")
            .arg(&sym_manifest)
            .arg("--receipts")
            .arg(&sym_receipts)
            .env(RCP_ENV, "2")
            .stdin(Stdio::null())
            .output()
            .expect("run cerulion-rcpd");
        assert_eq!(out.status.code(), Some(1));
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(stderr.contains("cannot create latch file"), "{stderr}");
    }
}

/// docs/rcp.md, RCP version switch & The manifest (`limits.estop_clear`):
/// under RCP 2 with `limits.estop_clear: operator`, `estop_clear` is unlisted
/// and refused (`estop_clear_disabled`) without promising latch-file deletion.
#[test]
fn rcp2_operator_clear_unlists_and_refuses_estop_clear() {
    let dir = tempfile::tempdir().expect("tempdir");
    let prefix = unique_prefix("rcp2_operator");
    let manifest = write_manifest(dir.path(), &prefix, "limits:\n  estop_clear: operator\n");
    let receipts = dir.path().join("state/receipts.jsonl");

    let mut daemon = StdioDaemon::spawn(&manifest, &receipts, Some("2"));
    let listed = daemon.list_tools();
    assert_eq!(listed, vec!["arm.step", "arm.peek", "estop"]);

    let (clear_err, clear_body) = daemon.call_tool(ESTOP_CLEAR_TOOL, json!({}));
    assert!(clear_err, "{clear_body}");
    assert_eq!(
        clear_body["error"]["code"],
        json!("estop_clear_disabled"),
        "{clear_body}"
    );
    let msg = clear_body["error"]["message"].as_str().unwrap_or("");
    assert!(!msg.contains("deleting the latch file"), "{msg}");
    assert!(latch_path(&receipts).exists());
    let _ = daemon.stop();
}

/// docs/rcp.md, RCP version switch: two identical RCP 2 runs produce identical
/// `initialize` capability, refusal/clear/admit outcomes and receipt sequences,
/// and two identical invalid-env refusals produce byte-identical stderr and
/// exit status.
#[test]
fn rcp_switch_launch_and_refusal_are_deterministic() {
    let run_rcp2 = |tag: &str| {
        let dir = tempfile::tempdir().expect("tempdir");
        let prefix = unique_prefix(tag);
        let manifest = write_manifest(dir.path(), &prefix, "");
        let receipts = dir.path().join("state/receipts.jsonl");
        let graph = StandInGraph::spawn(&prefix);
        let mut daemon = StdioDaemon::spawn(&manifest, &receipts, Some("2"));
        let cap =
            daemon.initialize_result()["capabilities"]["experimental"][RCP_CAPABILITY_KEY].clone();
        let (d_err, d_body) = daemon.call_tool("arm.step", json!({ "q": 0.5 }));
        let (c_err, c_body) = daemon.call_tool(ESTOP_CLEAR_TOOL, json!({}));
        let (a_err, a_body) = daemon.call_tool("arm.step", json!({ "q": 0.5 }));
        let estop_exists = latch_path(&receipts).exists();
        let _ = daemon.stop();
        let _ = graph.stop();
        (
            cap,
            d_err,
            d_body["error"]["code"].clone(),
            c_err,
            c_body["was_estopped"].clone(),
            c_body["estopped"].clone(),
            a_err,
            a_body["result"]["ok"].clone(),
            estop_exists,
            receipt_pairs(&receipts),
        )
    };
    assert_eq!(run_rcp2("det_a"), run_rcp2("det_b"));

    let run_refusal = |val: &str| {
        let dir = tempfile::tempdir().expect("tempdir");
        let manifest = dir.path().join("rcp.yaml");
        std::fs::write(&manifest, "robot: det\n").expect("write");
        let out = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"))
            .arg("--manifest")
            .arg(&manifest)
            .env(RCP_ENV, val)
            .stdin(Stdio::null())
            .output()
            .expect("run");
        (out.status.code(), out.stdout, out.stderr)
    };
    assert_eq!(run_refusal("3"), run_refusal("3"));
    assert_eq!(run_refusal(""), run_refusal(""));
}

const BODY_CARD: &str = include_str!("fixtures/body-arm-card.yaml");
const BODY_URDF: &str = include_str!("fixtures/body-arm.urdf");
const BODY_STANZA: &str = "body: {card: body/robot-card.yaml, urdf: body/robot.urdf}";

#[test]
fn invalid_body_refuses_on_one_stderr_line_before_starting() {
    // docs/rcp.md:620-624.
    let dir = tempfile::tempdir().unwrap();
    let manifest = dir.path().join("rcp.yaml");
    let receipts = dir.path().join("state/receipts.jsonl");
    std::fs::create_dir(dir.path().join("body")).unwrap();
    std::fs::write(dir.path().join("body/robot-card.yaml"), BODY_CARD).unwrap();
    std::fs::write(dir.path().join("body/robot.urdf"), "<model/>").unwrap();
    #[rustfmt::skip]
    let cases = [
        ("1", BODY_STANZA, "rcp.yaml", "CERULION_RCP=2"),
        ("1", "body: null", "rcp.yaml", "CERULION_RCP=2"),
        ("2", "body: null", "rcp.yaml", "card"),
        ("2", "body: {card: /outside, urdf: robot.urdf}", "rcp.yaml", "relative"),
        ("2", "body: {card: missing.yaml, urdf: robot.urdf}", "missing.yaml", "cannot read"),
        ("2", "body: {card: body, urdf: robot.urdf}", "body", "regular file"),
        ("2", BODY_STANZA, "robot.urdf", "expected a robot root element"),
        ("2", "robot: fallback", "robot.urdf", "expected a robot root element"),
    ];
    for (version, yaml, file, reason) in cases {
        std::fs::write(&manifest, yaml).unwrap();
        let out = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"))
            .arg("--manifest")
            .arg(&manifest)
            .arg("--receipts")
            .arg(&receipts)
            .env(RCP_ENV, version)
            .env("RUST_LOG", "off")
            .stdin(Stdio::null())
            .output()
            .unwrap();
        let stderr = String::from_utf8(out.stderr).unwrap();
        assert_eq!(out.status.code(), Some(1), "{stderr}");
        assert!(out.stdout.is_empty() && !receipts.parent().unwrap().exists());
        assert_eq!(stderr.lines().count(), 1, "{stderr}");
        assert!(stderr.contains(file) && stderr.contains(reason), "{stderr}");
    }
}

#[test]
fn mcp_reads_match_the_body_oracle_only_with_rcp2_and_both_sources() {
    // docs/rcp.md:620-631, 668-677.
    let dir = tempfile::tempdir().unwrap();
    let prefix = unique_prefix("body");
    let graph = StandInGraph::spawn(&prefix);
    let body = dir.path().join("body");
    std::fs::create_dir(&body).unwrap();
    let urdf = body.join("robot.urdf");
    std::fs::write(body.join("robot-card.yaml"), BODY_CARD).unwrap();
    std::fs::write(&urdf, BODY_URDF).unwrap();
    let oracle: Value =
        serde_json::from_str(include_str!("fixtures/body-arm-expected.json")).unwrap();
    let (uri, tool) = ("robot://body", "describe_robot");
    let cases = [
        ("2", BODY_STANZA, true),
        ("2", "", true),
        ("1", "", false),
        ("2", "", false),
    ];
    for (i, (version, stanza, served)) in cases.into_iter().enumerate() {
        if i == 3 {
            std::fs::remove_file(&urdf).unwrap();
        }
        let manifest = write_manifest(dir.path(), &prefix, stanza);
        let receipts = dir.path().join(format!("{i}.jsonl"));
        let mut daemon = StdioDaemon::spawn(&manifest, &receipts, Some(version));
        let resources = daemon.request("resources/list", json!({}));
        let tools = daemon.request("tools/list", json!({}));
        let resources = resources["result"]["resources"].as_array().unwrap();
        assert_eq!(resources.iter().any(|r| r["uri"] == uri), served);
        let tools = tools["result"]["tools"].as_array().unwrap();
        let descriptor = tools.iter().find(|t| t["name"] == tool);
        assert_eq!(descriptor.is_some(), served);
        let read = daemon.request("resources/read", json!({"uri":uri}));
        if let Some(tool_spec) = descriptor {
            let hints = &tool_spec["annotations"];
            assert_eq!(hints["readOnlyHint"], true);
            assert_eq!(hints["destructiveHint"], false);
            let schema = json!({"type":"object","properties":{},"additionalProperties":false});
            assert_eq!(tool_spec["inputSchema"], schema);
            let result = daemon.request("tools/call", json!({"name":tool,"arguments":{}}));
            let resource = &read["result"]["contents"][0];
            assert_eq!(resource["mimeType"], "application/json");
            assert_eq!(
                result.pointer("/result/content/0/text"),
                Some(&resource["text"])
            );
            let document = resource["text"].as_str().unwrap();
            assert_eq!(serde_json::from_str::<Value>(document).unwrap(), oracle);
            assert_eq!(result.pointer("/result/_meta/receipt/seq"), Some(&json!(0)));
            for (name, args, code) in [
                (tool, json!({"extra":true}), "invalid_args"),
                ("arm.step", json!({"q":0.0}), "limits_missing"),
            ] {
                let (error, response) = daemon.call_tool(name, args);
                assert!(error);
                assert_eq!(response["error"]["code"], code);
            }
            assert!(!daemon.call_tool("arm.peek", json!({})).0);
            #[rustfmt::skip]
            let entries = [(tool, "ok"), (tool, "error:invalid_args"), ("arm.step", "denied"), ("arm.peek", "ok")];
            assert_eq!(
                receipt_pairs(&receipts),
                entries.map(|(v, o)| (v.into(), o.into()))
            );
        } else {
            assert!(read["error"].is_object());
            let (error, response) = daemon.call_tool(tool, json!({}));
            assert!(error);
            assert_eq!(response["error"]["code"], "not_in_manifest");
        }
        let _ = daemon.stop();
    }
    assert_eq!(graph.received_tools(), ["arm.peek", "arm.peek"]);
    let _ = graph.stop();
}
