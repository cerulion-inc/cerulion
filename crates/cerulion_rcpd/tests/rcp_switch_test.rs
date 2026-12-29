// SPDX-License-Identifier: AGPL-3.0-only
//! Binary acceptance tests for `CERULION_RCP` (`docs/rcp.md`, "RCP version switch").

use std::ffi::OsStr;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Output, Stdio};
use std::sync::{
    atomic::{AtomicBool, AtomicU64, Ordering},
    mpsc, Arc, Mutex,
};
use std::thread::JoinHandle;
use std::time::Duration;

use cerud::receipt::ReceiptOutcome;
use cerulion_core::{message::ShmMessage, wire::MaxSliceLen, TransportManager};
use cerulion_rcpd::manifest::RcpManifest;
use cerulion_rcpd::tools::{latch_path, ReceiptLock, ESTOP_CLEAR_TOOL, ESTOP_TOOL};
use cerulion_rcpd::{Rcp, RCP_CAPABILITY_KEY, RCP_ENV, SERVER_NAME};
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};
use serial_test::serial;

const TIMEOUT: Duration = Duration::from_secs(60);
const INIT_PARAMS: &str =
    r#"{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"t","version":"0"}}"#;
const INIT_NOTE: &str = r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#;
const TOOLS_YAML: &str = "tools:\n\
  - { name: arm.step, description: Step., safety_class: reversible, timeout_ms: 5000, \
      input_schema: { type: object, properties: { q: { type: number } }, required: [q] } }\n\
  - { name: arm.peek, description: Peek., safety_class: read, timeout_ms: 5000, \
      input_schema: { type: object, properties: {} } }\n";
const OP_REFUSAL: &str = "RCP 2 cannot start with limits.estop_clear: operator: operator mode \
    needs the Operator clear verb, which is not built yet; limits.estop_clear: agent works";
static COUNTER: AtomicU64 = AtomicU64::new(0);

fn env(tag: &str, extra: &str) -> (tempfile::TempDir, String, PathBuf, PathBuf, PathBuf) {
    let dir = tempfile::tempdir().unwrap();
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let prefix = format!("rcpd_switch_{tag}_{}_{n}", std::process::id());
    let manifest = dir.path().join("rcp.yaml");
    let yaml = format!(
        "robot: switch_bot\njournal:\n  calls_topic: /{prefix}/calls\n  \
         results_topic: /{prefix}/results\n{TOOLS_YAML}{extra}"
    );
    std::fs::write(&manifest, yaml).unwrap();
    let receipts = dir.path().join("state/receipts.jsonl");
    let estop = latch_path(&receipts);
    (dir, prefix, manifest, receipts, estop)
}

fn bin_cmd(manifest: &Path, receipts: &Path, val: Option<&OsStr>) -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"));
    cmd.args([OsStr::new("--manifest"), manifest.as_os_str()])
        .args([OsStr::new("--receipts"), receipts.as_os_str()])
        .env_remove(cerulion_rcpd::eye::JEV_KEY_FILE_ENV)
        .env_remove("RUST_LOG");
    match val {
        Some(v) => cmd.env(RCP_ENV, v),
        None => cmd.env_remove(RCP_ENV),
    };
    cmd
}

fn run_bin(manifest: &Path, receipts: &Path, val: impl AsRef<OsStr>) -> Output {
    let mut c = bin_cmd(manifest, receipts, Some(val.as_ref()));
    c.stdin(Stdio::null()).output().unwrap()
}

fn stderr_lines(out: &Output) -> Vec<String> {
    let s = String::from_utf8_lossy(&out.stderr);
    s.lines().map(str::to_owned).collect()
}

fn receipt_pairs(path: &Path) -> Vec<(String, String)> {
    let entries = cerud::receipt::read_all(path).unwrap();
    let report = cerulion_rcpd::audit::verify_log(path).unwrap();
    assert_eq!(report.entries, entries.len());
    entries
        .into_iter()
        .map(|r| {
            let tag = match r.outcome {
                ReceiptOutcome::Intent => "intent".into(),
                ReceiptOutcome::Ok => "ok".into(),
                ReceiptOutcome::Denied => "denied".into(),
                ReceiptOutcome::Error(d) => format!("error:{d}"),
            };
            (r.verb, tag)
        })
        .collect()
}

struct Graph(
    Arc<AtomicBool>,
    Arc<Mutex<Vec<String>>>,
    Option<JoinHandle<()>>,
);

impl Graph {
    fn spawn(prefix: &str) -> Self {
        let mgr = TransportManager::init_default().unwrap();
        let (ct, rt) = (format!("/{prefix}/calls"), format!("/{prefix}/results"));
        let (stop, tools) = (
            Arc::new(AtomicBool::new(false)),
            Arc::new(Mutex::new(vec![])),
        );
        let (s, seen, (tx, rx)) = (Arc::clone(&stop), Arc::clone(&tools), mpsc::channel());
        let h = std::thread::spawn(move || {
            let calls = mgr.create_subscriber(&ct).unwrap();
            let len = MaxSliceLen::const_new(4096);
            let mut results = mgr.create_publisher_simple(&rt, len).unwrap();
            tx.send(()).unwrap();
            while !s.load(Ordering::Relaxed) {
                let mut got = false;
                calls
                    .try_receive(|m| {
                        got = true;
                        let r = RosString::build_reader(m.payload());
                        let c: Value = serde_json::from_str(r.data().unwrap()).unwrap();
                        let tool = c["tool"].as_str().unwrap();
                        seen.lock().unwrap().push(tool.into());
                        let rep = json!({"call_id": c["call_id"], "ok": true, "tool": tool});
                        let mut p = results.loan_proxy::<RosString>().unwrap();
                        p.set_data(&rep.to_string()).unwrap();
                    })
                    .unwrap();
                if !got {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
        });
        rx.recv_timeout(TIMEOUT).unwrap();
        Self(stop, tools, Some(h))
    }
    fn tools(&self) -> Vec<String> {
        self.1.lock().unwrap().clone()
    }
}

impl Drop for Graph {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
        let _ = self.2.take().map(JoinHandle::join);
    }
}

struct Daemon(Child, ChildStdin, mpsc::Receiver<String>, PathBuf, Value);

impl Daemon {
    fn spawn(manifest: &Path, receipts: &Path, rcp_env: Option<&str>) -> Self {
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let stderr = manifest.parent().unwrap().join(format!("stderr_{n}.log"));
        let mut cmd = bin_cmd(manifest, receipts, rcp_env.map(OsStr::new));
        let err_file = std::fs::File::create(&stderr).unwrap();
        cmd.stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(err_file);
        let mut child = cmd.spawn().unwrap();
        let (stdin, stdout) = (child.stdin.take().unwrap(), child.stdout.take().unwrap());
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            for l in BufReader::new(stdout).lines().map_while(Result::ok) {
                let _ = tx.send(l);
            }
        });
        let mut d = Self(child, stdin, rx, stderr, Value::Null);
        d.4 = d.req("initialize", serde_json::from_str(INIT_PARAMS).unwrap());
        writeln!(d.1, "{INIT_NOTE}").unwrap();
        d
    }

    fn req(&mut self, method: &str, params: Value) -> Value {
        let id = COUNTER.fetch_add(1, Ordering::Relaxed) + 1;
        let msg = json!({"jsonrpc": "2.0", "id": id, "method": method, "params": params});
        writeln!(self.1, "{msg}").unwrap();
        loop {
            let line = self.2.recv_timeout(TIMEOUT).unwrap_or_else(|e| {
                let err = std::fs::read_to_string(&self.3).unwrap_or_default();
                panic!("no reply to {method}: {e}; stderr:\n{err}")
            });
            let reply: Value = serde_json::from_str(&line).unwrap();
            if reply["id"] == id {
                return reply;
            }
        }
    }

    fn call(&mut self, name: &str, args: Value) -> (bool, Value) {
        let r = self.req("tools/call", json!({"name": name, "arguments": args}));
        let err = r["result"]["isError"].as_bool().unwrap_or(false);
        let text = r["result"]["content"][0]["text"].as_str().unwrap();
        (err, serde_json::from_str(text).unwrap())
    }

    fn stop(self) -> String {
        let path = self.3.clone();
        drop(self);
        std::fs::read_to_string(path).unwrap_or_default()
    }
}

impl Drop for Daemon {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// docs/rcp.md, RCP version switch: unset/1/2 start, log `rcp`, report capability; RCP 1 unlatched.
#[test]
#[serial]
fn unset_one_and_two_start_and_report_rcp() {
    let cases = [
        (None, 1, false),
        (Some("1"), 1, false),
        (Some("2"), 2, true),
    ];
    for (val, num, estop) in cases {
        let (_dir, prefix, manifest, receipts, estop_file) = env(&format!("start_{num}"), "");
        let graph = Graph::spawn(&prefix);
        let mut d = Daemon::spawn(&manifest, &receipts, val);
        assert_eq!(d.4["result"]["serverInfo"]["name"], json!(SERVER_NAME));
        let cap = &d.4["result"]["capabilities"]["experimental"][RCP_CAPABILITY_KEY];
        assert_eq!(*cap, json!({"number": num}));
        assert_eq!(estop_file.exists(), estop);
        if estop {
            let note = std::fs::read_to_string(&estop_file).unwrap();
            assert_eq!(note, "rcp 2 start\n");
        } else {
            let (err, b) = d.call("arm.step", json!({"q": 0.25}));
            assert!(!err && b["result"]["ok"] == json!(true) && graph.tools() == ["arm.step"]);
        }
        let stderr = d.stop();
        let n = num.to_string();
        let ok = stderr.lines().any(|l| {
            let t = l.split_once("cerulion-rcpd starting ").map(|(_, t)| t);
            l.contains("INFO") && t.is_some_and(|t| t.contains("rcp") && t.ends_with(&n))
        });
        assert!(ok, "missing INFO start log with rcp={n} in:\n{stderr}");
    }
}

/// docs/rcp.md, RCP version switch: bad values refuse in 1 line (exit 2) before lock/transport.
#[test]
#[serial]
fn bad_values_refuse_in_one_line_with_exit_2_before_lock_or_transport() {
    let dir = tempfile::tempdir().unwrap();
    let m = dir.path().join("rcp.yaml");
    std::fs::write(&m, "not: [valid: yaml").unwrap();
    let rdir = dir.path().join("never_created");
    let rpath = rdir.join("r.jsonl");
    for bad in ["3", "", "two", " 2", "2 ", "0", "v2", "2\n3"] {
        let out = run_bin(&m, &rpath, bad);
        let want =
            format!("invalid {RCP_ENV} value {bad:?}: allowed values are 1, 2 (or unset for 1)");
        assert_eq!((out.status.code(), out.stdout.is_empty()), (Some(2), true));
        assert_eq!(stderr_lines(&out), vec![want]);
        assert!(!rdir.exists());
        if matches!(bad, "3" | "") {
            assert_eq!(out, run_bin(&m, &rpath, bad));
        }
    }
    #[cfg(unix)]
    {
        use std::os::unix::ffi::OsStrExt;
        let o = run_bin(&m, &rpath, OsStr::from_bytes(b"\xff"));
        let lines = stderr_lines(&o);
        assert!(o.status.code() == Some(2) && o.stdout.is_empty() && lines.len() == 1);
        assert!(lines[0].contains(RCP_ENV) && lines[0].contains("1, 2") && !rdir.exists());
    }
    let (_d, _, lm, lr, estop) = env("bad_lock", "");
    let _lock = ReceiptLock::acquire(&lr).unwrap();
    let out = run_bin(&lm, &lr, "3");
    let want = "invalid CERULION_RCP value \"3\": allowed values are 1, 2 (or unset for 1)";
    assert_eq!(out.status.code(), Some(2));
    assert!(stderr_lines(&out) == [want] && !estop.exists());

    // Transport init made to fail: a project-local iceoryx2 config whose root
    // path is a regular file. A valid value then fails in transport init, so
    // an invalid value that still exits 2 with its one line was refused
    // before the transport opened.
    let cwd = dir.path().join("cwd");
    std::fs::create_dir_all(cwd.join("config")).unwrap();
    let rootfile = dir.path().join("rootfile");
    std::fs::write(&rootfile, "").unwrap();
    std::fs::write(
        cwd.join("config/iceoryx2.toml"),
        format!("[global]\nroot-path = {:?}\n", rootfile.to_str().unwrap()),
    )
    .unwrap();
    let (_d2, _, vm, vr, _) = env("bad_transport", "");
    let probe = |val: &str| {
        let mut c = bin_cmd(&vm, &vr, Some(OsStr::new(val)));
        c.current_dir(&cwd).stdin(Stdio::null()).output().unwrap()
    };
    let control = probe("1");
    let control_err = String::from_utf8_lossy(&control.stderr);
    assert!(
        control.status.code() == Some(1) && control_err.contains("transport"),
        "control run must fail in transport init: {control_err}"
    );
    for bad in ["3", ""] {
        let out = probe(bad);
        let want =
            format!("invalid {RCP_ENV} value {bad:?}: allowed values are 1, 2 (or unset for 1)");
        assert_eq!(out.status.code(), Some(2));
        assert_eq!(stderr_lines(&out), vec![want]);
    }
}

/// docs/rcp.md, RCP version switch: RCP 2 starts latched, refuses until clear, keeps `.estop`,
/// matches the hand-written oracle, and repeats identically across two runs.
#[test]
#[serial]
fn rcp2_starts_latched_refuses_until_clear_keeps_file_and_is_deterministic() {
    let run_rcp2 = |tag: &str| {
        let (_d, prefix, m, r, estop) = env(tag, "");
        let graph = Graph::spawn(&prefix);
        let mut d = Daemon::spawn(&m, &r, Some("2"));
        assert!(estop.exists());
        let (pe, pb) = d.call("arm.peek", json!({}));
        let (de, db) = d.call("arm.step", json!({"q": 0.5}));
        let msg = db["error"]["message"].as_str().unwrap_or("");
        assert!(!msg.contains("delete the latch file") && graph.tools() == ["arm.peek"]);
        let (ce, cb) = d.call(ESTOP_CLEAR_TOOL, json!({"reason": "ready"}));
        assert!(estop.exists());
        let (ae, ab) = d.call("arm.step", json!({"q": 0.5}));
        let cap = d.4["result"]["capabilities"]["experimental"][RCP_CAPABILITY_KEY].clone();
        let _ = d.stop();
        json!({
            "cap": cap, "peek": [!pe, pb["result"]["ok"]],
            "denied": [de, db["error"]["code"]],
            "clear": [ce, cb["was_estopped"], cb["estopped"], cb["graph_acknowledged"]],
            "admit": [ae, ab["result"]["ok"], ab["result"]["tool"]],
            "estop_exists": estop.exists(), "tools": graph.tools(), "receipts": receipt_pairs(&r),
        })
    };
    let expected = json!({
        "cap": {"number": 2}, "peek": [true, true], "denied": [true, "estopped"],
        "clear": [false, true, false, true], "admit": [false, true, "arm.step"],
        "estop_exists": true, "tools": ["arm.peek", "estop_clear", "arm.step"],
        "receipts": [
            ["arm.peek", "ok"], ["arm.step", "denied"], ["estop_clear", "intent"],
            ["estop_clear", "ok"], ["arm.step", "intent"], ["arm.step", "ok"]
        ],
    });
    let first = run_rcp2("det_a");
    assert_eq!(first, expected);
    assert_eq!(first, run_rcp2("det_b"));
}

/// docs/rcp.md, RCP version switch: RCP 2 re-engage (`clear`, `estop`, denied, `clear`, file kept).
#[test]
#[serial]
fn rcp2_reengage_estop_denies_mutation_until_second_clear_and_keeps_file() {
    let (_d, prefix, m, r, estop) = env("rcp2_reengage", "");
    let graph = Graph::spawn(&prefix);
    let mut d = Daemon::spawn(&m, &r, Some("2"));
    assert!(!d.call(ESTOP_CLEAR_TOOL, json!({})).0);
    let (err, b) = d.call(ESTOP_TOOL, json!({"reason": "halt"}));
    assert!(!err && b["estopped"] == json!(true));
    let (err, b) = d.call("arm.step", json!({"q": 0.5}));
    assert!(err && b["error"]["code"] == json!("estopped"));
    assert_eq!(graph.tools(), ["estop_clear", "estop"]);
    let (err, b) = d.call(ESTOP_CLEAR_TOOL, json!({}));
    assert!(!err && b["was_estopped"] == json!(true) && b["estopped"] == json!(false));
    assert!(!d.call("arm.step", json!({"q": 0.5})).0 && estop.exists());
    let _ = d.stop();
    let seen = graph.tools();
    assert_eq!(seen, ["estop_clear", "estop", "estop_clear", "arm.step"]);
}

/// docs/rcp.md, RCP version switch: RCP 1 after RCP 2 starts latched and clears by deleting `.estop`.
#[test]
#[serial]
fn rcp1_after_rcp2_starts_latched_and_clears_by_deleting_file() {
    let (_d, prefix, m, r, estop) = env("cross", "");
    let graph = Graph::spawn(&prefix);
    let mut rcp2 = Daemon::spawn(&m, &r, Some("2"));
    assert!(!rcp2.call(ESTOP_CLEAR_TOOL, json!({})).0 && estop.exists());
    let _ = rcp2.stop();
    let mut rcp1 = Daemon::spawn(&m, &r, Some("1"));
    let cap = rcp1.4["result"]["capabilities"]["experimental"][RCP_CAPABILITY_KEY].clone();
    let (err, b) = rcp1.call("arm.step", json!({"q": 1.0}));
    assert!(cap == json!({"number": 1}) && err && b["error"]["code"] == json!("estopped"));
    assert!(!rcp1.call(ESTOP_CLEAR_TOOL, json!({})).0 && !estop.exists());
    assert!(!rcp1.call("arm.step", json!({"q": 1.0})).0);
    let _ = rcp1.stop();
    assert_eq!(graph.tools(), ["estop_clear", "estop_clear", "arm.step"]);
}

/// docs/rcp.md, RCP version switch: deleting `.estop` never releases RCP 2; existing file kept.
#[test]
#[serial]
fn deleting_estop_file_never_releases_rcp2_and_existing_file_is_preserved() {
    let (_d, _, m, r, estop) = env("rcp2_restart", "");
    let _ = Daemon::spawn(&m, &r, Some("2")).stop();
    std::fs::remove_file(&estop).unwrap();
    let mut d = Daemon::spawn(&m, &r, Some("2"));
    assert_eq!(std::fs::read_to_string(&estop).unwrap(), "rcp 2 start\n");
    let (err, b) = d.call("arm.step", json!({"q": 0.0}));
    assert!(err && b["error"]["code"] == json!("estopped"));
    let _ = d.stop();
    std::fs::write(&estop, "operator hold\n").unwrap();
    let _ = Daemon::spawn(&m, &r, Some("2")).stop();
    assert_eq!(std::fs::read_to_string(&estop).unwrap(), "operator hold\n");
}

/// docs/rcp.md, RCP version switch: held lock refuses before creating `.estop`.
#[test]
#[serial]
fn rcp2_held_lock_refuses_before_creating_estop_file() {
    let (_d, _, m, r, estop) = env("rcp2_lock", "");
    let _lock = ReceiptLock::acquire(&r).unwrap();
    let out = run_bin(&m, &r, "2");
    let err = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1));
    assert!(err.contains("another cerulion-rcpd") && !estop.exists());
}

/// docs/rcp.md, RCP version switch: RCP 2 refuses `limits.estop_clear: operator`; RCP 1 unchanged.
#[test]
#[serial]
fn rcp2_operator_clear_refuses_to_start() {
    let (dir, _, m, r, estop) = env("rcp2_op", "limits:\n  estop_clear: operator\n");
    let out = run_bin(&m, &r, "2");
    assert_eq!((out.status.code(), out.stdout.is_empty()), (Some(2), true));
    assert_eq!(stderr_lines(&out), vec![OP_REFUSAL]);
    assert!(!r.parent().unwrap().exists() && !estop.exists());
    let mut rcp1 = Daemon::spawn(&m, &dir.path().join("rcp1/r.jsonl"), Some("1"));
    let reply = rcp1.req("tools/list", json!({}));
    let list = reply["result"]["tools"].as_array().unwrap();
    let names: Vec<_> = list.iter().filter_map(|t| t["name"].as_str()).collect();
    let (err, b) = rcp1.call(ESTOP_CLEAR_TOOL, json!({}));
    assert_eq!(names, ["arm.step", "arm.peek", "estop"]);
    assert!(err && b["error"]["code"] == json!("estop_clear_disabled"));
    let _ = rcp1.stop();
}

const BODY_CARD: &str = include_str!("fixtures/body-arm-card.yaml");
const BODY_URDF: &str = include_str!("fixtures/body-arm.urdf");
const BODY_STANZA: &str = "body: {card: body/robot-card.yaml, urdf: body/robot.urdf}";

#[test]
#[serial]
fn invalid_body_refuses_on_one_stderr_line_before_starting() {
    // docs/rcp.md: The Body (RCP 2, experimental).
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
        ("2", "body: {card: x}", "rcp.yaml", "missing field `urdf`"),
        ("2", "body: {card: x, urdf: y, extra: z}", "rcp.yaml", "unknown field `extra`"),
        ("2", "body: {card: ' ', urdf: y}", "rcp.yaml", "relative"),
        ("2", "body: {card: body/robot-card.yaml, urdf: absent.urdf}", "absent.urdf", "cannot read"),
        ("2", "body: {card: /outside, urdf: robot.urdf}", "rcp.yaml", "relative"),
        ("2", "body: {card: missing.yaml, urdf: robot.urdf}", "missing.yaml", "cannot read"),
        ("2", "body: {card: body, urdf: robot.urdf}", "body", "regular file"),
        ("2", BODY_STANZA, "robot.urdf", "expected a robot root element"),
        ("2", "robot: fallback", "robot.urdf", "expected a robot root element"),
    ];
    for (version, yaml, file, reason) in cases {
        std::fs::write(&manifest, yaml).unwrap();
        assert_body_startup_refusal(&manifest, &receipts, version, file, reason);
    }
    std::fs::write(dir.path().join("body/robot.urdf"), BODY_URDF).unwrap();
    let tool = TOOLS_YAML.replace("arm.peek", "describe_robot");
    std::fs::write(&manifest, format!("{BODY_STANZA}\n{tool}")).unwrap();
    assert_body_startup_refusal(
        &manifest,
        &receipts,
        "2",
        "rcp.yaml",
        "`describe_robot` is built in",
    );
}

#[test]
#[serial]
fn body_path_validation_rejects_rooted_or_prefixed_windows_paths() {
    let dir = tempfile::tempdir().unwrap();
    let manifest = dir.path().join("rcp.yaml");
    let body = dir.path().join("body");
    std::fs::create_dir(&body).unwrap();
    std::fs::write(body.join("robot-card.yaml"), BODY_CARD).unwrap();
    std::fs::write(body.join("robot.urdf"), BODY_URDF).unwrap();

    for bad in [
        r"\outside\card.yaml",
        r"\\server\share\card.yaml",
        "C:relative.yaml",
        r"C:\outside\card.yaml",
        "c:/outside/card.yaml",
        "/outside/card.yaml",
    ] {
        for yaml in [
            format!("body: {{card: '{bad}', urdf: body/robot.urdf}}\n"),
            format!("body: {{card: body/robot-card.yaml, urdf: '{bad}'}}\n"),
        ] {
            std::fs::write(&manifest, &yaml).unwrap();
            let err = RcpManifest::load_full_for(&manifest, Rcp::V2)
                .expect_err(&format!("should reject {bad:?}"))
                .to_string();
            assert!(
                err.contains("must be relative file paths"),
                "{bad:?}: {err}"
            );
        }
    }

    // An ordinary manifest-relative filename containing an internal backslash
    // remains valid on Unix (and is a relative path on Windows).
    #[cfg(unix)]
    {
        let card_rel = r"body/arm\v1-card.yaml";
        let urdf_rel = r"body/arm\v1.urdf";
        std::fs::write(dir.path().join(card_rel), BODY_CARD).unwrap();
        std::fs::write(dir.path().join(urdf_rel), BODY_URDF).unwrap();
        std::fs::write(
            &manifest,
            format!("body: {{card: '{card_rel}', urdf: '{urdf_rel}'}}\n"),
        )
        .unwrap();
        let loaded = RcpManifest::load_full_for(&manifest, Rcp::V2).unwrap();
        assert!(loaded.body.is_some());
    }
}

fn assert_body_startup_refusal(
    manifest: &Path,
    receipts: &Path,
    version: &str,
    file: &str,
    reason: &str,
) {
    let out = run_bin(manifest, receipts, version);
    let lines = stderr_lines(&out);
    assert_eq!(out.status.code(), Some(1), "{lines:?}");
    assert!(out.stdout.is_empty() && !receipts.parent().unwrap().exists());
    assert_eq!(lines.len(), 1, "{lines:?}");
    assert!(
        lines[0].contains(file) && lines[0].contains(reason),
        "{lines:?}"
    );
}

#[test]
#[serial]
fn either_missing_default_body_file_refuses_before_creating_receipts() {
    // docs/rcp.md: The Body (RCP 2, experimental).
    for (present, bytes, missing) in [
        ("robot-card.yaml", BODY_CARD, "robot.urdf"),
        ("robot.urdf", BODY_URDF, "robot-card.yaml"),
    ] {
        let (dir, _, manifest, receipts, _) = env("half_body", "");
        let body = dir.path().join("body");
        std::fs::create_dir(&body).unwrap();
        std::fs::write(body.join(present), bytes).unwrap();
        assert_body_startup_refusal(
            &manifest,
            &receipts,
            "2",
            missing,
            "missing default Body file",
        );
    }
}

#[cfg(unix)]
#[test]
#[serial]
fn a_default_body_path_that_cannot_be_checked_refuses_startup() {
    // docs/rcp.md: The Body (RCP 2, experimental).
    let (dir, _, manifest, receipts, _) = env("unreadable_body", "");
    // A file where the `body` directory belongs: neither default can be checked.
    std::fs::write(dir.path().join("body"), "").unwrap();
    assert_body_startup_refusal(
        &manifest,
        &receipts,
        "2",
        "robot-card.yaml",
        "cannot check file",
    );
}

/// One default Body entry: absent, a regular file, or a symbolic link.
#[cfg(unix)]
enum Entry {
    Absent,
    File(&'static str),
    Link(&'static str),
}

#[cfg(unix)]
fn place(path: &Path, entry: &Entry) {
    match entry {
        Entry::Absent => {}
        Entry::File(bytes) => std::fs::write(path, bytes).unwrap(),
        Entry::Link(target) => std::os::unix::fs::symlink(target, path).unwrap(),
    }
}

#[cfg(unix)]
#[test]
#[serial]
fn a_dangling_default_body_link_counts_as_present_and_refuses_startup() {
    // docs/rcp.md: The Body (RCP 2, experimental).
    use Entry::{Absent, File, Link};
    #[rustfmt::skip]
    let cases = [
        (Link("gone-card.yaml"), Link("gone.urdf"), "robot-card.yaml", "cannot read"),
        (Link("robot-card.yaml"), File(BODY_URDF), "robot-card.yaml", "cannot read"),
        (File(BODY_CARD), Link("gone.urdf"), "robot.urdf", "cannot read"),
        (Link("gone-card.yaml"), Absent, "robot.urdf", "missing default Body file"),
        (Absent, Link("gone.urdf"), "robot-card.yaml", "missing default Body file"),
    ];
    for (card, urdf, file, reason) in cases {
        let (dir, _, manifest, receipts, _) = env("dangling_body", "");
        let body = dir.path().join("body");
        std::fs::create_dir(&body).unwrap();
        place(&body.join("robot-card.yaml"), &card);
        place(&body.join("robot.urdf"), &urdf);
        assert_body_startup_refusal(&manifest, &receipts, "2", file, reason);
    }
}

#[cfg(unix)]
#[test]
#[serial]
fn a_dangling_default_body_directory_link_refuses_startup() {
    let (dir, _, manifest, receipts, _) = env("dangling_body_dir", "");
    std::os::unix::fs::symlink("missing-dir", dir.path().join("body")).unwrap();
    assert_body_startup_refusal(&manifest, &receipts, "2", "body", "cannot read");

    // A directory link whose target exists still loads the default Body.
    let (dir, _, manifest, _, _) = env("linked_body_dir", "");
    let release = dir.path().join("release");
    std::fs::create_dir(&release).unwrap();
    std::fs::write(release.join("robot-card.yaml"), BODY_CARD).unwrap();
    std::fs::write(release.join("robot.urdf"), BODY_URDF).unwrap();
    std::os::unix::fs::symlink("release", dir.path().join("body")).unwrap();
    let loaded = RcpManifest::load_full_for(&manifest, Rcp::V2).unwrap();
    assert!(loaded.body.is_some());
}

#[cfg(unix)]
#[test]
#[serial]
fn default_body_links_to_regular_files_build_the_body_oracle_twice() {
    // docs/rcp.md: The Body (RCP 2, experimental) and Body JSON.
    let (dir, _, manifest, _, _) = env("linked_body", "");
    let release = dir.path().join("release");
    let body = dir.path().join("body");
    std::fs::create_dir(&release).unwrap();
    std::fs::create_dir(&body).unwrap();
    std::fs::write(release.join("card.yaml"), BODY_CARD).unwrap();
    std::fs::write(release.join("arm.urdf"), BODY_URDF).unwrap();
    place(
        &body.join("robot-card.yaml"),
        &Entry::Link("../release/card.yaml"),
    );
    place(
        &body.join("robot.urdf"),
        &Entry::Link("../release/arm.urdf"),
    );
    let oracle: Value =
        serde_json::from_str(include_str!("fixtures/body-arm-expected.json")).unwrap();
    for _ in 0..2 {
        let loaded = RcpManifest::load_full_for(&manifest, Rcp::V2).unwrap();
        assert_eq!(loaded.body.expect("a Body").body_json(), oracle);
    }
}

const ONE_SHOT_EYES: &str = "eyes:
  jev:
    frame_topic: /rcpd_one_shot/wrist
    ask_topic: /rcpd_one_shot/ask
    answer_topic: /rcpd_one_shot/answer
    question_sets:
      - name: press
        state: A wrist camera frame.
        questions:
          rim: { type: box, instructions: The rim in `frame`. }
";

fn one_shot(args: &[&OsStr], rcp_env: Option<&str>) -> Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion-rcpd"));
    cmd.args(args)
        .env_remove(cerulion_rcpd::eye::JEV_KEY_FILE_ENV)
        .env_remove("RUST_LOG")
        .stdin(Stdio::null());
    match rcp_env {
        Some(v) => cmd.env(RCP_ENV, v),
        None => cmd.env_remove(RCP_ENV),
    };
    cmd.output().unwrap()
}

#[test]
#[serial]
fn jev_and_verify_bag_accept_a_body_manifest_without_reading_the_body() {
    // docs/rcp.md: The Body (RCP 2, experimental); `jev` and `--verify-bag`
    // accept the key and never read the Body, whatever CERULION_RCP says.
    let (dir, _, manifest, receipts, _) =
        env("one_shot", &format!("{BODY_STANZA}\n{ONE_SHOT_EYES}"));
    assert!(!dir.path().join("body").exists(), "no Body file to read");
    let (m, r) = (manifest.as_os_str(), receipts.as_os_str());
    let switch = receipts.parent().unwrap().join("jev.switch");
    let bag = dir.path().join("empty.mcap");
    cerulion_bag::BagWriter::create(&bag, cerulion_bag::BagWriterConfig::default(), &[])
        .unwrap()
        .finalize()
        .unwrap();
    let digest = cerud::receipt::args_digest(&json!({}));
    std::fs::create_dir_all(receipts.parent().unwrap()).unwrap();
    cerud::receipt::ReceiptLog::open(&receipts)
        .unwrap()
        .record_at("rcp", "arm.peek", &digest, ReceiptOutcome::Ok, 1)
        .unwrap();
    let joined = "eye answers joined: 0 of 0 answers have their receipt; 0 asks (0 without an \
                  answer in the recording), 0 late receipts, 0 requests recomputed from the \
                  recorded frame";
    for rcp_env in [None, Some("2")] {
        let jev = |action: &str| {
            let out = one_shot(
                &[
                    OsStr::new("jev"),
                    OsStr::new(action),
                    "--manifest".as_ref(),
                    m,
                    "--receipts".as_ref(),
                    r,
                ],
                rcp_env,
            );
            let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
            assert!(out.status.success(), "{action} {rcp_env:?}: {stderr}");
            assert!(stderr.is_empty(), "{action} {rcp_env:?}: {stderr}");
            String::from_utf8(out.stdout).unwrap()
        };
        let status = jev("status");
        assert!(status.starts_with("jev: off\n"), "{status}");
        assert!(
            status.contains("\ncredential: credential_missing\n"),
            "{status}"
        );
        assert!(jev("off").starts_with("Jev is off;"));
        assert_eq!(std::fs::read_to_string(&switch).unwrap().trim(), "off");
        assert!(jev("status").contains("\nswitch: off "));
        assert!(jev("on").starts_with("Jev is on."));
        assert_eq!(std::fs::read_to_string(&switch).unwrap().trim(), "on");
        let out = one_shot(
            &[
                "--verify-bag".as_ref(),
                bag.as_os_str(),
                "--manifest".as_ref(),
                m,
                "--receipts".as_ref(),
                r,
            ],
            rcp_env,
        );
        assert!(out.stdout.is_empty());
        assert_eq!(out.status.code(), Some(0), "{:?}", stderr_lines(&out));
        assert_eq!(stderr_lines(&out), [joined]);
    }
    assert!(!dir.path().join("body").exists());

    // The rest of the manifest is still checked.
    let text = std::fs::read_to_string(&manifest).unwrap();
    std::fs::write(&manifest, format!("{text}bogus: 1\n")).unwrap();
    for args in [
        &[
            OsStr::new("jev"),
            "status".as_ref(),
            "--manifest".as_ref(),
            m,
        ][..],
        &[
            "--verify-bag".as_ref(),
            bag.as_os_str(),
            "--manifest".as_ref(),
            m,
            "--receipts".as_ref(),
            r,
        ],
    ] {
        let out = one_shot(args, Some("2"));
        assert_eq!(out.status.code(), Some(1));
        let lines = stderr_lines(&out);
        assert!(
            lines.len() == 1 && lines[0].contains("unknown field `bogus`"),
            "{lines:?}"
        );
    }

    // The daemon launch still builds the Body, so the same manifest refuses.
    std::fs::write(&manifest, text).unwrap();
    std::fs::remove_dir_all(receipts.parent().unwrap()).unwrap();
    assert_body_startup_refusal(&manifest, &receipts, "1", "rcp.yaml", "CERULION_RCP=2");
    assert_body_startup_refusal(&manifest, &receipts, "2", "robot-card.yaml", "cannot read");
}

#[test]
#[serial]
fn mcp_reads_match_the_body_oracle_only_with_rcp2_and_both_sources() {
    // docs/rcp.md:628-639, 676-685.
    let (dir, prefix, manifest, _, _) = env("body", "");
    let base = std::fs::read_to_string(&manifest).unwrap();
    let graph = Graph::spawn(&prefix);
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
            std::fs::remove_dir_all(&body).unwrap();
        }
        std::fs::write(&manifest, format!("{base}{stanza}\n")).unwrap();
        let receipts = dir.path().join(format!("{i}.jsonl"));
        let mut daemon = Daemon::spawn(&manifest, &receipts, Some(version));
        let resources = daemon.req("resources/list", json!({}));
        let tools = daemon.req("tools/list", json!({}));
        let resources = resources["result"]["resources"].as_array().unwrap();
        assert_eq!(resources.iter().any(|r| r["uri"] == uri), served);
        let tools = tools["result"]["tools"].as_array().unwrap();
        let descriptor = tools.iter().find(|t| t["name"] == tool);
        assert_eq!(descriptor.is_some(), served);
        let read = daemon.req("resources/read", json!({"uri":uri}));
        if let Some(tool_spec) = descriptor {
            let hints = &tool_spec["annotations"];
            assert_eq!(hints["readOnlyHint"], true);
            assert_eq!(hints["destructiveHint"], false);
            let schema = json!({"type":"object","properties":{},"additionalProperties":false});
            assert_eq!(tool_spec["inputSchema"], schema);
            let result = daemon.req("tools/call", json!({"name":tool,"arguments":{}}));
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
                let (error, response) = daemon.call(name, args);
                assert!(error);
                assert_eq!(response["error"]["code"], code);
            }
            assert!(!daemon.call("arm.peek", json!({})).0);
            #[rustfmt::skip]
            let entries = [(tool, "ok"), (tool, "error:invalid_args"), ("arm.step", "denied"), ("arm.peek", "ok")];
            assert_eq!(
                receipt_pairs(&receipts),
                entries.map(|(v, o)| (v.into(), o.into()))
            );
        } else {
            assert!(read["error"].is_object());
            let (error, response) = daemon.call(tool, json!({}));
            assert!(error);
            assert_eq!(response["error"]["code"], "not_in_manifest");
        }
        let _ = daemon.stop();
    }
    assert_eq!(graph.tools(), ["arm.peek", "arm.peek"]);
}

#[test]
#[serial]
fn a_mismatched_body_with_incomplete_limits_still_serves_reads_and_denies_custom_motion() {
    // docs/rcp.md: The Body (RCP 2, experimental) and URDF and limits.
    let (dir, prefix, manifest, receipts, _) = env("unsafe_body", "");
    let graph = Graph::spawn(&prefix);
    let body = dir.path().join("body");
    std::fs::create_dir(&body).unwrap();
    std::fs::write(
        body.join("robot-card.yaml"),
        BODY_CARD.replace("shoulder", "spare"),
    )
    .unwrap();
    std::fs::write(
        body.join("robot.urdf"),
        BODY_URDF.replace(" velocity=\"2\"", ""),
    )
    .unwrap();

    let mut daemon = Daemon::spawn(&manifest, &receipts, Some("2"));
    let (error, body) = daemon.call("describe_robot", json!({}));
    assert!(!error);
    assert_eq!(
        body["differences"],
        json!([
            {"kind":"card_joint_not_in_urdf","joint":"spare","group":"arm"},
            {"kind":"urdf_joint_not_in_card","joint":"shoulder"}
        ])
    );
    assert_eq!(
        body["limits"],
        json!({"complete":false,"missing":[{"joint":"shoulder","fields":["velocity"]}]})
    );
    let (error, denied) = daemon.call("arm.step", json!({"q":0.0}));
    assert!(error);
    assert_eq!(denied["error"]["code"], "limits_missing");
    assert!(!daemon.call("arm.peek", json!({})).0);
    assert_eq!(graph.tools(), ["arm.peek"]);
}

#[test]
#[serial]
fn explicit_non_default_body_paths_serve_the_configured_files_not_the_defaults() {
    // docs/rcp.md: The Body (RCP 2, experimental); explicit body.card and
    // body.urdf paths must be parsed instead of the implicit defaults.
    let custom_stanza = "body: {card: custom/alt-card.yaml, urdf: custom/alt.urdf}\n";
    let (dir, _, manifest, receipts, _) = env("custom_body", custom_stanza);

    // Keep valid default files present so a loader that mistakenly parses the
    // defaults would still start and serve the wrong Body.
    let default_dir = dir.path().join("body");
    std::fs::create_dir(&default_dir).unwrap();
    std::fs::write(default_dir.join("robot-card.yaml"), BODY_CARD).unwrap();
    std::fs::write(default_dir.join("robot.urdf"), BODY_URDF).unwrap();

    let custom_dir = dir.path().join("custom");
    std::fs::create_dir(&custom_dir).unwrap();
    let alt_card = BODY_CARD
        .replace("model: Arm", "model: CustomArm")
        .replace("shoulder", "base_yaw");
    let alt_urdf = BODY_URDF.replace("shoulder", "base_yaw");
    std::fs::write(custom_dir.join("alt-card.yaml"), &alt_card).unwrap();
    std::fs::write(custom_dir.join("alt.urdf"), &alt_urdf).unwrap();

    let default_oracle: Value =
        serde_json::from_str(include_str!("fixtures/body-arm-expected.json")).unwrap();

    let mut daemon = Daemon::spawn(&manifest, &receipts, Some("2"));
    let read = daemon.req("resources/read", json!({"uri": "robot://body"}));
    let tool = daemon.req(
        "tools/call",
        json!({"name": "describe_robot", "arguments": {}}),
    );
    let resource_text = read["result"]["contents"][0]["text"].as_str().unwrap();
    assert_eq!(
        tool.pointer("/result/content/0/text")
            .and_then(Value::as_str),
        Some(resource_text)
    );
    let served: Value = serde_json::from_str(resource_text).unwrap();
    assert_eq!(served["identity"]["model"], json!("CustomArm"));
    assert_eq!(served["joints"][0]["name"], json!("base_yaw"));
    assert_eq!(served["differences"], json!([]));
    assert_eq!(served["limits"]["complete"], json!(true));
    assert_eq!(
        served["sources"],
        json!([
            {
                "role": "robot_card",
                "path": "custom/alt-card.yaml",
                "sha256": cerud::hash::sha256_hex(alt_card.as_bytes()),
            },
            {
                "role": "urdf",
                "path": "custom/alt.urdf",
                "sha256": cerud::hash::sha256_hex(alt_urdf.as_bytes()),
            }
        ])
    );
    assert_ne!(
        served["confirmation"]["fingerprint"],
        default_oracle["confirmation"]["fingerprint"]
    );
    let _ = daemon.stop();

    // Removing the default directory must not affect loading explicit paths.
    std::fs::remove_dir_all(&default_dir).unwrap();
    let loaded = RcpManifest::load_full_for(&manifest, Rcp::V2).unwrap();
    assert_eq!(loaded.body.expect("a Body").body_json(), served);
}

/// docs/rcp.md, RCP version switch: the RCP 2 operator refusal comes before the HTTP token check.
#[test]
#[serial]
fn rcp2_operator_clear_refusal_precedes_the_http_token_check() {
    let (_d, _, m, r, estop) = env("rcp2_op_http", "limits:\n  estop_clear: operator\n");
    let http = |manifest: &Path, val: &str| {
        let mut c = bin_cmd(manifest, &r, Some(OsStr::new(val)));
        c.arg("--http")
            .env_remove("CERULION_RCP_TOKEN")
            .stdin(Stdio::null())
            .output()
            .unwrap()
    };
    let out = http(&m, "2");
    assert_eq!((out.status.code(), out.stdout.is_empty()), (Some(2), true));
    assert_eq!(stderr_lines(&out), vec![OP_REFUSAL]);
    assert!(!estop.exists());
    // Without the refusal, a missing token is still reported first.
    let out = http(&m, "1");
    assert_eq!(out.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&out.stderr).contains("bearer token"));
    let bad = m.with_file_name("bad.yaml");
    std::fs::write(&bad, "not: [valid: yaml").unwrap();
    let out = http(&bad, "2");
    assert_eq!(out.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&out.stderr).contains("bearer token"));
}

/// docs/rcp.md, RCP version switch: the RCP 2 operator refusal comes before the Body sources are resolved.
#[test]
#[serial]
fn rcp2_operator_clear_refusal_precedes_body_source_errors() {
    let (dir, _, m, r, estop) = env(
        "rcp2_op_body",
        "limits:\n  estop_clear: operator\nbody: {card: body/missing-card.yaml, urdf: body/missing.urdf}\n",
    );
    let out = run_bin(&m, &r, "2");
    assert_eq!((out.status.code(), out.stdout.is_empty()), (Some(2), true));
    assert_eq!(stderr_lines(&out), vec![OP_REFUSAL]);
    assert!(!estop.exists());

    let mut http = bin_cmd(&m, &r, Some(OsStr::new("2")));
    let out = http
        .arg("--http")
        .env_remove("CERULION_RCP_TOKEN")
        .stdin(Stdio::null())
        .output()
        .unwrap();
    assert_eq!((out.status.code(), out.stdout.is_empty()), (Some(2), true));
    assert_eq!(stderr_lines(&out), vec![OP_REFUSAL]);

    // With the agent setting, the missing Body source is still the refusal.
    let agent = dir.path().join("agent.yaml");
    let text = std::fs::read_to_string(&m)
        .unwrap()
        .replace("estop_clear: operator", "estop_clear: agent");
    std::fs::write(&agent, text).unwrap();
    let out = run_bin(&agent, &dir.path().join("agent/r.jsonl"), "2");
    assert_ne!(out.status.code(), Some(0));
    assert_ne!(stderr_lines(&out), vec![OP_REFUSAL]);
    assert!(String::from_utf8_lossy(&out.stderr).contains("missing-card.yaml"));
}

/// The Body refusal comes before graph resolution, and a graph error still comes before the operator-clear refusal.
#[test]
#[serial]
fn body_refusal_precedes_graph_errors_and_graph_errors_precede_operator_clear() {
    let missing_body = "body: {card: body/missing-card.yaml, urdf: body/missing.urdf}\n";

    // Agent mode: a missing Body and a missing graph report the Body file.
    let (_d, _, m, r, _) = env(
        "agent_body_graph",
        &format!("graph: missing-graph.yaml\n{missing_body}"),
    );
    let out = run_bin(&m, &r, "2");
    let err = String::from_utf8_lossy(&out.stderr);
    assert_ne!(out.status.code(), Some(0));
    assert!(err.contains("missing-card.yaml"), "{err}");
    assert!(!err.contains("missing-graph.yaml"), "{err}");

    // Operator mode with a valid Body and a missing graph: the graph error, as on main.
    let (dir, _, m, r, _) = env(
        "op_graph",
        "graph: missing-graph.yaml\nlimits:\n  estop_clear: operator\n",
    );
    let body = dir.path().join("body");
    std::fs::create_dir(&body).unwrap();
    std::fs::write(body.join("robot-card.yaml"), BODY_CARD).unwrap();
    std::fs::write(body.join("robot.urdf"), BODY_URDF).unwrap();
    let out = run_bin(&m, &r, "2");
    let err = String::from_utf8_lossy(&out.stderr);
    assert_ne!(stderr_lines(&out), vec![OP_REFUSAL]);
    assert!(err.contains("cannot read graph"), "{err}");
    assert!(err.contains("missing-graph.yaml"), "{err}");

    // Operator mode with a missing Body and a missing graph: the Body error, not the operator refusal.
    let (_d, _, m, r, _) = env(
        "op_body_graph",
        &format!("graph: missing-graph.yaml\nlimits:\n  estop_clear: operator\n{missing_body}"),
    );
    let out = run_bin(&m, &r, "2");
    let err = String::from_utf8_lossy(&out.stderr);
    assert_ne!(stderr_lines(&out), vec![OP_REFUSAL]);
    assert!(err.contains("missing-card.yaml"), "{err}");
    assert!(!err.contains("missing-graph.yaml"), "{err}");
}

/// An invalid manifest surface or driver section comes before the operator-clear refusal.
#[test]
#[serial]
fn manifest_errors_precede_the_rcp2_operator_clear_refusal() {
    let dir = tempfile::tempdir().unwrap();
    let m = dir.path().join("rcp.yaml");
    let r = dir.path().join("state/receipts.jsonl");
    let run = |sections: &str| {
        let yaml = format!("robot: switch_bot\nlimits:\n  estop_clear: operator\n{sections}");
        std::fs::write(&m, yaml).unwrap();
        let out = run_bin(&m, &r, "2");
        assert_ne!(out.status.code(), Some(0));
        out
    };
    let driver = "driver: {command_topic: /c, outcome_topic: /o, observation_topic: /s}\n";
    let journal = "journal: {calls_topic: /c, results_topic: /o}\n";
    for (sections, expected) in [
        (
            "journal: {calls_topic: /same, results_topic: /same}\n".to_string(),
            "must differ",
        ),
        (format!("{driver}{journal}"), "cannot both be set"),
    ] {
        let out = run(&sections);
        let err = String::from_utf8_lossy(&out.stderr);
        assert_ne!(stderr_lines(&out), vec![OP_REFUSAL]);
        assert!(err.contains(expected), "{err}");
    }
    // A valid driver section without its arm Body is still the operator refusal.
    assert_eq!(stderr_lines(&run(driver)), vec![OP_REFUSAL]);
}

/// docs/rcp.md, RCP version switch: under RCP 1, `--http` without a token refuses with the
/// missing-token error before the manifest is read. The manifest path is a FIFO with no writer,
/// so a read of it would block instead of returning.
#[cfg(unix)]
#[test]
#[serial]
fn rcp1_http_without_token_refuses_before_reading_the_manifest() {
    use std::io::Read;
    let dir = tempfile::tempdir().unwrap();
    let fifo = dir.path().join("stalled.yaml");
    assert!(Command::new("mkfifo")
        .arg(&fifo)
        .status()
        .unwrap()
        .success());
    let receipts = dir.path().join("state/receipts.jsonl");
    for val in [None, Some("1")] {
        let mut c = bin_cmd(&fifo, &receipts, val.map(OsStr::new));
        c.arg("--http")
            .env_remove("CERULION_RCP_TOKEN")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        let mut child = c.spawn().unwrap();
        let start = std::time::Instant::now();
        let status = loop {
            if let Some(st) = child.try_wait().unwrap() {
                break st;
            }
            if start.elapsed() > Duration::from_secs(10) {
                let _ = child.kill();
                let _ = child.wait();
                panic!("RCP 1 ({val:?}) --http without a token blocked reading the manifest");
            }
            std::thread::sleep(Duration::from_millis(20));
        };
        let mut err = String::new();
        child
            .stderr
            .take()
            .unwrap()
            .read_to_string(&mut err)
            .unwrap();
        assert_eq!(status.code(), Some(1), "{err}");
        assert!(
            err.contains("the HTTP transport needs a bearer token: set CERULION_RCP_TOKEN"),
            "{err}"
        );
        assert!(
            !err.contains("manifest") && !err.contains("stalled.yaml"),
            "{err}"
        );
    }
}
