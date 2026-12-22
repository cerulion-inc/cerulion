// SPDX-License-Identifier: AGPL-3.0-only
//! Process-lifecycle bench for remote `topic-publish`: the real
//! `cerulion-remoted` robot daemon running this branch's code, driven by the
//! real `cerulion topic pub --robot` of this branch and of the released 2.2.0
//! CLI, and by `cerulion-connectd act` directly for the direct-dial cases.
//!
//! Pairing without a cloud login: the robot's state root is provisioned and
//! claimed on disk exactly as the daemon binary tests do
//! (`estop_full_stderr_test.rs`), with the desk key bound to the owner in the
//! device index. The desk config dir gets that desk key and a seeded
//! `auth.json`, so the CLI login gate passes without an account service.
//!
//! `cerulion topic pub --robot` dials by endpoint id only (it passes no
//! `--addr`), so the CLI cases go over the default relays. The direct cases
//! drive `cerulion-connectd act --addr 127.0.0.1:PORT --relay-disabled`.
//!
//! Marked `#[ignore]`. Run explicitly with:
//! `cargo test -p cerulion_remoted --test remote_publish_process_bench_test -- --ignored --nocapture --test-threads=1`
//!
//! Environment:
//! - `BENCH_CLI_NEW`: this branch's `cerulion` (default: next to the remoted binary)
//! - `BENCH_CONNECTD_NEW`: this branch's `cerulion-connectd` (default: next to it)
//! - `BENCH_RELEASED_DIR`: directory holding the released 2.2.0 `cerulion` and
//!   `cerulion-connectd`. Missing means the 2.2.0 cases fail, not skip.
//!
//! Frames are counted by a separate `cerulion topic echo --local` subscriber.
#![cfg(unix)]

use std::io::{BufRead, BufReader, Read};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_pairing::format::{AccountId, PrincipalKind, PublicKey, RobotId, RootSet};
use cerulion_pairing::verify::TrustStore;
use cerulion_remoted::DeviceAccountIndex;
use serde_json::{json, Value};
use serial_test::serial;

const RUNS: usize = 3;
const MAC_KEY: &[u8] = b"remote-publish-process-bench-mac";
const CHASSIS: &[u8] = b"process-bench-chassis-secret-not-serial-derived";
const T_NOW: u64 = 1_000_000_000_000;
const OWNER: AccountId = AccountId([10; 32]);
const ROBOT_SEED: u8 = 0x21;
const DESK_SEED: u8 = 0x22;
const LISTENING: &str = "cerulion_remoted: listening";

fn public(seed: u8) -> [u8; 32] {
    ed25519_dalek::SigningKey::from_bytes(&[seed; 32])
        .verifying_key()
        .to_bytes()
}

fn private_write(path: &Path, bytes: &[u8]) {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).unwrap();
    }
    std::fs::write(path, bytes).unwrap();
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600)).unwrap();
}

fn write_robot_state(root: &Path) {
    let remoted = root.join("remoted");
    std::fs::create_dir_all(&remoted).unwrap();
    private_write(&remoted.join("device_key"), &[ROBOT_SEED; 32]);
    private_write(&remoted.join("trust_store.mac_key"), MAC_KEY);
    let roots = RootSet::new(vec![PublicKey([1; 32])], 1).unwrap();
    let mut store = TrustStore::provision(
        RobotId([5; 32]),
        PublicKey(public(ROBOT_SEED)),
        roots,
        CHASSIS,
        T_NOW,
    )
    .unwrap()
    .with_path(remoted.join("trust_store"));
    store
        .claim(OWNER, CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();
    store.save(MAC_KEY).unwrap();
    let mut index = DeviceAccountIndex::new().with_path(remoted.join("device_index.json"));
    index.bind(PublicKey(public(DESK_SEED)), OWNER);
    index.save(MAC_KEY).unwrap();
}

fn sibling(name: &str) -> PathBuf {
    Path::new(env!("CARGO_BIN_EXE_cerulion-remoted"))
        .parent()
        .unwrap()
        .join(name)
}

fn env_path(name: &str, default: PathBuf) -> PathBuf {
    std::env::var_os(name).map(PathBuf::from).unwrap_or(default)
}

struct Robot {
    child: Child,
    root: tempfile::TempDir,
    eid: String,
    port: u16,
    log: Arc<Mutex<Vec<String>>>,
}

impl Robot {
    /// Start the robot daemon. `relay` false passes `--relay-disabled`.
    fn start(relay: bool) -> Robot {
        let root = tempfile::tempdir().unwrap();
        write_robot_state(root.path());
        let mut command = Command::new(env!("CARGO_BIN_EXE_cerulion-remoted"));
        command
            .arg("--state-root")
            .arg(root.path())
            .env("NO_COLOR", "1")
            .env("RUST_LOG", "info")
            .env("CERULION_FLASHBACK", "off")
            .env_remove("CERULION_NETWORK")
            .env_remove("CERULION_STATE_ROOT")
            .env_remove("CERULION_RELAY_URL")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::piped());
        if !relay {
            command.arg("--relay-disabled");
        }
        let mut child = command.spawn().expect("spawn cerulion-remoted");
        let stderr = child.stderr.take().unwrap();
        let log = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&log);
        std::thread::spawn(move || {
            for line in BufReader::new(stderr).lines().map_while(Result::ok) {
                sink.lock().unwrap().push(line);
            }
        });
        let deadline = Instant::now() + Duration::from_secs(90);
        loop {
            if log.lock().unwrap().iter().any(|l| l.contains(LISTENING)) {
                break;
            }
            if let Some(status) = child.try_wait().unwrap() {
                panic!(
                    "cerulion-remoted exited before listening ({status}): {:?}",
                    log.lock().unwrap()
                );
            }
            if Instant::now() > deadline {
                let _ = child.kill();
                panic!("cerulion-remoted did not listen: {:?}", log.lock().unwrap());
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        let facts: Value = serde_json::from_slice(
            &std::fs::read(root.path().join("remoted/beacon_facts.json")).unwrap(),
        )
        .unwrap();
        let eid = facts["eid"].as_str().unwrap().to_string();
        let port = u16::try_from(facts["iroh_port"].as_u64().unwrap()).unwrap();
        Robot {
            child,
            root,
            eid,
            port,
            log,
        }
    }
}

impl Drop for Robot {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        if std::env::var_os("BENCH_PRINT_ROBOT_LOG").is_some() {
            eprintln!("robot log: {:?}", self.log.lock().unwrap());
        }
        let _ = &self.root;
    }
}

/// A desk config dir with the paired desk key and a seeded login.
fn desk_home() -> tempfile::TempDir {
    let home = tempfile::tempdir().unwrap();
    private_write(&home.path().join("desk.key"), &[DESK_SEED; 32]);
    let auth = json!({
        "account_id": "process-bench",
        "session_token": "seed-session",
        "refresh_token": "seed-refresh",
        "expires_at_ns": u64::MAX,
        "logged_in_ever": true,
    });
    private_write(
        &home.path().join("auth.json"),
        &serde_json::to_vec_pretty(&auth).unwrap(),
    );
    home
}

/// Counts frames on a local topic with a separate `topic echo --local`.
struct EchoCounter {
    child: Child,
    arrivals: Arc<Mutex<Vec<Instant>>>,
}

impl EchoCounter {
    fn start(cli: &Path, home: &Path, topic: &str) -> EchoCounter {
        let mut child = Command::new(cli)
            .args(["topic", "echo", topic, "--local"])
            .env("CERULION_HOME", home)
            .env("NO_COLOR", "1")
            .env_remove("CERULION_NETWORK")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .expect("spawn topic echo");
        let stdout = child.stdout.take().unwrap();
        let arrivals = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&arrivals);
        std::thread::spawn(move || {
            // Each echoed message ends with a `---` line.
            for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                if line.trim() == "---" {
                    sink.lock().unwrap().push(Instant::now());
                }
            }
        });
        std::thread::sleep(Duration::from_millis(1500));
        EchoCounter { child, arrivals }
    }

    fn count(&self) -> usize {
        self.arrivals.lock().unwrap().len()
    }

    fn wait_for_first(&self, bound: Duration) -> Option<Instant> {
        let deadline = Instant::now() + bound;
        while self.count() == 0 && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(5));
        }
        self.arrivals.lock().unwrap().first().copied()
    }

    fn finish(mut self) -> Vec<Instant> {
        std::thread::sleep(Duration::from_millis(1200));
        let _ = self.child.kill();
        let _ = self.child.wait();
        self.arrivals.lock().unwrap().clone()
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Client {
    NewCli,
    ReleasedCli,
    NewConnectdDirect,
    ReleasedConnectdDirect,
}

impl Client {
    fn label(self) -> &'static str {
        match self {
            Client::NewCli => "new_cli_relayed",
            Client::ReleasedCli => "released_2.2.0_cli_relayed",
            Client::NewConnectdDirect => "new_connectd_direct",
            Client::ReleasedConnectdDirect => "released_2.2.0_connectd_direct",
        }
    }

    fn is_cli(self) -> bool {
        matches!(self, Client::NewCli | Client::ReleasedCli)
    }
}

struct Bins {
    new_cli: PathBuf,
    new_connectd: PathBuf,
    released_cli: PathBuf,
    released_connectd: PathBuf,
}

impl Bins {
    fn load() -> Bins {
        let released = std::env::var_os("BENCH_RELEASED_DIR").map(PathBuf::from);
        let (released_cli, released_connectd) = match released {
            Some(dir) => (dir.join("cerulion"), dir.join("cerulion-connectd")),
            None => (
                PathBuf::from("/nonexistent/cerulion"),
                PathBuf::from("/nonexistent/cerulion-connectd"),
            ),
        };
        Bins {
            new_cli: env_path("BENCH_CLI_NEW", sibling("cerulion")),
            new_connectd: env_path("BENCH_CONNECTD_NEW", sibling("cerulion-connectd")),
            released_cli,
            released_connectd,
        }
    }

    fn cli(&self, client: Client) -> &Path {
        match client {
            Client::ReleasedCli => &self.released_cli,
            _ => &self.new_cli,
        }
    }

    /// The command that publishes, plus the connectd it must spawn.
    fn publish_command(
        &self,
        client: Client,
        robot: &Robot,
        home: &Path,
        topic: &str,
        times: u64,
        rate: Option<f64>,
        wait_s: f64,
    ) -> Command {
        let message = r#"{"data":"bench"}"#;
        let mut command = if client.is_cli() {
            let mut c = Command::new(self.cli(client));
            c.args(["topic", "pub", topic, "std_msgs/String", message]);
            c.args(["--times", &times.to_string()]);
            if let Some(rate) = rate {
                c.args(["--rate", &rate.to_string()]);
            }
            c.args(["--wait-subscribers", &wait_s.to_string()]);
            c.args(["--robot", &robot.eid]);
            let connectd = match client {
                Client::ReleasedCli => &self.released_connectd,
                _ => &self.new_connectd,
            };
            c.env("CERULION_CONNECTD_BIN", connectd);
            c
        } else {
            let connectd = match client {
                Client::ReleasedConnectdDirect => &self.released_connectd,
                _ => &self.new_connectd,
            };
            let mut args = json!({
                "topic": topic,
                "type": "std_msgs/String",
                "message": {"data": "bench"},
                "times": times,
                "wait_subscribers_s": wait_s,
            });
            if let Some(rate) = rate {
                args["rate_hz"] = json!(rate);
            }
            let mut c = Command::new(connectd);
            c.args(["act", "--eid", &robot.eid]);
            c.args(["--addr", &format!("127.0.0.1:{}", robot.port)]);
            c.arg("--relay-disabled");
            c.args(["--key-file", &home.join("desk.key").display().to_string()]);
            c.args(["--verb", "topic-publish", "--args", &args.to_string()]);
            c.args(["--timeout", "30"]);
            c
        };
        command
            .env("CERULION_HOME", home)
            .env("NO_COLOR", "1")
            .env_remove("CERULION_NETWORK")
            .env_remove("CERULION_LOGIN_GATE")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        command
    }
}

struct Outcome {
    code: Option<i32>,
    stdout: String,
    stderr: String,
}

fn wait_child(child: &mut Child, bound: Duration) -> Outcome {
    let deadline = Instant::now() + bound;
    loop {
        if let Some(status) = child.try_wait().unwrap() {
            let mut stdout = String::new();
            let mut stderr = String::new();
            if let Some(mut o) = child.stdout.take() {
                let _ = o.read_to_string(&mut stdout);
            }
            if let Some(mut e) = child.stderr.take() {
                let _ = e.read_to_string(&mut stderr);
            }
            return Outcome {
                code: status.code(),
                stdout,
                stderr,
            };
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            return Outcome {
                code: None,
                stdout: String::new(),
                stderr: "timed out".to_string(),
            };
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn short(s: &str) -> String {
    let one = s.replace('\n', " | ");
    one.chars().take(300).collect()
}

fn children_named(parent: u32, name: &str) -> Vec<u32> {
    let mut out = Vec::new();
    let Ok(entries) = std::fs::read_dir("/proc") else {
        return out;
    };
    for entry in entries.flatten() {
        let Ok(pid) = entry.file_name().to_string_lossy().parse::<u32>() else {
            continue;
        };
        let Ok(stat) = std::fs::read_to_string(entry.path().join("stat")) else {
            continue;
        };
        // "pid (comm) state ppid ..."; comm may contain spaces.
        let Some(open) = stat.find('(') else { continue };
        let Some(close) = stat.rfind(')') else {
            continue;
        };
        let comm = &stat[open + 1..close];
        let rest: Vec<&str> = stat[close + 1..].split_whitespace().collect();
        let ppid = rest.get(1).and_then(|p| p.parse::<u32>().ok());
        if ppid == Some(parent) && comm == name {
            out.push(pid);
        }
    }
    out
}

fn alive(pid: u32) -> bool {
    Path::new(&format!("/proc/{pid}")).exists()
}

fn signal(target: &str, sig: &str) {
    let status = Command::new("kill")
        .args([sig, "--", target])
        .status()
        .expect("run kill");
    assert!(status.success(), "kill {sig} {target} failed");
}

fn span_ms(at: &[Instant]) -> u128 {
    match (at.first(), at.last()) {
        (Some(f), Some(l)) => l.duration_since(*f).as_millis(),
        _ => 0,
    }
}

fn topic_for(case: &str, client: Client, run: usize) -> String {
    format!(
        "/bench_proc/{}_{}_{}_{}",
        case,
        client.label().replace('.', "_"),
        run,
        std::process::id()
    )
}

/// Healthy publishes and the over-limit refusal, for each client.
fn healthy_and_over_limit(bins: &Bins, failures: &mut Vec<String>) {
    for client in [
        Client::NewCli,
        Client::ReleasedCli,
        Client::NewConnectdDirect,
        Client::ReleasedConnectdDirect,
    ] {
        let robot = Robot::start(client.is_cli());
        let home = desk_home();
        for (case, times, rate, expect_frames) in [
            ("healthy_single", 1u64, None, 1usize),
            ("healthy_exact_500ms", 6, Some(10.0), 6),
            ("over_limit", 7, Some(10.0), 0),
            ("over_limit_default_rate", 2, None, 0),
        ] {
            for run in 0..RUNS {
                let topic = topic_for(case, client, run);
                let counter = EchoCounter::start(&bins.new_cli, home.path(), &topic);
                let mut child = bins
                    .publish_command(client, &robot, home.path(), &topic, times, rate, 1.0)
                    .spawn()
                    .expect("spawn client");
                let outcome = wait_child(&mut child, Duration::from_secs(45));
                let frames = counter.finish();
                eprintln!(
                    "[bench] case={case} client={} run={run} frames={} span_ms={} exit={:?} stdout={:?} stderr={:?}",
                    client.label(),
                    frames.len(),
                    span_ms(&frames),
                    outcome.code,
                    short(&outcome.stdout),
                    short(&outcome.stderr),
                );
                let ok = frames.len() == expect_frames
                    && if expect_frames == 0 {
                        outcome.code != Some(0)
                    } else {
                        outcome.code == Some(0)
                    };
                if !ok {
                    failures.push(format!("{case} {} run {run}", client.label()));
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Interrupt {
    CtrlCDuringWait,
    CtrlCMidPublish,
    KillGroupMidPublish,
    KillParentOnlyMidPublish,
}

impl Interrupt {
    fn label(self) -> &'static str {
        match self {
            Interrupt::CtrlCDuringWait => "ctrl_c_during_wait",
            Interrupt::CtrlCMidPublish => "ctrl_c_mid_publish",
            Interrupt::KillGroupMidPublish => "sigkill_process_group_mid_publish",
            Interrupt::KillParentOnlyMidPublish => "sigkill_parent_only_mid_publish",
        }
    }
}

fn interrupts(bins: &Bins, failures: &mut Vec<String>) {
    for client in [Client::NewCli, Client::ReleasedCli] {
        let robot = Robot::start(true);
        let home = desk_home();
        for interrupt in [
            Interrupt::CtrlCDuringWait,
            Interrupt::CtrlCMidPublish,
            Interrupt::KillGroupMidPublish,
            Interrupt::KillParentOnlyMidPublish,
        ] {
            for run in 0..RUNS {
                let case = interrupt.label();
                let topic = topic_for(case, client, run);
                let during_wait = matches!(interrupt, Interrupt::CtrlCDuringWait);
                // A subscriber during the wait would end the wait at once, so
                // for the wait case it attaches after the interrupt.
                let mut counter = if during_wait {
                    None
                } else {
                    Some(EchoCounter::start(&bins.new_cli, home.path(), &topic))
                };
                let (times, rate, wait) = if during_wait {
                    (6u64, 10.0f64, 6.0f64)
                } else {
                    (6u64, 10.0f64, 1.0f64)
                };
                let mut command = bins.publish_command(
                    client,
                    &robot,
                    home.path(),
                    &topic,
                    times,
                    Some(rate),
                    wait,
                );
                command.process_group(0);
                let mut child = command.spawn().expect("spawn client");
                let pid = child.id();

                if during_wait {
                    std::thread::sleep(Duration::from_millis(1500));
                } else {
                    let first = counter
                        .as_ref()
                        .unwrap()
                        .wait_for_first(Duration::from_secs(20));
                    if first.is_none() {
                        failures.push(format!(
                            "{case} {} run {run}: no first frame",
                            client.label()
                        ));
                    }
                }
                let interrupted_at = Instant::now();
                let mut child_note = String::new();
                match interrupt {
                    Interrupt::CtrlCDuringWait | Interrupt::CtrlCMidPublish => {
                        signal(&pid.to_string(), "-INT");
                    }
                    Interrupt::KillGroupMidPublish => {
                        signal(&format!("-{pid}"), "-KILL");
                    }
                    Interrupt::KillParentOnlyMidPublish => {
                        let kids = children_named(pid, "cerulion-connectd");
                        signal(&pid.to_string(), "-KILL");
                        std::thread::sleep(Duration::from_millis(100));
                        let survivors: Vec<u32> =
                            kids.iter().copied().filter(|k| alive(*k)).collect();
                        child_note = format!("connectd_children={kids:?} surviving={survivors:?}");
                    }
                }
                let outcome = wait_child(&mut child, Duration::from_secs(45));
                if during_wait {
                    counter = Some(EchoCounter::start(&bins.new_cli, home.path(), &topic));
                    std::thread::sleep(Duration::from_secs(6));
                }
                let frames = counter.unwrap().finish();
                let last_after_interrupt = frames
                    .last()
                    .map(|l| {
                        if *l >= interrupted_at {
                            format!("{}", l.duration_since(interrupted_at).as_millis())
                        } else {
                            "before".to_string()
                        }
                    })
                    .unwrap_or("none".to_string());
                eprintln!(
                    "[bench] case={case} client={} run={run} frames={} span_ms={} last_frame_after_interrupt_ms={last_after_interrupt} exit={:?} {child_note} stderr={:?}",
                    client.label(),
                    frames.len(),
                    span_ms(&frames),
                    outcome.code,
                    short(&outcome.stderr),
                );
                let ok = match interrupt {
                    Interrupt::CtrlCDuringWait => frames.is_empty(),
                    Interrupt::KillGroupMidPublish => span_ms(&frames) <= 650,
                    // Ctrl+C and a parent-only kill are recorded, not bounded
                    // here: the docs say up to 500 ms can still go out, and a
                    // surviving connectd child keeps acknowledging probes.
                    _ => frames.len() <= 6,
                };
                if !ok {
                    failures.push(format!("{case} {} run {run}", client.label()));
                }
            }
        }
    }
}

#[test]
#[serial]
#[ignore = "process-lifecycle bench"]
fn bench_process_lifecycle_with_real_clients() {
    let bins = Bins::load();
    for (label, path) in [
        ("new cerulion", &bins.new_cli),
        ("new cerulion-connectd", &bins.new_connectd),
        ("released 2.2.0 cerulion", &bins.released_cli),
        ("released 2.2.0 cerulion-connectd", &bins.released_connectd),
    ] {
        assert!(path.exists(), "{label} not found at {}", path.display());
    }
    let mut failures = Vec::new();
    healthy_and_over_limit(&bins, &mut failures);
    interrupts(&bins, &mut failures);
    eprintln!("[bench] process failures={failures:?}");
    assert!(failures.is_empty(), "failed cases: {failures:?}");
}
