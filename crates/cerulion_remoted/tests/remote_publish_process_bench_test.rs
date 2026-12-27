// SPDX-License-Identifier: AGPL-3.0-only
//! Process-lifecycle bench for remote `topic-publish`: the real
//! `cerulion-remoted` robot daemon running this branch's code, driven by the
//! real `cerulion topic pub --robot` of this branch and of the released 2.2.0
//! CLI, and by `cerulion-connectd act` directly for the direct-dial cases.
//!
//! Pairing without a cloud login: the robot's state root is provisioned and
//! claimed on disk as the daemon binary tests do (`estop_full_stderr_test.rs`),
//! with the desk key bound to the owner in the device index. The desk config
//! dir gets that desk key and a seeded `auth.json`, so the CLI login gate
//! passes without an account service.
//!
//! `cerulion topic pub --robot` dials by endpoint id only (it passes no
//! `--addr`), so the CLI cases go over the default relays. The direct cases
//! drive `cerulion-connectd act --addr 127.0.0.1:PORT --relay-disabled`.
//!
//! Every case verifies:
//! - the robot binary path, version, and sha256;
//! - the robot's `remoted/receipts.log` gained at least one receipt for the
//!   request (proving the call reached this capped daemon);
//! - a known-count subscriber control (publish 5 locally, count 5) before any
//!   case runs;
//! - for every zero-frame case, a post-case local sentinel frame is received
//!   by the same subscriber, proving it was attached and able to receive.
//!
//! Marked `#[ignore]`. Run explicitly with:
//! `cargo test -p cerulion_remoted --test remote_publish_process_bench_test -- --ignored --nocapture --test-threads=1`
#![cfg(unix)]

use std::io::{BufRead, BufReader, Read};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::TransportManager;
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

fn binary_identity(bin: &Path) -> String {
    let version = Command::new(bin)
        .arg("--version")
        .output()
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_else(|e| format!("version-err:{e}"));
    let sha = Command::new("sha256sum")
        .arg(bin)
        .output()
        .map(|o| {
            String::from_utf8_lossy(&o.stdout)
                .split_whitespace()
                .next()
                .unwrap_or("unknown")
                .to_string()
        })
        .unwrap_or_else(|_| "sha-err".to_string());
    format!("path={} version={:?} sha256={sha}", bin.display(), version)
}

struct Robot {
    child: Child,
    root: tempfile::TempDir,
    eid: String,
    port: u16,
    log: Arc<Mutex<Vec<String>>>,
}

impl Robot {
    fn start(relay: bool) -> Robot {
        let root = tempfile::tempdir().unwrap();
        write_robot_state(root.path());
        let remoted_bin = Path::new(env!("CARGO_BIN_EXE_cerulion-remoted"));
        let mut command = Command::new(remoted_bin);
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

    fn receipt_count(&self) -> usize {
        let path = self.root.path().join("remoted/receipts.log");
        match std::fs::read_to_string(path) {
            Ok(text) => text.lines().filter(|l| !l.trim().is_empty()).count(),
            Err(_) => 0,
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

/// Counts frames on a local topic using an in-process iceoryx2 subscriber on
/// the same host as `cerulion-remoted`.
struct ShmCounter {
    arrivals: Arc<Mutex<Vec<Instant>>>,
    sentinels: Arc<AtomicUsize>,
    done: Arc<AtomicBool>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl ShmCounter {
    fn start(topic: &str) -> Self {
        Self::start_after(topic, Duration::ZERO)
    }

    fn start_after(topic: &str, delay: Duration) -> Self {
        let topic = topic.to_string();
        let arrivals = Arc::new(Mutex::new(Vec::new()));
        let sentinels = Arc::new(AtomicUsize::new(0));
        let done = Arc::new(AtomicBool::new(false));
        let ready = Arc::new(AtomicBool::new(false));
        let a = Arc::clone(&arrivals);
        let st = Arc::clone(&sentinels);
        let d = Arc::clone(&done);
        let r = Arc::clone(&ready);
        let handle = std::thread::spawn(move || {
            if !delay.is_zero() {
                std::thread::sleep(delay);
            }
            let manager = TransportManager::get_or_init().expect("process transport");
            let sub = manager
                .create_subscriber(&topic)
                .expect("create subscriber");
            r.store(true, Ordering::Release);
            while !d.load(Ordering::Relaxed) {
                let _ = sub.try_receive(|m| {
                    if m.payload().windows(7).any(|w| w == b"control") {
                        st.fetch_add(1, Ordering::Relaxed);
                    } else {
                        a.lock().unwrap().push(Instant::now());
                    }
                });
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        if delay.is_zero() {
            let until = Instant::now() + Duration::from_secs(5);
            while !ready.load(Ordering::Acquire) && Instant::now() < until {
                std::thread::sleep(Duration::from_millis(2));
            }
            assert!(ready.load(Ordering::Acquire), "subscriber did not attach");
        }
        Self {
            arrivals,
            sentinels,
            done,
            handle: Some(handle),
        }
    }

    fn non_sentinel_count(&self) -> usize {
        self.arrivals.lock().unwrap().len()
    }

    fn sentinel_count(&self) -> usize {
        self.sentinels.load(Ordering::Relaxed)
    }

    fn finish_split(self) -> (usize, usize) {
        let sentinels = self.sentinel_count();
        (sentinels, self.finish().len())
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
        std::thread::sleep(Duration::from_millis(400));
        self.done.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
        self.arrivals.lock().unwrap().clone()
    }
}

fn publish_local_frames(topic: &str, count: u64) {
    let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
    let running = AtomicBool::new(true);
    let req = cerulion_msgio::publish::PubRequest {
        topic,
        message: r#"{"data":"control"}"#,
        times: count,
        rate_hz: Some(50.0),
        wait_subscribers: Duration::from_secs(2),
    };
    let report = cerulion_msgio::publish::publish_message(
        &req,
        &walker,
        "std_msgs/String",
        &running,
        |_| (),
    )
    .expect("local control publish succeeds");
    assert_eq!(report.frames, count);
    assert!(
        report.subscribers >= 1,
        "control publish on {topic} saw 0 subscribers"
    );
}

fn verify_subscriber_control() {
    let topic = format!("/bench_proc/control_count_{}", std::process::id());
    let counter = ShmCounter::start(&topic);
    publish_local_frames(&topic, 5);
    let deadline = Instant::now() + Duration::from_secs(3);
    while counter.sentinel_count() < 5 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(5));
    }
    let got = counter.finish_split().0;
    eprintln!("[bench] control_subscriber expected=5 counted={got}");
    assert_eq!(got, 5, "subscriber control must count all 5 local frames");
}

fn verify_zero_frames_with_sentinel(topic: &str, counter: ShmCounter) -> usize {
    let before = counter.non_sentinel_count();
    // The sentinel goes through the measured topic and the measured reader, so it
    // proves that reader can receive. Its payload differs from the remote
    // "bench" payload, so a late remote frame cannot stand in for it.
    publish_local_frames(topic, 1);
    let deadline = Instant::now() + Duration::from_secs(3);
    while counter.sentinel_count() < 1 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(5));
    }
    // Give a frame that was still on its way a moment to arrive before counting.
    std::thread::sleep(Duration::from_millis(50));
    let (sentinels, total) = counter.finish_split();
    assert!(
        sentinels >= 1,
        "post-case sentinel on {topic} was not received by the measured reader"
    );
    assert_eq!(
        total,
        before,
        "{topic} received {} non-sentinel frame(s) after the case ended",
        total.saturating_sub(before)
    );
    before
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

struct PublishSpec<'a> {
    topic: &'a str,
    times: u64,
    rate: Option<f64>,
    wait_s: f64,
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

    fn publish_command(
        &self,
        client: Client,
        robot: &Robot,
        home: &Path,
        spec: &PublishSpec<'_>,
    ) -> Command {
        let PublishSpec {
            topic,
            times,
            rate,
            wait_s,
        } = *spec;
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
    one.chars().take(320).collect()
}

fn children_named(parent: u32, name: &str) -> Vec<u32> {
    #[cfg(target_os = "linux")]
    {
        linux_children_named(parent, name)
    }
    #[cfg(not(target_os = "linux"))]
    {
        ps_children_named(parent, name)
    }
}

#[cfg(target_os = "linux")]
fn linux_children_named(parent: u32, name: &str) -> Vec<u32> {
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
        let Some(open) = stat.find('(') else { continue };
        let Some(close) = stat.rfind(')') else {
            continue;
        };
        let comm = &stat[open + 1..close];
        // comm is cut to 15 characters, so match the executable's basename
        // from cmdline first and fall back to the truncated comm.
        let exe = std::fs::read(entry.path().join("cmdline"))
            .ok()
            .map(|raw| {
                String::from_utf8_lossy(&raw)
                    .split('\0')
                    .next()
                    .unwrap_or("")
                    .to_string()
            })
            .and_then(|argv0| {
                Path::new(&argv0)
                    .file_name()
                    .map(|n| n.to_string_lossy().to_string())
            });
        let matches_name = match exe.as_deref() {
            Some(base) if !base.is_empty() => base == name,
            _ => comm == &name[..name.len().min(15)],
        };
        let rest: Vec<&str> = stat[close + 1..].split_whitespace().collect();
        let ppid = rest.get(1).and_then(|p| p.parse::<u32>().ok());
        if ppid == Some(parent) && matches_name {
            out.push(pid);
        }
    }
    out
}

#[cfg(not(target_os = "linux"))]
fn ps_children_named(parent: u32, name: &str) -> Vec<u32> {
    let mut out = Vec::new();
    let Ok(output) = Command::new("ps")
        .args(["-axo", "pid=,ppid=,comm="])
        .output()
    else {
        return out;
    };
    if !output.status.success() {
        return out;
    }
    for line in String::from_utf8_lossy(&output.stdout).lines() {
        let mut parts = line.split_whitespace();
        let Some(pid) = parts.next().and_then(|p| p.parse::<u32>().ok()) else {
            continue;
        };
        let Some(ppid) = parts.next().and_then(|p| p.parse::<u32>().ok()) else {
            continue;
        };
        let comm = parts.collect::<Vec<_>>().join(" ");
        let base = Path::new(&comm)
            .file_name()
            .map(|n| n.to_string_lossy().to_string())
            .unwrap_or_default();
        if ppid == parent && base == name {
            out.push(pid);
        }
    }
    out
}

fn alive(pid: u32) -> bool {
    #[cfg(target_os = "linux")]
    {
        Path::new(&format!("/proc/{pid}")).exists()
    }
    #[cfg(not(target_os = "linux"))]
    {
        Command::new("kill")
            .args(["-0", &pid.to_string()])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .is_ok_and(|status| status.success())
    }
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

/// Relay readiness check, run before the first counted run on a relay robot.
/// Asks the robot for `lease-status` over the default relays (read-only), and
/// waits until the robot answers or `limit` passes. Counted runs are never
/// retried; this only makes sure the robot has published its relay record.
fn wait_relay_reachable(bins: &Bins, robot: &Robot, home: &Path, limit: Duration) {
    let started = Instant::now();
    let deadline = started + limit;
    let mut attempts = 0u32;
    loop {
        attempts += 1;
        let mut child = Command::new(&bins.new_connectd)
            .args(["act", "--eid", &robot.eid])
            .args(["--key-file", &home.join("desk.key").display().to_string()])
            .args(["--verb", "lease-status", "--args", "{}", "--timeout", "10"])
            .env("CERULION_HOME", home)
            .env("NO_COLOR", "1")
            .env_remove("CERULION_NETWORK")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn relay readiness probe");
        let outcome = wait_child(&mut child, Duration::from_secs(20));
        if outcome.code == Some(3) || outcome.code.is_none() {
            eprintln!(
                "[bench] relay_not_ready eid={} attempt={attempts} at_ms={} exit={:?} stderr={:?}",
                &robot.eid[..12],
                started.elapsed().as_millis(),
                outcome.code,
                short(&outcome.stderr)
            );
        }
        // Exit 3 is "could not be reached"; any other exit means the robot answered.
        if outcome.code.is_some() && outcome.code != Some(3) {
            eprintln!(
                "[bench] relay_ready eid={} attempts={attempts} waited_ms={} exit={:?}",
                &robot.eid[..12],
                started.elapsed().as_millis(),
                outcome.code
            );
            return;
        }
        if Instant::now() >= deadline {
            panic!(
                "robot {} not reachable over the relay within {limit:?} ({attempts} attempts): {}",
                robot.eid,
                short(&outcome.stderr)
            );
        }
        std::thread::sleep(Duration::from_millis(500));
    }
}

fn healthy_and_over_limit(bins: &Bins, failures: &mut Vec<String>) {
    for client in [
        Client::NewCli,
        Client::ReleasedCli,
        Client::NewConnectdDirect,
        Client::ReleasedConnectdDirect,
    ] {
        let robot = Robot::start(client.is_cli());
        let home = desk_home();
        if client.is_cli() {
            wait_relay_reachable(bins, &robot, home.path(), Duration::from_secs(90));
        }
        for (case, times, rate, wait_s, delayed_sub_ms, expect_frames) in [
            ("healthy_single", 1u64, None, 1.0f64, 0u64, 1usize),
            // Single publish whose subscriber attaches at 180 ms, so the request
            // ages past 100 ms and the reachability check runs before the frame.
            ("healthy_single_aged_wait", 1, None, 1.0, 180, 1),
            ("healthy_exact_500ms", 6, Some(10.0), 1.0, 0, 6),
            // Wait ages the request past 100 ms so the liveness probe runs on
            // both new and released 2.2.0 clients, direct and relayed.
            ("healthy_aged_wait_500ms", 6, Some(10.0), 0.25, 180, 6),
            ("over_limit", 7, Some(10.0), 1.0, 0, 0),
            ("over_limit_default_rate", 2, None, 1.0, 0, 0),
        ] {
            for run in 0..RUNS {
                let topic = topic_for(case, client, run);
                let receipts_before = robot.receipt_count();
                let counter = if delayed_sub_ms > 0 {
                    ShmCounter::start_after(&topic, Duration::from_millis(delayed_sub_ms))
                } else {
                    ShmCounter::start(&topic)
                };
                let t0 = Instant::now();
                let mut child = bins
                    .publish_command(
                        client,
                        &robot,
                        home.path(),
                        &PublishSpec {
                            topic: &topic,
                            times,
                            rate,
                            wait_s,
                        },
                    )
                    .spawn()
                    .expect("spawn client");
                let outcome = wait_child(&mut child, Duration::from_secs(45));
                let client_done_ms = t0.elapsed().as_millis();
                let receipts_after = robot.receipt_count();
                let mut first_frame_ms = "n/a".to_string();
                let (frame_count, span) = if expect_frames == 0 {
                    (verify_zero_frames_with_sentinel(&topic, counter), 0)
                } else {
                    let frames = counter.finish();
                    first_frame_ms = frames
                        .first()
                        .map(|f| {
                            if *f >= t0 {
                                f.duration_since(t0).as_millis().to_string()
                            } else {
                                "before_spawn".to_string()
                            }
                        })
                        .unwrap_or_else(|| "none".to_string());
                    (frames.len(), span_ms(&frames))
                };
                eprintln!(
                    "[bench] case={case} client={} run={run} frames={frame_count} span_ms={span} delayed_sub_ms={delayed_sub_ms} first_frame_ms={first_frame_ms} client_done_ms={client_done_ms} receipts_delta={} exit={:?} stdout={:?} stderr={:?}",
                    client.label(),
                    receipts_after.saturating_sub(receipts_before),
                    outcome.code,
                    short(&outcome.stdout),
                    short(&outcome.stderr),
                );
                let reached_robot = receipts_after > receipts_before;
                let ok = reached_robot
                    && frame_count == expect_frames
                    && if expect_frames == 0 {
                        // A refusal exits nonzero. A timeout is killed and has no exit code.
                        matches!(outcome.code, Some(code) if code != 0)
                    } else {
                        outcome.code == Some(0)
                    };
                if !ok {
                    failures.push(format!(
                        "{case} {} run {run} (frames={frame_count}, receipts_delta={}, exit={:?})",
                        client.label(),
                        receipts_after.saturating_sub(receipts_before),
                        outcome.code
                    ));
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Interrupt {
    CtrlCGroupDuringWait,
    CtrlCParentOnlyDuringWait,
    CtrlCMidPublish,
    KillGroupMidPublish,
    KillParentOnlyMidPublish,
}

impl Interrupt {
    fn label(self) -> &'static str {
        match self {
            Interrupt::CtrlCGroupDuringWait => "ctrl_c_group_during_wait",
            Interrupt::CtrlCParentOnlyDuringWait => "ctrl_c_parent_only_during_wait",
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
        wait_relay_reachable(bins, &robot, home.path(), Duration::from_secs(90));
        for interrupt in [
            Interrupt::CtrlCGroupDuringWait,
            Interrupt::CtrlCParentOnlyDuringWait,
            Interrupt::CtrlCMidPublish,
            Interrupt::KillGroupMidPublish,
            Interrupt::KillParentOnlyMidPublish,
        ] {
            for run in 0..RUNS {
                let case = interrupt.label();
                let topic = topic_for(case, client, run);
                let receipts_before = robot.receipt_count();
                let during_wait = matches!(
                    interrupt,
                    Interrupt::CtrlCGroupDuringWait | Interrupt::CtrlCParentOnlyDuringWait
                );
                let mut counter = if during_wait {
                    None
                } else {
                    Some(ShmCounter::start(&topic))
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
                    &PublishSpec {
                        topic: &topic,
                        times,
                        rate: Some(rate),
                        wait_s: wait,
                    },
                );
                command.process_group(0);
                let t0 = Instant::now();
                let mut child = command.spawn().expect("spawn client");
                let pid = child.id();
                let mut receipt_seen_ms: Option<u128> = None;

                if during_wait {
                    // Wait until the robot logs the intent receipt so we know the
                    // request actually entered the subscriber wait before Ctrl+C.
                    let deadline = Instant::now() + Duration::from_secs(20);
                    while robot.receipt_count() == receipts_before && Instant::now() < deadline {
                        std::thread::sleep(Duration::from_millis(20));
                    }
                    receipt_seen_ms = Some(t0.elapsed().as_millis());
                    std::thread::sleep(Duration::from_millis(150));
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
                let kids_before = children_named(pid, "cerulion-connectd");
                if kids_before.is_empty() {
                    failures.push(format!(
                        "{case} {} run {run}: no cerulion-connectd child of the CLI found",
                        client.label()
                    ));
                }
                let interrupted_at = Instant::now();
                let signal_sent_ms = interrupted_at.duration_since(t0).as_millis();
                match interrupt {
                    Interrupt::CtrlCGroupDuringWait | Interrupt::CtrlCMidPublish => {
                        // A terminal Ctrl+C delivers SIGINT to the foreground process group.
                        signal(&format!("-{pid}"), "-INT");
                    }
                    Interrupt::CtrlCParentOnlyDuringWait => {
                        // Parent-only SIGINT (e.g. kill -INT <pid>): documents that
                        // cerulion-connectd does not receive SIGINT and continues.
                        signal(&pid.to_string(), "-INT");
                    }
                    Interrupt::KillGroupMidPublish => {
                        signal(&format!("-{pid}"), "-KILL");
                    }
                    Interrupt::KillParentOnlyMidPublish => {
                        signal(&pid.to_string(), "-KILL");
                    }
                }
                std::thread::sleep(Duration::from_millis(150));
                let survivors: Vec<u32> =
                    kids_before.iter().copied().filter(|k| alive(*k)).collect();
                // Parent-only signals must leave cerulion-connectd running; group
                // signals must end it. Checked 150 ms after the signal.
                let expect_survivor = matches!(
                    interrupt,
                    Interrupt::CtrlCParentOnlyDuringWait | Interrupt::KillParentOnlyMidPublish
                );
                if !kids_before.is_empty() && survivors.is_empty() == expect_survivor {
                    failures.push(format!(
                        "{case} {} run {run}: connectd survivors={survivors:?} (expected {})",
                        client.label(),
                        if expect_survivor { "alive" } else { "none" }
                    ));
                }
                let mut sub_scheduled_ms: Option<u128> = None;
                if during_wait {
                    // Attach the subscriber strictly AFTER SIGINT (signal_sent_ms + 600 ms)
                    // so cold relay handshake time never races with the delayed subscriber.
                    sub_scheduled_ms = Some(t0.elapsed().as_millis() + 450);
                    counter = Some(ShmCounter::start_after(&topic, Duration::from_millis(450)));
                }
                let outcome = wait_child(&mut child, Duration::from_secs(45));
                let child_exited_ms = t0.elapsed().as_millis();
                let child_note = format!(
                    "receipt_seen_ms={receipt_seen_ms:?} signal_sent_ms={signal_sent_ms} sub_scheduled_ms={sub_scheduled_ms:?} child_exited_ms={child_exited_ms} connectd_children={kids_before:?} surviving={survivors:?}"
                );
                if during_wait {
                    std::thread::sleep(Duration::from_secs(2));
                } else {
                    std::thread::sleep(Duration::from_millis(900));
                }
                let receipts_after = robot.receipt_count();
                let counter = counter.unwrap();
                let (frame_count, span, last_after_interrupt) =
                    if matches!(interrupt, Interrupt::CtrlCGroupDuringWait) {
                        let got = verify_zero_frames_with_sentinel(&topic, counter);
                        (got, 0, "none".to_string())
                    } else {
                        let frames = counter.finish();
                        let last = frames
                            .last()
                            .map(|l| {
                                if *l >= interrupted_at {
                                    format!("{}", l.duration_since(interrupted_at).as_millis())
                                } else {
                                    "before".to_string()
                                }
                            })
                            .unwrap_or_else(|| "none".to_string());
                        (frames.len(), span_ms(&frames), last)
                    };
                eprintln!(
                    "[bench] case={case} client={} run={run} frames={frame_count} span_ms={span} receipts_delta={} last_frame_after_interrupt_ms={last_after_interrupt} exit={:?} {child_note} stderr={:?}",
                    client.label(),
                    receipts_after.saturating_sub(receipts_before),
                    outcome.code,
                    short(&outcome.stderr),
                );
                let reached_robot = receipts_after > receipts_before;
                let ok = reached_robot
                    && match interrupt {
                        Interrupt::CtrlCGroupDuringWait => frame_count == 0,
                        Interrupt::CtrlCParentOnlyDuringWait => frame_count <= 6,
                        Interrupt::KillGroupMidPublish => span <= 650,
                        _ => frame_count <= 6,
                    };
                if !ok {
                    failures.push(format!(
                        "{case} {} run {run} (frames={frame_count}, receipts_delta={})",
                        client.label(),
                        receipts_after.saturating_sub(receipts_before)
                    ));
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
    let remoted_bin = Path::new(env!("CARGO_BIN_EXE_cerulion-remoted"));
    eprintln!("[bench] robot_binary {}", binary_identity(remoted_bin));
    eprintln!("[bench] new_cli {}", binary_identity(&bins.new_cli));
    eprintln!(
        "[bench] released_cli {}",
        binary_identity(&bins.released_cli)
    );
    for (label, path) in [
        ("new cerulion", &bins.new_cli),
        ("new cerulion-connectd", &bins.new_connectd),
        ("released 2.2.0 cerulion", &bins.released_cli),
        ("released 2.2.0 cerulion-connectd", &bins.released_connectd),
    ] {
        assert!(path.exists(), "{label} not found at {}", path.display());
    }
    verify_subscriber_control();
    let mut failures = Vec::new();
    healthy_and_over_limit(&bins, &mut failures);
    interrupts(&bins, &mut failures);
    eprintln!("[bench] process failures={failures:?}");
    assert!(failures.is_empty(), "failed cases: {failures:?}");
}

#[test]
#[serial]
fn children_named_finds_a_live_child_of_this_process() {
    let mut child = Command::new("sleep")
        .arg("30")
        .spawn()
        .expect("spawn sleep");
    let child_pid = child.id();
    let found = children_named(std::process::id(), "sleep");
    let child_alive = alive(child_pid);
    let _ = child.kill();
    let _ = child.wait();
    assert!(
        found.contains(&child_pid),
        "expected live child sleep pid {child_pid}, got {found:?}"
    );
    assert!(child_alive, "live child pid {child_pid} must read as alive");
    assert!(
        !alive(child_pid),
        "reaped child pid {child_pid} must not read as alive"
    );
}
