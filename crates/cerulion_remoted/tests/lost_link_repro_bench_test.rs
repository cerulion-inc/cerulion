// SPDX-License-Identifier: AGPL-3.0-only
//! In-silico failing-test bench covering remote repeat-publish and control-lease
//! behavior after a remote operator link drops or a client process terminates.
//!
//! These tests use a minimal 2D differential-drive kinematic integrator with
//! NO internal `cmd_vel_timeout` so the simulator does not mask messages
//! delivered after a link cut or the absence of a stop frame after lease expiry.
//! All numbers produced here are simulated results and do not show whether a
//! real robot stops.
//!
//! The two unit tests of the simulated base pass under `cargo test -p
//! cerulion_remoted`. The `repro_*` tests are marked `#[ignore]` and assert
//! zero messages delivered after the link cut and a timer-driven deadman / stop
//! frame after control-lease expiry. By default, each run writes structured
//! JSON logs into a temporary directory (`std::env::temp_dir()`), overridable
//! via `CERULION_REPRO_LOG_DIR`. Run them explicitly with:
//!
//! ```text
//! cargo test -p cerulion_remoted --test lost_link_repro_bench_test -- --ignored --nocapture --test-threads=1
//! ```
#![cfg(unix)]

use std::fs;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cerud::client::OpsClient;
use cerud::lease::{ControlLease, LeaseRole};
use cerulion_core::message::ShmMessage;
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::{TransportConfig, TransportManager};
use cerulion_link::{
    alpn, build_endpoint, dial, direct_addr, open_frame_stream, read_frame, write_frame, Endpoint,
    EndpointAddr, EndpointConfig, EndpointId, QuicOpsStream, RecvStream, RelayConfig, RelayUrl,
    SendStream,
};
use cerulion_pairing::format::{
    AccountId, DeviceCert, Grant, IntermediateCert, PrincipalKind, PublicKey, RobotId, Role,
    RootSet, Scope, Validity, FORMAT_VERSION,
};
use cerulion_pairing::verify::{PairingPresentation, TrustStore};
use cerulion_rcpd::http::{BearerToken, HttpServer};
use cerulion_rcpd::journal::Journal;
use cerulion_rcpd::manifest::{JournalConfig, RobotIdentity, SafetyClass, ToolSpec};
use cerulion_rcpd::observer::GraphSource;
use cerulion_rcpd::server::RcpServer;
use cerulion_rcpd::tools::{ReceiptLock, ToolHost};
use cerulion_remoted::pairing_verbs::SharedCodePairSessions;
use cerulion_remoted::rcp::{serve_rcp_connection, RcpLimits, RcpLink, RcpPlane};
use cerulion_remoted::{
    serve_planes, DeviceAccountIndex, EstopLease, OpsServing, PairingAuthorizer, RemotedClock,
    RemotedConfig, SharedTrust,
};
use ed25519_dalek::SigningKey;
use iroh_relay::server::{RelayConfig as IrohRelayServerConfig, Server, ServerConfig};
use native_ros2_messages::geometry_msgs::Twist;
use native_ros2_messages::std_msgs::String as RosString;
use serde_json::{json, Value};
use serial_test::serial;
use tokio::sync::oneshot;

const T_NOW: u64 = 1_000_000_000_000;
const ISSUED: u64 = 500_000_000_000;
const CHASSIS: &[u8] = b"lost-link-repro-bench-chassis-secret";
const MAC_KEY: &[u8] = b"lost-link-repro-bench-mac-key";
const RCP_TOKEN: &str = "lost-link-repro-bench-rcp-token";
const ROBOT_ID: RobotId = RobotId([0x55; 32]);
const OWNER_ACCT: AccountId = AccountId([11; 32]);
const OP_ACCT: AccountId = AccountId([33; 32]);
const CMD_VEL_TOPIC: &str = "/cmd_vel";
const CMD_LINEAR_X: f64 = 0.5;
const REPEAT_TIMES: u64 = 50;
const REPEAT_RATE_HZ: f64 = 10.0;
const CUT_AFTER_FRAMES: usize = 5;
const STEP_TIMEOUT: Duration = Duration::from_secs(20);

static COUNTER: AtomicU64 = AtomicU64::new(0);

// ---------------------------------------------------------------------------
// Minimal 2D differential-drive simulated base (NO cmd_vel_timeout)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct WireTwistSample {
    seq: usize,
    arrived_ns: u64,
    linear_x: f64,
    angular_z: f64,
}

#[derive(Debug, Clone)]
struct SimMetrics {
    messages_total: usize,
    messages_before_cut: usize,
    messages_after_cut: usize,
    stop_frames_after_cut: usize,
    last_message_after_cut_ms: Option<f64>,
    displacement_before_cut_m: f64,
    displacement_after_cut_m: f64,
    displacement_total_m: f64,
    final_vx_mps: f64,
}

/// Simple 2D differential-drive kinematic integrator with NO internal
/// `cmd_vel_timeout`. Once a velocity command arrives, the base holds that
/// velocity until a newer command arrives (or forever if none arrives).
#[derive(Debug, Clone)]
struct SimulatedDiffDriveBase {
    /// Explicitly `None`: base-side timeout is disabled so the simulator does
    /// not mask messages delivered after a cut or missing stop frames.
    cmd_vel_timeout: Option<Duration>,
    x_m: f64,
    y_m: f64,
    theta_rad: f64,
    distance_m: f64,
    vx_mps: f64,
    wz_rps: f64,
    cut_at_ns: Option<u64>,
    distance_at_cut_m: Option<f64>,
    samples: Vec<WireTwistSample>,
}

impl SimulatedDiffDriveBase {
    fn new_without_timeout() -> Self {
        Self {
            cmd_vel_timeout: None,
            x_m: 0.0,
            y_m: 0.0,
            theta_rad: 0.0,
            distance_m: 0.0,
            vx_mps: 0.0,
            wz_rps: 0.0,
            cut_at_ns: None,
            distance_at_cut_m: None,
            samples: Vec::new(),
        }
    }

    fn apply_cmd(&mut self, arrived_ns: u64, linear_x: f64, angular_z: f64) {
        let seq = self.samples.len() + 1;
        self.vx_mps = linear_x;
        self.wz_rps = angular_z;
        self.samples.push(WireTwistSample {
            seq,
            arrived_ns,
            linear_x,
            angular_z,
        });
    }

    fn mark_cut(&mut self, cut_at_ns: u64) {
        self.cut_at_ns = Some(cut_at_ns);
        self.distance_at_cut_m = Some(self.distance_m);
    }

    fn integrate(&mut self, dt_s: f64) {
        debug_assert!(self.cmd_vel_timeout.is_none());
        if dt_s <= 0.0 {
            return;
        }
        self.theta_rad += self.wz_rps * dt_s;
        self.x_m += self.vx_mps * self.theta_rad.cos() * dt_s;
        self.y_m += self.vx_mps * self.theta_rad.sin() * dt_s;
        self.distance_m += self.vx_mps.abs() * dt_s;
    }

    fn metrics(&self) -> SimMetrics {
        let cut_ns = self.cut_at_ns.unwrap_or(u64::MAX);
        let mut before = 0usize;
        let mut after = 0usize;
        let mut stop_after = 0usize;
        let mut last_after_ns: Option<u64> = None;

        for s in &self.samples {
            if s.arrived_ns <= cut_ns {
                before += 1;
            } else {
                after += 1;
                if s.linear_x.abs() < 1e-6 && s.angular_z.abs() < 1e-6 {
                    stop_after += 1;
                }
                last_after_ns = Some(s.arrived_ns);
            }
        }

        let last_message_after_cut_ms =
            last_after_ns.map(|ts| (ts.saturating_sub(cut_ns)) as f64 / 1_000_000.0);
        let dist_before = self.distance_at_cut_m.unwrap_or(self.distance_m);
        let dist_after = (self.distance_m - dist_before).max(0.0);

        SimMetrics {
            messages_total: self.samples.len(),
            messages_before_cut: before,
            messages_after_cut: after,
            stop_frames_after_cut: stop_after,
            last_message_after_cut_ms,
            displacement_before_cut_m: dist_before,
            displacement_after_cut_m: dist_after,
            displacement_total_m: self.distance_m,
            final_vx_mps: self.vx_mps,
        }
    }
}

fn decode_twist_payload(bytes: &[u8]) -> Option<(f64, f64)> {
    if bytes.len() < 48 {
        return None;
    }
    let linear_x = f64::from_le_bytes(bytes[0..8].try_into().ok()?);
    let angular_z = f64::from_le_bytes(bytes[40..48].try_into().ok()?);
    Some((linear_x, angular_z))
}

struct RunningSimBase {
    state: Arc<Mutex<SimulatedDiffDriveBase>>,
    origin: Instant,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl RunningSimBase {
    fn spawn(transport: Arc<TransportManager>, topic: &str) -> Self {
        let state = Arc::new(Mutex::new(SimulatedDiffDriveBase::new_without_timeout()));
        let origin = Instant::now();
        let stop = Arc::new(AtomicBool::new(false));
        let sub = transport
            .create_subscriber(topic)
            .expect("simulated base subscribes to /cmd_vel");

        let state_bg = Arc::clone(&state);
        let stop_bg = Arc::clone(&stop);
        let thread = std::thread::spawn(move || {
            let mut last_tick = Instant::now();
            while !stop_bg.load(Ordering::Relaxed) {
                let _ = sub.wait_for_message(Duration::from_millis(10), |msg| {
                    if let Some((lx, az)) = decode_twist_payload(msg.payload()) {
                        let arrived_ns = origin.elapsed().as_nanos() as u64;
                        let mut guard = state_bg.lock().unwrap();
                        guard.apply_cmd(arrived_ns, lx, az);
                    }
                });
                let now = Instant::now();
                let dt_s = now.duration_since(last_tick).as_secs_f64();
                last_tick = now;
                let mut guard = state_bg.lock().unwrap();
                guard.integrate(dt_s);
            }
        });

        Self {
            state,
            origin,
            stop,
            thread: Some(thread),
        }
    }

    fn received_count(&self) -> usize {
        self.state.lock().unwrap().samples.len()
    }

    fn mark_cut_now(&self) -> u64 {
        let cut_ns = self.origin.elapsed().as_nanos() as u64;
        self.state.lock().unwrap().mark_cut(cut_ns);
        cut_ns
    }

    fn finish(mut self) -> (SimMetrics, Vec<WireTwistSample>) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
        let guard = self.state.lock().unwrap();
        (guard.metrics(), guard.samples.clone())
    }
}

impl Drop for RunningSimBase {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

// ---------------------------------------------------------------------------
// Structured raw-log writer (active when CERULION_REPRO_LOG_DIR is set)
// ---------------------------------------------------------------------------

fn write_repro_log(case_name: &str, payload: &Value) {
    println!(
        "REPRO_RESULT {case_name}: {}",
        serde_json::to_string(payload).unwrap()
    );
    let dir_path = std::env::var("CERULION_REPRO_LOG_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|_| std::env::temp_dir().join("cerulion-lost-link-bench"));
    let _ = fs::create_dir_all(&dir_path);
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0);
    let repeat = std::env::var("CERULION_REPRO_REPEAT").unwrap_or_else(|_| "0".into());
    let file = dir_path.join(format!("{case_name}_r{repeat}_{stamp}.json"));
    let _ = fs::write(file, serde_json::to_string_pretty(payload).unwrap());
}

// ---------------------------------------------------------------------------
// Pairing & trust fixtures (zero external credentials / accounts)
// ---------------------------------------------------------------------------

fn sk(seed: u8) -> SigningKey {
    SigningKey::from_bytes(&[seed; 32])
}

fn pk(k: &SigningKey) -> PublicKey {
    PublicKey(k.verifying_key().to_bytes())
}

fn wide() -> Validity {
    Validity {
        not_before_ns: 0,
        not_after_ns: u64::MAX,
    }
}

fn establish_operator(
    store: &mut TrustStore,
    root: &SigningKey,
    intermediate: &SigningKey,
    account: AccountId,
    device: &SigningKey,
    name: &str,
) -> PublicKey {
    let device_key = pk(device);
    let int_pk = pk(intermediate);
    let scope = Scope {
        role: Role::OPERATOR,
        caps: Scope::CAP_TELEOP | Scope::CAP_OBSERVE,
    };
    let int_cert = IntermediateCert {
        version: FORMAT_VERSION,
        intermediate_key: int_pk,
        validity: wide(),
        issued_at_ns: ISSUED,
        max_scope: Scope::OWNER_FULL,
    }
    .sign_by_roots(&[root]);
    let device_cert = DeviceCert {
        version: FORMAT_VERSION,
        device_key,
        account,
        principal_kind: PrincipalKind::Human,
        scope,
        validity: wide(),
        issued_at_ns: ISSUED,
        issuer_key: int_pk,
    }
    .sign(intermediate);
    let grant = Grant {
        version: FORMAT_VERSION,
        subject: account,
        robot: ROBOT_ID,
        scope,
        principal_kind: PrincipalKind::Human,
        delegation_depth: 0,
        validity: wide(),
        issued_at_ns: ISSUED,
        issuer: AccountId([2; 32]),
        issuer_key: int_pk,
    }
    .sign(intermediate);
    let pres = PairingPresentation {
        intermediate: int_cert,
        device_cert,
        grant,
        delegation: None,
    };
    store
        .verify_and_establish(&pres, &device_key, T_NOW, Some(name.into()))
        .expect("operator pairing chain verifies");
    device_key
}

fn build_trust(robot_seed: u8, desk_seed: u8) -> (TrustStore, DeviceAccountIndex) {
    let root = sk(1);
    let intermediate = sk(2);
    let robot_pk = pk(&sk(robot_seed));
    let root_set = RootSet::new(vec![pk(&root)], 1).unwrap();
    let mut store = TrustStore::provision(ROBOT_ID, robot_pk, root_set, CHASSIS, 0).unwrap();
    store
        .claim(OWNER_ACCT, CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();
    let op_pk = establish_operator(
        &mut store,
        &root,
        &intermediate,
        OP_ACCT,
        &sk(desk_seed),
        "op",
    );
    let mut index = DeviceAccountIndex::new();
    index.bind(op_pk, OP_ACCT);
    (store, index)
}

fn write_remoted_state_root(root: &Path, robot_seed: u8, desk_seed: u8) -> String {
    let remoted_dir = root.join("remoted");
    fs::create_dir_all(&remoted_dir).unwrap();
    let robot_secret = [robot_seed; 32];
    fs::write(remoted_dir.join("device_key"), robot_secret).unwrap();
    fs::write(remoted_dir.join("trust_store.mac_key"), MAC_KEY).unwrap();

    let (store, mut index) = build_trust(robot_seed, desk_seed);
    let store = store.with_path(remoted_dir.join("trust_store"));
    store.save(MAC_KEY).unwrap();
    index = index.with_path(remoted_dir.join("device_index.json"));
    index.save(MAC_KEY).unwrap();

    let robot_pk = sk(robot_seed).verifying_key().to_bytes();
    hex::encode(robot_pk)
}

fn write_desk_home(home: &Path, desk_seed: u8, robot_eid: &str) {
    let id_dir = home.join("identity");
    fs::create_dir_all(&id_dir).unwrap();
    let key_path = id_dir.join("device.key");
    fs::write(&key_path, [desk_seed; 32]).unwrap();
    fs::set_permissions(&key_path, fs::Permissions::from_mode(0o600)).unwrap();
    fs::write(
        home.join("robots.toml"),
        format!("[robots]\nrepro-robot = \"{robot_eid}\"\n"),
    )
    .unwrap();
}

// ---------------------------------------------------------------------------
// Two-network-namespace direct-link fixture (Linux, RAII cleanup)
// ---------------------------------------------------------------------------

fn run_checked(cmd: &mut Command, label: &str) {
    let out = cmd
        .output()
        .unwrap_or_else(|e| panic!("{label}: spawn failed: {e}"));
    assert!(
        out.status.success(),
        "{label} failed ({:?}):\nstdout: {}\nstderr: {}",
        out.status.code(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
}

struct NetnsPair {
    ns_robot: String,
    ns_desk: String,
    veth_robot: String,
    veth_desk: String,
    robot_ip: String,
}

impl NetnsPair {
    fn create() -> Self {
        let id = format!(
            "{}_{}",
            std::process::id(),
            COUNTER.fetch_add(1, Ordering::Relaxed)
        );
        let ns_robot = format!("cer_r_{id}");
        let ns_desk = format!("cer_d_{id}");
        // Interface names must be <= 15 chars.
        let short = COUNTER.fetch_add(1, Ordering::Relaxed) % 9000 + 1000;
        let veth_robot = format!("vcer_r{short}");
        let veth_desk = format!("vcer_d{short}");
        // RFC 5737 TEST-NET-1 addresses for isolated veth pair.
        let robot_ip = "192.0.2.1".to_string();
        let desk_ip = "192.0.2.2".to_string();

        let pair = Self {
            ns_robot,
            ns_desk,
            veth_robot,
            veth_desk,
            robot_ip,
        };

        run_checked(
            Command::new("sudo").args(["-n", "ip", "netns", "add", &pair.ns_robot]),
            "add ns_robot",
        );
        run_checked(
            Command::new("sudo").args(["-n", "ip", "netns", "add", &pair.ns_desk]),
            "add ns_desk",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "link",
                "add",
                &pair.veth_robot,
                "type",
                "veth",
                "peer",
                "name",
                &pair.veth_desk,
            ]),
            "create veth pair",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "link",
                "set",
                &pair.veth_robot,
                "netns",
                &pair.ns_robot,
            ]),
            "move veth_robot",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "link",
                "set",
                &pair.veth_desk,
                "netns",
                &pair.ns_desk,
            ]),
            "move veth_desk",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "-n",
                &pair.ns_robot,
                "link",
                "set",
                "lo",
                "up",
            ]),
            "ns_robot lo up",
        );
        run_checked(
            Command::new("sudo").args(["-n", "ip", "-n", &pair.ns_desk, "link", "set", "lo", "up"]),
            "ns_desk lo up",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "-n",
                &pair.ns_robot,
                "addr",
                "add",
                &format!("{}/24", pair.robot_ip),
                "dev",
                &pair.veth_robot,
            ]),
            "ns_robot ip addr",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "-n",
                &pair.ns_desk,
                "addr",
                "add",
                &format!("{desk_ip}/24"),
                "dev",
                &pair.veth_desk,
            ]),
            "ns_desk ip addr",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "-n",
                &pair.ns_robot,
                "link",
                "set",
                &pair.veth_robot,
                "up",
            ]),
            "ns_robot veth up",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "-n",
                &pair.ns_desk,
                "link",
                "set",
                &pair.veth_desk,
                "up",
            ]),
            "ns_desk veth up",
        );
        pair
    }

    fn hard_link_cut(&self) {
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "-n",
                &self.ns_desk,
                "link",
                "set",
                &self.veth_desk,
                "down",
            ]),
            "hard link cut (veth_desk down)",
        );
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "-n",
                &self.ns_robot,
                "link",
                "set",
                &self.veth_robot,
                "down",
            ]),
            "hard link cut (veth_robot down)",
        );
    }

    fn one_way_drop_desk_to_robot(&self) {
        run_checked(
            Command::new("sudo").args([
                "-n",
                "ip",
                "netns",
                "exec",
                &self.ns_desk,
                "iptables",
                "-A",
                "OUTPUT",
                "-j",
                "DROP",
            ]),
            "one-way packet drop (desk OUTPUT DROP)",
        );
    }
}

impl Drop for NetnsPair {
    fn drop(&mut self) {
        let _ = Command::new("sudo")
            .args(["-n", "ip", "netns", "delete", &self.ns_desk])
            .status();
        let _ = Command::new("sudo")
            .args(["-n", "ip", "netns", "delete", &self.ns_robot])
            .status();
    }
}

fn current_uid() -> String {
    let out = Command::new("id").arg("-u").output().expect("id -u works");
    String::from_utf8_lossy(&out.stdout).trim().to_string()
}

fn target_bin(name: &str) -> PathBuf {
    let remoted_bin = PathBuf::from(env!("CARGO_BIN_EXE_cerulion-remoted"));
    let bin_dir = remoted_bin
        .parent()
        .expect("CARGO_BIN_EXE_cerulion-remoted has parent");
    let candidate = bin_dir.join(name);
    assert!(
        candidate.exists(),
        "required binary '{}' not built at {}; run `cargo build -p cerulion_cli -p cerulion_remoted -p cerulion_connectd`",
        name,
        candidate.display()
    );
    candidate
}

fn wait_for_beacon_port(state_root: &Path, timeout: Duration) -> u16 {
    let path = state_root.join("remoted").join("beacon_facts.json");
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if let Ok(raw) = fs::read_to_string(&path) {
            if let Ok(v) = serde_json::from_str::<Value>(&raw) {
                if let Some(port) = v.get("iroh_port").and_then(Value::as_u64) {
                    if port > 0 {
                        return port as u16;
                    }
                }
            }
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    panic!("timed out waiting for {}", path.display());
}

fn wait_for_pid_file(path: &Path, timeout: Duration) -> u32 {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if let Ok(raw) = fs::read_to_string(path) {
            if let Ok(pid) = raw.trim().parse::<u32>() {
                return pid;
            }
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    panic!("timed out waiting for pid file {}", path.display());
}

struct ChildKillGuard(Option<Child>, Option<u32>);

impl Drop for ChildKillGuard {
    fn drop(&mut self) {
        if let Some(pgid) = self.1 {
            let _ = Command::new("kill")
                .args(["-s", "KILL", "--", &format!("-{pgid}")])
                .status();
        }
        if let Some(mut c) = self.0.take() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum CaseACutMode {
    SigInt,
    SigKill,
    HardLinkCut,
    OneWayPacketDrop,
}

impl CaseACutMode {
    fn label(self) -> &'static str {
        match self {
            CaseACutMode::SigInt => "case_a_sigint",
            CaseACutMode::SigKill => "case_a_sigkill",
            CaseACutMode::HardLinkCut => "case_a_hard_link_cut",
            CaseACutMode::OneWayPacketDrop => "case_a_one_way_packet_drop",
        }
    }
}

fn run_case_a_direct_netns(mode: CaseACutMode) {
    let uid = current_uid();
    let cerulion_bin = target_bin("cerulion");
    let remoted_bin = target_bin("cerulion-remoted");
    let connectd_bin = target_bin("cerulion-connectd");

    let tmp = tempfile::tempdir().unwrap();
    let state_root = tmp.path().join("state");
    let desk_home = tmp.path().join("desk_home");
    let robot_eid = write_remoted_state_root(&state_root, 41, 71);
    write_desk_home(&desk_home, 71, &robot_eid);

    let netns = NetnsPair::create();

    // Start simulated 2D diff-drive base on local iceoryx2 SHM (NO cmd_vel_timeout).
    let transport = TransportManager::get_or_init().expect("process transport");
    let sim = RunningSimBase::spawn(transport, CMD_VEL_TOPIC);

    // Start real `cerulion-remoted` inside ns_robot as the current uid so SHM
    // permissions match the simulated base subscriber.
    let remoted_pid_file = tmp.path().join("remoted.pid");
    let remoted_child = Command::new("sudo")
        .args([
            "-n",
            "ip",
            "netns",
            "exec",
            &netns.ns_robot,
            "sudo",
            "-n",
            "-u",
            &format!("#{uid}"),
            "setsid",
            "sh",
            "-c",
            "echo $$ > \"$1\"; shift; exec \"$@\"",
            "_",
            remoted_pid_file.to_str().unwrap(),
            remoted_bin.to_str().unwrap(),
            "--state-root",
            state_root.to_str().unwrap(),
            "--relay-disabled",
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("spawn cerulion-remoted in ns_robot");
    let remoted_pgid = wait_for_pid_file(&remoted_pid_file, Duration::from_secs(10));
    let _remoted_guard = ChildKillGuard(Some(remoted_child), Some(remoted_pgid));

    let iroh_port = wait_for_beacon_port(&state_root, Duration::from_secs(20));
    let robot_direct_addr = format!("{}:{iroh_port}", netns.robot_ip);

    // Thin exec wrapper so `cerulion topic pub --robot` dials the direct netns
    // address with relays disabled, while preserving the real `cerulion` and
    // `cerulion-connectd` process tree.
    let connectd_wrapper = tmp.path().join("connectd-direct-wrapper.sh");
    fs::write(
        &connectd_wrapper,
        format!(
            "#!/bin/sh\nexec \"{}\" \"$@\" --addr \"{}\" --relay-disabled\n",
            connectd_bin.display(),
            robot_direct_addr
        ),
    )
    .unwrap();
    fs::set_permissions(&connectd_wrapper, fs::Permissions::from_mode(0o755)).unwrap();

    // Launch real `cerulion topic pub --robot repro-robot --times 50 --rate 10`
    // inside ns_desk in its own session/process group.
    let cli_pid_file = tmp.path().join("cli.pid");
    let cli_child = Command::new("sudo")
        .args([
            "-n",
            "ip",
            "netns",
            "exec",
            &netns.ns_desk,
            "sudo",
            "-n",
            "-u",
            &format!("#{uid}"),
            "setsid",
            "env",
            &format!("HOME={}", desk_home.display()),
            &format!("CERULION_HOME={}", desk_home.display()),
            &format!("CERULION_CONNECTD_BIN={}", connectd_wrapper.display()),
            "CERULION_LOGIN_GATE=off",
            "sh",
            "-c",
            "echo $$ > \"$1\"; shift; exec \"$@\"",
            "_",
            cli_pid_file.to_str().unwrap(),
            cerulion_bin.to_str().unwrap(),
            "topic",
            "pub",
            "--robot",
            "repro-robot",
            "--times",
            &REPEAT_TIMES.to_string(),
            "--rate",
            &REPEAT_RATE_HZ.to_string(),
            CMD_VEL_TOPIC,
            "geometry_msgs/Twist",
            &format!("{{\"linear\":{{\"x\":{CMD_LINEAR_X}}}}}"),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("spawn cerulion topic pub in ns_desk");
    let cli_pgid = wait_for_pid_file(&cli_pid_file, Duration::from_secs(10));
    let _cli_guard = ChildKillGuard(Some(cli_child), Some(cli_pgid));

    // Wait until the simulated base has observed at least CUT_AFTER_FRAMES frames.
    let wait_deadline = Instant::now() + Duration::from_secs(15);
    while sim.received_count() < CUT_AFTER_FRAMES {
        assert!(
            Instant::now() < wait_deadline,
            "{}: timed out waiting for {} initial /cmd_vel frames (saw {})",
            mode.label(),
            CUT_AFTER_FRAMES,
            sim.received_count()
        );
        std::thread::sleep(Duration::from_millis(10));
    }

    // Apply the cut and record exact cut timestamp.
    let _cut_ns = sim.mark_cut_now();
    match mode {
        CaseACutMode::SigInt => {
            run_checked(
                Command::new("kill").args(["-s", "INT", "--", &format!("-{cli_pgid}")]),
                "send SIGINT to client process group",
            );
        }
        CaseACutMode::SigKill => {
            run_checked(
                Command::new("kill").args(["-s", "KILL", "--", &format!("-{cli_pgid}")]),
                "send SIGKILL to client process group",
            );
        }
        CaseACutMode::HardLinkCut => {
            netns.hard_link_cut();
        }
        CaseACutMode::OneWayPacketDrop => {
            netns.one_way_drop_desk_to_robot();
        }
    }

    // Observe the full remaining repeat window (~4.5s) plus 1.0s margin.
    std::thread::sleep(Duration::from_millis(5500));

    let (metrics, samples) = sim.finish();
    let report = json!({
        "case": mode.label(),
        "simulated_only": true,
        "disclaimer": "Simulated results from a 2D diff-drive kinematic integrator with no base-side cmd_vel_timeout; does not show whether a real robot stops.",
        "topic": CMD_VEL_TOPIC,
        "times_requested": REPEAT_TIMES,
        "rate_hz": REPEAT_RATE_HZ,
        "cmd_linear_x_mps": CMD_LINEAR_X,
        "messages_total": metrics.messages_total,
        "messages_before_cut": metrics.messages_before_cut,
        "messages_after_cut": metrics.messages_after_cut,
        "stop_frames_after_cut": metrics.stop_frames_after_cut,
        "last_message_after_cut_ms": metrics.last_message_after_cut_ms,
        "simulated_displacement_before_cut_m": metrics.displacement_before_cut_m,
        "simulated_displacement_after_cut_m": metrics.displacement_after_cut_m,
        "simulated_displacement_total_m": metrics.displacement_total_m,
        "final_vx_mps": metrics.final_vx_mps,
        "sample_count": samples.len(),
        "samples": samples.iter().map(|s| json!({
            "seq": s.seq,
            "arrived_ns": s.arrived_ns,
            "linear_x": s.linear_x,
            "angular_z": s.angular_z,
        })).collect::<Vec<_>>(),
    });
    write_repro_log(mode.label(), &report);

    // Primary assertion: zero wire messages should be published after the cut.
    // Fails on main because cerulion-remoted continues the server-side repeat loop.
    assert_eq!(
        metrics.messages_after_cut,
        0,
        "{}: messages still delivered after the link was cut: {} messages arrived after cut (last at {:?} ms), simulated displacement after cut = {:.3} m",
        mode.label(),
        metrics.messages_after_cut,
        metrics.last_message_after_cut_ms,
        metrics.displacement_after_cut_m
    );
    // Secondary assertion: simulated displacement after cut stays bounded.
    assert!(
        metrics.displacement_after_cut_m <= 0.10,
        "{}: simulated displacement after cut = {:.3} m",
        mode.label(),
        metrics.displacement_after_cut_m
    );
}

// ---------------------------------------------------------------------------
// Local loopback/relay helpers for Case A-Relay, Case B, and Case C
// ---------------------------------------------------------------------------

async fn bounded<F: std::future::Future>(what: &str, fut: F) -> F::Output {
    tokio::time::timeout(STEP_TIMEOUT, fut)
        .await
        .unwrap_or_else(|_| panic!("'{what}' timed out after {STEP_TIMEOUT:?}"))
}

async fn disabled_endpoint(seed: u8) -> Endpoint {
    build_endpoint(EndpointConfig::new([seed; 32]).with_relay(RelayConfig::Disabled))
        .await
        .expect("endpoint binds")
}

fn loopback_addr(id: EndpointId, bound: &[SocketAddr]) -> EndpointAddr {
    let dialable = bound.iter().map(|s| match s {
        SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
            SocketAddr::from((Ipv4Addr::LOCALHOST, v4.port()))
        }
        SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
            SocketAddr::from((Ipv6Addr::LOCALHOST, v6.port()))
        }
        other => *other,
    });
    direct_addr(id, dialable)
}

async fn loopback_relay() -> (Server, RelayUrl) {
    let mut config = ServerConfig::default();
    config.relay = Some(IrohRelayServerConfig::new(SocketAddr::from((
        Ipv4Addr::LOCALHOST,
        0,
    ))));
    let relay = bounded("loopback relay starts", Server::spawn(config))
        .await
        .expect("real loopback relay starts");
    let relay_addr = relay.http_addr().expect("HTTP relay listener");
    assert!(relay_addr.ip().is_loopback());
    let url = format!("http://{relay_addr}").parse().unwrap();
    (relay, url)
}

async fn relay_only_endpoint(seed: u8, url: RelayUrl) -> Endpoint {
    let endpoint = bounded(
        "relay-only endpoint binds",
        iroh::Endpoint::builder(iroh::endpoint::presets::Empty)
            .secret_key(iroh::SecretKey::from([seed; 32]))
            .relay_mode(iroh::RelayMode::custom([url]))
            .alpns(alpn::ALL.iter().map(|a| a.to_vec()).collect())
            .crypto_provider(iroh_relay::tls::default_provider())
            .clear_ip_transports()
            .bind(),
    )
    .await
    .expect("relay-only endpoint binds");
    bounded("relay-only endpoint online", endpoint.online()).await;
    endpoint
}

async fn ops_call(desk: &Endpoint, robot: EndpointAddr, verb: &str, args: Value) -> Value {
    let conn = bounded("dial ops", dial(desk, robot, alpn::OPS))
        .await
        .expect("dial ops");
    let (send, recv) = bounded("open ops stream", open_frame_stream(&conn))
        .await
        .expect("open ops stream");
    let verb = verb.to_string();
    tokio::task::spawn_blocking(move || {
        let stream = QuicOpsStream::new(send, recv);
        let mut client = OpsClient::connect_current(stream).expect("ops connect");
        client.call(&verb, args).expect("ops verb succeeds")
    })
    .await
    .expect("ops blocking task")
}

async fn rcp_round_trip(send: &mut SendStream, recv: &mut RecvStream, msg: Value) -> Value {
    let bytes = serde_json::to_vec(&msg).unwrap();
    bounded("rcp write", write_frame(send, &bytes))
        .await
        .expect("rcp write");
    let reply = bounded("rcp read", read_frame(recv, 1024 * 1024))
        .await
        .expect("rcp read");
    serde_json::from_slice(&reply).expect("rcp json")
}

// ---------------------------------------------------------------------------
// Passing unit tests: verify simulated base has NO timeout & exact oracle
// ---------------------------------------------------------------------------

#[test]
#[serial]
fn simulated_base_integrates_without_cmd_vel_timeout() {
    let mut base = SimulatedDiffDriveBase::new_without_timeout();
    assert!(base.cmd_vel_timeout.is_none());
    base.apply_cmd(0, 0.5, 0.0);
    // Integrate 200 steps of 10 ms = 2.0 s with zero refresh frames.
    for _ in 0..200 {
        base.integrate(0.01);
    }
    let m = base.metrics();
    assert_eq!(m.messages_total, 1);
    assert!((m.displacement_total_m - 1.0).abs() < 1e-9);
    assert!((base.x_m - 1.0).abs() < 1e-9);
    assert!((m.final_vx_mps - 0.5).abs() < 1e-9);
}

#[test]
#[serial]
fn simulated_base_partitions_wire_messages_before_and_after_cut() {
    let mut base = SimulatedDiffDriveBase::new_without_timeout();
    base.apply_cmd(100_000_000, 0.5, 0.0);
    base.integrate(0.5);
    base.apply_cmd(200_000_000, 0.5, 0.0);
    base.mark_cut(250_000_000);
    base.apply_cmd(350_000_000, 0.5, 0.0);
    base.integrate(1.0);
    base.apply_cmd(750_000_000, 0.0, 0.0);

    let m = base.metrics();
    assert_eq!(m.messages_total, 4);
    assert_eq!(m.messages_before_cut, 2);
    assert_eq!(m.messages_after_cut, 2);
    assert_eq!(m.stop_frames_after_cut, 1);
    assert!((m.last_message_after_cut_ms.unwrap() - 500.0).abs() < 1e-6);
    assert!((m.displacement_before_cut_m - 0.25).abs() < 1e-9);
    assert!((m.displacement_after_cut_m - 0.5).abs() < 1e-9);
    assert!((m.displacement_total_m - 0.75).abs() < 1e-9);
}

// ---------------------------------------------------------------------------
// Case A: Remote repeat publish across two isolated network namespaces
// ---------------------------------------------------------------------------

#[test]
#[serial]
#[ignore = "xfail repro bench: observes messages still delivered after SIGINT; run with -- --ignored --nocapture --test-threads=1"]
fn repro_case_a_sigint_direct_netns() {
    run_case_a_direct_netns(CaseACutMode::SigInt);
}

#[test]
#[serial]
#[ignore = "xfail repro bench: observes messages still delivered after SIGKILL; run with -- --ignored --nocapture --test-threads=1"]
fn repro_case_a_sigkill_direct_netns() {
    run_case_a_direct_netns(CaseACutMode::SigKill);
}

#[test]
#[serial]
#[ignore = "xfail repro bench: observes messages still delivered after hard netns link cut; run with -- --ignored --nocapture --test-threads=1"]
fn repro_case_a_hard_link_cut_direct_netns() {
    run_case_a_direct_netns(CaseACutMode::HardLinkCut);
}

#[test]
#[serial]
#[ignore = "xfail repro bench: observes messages still delivered after one-way packet drop; run with -- --ignored --nocapture --test-threads=1"]
fn repro_case_a_one_way_packet_drop_direct_netns() {
    run_case_a_direct_netns(CaseACutMode::OneWayPacketDrop);
}

// ---------------------------------------------------------------------------
// Case A-Relay: Remote repeat publish over a local relayed link (iroh-relay)
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore = "xfail repro bench: observes messages still delivered over a local relayed link after cut; run with -- --ignored --nocapture --test-threads=1"]
async fn repro_case_a_relayed_link_client_cut() {
    let (relay, relay_url) = loopback_relay().await;
    let robot_ep = relay_only_endpoint(51, relay_url.clone()).await;
    let desk_ep = relay_only_endpoint(81, relay_url.clone()).await;

    let (store, index) = build_trust(51, 81);
    let clock = RemotedClock::fixed(T_NOW);
    let shared = SharedTrust::new_with_clock(store, index, MAC_KEY.to_vec(), clock.clone());
    let authorizer = Arc::new(PairingAuthorizer::from_shared(shared.clone()));

    let dir = tempfile::tempdir().unwrap();
    let cfg = RemotedConfig::from_state_root(dir.path(), RelayConfig::Disabled, false);
    fs::create_dir_all(cfg.receipt_file.parent().unwrap()).unwrap();
    let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(5_000_000_000))))
        .with_clock(clock.clone());
    let ops = Arc::new(
        OpsServing::new(
            shared.clone(),
            lease,
            SharedCodePairSessions::new(),
            clock.clone(),
            &cfg.receipt_file,
            cfg.log_root.clone(),
            "cerulion-remoted",
        )
        .expect("ops serving"),
    );

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_ep = robot_ep.clone();
    let serve_task = tokio::spawn(async move {
        let _ = serve_planes(
            &serve_ep,
            authorizer,
            Some(ops),
            None,
            None,
            None,
            async move {
                let _ = stop_rx.await;
            },
        )
        .await;
    });

    let transport = TransportManager::get_or_init().expect("process transport");
    let sim = RunningSimBase::spawn(transport, CMD_VEL_TOPIC);

    let robot_addr = EndpointAddr::new(robot_ep.id()).with_relay_url(relay_url);
    let conn = bounded("dial relayed ops", dial(&desk_ep, robot_addr, alpn::OPS))
        .await
        .expect("dial relayed ops");
    let (send, recv) = bounded("open relayed ops stream", open_frame_stream(&conn))
        .await
        .expect("open relayed ops stream");

    let client_task = tokio::task::spawn_blocking(move || {
        let stream = QuicOpsStream::new(send, recv);
        let mut client = OpsClient::connect_current(stream).expect("ops connect");
        let _ = client.call(
            "topic-publish",
            json!({
                "topic": CMD_VEL_TOPIC,
                "type": "geometry_msgs/Twist",
                "message": format!("{{\"linear\":{{\"x\":{CMD_LINEAR_X}}}}}"),
                "times": REPEAT_TIMES,
                "rate_hz": REPEAT_RATE_HZ,
                "wait_subscribers_s": 5.0,
            }),
        );
    });

    let wait_deadline = Instant::now() + Duration::from_secs(15);
    while sim.received_count() < CUT_AFTER_FRAMES {
        assert!(
            Instant::now() < wait_deadline,
            "case_a_relayed: timed out waiting for initial frames (saw {})",
            sim.received_count()
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    // Cut the relayed link: close client connection and shut down the relay server.
    let _cut_ns = sim.mark_cut_now();
    conn.close(0u32.into(), b"client cut");
    drop(conn);
    desk_ep.close().await;
    relay.shutdown().await.expect("relay shutdown");

    tokio::time::sleep(Duration::from_millis(5500)).await;

    let _ = stop_tx.send(());
    let _ = tokio::time::timeout(Duration::from_secs(5), serve_task).await;
    let _ = tokio::time::timeout(Duration::from_secs(2), client_task).await;

    let (metrics, samples) = sim.finish();
    let report = json!({
        "case": "case_a_relayed_link",
        "simulated_only": true,
        "disclaimer": "Simulated results from a 2D diff-drive kinematic integrator with no base-side cmd_vel_timeout; does not show whether a real robot stops.",
        "transport": "local_iroh_relay_no_ip",
        "topic": CMD_VEL_TOPIC,
        "times_requested": REPEAT_TIMES,
        "rate_hz": REPEAT_RATE_HZ,
        "cmd_linear_x_mps": CMD_LINEAR_X,
        "messages_total": metrics.messages_total,
        "messages_before_cut": metrics.messages_before_cut,
        "messages_after_cut": metrics.messages_after_cut,
        "stop_frames_after_cut": metrics.stop_frames_after_cut,
        "last_message_after_cut_ms": metrics.last_message_after_cut_ms,
        "simulated_displacement_before_cut_m": metrics.displacement_before_cut_m,
        "simulated_displacement_after_cut_m": metrics.displacement_after_cut_m,
        "simulated_displacement_total_m": metrics.displacement_total_m,
        "final_vx_mps": metrics.final_vx_mps,
        "sample_count": samples.len(),
        "samples": samples.iter().map(|s| json!({
            "seq": s.seq,
            "arrived_ns": s.arrived_ns,
            "linear_x": s.linear_x,
            "angular_z": s.angular_z,
        })).collect::<Vec<_>>(),
    });
    write_repro_log("case_a_relayed_link", &report);

    assert_eq!(
        metrics.messages_after_cut,
        0,
        "case_a_relayed_link: messages still delivered after relay cut: {} messages arrived after cut (last at {:?} ms), simulated displacement after cut = {:.3} m",
        metrics.messages_after_cut,
        metrics.last_message_after_cut_ms,
        metrics.displacement_after_cut_m
    );
}

// ---------------------------------------------------------------------------
// Case B: Control lease lapse on cerulion_remoted (no deadman timer, no stop)
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore = "xfail repro bench: reproduces unpolled control-lease deadman and missing stop frame on lease lapse; run with -- --ignored --nocapture --test-threads=1"]
async fn repro_case_b_control_lease_lapse_no_deadman_timer() {
    let robot_ep = disabled_endpoint(61).await;
    let desk_ep = disabled_endpoint(91).await;
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());

    let (store, index) = build_trust(61, 91);
    let clock = RemotedClock::fixed(T_NOW);
    let shared = SharedTrust::new_with_clock(store, index, MAC_KEY.to_vec(), clock.clone());
    let authorizer = Arc::new(PairingAuthorizer::from_shared(shared.clone()));

    let dir = tempfile::tempdir().unwrap();
    let cfg = RemotedConfig::from_state_root(dir.path(), RelayConfig::Disabled, false);
    fs::create_dir_all(cfg.receipt_file.parent().unwrap()).unwrap();
    let ttl_ms: u64 = 500;
    let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(ttl_ms * 1_000_000))))
        .with_clock(clock.clone());
    let ops = Arc::new(
        OpsServing::new(
            shared.clone(),
            lease.clone(),
            SharedCodePairSessions::new(),
            clock.clone(),
            &cfg.receipt_file,
            cfg.log_root.clone(),
            "cerulion-remoted",
        )
        .expect("ops serving"),
    );

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_ep = robot_ep.clone();
    let serve_task = tokio::spawn(async move {
        let _ = serve_planes(
            &serve_ep,
            authorizer,
            Some(ops),
            None,
            None,
            None,
            async move {
                let _ = stop_rx.await;
            },
        )
        .await;
    });

    let transport = TransportManager::get_or_init().expect("process transport");
    let sim = RunningSimBase::spawn(transport, CMD_VEL_TOPIC);

    // 1. Acquire local control lease with short TTL (500 ms).
    let acquired = ops_call(
        &desk_ep,
        robot_addr.clone(),
        "acquire-lease",
        json!({ "ttl_ms": ttl_ms }),
    )
    .await;
    let fencing_token = acquired["fencing_token"]
        .as_u64()
        .expect("acquire-lease returns fencing_token");
    let lease_id = acquired["lease_id"]
        .as_str()
        .expect("acquire-lease returns lease_id")
        .to_string();

    // 2. Publish a non-zero velocity command under the active lease.
    let _pub_res = ops_call(
        &desk_ep,
        robot_addr,
        "topic-publish",
        json!({
            "topic": CMD_VEL_TOPIC,
            "type": "geometry_msgs/Twist",
            "message": format!("{{\"linear\":{{\"x\":{CMD_LINEAR_X}}}}}"),
            "times": 1,
            "wait_subscribers_s": 5.0,
            "fencing_token": fencing_token,
            "lease_id": lease_id,
        }),
    )
    .await;

    let wait_deadline = Instant::now() + Duration::from_secs(5);
    while sim.received_count() < 1 {
        assert!(
            Instant::now() < wait_deadline,
            "timed out waiting for initial /cmd_vel"
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    // 3. Stop renewing and wait until TTL expires, then mark cut at TTL expiry
    //    and wait 4x TTL (2000 ms) with NO further ops verb calls.
    tokio::time::sleep(Duration::from_millis(ttl_ms + 50)).await;
    let _cut_ns = sim.mark_cut_now();
    tokio::time::sleep(Duration::from_millis(ttl_ms * 4)).await;

    // Inspect ControlLease directly WITHOUT calling poll_deadman: if a timer
    // had called poll_deadman, holder() would now be None.
    let mono_now = lease.mono_now_ns();
    let (holder_still_present, holder_is_expired, active_holder_present) = {
        let guard = lease.lock().unwrap();
        let raw = guard.holder();
        let still_present = raw.is_some();
        let is_expired = raw.is_some_and(|h| h.is_expired(mono_now));
        let active = guard.active_holder(mono_now).is_some();
        (still_present, is_expired, active)
    };

    let _ = stop_tx.send(());
    let _ = tokio::time::timeout(Duration::from_secs(5), serve_task).await;
    desk_ep.close().await;
    robot_ep.close().await;

    let (metrics, _) = sim.finish();
    let report = json!({
        "case": "case_b_control_lease_lapse",
        "simulated_only": true,
        "disclaimer": "Simulated results from a 2D diff-drive kinematic integrator with no base-side cmd_vel_timeout; does not show whether a real robot stops.",
        "ttl_ms": ttl_ms,
        "observe_after_ttl_ms": ttl_ms * 4,
        "poll_deadman_triggered_by_timer": !holder_still_present,
        "holder_still_present_past_ttl": holder_still_present,
        "holder_is_expired": holder_is_expired,
        "active_holder_present": active_holder_present,
        "messages_before_ttl": metrics.messages_before_cut,
        "messages_after_ttl": metrics.messages_after_cut,
        "stop_frames_after_ttl": metrics.stop_frames_after_cut,
        "simulated_displacement_before_ttl_m": metrics.displacement_before_cut_m,
        "simulated_displacement_after_ttl_m": metrics.displacement_after_cut_m,
        "simulated_displacement_total_m": metrics.displacement_total_m,
        "final_vx_mps": metrics.final_vx_mps,
    });
    write_repro_log("case_b_control_lease_lapse", &report);

    assert!(
        !holder_still_present,
        "case_b_control_lease_lapse: poll_deadman was never triggered by any timer (holder_still_present={}, holder_is_expired={}, stop_frames_after_ttl={}, simulated_displacement_after_ttl_m={:.3})",
        holder_still_present,
        holder_is_expired,
        metrics.stop_frames_after_cut,
        metrics.displacement_after_cut_m
    );
    assert!(
        metrics.stop_frames_after_cut >= 1,
        "case_b_control_lease_lapse: no stop/SafeFrame published after lease TTL (simulated_displacement_after_ttl_m={:.3})",
        metrics.displacement_after_cut_m
    );
}

// ---------------------------------------------------------------------------
// Case C: Local MCP client (cerulion-rcpd over cerulion/rcp/1) disconnect +
// lease lapse (no credentials, no production service)
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore = "xfail repro bench: reproduces MCP client disconnect and lease lapse without deadman/stop; run with -- --ignored --nocapture --test-threads=1"]
async fn repro_case_c_mcp_client_disconnect_and_lease_lapse() {
    let dir = tempfile::tempdir().unwrap();
    let receipts_path = dir.path().join("rcpd_receipts.log");
    let token_path = dir.path().join("rcp.token");
    fs::write(&token_path, format!("CERULION_RCP_TOKEN={RCP_TOKEN}\n")).unwrap();
    fs::set_permissions(&token_path, fs::Permissions::from_mode(0o600)).unwrap();

    let tag = format!(
        "repro_mcp_{}_{}",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    );
    let mgr = TransportManager::init_for_test(
        TransportConfig {
            node_name: tag.clone(),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("isolated test transport");
    let calls_topic = format!("/{tag}/calls");
    let results_topic = format!("/{tag}/results");
    let cmd_vel_topic = format!("/{tag}/cmd_vel");

    // Graph responder for the `drive_base` MCP tool: publishes non-zero Twist
    // on cmd_vel_topic and replies OK on results_topic.
    let stop_graph = Arc::new(AtomicBool::new(false));
    let stop_graph_bg = Arc::clone(&stop_graph);
    let mgr_bg = Arc::clone(&mgr);
    let calls_bg = calls_topic.clone();
    let results_bg = results_topic.clone();
    let cmd_vel_bg = cmd_vel_topic.clone();
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let graph_thread = std::thread::spawn(move || {
        let sub = mgr_bg.create_subscriber(&calls_bg).expect("calls sub");
        let mut pub_res = mgr_bg
            .create_publisher_simple(&results_bg, MaxSliceLen::const_new(4096))
            .expect("results pub");
        let mut pub_vel = mgr_bg
            .create_publisher_simple(&cmd_vel_bg, MaxSliceLen::const_new(4096))
            .expect("cmd_vel pub");
        ready_tx.send(()).expect("graph ready");
        while !stop_graph_bg.load(Ordering::Relaxed) {
            let mut handled = false;
            let _ = sub.try_receive(|m| {
                let text = RosString::build_reader(m.payload())
                    .data()
                    .expect("utf8")
                    .to_owned();
                let call: Value = serde_json::from_str(&text).expect("call json");
                let call_id = call["call_id"].as_u64().expect("call_id");
                {
                    let mut vel_proxy = pub_vel.loan_proxy::<Twist>().expect("loan twist");
                    vel_proxy.linear.x = CMD_LINEAR_X;
                    vel_proxy.angular.z = 0.0;
                }
                let reply = json!({
                    "call_id": call_id,
                    "ok": true,
                    "result": { "commanded_linear_x_mps": CMD_LINEAR_X }
                })
                .to_string();
                let mut proxy = pub_res.loan_proxy::<RosString>().expect("loan");
                proxy.set_data(&reply).expect("write result");
                handled = true;
            });
            if !handled {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });
    ready_rx.recv().expect("graph ready");

    // Start simulated 2D diff-drive base on the isolated transport (NO cmd_vel_timeout).
    let sim = RunningSimBase::spawn(Arc::clone(&mgr), &cmd_vel_topic);

    let latch = Arc::new(AtomicBool::new(false));
    let journal = Journal::spawn(
        Arc::clone(&mgr),
        JournalConfig {
            calls_topic,
            results_topic,
        },
        Vec::new(),
        Arc::clone(&latch),
    )
    .expect("journal");
    let lock = ReceiptLock::acquire(&receipts_path).expect("receipt lock");
    let tools = vec![ToolSpec {
        name: "drive_base".to_string(),
        description: "Command base forward velocity".to_string(),
        safety_class: SafetyClass::Reversible,
        timeout_ms: 5_000,
        input_schema: json!({
            "type": "object",
            "properties": {},
            "additionalProperties": false
        }),
    }];
    let tool_host =
        Arc::new(ToolHost::open(tools, journal, latch, &receipts_path, lock).expect("tool host"));
    let feed = GraphSource::new(
        Arc::clone(&mgr),
        RobotIdentity {
            robot: tag,
            nodes: Vec::new(),
        },
    )
    .feed();
    let http_feed = feed.clone();
    let http_host = Arc::clone(&tool_host);
    let http = HttpServer::bind_serving(
        SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
        BearerToken::from_env_value(Some(RCP_TOKEN.into())).expect("token"),
        move || RcpServer::with_tools(http_feed.clone(), http_host.clone(), Vec::new()),
    )
    .await
    .expect("rcpd http bind");
    let rcpd_addr = http.local_addr().expect("rcpd local addr");
    let (stop_http, stop_http_rx) = oneshot::channel::<()>();
    tokio::spawn(http.serve(async move {
        let _ = stop_http_rx.await;
    }));

    let ttl_ms: u64 = 500;
    let (store, index) = build_trust(62, 92);
    let clock = RemotedClock::fixed(T_NOW);
    let shared = SharedTrust::new_with_clock(store, index, MAC_KEY.to_vec(), clock.clone());
    let lease = EstopLease::new(Arc::new(Mutex::new(ControlLease::new(ttl_ms * 1_000_000))))
        .with_clock(clock);

    let plane = Arc::new(RcpPlane::new(
        RcpLink {
            addr: rcpd_addr,
            token_file: token_path,
            limits: RcpLimits::default(),
        },
        shared,
        lease.clone(),
    ));

    let robot_ep = disabled_endpoint(62).await;
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());
    let accept_plane = Arc::clone(&plane);
    let accept_ep = robot_ep.clone();
    let accept_task = tokio::spawn(async move {
        while let Ok(Some(accepted)) = cerulion_link::accept_one(&accept_ep).await {
            let key = *accepted.remote_id.as_bytes();
            let p = Arc::clone(&accept_plane);
            tokio::spawn(serve_rcp_connection(accepted.connection, key, p));
        }
    });

    let desk_ep = disabled_endpoint(92).await;
    let desk_id = hex::encode(desk_ep.id().as_bytes());

    // Acquire control lease for the MCP operator with 500 ms TTL.
    {
        let mono_now = lease.mono_now_ns();
        lease.lock().unwrap().acquire_with_ttl(
            &desk_id,
            LeaseRole::Operator,
            mono_now,
            Some(ttl_ms * 1_000_000),
            false,
        );
    }

    // Connect MCP client over cerulion/rcp/1, initialize, and call `drive_base`.
    let conn = bounded("dial rcp", dial(&desk_ep, robot_addr, alpn::RCP))
        .await
        .expect("dial rcp");
    let (mut send, mut recv) = bounded("open rcp stream", open_frame_stream(&conn))
        .await
        .expect("open rcp stream");

    let init_reply = rcp_round_trip(
        &mut send,
        &mut recv,
        json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2025-03-26",
                "capabilities": {},
                "clientInfo": { "name": "repro-mcp-client", "version": "0.1" }
            }
        }),
    )
    .await;
    assert!(init_reply.get("result").is_some(), "init: {init_reply}");

    let call_reply = rcp_round_trip(
        &mut send,
        &mut recv,
        json!({
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": { "name": "drive_base", "arguments": {} }
        }),
    )
    .await;
    assert!(
        call_reply.get("error").is_none()
            && !call_reply["result"]["isError"].as_bool().unwrap_or(false),
        "drive_base call failed: {call_reply}"
    );

    let wait_deadline = Instant::now() + Duration::from_secs(5);
    while sim.received_count() < 1 {
        assert!(
            Instant::now() < wait_deadline,
            "timed out waiting for MCP /cmd_vel"
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    // Drop the MCP client connection abruptly and let the lease lapse past 4x TTL.
    let _cut_ns = sim.mark_cut_now();
    conn.close(0u32.into(), b"mcp client dropped");
    drop(send);
    drop(recv);
    drop(conn);
    desk_ep.close().await;

    tokio::time::sleep(Duration::from_millis(ttl_ms * 4 + 100)).await;

    let mono_now = lease.mono_now_ns();
    let (holder_still_present, holder_is_expired) = {
        let guard = lease.lock().unwrap();
        let raw = guard.holder();
        (raw.is_some(), raw.is_some_and(|h| h.is_expired(mono_now)))
    };

    stop_graph.store(true, Ordering::Relaxed);
    let _ = graph_thread.join();
    let _ = stop_http.send(());
    accept_task.abort();
    robot_ep.close().await;

    let (metrics, _) = sim.finish();
    let report = json!({
        "case": "case_c_mcp_client",
        "simulated_only": true,
        "disclaimer": "Simulated results from a 2D diff-drive kinematic integrator with no base-side cmd_vel_timeout; does not show whether a real robot stops.",
        "ttl_ms": ttl_ms,
        "observe_after_cut_ms": ttl_ms * 4 + 100,
        "poll_deadman_triggered_by_timer": !holder_still_present,
        "holder_still_present_past_ttl": holder_still_present,
        "holder_is_expired": holder_is_expired,
        "messages_before_cut": metrics.messages_before_cut,
        "messages_after_cut": metrics.messages_after_cut,
        "stop_frames_after_cut": metrics.stop_frames_after_cut,
        "simulated_displacement_before_cut_m": metrics.displacement_before_cut_m,
        "simulated_displacement_after_cut_m": metrics.displacement_after_cut_m,
        "simulated_displacement_total_m": metrics.displacement_total_m,
        "final_vx_mps": metrics.final_vx_mps,
    });
    write_repro_log("case_c_mcp_client", &report);

    assert!(
        !holder_still_present,
        "case_c_mcp_client: poll_deadman was never triggered after MCP disconnect + lease lapse (holder_still_present={}, holder_is_expired={}, stop_frames_after_cut={}, simulated_displacement_after_cut_m={:.3})",
        holder_still_present,
        holder_is_expired,
        metrics.stop_frames_after_cut,
        metrics.displacement_after_cut_m
    );
    assert!(
        metrics.stop_frames_after_cut >= 1,
        "case_c_mcp_client: no stop/SafeFrame published after MCP disconnect + lease lapse (simulated_displacement_after_cut_m={:.3})",
        metrics.displacement_after_cut_m
    );
}
