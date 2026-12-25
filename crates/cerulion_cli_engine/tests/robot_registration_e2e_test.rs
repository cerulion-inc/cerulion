// SPDX-License-Identifier: AGPL-3.0-only
//! A2 — the CLI's install-time robot registration end-to-end against the
//! REAL `cerulion_accountd` router on an ephemeral port (Principle #13: no mock
//! service — the actual A2 `POST /v1/robots` issuer serves every request).
//!
//! Process-test prerequisites: `cargo build -p cerulion_cli --bin cerulion
//! -p cerulion_remoted --bin cerulion-remoted -p cerulion_netd --bin cerulion-netd`. Relay-disabled process tests
//! open no discovery or public relay connection.
//!
//! Each test spins the real account-service router, drives the blocking
//! [`login_cmd::run_login`] to a real session (authorizing the device code
//! out-of-band via the magic-link seam), then calls
//! [`robot_cmd::register_robot`] — the install-funnel entry — and asserts the
//! returned [`RobotOwnership`] binds the logged-in account, is idempotent for the
//! same machine, and refuses a stale session loudly.
//!
//! `#[serial]` — the tests mutate the process env (`CERULION_ACCOUNT_SERVICE` /
//! `CERULION_HOME`), which is global.

use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use base64::engine::general_purpose::URL_SAFE_NO_PAD;
use base64::Engine;
use cerulion_accountd::{
    AppState, CapturingEmailSender, Clock, EmailSender, ServiceConfig, UnconfiguredResolver,
};
use cerulion_cli_engine::auth::AuthState;
use cerulion_cli_engine::error::CliError;
use cerulion_cli_engine::{login_cmd, robot_cmd};
use serial_test::serial;

/// The stop flag of a revocation sync nothing stops.
#[cfg(unix)]
static NOT_STOPPING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

// ===========================================================================
// harness (self-contained, mirrors login_flow_e2e_test.rs)
// ===========================================================================

#[derive(Clone)]
struct SharedBuf(Arc<Mutex<Vec<u8>>>);
impl SharedBuf {
    fn new() -> Self {
        SharedBuf(Arc::new(Mutex::new(Vec::new())))
    }
    fn snapshot(&self) -> String {
        String::from_utf8_lossy(&self.0.lock().unwrap()).to_string()
    }
}
impl Write for SharedBuf {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

struct EnvGuard(&'static str, Option<String>);
impl EnvGuard {
    fn set(key: &'static str, val: &str) -> Self {
        let prev = std::env::var(key).ok();
        std::env::set_var(key, val);
        EnvGuard(key, prev)
    }
}
impl Drop for EnvGuard {
    fn drop(&mut self) {
        match &self.1 {
            Some(v) => std::env::set_var(self.0, v),
            None => std::env::remove_var(self.0),
        }
    }
}

/// Start the REAL account-service router on an ephemeral 127.0.0.1 port. Returns
/// the bound port. The server thread is detached (it dies with the test process).
fn start_accountd(email: Arc<CapturingEmailSender>) -> u16 {
    let (tx, rx) = std::sync::mpsc::channel::<u16>();
    let email_dyn: Arc<dyn EmailSender> = email;
    std::thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async move {
            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let bound = listener.local_addr().unwrap().port();
            let config = ServiceConfig {
                device_code_interval_secs: 0,
                verification_base_uri: format!("http://127.0.0.1:{bound}"),
                ..ServiceConfig::default()
            };
            let state = Arc::new(
                AppState::dev(
                    config,
                    Clock::System,
                    email_dyn,
                    Arc::new(UnconfiguredResolver),
                )
                .unwrap(),
            );
            tx.send(bound).unwrap();
            cerulion_accountd::serve(listener, state).await.unwrap();
        });
    });
    rx.recv_timeout(Duration::from_secs(10))
        .expect("accountd bound")
}

fn wait_for<T>(mut f: impl FnMut() -> Option<T>, timeout: Duration) -> Option<T> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(v) = f() {
            return Some(v);
        }
        if Instant::now() >= deadline {
            return None;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
}

fn extract_user_code(prompt: &str) -> Option<String> {
    let re = regex::Regex::new(r"[BCDFGHJKLMNPQRSTVWXZ]{4}-[BCDFGHJKLMNPQRSTVWXZ]{4}").unwrap();
    re.find(prompt).map(|m| m.as_str().to_string())
}

fn authorize_via_magic_link(port: u16, email: &CapturingEmailSender, user_code: &str) {
    let base = format!("http://127.0.0.1:{port}");
    let client = reqwest::blocking::Client::new();
    let resp = client
        .post(format!("{base}/v1/auth/magic-link/start"))
        .json(&serde_json::json!({ "email": "owner@example.com", "user_code": user_code }))
        .send()
        .expect("magic-link/start reachable");
    assert!(
        resp.status().is_success(),
        "magic-link/start: {}",
        resp.status()
    );
    let link = wait_for(|| email.last_link(), Duration::from_secs(5)).expect("link captured");
    let resp = client
        .get(&link)
        .send()
        .expect("magic-link/complete reachable");
    assert!(
        resp.status().is_success(),
        "magic-link/complete: {}",
        resp.status()
    );
}

/// Log in for real against the running service and return the session-bearing
/// [`AuthState`] (writes `auth.json`, `identity/device.key` (aliased as `desk.key`)
/// and `device.cert` under the current `CERULION_HOME`).
///
/// The login runs inside a `login_cmd::PollWaitLog`: each device-flow poll wait
/// records the interval it asked for and sleeps 5 ms in its place. accountd here
/// sends `interval: 0` and never answers `slow_down`, so every recorded wait is
/// the client's 1 s floor; the loop keeps polling until the code is authorized,
/// so the number of waits varies.
fn login(port: u16, email: &Arc<CapturingEmailSender>) -> AuthState {
    let buf = SharedBuf::new();
    let waits = login_cmd::PollWaitLog::default();
    let worker = std::thread::spawn({
        let mut b = buf.clone();
        let waits = waits.clone();
        move || waits.shorten_during(|| login_cmd::run_login(&mut b))
    });
    let code = wait_for(
        || extract_user_code(&buf.snapshot()),
        Duration::from_secs(15),
    )
    .expect("run_login printed a user_code");
    authorize_via_magic_link(port, email, &code);
    let state = worker
        .join()
        .expect("worker thread")
        .expect("login succeeds");
    let requested = waits.requested();
    assert!(
        !requested.is_empty() && requested.iter().all(|w| *w == Duration::from_secs(1)),
        "every poll wait asks for the 1 s floor: {requested:?}"
    );
    state
}

// ===========================================================================
// tests
// ===========================================================================

#[test]
#[serial]
fn register_robot_binds_the_logged_in_account_and_returns_an_owner_grant() {
    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let home = tempfile::tempdir().unwrap();
    let _svc = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let _home = EnvGuard::set("CERULION_HOME", home.path().to_str().unwrap());

    let state = login(port, &email);
    let ownership = robot_cmd::register_robot(&state.session_token, "orin-lab-01")
        .expect("a fresh CLI install registers a robot owned by the installer");

    // The robot is owned by the LOGGED-IN account (== the install identity).
    assert_eq!(
        ownership.account_id, state.account_id,
        "the robot's owner is the installer's account"
    );
    // A real robot id + owner-credential blobs were returned (base64url, non-empty).
    assert!(!ownership.robot_id.is_empty());
    let robot_id = URL_SAFE_NO_PAD
        .decode(&ownership.robot_id)
        .expect("robot_id is base64url");
    assert_eq!(robot_id.len(), 32, "robot_id is a 32-byte RobotId");
    assert!(
        !URL_SAFE_NO_PAD
            .decode(&ownership.owner_grant)
            .expect("owner_grant is base64url")
            .is_empty(),
        "the owner grant is a non-empty offline-verifiable blob"
    );
    assert!(!URL_SAFE_NO_PAD
        .decode(&ownership.intermediate)
        .expect("intermediate is base64url")
        .is_empty());
}

#[cfg(unix)]
#[test]
#[serial]
fn a_legacy_desk_enrolls_without_login_and_the_real_robot_admits_its_key() {
    use cerulion_cli_engine::{auth, owner_certificate, robot_bootstrap};
    use cerulion_pairing::verify::{PairingSource, TrustStore};
    use std::process::Command;
    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let _service = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let robot_home = tempfile::tempdir().unwrap();
    let home = robot_home.path().canonicalize().unwrap();
    let _robot_home = EnvGuard::set("CERULION_HOME", home.to_str().unwrap());
    let robot_login = login(port, &email);
    let root = home.join("robot-state");
    let prepared = robot_bootstrap::prepare(&root).unwrap();
    let writer = bounded_output(
        Command::new(built_binary("cerulion-remoted"))
            .arg("--state-root")
            .arg(&root)
            .arg("--provision-bundle")
            .arg(&prepared.registration_bundle),
    );
    assert!(
        writer.status.success(),
        "{}",
        String::from_utf8_lossy(&writer.stderr)
    );
    let remoted = root.join("remoted");
    let mac = std::fs::read(remoted.join("trust_store.mac_key")).unwrap();
    let mut robot = TrustStore::load(remoted.join("trust_store"), &mac).unwrap();
    let owner = robot.owner().unwrap();
    let desk_home = tempfile::tempdir().unwrap();
    let _desk_home = EnvGuard::set("CERULION_HOME", desk_home.path().to_str().unwrap());
    let desk_login = login(port, &email);
    assert_eq!(desk_login.account_id, robot_login.account_id);
    let key = *auth::identity_layout()
        .unwrap()
        .load_machine_key()
        .unwrap()
        .unwrap()
        .seed();
    let peer = cerulion_pairing::format::PublicKey(
        ed25519_dalek::SigningKey::from_bytes(&key)
            .verifying_key()
            .to_bytes(),
    );
    assert!(robot
        .access_rows()
        .iter()
        .all(|row| row.device != Some(peer)));
    std::fs::remove_file(desk_home.path().join("device.cert")).unwrap();
    std::fs::remove_file(desk_home.path().join("device-chain.json")).unwrap();
    let auth_before = std::fs::read(desk_home.path().join("auth.json")).unwrap();
    assert!(login_cmd::enroll_device_once_within(Duration::from_secs(30)).unwrap());
    assert_eq!(
        std::fs::read(desk_home.path().join("auth.json")).unwrap(),
        auth_before
    );
    assert_eq!(
        *auth::identity_layout()
            .unwrap()
            .load_machine_key()
            .unwrap()
            .unwrap()
            .seed(),
        key
    );
    let presentation = owner_certificate::load().unwrap();
    let now = auth::now_unix_ns();
    assert_eq!(
        robot
            .verify_owner_certificate(&presentation, &peer, now)
            .unwrap(),
        owner
    );
    let admitted = robot.is_allowed(&owner, &peer, now).unwrap();
    assert_eq!(admitted.device, Some(peer));
    assert_eq!(admitted.source, PairingSource::CertificatePresentation);
    assert_eq!(admitted.scope, cerulion_pairing::format::Scope::OWNER_FULL);
}

#[cfg(unix)]
#[test]
#[serial]
fn real_registration_worker_names_the_permission_fix_for_a_0755_directory() {
    use std::os::unix::fs::PermissionsExt;
    use std::process::Command;
    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let temp = tempfile::tempdir().unwrap();
    let home = temp.path().canonicalize().unwrap();
    let _home = EnvGuard::set("CERULION_HOME", home.to_str().unwrap());
    let _service = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    login(port, &email);
    let root = home.join("robot's state");
    std::fs::create_dir(&root).unwrap();
    std::fs::set_permissions(&root, std::fs::Permissions::from_mode(0o755)).unwrap();
    let output = bounded_output(
        Command::new(built_binary("cerulion"))
            .args(["bootstrap-robot", "--state-root"])
            .arg(&root)
            .env("CERULION_LOGIN_GATE", "1"),
    );
    assert_eq!(output.status.code(), Some(1));
    assert!(output.stdout.is_empty());
    assert!(String::from_utf8(output.stderr).unwrap().contains(&format!(
        "automatic robot registration: the robot state directory must be owner-only; run `chmod 700 '{}/robot'\\''s state'`", home.display())));
    assert_eq!(
        std::fs::metadata(&root).unwrap().permissions().mode() & 0o777,
        0o755
    );
    assert!(!root.join("robot-registration.json").exists());
}

#[test]
#[serial]
fn re_registering_the_same_machine_is_idempotent() {
    // A retried/re-run install (same machine = same device key = same transport
    // key) returns the SAME robot id — no second robot minted.
    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let home = tempfile::tempdir().unwrap();
    let _svc = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let _home = EnvGuard::set("CERULION_HOME", home.path().to_str().unwrap());

    let state = login(port, &email);
    let first = robot_cmd::register_robot(&state.session_token, "orin-lab-01").unwrap();
    let again = robot_cmd::register_robot(&state.session_token, "orin-renamed").unwrap();
    assert_eq!(
        first.robot_id, again.robot_id,
        "same machine ⇒ same robot id"
    );
    assert_eq!(first.account_id, again.account_id);
}

#[test]
#[serial]
fn register_robot_with_a_bad_session_is_refused_and_names_login() {
    // A stale/invalid session is refused server-side (401) — the error names the
    // fix (`cerulion login`), never a silent success.
    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let home = tempfile::tempdir().unwrap();
    let _svc = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let _home = EnvGuard::set("CERULION_HOME", home.path().to_str().unwrap());

    let err = robot_cmd::register_robot("not-a-real-session-token", "orin-lab-01")
        .expect_err("a bogus session must be refused");
    assert!(matches!(err, CliError::Login(_)), "got {err:?}");
    let msg = err.to_string();
    assert!(
        msg.contains("cerulion login"),
        "the refusal names the fix: {msg}"
    );
}

#[cfg(unix)]
#[test]
#[serial]
fn first_serve_registration_survives_offline_restart_and_rejects_account_switch() {
    use cerulion_cli_engine::{auth, robot_bootstrap};
    use cerulion_pairing::format::{PublicKey, RobotId, RootSet};
    use cerulion_pairing::verify::{PairingPresentation, TrustStore};

    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let home = tempfile::tempdir().unwrap();
    let home_path = home.path().canonicalize().unwrap();
    let _svc = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let _home = EnvGuard::set("CERULION_HOME", home_path.to_str().unwrap());
    let state = login(port, &email);
    let root = home_path.join("robot-state");
    let prepared =
        robot_bootstrap::prepare(&root).expect("real account service registers first serve");
    assert_eq!(
        prepared.owner_account,
        hex::encode(URL_SAFE_NO_PAD.decode(&state.account_id).unwrap())
    );
    let bytes = std::fs::read(&prepared.registration_bundle).unwrap();
    let bundle: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    assert!(
        bundle.get("device_seed").is_none(),
        "the handoff never duplicates a key seed"
    );
    assert_eq!(
        bundle["device_key_file"],
        home_path
            .join("identity")
            .join("device.key")
            .to_str()
            .unwrap()
    );
    let decode = |field: &str| hex::decode(bundle[field].as_str().unwrap()).unwrap();
    let roots: RootSet = postcard::from_bytes(&decode("root_set_postcard")).unwrap();
    let robot = RobotId(hex::decode(&prepared.robot_id).unwrap().try_into().unwrap());
    let key = PublicKey(
        hex::decode(&prepared.endpoint_id)
            .unwrap()
            .try_into()
            .unwrap(),
    );
    let now = auth::now_unix_ns();
    let mut trust = TrustStore::provision(robot, key, roots, &[0x37; 32], now).unwrap();
    let presentation = PairingPresentation {
        intermediate: postcard::from_bytes(&decode("intermediate_postcard")).unwrap(),
        device_cert: postcard::from_bytes(&decode("device_cert_postcard")).unwrap(),
        grant: postcard::from_bytes(&decode("owner_grant_postcard")).unwrap(),
        delegation: None,
    };
    trust
        .claim_by_owner_grant(&presentation, &key, now)
        .expect("bundle verifies through production owner claim");
    assert!(trust.is_claimed());

    let mut expired = state.clone();
    expired.expires_at_ns = 0;
    auth::write_to(&home_path.join("auth.json"), &expired).unwrap();
    let _offline = EnvGuard::set("CERULION_ACCOUNT_SERVICE", "http://127.0.0.1:1");
    assert_eq!(
        robot_bootstrap::prepare(&root).unwrap(),
        prepared,
        "restart must need no cloud refresh"
    );
    assert_eq!(
        std::fs::read(&prepared.registration_bundle).unwrap(),
        bytes,
        "offline restart makes no registration write"
    );

    expired.account_id = URL_SAFE_NO_PAD.encode([0x79; 32]);
    auth::write_to(&home_path.join("auth.json"), &expired).unwrap();
    assert!(robot_bootstrap::prepare(&root)
        .unwrap_err()
        .to_string()
        .contains("does not match"));
    assert_eq!(
        std::fs::read(&prepared.registration_bundle).unwrap(),
        bytes,
        "account switch cannot rewrite the robot owner"
    );
}

#[cfg(unix)]
fn built_binary(name: &str) -> std::path::PathBuf {
    let current = std::env::current_exe().unwrap();
    let path = current.parent().unwrap().parent().unwrap().join(name);
    assert!(
        path.is_file(),
        "build the real process fixture first: {}",
        path.display()
    );
    path
}

#[cfg(unix)]
struct ProcessGuard(std::process::Child);

#[cfg(unix)]
impl Drop for ProcessGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[cfg(unix)]
fn bounded_output(command: &mut std::process::Command) -> std::process::Output {
    use std::process::Stdio;
    command
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = ProcessGuard(command.spawn().expect("start real worker"));
    let status = wait_for(|| child.0.try_wait().unwrap(), Duration::from_secs(15))
        .expect("worker exited within its test deadline");
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    use std::io::Read;
    child
        .0
        .stdout
        .take()
        .unwrap()
        .read_to_end(&mut stdout)
        .unwrap();
    child
        .0
        .stderr
        .take()
        .unwrap()
        .read_to_end(&mut stderr)
        .unwrap();
    std::process::Output {
        status,
        stdout,
        stderr,
    }
}

#[cfg(unix)]
#[test]
#[serial]
fn real_background_worker_refuses_missing_login_without_interactive_flow() {
    use std::process::Command;
    let temp = tempfile::tempdir().unwrap();
    let home = temp.path().canonicalize().unwrap();
    let output = bounded_output(
        Command::new(built_binary("cerulion"))
            .arg("bootstrap-robot")
            .arg("--state-root")
            .arg(home.join("robot-state"))
            .env("CERULION_HOME", &home)
            .env("CERULION_LOGIN_GATE", "1")
            .env("CERULION_ACCOUNT_SERVICE", "http://127.0.0.1:1"),
    );
    assert_eq!(output.status.code(), Some(1));
    assert!(
        output.stdout.is_empty(),
        "failure cannot impersonate a machine result"
    );
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(
        error.contains("run `cerulion login` before serving a robot"),
        "{error}"
    );
    assert!(!home.join("auth.json").exists());
    assert!(!home.join("desk.key").exists());
    assert!(!home.join("identity").join("device.key").exists());
    assert!(!home.join("robot-state").exists());
    let help = bounded_output(
        Command::new(built_binary("cerulion"))
            .arg("--help")
            .env("CERULION_HOME", &home),
    );
    assert!(help.status.success());
    assert!(!String::from_utf8(help.stdout)
        .unwrap()
        .contains("bootstrap-robot"));
}

#[cfg(unix)]
#[test]
#[serial]
fn first_egress_enrolls_a_signed_in_robot_without_listen_and_reuses_it_offline() {
    use cerulion_cli_engine::auth;
    use cerulion_core::testing::IsolatedRoot;
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::{
        GatewayEgressPolicy, GatewayPlan, SchemaServing, TransportConfig, TransportManager,
    };
    use cerulion_netd::NetdClient;
    use cerulion_pairing::format::AccountId;
    use cerulion_pairing::verify::TrustStore;
    use std::process::{Child, Command, Stdio};

    struct NetdGuard(Child);
    impl Drop for NetdGuard {
        fn drop(&mut self) {
            if self.0.try_wait().ok().flatten().is_none() {
                let _ = Command::new("kill")
                    .args(["-TERM", &self.0.id().to_string()])
                    .status();
                let _ = wait_for(|| self.0.try_wait().ok().flatten(), Duration::from_secs(30));
            }
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }

    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let temp = tempfile::tempdir().unwrap();
    let home = temp.path().canonicalize().unwrap();
    let _home = EnvGuard::set("CERULION_HOME", home.to_str().unwrap());
    let _service = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let mut state = login(port, &email);
    let ix = IsolatedRoot::mint("a2");
    let manager = TransportManager::init_for_test(TransportConfig::default(), ix.config()).unwrap();
    let _publisher = manager
        .create_publisher_simple("/account/automatic", MaxSliceLen::const_new(64))
        .unwrap();
    std::fs::create_dir(home.join("config")).unwrap();
    std::fs::write(
        home.join("config/iceoryx2.toml"),
        format!(
            "[global]\nroot-path = {:?}\nprefix = {:?}\n",
            ix.root, ix.prefix
        ),
    )
    .unwrap();
    let root = home.join("robot-state");
    let facts_path = root.join("remoted/beacon_facts.json");
    let socket = home.join("netd.sock");
    let plan = GatewayPlan {
        egress_policy: GatewayEgressPolicy::AllowList(vec!["/account/automatic".into()]),
        announce: vec!["/account/automatic".into()],
        ingress: vec![],
    };
    let mut trust_bytes = None;
    for offline in [false, true] {
        if offline {
            state.expires_at_ns = 0;
            auth::write_to(&home.join("auth.json"), &state).unwrap();
            std::fs::remove_file(&facts_path).unwrap();
        }
        let mut daemon = NetdGuard(
            Command::new(built_binary("cerulion-netd"))
                .current_dir(&home)
                .env("CERULION_NETD_SOCK", &socket)
                .env("CERULION_NETD_IDLE_GRACE_MS", "60000")
                .env("CERULION_NETD_RELAY_DISABLED", "1")
                .env(
                    "CERULION_ACCOUNT_SERVICE",
                    if offline {
                        "http://127.0.0.1:1".to_string()
                    } else {
                        format!("http://127.0.0.1:{port}")
                    },
                )
                .env_remove("CERULION_STATE_ROOT")
                .env_remove("CERULION_NETWORK")
                .env_remove("CERULION_NETD_NETWORK")
                .env_remove("CERULION_NETD_LISTEN")
                .env_remove("CERULION_NETD_CONNECT")
                .env_remove("CERULION_NETD_WAN_ROBOTS")
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(std::fs::File::create(home.join("automatic.log")).unwrap())
                .spawn()
                .unwrap(),
        );
        let mut client = wait_for(
            || NetdClient::connect_existing_at(socket.clone()).ok(),
            Duration::from_secs(10),
        )
        .unwrap();
        assert!(!facts_path.exists(), "query-only startup must not serve");
        client
            .register_egress(&plan, &SchemaServing::default(), None)
            .unwrap();
        let facts = wait_for(
            || {
                assert!(daemon.0.try_wait().unwrap().is_none());
                std::fs::read(&facts_path)
                    .ok()
                    .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
            },
            Duration::from_secs(30),
        )
        .unwrap_or_else(|| {
            panic!(
                "{}",
                std::fs::read_to_string(home.join("automatic.log")).unwrap()
            )
        });
        let dir = root.join("remoted");
        let mac = std::fs::read(dir.join("trust_store.mac_key")).unwrap();
        let trust = TrustStore::load(dir.join("trust_store"), &mac).unwrap();
        assert_eq!(
            trust.owner(),
            Some(AccountId(
                URL_SAFE_NO_PAD
                    .decode(&state.account_id)
                    .unwrap()
                    .try_into()
                    .unwrap()
            ))
        );
        assert_eq!(facts["eid"], hex::encode(trust.robot_transport_key().0));
        let bytes = std::fs::read(dir.join("trust_store")).unwrap();
        if let Some(before) = &trust_bytes {
            assert_eq!(&bytes, before, "offline restart preserves ownership");
        }
        trust_bytes = Some(bytes);
        drop(client);
        assert!(Command::new("kill")
            .args(["-TERM", &daemon.0.id().to_string()])
            .status()
            .unwrap()
            .success());
        assert!(
            wait_for(|| daemon.0.try_wait().unwrap(), Duration::from_secs(30))
                .unwrap()
                .success()
        );
    }
}

#[cfg(unix)]
#[test]
#[serial]
fn real_worker_and_writer_publish_claimed_state_and_serve_the_registered_key_offline() {
    use cerulion_cli_engine::{auth, robot_bootstrap::BootstrapPrepared};
    use cerulion_pairing::format::AccountId;
    use cerulion_pairing::verify::TrustStore;
    use std::process::{Command, Stdio};

    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let temp = tempfile::tempdir().unwrap();
    let home = temp.path().canonicalize().unwrap();
    let _home = EnvGuard::set("CERULION_HOME", home.to_str().unwrap());
    let _service = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let state = login(port, &email);
    let root = home.join("robot-state");
    let output = bounded_output(
        Command::new(built_binary("cerulion"))
            .arg("bootstrap-robot")
            .arg("--state-root")
            .arg(&root)
            .env("CERULION_LOGIN_GATE", "1"),
    );
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let prepared: BootstrapPrepared = serde_json::from_slice(&output.stdout).unwrap();
    let writer = bounded_output(
        Command::new(built_binary("cerulion-remoted"))
            .arg("--state-root")
            .arg(&root)
            .arg("--provision-bundle")
            .arg(&prepared.registration_bundle),
    );
    assert!(
        writer.status.success(),
        "{}",
        String::from_utf8_lossy(&writer.stderr)
    );
    let result: serde_json::Value = serde_json::from_slice(&writer.stdout).unwrap();
    assert_eq!(result["version"], 1);
    assert_eq!(result["robot_id"], prepared.robot_id);
    assert_eq!(result["endpoint_id"], prepared.endpoint_id);
    assert_eq!(result["owner_account"], prepared.owner_account);
    let remoted = root.join("remoted");
    let mac = std::fs::read(remoted.join("trust_store.mac_key")).unwrap();
    let trust = TrustStore::load(remoted.join("trust_store"), &mac).unwrap();
    assert!(trust.is_claimed());
    assert_eq!(
        trust.owner(),
        Some(AccountId(
            URL_SAFE_NO_PAD
                .decode(&state.account_id)
                .unwrap()
                .try_into()
                .unwrap()
        ))
    );
    assert_eq!(
        hex::encode(trust.robot_transport_key().0),
        prepared.endpoint_id
    );

    // Prove the actual server can load the files and bind the registered key.
    // Empty relay configuration has no public discovery or relay side effects.
    let mut server = ProcessGuard(
        Command::new(built_binary("cerulion-remoted"))
            .arg("--state-root")
            .arg(&root)
            .arg("--relay-disabled")
            .env_remove("CERULION_NETWORK")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(std::fs::File::create(home.join("server.log")).unwrap())
            .spawn()
            .unwrap(),
    );
    let facts = wait_for(
        || {
            assert!(
                server.0.try_wait().unwrap().is_none(),
                "server exited before binding"
            );
            std::fs::read(remoted.join("beacon_facts.json"))
                .ok()
                .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        },
        Duration::from_secs(10),
    )
    .expect("real server bound and published facts");
    assert_eq!(facts["eid"], prepared.endpoint_id);
    assert_eq!(facts["claimable"], "0");
    assert!(facts["iroh_port"].as_u64().is_some_and(|port| port > 0));
    server.0.kill().unwrap();
    server.0.wait().unwrap();

    // The login gate for gated account/remote verbs accepts the same durable
    // robot authority as netd. No account file or reachable issuer is needed,
    // and the read writes no trust.
    let saved_auth = std::fs::read(home.join("auth.json")).unwrap();
    std::fs::remove_file(home.join("auth.json")).unwrap();
    let saved_key = std::fs::read(remoted.join("device_key")).unwrap();
    let saved_trust = std::fs::read(remoted.join("trust_store")).unwrap();
    let saved_index = std::fs::read(remoted.join("device_index.json")).unwrap();
    for _ in 0..2 {
        let output = bounded_output(
            Command::new(built_binary("cerulion"))
                .args(["account", "devices", "list"])
                .env("CERULION_STATE_ROOT", &root)
                .env("CERULION_LOGIN_GATE", "1")
                .env("CERULION_ACCOUNT_SERVICE", "http://127.0.0.1:1"),
        );
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert_eq!(
            output.status.code(),
            Some(1),
            "claimed robot must pass the login gate (not exit 7); stderr={stderr}"
        );
        assert!(
            stderr.contains("not logged in"),
            "claimed robot must reach the post-gate session check without dialing; stderr={stderr}"
        );
        assert!(!home.join("auth.json").exists());
        assert_eq!(
            std::fs::read(remoted.join("trust_store")).unwrap(),
            saved_trust
        );
        assert_eq!(
            std::fs::read(remoted.join("device_index.json")).unwrap(),
            saved_index
        );
    }
    for name in ["device_key", "device_index.json"] {
        let path = remoted.join(name);
        let original = std::fs::read(&path).unwrap();
        std::fs::write(&path, b"corrupt").unwrap();
        let output = bounded_output(
            Command::new(built_binary("cerulion"))
                .args(["account", "devices", "list"])
                .env("CERULION_STATE_ROOT", &root)
                .env("CERULION_LOGIN_GATE", "1")
                .env("CERULION_ACCOUNT_SERVICE", "http://127.0.0.1:1"),
        );
        assert_eq!(output.status.code(), Some(7));
        assert!(!home.join("auth.json").exists());
        std::fs::write(path, original).unwrap();
    }
    assert_eq!(
        std::fs::read(remoted.join("device_key")).unwrap(),
        saved_key
    );
    std::fs::write(home.join("auth.json"), saved_auth).unwrap();

    // With the issuer unreachable and the login token expired, both actual
    // workers still accept the already committed same-account ownership.
    let before = std::fs::read(remoted.join("trust_store")).unwrap();
    let mut expired = state;
    expired.expires_at_ns = 0;
    auth::write_to(&home.join("auth.json"), &expired).unwrap();
    let output = bounded_output(
        Command::new(built_binary("cerulion"))
            .arg("bootstrap-robot")
            .arg("--state-root")
            .arg(&root)
            .env("CERULION_ACCOUNT_SERVICE", "http://127.0.0.1:1"),
    );
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let cached: BootstrapPrepared = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(cached, prepared);
    let writer = bounded_output(
        Command::new(built_binary("cerulion-remoted"))
            .arg("--state-root")
            .arg(&root)
            .arg("--provision-bundle")
            .arg(&prepared.registration_bundle),
    );
    assert!(
        writer.status.success(),
        "{}",
        String::from_utf8_lossy(&writer.stderr)
    );
    assert_eq!(std::fs::read(remoted.join("trust_store")).unwrap(), before);
}

#[test]
#[serial]
fn the_robots_own_sync_fetches_its_revocations_and_refuses_without_a_registration() {
    use cerulion_cli_engine::account_cmd::{revoke_robot_access, RevokeTarget};
    use cerulion_cli_engine::robot_bootstrap;

    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let home = tempfile::tempdir().unwrap();
    let home_path = home.path().canonicalize().unwrap();
    let _svc = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let _home = EnvGuard::set("CERULION_HOME", home_path.to_str().unwrap());
    let state = login(port, &email);

    // Refused loudly where no robot registration exists.
    let unregistered = home_path.join("not-a-robot");
    std::fs::create_dir(&unregistered).unwrap();
    let err =
        robot_bootstrap::sync_epoch(&unregistered, &mut Vec::new(), &NOT_STOPPING).unwrap_err();
    assert!(
        err.to_string().contains("no robot registration exists"),
        "{err}"
    );

    let root = home_path.join("robot-state");
    let prepared = robot_bootstrap::prepare(&root).unwrap();
    let robot_id: [u8; 32] = hex::decode(&prepared.robot_id).unwrap().try_into().unwrap();
    // Nothing revoked yet: no epoch, nothing written.
    let mut out = Vec::new();
    robot_bootstrap::sync_epoch(&root, &mut out, &NOT_STOPPING).unwrap();
    assert_eq!(
        String::from_utf8(out).unwrap(),
        "{\"epoch\":null,\"version\":1}\n"
    );
    let pending = root.join("remoted").join("epoch.pending");
    assert!(!pending.exists());

    // The owner revokes a desk device at the account service; the robot's own
    // sync fetches it with no desk involved.
    let revoked = [0x5b_u8; 32];
    revoke_robot_access(
        &state.session_token,
        &URL_SAFE_NO_PAD.encode(robot_id),
        &RevokeTarget::Device(URL_SAFE_NO_PAD.encode(revoked)),
    )
    .unwrap();
    // Refused while the remote-plane state is not provisioned; never created.
    let err = robot_bootstrap::sync_epoch(&root, &mut Vec::new(), &NOT_STOPPING).unwrap_err();
    assert!(err.to_string().contains("not provisioned"), "{err}");
    assert!(!root.join("remoted").exists());
    {
        use std::os::unix::fs::DirBuilderExt;
        std::fs::DirBuilder::new()
            .mode(0o700)
            .create(root.join("remoted"))
            .unwrap();
    }
    let mut out = Vec::new();
    robot_bootstrap::sync_epoch(&root, &mut out, &NOT_STOPPING).unwrap();
    assert_eq!(
        String::from_utf8(out).unwrap(),
        "{\"epoch\":1,\"version\":1}\n"
    );
    let wire = cerulion_pairing::verify::EpochSyncWire::from_postcard(
        &hex::decode(std::fs::read_to_string(&pending).unwrap().trim()).unwrap(),
    )
    .unwrap();
    assert_eq!(wire.signed_epoch.epoch_data.robot.0, robot_id);
    assert_eq!(
        wire.signed_epoch.epoch_data.revoked_devices,
        vec![cerulion_pairing::format::PublicKey(revoked)]
    );
}

/// A pass-through proxy to `upstream` that holds its first connection until
/// `release` is sent, then answers that connection's request with a bare 404;
/// `arrived` fires once the connection is accepted. Later connections pass
/// through.
#[cfg(unix)]
fn start_holding_proxy(
    upstream: u16,
) -> (
    u16,
    std::sync::mpsc::Receiver<()>,
    std::sync::mpsc::Sender<()>,
) {
    use std::net::{Shutdown, TcpListener, TcpStream};
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    let (arrived_tx, arrived) = std::sync::mpsc::channel();
    let (release, release_rx) = std::sync::mpsc::channel::<()>();
    std::thread::spawn(move || {
        let pipe = |client: TcpStream| {
            let server = TcpStream::connect(("127.0.0.1", upstream)).unwrap();
            let (mut client_in, mut server_out) =
                (client.try_clone().unwrap(), server.try_clone().unwrap());
            std::thread::spawn(move || {
                let _ = std::io::copy(&mut client_in, &mut server_out);
                let _ = server_out.shutdown(Shutdown::Write);
            });
            let (mut server_in, mut client_out) = (server, client);
            std::thread::spawn(move || {
                let _ = std::io::copy(&mut server_in, &mut client_out);
                let _ = client_out.shutdown(Shutdown::Write);
            });
        };
        let mut first = true;
        for client in listener.incoming() {
            let Ok(mut client) = client else { continue };
            if first {
                first = false;
                let _ = arrived_tx.send(());
                let _ = release_rx.recv();
                // Read the request head and body, then answer 404.
                use std::io::{BufRead, BufReader, Read, Write};
                let mut reader = BufReader::new(client.try_clone().unwrap());
                let mut length = 0usize;
                loop {
                    let mut line = String::new();
                    if reader.read_line(&mut line).unwrap_or(0) == 0 || line == "\r\n" {
                        break;
                    }
                    if let Some(v) = line.to_ascii_lowercase().strip_prefix("content-length:") {
                        length = v.trim().parse().unwrap_or(0);
                    }
                }
                let mut body = vec![0u8; length];
                let _ = reader.read_exact(&mut body);
                let _ = client.write_all(
                    b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
                );
                let _ = client.shutdown(Shutdown::Both);
                continue;
            }
            pipe(client);
        }
    });
    (port, arrived, release)
}

/// netd's stop signal reaches the real `cerulion robot-sync-epoch` while its
/// first robot-proof request is in flight: the worker keeps running through it,
/// and when that request then answers 404 it does not fall back to its stale
/// login session: it refreshes nothing, says it was told to stop, and exits
/// with a failure, not by the signal.
#[cfg(unix)]
#[test]
#[serial]
fn the_revocation_sync_outlives_netds_stop_signal_and_then_refreshes_nothing() {
    use cerulion_cli_engine::robot_bootstrap;
    use std::os::unix::fs::DirBuilderExt;
    use std::os::unix::process::ExitStatusExt;
    use std::process::{Command, Stdio};

    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let home = tempfile::tempdir().unwrap();
    let home_path = home.path().canonicalize().unwrap();
    let _svc = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let _home = EnvGuard::set("CERULION_HOME", home_path.to_str().unwrap());
    let state = login(port, &email);
    let root = home_path.join("robot-state");
    robot_bootstrap::prepare(&root).unwrap();
    std::fs::DirBuilder::new()
        .mode(0o700)
        .create(root.join("remoted"))
        .unwrap();
    // A stale session with a live refresh token: a fallback would refresh it.
    let auth_path = home_path.join("auth.json");
    let mut stale = state.clone();
    stale.expires_at_ns = 1;
    cerulion_cli_engine::auth::write_to(&auth_path, &stale).unwrap();

    let (proxy, arrived, release) = start_holding_proxy(port);
    let mut worker = ProcessGuard(
        Command::new(built_binary("cerulion"))
            .arg("robot-sync-epoch")
            .arg("--state-root")
            .arg(&root)
            .env(
                "CERULION_ACCOUNT_SERVICE",
                format!("http://127.0.0.1:{proxy}"),
            )
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("start the real revocation sync"),
    );
    arrived
        .recv_timeout(Duration::from_secs(30))
        .expect("the challenge request reached the proxy");
    // netd's stop signal while that request is held.
    let signalled = Command::new("kill")
        .args(["-TERM", &worker.0.id().to_string()])
        .status()
        .unwrap();
    assert!(signalled.success());
    std::thread::sleep(Duration::from_millis(300));
    assert!(
        worker.0.try_wait().unwrap().is_none(),
        "the worker outlived the stop signal"
    );
    release.send(()).unwrap();
    let status = wait_for(|| worker.0.try_wait().unwrap(), Duration::from_secs(30))
        .expect("the worker exited after its fetch");
    let mut stdout = String::new();
    let mut stderr = String::new();
    use std::io::Read;
    worker
        .0
        .stdout
        .take()
        .unwrap()
        .read_to_string(&mut stdout)
        .unwrap();
    worker
        .0
        .stderr
        .take()
        .unwrap()
        .read_to_string(&mut stderr)
        .unwrap();
    assert_eq!(status.signal(), None, "{stderr}");
    assert!(!status.success(), "{stderr}");
    assert!(
        stderr.contains("the revocation sync was told to stop"),
        "{stderr}"
    );
    assert!(stdout.is_empty(), "{stdout}");
    assert_eq!(
        cerulion_cli_engine::auth::load_from(&auth_path)
            .state()
            .unwrap(),
        &stale,
        "no refresh spent the stored token"
    );
}

/// The real `cerulion robot-sync-epoch` logs to stderr. With this machine's
/// certificate due and its login lapsed (expired, with a refresh token the
/// service never issued), the sync still fetches with the robot's key and
/// succeeds, and the renewal's failure warning reaches stderr, beside an
/// hour's backoff recorded, with no colour codes on the pipe, while stdout
/// carries only the result.
#[cfg(unix)]
#[test]
#[serial]
fn the_revocation_sync_warns_on_stderr_when_a_due_renewal_cannot_run() {
    use cerulion_cli_engine::device_cert_renewal::RENEW_WINDOW_ENV;
    use cerulion_cli_engine::robot_bootstrap;
    use std::os::unix::fs::DirBuilderExt;
    use std::process::Command;

    let email = Arc::new(CapturingEmailSender::new());
    let port = start_accountd(email.clone());
    let home = tempfile::tempdir().unwrap();
    let home_path = home.path().canonicalize().unwrap();
    let _svc = EnvGuard::set(
        "CERULION_ACCOUNT_SERVICE",
        &format!("http://127.0.0.1:{port}"),
    );
    let _home = EnvGuard::set("CERULION_HOME", home_path.to_str().unwrap());
    let state = login(port, &email);
    let root = home_path.join("robot-state");
    robot_bootstrap::prepare(&root).unwrap();
    std::fs::DirBuilder::new()
        .mode(0o700)
        .create(root.join("remoted"))
        .unwrap();
    let mut lapsed = state.clone();
    lapsed.expires_at_ns = 1;
    lapsed.refresh_token = "a-refresh-token-the-service-never-issued".into();
    cerulion_cli_engine::auth::write_to(&home_path.join("auth.json"), &lapsed).unwrap();

    let output = bounded_output(
        Command::new(built_binary("cerulion"))
            .arg("robot-sync-epoch")
            .arg("--state-root")
            .arg(&root)
            .env(RENEW_WINDOW_ENV, "2592000")
            .env_remove("RUST_LOG")
            .env_remove("NO_COLOR"),
    );
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert!(output.status.success(), "{stderr}");
    assert_eq!(
        String::from_utf8(output.stdout).unwrap(),
        "{\"epoch\":null,\"version\":1}\n"
    );
    assert!(
        stderr.contains("this machine's device certificate could not be renewed"),
        "{stderr}"
    );
    assert!(
        !stderr.contains('\u{1b}'),
        "no colour codes on a pipe: {stderr:?}"
    );
    assert!(home_path.join(".device-renew.failed").exists());
}
