// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end verification of `CERULION_TOKEN` non-interactive authentication
//! against a live `cerulion_accountd` service-account token, covering:
//! - account commands + immediate revocation + zero disk writes under `CERULION_HOME`,
//! - `robot_bootstrap::prepare` staying bound to the saved login even when a
//!   distinct `CERULION_TOKEN` is exported in the environment, and
//! - `account_robots::fetch`, `account_robot_access::automatic::discover`, and
//!   `account_robot_access::prepare_viz_target` resolving `account:<robot-id>`
//!   with only `CERULION_TOKEN` set and zero disk writes under `CERULION_HOME`.

use std::sync::Arc;

use base64::engine::general_purpose::URL_SAFE_NO_PAD;
use base64::Engine;
use cerulion_accountd::{
    AppState, CapturingEmailSender, Clock, ServiceConfig, UnconfiguredResolver,
};
use cerulion_cli_engine::{account_cmd, account_robots, auth, login_cmd};
use serde_json::Value;
use serial_test::serial;

struct EnvGuard(&'static str, Option<String>);
impl EnvGuard {
    fn set(key: &'static str, val: &str) -> Self {
        let prev = std::env::var(key).ok();
        std::env::set_var(key, val);
        EnvGuard(key, prev)
    }
    fn unset(key: &'static str) -> Self {
        let prev = std::env::var(key).ok();
        std::env::remove_var(key);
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

fn spawn_accountd() -> (
    String,
    Arc<AppState>,
    Arc<CapturingEmailSender>,
    tokio::runtime::Runtime,
) {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let _ = rustls::crypto::ring::default_provider().install_default();
    });
    let rt = tokio::runtime::Runtime::new().unwrap();
    let email = Arc::new(CapturingEmailSender::new());
    let config = ServiceConfig {
        device_code_interval_secs: 0,
        verification_base_uri: "https://accounts.test".to_string(),
        ..ServiceConfig::default()
    };
    let state = Arc::new(
        AppState::dev(
            config,
            Clock::System,
            email.clone(),
            Arc::new(UnconfiguredResolver),
        )
        .unwrap(),
    );
    let serve_state = state.clone();
    let addr = rt.block_on(async {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = format!("http://{}", listener.local_addr().unwrap());
        tokio::spawn(async move {
            cerulion_accountd::serve(listener, serve_state)
                .await
                .unwrap();
        });
        addr
    });
    (addr, state, email, rt)
}

fn mint_human_session(base: &str, email: &CapturingEmailSender) -> String {
    let client = reqwest::blocking::Client::new();
    let start: Value = client
        .post(format!("{base}/v1/auth/device/start"))
        .send()
        .unwrap()
        .json()
        .unwrap();
    let device_code = start["device_code"].as_str().unwrap().to_string();
    let user_code = start["user_code"].as_str().unwrap().to_string();
    client
        .post(format!("{base}/v1/auth/magic-link/start"))
        .json(&serde_json::json!({ "email": "ci-owner@example.com", "user_code": user_code }))
        .send()
        .unwrap();
    let link = email.last_link().unwrap();
    let token = reqwest::Url::parse(&link)
        .unwrap()
        .query_pairs()
        .find(|(k, _)| k == "token")
        .map(|(_, v)| v.into_owned())
        .unwrap();
    client
        .get(format!(
            "{base}/v1/auth/magic-link/complete?token={token}&user_code={user_code}"
        ))
        .send()
        .unwrap();
    let poll: Value = client
        .post(format!("{base}/v1/auth/device/poll"))
        .json(&serde_json::json!({ "device_code": device_code }))
        .send()
        .unwrap()
        .json()
        .unwrap();
    poll["session_token"].as_str().unwrap().to_string()
}

#[test]
#[serial]
fn cerulion_token_round_trips_live_accountd_and_enforces_revocation_with_zero_disk_writes() {
    let (base, _state, email, _rt) = spawn_accountd();
    let human_session = mint_human_session(&base, &email);

    let client = reqwest::blocking::Client::new();
    let created: Value = client
        .post(format!("{base}/v1/service-accounts"))
        .bearer_auth(&human_session)
        .json(&serde_json::json!({
            "name": "github-actions",
            "org_id": "ci-org",
        }))
        .send()
        .unwrap()
        .json()
        .unwrap();
    let sa_id = created["service_account_id"].as_str().unwrap().to_string();
    let sa_token = created["token"].as_str().unwrap().to_string();

    let empty_home = tempfile::tempdir().unwrap();
    let _gate = EnvGuard::unset("CERULION_LOGIN_GATE");
    let _home = EnvGuard::set("CERULION_HOME", empty_home.path().to_str().unwrap());
    let _svc = EnvGuard::set(login_cmd::ACCOUNT_SERVICE_ENV, &base);
    let _tok = EnvGuard::set(auth::TOKEN_ENV, &sa_token);

    // Non-interactive login gate passes immediately with zero writes.
    let mut out = Vec::new();
    login_cmd::ensure_login_gate_with(&mut out, false)
        .expect("CERULION_TOKEN passes non-interactive login gate");
    assert!(out.is_empty());

    // require_session returns CERULION_TOKEN directly, and list_my_devices succeeds.
    let session = account_cmd::require_session().expect("require_session returns CERULION_TOKEN");
    assert_eq!(session, sa_token);
    let devices = account_cmd::list_my_devices(&session).expect("list_my_devices succeeds");
    assert!(devices.is_empty());
    assert!(
        std::fs::read_dir(empty_home.path())
            .unwrap()
            .next()
            .is_none(),
        "zero disk writes under CERULION_HOME on happy path"
    );

    // Revoking the service account immediately causes 401 with tailored CERULION_TOKEN error.
    let del = client
        .delete(format!("{base}/v1/service-accounts/{sa_id}"))
        .bearer_auth(&human_session)
        .send()
        .unwrap();
    assert_eq!(del.status(), 200);

    let err = account_cmd::list_my_devices(&session)
        .expect_err("revoked service account token must be rejected")
        .to_string();
    assert!(
        err.contains("CERULION_TOKEN"),
        "must name CERULION_TOKEN: {err}"
    );
    assert!(
        err.contains("invalid, expired, or revoked"),
        "must report token invalid/expired/revoked: {err}"
    );
    assert!(
        !err.contains("cerulion login"),
        "must not tell CI to run interactive login: {err}"
    );
    assert!(
        std::fs::read_dir(empty_home.path())
            .unwrap()
            .next()
            .is_none(),
        "zero disk writes under CERULION_HOME after revocation error"
    );
}

#[test]
#[serial]
fn account_robots_fetch_and_viz_discovery_work_with_only_cerulion_token_and_zero_disk_writes() {
    let (base, state, email, _rt) = spawn_accountd();
    let human_session = mint_human_session(&base, &email);

    let client = reqwest::blocking::Client::new();
    let created: Value = client
        .post(format!("{base}/v1/service-accounts"))
        .bearer_auth(&human_session)
        .json(&serde_json::json!({
            "name": "ci-discovery",
            "org_id": "ci-org",
        }))
        .send()
        .unwrap()
        .json()
        .unwrap();
    let sa_token = created["token"].as_str().unwrap().to_string();
    let sa_account_bytes: [u8; 32] = URL_SAFE_NO_PAD
        .decode(created["account_id"].as_str().unwrap())
        .unwrap()
        .try_into()
        .unwrap();

    let robot_key = ed25519_dalek::SigningKey::from_bytes(&[0x55; 32])
        .verifying_key()
        .to_bytes();
    let robot = state
        .db
        .register_robot(
            &sa_account_bytes,
            "ci-spot-01",
            &robot_key,
            Some("ci-org"),
            auth::now_unix_ns(),
        )
        .unwrap();
    let expected_route = format!("account:{}", hex::encode(robot.robot_id));

    let empty_home = tempfile::tempdir().unwrap();
    let _gate = EnvGuard::unset("CERULION_LOGIN_GATE");
    let _net = EnvGuard::unset("CERULION_NETWORK");
    let _home = EnvGuard::set("CERULION_HOME", empty_home.path().to_str().unwrap());
    let _svc = EnvGuard::set(login_cmd::ACCOUNT_SERVICE_ENV, &base);
    let _tok = EnvGuard::set(auth::TOKEN_ENV, &sa_token);

    let dir = account_robots::fetch().expect("account_robots::fetch works with CERULION_TOKEN");
    assert_eq!(dir.robots.len(), 1);
    assert_eq!(dir.robots[0].hostname, "ci-spot-01");
    assert_eq!(dir.robots[0].robot_id.0, robot.robot_id);
    dir.validate_current_login()
        .expect("token directory remains valid");

    #[cfg(unix)]
    {
        let discovered = cerulion_cli_engine::account_robot_access::automatic::discover()
            .expect("automatic::discover works with only CERULION_TOKEN");
        assert_eq!(discovered.robots.len(), 1);
        assert_eq!(discovered.robots[0].route, expected_route);
        assert_eq!(discovered.robots[0].name, "ci-spot-01");

        let viz = cerulion_cli_engine::account_robot_access::prepare_viz_target(
            &expected_route,
            &[],
            &[],
        )
        .expect("prepare_viz_target resolves account:<id> with CERULION_TOKEN");
        assert_eq!(viz.route, expected_route);
    }

    let entries: Vec<_> = std::fs::read_dir(empty_home.path())
        .unwrap()
        .map(|e| e.unwrap().file_name())
        .collect();
    assert!(
        entries.is_empty(),
        "token-backed catalog fetch and discovery must write zero files under CERULION_HOME, found: {entries:?}"
    );
}

#[cfg(unix)]
#[test]
#[serial]
fn robot_bootstrap_prepare_uses_saved_login_even_when_cerulion_token_is_set() {
    use std::os::unix::fs::PermissionsExt;

    let (base, _state, email, _rt) = spawn_accountd();
    let home = tempfile::tempdir().unwrap();
    let home_path = home.path().canonicalize().unwrap();
    let state_dir = tempfile::tempdir().unwrap();
    let state_dir_path = state_dir.path().canonicalize().unwrap();
    std::fs::set_permissions(&state_dir_path, std::fs::Permissions::from_mode(0o700)).unwrap();
    let state_root = state_dir_path.join("robot-state");

    let _gate = EnvGuard::unset("CERULION_LOGIN_GATE");
    let _home = EnvGuard::set("CERULION_HOME", home_path.to_str().unwrap());
    let _svc = EnvGuard::set(login_cmd::ACCOUNT_SERVICE_ENV, &base);
    let _tok_unset = EnvGuard::unset(auth::TOKEN_ENV);
    let _robot_id = EnvGuard::set("CERULION_ROBOT_IDENTITY", "bootstrap-regression-bot");

    // 1. Perform a real human device-code login so auth.json, device.key,
    //    device.cert, and device-chain.json are populated on disk.
    let base_bg = base.clone();
    let base_complete = base.clone();
    let email_bg = email.clone();
    let auth_thread = std::thread::spawn(move || {
        let client = reqwest::blocking::Client::new();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        loop {
            if let Some(link) = email_bg.last_link() {
                let parsed = reqwest::Url::parse(&link).unwrap();
                let query = parsed.query().unwrap_or("");
                client
                    .get(format!(
                        "{base_complete}/v1/auth/magic-link/complete?{query}"
                    ))
                    .send()
                    .unwrap();
                return;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "timed out waiting for magic link"
            );
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
    });

    // Trigger magic-link authorization in parallel with run_login by driving a
    // direct helper pipe that captures the printed user_code.
    struct WatchingWriter {
        buf: Vec<u8>,
        triggered: bool,
        base: String,
    }
    impl std::io::Write for WatchingWriter {
        fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
            self.buf.extend_from_slice(data);
            if !self.triggered {
                let text = String::from_utf8_lossy(&self.buf);
                if let Some(idx) = text.find("user_code=") {
                    let rest = &text[idx + "user_code=".len()..];
                    let code: String = rest
                        .chars()
                        .take_while(|c| c.is_ascii_alphanumeric() || *c == '-')
                        .collect();
                    if code.len() == 9 {
                        self.triggered = true;
                        let base = self.base.clone();
                        std::thread::spawn(move || {
                            let client = reqwest::blocking::Client::new();
                            client
                                .post(format!("{base}/v1/auth/magic-link/start"))
                                .json(&serde_json::json!({
                                    "email": "robot-owner@example.com",
                                    "user_code": code,
                                }))
                                .send()
                                .unwrap();
                        });
                    }
                }
            }
            Ok(data.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let mut watcher = WatchingWriter {
        buf: Vec::new(),
        triggered: false,
        base: base_bg,
    };
    let saved = login_cmd::run_login(&mut watcher).expect("human login succeeds");
    auth_thread.join().unwrap();

    // 2. Mint a distinct service-account token and export it in CERULION_TOKEN.
    let client = reqwest::blocking::Client::new();
    let created: Value = client
        .post(format!("{base}/v1/service-accounts"))
        .bearer_auth(&saved.session_token)
        .json(&serde_json::json!({ "name": "ci-unrelated" }))
        .send()
        .unwrap()
        .json()
        .unwrap();
    let sa_token = created["token"].as_str().unwrap().to_string();
    assert_ne!(sa_token, saved.session_token);
    let _tok = EnvGuard::set(auth::TOKEN_ENV, &sa_token);

    // 3. robot_bootstrap::prepare must use the saved human session and succeed
    //    instead of failing with "the session changed before robot registration".
    let prepared = cerulion_cli_engine::robot_bootstrap::prepare(&state_root)
        .expect("robot_bootstrap::prepare must ignore CERULION_TOKEN and use saved login");
    assert_eq!(
        prepared.owner_account,
        hex::encode(
            URL_SAFE_NO_PAD
                .decode(&saved.account_id)
                .expect("base64url account id")
        )
    );
}
