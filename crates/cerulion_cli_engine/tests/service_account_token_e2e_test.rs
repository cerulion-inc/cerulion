// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end verification of `CERULION_TOKEN` non-interactive authentication
//! against a live `cerulion_accountd` service-account token, including
//! immediate revocation enforcement and zero disk writes under `CERULION_HOME`.

use std::sync::Arc;

use cerulion_accountd::{
    AppState, CapturingEmailSender, Clock, ServiceConfig, UnconfiguredResolver,
};
use cerulion_cli_engine::{account_cmd, auth, login_cmd};
use serde_json::Value;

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

fn spawn_accountd() -> (String, Arc<CapturingEmailSender>, tokio::runtime::Runtime) {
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
    let addr = rt.block_on(async {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = format!("http://{}", listener.local_addr().unwrap());
        tokio::spawn(async move {
            cerulion_accountd::serve(listener, state).await.unwrap();
        });
        addr
    });
    (addr, email, rt)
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
fn cerulion_token_round_trips_live_accountd_and_enforces_revocation_with_zero_disk_writes() {
    let (base, email, _rt) = spawn_accountd();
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
