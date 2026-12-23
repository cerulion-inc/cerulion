// SPDX-License-Identifier: AGPL-3.0-only
//! Service-account storage, migration, pure state decisions, and HTTP lifecycle
//! coverage over a real axum server.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

use base64::engine::general_purpose::URL_SAFE_NO_PAD;
use base64::Engine;
use serde_json::Value;

use cerulion_accountd::{
    authenticate_service_account, hash_token_bytes, AccountdError, AppState, CapturingEmailSender,
    Clock, Db, ServiceAccountSnapshot, ServiceConfig, SessionAuth, UnconfiguredResolver, SEC_NS,
    SERVICE_ACCOUNT_TOKEN_PREFIX,
};

fn ensure_crypto_provider() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let _ = rustls::crypto::ring::default_provider().install_default();
    });
}

fn test_config() -> ServiceConfig {
    ServiceConfig {
        device_code_interval_secs: 0,
        verification_base_uri: "https://accounts.test".to_string(),
        ..ServiceConfig::default()
    }
}

async fn spawn_with_clock(clock: Clock) -> (String, Arc<AppState>, Arc<CapturingEmailSender>) {
    ensure_crypto_provider();
    let email = Arc::new(CapturingEmailSender::new());
    let state = Arc::new(
        AppState::dev(
            test_config(),
            clock,
            email.clone(),
            Arc::new(UnconfiguredResolver),
        )
        .expect("dev app state"),
    );
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = format!("http://{}", listener.local_addr().unwrap());
    let serve_state = state.clone();
    tokio::spawn(async move {
        cerulion_accountd::serve(listener, serve_state)
            .await
            .unwrap();
    });
    (addr, state, email)
}

fn token_from_link(link: &str) -> String {
    url::Url::parse(link)
        .unwrap()
        .query_pairs()
        .find(|(k, _)| k == "token")
        .map(|(_, v)| v.into_owned())
        .expect("token in link")
}

async fn login_human(
    http: &reqwest::Client,
    addr: &str,
    email_capture: &CapturingEmailSender,
    user_email: &str,
) -> String {
    let start: Value = http
        .post(format!("{addr}/v1/auth/device/start"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let device_code = start["device_code"].as_str().unwrap().to_string();
    let user_code = start["user_code"].as_str().unwrap().to_string();

    http.post(format!("{addr}/v1/auth/magic-link/start"))
        .json(&serde_json::json!({ "email": user_email, "user_code": user_code }))
        .send()
        .await
        .unwrap();
    let token = token_from_link(&email_capture.last_link().expect("captured link"));
    http.get(format!(
        "{addr}/v1/auth/magic-link/complete?token={token}&user_code={user_code}"
    ))
    .send()
    .await
    .unwrap();

    let poll: Value = http
        .post(format!("{addr}/v1/auth/device/poll"))
        .json(&serde_json::json!({ "device_code": device_code }))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    poll["session_token"].as_str().unwrap().to_string()
}

#[test]
fn authenticate_service_account_covers_valid_expired_and_revoked_arms() {
    let no_expiry = ServiceAccountSnapshot {
        revoked_at_ns: None,
        expires_at_ns: None,
    };
    assert_eq!(
        authenticate_service_account(&no_expiry, 0),
        SessionAuth::Valid
    );
    assert_eq!(
        authenticate_service_account(&no_expiry, u64::MAX),
        SessionAuth::Valid
    );

    let bounded = ServiceAccountSnapshot {
        revoked_at_ns: None,
        expires_at_ns: Some(1_000),
    };
    assert_eq!(
        authenticate_service_account(&bounded, 999),
        SessionAuth::Valid
    );
    assert_eq!(
        authenticate_service_account(&bounded, 1_000),
        SessionAuth::Expired
    );
    assert_eq!(
        authenticate_service_account(&bounded, 1_001),
        SessionAuth::Expired
    );

    // Revocation dominates expiry even before and after the deadline.
    let revoked = ServiceAccountSnapshot {
        revoked_at_ns: Some(500),
        expires_at_ns: Some(1_000),
    };
    assert_eq!(
        authenticate_service_account(&revoked, 100),
        SessionAuth::Revoked
    );
    assert_eq!(
        authenticate_service_account(&revoked, 2_000),
        SessionAuth::Revoked
    );
}

#[test]
fn service_account_migration_upgrades_an_older_four_column_table() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("legacy-sa.db");
    {
        let conn = rusqlite::Connection::open(&path).unwrap();
        conn.execute_batch(
            "CREATE TABLE service_accounts (
                service_account_id TEXT PRIMARY KEY,
                org_id             TEXT NOT NULL,
                account_id         BLOB NOT NULL UNIQUE,
                created_at_ns      INTEGER NOT NULL
            );
            INSERT INTO service_accounts VALUES ('legacy-sa', 'org-1', X'0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f20', 10);",
        )
        .unwrap();
    }

    // Db::open migrates the existing table additively without losing rows.
    let db = Db::open(&path).unwrap();
    let legacy = db.list_service_accounts_for_org("org-1").unwrap();
    assert_eq!(legacy.len(), 1);
    assert_eq!(legacy[0].service_account_id, "legacy-sa");
    assert_eq!(legacy[0].token_hash, None);

    // Creating a new service account on the migrated DB works and enforces unique token_hash.
    let h = hash_token_bytes("cer_sa_migrated_token");
    let created = db
        .create_service_account("org-1", "ci-runner", &h, "user-1", Some(5_000), 100)
        .unwrap();
    assert_eq!(created.token_hash, Some(h));
    let fetched = db.service_account_by_token_hash(&h).unwrap().unwrap();
    assert_eq!(fetched.service_account_id, created.service_account_id);

    let dup = db
        .create_service_account("org-1", "dup-runner", &h, "user-1", None, 200)
        .unwrap_err();
    assert!(
        matches!(dup, AccountdError::Conflict(_)),
        "duplicate token_hash must map to Conflict; got {dup:?}"
    );

    // Re-opening runs migrations idempotently.
    drop(db);
    let reopened = Db::open(&path).unwrap();
    assert_eq!(
        reopened
            .service_account_by_token_hash(&h)
            .unwrap()
            .unwrap()
            .name,
        "ci-runner"
    );
}

#[test]
fn db_service_account_crud_and_idempotent_revocation() {
    let db = Db::open_in_memory().unwrap();
    let h1 = hash_token_bytes("cer_sa_one");
    let h2 = hash_token_bytes("cer_sa_two");
    let a = db
        .create_service_account("org-a", "ci-1", &h1, "u1", None, 10)
        .unwrap();
    let b = db
        .create_service_account("org-b", "ci-2", &h2, "u2", Some(500), 20)
        .unwrap();

    assert_eq!(db.list_service_accounts_for_org("org-a").unwrap().len(), 1);
    assert_eq!(db.list_service_accounts_for_org("org-b").unwrap().len(), 1);
    assert_eq!(
        db.list_service_accounts_for_creator("u1", None)
            .unwrap()
            .len(),
        1
    );
    assert_eq!(
        db.list_service_accounts_for_creator("u1", Some("org-b"))
            .unwrap()
            .len(),
        0
    );

    // Cross-creator revoke returns None and leaves row unrevoked.
    assert!(db
        .revoke_service_account_for_creator(&a.service_account_id, "u2", 30)
        .unwrap()
        .is_none());
    assert!(db
        .service_account_by_token_hash(&h1)
        .unwrap()
        .unwrap()
        .revoked_at_ns
        .is_none());

    // Creator revoke sets revoked_at_ns and preserves the first timestamp on repeat calls.
    let r1 = db
        .revoke_service_account_for_creator(&a.service_account_id, "u1", 40)
        .unwrap()
        .unwrap();
    assert_eq!(r1.revoked_at_ns, Some(40));
    let r2 = db
        .revoke_service_account(&a.service_account_id, 99)
        .unwrap()
        .unwrap();
    assert_eq!(r2.revoked_at_ns, Some(40));

    // Direct admin revoke works on b.
    let rb = db
        .revoke_service_account(&b.service_account_id, 55)
        .unwrap()
        .unwrap();
    assert_eq!(rb.revoked_at_ns, Some(55));
}

#[tokio::test]
async fn service_account_http_lifecycle_auth_revocation_expiry_and_403_guards() {
    let start_ns = 1_700_000_000 * SEC_NS;
    let now = Arc::new(AtomicU64::new(start_ns));
    let (addr, state, email) = spawn_with_clock(Clock::Shared(now.clone())).await;
    let http = reqwest::Client::new();

    let alice_session = login_human(&http, &addr, &email, "alice@example.com").await;
    let bob_session = login_human(&http, &addr, &email, "bob@example.com").await;

    // 1. Human mints a service account with a 60s expiry.
    let create_resp = http
        .post(format!("{addr}/v1/service-accounts"))
        .bearer_auth(&alice_session)
        .json(&serde_json::json!({
            "name": "ci-nightly",
            "org_id": "acme-robotics",
            "expires_in_secs": 60,
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(create_resp.status(), 201);
    let created: Value = create_resp.json().await.unwrap();
    let sa_id = created["service_account_id"].as_str().unwrap().to_string();
    let sa_token = created["token"].as_str().unwrap().to_string();
    let sa_account_id = created["account_id"].as_str().unwrap().to_string();
    assert!(
        sa_token.starts_with(SERVICE_ACCOUNT_TOKEN_PREFIX),
        "token must carry cer_sa_ prefix: {sa_token}"
    );
    assert_eq!(created["principal_kind"], "machine");
    assert_eq!(created["org_id"], "acme-robotics");
    assert_eq!(created["name"], "ci-nightly");
    assert_eq!(
        created["expires_at_ns"].as_u64(),
        Some(start_ns + 60 * SEC_NS)
    );

    // Confirm only the SHA-256 hash is stored in the DB (lookup by hash matches).
    let stored = state
        .db
        .service_account_by_token_hash(&hash_token_bytes(&sa_token))
        .unwrap()
        .expect("row stored by token_hash");
    assert_eq!(URL_SAFE_NO_PAD.encode(stored.account_id), sa_account_id);

    // 2. GET /v1/me with the service-account token succeeds and returns principal_kind = "machine".
    let me_resp = http
        .get(format!("{addr}/v1/me"))
        .bearer_auth(&sa_token)
        .send()
        .await
        .unwrap();
    assert_eq!(me_resp.status(), 200);
    let me_body: Value = me_resp.json().await.unwrap();
    assert_eq!(me_body["user_id"], sa_id);
    assert_eq!(me_body["account_id"], sa_account_id);
    assert_eq!(me_body["principal_kind"], "machine");
    assert_eq!(me_body["orgs"], serde_json::json!(["acme-robotics"]));
    assert!(me_body["email"].is_null());

    // GET /v1/devices also accepts the service-account bearer token cleanly.
    let dev_resp = http
        .get(format!("{addr}/v1/devices"))
        .bearer_auth(&sa_token)
        .send()
        .await
        .unwrap();
    assert_eq!(dev_resp.status(), 200);
    let dev_body: Value = dev_resp.json().await.unwrap();
    assert_eq!(dev_body["devices"], serde_json::json!([]));

    // 3. Human-only admin endpoints reject service-account callers with 403 Forbidden.
    let sa_create = http
        .post(format!("{addr}/v1/service-accounts"))
        .bearer_auth(&sa_token)
        .json(&serde_json::json!({ "name": "escalated" }))
        .send()
        .await
        .unwrap();
    assert_eq!(sa_create.status(), 403);
    let sa_list = http
        .get(format!("{addr}/v1/service-accounts"))
        .bearer_auth(&sa_token)
        .send()
        .await
        .unwrap();
    assert_eq!(sa_list.status(), 403);
    let sa_delete = http
        .delete(format!("{addr}/v1/service-accounts/{sa_id}"))
        .bearer_auth(&sa_token)
        .send()
        .await
        .unwrap();
    assert_eq!(sa_delete.status(), 403);

    // 4. Listing returns metadata without the plaintext token; Bob sees none of Alice's accounts.
    let alice_list: Value = http
        .get(format!("{addr}/v1/service-accounts"))
        .bearer_auth(&alice_session)
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(alice_list["service_accounts"].as_array().unwrap().len(), 1);
    assert!(alice_list["service_accounts"][0].get("token").is_none());
    assert!(alice_list["service_accounts"][0]
        .get("token_hash")
        .is_none());

    let bob_list: Value = http
        .get(format!("{addr}/v1/service-accounts"))
        .bearer_auth(&bob_session)
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(bob_list["service_accounts"].as_array().unwrap().len(), 0);
    let bob_delete = http
        .delete(format!("{addr}/v1/service-accounts/{sa_id}"))
        .bearer_auth(&bob_session)
        .send()
        .await
        .unwrap();
    assert_eq!(bob_delete.status(), 404);

    // 5. Expiry check: still valid at T+59s, rejected with 401 at T+60s.
    now.store(start_ns + 59 * SEC_NS, Ordering::SeqCst);
    assert_eq!(
        http.get(format!("{addr}/v1/me"))
            .bearer_auth(&sa_token)
            .send()
            .await
            .unwrap()
            .status(),
        200
    );
    now.store(start_ns + 60 * SEC_NS, Ordering::SeqCst);
    let expired_resp = http
        .get(format!("{addr}/v1/me"))
        .bearer_auth(&sa_token)
        .send()
        .await
        .unwrap();
    assert_eq!(expired_resp.status(), 401);
    let expired_body: Value = expired_resp.json().await.unwrap();
    assert!(expired_body["error_description"]
        .as_str()
        .unwrap()
        .contains("expired"));

    // 6. Revocation check: mint a non-expiring token, confirm 200, revoke, confirm immediate 401.
    let create2: Value = http
        .post(format!("{addr}/v1/service-accounts"))
        .bearer_auth(&alice_session)
        .json(&serde_json::json!({ "name": "ci-long-lived" }))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let sa2_id = create2["service_account_id"].as_str().unwrap().to_string();
    let sa2_token = create2["token"].as_str().unwrap().to_string();
    assert_eq!(
        http.get(format!("{addr}/v1/me"))
            .bearer_auth(&sa2_token)
            .send()
            .await
            .unwrap()
            .status(),
        200
    );
    let del_resp = http
        .delete(format!("{addr}/v1/service-accounts/{sa2_id}"))
        .bearer_auth(&alice_session)
        .send()
        .await
        .unwrap();
    assert_eq!(del_resp.status(), 200);
    let del_body: Value = del_resp.json().await.unwrap();
    assert!(del_body["revoked_at_ns"].as_u64().is_some());

    let revoked_me = http
        .get(format!("{addr}/v1/me"))
        .bearer_auth(&sa2_token)
        .send()
        .await
        .unwrap();
    assert_eq!(revoked_me.status(), 401);
    let revoked_body: Value = revoked_me.json().await.unwrap();
    assert!(revoked_body["error_description"]
        .as_str()
        .unwrap()
        .contains("revoked"));

    // 7. Unknown cer_sa_ token returns 401.
    let unknown = http
        .get(format!("{addr}/v1/me"))
        .bearer_auth("cer_sa_does_not_exist")
        .send()
        .await
        .unwrap();
    assert_eq!(unknown.status(), 401);

    // 8. Validation edge cases return 400.
    for bad_body in [
        serde_json::json!({ "name": "   " }),
        serde_json::json!({ "name": "x".repeat(200) }),
        serde_json::json!({ "name": "ok", "org_id": "  " }),
        serde_json::json!({ "name": "ok", "expires_in_secs": 0 }),
        serde_json::json!({ "name": "ok", "expires_in_secs": u64::MAX }),
    ] {
        let resp = http
            .post(format!("{addr}/v1/service-accounts"))
            .bearer_auth(&alice_session)
            .json(&bad_body)
            .send()
            .await
            .unwrap();
        assert_eq!(resp.status(), 400, "bad body {bad_body} must return 400");
    }
}
