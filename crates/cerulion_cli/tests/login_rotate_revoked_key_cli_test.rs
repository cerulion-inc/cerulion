// SPDX-License-Identifier: AGPL-3.0-only
//! Process-level tests for `cerulion login` revoked-device-key rotation.
//!
//! Spawns the built `cerulion` binary against a local mock account service and
//! asserts the actual process exit status:
//! - exit 0 on revoked-key rotation success
//! - non-zero exit on robot shared-key refusal
//! - non-zero exit on retry failure with rollback

use std::io::{Read as _, Write as _};
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// URL-safe base64 (no padding) of `[0x11u8; 32]`.
const MOCK_ACCOUNT_ID_B64: &str = "ERERERERERERERERERERERERERERERERERERERERERE";

struct SeededPaths {
    identity_dir: PathBuf,
    device_key: PathBuf,
    legacy_desk_key: PathBuf,
    team_dir: PathBuf,
    leaf: PathBuf,
    bundle: PathBuf,
    high_water: PathBuf,
    high_water_lock: PathBuf,
}

#[derive(Clone)]
struct MockReply {
    status: &'static str,
    body: String,
}

fn spawn_mock_account_service(
    device_replies: Vec<MockReply>,
) -> (String, Arc<Mutex<Vec<String>>>, std::thread::JoinHandle<()>) {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind mock listener");
    let port = listener.local_addr().unwrap().port();
    let base = format!("http://127.0.0.1:{port}");
    let seen_pubkeys = Arc::new(Mutex::new(Vec::new()));
    let seen_clone = Arc::clone(&seen_pubkeys);
    let account_b64 = MOCK_ACCOUNT_ID_B64.to_string();

    let handle = std::thread::spawn(move || {
        let mut replies = device_replies.into_iter();
        let mut done = false;
        while !done {
            let Ok((mut stream, _)) = listener.accept() else {
                break;
            };
            let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
            let mut raw = Vec::new();
            let mut buf = [0u8; 4096];
            let mut header_end = None;
            let mut content_len = 0usize;
            while let Ok(n) = stream.read(&mut buf) {
                if n == 0 {
                    break;
                }
                raw.extend_from_slice(&buf[..n]);
                if header_end.is_none() {
                    if let Some(pos) = raw.windows(4).position(|w| w == b"\r\n\r\n") {
                        header_end = Some(pos + 4);
                        let headers = String::from_utf8_lossy(&raw[..pos]);
                        for line in headers.lines() {
                            if let Some((k, v)) = line.split_once(':') {
                                if k.trim().eq_ignore_ascii_case("content-length") {
                                    content_len = v.trim().parse().unwrap_or(0);
                                }
                            }
                        }
                    }
                }
                if let Some(end) = header_end {
                    if raw.len() >= end + content_len {
                        break;
                    }
                }
            }
            let head_end = header_end.unwrap_or(raw.len());
            let head = String::from_utf8_lossy(&raw[..head_end]);
            let path = head
                .lines()
                .next()
                .unwrap_or("")
                .split_whitespace()
                .nth(1)
                .unwrap_or("");
            let body_bytes = &raw[head_end..raw.len().min(head_end + content_len)];

            let (status, resp_body) = match path {
                "/v1/auth/device/start" => (
                    "200 OK",
                    serde_json::json!({
                        "device_code": "dc-proc-1",
                        "user_code": "PROC-1234",
                        "verification_uri": format!("http://127.0.0.1:{port}/verify"),
                        "verification_uri_complete": format!("http://127.0.0.1:{port}/verify?code=PROC-1234"),
                        "expires_in": 60,
                        "interval": 0
                    })
                    .to_string(),
                ),
                "/v1/auth/device/poll" => (
                    "200 OK",
                    serde_json::json!({
                        "session_token": "sess-proc-1",
                        "refresh_token": "ref-proc-1",
                        "expires_in": 3600
                    })
                    .to_string(),
                ),
                "/v1/devices/challenge" => (
                    "200 OK",
                    serde_json::json!({
                        "challenge": "chal-proc-1",
                        "account_id": account_b64,
                        "expires_in": 300
                    })
                    .to_string(),
                ),
                "/v1/devices" => {
                    if let Ok(v) = serde_json::from_slice::<serde_json::Value>(body_bytes) {
                        if let Some(pk) = v.get("public_key").and_then(|p| p.as_str()) {
                            seen_clone.lock().unwrap().push(pk.to_string());
                        }
                    }
                    if let Some(next) = replies.next() {
                        (next.status, next.body)
                    } else {
                        (
                            "500 Internal Server Error",
                            r#"{"error":"unexpected","error_description":"unexpected /v1/devices call"}"#
                                .to_string(),
                        )
                    }
                }
                "/v1/me" => {
                    done = true;
                    (
                        "200 OK",
                        serde_json::json!({ "account_id": "acct-proc-1" }).to_string(),
                    )
                }
                "/__shutdown" => {
                    done = true;
                    ("200 OK", "{}".to_string())
                }
                _ => ("404 Not Found", "{}".to_string()),
            };

            let response = format!(
                "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp_body}",
                resp_body.len()
            );
            let _ = stream.write_all(response.as_bytes());
            let _ = stream.flush();
        }
    });

    (base, seen_pubkeys, handle)
}

fn shutdown_mock(base: &str, handle: std::thread::JoinHandle<()>) {
    let host_port = base.trim_start_matches("http://");
    if let Ok(mut s) = std::net::TcpStream::connect(host_port) {
        let _ = s
            .write_all(b"GET /__shutdown HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
    }
    let _ = handle.join();
}

fn write_secret(path: &Path, bytes: &[u8]) {
    std::fs::write(path, bytes).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt as _;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }
}

fn seed_home(home: &Path) -> (SeededPaths, [u8; 32]) {
    let old_seed = [0x42u8; 32];
    let identity_dir = home.join("identity");
    std::fs::create_dir_all(&identity_dir).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt as _;
        std::fs::set_permissions(&identity_dir, std::fs::Permissions::from_mode(0o700)).unwrap();
    }
    let device_key = identity_dir.join("device.key");
    let legacy_desk_key = home.join("desk.key");
    write_secret(&device_key, &old_seed);
    write_secret(&legacy_desk_key, &old_seed);

    let team_dir = identity_dir.join("acme");
    std::fs::create_dir_all(&team_dir).unwrap();
    let leaf = team_dir.join("leaf.der");
    let bundle = team_dir.join("bundle");
    let high_water = team_dir.join("high_water");
    let high_water_lock = team_dir.join("high_water.lock");
    std::fs::write(&leaf, b"old-leaf").unwrap();
    std::fs::write(&bundle, b"old-bundle").unwrap();
    std::fs::write(&high_water, b"old-high-water").unwrap();
    std::fs::write(&high_water_lock, b"").unwrap();

    (
        SeededPaths {
            identity_dir,
            device_key,
            legacy_desk_key,
            team_dir,
            leaf,
            bundle,
            high_water,
            high_water_lock,
        },
        old_seed,
    )
}

fn run_login_process(
    home: &Path,
    cwd: &Path,
    base: &str,
    state_root: Option<&Path>,
) -> std::process::Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    cmd.current_dir(cwd)
        .arg("login")
        .env("CERULION_HOME", home)
        .env("CERULION_ACCOUNT_SERVICE", base)
        .env("CERULION_TELEMETRY", "0")
        .env_remove("CERULION_TOKEN")
        .env_remove("CERULION_STATE_ROOT")
        .env_remove("CERULION_NETD_DEVICE_CERT")
        .env_remove("CERULION_NETD_DESK_KEY");
    if let Some(root) = state_root {
        cmd.env("CERULION_STATE_ROOT", root);
    }
    cmd.output().expect("spawn cerulion login")
}

#[test]
fn cerulion_login_rotates_revoked_key_and_exits_zero() {
    let home = tempfile::tempdir().unwrap();
    let cwd = tempfile::tempdir().unwrap();
    let (paths, old_seed) = seed_home(home.path());
    let (base, seen_pubkeys, handle) = spawn_mock_account_service(vec![
        MockReply {
            status: "409 Conflict",
            body: serde_json::json!({
                "error": "conflict",
                "error_description": "this device key is REVOKED and cannot obtain a new device cert"
            })
            .to_string(),
        },
        MockReply {
            status: "200 OK",
            body: serde_json::json!({
                "device_id": "dev-new",
                "device_cert": "cert-new",
                "intermediate": "inter-new",
                "account_id": "acct-proc-1"
            })
            .to_string(),
        },
    ]);

    let output = run_login_process(home.path(), cwd.path(), &base, None);
    shutdown_mock(&base, handle);

    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "cerulion login must exit 0 after rotating revoked key; stderr:\n{stderr}"
    );
    assert!(
        stderr.contains("Rotated revoked device key")
            && stderr.contains("cleared local team credentials"),
        "stderr must report rotation: {stderr}"
    );
    let seen = seen_pubkeys.lock().unwrap().clone();
    assert_eq!(seen.len(), 2);
    assert_ne!(seen[0], seen[1]);
    let new_seed = std::fs::read(&paths.device_key).unwrap();
    assert_ne!(new_seed.as_slice(), &old_seed);
    assert_eq!(std::fs::read(&paths.legacy_desk_key).unwrap(), new_seed);
    let new_seed_arr: [u8; 32] = new_seed
        .as_slice()
        .try_into()
        .expect("persisted device key must be 32 bytes");
    let expected_old_pk =
        base64url_no_pad(&cerulion_pairing::identity::MachineKey::from_seed(old_seed).public_key());
    let expected_new_pk = base64url_no_pad(
        &cerulion_pairing::identity::MachineKey::from_seed(new_seed_arr).public_key(),
    );
    assert_eq!(
        seen[0], expected_old_pk,
        "first registration must present the revoked key"
    );
    assert_eq!(
        seen[1], expected_new_pk,
        "retry registration must present the persisted rotated key"
    );
    assert!(!paths.identity_dir.join("device.key.bak").exists());
    assert!(!paths.identity_dir.join("device.key.rotation").exists());
    assert!(!paths
        .identity_dir
        .join("device.key.rotation.publishing")
        .exists());
    assert!(!paths.leaf.exists());
    assert!(!paths.bundle.exists());
    assert!(!paths.high_water.exists());
    assert!(paths.high_water_lock.exists());
    assert!(paths.team_dir.exists());
}

#[test]
fn cerulion_login_refuses_robot_shared_key_and_exits_nonzero() {
    let home = tempfile::tempdir().unwrap();
    let state_root = tempfile::tempdir().unwrap();
    let cwd = tempfile::tempdir().unwrap();
    let (paths, old_seed) = seed_home(home.path());
    std::fs::write(
        state_root.path().join("robot-registration.json"),
        serde_json::json!({
            "version": 1,
            "robot_id": "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff",
            "owner_account": "acct-proc-1",
            "device_key_file": paths.device_key,
            "root_set_postcard": "root",
            "intermediate_postcard": "inter",
            "device_cert_postcard": "cert",
            "owner_grant_postcard": "grant"
        })
        .to_string(),
    )
    .unwrap();

    let (base, seen_pubkeys, handle) = spawn_mock_account_service(vec![MockReply {
        status: "409 Conflict",
        body: serde_json::json!({
            "error": "conflict",
            "error_description": "this device key is REVOKED"
        })
        .to_string(),
    }]);

    let output = run_login_process(home.path(), cwd.path(), &base, Some(state_root.path()));
    shutdown_mock(&base, handle);

    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "cerulion login must exit non-zero on robot refusal; stderr:\n{stderr}"
    );
    assert!(
        stderr.contains("robot must be paired again"),
        "stderr must explain robot refusal: {stderr}"
    );
    assert_eq!(seen_pubkeys.lock().unwrap().len(), 1);
    assert_eq!(std::fs::read(&paths.device_key).unwrap(), old_seed);
    assert_eq!(std::fs::read(&paths.legacy_desk_key).unwrap(), old_seed);
    assert!(paths.leaf.exists());
}

#[test]
fn cerulion_login_rolls_back_on_retry_failure_and_exits_nonzero() {
    let home = tempfile::tempdir().unwrap();
    let cwd = tempfile::tempdir().unwrap();
    let (paths, old_seed) = seed_home(home.path());
    let (base, seen_pubkeys, handle) = spawn_mock_account_service(vec![
        MockReply {
            status: "409 Conflict",
            body: serde_json::json!({
                "error": "device_revoked",
                "error_description": "device key revoked"
            })
            .to_string(),
        },
        MockReply {
            status: "503 Service Unavailable",
            body: serde_json::json!({
                "error": "unavailable",
                "error_description": "backend down during retry"
            })
            .to_string(),
        },
    ]);

    let output = run_login_process(home.path(), cwd.path(), &base, None);
    shutdown_mock(&base, handle);

    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "cerulion login must exit non-zero on retry failure; stderr:\n{stderr}"
    );
    assert!(
        stderr.contains("restored the previous device key"),
        "stderr must report rollback: {stderr}"
    );
    assert_eq!(seen_pubkeys.lock().unwrap().len(), 2);
    assert_eq!(std::fs::read(&paths.device_key).unwrap(), old_seed);
    assert_eq!(std::fs::read(&paths.legacy_desk_key).unwrap(), old_seed);
    assert!(!paths.identity_dir.join("device.key.bak").exists());
    assert!(!paths.identity_dir.join("device.key.rotation").exists());
    assert!(!paths
        .identity_dir
        .join("device.key.rotation.publishing")
        .exists());
    assert_eq!(std::fs::read(&paths.leaf).unwrap(), b"old-leaf");
    assert_eq!(std::fs::read(&paths.bundle).unwrap(), b"old-bundle");
    assert_eq!(std::fs::read(&paths.high_water).unwrap(), b"old-high-water");
    assert!(paths.high_water_lock.exists());
}

fn base64url_no_pad(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    let mut out = String::with_capacity((input.len() * 4).div_ceil(3));
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = chunk.get(1).copied().unwrap_or(0) as u32;
        let b2 = chunk.get(2).copied().unwrap_or(0) as u32;
        let triple = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((triple >> 18) & 0x3f) as usize] as char);
        out.push(TABLE[((triple >> 12) & 0x3f) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((triple >> 6) & 0x3f) as usize] as char);
        }
        if chunk.len() > 2 {
            out.push(TABLE[(triple & 0x3f) as usize] as char);
        }
    }
    out
}

#[test]
fn r10_login_unsupported_registration_finishes_replaced_rotation_left_by_crash() {
    let home = tempfile::tempdir().unwrap();
    let cwd = tempfile::tempdir().unwrap();
    let (paths, old_seed) = seed_home(home.path());
    // A crash after login replaced the key: journal says replaced, backup kept.
    let new_seed = [0x43u8; 32];
    write_secret(&paths.device_key, &new_seed);
    write_secret(&paths.legacy_desk_key, &new_seed);
    write_secret(&paths.identity_dir.join("device.key.bak"), &old_seed);
    std::fs::write(
        paths.identity_dir.join("device.key.rotation"),
        b"replaced\n",
    )
    .unwrap();

    let (base, _seen, handle) = spawn_mock_account_service(vec![MockReply {
        status: "404 Not Found",
        body: r#"{"error":"not_found"}"#.to_string(),
    }]);
    let output = run_login_process(home.path(), cwd.path(), &base, None);
    shutdown_mock(&base, handle);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "login against a service without device registration must succeed; stderr:\n{stderr}"
    );
    r12_assert_rotation_finalized(&paths, &stderr);
}

fn r11_spawn_mock(
    device_replies: Vec<MockReply>,
    inject: Option<Box<dyn FnOnce() + Send>>,
) -> (
    String,
    std::sync::Arc<std::sync::Mutex<Vec<String>>>,
    std::thread::JoinHandle<()>,
) {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind mock listener");
    let port = listener.local_addr().unwrap().port();
    let base = format!("http://127.0.0.1:{port}");
    let seen_pubkeys = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let seen_clone = std::sync::Arc::clone(&seen_pubkeys);
    let account_b64 = MOCK_ACCOUNT_ID_B64.to_string();
    let handle = std::thread::spawn(move || {
        let mut replies = device_replies.into_iter();
        let mut inject = inject;
        let mut done = false;
        while !done {
            let Ok((mut stream, _)) = listener.accept() else {
                break;
            };
            let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
            let mut raw = Vec::new();
            let mut buf = [0u8; 4096];
            let mut header_end = None;
            let mut content_len = 0usize;
            while let Ok(n) = stream.read(&mut buf) {
                if n == 0 {
                    break;
                }
                raw.extend_from_slice(&buf[..n]);
                if header_end.is_none() {
                    if let Some(pos) = raw.windows(4).position(|w| w == b"\r\n\r\n") {
                        header_end = Some(pos + 4);
                        let headers = String::from_utf8_lossy(&raw[..pos]);
                        for line in headers.lines() {
                            if let Some((k, v)) = line.split_once(':') {
                                if k.trim().eq_ignore_ascii_case("content-length") {
                                    content_len = v.trim().parse().unwrap_or(0);
                                }
                            }
                        }
                    }
                }
                if let Some(end) = header_end {
                    if raw.len() >= end + content_len {
                        break;
                    }
                }
            }
            let head_end = header_end.unwrap_or(raw.len());
            let head = String::from_utf8_lossy(&raw[..head_end]);
            let body_bytes = &raw[head_end..raw.len().min(head_end + content_len)];
            let path = head
                .lines()
                .next()
                .unwrap_or("")
                .split_whitespace()
                .nth(1)
                .unwrap_or("")
                .to_string();
            let (status, resp_body) = match path.as_str() {
                "/v1/auth/device/start" => (
                    "200 OK",
                    serde_json::json!({
                        "device_code": "dc-proc-1",
                        "user_code": "PROC-1234",
                        "verification_uri": format!("http://127.0.0.1:{port}/verify"),
                        "verification_uri_complete": format!("http://127.0.0.1:{port}/verify?code=PROC-1234"),
                        "expires_in": 60,
                        "interval": 0
                    })
                    .to_string(),
                ),
                "/v1/auth/device/poll" => (
                    "200 OK",
                    serde_json::json!({
                        "session_token": "sess-proc-1",
                        "refresh_token": "ref-proc-1",
                        "expires_in": 3600
                    })
                    .to_string(),
                ),
                "/v1/devices/challenge" => (
                    "200 OK",
                    serde_json::json!({
                        "challenge": "chal-proc-1",
                        "account_id": account_b64,
                        "expires_in": 300
                    })
                    .to_string(),
                ),
                "/v1/devices" => {
                    if let Ok(v) = serde_json::from_slice::<serde_json::Value>(body_bytes) {
                        if let Some(pk) = v.get("public_key").and_then(|p| p.as_str()) {
                            seen_clone.lock().unwrap().push(pk.to_string());
                        }
                    }
                    if let Some(f) = inject.take() {
                        f();
                    }
                    if let Some(next) = replies.next() {
                        (next.status, next.body)
                    } else {
                        ("500 Internal Server Error", r#"{"error":"unexpected"}"#.to_string())
                    }
                }
                "/v1/me" => {
                    done = true;
                    (
                        "200 OK",
                        serde_json::json!({ "account_id": "acct-proc-1" }).to_string(),
                    )
                }
                "/__shutdown" => {
                    done = true;
                    ("200 OK", "{}".to_string())
                }
                _ => ("404 Not Found", "{}".to_string()),
            };
            let response = format!(
                "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{resp_body}",
                resp_body.len()
            );
            let _ = stream.write_all(response.as_bytes());
            let _ = stream.flush();
        }
    });
    (base, seen_pubkeys, handle)
}

fn r11_not_found() -> MockReply {
    MockReply {
        status: "404 Not Found",
        body: r#"{"error":"not_found"}"#.to_string(),
    }
}

#[test]
fn r11_login_unsupported_does_not_drop_prepared_rotation_injected_mid_registration() {
    let home = tempfile::tempdir().unwrap();
    let cwd = tempfile::tempdir().unwrap();
    let (paths, old_seed) = seed_home(home.path());
    let new_seed = [0x43u8; 32];
    let id = paths.identity_dir.clone();
    let device_key = paths.device_key.clone();
    let inject: Box<dyn FnOnce() + Send> = Box::new(move || {
        // A peer login crashed mid-begin: backup old, journal prepared,
        // canonical new, legacy still old.
        write_secret(&id.join("device.key.bak"), &old_seed);
        std::fs::write(id.join("device.key.rotation"), b"prepared\n").unwrap();
        write_secret(&device_key, &new_seed);
    });
    let (base, _seen, handle) = r11_spawn_mock(vec![r11_not_found()], Some(inject));
    let output = run_login_process(home.path(), cwd.path(), &base, None);
    shutdown_mock(&base, handle);
    let stderr = String::from_utf8_lossy(&output.stderr);
    let canonical = std::fs::read(&paths.device_key).unwrap();
    let legacy = std::fs::read(&paths.legacy_desk_key).unwrap();
    let journal = paths.identity_dir.join("device.key.rotation");
    assert_eq!(
        canonical, legacy,
        "device.key and desk.key disagree after login (exit {:?}); journal exists: {}; stderr:\n{stderr}",
        output.status.code(),
        journal.exists()
    );
    assert!(
        canonical.as_slice() == old_seed || journal.exists(),
        "prepared rotation was dropped without restoring the old key"
    );
    if journal.exists() {
        assert!(
            paths.identity_dir.join("device.key.bak").exists(),
            "a pending rotation must retain its backup"
        );
    }
    let (base, _seen, handle) = r11_spawn_mock(vec![r11_not_found()], None);
    let again = run_login_process(home.path(), cwd.path(), &base, None);
    shutdown_mock(&base, handle);
    assert_eq!(
        again.status.code(),
        Some(0),
        "next login failed: {}",
        String::from_utf8_lossy(&again.stderr)
    );
}

#[test]
fn r11_login_revoked_peer_rotation_unsupported_retry_settles_pending_rotation() {
    let home = tempfile::tempdir().unwrap();
    let cwd = tempfile::tempdir().unwrap();
    let (paths, old_seed) = seed_home(home.path());
    let new_seed = [0x43u8; 32];
    let id = paths.identity_dir.clone();
    let device_key = paths.device_key.clone();
    let legacy = paths.legacy_desk_key.clone();
    let inject: Box<dyn FnOnce() + Send> = Box::new(move || {
        // A peer login rotated the revoked key and crashed after replacing it.
        write_secret(&id.join("device.key.bak"), &old_seed);
        std::fs::write(id.join("device.key.rotation"), b"replaced\n").unwrap();
        write_secret(&device_key, &new_seed);
        write_secret(&legacy, &new_seed);
    });
    let (base, seen_pubkeys, handle) = r11_spawn_mock(
        vec![
            MockReply {
                status: "409 Conflict",
                body: serde_json::json!({
                    "error": "conflict",
                    "error_description": "this device key is REVOKED and cannot obtain a new device cert"
                })
                .to_string(),
            },
            r11_not_found(),
        ],
        Some(inject),
    );
    let output = run_login_process(home.path(), cwd.path(), &base, None);
    shutdown_mock(&base, handle);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "login must succeed; stderr:\n{stderr}"
    );
    let seen = seen_pubkeys.lock().unwrap().clone();
    assert_eq!(
        seen.len(),
        2,
        "expected initial attempt plus peer-rotation retry"
    );
    let expected_old_pk =
        base64url_no_pad(&cerulion_pairing::identity::MachineKey::from_seed(old_seed).public_key());
    let expected_new_pk =
        base64url_no_pad(&cerulion_pairing::identity::MachineKey::from_seed(new_seed).public_key());
    assert_eq!(
        seen[0], expected_old_pk,
        "first registration must present the revoked key"
    );
    assert_eq!(
        seen[1], expected_new_pk,
        "peer-rotation retry must present the peer's rotated key"
    );
    r12_assert_rotation_finalized(&paths, &stderr);
}

/// A finished replaced rotation leaves no journal, backup or publishing marker,
/// keeps the new key on both names, and clears the team credentials tied to
/// the old key.
fn r12_assert_rotation_finalized(paths: &SeededPaths, stderr: &str) {
    for name in [
        "device.key.rotation",
        "device.key.bak",
        "device.key.rotation.publishing",
    ] {
        assert!(
            !paths.identity_dir.join(name).exists(),
            "{name} must be gone after the rotation is finished; stderr:\n{stderr}"
        );
    }
    let canonical = std::fs::read(&paths.device_key).unwrap();
    assert_eq!(
        canonical, [0x43u8; 32],
        "the replaced key must stay in place"
    );
    assert_eq!(std::fs::read(&paths.legacy_desk_key).unwrap(), canonical);
    assert!(!paths.leaf.exists(), "team leaf must be cleared");
    assert!(!paths.bundle.exists(), "team bundle must be cleared");
    assert!(
        !paths.high_water.exists(),
        "team high_water must be cleared"
    );
}
