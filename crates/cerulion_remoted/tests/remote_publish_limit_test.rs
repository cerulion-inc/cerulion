// SPDX-License-Identifier: AGPL-3.0-only
//! Loopback ops-plane integration tests for the 500 ms remote publish limit,
//! connection-close cancellation, and half-closed stream safety.

use std::future::Future;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerud::client::OpsClient;
use cerud::lease::ControlLease;
use cerulion_core::TransportManager;
use cerulion_link::{
    alpn, build_endpoint, dial, direct_addr, open_frame_stream, Endpoint, EndpointAddr,
    EndpointConfig, EndpointId, QuicOpsStream, RelayConfig,
};
use cerulion_pairing::format::{AccountId, PrincipalKind, PublicKey, RobotId, RootSet};
use cerulion_pairing::verify::TrustStore;
use cerulion_remoted::pairing_verbs::SharedCodePairSessions;
use cerulion_remoted::{
    handle_accepted_planes, OpsServing, PairingAuthorizer, RemotedClock, SharedTrust,
};
use ed25519_dalek::SigningKey;
use serde_json::json;
use serial_test::serial;

const STEP_TIMEOUT: Duration = Duration::from_secs(20);
const T_NOW: u64 = 1_000_000_000_000;
const ROBOT_ID: RobotId = RobotId([0x41; 32]);
const OWNER: AccountId = AccountId([0x42; 32]);
const CHASSIS: [u8; 32] = [0x43; 32];
const MAC_KEY: &[u8] = b"remote-publish-limit-test-mac-key";

async fn bounded<F: Future>(what: &str, fut: F) -> F::Output {
    tokio::time::timeout(STEP_TIMEOUT, fut)
        .await
        .unwrap_or_else(|_| panic!("timed out after {STEP_TIMEOUT:?}: {what}"))
}

async fn disabled_endpoint(secret: [u8; 32]) -> Endpoint {
    bounded(
        "bind endpoint",
        build_endpoint(EndpointConfig::new(secret).with_relay(RelayConfig::Disabled)),
    )
    .await
    .expect("endpoint binds")
}

fn loopback_addr(id: EndpointId, bound: &[SocketAddr]) -> EndpointAddr {
    let addrs = bound.iter().map(|a| {
        if a.ip().is_unspecified() {
            match a {
                SocketAddr::V4(v4) => SocketAddr::from((Ipv4Addr::LOCALHOST, v4.port())),
                SocketAddr::V6(v6) => SocketAddr::from((Ipv6Addr::LOCALHOST, v6.port())),
            }
        } else {
            *a
        }
    });
    direct_addr(id, addrs)
}

fn sk(seed: u8) -> SigningKey {
    SigningKey::from_bytes(&[seed; 32])
}

fn pk(k: &SigningKey) -> PublicKey {
    PublicKey(k.verifying_key().to_bytes())
}

fn build_ops_robot(
    dir: &Path,
    robot_key: [u8; 32],
    desk_key: [u8; 32],
) -> (Arc<PairingAuthorizer>, Arc<OpsServing>) {
    let store_path = dir.join("trust_store");
    let index_path = dir.join("device_index.json");
    let receipt_path = dir.join("receipts.log");
    let root_set = RootSet::new(vec![pk(&sk(1))], 1).unwrap();
    let mut store =
        TrustStore::provision(ROBOT_ID, PublicKey(robot_key), root_set, &CHASSIS, T_NOW)
            .unwrap()
            .with_path(&store_path);
    store
        .claim(OWNER, &CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();
    store.save(MAC_KEY).unwrap();

    let mut index = cerulion_remoted::DeviceAccountIndex::new().with_path(&index_path);
    index.bind(PublicKey(desk_key), OWNER);
    index.save(MAC_KEY).unwrap();

    let shared = SharedTrust::new(store, index, MAC_KEY.to_vec());
    let lease = Arc::new(Mutex::new(ControlLease::with_default_window()));
    let sessions = SharedCodePairSessions::new();
    let clock = RemotedClock::fixed(T_NOW);
    let classify = Arc::new(PairingAuthorizer::from_shared(shared.clone()));
    let ops = Arc::new(
        OpsServing::new(
            shared,
            lease,
            sessions,
            clock,
            &receipt_path,
            dir.to_path_buf(),
            "cerulion-remoted-test",
        )
        .expect("ops serving builds"),
    );
    (classify, ops)
}

async fn serve_ops_until(
    endpoint: &Endpoint,
    classify: Arc<PairingAuthorizer>,
    ops: Arc<OpsServing>,
    mut stop: tokio::sync::oneshot::Receiver<()>,
) {
    let mut tasks = tokio::task::JoinSet::new();
    loop {
        tokio::select! {
            _ = &mut stop => break,
            res = cerulion_link::accept_one(endpoint) => match res {
                Ok(Some(accepted)) => {
                    let classify = Arc::clone(&classify);
                    let ops = Arc::clone(&ops);
                    tasks.spawn(async move {
                        handle_accepted_planes(accepted, classify, Some(ops), None, None).await;
                    });
                }
                Ok(None) => break,
                Err(_) => break,
            }
        }
    }
    while tasks.join_next().await.is_some() {}
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn remote_publish_connection_close_during_wait_publishes_zero_frames() {
    let dir = tempfile::tempdir().unwrap();
    let robot_ep = disabled_endpoint([0x51; 32]).await;
    let desk_ep = disabled_endpoint([0x52; 32]).await;
    let (classify, ops) = build_ops_robot(
        dir.path(),
        *robot_ep.id().as_bytes(),
        *desk_ep.id().as_bytes(),
    );
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());

    let (stop_tx, stop_rx) = tokio::sync::oneshot::channel();
    let serve_ep = robot_ep.clone();
    let server = tokio::spawn(async move {
        serve_ops_until(&serve_ep, classify, ops, stop_rx).await;
    });

    let topic = format!("/remote_limit/close_in_wait_{}", std::process::id());
    let conn = bounded("dial ops", dial(&desk_ep, robot_addr, alpn::OPS))
        .await
        .expect("dial ok");
    let (send, recv) = bounded("open bi", open_frame_stream(&conn))
        .await
        .expect("open bi ok");

    let req_topic = topic.clone();
    let client_task = tokio::task::spawn_blocking(move || {
        let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
        let _ = client.call(
            "topic-publish",
            json!({
                "topic": req_topic,
                "type": "std_msgs/String",
                "message": {"data": "should-not-publish"},
                "times": 1,
                "wait_subscribers_s": 5.0,
            }),
        );
    });

    // Give the request time to enter the subscriber wait, then close the client connection.
    tokio::time::sleep(Duration::from_millis(200)).await;
    conn.close(0u32.into(), b"client closed during wait");
    drop(conn);
    desk_ep.close().await;

    // Wait briefly for the robot to observe connection close, then attach a subscriber
    // and ensure zero frames arrive.
    tokio::time::sleep(Duration::from_millis(200)).await;
    let transport = TransportManager::get_or_init().expect("process transport");
    let sub = transport.create_subscriber(&topic).expect("create sub");
    let count = Arc::new(AtomicUsize::new(0));
    let deadline = Instant::now() + Duration::from_millis(600);
    while Instant::now() < deadline {
        let _ = sub.try_receive(|_| {
            count.fetch_add(1, Ordering::Relaxed);
        });
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    let _ = stop_tx.send(());
    let _ = bounded("server stop", server).await;
    let _ = bounded("client stop", client_task).await;
    robot_ep.close().await;

    assert_eq!(
        count.load(Ordering::Relaxed),
        0,
        "closing the client connection during subscriber wait must publish zero frames"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn remote_publish_connection_close_mid_publish_stops_before_completion() {
    let dir = tempfile::tempdir().unwrap();
    let robot_ep = disabled_endpoint([0x53; 32]).await;
    let desk_ep = disabled_endpoint([0x54; 32]).await;
    let (classify, ops) = build_ops_robot(
        dir.path(),
        *robot_ep.id().as_bytes(),
        *desk_ep.id().as_bytes(),
    );
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());

    let (stop_tx, stop_rx) = tokio::sync::oneshot::channel();
    let serve_ep = robot_ep.clone();
    let server = tokio::spawn(async move {
        serve_ops_until(&serve_ep, classify, ops, stop_rx).await;
    });

    let topic = format!("/remote_limit/close_mid_pub_{}", std::process::id());
    let transport = TransportManager::get_or_init().expect("process transport");
    let sub = transport.create_subscriber(&topic).expect("create sub");

    let conn = bounded("dial ops", dial(&desk_ep, robot_addr, alpn::OPS))
        .await
        .expect("dial ok");
    let (send, recv) = bounded("open bi", open_frame_stream(&conn))
        .await
        .expect("open bi ok");

    let req_topic = topic.clone();
    let client_task = tokio::task::spawn_blocking(move || {
        let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
        let _ = client.call(
            "topic-publish",
            json!({
                "topic": req_topic,
                "type": "std_msgs/String",
                "message": {"data": "tick"},
                "times": 6,
                "rate_hz": 10.0,
                "wait_subscribers_s": 5.0,
            }),
        );
    });

    // Wait for the first frame to arrive, then immediately close the connection.
    let mut received = 0usize;
    let mut arrivals: Vec<Instant> = Vec::new();
    let wait_first = Instant::now() + Duration::from_secs(5);
    while received == 0 && Instant::now() < wait_first {
        let _ = sub.try_receive(|_| {
            received += 1;
            arrivals.push(Instant::now());
        });
        if received == 0 {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }
    assert!(received >= 1, "expected at least one initial frame");

    let closed_at = Instant::now();
    conn.close(0u32.into(), b"client closed mid-publish");
    drop(conn);
    desk_ep.close().await;

    // Drain through the rest of the 500 ms window + margin.
    let drain_until = Instant::now() + Duration::from_millis(800);
    while Instant::now() < drain_until {
        let _ = sub.try_receive(|_| {
            received += 1;
            arrivals.push(Instant::now());
        });
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let after_close: Vec<f64> = arrivals
        .iter()
        .filter(|t| **t >= closed_at)
        .map(|t| t.duration_since(closed_at).as_secs_f64() * 1000.0)
        .collect();
    println!(
        "disconnect_mid_publish: frames={received} frames_after_close={} last_frame_after_close_ms={:.2}",
        after_close.len(),
        after_close.last().copied().unwrap_or(0.0)
    );

    let _ = stop_tx.send(());
    let _ = bounded("server stop", server).await;
    let _ = bounded("client stop", client_task).await;
    robot_ep.close().await;

    assert!(
        received < 6,
        "closing the connection after frame 1 should stop before all 6 frames (got {received})"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn remote_publish_half_closed_stream_does_not_cancel_healthy_publish() {
    let dir = tempfile::tempdir().unwrap();
    let robot_ep = disabled_endpoint([0x55; 32]).await;
    let desk_ep = disabled_endpoint([0x56; 32]).await;
    let (classify, ops) = build_ops_robot(
        dir.path(),
        *robot_ep.id().as_bytes(),
        *desk_ep.id().as_bytes(),
    );
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());

    let (stop_tx, stop_rx) = tokio::sync::oneshot::channel();
    let serve_ep = robot_ep.clone();
    let server = tokio::spawn(async move {
        serve_ops_until(&serve_ep, classify, ops, stop_rx).await;
    });

    let topic = format!("/remote_limit/half_close_{}", std::process::id());
    let conn = bounded("dial ops", dial(&desk_ep, robot_addr, alpn::OPS))
        .await
        .expect("dial ok");
    let (mut send, mut recv) = bounded("open bi", open_frame_stream(&conn))
        .await
        .expect("open bi ok");

    // 1. Handshake over raw BE-u32 cerud frames.
    let hello = cerud::protocol::encode(&cerud::protocol::Hello::current()).unwrap();
    send.write_all(&(hello.len() as u32).to_be_bytes())
        .await
        .unwrap();
    send.write_all(&hello).await.unwrap();
    let mut len_buf = [0u8; 4];
    recv.read_exact(&mut len_buf).await.unwrap();
    let mut ack_buf = vec![0u8; u32::from_be_bytes(len_buf) as usize];
    recv.read_exact(&mut ack_buf).await.unwrap();

    // 2. Send topic-publish (3 frames at 10 Hz = 200 ms) and half-close the send side.
    let req = cerud::protocol::Request {
        id: 1,
        verb: "topic-publish".to_string(),
        args: json!({
            "topic": topic,
            "type": "std_msgs/String",
            "message": {"data": "half-close-ok"},
            "times": 3,
            "rate_hz": 10.0,
            "wait_subscribers_s": 0.0,
        }),
    };
    let req_bytes = cerud::protocol::encode(&req).unwrap();
    send.write_all(&(req_bytes.len() as u32).to_be_bytes())
        .await
        .unwrap();
    send.write_all(&req_bytes).await.unwrap();
    send.finish().unwrap();

    // 3. The QUIC connection is still open, so the robot completes the publish and replies.
    recv.read_exact(&mut len_buf).await.unwrap();
    let mut resp_buf = vec![0u8; u32::from_be_bytes(len_buf) as usize];
    recv.read_exact(&mut resp_buf).await.unwrap();
    let resp: cerud::protocol::Response = cerud::protocol::decode(&resp_buf).unwrap();

    conn.close(0u32.into(), b"done");
    drop(conn);
    desk_ep.close().await;
    let _ = stop_tx.send(());
    let _ = bounded("server stop", server).await;
    robot_ep.close().await;

    match resp {
        cerud::protocol::Response::Ok { result, .. } => {
            assert_eq!(
                result["frames"], 3,
                "half-closed stream must still publish all 3 frames"
            );
        }
        other => panic!("expected Response::Ok on half-closed stream, got {other:?}"),
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn remote_publish_liveness_probe_succeeds_over_loopback_quic_after_wait() {
    let dir = tempfile::tempdir().unwrap();
    let robot_ep = disabled_endpoint([0x57; 32]).await;
    let desk_ep = disabled_endpoint([0x58; 32]).await;
    let (classify, ops) = build_ops_robot(
        dir.path(),
        *robot_ep.id().as_bytes(),
        *desk_ep.id().as_bytes(),
    );
    let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());

    let (stop_tx, stop_rx) = tokio::sync::oneshot::channel();
    let serve_ep = robot_ep.clone();
    let server = tokio::spawn(async move {
        serve_ops_until(&serve_ep, classify, ops, stop_rx).await;
    });

    let topic = format!("/remote_limit/liveness_after_wait_{}", std::process::id());
    let conn = bounded("dial ops", dial(&desk_ep, robot_addr, alpn::OPS))
        .await
        .expect("dial ok");
    let (send, recv) = bounded("open bi", open_frame_stream(&conn))
        .await
        .expect("open bi ok");

    // Client never calls accept_uni(): tests that the peer's QUIC stack still
    // acknowledges the robot's 1-byte uni liveness probe after the 200 ms wait.
    let req_topic = topic.clone();
    let client_task = tokio::task::spawn_blocking(move || {
        let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
        client.call(
            "topic-publish",
            json!({
                "topic": req_topic,
                "type": "std_msgs/String",
                "message": {"data": "after-wait"},
                "times": 1,
                "wait_subscribers_s": 0.2,
            }),
        )
    });

    let reply = bounded("client call", client_task)
        .await
        .expect("client task joined")
        .expect("healthy client must pass liveness probe after 200 ms wait");

    conn.close(0u32.into(), b"done");
    drop(conn);
    desk_ep.close().await;
    let _ = stop_tx.send(());
    let _ = bounded("server stop", server).await;
    robot_ep.close().await;

    assert_eq!(reply["frames"], 1);
}
