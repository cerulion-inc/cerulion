// SPDX-License-Identifier: AGPL-3.0-only
//! Daemon post-stop command refusal tests: once `BoundPlane::serve()` receives
//! a stop signal, in-flight repeating `topic-publish` loops abort immediately
//! with zero post-stop messages, new `topic-publish` and `service-call`
//! requests on already-open connections are refused immediately, and
//! `engage-estop` continues to work during teardown.

mod common;

use std::collections::HashMap;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerud::client::OpsClient;
use cerulion_core::TransportManager;
use cerulion_link::{
    alpn, dial, open_frame_stream, Endpoint, EndpointAddr, QuicOpsStream, RelayConfig,
};
use cerulion_netd::iroh_plane::IrohMirrorPlane;
use cerulion_netd::wan::{WanRegistry, WanRobot};
use cerulion_netd::{MirrorPlane, TopicKey};
use cerulion_pairing::format::{PrincipalKind, PublicKey, RootSet};
use cerulion_pairing::verify::TrustStore;
use cerulion_remoted::{DeviceAccountIndex, KeyProvider, RemotedConfig, RemotedError};
use common::{
    bounded, disabled_endpoint, loopback_addr, pk, sk, CHASSIS, MAC_KEY, OWNER, ROBOT_ID, T_NOW,
};
use serial_test::serial;
use tokio::sync::oneshot;

const ROBOT_SEED_OUTBOUND: u8 = 181;
const DESK_SEED_OUTBOUND: u8 = 182;
const STALLER_SEED_OUTBOUND: u8 = 183;

const ROBOT_SEED_CLOSE: u8 = 184;
const DESK_SEED_CLOSE: u8 = 185;
const DARK_PEER_SEED: u8 = 186;

struct MemoryKeys {
    seed: u8,
}

impl KeyProvider for MemoryKeys {
    fn device_key(&self) -> Result<[u8; 32], RemotedError> {
        Ok([self.seed; 32])
    }

    fn store_mac_key(&self, _required: bool) -> Result<Vec<u8>, RemotedError> {
        Ok(MAC_KEY.to_vec())
    }
}

fn public(seed: u8) -> PublicKey {
    pk(&sk(seed))
}

fn provision(root: &Path, robot: PublicKey, desk: PublicKey) {
    let remoted = root.join("remoted");
    std::fs::create_dir_all(&remoted).unwrap();
    let mut store = TrustStore::provision(
        ROBOT_ID,
        robot,
        RootSet::new(vec![pk(&sk(1))], 1).unwrap(),
        CHASSIS,
        0,
    )
    .unwrap()
    .with_path(remoted.join("trust_store"));
    store
        .claim(OWNER, CHASSIS, PrincipalKind::Human, T_NOW)
        .unwrap();
    store.save(MAC_KEY).unwrap();
    let mut index = DeviceAccountIndex::new().with_path(remoted.join("device_index.json"));
    index.bind(desk, OWNER);
    index.save(MAC_KEY).unwrap();
}

struct TopicObserver {
    stamps: Arc<Mutex<Vec<Instant>>>,
    stop: Arc<AtomicBool>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl TopicObserver {
    fn start(manager: &Arc<TransportManager>, topic: &str) -> Self {
        let subscriber = manager.create_subscriber(topic).expect("create_subscriber");
        let stamps = Arc::new(Mutex::new(Vec::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let stamps_bg = Arc::clone(&stamps);
        let stop_bg = Arc::clone(&stop);
        let handle = std::thread::spawn(move || {
            while !stop_bg.load(Ordering::Relaxed) {
                let mut got = 0usize;
                let _ = subscriber.try_receive(|_| {
                    stamps_bg.lock().unwrap().push(Instant::now());
                    got += 1;
                });
                if got == 0 {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
            // Drain any remaining buffered messages before exiting.
            let _ = subscriber.try_receive(|_| {
                stamps_bg.lock().unwrap().push(Instant::now());
            });
        });
        Self {
            stamps,
            stop,
            handle: Some(handle),
        }
    }

    fn count(&self) -> usize {
        self.stamps.lock().unwrap().len()
    }

    fn finish(mut self) -> Vec<Instant> {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
        self.stamps.lock().unwrap().clone()
    }
}

async fn open_ops_client(
    endpoint: &Endpoint,
    addr: EndpointAddr,
) -> (cerulion_link::Connection, OpsClient<QuicOpsStream>) {
    let conn = bounded("dial ops", dial(endpoint, addr, alpn::OPS))
        .await
        .expect("ops dial succeeds");
    let (send, recv) = bounded("open ops bidi", open_frame_stream(&conn))
        .await
        .expect("open ops bidi stream");
    let stream = QuicOpsStream::new(send, recv);
    let client = tokio::task::spawn_blocking(move || OpsClient::connect_current(stream))
        .await
        .unwrap()
        .expect("OpsClient::connect_current succeeds");
    (conn, client)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_stop_during_outbound_wait_stops_commands_and_keeps_estop_working() {
    let manager = TransportManager::get_or_init().expect("process transport");
    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_OUTBOUND),
        public(DESK_SEED_OUTBOUND),
    );
    let config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    let outbound_sock = config.store_file.parent().unwrap().join("outbound.sock");

    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_OUTBOUND,
        }),
    )
    .await
    .expect("daemon plane binds");
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    // Wait for OutboundServer to bind outbound.sock.
    let wait_sock_deadline = Instant::now() + Duration::from_secs(5);
    while !outbound_sock.exists() && Instant::now() < wait_sock_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(outbound_sock.exists(), "outbound.sock must exist");

    // Start a peer that accepts one outbound wire connection and stalls so
    // `drop(outbound)` waits ~15 s before `endpoint.close()`.
    let stalled = disabled_endpoint([STALLER_SEED_OUTBOUND; 32]).await;
    let stalled_id = stalled.id();
    let stalled_addrs: Vec<_> = stalled
        .bound_sockets()
        .iter()
        .map(|addr| match addr {
            std::net::SocketAddr::V4(v4) if v4.ip().is_unspecified() => {
                std::net::SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, v4.port()))
            }
            std::net::SocketAddr::V6(v6) if v6.ip().is_unspecified() => {
                std::net::SocketAddr::from((std::net::Ipv6Addr::LOCALHOST, v6.port()))
            }
            other => *other,
        })
        .collect();
    let (accepted_tx, accepted_rx) = oneshot::channel::<()>();
    let (staller_stop_tx, mut staller_stop_rx) = oneshot::channel::<()>();
    let staller_task = tokio::spawn(async move {
        let mut held = Vec::new();
        let mut tx = Some(accepted_tx);
        loop {
            tokio::select! {
                _ = &mut staller_stop_rx => break,
                accepted = cerulion_link::accept_one(&stalled) => {
                    let Some(accepted) = accepted.unwrap() else { break; };
                    held.push(accepted.connection);
                    if let Some(tx) = tx.take() {
                        let _ = tx.send(());
                    }
                }
            }
        }
        stalled.close().await;
    });

    let outbound_plane = IrohMirrorPlane::new_shared(
        Arc::clone(&manager),
        Arc::new(WanRegistry::new(
            HashMap::from([(
                "stalled".into(),
                WanRobot {
                    eid: stalled_id,
                    direct_addrs: stalled_addrs,
                },
            )]),
            [ROBOT_SEED_OUTBOUND; 32],
            RelayConfig::Disabled,
        )),
        outbound_sock.clone(),
    )
    .expect("IrohMirrorPlane::new_shared");
    let outbound_worker = std::thread::spawn(move || {
        outbound_plane.ensure_mirror(&TopicKey::new("stalled", "/daemon_stop_stall"), 7)
    });
    bounded("outbound dial accepted", accepted_rx)
        .await
        .expect("outbound peer accepted");

    let repeat_topic = "/daemon_stop/daemon_outbound_repeat";
    let new_topic = "/daemon_stop/daemon_outbound_new";
    let repeat_obs = TopicObserver::start(&manager, repeat_topic);
    let new_obs = TopicObserver::start(&manager, new_topic);

    let desk = disabled_endpoint([DESK_SEED_OUTBOUND; 32]).await;
    let (_conn_repeat, mut client_repeat) = open_ops_client(&desk, robot_addr.clone()).await;
    let (_conn_new, mut client_new) = open_ops_client(&desk, robot_addr.clone()).await;

    // Launch an in-flight repeating topic-publish (20 Hz x 400 = 20 s).
    let repeat_handle = std::thread::spawn(move || {
        client_repeat.call(
            "topic-publish",
            serde_json::json!({
                "topic": repeat_topic,
                "type": "std_msgs/msg/String",
                "message": "{\"data\": \"repeating\"}",
                "times": 400,
                "rate_hz": 20.0,
                "wait_subscribers_s": 0.0,
            }),
        )
    });

    // Wait until at least 3 pre-stop messages have been delivered.
    let pre_deadline = Instant::now() + Duration::from_secs(5);
    while repeat_obs.count() < 3 && Instant::now() < pre_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(
        repeat_obs.count() >= 3,
        "repeating publish must deliver pre-stop messages before stop"
    );

    // Request stop on BoundPlane::serve().
    let stop_at = Instant::now();
    stop_tx.send(()).unwrap();

    // Give the tokio runtime a brief moment to poll stop_rx and flip the flag,
    // then verify the repeating publish aborts promptly.
    let repeat_res = bounded(
        "repeating publish aborts on stop",
        tokio::task::spawn_blocking(move || repeat_handle.join().unwrap()),
    )
    .await
    .unwrap();
    let repeat_aborted_ms = stop_at.elapsed().as_millis();
    let repeat_err = repeat_res
        .expect_err("repeating topic-publish must abort when daemon stops")
        .to_string();
    assert!(
        repeat_err.contains("shutting down"),
        "expected shutdown refusal for repeating publish, got: {repeat_err}"
    );
    assert!(
        repeat_aborted_ms < 2_000,
        "repeating publish should abort immediately, took {repeat_aborted_ms} ms"
    );

    // During the ~15 s outbound wait, test new topic-publish, new service-call,
    // and engage-estop on the already-open connection.
    let (new_pub_res, new_svc_res, estop_res) = bounded(
        "post-stop commands on already-open connection during outbound wait",
        tokio::task::spawn_blocking(move || {
            let pub_res = client_new.call(
                "topic-publish",
                serde_json::json!({
                    "topic": new_topic,
                    "type": "std_msgs/msg/String",
                    "message": "{\"data\": \"after-stop\"}",
                    "times": 1,
                    "wait_subscribers_s": 0.0,
                }),
            );
            let svc_res = client_new.call(
                "service-call",
                serde_json::json!({
                    "service": "/daemon_stop/srv",
                    "type": "std_srvs/srv/Trigger",
                    "request": "{}",
                    "timeout_s": 1.0,
                }),
            );
            let estop_res = client_new.call("engage-estop", serde_json::json!({}));
            (pub_res, svc_res, estop_res)
        }),
    )
    .await
    .unwrap();

    let new_pub_err = new_pub_res
        .expect_err("new topic-publish after stop must be refused")
        .to_string();
    assert!(
        new_pub_err.contains("shutting down"),
        "expected shutdown refusal for new topic-publish, got: {new_pub_err}"
    );

    let new_svc_err = new_svc_res
        .expect_err("new service-call after stop must be refused")
        .to_string();
    assert!(
        new_svc_err.contains("shutting down"),
        "expected shutdown refusal for new service-call, got: {new_svc_err}"
    );

    let estop_val = estop_res.expect("engage-estop must still succeed during teardown");
    assert_eq!(estop_val["engaged"], true);
    assert!(
        !serve_task.is_finished(),
        "BoundPlane::serve() must still be waiting in drop(outbound) when post-stop calls ran"
    );

    // Wait briefly to confirm no further messages leak out, then release the
    // stalling peer cleanly so teardown finishes fast.
    tokio::time::sleep(Duration::from_millis(200)).await;
    let _ = staller_stop_tx.send(());
    let _ = bounded("staller close", staller_task).await;
    let _ = tokio::task::spawn_blocking(move || outbound_worker.join()).await;
    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("BoundPlane::serve returned Ok");
    bounded("desk close", desk.close()).await;

    let repeat_stamps = repeat_obs.finish();
    let new_stamps = new_obs.finish();

    // Allow at most 20 ms for a message already in shared memory before
    // `stop_tx.send(())` was polled by the tokio task, and assert 0 messages
    // after the shutdown flag flipped.
    let post_stop_repeat: Vec<_> = repeat_stamps
        .iter()
        .filter(|&&t| t > stop_at + Duration::from_millis(20))
        .collect();
    let post_stop_new: Vec<_> = new_stamps.iter().filter(|&&t| t > stop_at).collect();
    assert!(
        post_stop_repeat.is_empty(),
        "expected 0 post-stop repeating messages, got {} (last at +{:?})",
        post_stop_repeat.len(),
        post_stop_repeat
            .last()
            .map(|t| t.saturating_duration_since(stop_at))
    );
    assert!(
        post_stop_new.is_empty(),
        "expected 0 post-stop new topic-publish messages, got {}",
        post_stop_new.len()
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_stop_during_endpoint_close_stops_commands() {
    let manager = TransportManager::get_or_init().expect("process transport");
    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_CLOSE),
        public(DESK_SEED_CLOSE),
    );
    let config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);

    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_CLOSE,
        }),
    )
    .await
    .expect("daemon plane binds");
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    // Open a dark peer that vanishes without CONNECTION_CLOSE so endpoint.close()
    // enters QUIC 3*PTO draining.
    let dark_peer = disabled_endpoint([DARK_PEER_SEED; 32]).await;
    let dark_conn = bounded(
        "dark peer dial",
        dial(&dark_peer, robot_addr.clone(), alpn::OPS),
    )
    .await
    .expect("dark peer dials");
    drop((dark_conn, dark_peer));

    let repeat_topic = "/daemon_stop/daemon_close_repeat";
    let new_topic = "/daemon_stop/daemon_close_new";
    let repeat_obs = TopicObserver::start(&manager, repeat_topic);
    let new_obs = TopicObserver::start(&manager, new_topic);

    let desk = disabled_endpoint([DESK_SEED_CLOSE; 32]).await;
    let (_conn_repeat, mut client_repeat) = open_ops_client(&desk, robot_addr.clone()).await;
    let (_conn_new, mut client_new) = open_ops_client(&desk, robot_addr.clone()).await;

    let repeat_handle = std::thread::spawn(move || {
        client_repeat.call(
            "topic-publish",
            serde_json::json!({
                "topic": repeat_topic,
                "type": "std_msgs/msg/String",
                "message": "{\"data\": \"repeating-close\"}",
                "times": 400,
                "rate_hz": 20.0,
                "wait_subscribers_s": 0.0,
            }),
        )
    });

    let pre_deadline = Instant::now() + Duration::from_secs(5);
    while repeat_obs.count() < 3 && Instant::now() < pre_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(repeat_obs.count() >= 3);

    let stop_at = Instant::now();
    stop_tx.send(()).unwrap();

    // Immediately attempt a new topic-publish and service-call on the already-open
    // connection while endpoint.close() is running.
    let (new_pub_res, new_svc_res) = bounded(
        "post-stop calls during endpoint close",
        tokio::task::spawn_blocking(move || {
            std::thread::sleep(Duration::from_millis(25));
            let pub_res = client_new.call(
                "topic-publish",
                serde_json::json!({
                    "topic": new_topic,
                    "type": "std_msgs/msg/String",
                    "message": "{\"data\": \"after-stop-close\"}",
                    "times": 1,
                    "wait_subscribers_s": 0.0,
                }),
            );
            let svc_res = client_new.call(
                "service-call",
                serde_json::json!({
                    "service": "/daemon_stop/srv",
                    "type": "std_srvs/srv/Trigger",
                    "request": "{}",
                    "timeout_s": 1.0,
                }),
            );
            (pub_res, svc_res)
        }),
    )
    .await
    .unwrap();
    assert!(
        new_pub_res.is_err(),
        "new topic-publish during endpoint close must fail"
    );
    assert!(
        new_svc_res.is_err(),
        "new service-call during endpoint close must fail"
    );

    let repeat_res = bounded(
        "repeating publish aborts during endpoint close",
        tokio::task::spawn_blocking(move || repeat_handle.join().unwrap()),
    )
    .await
    .unwrap();
    assert!(
        repeat_res.is_err(),
        "repeating topic-publish during endpoint close must abort"
    );

    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("BoundPlane::serve returned Ok");
    bounded("desk close", desk.close()).await;

    let repeat_stamps = repeat_obs.finish();
    let new_stamps = new_obs.finish();

    let post_stop_repeat: Vec<_> = repeat_stamps
        .iter()
        .filter(|&&t| t > stop_at + Duration::from_millis(20))
        .collect();
    let post_stop_new: Vec<_> = new_stamps.iter().filter(|&&t| t > stop_at).collect();
    assert!(
        post_stop_repeat.is_empty(),
        "expected 0 post-stop repeating messages during close, got {} (last at +{:?})",
        post_stop_repeat.len(),
        post_stop_repeat
            .last()
            .map(|t| t.saturating_duration_since(stop_at))
    );
    assert!(
        post_stop_new.is_empty(),
        "expected 0 post-stop new messages during close, got {}",
        post_stop_new.len()
    );
}
