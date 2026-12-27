// SPDX-License-Identifier: AGPL-3.0-only
//! Daemon post-stop command refusal tests: once `BoundPlane::serve()` receives
//! a stop signal, in-flight repeating `topic-publish` loops abort immediately
//! with zero post-stop messages, in-flight `service-call` waits abort, new
//! `topic-publish` and `service-call` requests on already-open connections are
//! refused immediately, and `engage-estop` continues to work during teardown.

mod common;

use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerud::client::OpsClient;
use cerulion_core::TransportManager;
use cerulion_link::{
    alpn, dial, open_frame_stream, Endpoint, EndpointAddr, QuicOpsStream, RelayConfig,
};
use cerulion_pairing::format::{PrincipalKind, PublicKey, RootSet};
use cerulion_pairing::verify::TrustStore;
use cerulion_remoted::act_verbs::SCHEMAS_DIR_ENV;
use cerulion_remoted::{DeviceAccountIndex, KeyProvider, RemotedConfig, RemotedError};
use common::{
    bounded, disabled_endpoint, loopback_addr, pk, sk, CHASSIS, MAC_KEY, OWNER, ROBOT_ID, T_NOW,
};
use serial_test::serial;
use tokio::sync::oneshot;

const ROBOT_SEED_TEARDOWN: u8 = 181;
const DESK_SEED_TEARDOWN: u8 = 182;

const ROBOT_SEED_SVC: u8 = 183;
const DESK_SEED_SVC: u8 = 184;

const ROBOT_SEED_CLOSE: u8 = 185;
const DESK_SEED_CLOSE: u8 = 186;
const FROZEN_PEER_SEED: u8 = 187;

/// Valid under the 500 ms remote publish span cap: (25 - 1) / 50 Hz = 480 ms.
const REPEAT_TIMES: u64 = 25;
const REPEAT_RATE_HZ: f64 = 50.0;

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

fn schema_store() -> &'static Path {
    static DIR: std::sync::OnceLock<tempfile::TempDir> = std::sync::OnceLock::new();
    let dir = DIR.get_or_init(|| {
        let dir = tempfile::tempdir().expect("tempdir");
        let srv = dir.path().join("demo_srvs/srv");
        std::fs::create_dir_all(&srv).unwrap();
        std::fs::write(srv.join("Ping.srv"), "---\nbool ok\n").unwrap();
        std::env::set_var(SCHEMAS_DIR_ENV, dir.path());
        dir
    });
    dir.path()
}

fn provision(root: &Path, robot: PublicKey, desks: &[PublicKey]) {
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
    for desk in desks {
        index.bind(*desk, OWNER);
    }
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

/// A peer on its own runtime that dials the robot and then freezes its runtime
/// without sending or acknowledging CONNECTION_CLOSE, so `endpoint.close()`
/// exercises its bounded QUIC drain window.
struct FrozenDialer {
    _thaw: std::sync::mpsc::Sender<()>,
}

async fn spawn_frozen_dialer(seed: u8, robot_addr: EndpointAddr) -> FrozenDialer {
    let (connected_tx, connected_rx) = oneshot::channel();
    let (thaw, frozen) = std::sync::mpsc::channel::<()>();
    std::thread::spawn(move || {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async move {
            let peer = disabled_endpoint([seed; 32]).await;
            let (_conn, _client) = open_ops_client(&peer, robot_addr).await;
            let _ = connected_tx.send(());
            let _ = frozen.recv();
            let _ = peer;
        });
    });
    bounded("frozen peer connected", connected_rx)
        .await
        .expect("frozen peer connected");
    FrozenDialer { _thaw: thaw }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_stop_during_teardown_stops_commands_and_keeps_estop_working() {
    let manager = TransportManager::get_or_init().expect("process transport");
    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_TEARDOWN),
        &[public(DESK_SEED_TEARDOWN)],
    );
    let config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);

    let (teardown_entered_tx, teardown_entered_rx) = oneshot::channel::<()>();
    let (release_teardown_tx, release_teardown_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_TEARDOWN,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_before_outbound_drop_gate_for_test(teardown_entered_tx, release_teardown_rx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let repeat_topic = "/daemon_stop/teardown_repeat";
    let new_topic = "/daemon_stop/teardown_new";
    let repeat_obs = TopicObserver::start(&manager, repeat_topic);
    let new_obs = TopicObserver::start(&manager, new_topic);

    let desk = disabled_endpoint([DESK_SEED_TEARDOWN; 32]).await;
    let (_conn_repeat, mut client_repeat) = open_ops_client(&desk, robot_addr.clone()).await;
    let (_conn_new, mut client_new) = open_ops_client(&desk, robot_addr.clone()).await;

    let repeat_handle = std::thread::spawn(move || {
        client_repeat.call(
            "topic-publish",
            serde_json::json!({
                "topic": repeat_topic,
                "type": "std_msgs/msg/String",
                "message": "{\"data\": \"repeating\"}",
                "times": REPEAT_TIMES,
                "rate_hz": REPEAT_RATE_HZ,
                "wait_subscribers_s": 0.0,
            }),
        )
    });

    let pre_deadline = Instant::now() + Duration::from_secs(5);
    while repeat_obs.count() < 1 && Instant::now() < pre_deadline {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    assert!(
        repeat_obs.count() >= 1,
        "repeating publish must deliver at least one pre-stop message before stop"
    );

    let stop_at = Instant::now();
    stop_tx.send(()).unwrap();
    bounded("serve enters teardown gate", teardown_entered_rx)
        .await
        .expect("serve reached teardown gate before drop(outbound) and endpoint.close()");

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
        repeat_err.contains("the host is shutting down after"),
        "expected shutdown refusal for repeating publish, got: {repeat_err}"
    );
    assert!(
        repeat_aborted_ms < 2_000,
        "repeating publish should abort immediately, took {repeat_aborted_ms} ms"
    );

    // While BoundPlane::serve() is paused before drop(outbound) and
    // endpoint.close(), already-open connections remain open: new act commands
    // must be refused by the shutdown flag while engage-estop still works.
    let (new_pub_res, new_svc_res, estop_res) = bounded(
        "post-stop commands on already-open connection during teardown",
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
        new_pub_err.contains("the host is shutting down; refusing topic-publish"),
        "expected shutdown refusal for new topic-publish, got: {new_pub_err}"
    );

    let new_svc_err = new_svc_res
        .expect_err("new service-call after stop must be refused")
        .to_string();
    assert!(
        new_svc_err.contains("the host is shutting down; refusing service-call"),
        "expected shutdown refusal for new service-call, got: {new_svc_err}"
    );

    let estop_val = estop_res.expect("engage-estop must still succeed during teardown");
    assert_eq!(estop_val["engaged"], true);
    assert!(
        !serve_task.is_finished(),
        "BoundPlane::serve() must still be in teardown when post-stop calls ran"
    );

    tokio::time::sleep(Duration::from_millis(100)).await;
    let _ = release_teardown_tx.send(());
    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("BoundPlane::serve returned Ok");
    bounded("desk close", desk.close()).await;

    let repeat_stamps = repeat_obs.finish();
    let new_stamps = new_obs.finish();

    assert!(
        (repeat_stamps.len() as u64) < REPEAT_TIMES,
        "repeating publish must stop before all {REPEAT_TIMES} frames, sent {}",
        repeat_stamps.len()
    );
    let post_stop_repeat: Vec<_> = repeat_stamps
        .iter()
        .filter(|&&t| t > stop_at + Duration::from_millis(20))
        .collect();
    assert!(
        post_stop_repeat.is_empty(),
        "expected 0 post-stop repeating messages, got {} (last at +{:?})",
        post_stop_repeat.len(),
        post_stop_repeat
            .last()
            .map(|t| t.saturating_duration_since(stop_at))
    );
    assert!(
        new_stamps.is_empty(),
        "expected 0 post-stop new topic-publish messages, got {}",
        new_stamps.len()
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_stop_aborts_in_flight_service_call() {
    let _store = schema_store();
    let manager = TransportManager::get_or_init().expect("process transport");
    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_SVC),
        &[public(DESK_SEED_SVC)],
    );
    let config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);

    let (teardown_entered_tx, teardown_entered_rx) = oneshot::channel::<()>();
    let (release_teardown_tx, release_teardown_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_SVC,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_before_outbound_drop_gate_for_test(teardown_entered_tx, release_teardown_rx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    // Wait until service-call opens its request publisher (after the initial
    // shutdown check and watcher start) and enters its 5 s server wait.
    let service_name = "/daemon_stop/in_flight_srv";
    let req_topic = cerulion_core::transport::service::request_topic(service_name);

    let desk = disabled_endpoint([DESK_SEED_SVC; 32]).await;
    let (_conn, mut client) = open_ops_client(&desk, robot_addr).await;

    let svc_handle = std::thread::spawn(move || {
        client.call(
            "service-call",
            serde_json::json!({
                "service": service_name,
                "type": "demo_srvs/Ping",
                "request": "{}",
                "timeout_s": 5.0,
            }),
        )
    });

    let req_deadline = Instant::now() + Duration::from_secs(5);
    while manager.topic_publisher_count(&req_topic) == 0 && Instant::now() < req_deadline {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    assert!(
        manager.topic_publisher_count(&req_topic) > 0,
        "in-flight service-call request publisher must be open before stop"
    );

    let stop_at = Instant::now();
    stop_tx.send(()).unwrap();
    bounded("serve enters teardown gate", teardown_entered_rx)
        .await
        .expect("serve reached teardown gate");

    let svc_res = bounded(
        "in-flight service-call aborts on stop",
        tokio::task::spawn_blocking(move || svc_handle.join().unwrap()),
    )
    .await
    .unwrap();
    let aborted_ms = stop_at.elapsed().as_millis();
    let svc_err = svc_res
        .expect_err("in-flight service-call must abort on daemon shutdown")
        .to_string();
    assert!(
        svc_err.contains("the host is shutting down, so service-call stopped without a response"),
        "expected shutdown abort for in-flight service-call, got: {svc_err}"
    );
    assert!(
        aborted_ms < 2_000,
        "in-flight service-call should abort well before its 5 s timeout, took {aborted_ms} ms"
    );

    let _ = release_teardown_tx.send(());
    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("BoundPlane::serve returned Ok");
    bounded("desk close", desk.close()).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_stop_during_endpoint_close_stops_commands() {
    let manager = TransportManager::get_or_init().expect("process transport");
    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_CLOSE),
        &[public(DESK_SEED_CLOSE), public(FROZEN_PEER_SEED)],
    );
    let config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);

    let (teardown_entered_tx, teardown_entered_rx) = oneshot::channel::<()>();
    let (release_teardown_tx, release_teardown_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_CLOSE,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_before_outbound_drop_gate_for_test(teardown_entered_tx, release_teardown_rx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    // Freeze one connected peer so endpoint.close() exercises its bounded
    // QUIC drain allowance once teardown releases into close.
    let _frozen = spawn_frozen_dialer(FROZEN_PEER_SEED, robot_addr.clone()).await;

    let repeat_topic = "/daemon_stop/close_repeat";
    let new_topic = "/daemon_stop/close_new";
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
                "times": REPEAT_TIMES,
                "rate_hz": REPEAT_RATE_HZ,
                "wait_subscribers_s": 0.0,
            }),
        )
    });

    let pre_deadline = Instant::now() + Duration::from_secs(5);
    while repeat_obs.count() < 1 && Instant::now() < pre_deadline {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    assert!(repeat_obs.count() >= 1);

    let stop_at = Instant::now();
    stop_tx.send(()).unwrap();
    // Wait until serve() has observed shutdown and committed the shutdown gate
    // while the endpoint is still open, so every refusal below comes from the
    // shutdown flag rather than QUIC CONNECTION_CLOSE.
    bounded("serve enters pre-close gate", teardown_entered_rx)
        .await
        .expect("serve observed shutdown before endpoint.close()");

    let repeat_res = bounded(
        "repeating publish aborts on shutdown before endpoint close",
        tokio::task::spawn_blocking(move || repeat_handle.join().unwrap()),
    )
    .await
    .unwrap();
    let repeat_err = repeat_res
        .expect_err("repeating topic-publish must abort on daemon shutdown")
        .to_string();
    assert!(
        repeat_err.contains("the host is shutting down after"),
        "expected shutdown abort for repeating publish, got: {repeat_err}"
    );

    let (new_pub_res, new_svc_res) = bounded(
        "post-stop calls refused by shutdown flag before endpoint close",
        tokio::task::spawn_blocking(move || {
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
    let new_pub_err = new_pub_res
        .expect_err("new topic-publish after stop must be refused")
        .to_string();
    assert!(
        new_pub_err.contains("the host is shutting down; refusing topic-publish"),
        "expected shutdown refusal for new topic-publish, got: {new_pub_err}"
    );
    let new_svc_err = new_svc_res
        .expect_err("new service-call after stop must be refused")
        .to_string();
    assert!(
        new_svc_err.contains("the host is shutting down; refusing service-call"),
        "expected shutdown refusal for new service-call, got: {new_svc_err}"
    );

    // Release into drop(outbound) and bounded endpoint.close() while the frozen
    // peer remains connected.
    let _ = release_teardown_tx.send(());
    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("BoundPlane::serve returned Ok");
    bounded("desk close", desk.close()).await;

    let repeat_stamps = repeat_obs.finish();
    let new_stamps = new_obs.finish();

    assert!(
        (repeat_stamps.len() as u64) < REPEAT_TIMES,
        "repeating publish must stop before all {REPEAT_TIMES} frames, sent {}",
        repeat_stamps.len()
    );
    let post_stop_repeat: Vec<_> = repeat_stamps
        .iter()
        .filter(|&&t| t > stop_at + Duration::from_millis(20))
        .collect();
    assert!(
        post_stop_repeat.is_empty(),
        "expected 0 post-stop repeating messages during close, got {} (last at +{:?})",
        post_stop_repeat.len(),
        post_stop_repeat
            .last()
            .map(|t| t.saturating_duration_since(stop_at))
    );
    assert!(
        new_stamps.is_empty(),
        "expected 0 post-stop new messages during close, got {}",
        new_stamps.len()
    );
}
