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

const ROBOT_SEED_MUTATING: u8 = 188;
const DESK_SEED_MUTATING: u8 = 189;

const ROBOT_SEED_EMBEDDED: u8 = 190;
const DESK_SEED_EMBEDDED: u8 = 191;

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

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_stop_refuses_restart_clear_estop_lease_and_cloud_access_while_estop_works() {
    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_MUTATING),
        &[public(DESK_SEED_MUTATING)],
    );
    let config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    let latch_path = config.estop_latch_file.clone();

    let (teardown_entered_tx, teardown_entered_rx) = oneshot::channel::<()>();
    let (release_teardown_tx, release_teardown_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_MUTATING,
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

    let desk = disabled_endpoint([DESK_SEED_MUTATING; 32]).await;
    let (_conn, mut client) = open_ops_client(&desk, robot_addr).await;

    // Pre-shutdown baselines: engage/clear e-stop, lease lifecycle, cloud-access.
    let latch_pre = latch_path.clone();
    let client = bounded(
        "pre-shutdown baselines",
        tokio::task::spawn_blocking(move || {
            let eng = client.call("engage-estop", serde_json::json!({})).unwrap();
            assert_eq!(eng["engaged"], true);
            assert!(latch_pre.exists());

            let clr = client.call("clear-estop", serde_json::json!({})).unwrap();
            assert_eq!(clr["cleared"], true);
            assert_eq!(clr["was_engaged"], true);
            assert!(!latch_pre.exists());

            let acq = client.call("acquire-lease", serde_json::json!({})).unwrap();
            assert_eq!(acq["status"], "granted");
            let ren = client.call("renew-lease", serde_json::json!({})).unwrap();
            assert_eq!(ren["status"], "renewed");
            let rel = client.call("release-lease", serde_json::json!({})).unwrap();
            assert_eq!(rel["status"], "released");

            // Re-acquire so renew-lease and release-lease have an active holder during teardown.
            let acq2 = client.call("acquire-lease", serde_json::json!({})).unwrap();
            assert_eq!(acq2["status"], "granted");

            let cloud = client
                .call("cloud-access", serde_json::json!({"allow": true}))
                .unwrap();
            assert_eq!(cloud["allow_cloud"], true);

            client
        }),
    )
    .await
    .unwrap();

    // Trigger daemon shutdown and pause in teardown before endpoint close.
    stop_tx.send(()).unwrap();
    bounded("serve enters teardown gate", teardown_entered_rx)
        .await
        .expect("serve reached teardown gate");
    assert!(
        !serve_task.is_finished(),
        "BoundPlane::serve() must stay paused in teardown"
    );

    let latch_post = latch_path.clone();
    bounded(
        "post-stop refusals on already-open connection",
        tokio::task::spawn_blocking(move || {
            let mut client = client;

            // With e-stop clear, restart must be refused by the shutdown gate.
            let restart_err = client
                .call("restart", serde_json::json!({"graph": "demo"}))
                .expect_err("restart must be refused during shutdown")
                .to_string();
            assert!(
                restart_err.contains("the host is shutting down; refusing restart"),
                "unexpected restart error: {restart_err}"
            );

            // Control-lease mutations must be refused during shutdown.
            for verb in ["acquire-lease", "renew-lease", "release-lease"] {
                let err = client
                    .call(verb, serde_json::json!({}))
                    .expect_err("lease mutation must be refused during shutdown")
                    .to_string();
                assert!(
                    err.contains(&format!("the host is shutting down; refusing {verb}")),
                    "unexpected {verb} error: {err}"
                );
            }

            // cloud-access mutation refused; read-only query still works.
            let cloud_err = client
                .call("cloud-access", serde_json::json!({"allow": false}))
                .expect_err("cloud-access mutation must be refused during shutdown")
                .to_string();
            assert!(
                cloud_err.contains("the host is shutting down; refusing cloud-access"),
                "unexpected cloud-access error: {cloud_err}"
            );
            let cloud_read = client.call("cloud-access", serde_json::json!({})).unwrap();
            assert_eq!(cloud_read["allow_cloud"], true);

            // engage-estop must still succeed during shutdown and persist estop.latch.
            let estop = client
                .call("engage-estop", serde_json::json!({}))
                .expect("engage-estop must still work during shutdown");
            assert_eq!(estop["engaged"], true);
            assert!(
                latch_post.exists(),
                "engage-estop during shutdown must persist estop.latch"
            );

            // clear-estop must be refused during shutdown and leave estop.latch on disk.
            let clear_err = client
                .call("clear-estop", serde_json::json!({}))
                .expect_err("clear-estop must be refused during shutdown")
                .to_string();
            assert!(
                clear_err.contains("the host is shutting down; refusing clear-estop"),
                "unexpected clear-estop error: {clear_err}"
            );
            assert!(
                latch_post.exists(),
                "estop.latch must remain on disk after refused clear-estop"
            );
        }),
    )
    .await
    .unwrap();

    let _ = release_teardown_tx.send(());
    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("BoundPlane::serve returned Ok");
    bounded("desk close", desk.close()).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn embedded_teleop_refuses_clear_estop_when_shutdown_flag_set() {
    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_EMBEDDED),
        &[public(DESK_SEED_EMBEDDED)],
    );
    let latch_path = root.path().join("remoted/estop.latch");
    let shutdown_flag = Arc::new(cerulion_remoted::ShutdownFlag::new());
    let hook_events = Arc::new(Mutex::new(Vec::<bool>::new()));
    let hook_seen = Arc::clone(&hook_events);

    let profile = cerulion_remoted::EmbeddedTeleopProfile::new(["/daemon_stop/embedded"])
        .unwrap()
        .with_estop_hook(Arc::new(move |engaged| {
            hook_seen.lock().unwrap().push(engaged);
        }))
        .with_shutdown_flag(Arc::clone(&shutdown_flag));

    let bound = bounded(
        "bind embedded teleop plane",
        cerulion_remoted::RemotePlane::in_process(
            root.path(),
            "embedded-stop-test",
            RelayConfig::Disabled,
            Arc::new(cerulion_core::SchemaServing::default),
        )
        .with_embedded_teleop_profile(profile)
        .bind(&MemoryKeys {
            seed: ROBOT_SEED_EMBEDDED,
        }),
    )
    .await
    .expect("embedded teleop plane binds");
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let desk = disabled_endpoint([DESK_SEED_EMBEDDED; 32]).await;
    let (_conn, mut client) = open_ops_client(&desk, robot_addr).await;

    // Pre-shutdown baseline: engage -> clear -> re-engage.
    let latch_pre = latch_path.clone();
    let client = bounded(
        "embedded pre-shutdown baseline",
        tokio::task::spawn_blocking(move || {
            let eng = client.call("engage-estop", serde_json::json!({})).unwrap();
            assert_eq!(eng["engaged"], true);
            assert!(latch_pre.exists());

            let clr = client.call("clear-estop", serde_json::json!({})).unwrap();
            assert_eq!(clr["cleared"], true);
            assert!(!latch_pre.exists());

            let reeng = client.call("engage-estop", serde_json::json!({})).unwrap();
            assert_eq!(reeng["engaged"], true);
            assert!(latch_pre.exists());
            client
        }),
    )
    .await
    .unwrap();
    assert_eq!(*hook_events.lock().unwrap(), vec![true, false, true]);

    // Signal host shutdown through the EmbeddedTeleopProfile flag.
    shutdown_flag.request();

    let latch_post = latch_path.clone();
    bounded(
        "embedded post-shutdown clear-estop refusal and engage-estop",
        tokio::task::spawn_blocking(move || {
            let mut client = client;
            let clear_err = client
                .call("clear-estop", serde_json::json!({}))
                .expect_err("embedded clear-estop must be refused when shutdown flag is set")
                .to_string();
            assert!(
                clear_err.contains("the host is shutting down; refusing clear-estop"),
                "unexpected clear-estop error: {clear_err}"
            );
            assert!(
                latch_post.exists(),
                "estop.latch must remain on disk after refused embedded clear-estop"
            );

            let estop = client
                .call("engage-estop", serde_json::json!({}))
                .expect("engage-estop must still work when embedded shutdown flag is set");
            assert_eq!(estop["engaged"], true);
        }),
    )
    .await
    .unwrap();

    // Hook must never have received `false` after shutdown was flagged.
    assert_eq!(*hook_events.lock().unwrap(), vec![true, false, true, true]);

    let _ = stop_tx.send(());
    bounded("embedded serve finishes", serve_task)
        .await
        .unwrap()
        .expect("embedded BoundPlane::serve returned Ok");
    bounded("desk close", desk.close()).await;
}

/// Stand-in rcpd HTTP/MCP server that tracks `estopped` state and can hold one
/// `estop_clear` or `estop` tool call on a `Notify` gate for deterministic
/// shutdown-drain tests.
struct StandInRcpd {
    addr: std::net::SocketAddr,
    estopped: Arc<std::sync::atomic::AtomicBool>,
    estop_calls: Arc<std::sync::atomic::AtomicUsize>,
    fail_next_estop: Arc<std::sync::atomic::AtomicBool>,
    hold_next_estop: Arc<std::sync::atomic::AtomicBool>,
    clear_session_id: Arc<Mutex<Option<String>>>,
    deleted_sessions: Arc<Mutex<Vec<String>>>,
    clear_arrived: Arc<tokio::sync::Notify>,
    release_clear: Arc<tokio::sync::Notify>,
    estop_arrived: Arc<tokio::sync::Notify>,
    estop_completed: Arc<tokio::sync::Notify>,
    release_estop: Arc<tokio::sync::Notify>,
    stop_tx: Option<oneshot::Sender<()>>,
    task: Option<tokio::task::JoinHandle<()>>,
}

impl StandInRcpd {
    async fn start(hold_clear: bool, hold_estop: bool) -> Self {
        use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let estopped = Arc::new(AtomicBool::new(false));
        let estop_calls = Arc::new(AtomicUsize::new(0));
        let fail_next_estop = Arc::new(AtomicBool::new(false));
        let hold_next_estop = Arc::new(AtomicBool::new(false));
        let next_session = Arc::new(AtomicUsize::new(1));
        let clear_session_id = Arc::new(Mutex::new(None));
        let deleted_sessions = Arc::new(Mutex::new(Vec::new()));
        let clear_arrived = Arc::new(tokio::sync::Notify::new());
        let release_clear = Arc::new(tokio::sync::Notify::new());
        let estop_arrived = Arc::new(tokio::sync::Notify::new());
        let estop_completed = Arc::new(tokio::sync::Notify::new());
        let release_estop = Arc::new(tokio::sync::Notify::new());
        let (stop_tx, mut stop_rx) = oneshot::channel::<()>();

        let estopped_srv = Arc::clone(&estopped);
        let estop_calls_srv = Arc::clone(&estop_calls);
        let fail_next_estop_srv = Arc::clone(&fail_next_estop);
        let hold_next_estop_srv = Arc::clone(&hold_next_estop);
        let next_session_srv = Arc::clone(&next_session);
        let clear_session_id_srv = Arc::clone(&clear_session_id);
        let deleted_sessions_srv = Arc::clone(&deleted_sessions);
        let clear_arrived_srv = Arc::clone(&clear_arrived);
        let release_clear_srv = Arc::clone(&release_clear);
        let estop_arrived_srv = Arc::clone(&estop_arrived);
        let estop_completed_srv = Arc::clone(&estop_completed);
        let release_estop_srv = Arc::clone(&release_estop);

        let task = tokio::spawn(async move {
            loop {
                tokio::select! {
                    _ = &mut stop_rx => break,
                    accepted = listener.accept() => {
                        let Ok((mut stream, _)) = accepted else { break };
                        let estopped = Arc::clone(&estopped_srv);
                        let estop_calls = Arc::clone(&estop_calls_srv);
                        let fail_next_estop = Arc::clone(&fail_next_estop_srv);
                        let hold_next_estop = Arc::clone(&hold_next_estop_srv);
                        let next_session = Arc::clone(&next_session_srv);
                        let clear_session_id = Arc::clone(&clear_session_id_srv);
                        let deleted_sessions = Arc::clone(&deleted_sessions_srv);
                        let clear_arrived = Arc::clone(&clear_arrived_srv);
                        let release_clear = Arc::clone(&release_clear_srv);
                        let estop_arrived = Arc::clone(&estop_arrived_srv);
                        let estop_completed = Arc::clone(&estop_completed_srv);
                        let release_estop = Arc::clone(&release_estop_srv);
                        tokio::spawn(async move {
                            let mut buf = Vec::with_capacity(1024);
                            let mut tmp = [0u8; 1024];
                            let header_end = loop {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    return;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                                if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                                    break pos + 4;
                                }
                            };
                            let headers = String::from_utf8_lossy(&buf[..header_end]).to_string();
                            let session_header = headers.lines().find_map(|line| {
                                let (k, v) = line.split_once(':')?;
                                k.eq_ignore_ascii_case("mcp-session-id")
                                    .then(|| v.trim().to_string())
                            });
                            let content_len: usize = headers
                                .lines()
                                .find_map(|line| {
                                    let (k, v) = line.split_once(':')?;
                                    k.eq_ignore_ascii_case("content-length")
                                        .then(|| v.trim().parse().ok())
                                        .flatten()
                                })
                                .unwrap_or(0);
                            while buf.len() < header_end + content_len {
                                let n = stream.read(&mut tmp).await.unwrap_or(0);
                                if n == 0 {
                                    break;
                                }
                                buf.extend_from_slice(&tmp[..n]);
                            }
                            let req = String::from_utf8_lossy(&buf).to_string();
                            if req.starts_with("DELETE ") {
                                if let Some(sid) = session_header {
                                    deleted_sessions.lock().unwrap().push(sid);
                                }
                                let _ = stream
                                    .write_all(b"HTTP/1.1 200 OK\r\ncontent-length: 0\r\n\r\n")
                                    .await;
                                return;
                            }
                            if req.contains("\"method\":\"initialize\"") {
                                let sid = format!("s{}", next_session.fetch_add(1, Ordering::SeqCst));
                                let body = r#"{"jsonrpc":"2.0","id":0,"result":{"protocolVersion":"2025-11-25"}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\nmcp-session-id: {}\r\ncontent-length: {}\r\n\r\n{}",
                                    sid,
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                                return;
                            }
                            if req.contains("\"method\":\"notifications/initialized\"") {
                                let _ = stream
                                    .write_all(b"HTTP/1.1 202 Accepted\r\ncontent-length: 0\r\n\r\n")
                                    .await;
                                return;
                            }
                            if req.contains("\"name\":\"estop_clear\"") {
                                if let Some(sid) = session_header {
                                    *clear_session_id.lock().unwrap() = Some(sid);
                                }
                                estopped.store(false, Ordering::SeqCst);
                                clear_arrived.notify_one();
                                if hold_clear {
                                    release_clear.notified().await;
                                }
                                let body = r#"{"jsonrpc":"2.0","id":1,"result":{"content":[{"type":"text","text":"{\"estopped\":false}"}]}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                                return;
                            }
                            if req.contains("\"name\":\"estop\"") {
                                estop_arrived.notify_one();
                                if hold_estop || hold_next_estop.swap(false, Ordering::SeqCst) {
                                    let mut eof = [0u8; 1];
                                    tokio::select! {
                                        biased;
                                        n = stream.read(&mut eof) => {
                                            if matches!(n, Ok(0) | Err(_)) {
                                                // Client dropped the connection (cancelled).
                                                return;
                                            }
                                        }
                                        _ = release_estop.notified() => {}
                                    }
                                }
                                estop_calls.fetch_add(1, Ordering::SeqCst);
                                if fail_next_estop.swap(false, Ordering::SeqCst) {
                                    let body = r#"{"jsonrpc":"2.0","id":1,"error":{"code":-32603,"message":"transient rcpd failure"}}"#;
                                    let resp = format!(
                                        "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                        body.len(),
                                        body
                                    );
                                    let _ = stream.write_all(resp.as_bytes()).await;
                                    return;
                                }
                                estopped.store(true, Ordering::SeqCst);
                                estop_completed.notify_one();
                                let body = r#"{"jsonrpc":"2.0","id":1,"result":{"content":[{"type":"text","text":"{\"estopped\":true,\"graph_acknowledged\":true}"}]}}"#;
                                let resp = format!(
                                    "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\n\r\n{}",
                                    body.len(),
                                    body
                                );
                                let _ = stream.write_all(resp.as_bytes()).await;
                            }
                        });
                    }
                }
            }
        });

        Self {
            addr,
            estopped,
            estop_calls,
            fail_next_estop,
            hold_next_estop,
            clear_session_id,
            deleted_sessions,
            clear_arrived,
            release_clear,
            estop_arrived,
            estop_completed,
            release_estop,
            stop_tx: Some(stop_tx),
            task: Some(task),
        }
    }

    async fn stop(mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(());
        }
        if let Some(task) = self.task.take() {
            let _ = task.await;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_drains_overtaken_clear_sync_and_leaves_rcpd_engaged() {
    use std::sync::atomic::Ordering;

    const ROBOT_SEED_DRAIN: u8 = 0x91;
    const DESK_SEED_DRAIN: u8 = 0x92;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_DRAIN),
        &[public(DESK_SEED_DRAIN)],
    );
    let rcpd = StandInRcpd::start(true, false).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }
    let latch_path = config.estop_latch_file.clone();

    let (drain_started_tx, drain_started_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_DRAIN,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_on_rcpd_drain_start_for_test(drain_started_tx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let desk = disabled_endpoint([DESK_SEED_DRAIN; 32]).await;
    let (_conn1, mut client1) = open_ops_client(&desk, robot_addr.clone()).await;
    let (_conn2, mut client2) = open_ops_client(&desk, robot_addr).await;

    // 1. Engage e-stop and wait for stand-in rcpd to receive it.
    let engaged = bounded(
        "initial engage-estop",
        tokio::task::spawn_blocking(move || {
            let res = client1.call("engage-estop", serde_json::json!({})).unwrap();
            (client1, res)
        }),
    )
    .await
    .unwrap();
    let mut client1 = engaged.0;
    assert_eq!(engaged.1["engaged"], true);
    bounded(
        "initial estop reaches rcpd",
        rcpd.estop_completed.notified(),
    )
    .await;

    // 2. Start clear-estop on client1; hold estop_clear inside stand-in rcpd.
    let clear_task =
        tokio::task::spawn_blocking(move || client1.call("clear-estop", serde_json::json!({})));
    bounded("estop_clear reaches rcpd", rcpd.clear_arrived.notified()).await;
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "stand-in rcpd observed estop_clear"
    );

    // 3. Overtake with a newer engage-estop on client2 while clear_sync is in
    //    flight, holding the re-engage estop until shutdown drain starts so the
    //    test genuinely depends on the drain loop.
    rcpd.hold_next_estop.store(true, Ordering::SeqCst);
    let overtake = bounded(
        "overtaking engage-estop",
        tokio::task::spawn_blocking(move || {
            client2
                .call("engage-estop", serde_json::json!({"reason": "overtake"}))
                .unwrap()
        }),
    )
    .await
    .unwrap();
    assert_eq!(overtake["engaged"], true);
    assert!(
        latch_path.exists(),
        "overtaking engage must persist estop.latch"
    );
    bounded(
        "overtaking re-engage arrives at stand-in and is held",
        rcpd.estop_arrived.notified(),
    )
    .await;
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "re-engage must still be held before shutdown drain begins"
    );

    // 4. Trigger real daemon shutdown, wait for drain to start, confirm
    //    serve_task stays blocked while re-engage is held, then release
    //    the held estop_clear and re-engage responses during drain.
    let mut serve_task = serve_task;
    stop_tx.send(()).unwrap();
    bounded("rcpd shutdown drain started", drain_started_rx)
        .await
        .expect("drain start seam notified");
    tokio::select! {
        res = &mut serve_task => panic!(
            "daemon serve exited before held re-engage was released (drain did not wait): {res:?}"
        ),
        _ = tokio::time::sleep(Duration::from_millis(50)) => {}
    }
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must still be unlatched when drain begins"
    );
    rcpd.release_clear.notify_one();
    rcpd.release_estop.notify_one();

    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("daemon BoundPlane::serve returned Ok");
    let _ = bounded("clear-estop call settles", clear_task).await;

    assert!(
        rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must be engaged before daemon exits after overtaken clear_sync"
    );
    assert!(
        latch_path.exists(),
        "estop.latch must remain engaged on disk"
    );
    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_delivers_engage_estop_accepted_after_shutdown_flag() {
    use std::sync::atomic::Ordering;

    const ROBOT_SEED_POST: u8 = 0x93;
    const DESK_SEED_POST: u8 = 0x94;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_POST),
        &[public(DESK_SEED_POST)],
    );
    let rcpd = StandInRcpd::start(false, true).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }
    let latch_path = config.estop_latch_file.clone();

    let (teardown_entered_tx, teardown_entered_rx) = oneshot::channel::<()>();
    let (release_teardown_tx, release_teardown_rx) = oneshot::channel::<()>();
    let (drain_started_tx, drain_started_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_POST,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_before_outbound_drop_gate_for_test(teardown_entered_tx, release_teardown_rx)
    .with_on_rcpd_drain_start_for_test(drain_started_tx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let desk = disabled_endpoint([DESK_SEED_POST; 32]).await;
    let (_conn, mut client) = open_ops_client(&desk, robot_addr).await;

    // 1. Trigger daemon shutdown and pause after ShutdownFlag is set, while
    //    the ops endpoint is still open.
    stop_tx.send(()).unwrap();
    bounded("serve enters teardown gate", teardown_entered_rx)
        .await
        .expect("serve reached teardown gate");

    // 2. Accept engage-estop after the shutdown flag is set; hold its estop
    //    delivery at the stand-in until RcpdEstop::shut_down enters its drain.
    let engaged = bounded(
        "post-shutdown engage-estop",
        tokio::task::spawn_blocking(move || {
            client
                .call(
                    "engage-estop",
                    serde_json::json!({"reason": "post-shutdown"}),
                )
                .unwrap()
        }),
    )
    .await
    .unwrap();
    assert_eq!(engaged["engaged"], true);
    assert!(latch_path.exists());
    bounded(
        "post-shutdown estop reaches rcpd and is held",
        rcpd.estop_arrived.notified(),
    )
    .await;
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "post-shutdown estop must remain held until drain starts"
    );

    // 3. Release daemon teardown and wait for RcpdEstop::shut_down to enter
    //    its drain loop; confirm serve_task stays blocked while the estop is
    //    held, then let rcpd answer.
    let mut serve_task = serve_task;
    release_teardown_tx.send(()).unwrap();
    bounded("rcpd shutdown drain started", drain_started_rx)
        .await
        .expect("drain start seam notified");
    tokio::select! {
        res = &mut serve_task => panic!(
            "daemon serve exited before held post-shutdown estop was released (drain did not wait): {res:?}"
        ),
        _ = tokio::time::sleep(Duration::from_millis(50)) => {}
    }
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must still be unlatched when drain begins"
    );
    rcpd.release_estop.notify_one();

    bounded("daemon serve finishes", serve_task)
        .await
        .unwrap()
        .expect("daemon BoundPlane::serve returned Ok");

    assert!(
        rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must be engaged before daemon exits after post-shutdown engage-estop"
    );
    assert!(
        rcpd.estop_calls.load(Ordering::SeqCst) >= 1,
        "rcpd must have completed at least one estop tool call"
    );
    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_cuts_off_slow_overtaken_clear_sync_held_past_drain_and_leaves_rcpd_engaged(
) {
    use std::sync::atomic::Ordering;

    const ROBOT_SEED_SLOW: u8 = 0x95;
    const DESK_SEED_SLOW: u8 = 0x96;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_SLOW),
        &[public(DESK_SEED_SLOW)],
    );
    // Hold estop_clear indefinitely (past the 3 s drain bound) so the clear
    // can ONLY settle inside shutdown via `OPS_ESTOP_SHUTDOWN_CLEAR_CUTOFF`.
    let rcpd = StandInRcpd::start(true, false).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }
    let latch_path = config.estop_latch_file.clone();

    let (drain_started_tx, drain_started_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_SLOW,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_on_rcpd_drain_start_for_test(drain_started_tx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let desk = disabled_endpoint([DESK_SEED_SLOW; 32]).await;
    let (_conn1, mut client1) = open_ops_client(&desk, robot_addr.clone()).await;
    let (_conn2, mut client2) = open_ops_client(&desk, robot_addr).await;

    // 1. Engage e-stop and wait for stand-in rcpd to latch.
    let engaged = bounded(
        "initial engage-estop",
        tokio::task::spawn_blocking(move || {
            let res = client1.call("engage-estop", serde_json::json!({})).unwrap();
            (client1, res)
        }),
    )
    .await
    .unwrap();
    let mut client1 = engaged.0;
    assert_eq!(engaged.1["engaged"], true);
    bounded(
        "initial estop reaches rcpd",
        rcpd.estop_completed.notified(),
    )
    .await;

    // 2. Start clear-estop; estop_clear reaches rcpd and clears it, and the
    //    stand-in holds the response past the 3 s drain bound (never released
    //    until after daemon exit).
    let clear_task =
        tokio::task::spawn_blocking(move || client1.call("clear-estop", serde_json::json!({})));
    bounded("estop_clear reaches rcpd", rcpd.clear_arrived.notified()).await;
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "stand-in rcpd observed estop_clear"
    );

    // 3. Overtake with a newer engage-estop while estop_clear's response is
    //    still held, holding the re-engage until shutdown drain starts so the
    //    test genuinely depends on the drain loop.
    rcpd.hold_next_estop.store(true, Ordering::SeqCst);
    let overtake = bounded(
        "overtaking engage-estop",
        tokio::task::spawn_blocking(move || {
            client2
                .call("engage-estop", serde_json::json!({"reason": "overtake"}))
                .unwrap()
        }),
    )
    .await
    .unwrap();
    assert_eq!(overtake["engaged"], true);
    assert!(
        latch_path.exists(),
        "overtaking engage must persist estop.latch"
    );
    bounded(
        "overtaking re-engage arrives at stand-in and is held",
        rcpd.estop_arrived.notified(),
    )
    .await;
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "re-engage must still be held before shutdown drain starts"
    );

    // 4. Trigger real daemon shutdown WITHOUT releasing estop_clear's response.
    //    Wait for drain to start, then release the held re-engage; the 1 s
    //    clear cutoff must cancel the held clear_sync, run RestoreOnOvertake,
    //    and deliver the owed estop to rcpd inside the 3 s drain before stop is
    //    set and before BoundPlane::serve returns.
    let mut serve_task = serve_task;
    let shutdown_started = Instant::now();
    stop_tx.send(()).unwrap();
    bounded("rcpd shutdown drain started", drain_started_rx)
        .await
        .expect("drain start seam notified");
    tokio::select! {
        res = &mut serve_task => panic!(
            "daemon serve exited before held re-engage was released (drain did not wait): {res:?}"
        ),
        _ = tokio::time::sleep(Duration::from_millis(50)) => {}
    }
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must still be unlatched when drain begins"
    );
    rcpd.release_estop.notify_one();

    bounded("daemon serve finishes with held clear cut off", serve_task)
        .await
        .unwrap()
        .expect("daemon BoundPlane::serve returned Ok");
    let shutdown_elapsed = shutdown_started.elapsed();
    assert!(
        shutdown_elapsed < Duration::from_secs(5),
        "daemon shutdown with held clear_sync must stay within the 5 s rcpd share, took {shutdown_elapsed:?}"
    );
    assert!(
        rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must be engaged before daemon exits even when estop_clear response is held past 3 s"
    );
    assert!(
        latch_path.exists(),
        "estop.latch must remain engaged on disk"
    );

    // Release the held response so the client task cleans up cleanly.
    rcpd.release_clear.notify_one();
    let _ = bounded("clear-estop call settles", clear_task).await;
    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_retries_transiently_failed_reengage_during_drain_and_leaves_rcpd_engaged()
{
    use std::sync::atomic::Ordering;

    const ROBOT_SEED_RETRY: u8 = 0x97;
    const DESK_SEED_RETRY: u8 = 0x98;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_RETRY),
        &[public(DESK_SEED_RETRY)],
    );
    // Hold estop_clear past the 1 s cutoff so RestoreOnOvertake runs during
    // shutdown drain, and fail the first re-engage estop with a JSON-RPC error
    // so the drain must retry it within the remaining 2 s drain window.
    let rcpd = StandInRcpd::start(true, false).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }
    let latch_path = config.estop_latch_file.clone();

    let (drain_started_tx, drain_started_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_RETRY,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_on_rcpd_drain_start_for_test(drain_started_tx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let desk = disabled_endpoint([DESK_SEED_RETRY; 32]).await;
    let (conn1, mut client1) = open_ops_client(&desk, robot_addr.clone()).await;
    let (conn2, mut client2) = open_ops_client(&desk, robot_addr).await;

    // 1. Engage e-stop and wait for stand-in rcpd to latch.
    let engaged = bounded(
        "initial engage-estop",
        tokio::task::spawn_blocking(move || {
            let res = client1.call("engage-estop", serde_json::json!({})).unwrap();
            (client1, res)
        }),
    )
    .await
    .unwrap();
    let mut client1 = engaged.0;
    assert_eq!(engaged.1["engaged"], true);
    bounded(
        "initial estop reaches rcpd",
        rcpd.estop_completed.notified(),
    )
    .await;
    assert_eq!(rcpd.estop_calls.load(Ordering::SeqCst), 1);

    // 2. Start clear-estop; estop_clear reaches rcpd and clears it, held until
    //    after daemon shutdown.
    let clear_task =
        tokio::task::spawn_blocking(move || client1.call("clear-estop", serde_json::json!({})));
    bounded("estop_clear reaches rcpd", rcpd.clear_arrived.notified()).await;
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "stand-in rcpd observed estop_clear"
    );

    // 3. Hold and fail the next estop call so the overtaking engage-estop's
    //    first delivery attempt cannot fail or retry before shutdown drain.
    rcpd.hold_next_estop.store(true, Ordering::SeqCst);
    rcpd.fail_next_estop.store(true, Ordering::SeqCst);
    let overtake = bounded(
        "overtaking engage-estop",
        tokio::task::spawn_blocking(move || {
            client2
                .call("engage-estop", serde_json::json!({"reason": "overtake"}))
                .unwrap()
        }),
    )
    .await
    .unwrap();
    assert_eq!(overtake["engaged"], true);
    assert!(latch_path.exists());
    bounded(
        "overtaking re-engage arrives at stand-in and is held",
        rcpd.estop_arrived.notified(),
    )
    .await;
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "re-engage must still be held before shutdown starts"
    );
    assert_eq!(
        rcpd.estop_calls.load(Ordering::SeqCst),
        1,
        "re-engage must not have completed before shutdown starts"
    );

    // 4. Trigger real daemon shutdown and wait for RcpdEstop::shut_down() to
    //    enter its drain loop before releasing the held re-engage to fail once.
    let shutdown_started = Instant::now();
    stop_tx.send(()).unwrap();
    bounded("conn1 closed by shutdown", conn1.closed()).await;
    bounded("conn2 closed by shutdown", conn2.closed()).await;
    bounded("rcpd shutdown drain started", drain_started_rx)
        .await
        .expect("drain start seam notified");
    assert!(
        !serve_task.is_finished(),
        "daemon must be blocked in shutdown drain while clear_sync and re-engage are held"
    );
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must still be unlatched when drain begins"
    );
    assert!(
        rcpd.fail_next_estop.load(Ordering::SeqCst),
        "transient failure must not have been consumed before drain"
    );
    assert_eq!(
        rcpd.estop_calls.load(Ordering::SeqCst),
        1,
        "no re-engage response may have been sent before drain"
    );

    // Release the held re-engage during drain: it receives the transient
    // JSON-RPC error (call #2), and Delivery::run must retry (call #3) and
    // latch rcpd within the drain before BoundPlane::serve exits.
    rcpd.release_estop.notify_one();
    bounded(
        "retried re-engage arrives at stand-in during drain",
        rcpd.estop_arrived.notified(),
    )
    .await;
    assert!(
        !serve_task.is_finished(),
        "retried re-engage must happen during shutdown drain before serve exits"
    );

    bounded(
        "daemon serve finishes after retrying transiently failed re-engage",
        serve_task,
    )
    .await
    .unwrap()
    .expect("daemon BoundPlane::serve returned Ok");
    let shutdown_elapsed = shutdown_started.elapsed();
    assert!(
        shutdown_elapsed < Duration::from_secs(5),
        "daemon shutdown with fail-once re-engage must stay within the 5 s rcpd share, took {shutdown_elapsed:?}"
    );
    assert!(
        !rcpd.fail_next_estop.load(Ordering::SeqCst),
        "transient failure must have been consumed during drain"
    );
    assert!(
        rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must be engaged before daemon exits after retrying a single transient failure during drain"
    );
    assert!(
        rcpd.estop_calls.load(Ordering::SeqCst) >= 3,
        "expected initial estop (1) + failed re-engage during drain (2) + retried re-engage during drain (3) (+ optional RestoreOnOvertake), got {}",
        rcpd.estop_calls.load(Ordering::SeqCst)
    );
    assert!(
        latch_path.exists(),
        "estop.latch must remain engaged on disk"
    );

    rcpd.release_clear.notify_one();
    let _ = bounded("clear-estop call settles", clear_task).await;
    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_drains_engage_estop_held_before_verb_entry() {
    use std::sync::atomic::Ordering;

    const ROBOT_SEED_AUTHZ: u8 = 0x99;
    const DESK_SEED_AUTHZ: u8 = 0x9A;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_AUTHZ),
        &[public(DESK_SEED_AUTHZ)],
    );
    let rcpd = StandInRcpd::start(false, false).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }
    let latch_path = config.estop_latch_file.clone();

    let (authz_entered_tx, authz_entered_rx) = oneshot::channel::<()>();
    let (authz_release_tx, authz_release_rx) = std::sync::mpsc::channel::<()>();
    let (drain_started_tx, drain_started_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_AUTHZ,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_hold_engage_authz_for_test(authz_entered_tx, authz_release_rx)
    .with_on_rcpd_drain_start_for_test(drain_started_tx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let desk = disabled_endpoint([DESK_SEED_AUTHZ; 32]).await;
    let (conn, mut client) = open_ops_client(&desk, robot_addr).await;

    // 1. Send engage-estop and pause the blocking ops worker inside
    //    PairingAuthorizer::authorize, BEFORE EngageEstopVerb::execute_with_caller.
    let engage_task = tokio::task::spawn_blocking(move || {
        client.call(
            "engage-estop",
            serde_json::json!({"reason": "held-before-verb-entry"}),
        )
    });
    bounded(
        "engage-estop reaches authz before verb entry",
        authz_entered_rx,
    )
    .await
    .expect("authz hold entered");
    assert!(
        !latch_path.exists(),
        "latch must not be persisted while held before verb entry"
    );
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must not be engaged while held before verb entry"
    );

    // 2. Trigger real daemon shutdown, wait for QUIC connection close and for
    //    RcpdEstop::shut_down() to enter its drain loop.
    stop_tx.send(()).unwrap();
    bounded("ops connection closed by shutdown", conn.closed()).await;
    bounded("rcpd shutdown drain started", drain_started_rx)
        .await
        .expect("drain start seam notified");
    assert!(
        !serve_task.is_finished(),
        "shutdown drain must NOT treat an engage-estop held before verb entry as idle"
    );

    // 3. Release the held worker during drain; it must enter EngageEstopVerb,
    //    persist estop.latch, and deliver estop to rcpd before serve exits.
    authz_release_tx.send(()).unwrap();

    bounded(
        "daemon serve finishes after draining held engage",
        serve_task,
    )
    .await
    .unwrap()
    .expect("daemon BoundPlane::serve returned Ok");
    let _ = bounded("engage-estop client call settles", engage_task).await;

    assert!(
        latch_path.exists(),
        "estop.latch must be persisted by the accepted engage-estop"
    );
    assert!(
        rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must receive the accepted engage-estop before graceful shutdown returns"
    );
    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_deletes_mcp_session_when_clear_sync_is_cut_off() {
    use std::sync::atomic::Ordering;

    const ROBOT_SEED_DEL: u8 = 0x9B;
    const DESK_SEED_DEL: u8 = 0x9C;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_DEL),
        &[public(DESK_SEED_DEL)],
    );
    let rcpd = StandInRcpd::start(true, false).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }

    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_DEL,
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

    let desk = disabled_endpoint([DESK_SEED_DEL; 32]).await;
    let (_conn1, mut client1) = open_ops_client(&desk, robot_addr.clone()).await;
    let (_conn2, mut client2) = open_ops_client(&desk, robot_addr).await;

    // 1. Engage e-stop so clear-estop commits locally and runs clear_sync.
    let engaged = bounded(
        "initial engage-estop",
        tokio::task::spawn_blocking(move || {
            let res = client1.call("engage-estop", serde_json::json!({})).unwrap();
            (client1, res)
        }),
    )
    .await
    .unwrap();
    let mut client1 = engaged.0;
    assert_eq!(engaged.1["engaged"], true);
    bounded(
        "initial estop reaches rcpd",
        rcpd.estop_completed.notified(),
    )
    .await;

    // 2. Start clear-estop; stand-in rcpd issues a session ID and holds the
    //    estop_clear response through the 1 s shutdown cutoff.
    let clear_task =
        tokio::task::spawn_blocking(move || client1.call("clear-estop", serde_json::json!({})));
    bounded("estop_clear reaches rcpd", rcpd.clear_arrived.notified()).await;
    let clear_sid = rcpd
        .clear_session_id
        .lock()
        .unwrap()
        .clone()
        .expect("stand-in rcpd recorded clear session ID");

    // 3. Overtake with engage-estop so cutoff runs RestoreOnOvertake too.
    let _overtake = bounded(
        "overtaking engage-estop",
        tokio::task::spawn_blocking(move || {
            client2
                .call("engage-estop", serde_json::json!({"reason": "overtake"}))
                .unwrap()
        }),
    )
    .await
    .unwrap();

    // 4. Trigger daemon shutdown WITHOUT releasing estop_clear; the cutoff must
    //    both restore rcpd and DELETE the issued clear MCP session before exit.
    let shutdown_started = Instant::now();
    stop_tx.send(()).unwrap();
    bounded("daemon serve finishes after cutoff + DELETE", serve_task)
        .await
        .unwrap()
        .expect("daemon BoundPlane::serve returned Ok");
    assert!(
        shutdown_started.elapsed() < Duration::from_secs(5),
        "shutdown must stay within the 5 s rcpd budget"
    );
    assert!(
        rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must be engaged before daemon exits"
    );
    let deleted = rcpd.deleted_sessions.lock().unwrap().clone();
    assert!(
        deleted.contains(&clear_sid),
        "cut-off clear MCP session {clear_sid} must be DELETEd during shutdown teardown; deleted={deleted:?}"
    );

    rcpd.release_clear.notify_one();
    let _ = bounded("clear-estop call settles", clear_task).await;
    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_drains_engage_estop_held_before_decode_after_frame_read() {
    use std::sync::atomic::Ordering;

    const ROBOT_SEED_PREDECODE: u8 = 0x9B;
    const DESK_SEED_PREDECODE: u8 = 0x9C;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_PREDECODE),
        &[public(DESK_SEED_PREDECODE)],
    );
    let rcpd = StandInRcpd::start(false, false).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let (drain_started_tx, drain_started_rx) = oneshot::channel::<()>();
    let (before_decode_entered_tx, before_decode_entered_rx) = oneshot::channel::<()>();
    let (before_decode_release_tx, before_decode_release_rx) = std::sync::mpsc::channel::<()>();
    let before_decode_gate = Arc::new(std::sync::Mutex::new(Some((
        before_decode_entered_tx,
        before_decode_release_rx,
    ))));
    let before_decode_hook: Arc<dyn Fn() + Send + Sync> = Arc::new(move || {
        if let Some((entered, release)) = before_decode_gate.lock().unwrap().take() {
            let _ = entered.send(());
            let _ = release.recv();
        }
    });

    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_PREDECODE,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_on_rcpd_drain_start_for_test(drain_started_tx)
    .with_before_decode_for_test(before_decode_hook);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let mut serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    let desk = disabled_endpoint([DESK_SEED_PREDECODE; 32]).await;
    let (_conn, mut client) = open_ops_client(&desk, robot_addr).await;

    // 1. Send engage-estop so its frame is read by the daemon, then held
    //    before decode (where per-frame `on_frame_read` previously ran).
    let engage_task = tokio::task::spawn_blocking(move || {
        client.call(
            "engage-estop",
            serde_json::json!({"reason": "pre-decode-during-shutdown"}),
        )
    });
    bounded(
        "engage-estop frame read and paused before decode",
        before_decode_entered_rx,
    )
    .await
    .expect("before_decode hook entered");

    // 2. Start daemon shutdown while the received engage-estop frame is still
    //    held before decode. The drain must NOT observe the session as idle.
    stop_tx.send(()).unwrap();
    bounded("rcpd shutdown drain started", drain_started_rx)
        .await
        .expect("drain start seam notified");
    tokio::select! {
        res = &mut serve_task => panic!(
            "daemon serve exited while received engage-estop was held before decode (drain saw idle): {res:?}"
        ),
        _ = tokio::time::sleep(Duration::from_millis(50)) => {}
    }
    assert!(
        !rcpd.estopped.load(Ordering::SeqCst),
        "rcpd should not be engaged yet while engage-estop is paused before decode"
    );

    // 3. Release the paused worker; engage-estop must decode, execute, and
    //    deliver estop to rcpd before daemon shutdown returns.
    before_decode_release_tx.send(()).unwrap();
    bounded(
        "daemon serve finishes after draining pre-decode engage",
        serve_task,
    )
    .await
    .unwrap()
    .expect("daemon BoundPlane::serve returned Ok");

    assert!(
        rcpd.estopped.load(Ordering::SeqCst),
        "rcpd must be engaged before shutdown returns"
    );
    assert!(
        rcpd.estop_calls.load(Ordering::SeqCst) >= 1,
        "rcpd must have received the estop call"
    );

    let _ = bounded("engage-estop client settles", engage_task).await;
    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
async fn daemon_shutdown_with_idle_open_ops_session_does_not_hold_drain() {
    const ROBOT_SEED_IDLE: u8 = 0x9D;
    const DESK_SEED_IDLE: u8 = 0x9E;

    let root = tempfile::tempdir().unwrap();
    provision(
        root.path(),
        public(ROBOT_SEED_IDLE),
        &[public(DESK_SEED_IDLE)],
    );
    let rcpd = StandInRcpd::start(false, false).await;
    let mut config = RemotedConfig::from_state_root(root.path(), RelayConfig::Disabled, false);
    config.rcp.addr = rcpd.addr;
    std::fs::write(&config.rcp.token_file, "CERULION_RCP_TOKEN=test-token\n").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(
            &config.rcp.token_file,
            std::fs::Permissions::from_mode(0o600),
        )
        .unwrap();
    }

    let (drain_started_tx, drain_started_rx) = oneshot::channel::<()>();
    let bound = bounded(
        "bind daemon plane",
        config.daemon_plane().bind(&MemoryKeys {
            seed: ROBOT_SEED_IDLE,
        }),
    )
    .await
    .expect("daemon plane binds")
    .with_on_rcpd_drain_start_for_test(drain_started_tx);
    let robot_addr = loopback_addr(bound.endpoint_id(), &bound.bound_sockets());

    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let serve_task = tokio::spawn(async move {
        bound
            .serve(async move {
                let _ = stop_rx.await;
            })
            .await
    });

    // Open an ops client and complete handshake, leaving the server's blocking
    // worker parked in `read_frame` while holding its session admission guard.
    let desk = disabled_endpoint([DESK_SEED_IDLE; 32]).await;
    let (_conn, _idle_client) = open_ops_client(&desk, robot_addr).await;

    stop_tx.send(()).unwrap();
    bounded("rcpd shutdown drain started", drain_started_rx)
        .await
        .expect("drain start seam notified");
    let drain_started = Instant::now();
    bounded("daemon serve finishes with idle ops session", serve_task)
        .await
        .unwrap()
        .expect("daemon BoundPlane::serve returned Ok");
    let drain_elapsed = drain_started.elapsed();
    assert!(
        drain_elapsed < Duration::from_secs(1),
        "idle open ops session must release its admission guard promptly on endpoint.close() \
         instead of holding the 3 s drain; drain_elapsed={drain_elapsed:?}"
    );

    bounded("desk close", desk.close()).await;
    rcpd.stop().await;
}
