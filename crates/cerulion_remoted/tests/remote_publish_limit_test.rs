// SPDX-License-Identifier: AGPL-3.0-only
//! Loopback ops-plane integration tests for the 500 ms remote publish limit,
//! connection-close cancellation, and half-closed stream safety.

use std::future::Future;
use std::io::Write;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerud::client::OpsClient;
use cerud::lease::ControlLease;
use cerud::receipt::{read_all, ReceiptOutcome};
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
    let transport = TransportManager::get_or_init().expect("process transport");
    assert!(
        !transport
            .list_topics()
            .expect("list topics")
            .iter()
            .any(|t| t == &topic),
        "test topic must not exist before topic-publish starts"
    );

    let conn = bounded("dial ops", dial(&desk_ep, robot_addr, alpn::OPS))
        .await
        .expect("dial ok");
    let (send, recv) = bounded("open bi", open_frame_stream(&conn))
        .await
        .expect("open bi ok");

    let args = json!({
        "topic": topic,
        "type": "std_msgs/String",
        "message": {"data": "should-not-publish"},
        "times": 1,
        "wait_subscribers_s": 5.0,
    });
    let digest = cerud::receipt::args_digest(&args);
    let client_task = tokio::task::spawn_blocking(move || {
        let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
        client.call("topic-publish", args)
    });

    // Wait until remoted has logged the intent receipt AND opened the publisher
    // service on local SHM (observable via `list_topics` without attaching a
    // subscriber). Together with the in-flight client call and absence of any
    // completion receipt, this confirms execution entered the subscriber wait
    // before we close the connection.
    let wait_deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let receipts = publish_receipts(dir.path());
        let has_intent = receipts
            .iter()
            .any(|(d, o)| *d == digest && *o == ReceiptOutcome::Intent);
        let topic_opened = transport
            .list_topics()
            .expect("list topics")
            .iter()
            .any(|t| t == &topic);
        if has_intent && topic_opened {
            break;
        }
        assert!(
            Instant::now() < wait_deadline,
            "topic-publish never entered the subscriber wait before close (has_intent={has_intent}, topic_opened={topic_opened})"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(
        !client_task.is_finished(),
        "topic-publish returned before the client connection was closed"
    );
    let pre_close_receipts = publish_receipts(dir.path());
    assert!(
        !pre_close_receipts
            .iter()
            .any(|(d, o)| *d == digest && *o != ReceiptOutcome::Intent),
        "topic-publish must not record a completion receipt before close: {pre_close_receipts:?}"
    );

    conn.close(0u32.into(), b"client closed during wait");
    drop(conn);
    desk_ep.close().await;

    // Wait for the client call to observe the closed connection and for remoted
    // to write the non-Ok completion receipt, confirming the subscriber wait
    // aborted on disconnect.
    let client_res = bounded("client stop", client_task)
        .await
        .expect("client task joined");
    assert!(
        client_res.is_err(),
        "client call must return Err on disconnect during subscriber wait, got {client_res:?}"
    );

    let receipt_deadline = Instant::now() + Duration::from_secs(5);
    let mut completion = None;
    while completion.is_none() && Instant::now() < receipt_deadline {
        completion = publish_receipts(dir.path())
            .into_iter()
            .find(|(d, o)| *d == digest && *o != ReceiptOutcome::Intent)
            .map(|(_, o)| o);
        if completion.is_none() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }
    assert!(
        matches!(completion, Some(ReceiptOutcome::Error(_))),
        "expected an Error completion receipt after disconnect during wait, got {completion:?}"
    );
    let all_receipts = publish_receipts(dir.path());
    assert!(
        !all_receipts
            .iter()
            .any(|(d, o)| *d == digest && matches!(o, ReceiptOutcome::Ok)),
        "remoted must not record ReceiptOutcome::Ok for the cancelled publish: {all_receipts:?}"
    );

    // Attach a subscriber after close and ensure zero frames arrive.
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
    // A separate subscriber records each arrival on its own thread, so a frame
    // is stamped when it arrives, not when this test next polls.
    let log = FrameLog::start(&topic);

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
    assert!(
        log.wait_for_first(Duration::from_secs(5)).await,
        "expected at least one initial frame"
    );

    conn.close(0u32.into(), b"client closed mid-publish");
    drop(conn);
    desk_ep.close().await;

    // Drain through the rest of the 500 ms window + margin.
    tokio::time::sleep(Duration::from_millis(800)).await;
    let received = log.finish().len();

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

    // Accept uni streams on the client and count them. The robot opens one uni
    // stream for its 1-byte liveness probe, so a request that skipped the probe
    // leaves this count at 0. The QUIC stack acknowledges the stream either way.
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

    let probe_conn = conn.clone();
    let probes = Arc::new(AtomicUsize::new(0));
    let probes_c = Arc::clone(&probes);
    let probe_accept = tokio::spawn(async move {
        while let Ok(mut uni) = probe_conn.accept_uni().await {
            probes_c.fetch_add(1, Ordering::Relaxed);
            let _ = uni.read_to_end(16).await;
        }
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

    probe_accept.abort();
    assert_eq!(reply["frames"], 1);
    assert_eq!(
        probes.load(Ordering::Relaxed),
        1,
        "the robot must send exactly one liveness probe for a request aged by the 200 ms wait"
    );
}

/// A separate subscriber that records when each frame on a topic arrived, on
/// its own thread (same shape as the bench file's FrameLog).
struct FrameLog {
    arrivals: Arc<Mutex<Vec<Instant>>>,
    done: Arc<AtomicBool>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl FrameLog {
    fn start(topic: &str) -> Self {
        let topic = topic.to_string();
        let arrivals = Arc::new(Mutex::new(Vec::new()));
        let done = Arc::new(AtomicBool::new(false));
        let ready = Arc::new(AtomicBool::new(false));
        let (a, d, r) = (Arc::clone(&arrivals), Arc::clone(&done), Arc::clone(&ready));
        let handle = std::thread::spawn(move || {
            let manager = TransportManager::get_or_init().expect("process transport");
            let sub = manager
                .create_subscriber(&topic)
                .expect("create subscriber");
            r.store(true, Ordering::Release);
            while !d.load(Ordering::Relaxed) {
                let _ = sub.try_receive(|_| a.lock().unwrap().push(Instant::now()));
                std::thread::sleep(Duration::from_micros(500));
            }
            loop {
                let mut got = false;
                let _ = sub.try_receive(|_| {
                    got = true;
                    a.lock().unwrap().push(Instant::now());
                });
                if !got {
                    break;
                }
            }
        });
        let until = Instant::now() + Duration::from_secs(5);
        while !ready.load(Ordering::Acquire) && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(1));
        }
        assert!(ready.load(Ordering::Acquire), "subscriber did not attach");
        Self {
            arrivals,
            done,
            handle: Some(handle),
        }
    }

    fn snapshot(&self) -> Vec<Instant> {
        self.arrivals.lock().unwrap().clone()
    }

    async fn wait_for_first(&self, bound: Duration) -> bool {
        let deadline = Instant::now() + bound;
        while self.snapshot().is_empty() && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        !self.snapshot().is_empty()
    }

    fn finish(mut self) -> Vec<Instant> {
        self.done.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
        self.snapshot()
    }
}

/// Offsets after the first message at which the stop is sent, one per run.
const STOP_OFFSETS_MS: [u64; 10] = [0, 3, 8, 14, 17, 25, 50, 100, 170, 250];

/// Messages after the stop, and the last one's delay after the stop, or
/// `none`. `stop_at` is taken just before the stop is sent.
fn after_stop(arrivals: &[Instant], stop_at: Instant) -> (usize, String) {
    let after: Vec<&Instant> = arrivals.iter().filter(|t| **t >= stop_at).collect();
    let last = after
        .last()
        .map(|t| format!("{:.2}", t.duration_since(stop_at).as_secs_f64() * 1000.0))
        .unwrap_or_else(|| "none".to_string());
    (after.len(), last)
}

/// Write one line straight to stdout. libtest captures `println!` but not a
/// direct write to stdout, so this line shows for a passing test.
fn print_measurement(line: &str) {
    let mut out = std::io::stdout();
    let _ = writeln!(out, "{line}");
    let _ = out.flush();
}

async fn call_verb_on(
    conn: &cerulion_link::Connection,
    verb: &'static str,
    args: serde_json::Value,
) -> Result<serde_json::Value, String> {
    let (send, recv) = bounded("open bi", open_frame_stream(conn))
        .await
        .expect("open bi ok");
    tokio::task::spawn_blocking(move || {
        let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv))
            .map_err(|e| e.to_string())?;
        client.call(verb, args).map_err(|e| e.to_string())
    })
    .await
    .expect("call task joined")
}

fn publish_31_args(topic: &str) -> serde_json::Value {
    json!({
        "topic": topic,
        "type": "std_msgs/String",
        "message": {"data": "tick"},
        "times": 31,
        "rate_hz": 60.0,
        "wait_subscribers_s": 5.0,
    })
}

/// Server-side receipts for `topic-publish` calls, in order: `(args_digest, outcome)`.
fn publish_receipts(dir: &Path) -> Vec<(String, ReceiptOutcome)> {
    read_all(&dir.join("receipts.log"))
        .expect("read receipts")
        .into_iter()
        .filter(|r| r.verb == "topic-publish")
        .map(|r| (r.args_digest, r.outcome))
        .collect()
}

/// The e-stop mid-publish, 31 messages at 60 Hz, 10 runs, e-stop sent 0-250 ms
/// after the first message. Prints how many messages arrived after the e-stop
/// was sent and the last one's delay. Skipped on macOS, where late sleep
/// wakeups can make the 550 ms cut-off end a run first.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[cfg_attr(
    target_os = "macos",
    ignore = "timing print for Linux CI; on macOS late sleep wakeups can make the 550 ms cut-off end a run before the e-stop"
)]
async fn estop_mid_publish_prints_messages_after_the_estop() {
    let dir = tempfile::tempdir().unwrap();
    let robot_ep = disabled_endpoint([0x63; 32]).await;
    let desk_ep = disabled_endpoint([0x64; 32]).await;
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

    for (run, &offset_ms) in STOP_OFFSETS_MS.iter().enumerate() {
        let topic = format!("/remote_limit/estop_print_{}/{run}", std::process::id());
        let log = FrameLog::start(&topic);
        let conn = bounded("dial ops", dial(&desk_ep, robot_addr.clone(), alpn::OPS))
            .await
            .expect("dial ok");
        // The e-stop goes over its own ops connection, so the publish call on
        // the first connection cannot hold it up.
        let estop_conn = bounded(
            "dial ops for e-stop",
            dial(&desk_ep, robot_addr.clone(), alpn::OPS),
        )
        .await
        .expect("dial ok");
        let args = publish_31_args(&topic);
        let call_conn = conn.clone();
        let call =
            tokio::spawn(async move { call_verb_on(&call_conn, "topic-publish", args).await });

        assert!(
            log.wait_for_first(Duration::from_secs(5)).await,
            "run {run}: no first frame"
        );
        let first = log.snapshot()[0];
        let send_at = first + Duration::from_millis(offset_ms);
        while Instant::now() < send_at {
            tokio::time::sleep(Duration::from_micros(200)).await;
        }
        let stop_at = Instant::now();
        let estop = call_verb_on(&estop_conn, "engage-estop", json!({})).await;
        assert!(estop.is_ok(), "run {run}: engage-estop failed: {estop:?}");

        let reply = tokio::time::timeout(Duration::from_secs(5), call)
            .await
            .expect("publish reply within 5 s")
            .expect("publish task joined");
        tokio::time::sleep(Duration::from_millis(300)).await;
        let arrivals = log.finish();
        let (count, last) = after_stop(&arrivals, stop_at);
        print_measurement(&format!(
            "remote_publish_stop_time estop run={run} offset_ms={offset_ms} frames={} frames_after_stop={count} last_frame_after_stop_ms={last}",
            arrivals.len()
        ));
        assert!(
            arrivals.len() < 31,
            "run {run}: e-stop mid-publish must stop before all 31 messages (got {})",
            arrivals.len()
        );
        let reply_text = format!("{reply:?}");
        assert!(
            reply_text.contains("e-stop engaged after"),
            "run {run}: expected the e-stop stop reason, got {reply_text}"
        );
        estop_conn.close(0u32.into(), b"done");
        // An ops connection serves one call, so clear the e-stop over a new one.
        let clear_conn = bounded(
            "dial ops to clear e-stop",
            dial(&desk_ep, robot_addr.clone(), alpn::OPS),
        )
        .await
        .expect("dial ok");
        let cleared = call_verb_on(&clear_conn, "clear-estop", json!({})).await;
        clear_conn.close(0u32.into(), b"done");
        assert!(
            cleared.is_ok(),
            "run {run}: clear-estop failed: {cleared:?}"
        );
        conn.close(0u32.into(), b"done");
    }

    let _ = stop_tx.send(());
    let _ = bounded("server stop", server).await;
    robot_ep.close().await;
    desk_ep.close().await;
}

/// The client disconnect mid-publish, 31 messages at 60 Hz, 10 runs, the
/// client connection closed 0-250 ms after the first message. Prints how many
/// messages arrived after the close was sent and the last one's delay. The
/// disconnected client cannot read the reply, so the stop reason is checked
/// on the server: the receipt for that publish must record an error, and the
/// last message must arrive well before the 550 ms cut-off could have ended
/// the run (no e-stop is engaged in this test). Skipped on macOS, where late
/// sleep wakeups can make the 550 ms cut-off end a run first.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[cfg_attr(
    target_os = "macos",
    ignore = "timing print for Linux CI; on macOS late sleep wakeups can make the 550 ms cut-off end a run before the disconnect"
)]
async fn disconnect_mid_publish_prints_messages_after_the_close() {
    let dir = tempfile::tempdir().unwrap();
    let robot_ep = disabled_endpoint([0x65; 32]).await;
    let desk_ep = disabled_endpoint([0x66; 32]).await;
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

    for (run, &offset_ms) in STOP_OFFSETS_MS.iter().enumerate() {
        let topic = format!(
            "/remote_limit/disconnect_print_{}/{run}",
            std::process::id()
        );
        let log = FrameLog::start(&topic);
        let conn = bounded("dial ops", dial(&desk_ep, robot_addr.clone(), alpn::OPS))
            .await
            .expect("dial ok");
        let (send, recv) = bounded("open bi", open_frame_stream(&conn))
            .await
            .expect("open bi ok");
        let args = publish_31_args(&topic);
        let digest = cerud::receipt::args_digest(&args);
        let client_task = tokio::task::spawn_blocking(move || {
            let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
            client
                .call("topic-publish", args)
                .map(|_| "ok".to_string())
                .unwrap_or_else(|e| format!("{e:?}"))
        });

        assert!(
            log.wait_for_first(Duration::from_secs(5)).await,
            "run {run}: no first frame"
        );
        let first = log.snapshot()[0];
        let close_at = first + Duration::from_millis(offset_ms);
        while Instant::now() < close_at {
            tokio::time::sleep(Duration::from_micros(200)).await;
        }
        let stop_at = Instant::now();
        conn.close(0u32.into(), b"client closed mid-publish");
        drop(conn);

        let reply = bounded("client stop", client_task)
            .await
            .unwrap_or_else(|e| format!("join {e}"));
        tokio::time::sleep(Duration::from_millis(900)).await;
        let arrivals = log.finish();
        let (count, last) = after_stop(&arrivals, stop_at);
        print_measurement(&format!(
            "remote_publish_stop_time disconnect run={run} offset_ms={offset_ms} frames={} frames_after_stop={count} last_frame_after_stop_ms={last}",
            arrivals.len()
        ));
        assert!(
            arrivals.len() < 31,
            "run {run}: closing the client connection mid-publish must stop before all 31 messages (got {})",
            arrivals.len()
        );
        // Wait for the server to record the outcome.
        let mut outcome = None;
        let until = Instant::now() + Duration::from_secs(5);
        while outcome.is_none() && Instant::now() < until {
            outcome = publish_receipts(dir.path())
                .into_iter()
                .find(|(d, o)| *d == digest && *o != ReceiptOutcome::Intent)
                .map(|(_, o)| o);
            if outcome.is_none() {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        }
        assert!(
            matches!(outcome, Some(ReceiptOutcome::Error(_))),
            "run {run}: the server receipt for this publish must record an error, got {outcome:?} (client saw {reply})"
        );
        let span_ms = arrivals
            .last()
            .map(|t| t.duration_since(first).as_secs_f64() * 1000.0)
            .unwrap_or(0.0);
        assert!(
            span_ms < 450.0,
            "run {run}: the last message arrived {span_ms:.2} ms after the first, too close to the 550 ms cut-off to rule it out"
        );
    }

    let _ = stop_tx.send(());
    let _ = bounded("server stop", server).await;
    robot_ep.close().await;
    desk_ep.close().await;
}
