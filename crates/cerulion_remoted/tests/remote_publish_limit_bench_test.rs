// SPDX-License-Identifier: AGPL-3.0-only
//! Link bench for the remote `topic-publish` limits: link cuts, e-stop, added
//! delay and packet loss, and an ops client that calls the way an MCP client
//! does (one bidi stream per call, reply read, then close). It is NOT the MCP
//! client itself.
//!
//! Marked `#[ignore]` so normal CI runs stay fast. Run explicitly with:
//! `cargo test -p cerulion_remoted --test remote_publish_limit_bench_test -- --ignored --nocapture --test-threads=1`
//!
//! Every case counts frames with a separate subscriber on the robot's process
//! transport rather than trusting the RPC reply alone. Each `[bench]` line is
//! one run.

use std::future::Future;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerud::client::OpsClient;
use cerud::lease::ControlLease;
use cerulion_core::TransportManager;
use cerulion_link::{
    alpn, build_endpoint, dial, direct_addr, open_frame_stream, Endpoint, EndpointAddr,
    EndpointConfig, QuicOpsStream, RelayConfig,
};
use cerulion_pairing::format::{AccountId, PrincipalKind, PublicKey, RobotId, RootSet};
use cerulion_pairing::verify::TrustStore;
use cerulion_remoted::pairing_verbs::SharedCodePairSessions;
use cerulion_remoted::{
    handle_accepted_planes, OpsServing, PairingAuthorizer, RemotedClock, SharedTrust,
};
use ed25519_dalek::SigningKey;
use serde_json::{json, Value};
use serial_test::serial;
use tokio::net::UdpSocket;

const RUNS_PER_CASE: usize = 3;
const STEP_TIMEOUT: Duration = Duration::from_secs(20);
const T_NOW: u64 = 1_000_000_000_000;
const ROBOT_ID: RobotId = RobotId([0x41; 32]);
const OWNER: AccountId = AccountId([0x42; 32]);
const CHASSIS: [u8; 32] = [0x43; 32];
const MAC_KEY: &[u8] = b"remote-publish-limit-bench-mac-key";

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

fn loopback_of(bound: &[SocketAddr]) -> Vec<SocketAddr> {
    bound
        .iter()
        .map(|a| {
            if a.ip().is_unspecified() {
                match a {
                    SocketAddr::V4(v4) => SocketAddr::from((Ipv4Addr::LOCALHOST, v4.port())),
                    SocketAddr::V6(v6) => SocketAddr::from((Ipv6Addr::LOCALHOST, v6.port())),
                }
            } else {
                *a
            }
        })
        .collect()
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
    desk_keys: &[[u8; 32]],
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
    for key in desk_keys {
        index.bind(PublicKey(*key), OWNER);
    }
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
            "cerulion-remoted-bench",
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

/// Userspace UDP forwarder between the desk and the robot on loopback. It can
/// drop one or both directions, add a one-way delay and drop a share of
/// packets, without root or `tc netem`.
struct UdpLinkProxy {
    client_facing: SocketAddr,
    drop_c2r: Arc<AtomicBool>,
    drop_r2c: Arc<AtomicBool>,
    delay_ms: Arc<AtomicU64>,
    loss_pct: Arc<AtomicU64>,
    forwarded: Arc<AtomicUsize>,
    dropped: Arc<AtomicUsize>,
    stop: Option<tokio::sync::oneshot::Sender<()>>,
}

impl UdpLinkProxy {
    async fn start(robot: SocketAddr) -> Self {
        let client_sock = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let robot_sock = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let client_facing = client_sock.local_addr().unwrap();
        let drop_c2r = Arc::new(AtomicBool::new(false));
        let drop_r2c = Arc::new(AtomicBool::new(false));
        let delay_ms = Arc::new(AtomicU64::new(0));
        let loss_pct = Arc::new(AtomicU64::new(0));
        let forwarded = Arc::new(AtomicUsize::new(0));
        let dropped = Arc::new(AtomicUsize::new(0));
        let last_client: Arc<Mutex<Option<SocketAddr>>> = Arc::new(Mutex::new(None));
        let (stop_tx, mut stop_rx) = tokio::sync::oneshot::channel();

        let cs = Arc::clone(&client_sock);
        let rs = Arc::clone(&robot_sock);
        let dc2r = Arc::clone(&drop_c2r);
        let dr2c = Arc::clone(&drop_r2c);
        let dms = Arc::clone(&delay_ms);
        let lpct = Arc::clone(&loss_pct);
        let fwd = Arc::clone(&forwarded);
        let drp = Arc::clone(&dropped);
        let lc = Arc::clone(&last_client);
        tokio::spawn(async move {
            let mut cbuf = vec![0u8; 65536];
            let mut rbuf = vec![0u8; 65536];
            let mut rng: u64 = 0x9e37_79b9_7f4a_7c15;
            loop {
                tokio::select! {
                    _ = &mut stop_rx => break,
                    res = cs.recv_from(&mut cbuf) => {
                        let Ok((n, from)) = res else { break };
                        *lc.lock().unwrap() = Some(from);
                        rng ^= rng << 13;
                        rng ^= rng >> 7;
                        rng ^= rng << 17;
                        let loss = lpct.load(Ordering::Relaxed);
                        if dc2r.load(Ordering::Relaxed) || (loss > 0 && rng % 100 < loss) {
                            drp.fetch_add(1, Ordering::Relaxed);
                            continue;
                        }
                        fwd.fetch_add(1, Ordering::Relaxed);
                        let payload = cbuf[..n].to_vec();
                        let d = dms.load(Ordering::Relaxed);
                        let out = Arc::clone(&rs);
                        if d == 0 {
                            let _ = out.send_to(&payload, robot).await;
                        } else {
                            tokio::spawn(async move {
                                tokio::time::sleep(Duration::from_millis(d)).await;
                                let _ = out.send_to(&payload, robot).await;
                            });
                        }
                    }
                    res = rs.recv_from(&mut rbuf) => {
                        let Ok((n, _from)) = res else { break };
                        rng ^= rng << 13;
                        rng ^= rng >> 7;
                        rng ^= rng << 17;
                        let loss = lpct.load(Ordering::Relaxed);
                        if dr2c.load(Ordering::Relaxed) || (loss > 0 && rng % 100 < loss) {
                            drp.fetch_add(1, Ordering::Relaxed);
                            continue;
                        }
                        let Some(dest) = *lc.lock().unwrap() else { continue };
                        fwd.fetch_add(1, Ordering::Relaxed);
                        let payload = rbuf[..n].to_vec();
                        let d = dms.load(Ordering::Relaxed);
                        let out = Arc::clone(&cs);
                        if d == 0 {
                            let _ = out.send_to(&payload, dest).await;
                        } else {
                            tokio::spawn(async move {
                                tokio::time::sleep(Duration::from_millis(d)).await;
                                let _ = out.send_to(&payload, dest).await;
                            });
                        }
                    }
                }
            }
        });

        Self {
            client_facing,
            drop_c2r,
            drop_r2c,
            delay_ms,
            loss_pct,
            forwarded,
            dropped,
            stop: Some(stop_tx),
        }
    }

    fn cut_both_ways(&self) {
        self.drop_c2r.store(true, Ordering::Relaxed);
        self.drop_r2c.store(true, Ordering::Relaxed);
    }

    fn cut_client_to_robot(&self) {
        self.drop_c2r.store(true, Ordering::Relaxed);
    }

    fn cut_robot_to_client(&self) {
        self.drop_r2c.store(true, Ordering::Relaxed);
    }

    fn impair(&self, one_way_delay_ms: u64, loss_pct: u64) {
        self.delay_ms.store(one_way_delay_ms, Ordering::Relaxed);
        self.loss_pct.store(loss_pct, Ordering::Relaxed);
    }
}

impl Drop for UdpLinkProxy {
    fn drop(&mut self) {
        if let Some(tx) = self.stop.take() {
            let _ = tx.send(());
        }
    }
}

/// A separate subscriber that records when each frame on `topic` arrived.
struct FrameLog {
    arrivals: Arc<Mutex<Vec<Instant>>>,
    done: Arc<AtomicBool>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl FrameLog {
    fn start(topic: &str) -> Self {
        Self::start_after(topic, Duration::ZERO)
    }

    fn start_after(topic: &str, delay: Duration) -> Self {
        let topic = topic.to_string();
        let arrivals = Arc::new(Mutex::new(Vec::new()));
        let done = Arc::new(AtomicBool::new(false));
        let ready = Arc::new(AtomicBool::new(false));
        let a = Arc::clone(&arrivals);
        let d = Arc::clone(&done);
        let r = Arc::clone(&ready);
        let handle = std::thread::spawn(move || {
            if !delay.is_zero() {
                std::thread::sleep(delay);
            }
            let manager = TransportManager::get_or_init().expect("process transport");
            let sub = manager
                .create_subscriber(&topic)
                .expect("create subscriber");
            r.store(true, Ordering::Release);
            while !d.load(Ordering::Relaxed) {
                let _ = sub.try_receive(|_| a.lock().unwrap().push(Instant::now()));
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        if delay.is_zero() {
            let until = Instant::now() + Duration::from_secs(5);
            while !ready.load(Ordering::Acquire) && Instant::now() < until {
                std::thread::sleep(Duration::from_millis(2));
            }
            assert!(ready.load(Ordering::Acquire), "subscriber did not attach");
        }
        Self {
            arrivals,
            done,
            handle: Some(handle),
        }
    }

    fn count(&self) -> usize {
        self.arrivals.lock().unwrap().len()
    }

    async fn wait_for_first(&self, bound: Duration) -> bool {
        let deadline = Instant::now() + bound;
        while self.count() == 0 && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        self.count() > 0
    }

    fn finish(mut self) -> Vec<Instant> {
        self.done.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
        self.arrivals.lock().unwrap().clone()
    }
}

/// One in-process robot plus a desk endpoint, joined by the UDP proxy.
struct Rig {
    _dir: tempfile::TempDir,
    robot_ep: Endpoint,
    desk_ep: Endpoint,
    estop_ep: Endpoint,
    proxy: UdpLinkProxy,
    desk_target: EndpointAddr,
    direct_target: EndpointAddr,
    stop_tx: Option<tokio::sync::oneshot::Sender<()>>,
    server: Option<tokio::task::JoinHandle<()>>,
}

impl Rig {
    async fn start(seed: u8) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let robot_ep = disabled_endpoint([seed; 32]).await;
        let desk_ep = disabled_endpoint([seed.wrapping_add(0x40); 32]).await;
        let estop_ep = disabled_endpoint([seed.wrapping_add(0x80); 32]).await;
        let (classify, ops) = build_ops_robot(
            dir.path(),
            *robot_ep.id().as_bytes(),
            &[*desk_ep.id().as_bytes(), *estop_ep.id().as_bytes()],
        );
        let robot_socks = loopback_of(&robot_ep.bound_sockets());
        let robot_v4 = *robot_socks
            .iter()
            .find(|a| a.is_ipv4())
            .expect("robot binds an IPv4 socket");
        let proxy = UdpLinkProxy::start(robot_v4).await;
        let desk_target = direct_addr(robot_ep.id(), [proxy.client_facing]);
        let direct_target = direct_addr(robot_ep.id(), robot_socks);
        let (stop_tx, stop_rx) = tokio::sync::oneshot::channel();
        let serve_ep = robot_ep.clone();
        let server = tokio::spawn(async move {
            serve_ops_until(&serve_ep, classify, ops, stop_rx).await;
        });
        Self {
            _dir: dir,
            robot_ep,
            desk_ep,
            estop_ep,
            proxy,
            desk_target,
            direct_target,
            stop_tx: Some(stop_tx),
            server: Some(server),
        }
    }

    /// Open one ops connection and one bidi stream through the proxy.
    async fn connect(&self) -> cerulion_link::Connection {
        bounded(
            "dial ops",
            dial(&self.desk_ep, self.desk_target.clone(), alpn::OPS),
        )
        .await
        .expect("dial ok")
    }

    /// Call one verb from a dedicated endpoint that only knows the direct
    /// loopback address (never the proxy), so proxy impairment cannot delay it.
    async fn direct_call(&self, verb: &'static str, args: Value) -> Result<Value, String> {
        let conn = bounded(
            "direct dial",
            dial(&self.estop_ep, self.direct_target.clone(), alpn::OPS),
        )
        .await
        .expect("direct dial ok");
        let out = call_on(&conn, verb, args).await;
        conn.close(0u32.into(), b"done");
        out
    }

    async fn stop(mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(());
        }
        // Close the robot endpoint first so any blackholed QUIC session drops its
        // HoldReason::Session immediately, then assert serve_planes exits cleanly.
        self.robot_ep.close().await;
        self.desk_ep.close().await;
        self.estop_ep.close().await;
        if let Some(server) = self.server.take() {
            let _ = bounded("server stop", server).await;
        }
    }
}

async fn call_on(
    conn: &cerulion_link::Connection,
    verb: &'static str,
    args: Value,
) -> Result<Value, String> {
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

fn publish_args(topic: &str, times: u64, rate_hz: f64, wait_s: f64) -> Value {
    json!({
        "topic": topic,
        "type": "std_msgs/String",
        "message": {"data": "bench"},
        "times": times,
        "rate_hz": rate_hz,
        "wait_subscribers_s": wait_s,
    })
}

fn ms_between(a: Instant, b: Instant) -> u128 {
    b.saturating_duration_since(a).as_millis()
}

fn span_ms(at: &[Instant]) -> u128 {
    match (at.first(), at.last()) {
        (Some(f), Some(l)) => ms_between(*f, *l),
        _ => 0,
    }
}

fn publish_local_frames(topic: &str, count: u64) {
    let walker = cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).unwrap();
    let running = AtomicBool::new(true);
    let req = cerulion_msgio::publish::PubRequest {
        topic,
        message: r#"{"data":"control"}"#,
        times: count,
        rate_hz: Some(50.0),
        wait_subscribers: Duration::from_secs(2),
    };
    let report = cerulion_msgio::publish::publish_message(
        &req,
        &walker,
        "std_msgs/String",
        &running,
        |_| (),
    )
    .expect("local control publish succeeds");
    assert_eq!(report.frames, count);
    assert!(
        report.subscribers >= 1,
        "control publish on {topic} saw 0 subscribers"
    );
}

fn verify_subscriber_control() {
    let topic = format!("/bench/control_count_{}", std::process::id());
    let log = FrameLog::start(&topic);
    publish_local_frames(&topic, 5);
    let deadline = Instant::now() + Duration::from_secs(3);
    while log.count() < 5 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(5));
    }
    let got = log.finish().len();
    eprintln!("[bench] control_subscriber expected=5 counted={got}");
    assert_eq!(got, 5, "subscriber control must count all 5 local frames");
}

fn verify_zero_frames_with_sentinel(topic: &str, log: FrameLog) -> usize {
    let before = log.count();
    publish_local_frames(topic, 1);
    let deadline = Instant::now() + Duration::from_secs(3);
    while log.count() < before + 1 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(5));
    }
    let total = log.finish().len();
    assert!(
        total > before,
        "post-case sentinel on {topic} was not received (before={before}, total={total})"
    );
    before
}

fn topic_for(case: &str, run: usize) -> String {
    format!("/bench/{case}_{run}_{}", std::process::id())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore = "link bench"]
async fn bench_link_cuts_during_wait_mid_publish_and_after_ack() {
    verify_subscriber_control();
    let cases = [
        "cut_wait_both",
        "cut_wait_client_to_robot",
        "cut_wait_robot_to_client",
        "cut_mid_publish_both",
        "cut_right_after_ack",
    ];
    for (ci, case) in cases.iter().enumerate() {
        for run in 0..RUNS_PER_CASE {
            let rig = Rig::start(0x10 + (ci * 4 + run) as u8).await;
            let topic = topic_for(case, run);
            let during_wait = case.starts_with("cut_wait_");
            // During the wait the subscriber attaches 250 ms in, after the cut,
            // so the wait runs past 100 ms and any frame sent later is counted.
            // Otherwise the subscriber is attached before publishing.
            let log = if during_wait {
                FrameLog::start_after(&topic, Duration::from_millis(250))
            } else {
                FrameLog::start(&topic)
            };
            if !during_wait {
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
            let conn = rig.connect().await;
            let (times, wait_s) = match *case {
                "cut_right_after_ack" => (6u64, 0.3f64),
                _ if during_wait => (6u64, 2.0f64),
                _ => (6u64, 0.0f64),
            };
            let args = publish_args(&topic, times, 10.0, wait_s);
            let call_conn = conn.clone();
            let call =
                tokio::spawn(async move { call_on(&call_conn, "topic-publish", args).await });
            let t_request = Instant::now();
            let cut_at;

            match *case {
                "cut_wait_both" | "cut_wait_client_to_robot" | "cut_wait_robot_to_client" => {
                    tokio::time::sleep(Duration::from_millis(150)).await;
                    match *case {
                        "cut_wait_both" => rig.proxy.cut_both_ways(),
                        "cut_wait_client_to_robot" => rig.proxy.cut_client_to_robot(),
                        _ => rig.proxy.cut_robot_to_client(),
                    }
                    cut_at = Some(Instant::now());
                    tokio::time::sleep(Duration::from_millis(3500)).await;
                }
                "cut_mid_publish_both" => {
                    assert!(
                        log.wait_for_first(Duration::from_secs(3)).await,
                        "no first frame"
                    );
                    rig.proxy.cut_both_ways();
                    cut_at = Some(Instant::now());
                    tokio::time::sleep(Duration::from_millis(1200)).await;
                }
                "cut_right_after_ack" => {
                    // The wait ends near 300 ms; the probe then runs and is
                    // acked, and the first frame follows the ack.
                    assert!(
                        log.wait_for_first(Duration::from_secs(3)).await,
                        "no first frame"
                    );
                    rig.proxy.cut_both_ways();
                    cut_at = Some(Instant::now());
                    tokio::time::sleep(Duration::from_millis(1200)).await;
                }
                _ => unreachable!(),
            }

            tokio::time::sleep(Duration::from_millis(300)).await;
            let arrivals = if during_wait {
                let got = verify_zero_frames_with_sentinel(&topic, log);
                assert_eq!(got, 0, "{case} run {run}: expected zero frames");
                Vec::new()
            } else {
                log.finish()
            };
            let reply = match tokio::time::timeout(Duration::from_secs(5), call).await {
                Ok(Ok(r)) => format!("{r:?}"),
                other => format!("{other:?}"),
            };
            let last_after_request = arrivals
                .last()
                .map(|l| ms_between(t_request, *l))
                .unwrap_or(0);
            let last_after_cut = match (cut_at, arrivals.last()) {
                (Some(c), Some(l)) => format!("{}", ms_between(c, *l)),
                _ => "none".to_string(),
            };
            eprintln!(
                "[bench] case={case} run={run} frames={} span_ms={} last_frame_after_request_ms={last_after_request} last_frame_after_cut_ms={last_after_cut} proxy_forwarded={} proxy_dropped={} reply={reply}",
                arrivals.len(),
                span_ms(&arrivals),
                rig.proxy.forwarded.load(Ordering::Relaxed),
                rig.proxy.dropped.load(Ordering::Relaxed),
            );
            if during_wait {
                assert_eq!(arrivals.len(), 0, "{case} run {run}: expected zero frames");
            } else {
                assert!(
                    !arrivals.is_empty() && arrivals.len() <= 6,
                    "{case} run {run}: frames={}",
                    arrivals.len()
                );
                assert!(
                    span_ms(&arrivals) <= 650,
                    "{case} run {run}: first-to-last {} ms exceeds 500 ms plus margin",
                    span_ms(&arrivals)
                );
            }
            call_conn_close(&conn);
            rig.stop().await;
        }
    }
}

fn call_conn_close(conn: &cerulion_link::Connection) {
    conn.close(0u32.into(), b"bench-done");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore = "link bench"]
async fn bench_estop_mid_publish_and_during_probe() {
    for (ci, case) in ["estop_mid_publish", "estop_during_probe"]
        .iter()
        .enumerate()
    {
        for run in 0..RUNS_PER_CASE {
            let rig = Rig::start(0x30 + (ci * 4 + run) as u8).await;
            let topic = topic_for(case, run);
            let during_probe = *case == "estop_during_probe";
            let conn = rig.connect().await;
            let t0 = Instant::now();
            let log = if during_probe {
                FrameLog::start_after(&topic, Duration::from_millis(250))
            } else {
                FrameLog::start(&topic)
            };
            if !during_probe {
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
            let args = publish_args(&topic, 6, 10.0, if during_probe { 0.5 } else { 0.0 });
            let call_conn = conn.clone();
            let call =
                tokio::spawn(async move { call_on(&call_conn, "topic-publish", args).await });

            let engaged_at;
            let mut probe_packet_seen_at: Option<Instant> = None;
            if during_probe {
                // Slow the proxy link at 120 ms (while still waiting for the subscriber
                // that attaches at 250 ms), then wait until the proxy deterministically
                // observes the probe packet entering the 400 ms one-way (800 ms RTT) delay.
                tokio::time::sleep(Duration::from_millis(120)).await;
                rig.proxy.impair(400, 0);
                let forwarded_before_probe = rig.proxy.forwarded.load(Ordering::Acquire);
                let probe_wait = Instant::now() + Duration::from_secs(3);
                while rig.proxy.forwarded.load(Ordering::Acquire) == forwarded_before_probe
                    && Instant::now() < probe_wait
                {
                    tokio::time::sleep(Duration::from_millis(2)).await;
                }
                assert!(
                    rig.proxy.forwarded.load(Ordering::Acquire) > forwarded_before_probe,
                    "estop_during_probe run {run}: never observed probe packet enter proxy"
                );
                probe_packet_seen_at = Some(Instant::now());
                engaged_at = Instant::now();
                let estop = rig.direct_call("engage-estop", json!({})).await;
                assert!(estop.is_ok(), "engage-estop failed: {estop:?}");
            } else {
                assert!(
                    log.wait_for_first(Duration::from_secs(3)).await,
                    "no first frame"
                );
                engaged_at = Instant::now();
                let estop = rig.direct_call("engage-estop", json!({})).await;
                assert!(estop.is_ok(), "engage-estop failed: {estop:?}");
            }
            let estop_done = Instant::now();
            rig.proxy.impair(0, 0);

            let reply = tokio::time::timeout(Duration::from_secs(5), call).await;
            let reply_at = Instant::now();
            tokio::time::sleep(Duration::from_millis(300)).await;
            let (frame_count, after_estop, first_frame_ms, last_frame_ms) = if during_probe {
                let got = verify_zero_frames_with_sentinel(&topic, log);
                (got, got, "none".to_string(), "none".to_string())
            } else {
                let arrivals = log.finish();
                let after = arrivals.iter().filter(|t| **t > engaged_at).count();
                let last_after_estop_ms = arrivals
                    .iter()
                    .filter(|t| **t > engaged_at)
                    .next_back()
                    .map(|t| format!("{:.2}", t.duration_since(engaged_at).as_secs_f64() * 1000.0))
                    .unwrap_or_else(|| "none".to_string());
                eprintln!(
                    "[bench] case={case} run={run} estop_frames_after={after} estop_last_frame_after_ms={last_after_estop_ms}"
                );
                let first = arrivals
                    .first()
                    .map(|t| ms_between(t0, *t).to_string())
                    .unwrap_or_else(|| "none".to_string());
                let last = arrivals
                    .last()
                    .map(|t| ms_between(t0, *t).to_string())
                    .unwrap_or_else(|| "none".to_string());
                (arrivals.len(), after, first, last)
            };
            let probe_ms = probe_packet_seen_at
                .map(|t| ms_between(t0, t).to_string())
                .unwrap_or_else(|| "none".to_string());
            eprintln!(
                "[bench] case={case} run={run} frames={frame_count} frames_after_estop_sent={after_estop} probe_in_flight_at_ms={probe_ms} estop_sent_at_ms={} estop_done_at_ms={} estop_round_trip_ms={} reply_at_ms={} first_frame_ms={first_frame_ms} last_frame_ms={last_frame_ms} reply={reply:?}",
                ms_between(t0, engaged_at),
                ms_between(t0, estop_done),
                ms_between(engaged_at, estop_done),
                ms_between(t0, reply_at),
            );
            if let Some(probe_seen) = probe_packet_seen_at {
                assert!(
                    ms_between(probe_seen, estop_done) < 700,
                    "estop_during_probe run {run}: e-stop completed {} ms after probe entered 800 ms RTT proxy (probe may not have been in flight)",
                    ms_between(probe_seen, estop_done)
                );
            }
            let arrivals_len = frame_count;
            let reply_text = format!("{reply:?}");
            assert!(
                reply_text.contains("e-stop"),
                "{case} run {run}: expected an e-stop error, got {reply_text}"
            );
            if during_probe {
                assert_eq!(
                    arrivals_len, 0,
                    "e-stop during the probe must publish zero frames"
                );
            } else {
                assert!(arrivals_len < 6, "e-stop mid-publish must stop early");
            }
            call_conn_close(&conn);
            rig.stop().await;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore = "link bench"]
async fn bench_delay_and_packet_loss_false_refusal_rate_at_1s() {
    // (label, one-way delay ms, one-way loss percent, trials)
    let profiles = [
        ("lan_0ms_0pct", 0u64, 0u64, 20usize),
        ("wan_40ms_2pct", 40, 2, 20),
        ("wan_100ms_5pct", 100, 5, 20),
        ("bad_200ms_10pct", 200, 10, 20),
        ("bad_400ms_10pct", 400, 10, 20),
    ];
    for (pi, (label, delay_ms, loss_pct, trials)) in profiles.iter().enumerate() {
        let mut ok = 0usize;
        let mut refused = 0usize;
        let mut other = 0usize;
        for trial in 0..*trials {
            let rig = Rig::start(0x50 + ((pi * 20 + trial) % 60) as u8).await;
            let topic = topic_for(label, trial);
            let conn = rig.connect().await;
            // The connection is up; impair the link before the request so the
            // aged wait and the probe both see it.
            rig.proxy.impair(*delay_ms, *loss_pct);
            let reply = tokio::time::timeout(
                Duration::from_secs(10),
                call_on(&conn, "topic-publish", publish_args(&topic, 1, 10.0, 0.15)),
            )
            .await;
            match &reply {
                Ok(Ok(_)) => ok += 1,
                Ok(Err(e)) if e.contains("could not confirm") => refused += 1,
                _ => other += 1,
            }
            eprintln!("[bench] profile={label} trial={trial} reply={reply:?}");
            call_conn_close(&conn);
            rig.stop().await;
        }
        eprintln!(
            "[bench] summary profile={label} one_way_delay_ms={delay_ms} one_way_loss_pct={loss_pct} ok={ok} false_refusals={refused} other={other} trials={trials} false_refusal_rate_pct={:.1}",
            (refused + other) as f64 * 100.0 / *trials as f64
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore = "link bench"]
async fn bench_ops_client_one_stream_per_call() {
    for run in 0..RUNS_PER_CASE {
        let rig = Rig::start(0x70 + run as u8).await;

        // Over the limit: refused, zero frames.
        let topic = topic_for("ops_client_over", run);
        let log = FrameLog::start(&topic);
        tokio::time::sleep(Duration::from_millis(300)).await;
        let conn = rig.connect().await;
        let over = call_on(&conn, "topic-publish", publish_args(&topic, 200, 10.0, 0.0)).await;
        call_conn_close(&conn);
        tokio::time::sleep(Duration::from_millis(300)).await;
        let over_frames = verify_zero_frames_with_sentinel(&topic, log);

        // Within the limit, after a wait that ages the request past 100 ms.
        let topic = topic_for("ops_client_aged", run);
        let conn = rig.connect().await;
        let aged = call_on(&conn, "topic-publish", publish_args(&topic, 6, 10.0, 0.2)).await;
        call_conn_close(&conn);

        // Drop the client connection mid-publish.
        let topic = topic_for("ops_client_drop", run);
        let log = FrameLog::start(&topic);
        tokio::time::sleep(Duration::from_millis(300)).await;
        let conn = rig.connect().await;
        let args = publish_args(&topic, 6, 10.0, 0.0);
        let call_conn = conn.clone();
        let call = tokio::spawn(async move { call_on(&call_conn, "topic-publish", args).await });
        assert!(
            log.wait_for_first(Duration::from_secs(3)).await,
            "no first frame"
        );
        conn.close(0u32.into(), b"client dropped");
        drop(conn);
        let _ = tokio::time::timeout(Duration::from_secs(3), call).await;
        tokio::time::sleep(Duration::from_millis(900)).await;
        let drop_arrivals = log.finish();

        eprintln!(
            "[bench] case=ops_client run={run} over_limit_frames={over_frames} over_limit_reply={over:?} aged_reply={aged:?} drop_mid_publish_frames={} drop_span_ms={}",
            drop_arrivals.len(),
            span_ms(&drop_arrivals),
        );
        assert!(over.is_err(), "over-limit request must be refused");
        assert_eq!(
            over_frames, 0,
            "over-limit request must publish zero frames"
        );
        assert_eq!(
            aged.as_ref().map(|v| v["frames"].clone()).ok(),
            Some(json!(6))
        );
        assert!(
            drop_arrivals.len() < 6,
            "dropping the connection must stop the publish"
        );
        rig.stop().await;
    }
}
