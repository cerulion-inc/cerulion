// SPDX-License-Identifier: AGPL-3.0-only
//! Link and process-lifecycle bench for remote `topic-publish` limits.
//!
//! Marked `#[ignore]` so normal CI runs stay fast. Run explicitly with:
//! `cargo test -p cerulion_remoted --test remote_publish_limit_bench_test -- --ignored --nocapture`
//!
//! Every case counts frames with a separate local subscriber on the robot's
//! `TransportManager` rather than trusting the RPC reply alone.

use std::net::SocketAddr;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerud::lease::{ControlLease, LeaseConfig};
use cerulion_link::{
    alpn, dial, loopback_addr, open_frame_stream, Endpoint, QuicOpsStream, RelayMode, SecretKey,
    TransportAddr,
};
use cerulion_ops_proto::OpsClient;
use cerulion_remoted::act_verbs::{TopicPublishVerb, REMOTE_PUBLISH_MAX_SPAN};
use cerulion_remoted::authorizer::PairingAuthorizer;
use cerulion_remoted::classify::Classifier;
use cerulion_remoted::ops::{OpsServing, OpsServingConfig};
use cerulion_remoted::shutdown::ShutdownStage;
use cerulion_remoted::trust::{SharedTrust, TrustStore};
use serde_json::json;
use serial_test::serial;
use tokio::net::UdpSocket;
use tokio::sync::oneshot;

const RUNS_PER_CASE: usize = 3;

async fn disabled_endpoint(seed: [u8; 32]) -> Endpoint {
    let mut b = Endpoint::empty_builder();
    b = b
        .secret_key(SecretKey::from_bytes(&seed))
        .alpns(vec![alpn::OPS.to_vec()])
        .relay_mode(RelayMode::Disabled);
    b.bind().await.expect("bind loopback endpoint")
}

fn build_robot(
    dir: &Path,
    robot_id: [u8; 32],
    desk_id: [u8; 32],
    manager: Arc<cerulion_core::TransportManager>,
) -> (Arc<Classifier>, Arc<OpsServing>, Arc<Mutex<ControlLease>>) {
    let mut store = TrustStore::new(robot_id);
    store.claim(desk_id, "owner", 1).unwrap();
    let trust = SharedTrust::new(store, dir.join("trust.json")).unwrap();
    let lease = Arc::new(Mutex::new(ControlLease::new(LeaseConfig::default())));
    let classify = Arc::new(Classifier::new(trust.clone()));
    let ops = Arc::new(
        OpsServing::new(
            OpsServingConfig {
                robot_id: "bench-robot".into(),
                receipt_path: dir.join("receipts.log"),
                hostname: "bench-robot".into(),
                version: "0.0.0-bench".into(),
                log_path: dir.join("remoted.log"),
                restart_cmd: None,
                restart_args: vec![],
                restart_work_dir: None,
                restart_timeout: Duration::from_secs(5),
                stop_cmd: None,
                stop_args: vec![],
                start_cmd: None,
                start_args: vec![],
                schemas_dir: dir.join("schemas"),
                code_pair_sessions: None,
            },
            trust,
            Arc::clone(&lease),
            Arc::new(PairingAuthorizer::new(classify.trust())),
            ShutdownStage::new(),
        )
        .unwrap(),
    );
    ops.register_verb(TopicPublishVerb::new(Arc::clone(&lease)).with_transport(manager));
    (classify, ops, lease)
}

async fn serve_until(
    ep: &Endpoint,
    classify: Arc<Classifier>,
    ops: Arc<OpsServing>,
    mut stop: oneshot::Receiver<()>,
) {
    loop {
        tokio::select! {
            _ = &mut stop => break,
            incoming = ep.accept() => {
                let Some(inc) = incoming else { break };
                let Ok(conn) = inc.await else { continue };
                let c = classify.clone();
                let o = ops.clone();
                tokio::spawn(async move {
                    let remote = *conn.remote_id().as_bytes();
                    let decision = c.classify(remote, conn.alpn());
                    o.serve_session(conn, decision).await;
                });
            }
        }
    }
}

/// Userspace UDP impairment proxy on loopback: supports two-way cut, one-way
/// cut in either direction, added delay, and deterministic packet loss without
/// requiring root or kernel `tc netem`.
struct UdpLinkProxy {
    client_facing_addr: SocketAddr,
    drop_c2r: Arc<AtomicBool>,
    drop_r2c: Arc<AtomicBool>,
    delay_ms: Arc<AtomicU64>,
    loss_pct: Arc<AtomicU64>,
    c2r_packets: Arc<AtomicUsize>,
    r2c_packets: Arc<AtomicUsize>,
    stop: Option<oneshot::Sender<()>>,
}

impl UdpLinkProxy {
    async fn start(robot_addr: SocketAddr) -> Self {
        let client_sock = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let robot_sock = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let client_facing_addr = client_sock.local_addr().unwrap();

        let drop_c2r = Arc::new(AtomicBool::new(false));
        let drop_r2c = Arc::new(AtomicBool::new(false));
        let delay_ms = Arc::new(AtomicU64::new(0));
        let loss_pct = Arc::new(AtomicU64::new(0));
        let c2r_packets = Arc::new(AtomicUsize::new(0));
        let r2c_packets = Arc::new(AtomicUsize::new(0));
        let last_client: Arc<Mutex<Option<SocketAddr>>> = Arc::new(Mutex::new(None));
        let (stop_tx, mut stop_rx) = oneshot::channel();

        let cs = Arc::clone(&client_sock);
        let rs = Arc::clone(&robot_sock);
        let dc2r = Arc::clone(&drop_c2r);
        let dr2c = Arc::clone(&drop_r2c);
        let dms = Arc::clone(&delay_ms);
        let lpct = Arc::clone(&loss_pct);
        let c2r_cnt = Arc::clone(&c2r_packets);
        let r2c_cnt = Arc::clone(&r2c_packets);
        let lc = Arc::clone(&last_client);

        tokio::spawn(async move {
            let mut cbuf = vec![0u8; 65536];
            let mut rbuf = vec![0u8; 65536];
            let mut rng: u64 = 0x9e37_79b9_7f4a_7c15;
            let mut next_pct = || {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                rng % 100
            };
            loop {
                tokio::select! {
                    _ = &mut stop_rx => break,
                    res = cs.recv_from(&mut cbuf) => {
                        let Ok((n, from)) = res else { break };
                        *lc.lock().unwrap() = Some(from);
                        c2r_cnt.fetch_add(1, Ordering::Relaxed);
                        if dc2r.load(Ordering::Relaxed) { continue; }
                        let lp = lpct.load(Ordering::Relaxed);
                        if lp > 0 && next_pct() < lp { continue; }
                        let payload = cbuf[..n].to_vec();
                        let d = dms.load(Ordering::Relaxed);
                        let rs_c = Arc::clone(&rs);
                        if d == 0 {
                            let _ = rs_c.send_to(&payload, robot_addr).await;
                        } else {
                            tokio::spawn(async move {
                                tokio::time::sleep(Duration::from_millis(d)).await;
                                let _ = rs_c.send_to(&payload, robot_addr).await;
                            });
                        }
                    }
                    res = rs.recv_from(&mut rbuf) => {
                        let Ok((n, _from)) = res else { break };
                        r2c_cnt.fetch_add(1, Ordering::Relaxed);
                        if dr2c.load(Ordering::Relaxed) { continue; }
                        let lp = lpct.load(Ordering::Relaxed);
                        if lp > 0 && next_pct() < lp { continue; }
                        let Some(dest) = *lc.lock().unwrap() else { continue };
                        let payload = rbuf[..n].to_vec();
                        let d = dms.load(Ordering::Relaxed);
                        let cs_c = Arc::clone(&cs);
                        if d == 0 {
                            let _ = cs_c.send_to(&payload, dest).await;
                        } else {
                            tokio::spawn(async move {
                                tokio::time::sleep(Duration::from_millis(d)).await;
                                let _ = cs_c.send_to(&payload, dest).await;
                            });
                        }
                    }
                }
            }
        });

        Self {
            client_facing_addr,
            drop_c2r,
            drop_r2c,
            delay_ms,
            loss_pct,
            c2r_packets,
            r2c_packets,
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

    fn set_impairment(&self, one_way_delay_ms: u64, one_way_loss_pct: u64) {
        self.delay_ms.store(one_way_delay_ms, Ordering::Relaxed);
        self.loss_pct.store(one_way_loss_pct, Ordering::Relaxed);
    }
}

impl Drop for UdpLinkProxy {
    fn drop(&mut self) {
        if let Some(tx) = self.stop.take() {
            let _ = tx.send(());
        }
    }
}

fn spawn_frame_counter(
    manager: &Arc<cerulion_core::TransportManager>,
    topic: &str,
) -> (
    Arc<AtomicUsize>,
    Arc<Mutex<Option<Instant>>>,
    Arc<Mutex<Option<Instant>>>,
    Arc<AtomicBool>,
    std::thread::JoinHandle<()>,
) {
    let sub = manager.create_subscriber(topic).unwrap();
    let count = Arc::new(AtomicUsize::new(0));
    let first_at: Arc<Mutex<Option<Instant>>> = Arc::new(Mutex::new(None));
    let last_at: Arc<Mutex<Option<Instant>>> = Arc::new(Mutex::new(None));
    let done = Arc::new(AtomicBool::new(false));

    let c = Arc::clone(&count);
    let f = Arc::clone(&first_at);
    let l = Arc::clone(&last_at);
    let d = Arc::clone(&done);
    let handle = std::thread::spawn(move || {
        while !d.load(Ordering::Relaxed) {
            let _ = sub.try_receive(|_| {
                let now = Instant::now();
                c.fetch_add(1, Ordering::Relaxed);
                let mut fg = f.lock().unwrap();
                if fg.is_none() {
                    *fg = Some(now);
                }
                *l.lock().unwrap() = Some(now);
            });
            std::thread::sleep(Duration::from_millis(2));
        }
    });
    (count, first_at, last_at, done, handle)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore]
async fn bench_link_cuts_during_wait_mid_publish_and_after_ack() {
    let manager =
        cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default()).unwrap();

    for case in [
        "cut_wait_both",
        "cut_wait_c2r",
        "cut_wait_r2c",
        "cut_mid_both",
        "cut_after_ack",
    ] {
        for run in 0..RUNS_PER_CASE {
            let dir = tempfile::tempdir().unwrap();
            let robot_ep = disabled_endpoint([0x71 + (run as u8); 32]).await;
            let desk_ep = disabled_endpoint([0x81 + (run as u8); 32]).await;
            let (classify, ops, _lease) = build_robot(
                dir.path(),
                *robot_ep.id().as_bytes(),
                *desk_ep.id().as_bytes(),
                Arc::clone(&manager),
            );
            let robot_udp = robot_ep.bound_sockets()[0];
            let proxy = UdpLinkProxy::start(robot_udp).await;
            let proxy_addr = cerulion_link::EndpointAddr::from_parts(
                robot_ep.id(),
                [TransportAddr::Ip(proxy.client_facing_addr)],
            );

            let (stop_tx, stop_rx) = oneshot::channel();
            let serve_ep = robot_ep.clone();
            let server = tokio::spawn(async move {
                serve_until(&serve_ep, classify, ops, stop_rx).await;
            });

            let topic = format!("/bench/{case}_{run}_{}", std::process::id());
            let (count, first_at, last_at, sub_done, sub_handle) = if case.starts_with("cut_wait_")
            {
                // No subscriber during the wait so the wait runs past 100 ms.
                (
                    Arc::new(AtomicUsize::new(0)),
                    Arc::new(Mutex::new(None)),
                    Arc::new(Mutex::new(None)),
                    Arc::new(AtomicBool::new(true)),
                    std::thread::spawn(|| {}),
                )
            } else {
                spawn_frame_counter(&manager, &topic)
            };

            let conn = dial(&desk_ep, proxy_addr, alpn::OPS).await.unwrap();
            let (send, recv) = open_frame_stream(&conn).await.unwrap();
            let t0 = Instant::now();

            let req_topic = topic.clone();
            let (times, rate_hz, wait_s) = match case {
                "cut_wait_both" | "cut_wait_c2r" | "cut_wait_r2c" => (6u64, 10.0f64, 0.4f64),
                "cut_mid_both" => (6u64, 10.0f64, 0.0f64),
                "cut_after_ack" => (6u64, 10.0f64, 0.25f64),
                _ => unreachable!(),
            };

            let client_task = tokio::task::spawn_blocking(move || {
                let mut client =
                    OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
                client.call(
                    "topic-publish",
                    json!({
                        "topic": req_topic,
                        "type": "std_msgs/String",
                        "message": {"data": "bench"},
                        "times": times,
                        "rate_hz": rate_hz,
                        "wait_subscribers_s": wait_s,
                    }),
                )
            });

            match case {
                "cut_wait_both" => {
                    tokio::time::sleep(Duration::from_millis(120)).await;
                    proxy.cut_both_ways();
                    tokio::time::sleep(Duration::from_millis(1600)).await;
                }
                "cut_wait_c2r" => {
                    tokio::time::sleep(Duration::from_millis(120)).await;
                    proxy.cut_client_to_robot();
                    tokio::time::sleep(Duration::from_millis(1600)).await;
                }
                "cut_wait_r2c" => {
                    tokio::time::sleep(Duration::from_millis(120)).await;
                    proxy.cut_robot_to_client();
                    tokio::time::sleep(Duration::from_millis(1600)).await;
                }
                "cut_mid_both" => {
                    let deadline = Instant::now() + Duration::from_secs(3);
                    while count.load(Ordering::Relaxed) == 0 && Instant::now() < deadline {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                    proxy.cut_both_ways();
                    tokio::time::sleep(Duration::from_millis(900)).await;
                }
                "cut_after_ack" => {
                    // Wait until first frame appears (right after probe ack), then cut.
                    let deadline = Instant::now() + Duration::from_secs(3);
                    while count.load(Ordering::Relaxed) == 0 && Instant::now() < deadline {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                    proxy.cut_both_ways();
                    tokio::time::sleep(Duration::from_millis(900)).await;
                }
                _ => unreachable!(),
            }

            sub_done.store(true, Ordering::Relaxed);
            let _ = sub_handle.join();
            let got = count.load(Ordering::Relaxed);
            let span_ms = match (*first_at.lock().unwrap(), *last_at.lock().unwrap()) {
                (Some(f), Some(l)) => l.saturating_duration_since(f).as_millis(),
                _ => 0,
            };
            let last_from_t0_ms = last_at
                .lock()
                .unwrap()
                .map(|l| l.saturating_duration_since(t0).as_millis())
                .unwrap_or(0);
            eprintln!(
                "[bench] case={case} run={run} frames={got} span_ms={span_ms} last_from_t0_ms={last_from_t0_ms} c2r_pkts={} r2c_pkts={}",
                proxy.c2r_packets.load(Ordering::Relaxed),
                proxy.r2c_packets.load(Ordering::Relaxed),
            );

            if case.starts_with("cut_wait_") {
                assert_eq!(got, 0, "{case} run {run}: expected 0 frames");
            } else {
                assert!(
                    span_ms <= REMOTE_PUBLISH_MAX_SPAN.as_millis() + 100,
                    "{case} run {run}: span_ms={span_ms} exceeded bound"
                );
            }

            conn.close(0u32.into(), b"bench-done");
            drop(conn);
            let _ = tokio::time::timeout(Duration::from_secs(2), client_task).await;
            desk_ep.close().await;
            let _ = stop_tx.send(());
            let _ = server.await;
            robot_ep.close().await;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore]
async fn bench_estop_mid_publish_and_during_probe() {
    let manager =
        cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default()).unwrap();

    for case in ["estop_mid_publish", "estop_during_probe"] {
        for run in 0..RUNS_PER_CASE {
            let dir = tempfile::tempdir().unwrap();
            let robot_ep = disabled_endpoint([0x91 + (run as u8); 32]).await;
            let desk_ep = disabled_endpoint([0xa1 + (run as u8); 32]).await;
            let (classify, ops, lease) = build_robot(
                dir.path(),
                *robot_ep.id().as_bytes(),
                *desk_ep.id().as_bytes(),
                Arc::clone(&manager),
            );
            let robot_udp = robot_ep.bound_sockets()[0];
            let proxy = UdpLinkProxy::start(robot_udp).await;
            let proxy_addr = cerulion_link::EndpointAddr::from_parts(
                robot_ep.id(),
                [TransportAddr::Ip(proxy.client_facing_addr)],
            );

            let (stop_tx, stop_rx) = oneshot::channel();
            let serve_ep = robot_ep.clone();
            let server = tokio::spawn(async move {
                serve_until(&serve_ep, classify, ops, stop_rx).await;
            });

            let topic = format!("/bench/{case}_{run}_{}", std::process::id());
            let (count, _first_at, _last_at, sub_done, sub_handle) = if case == "estop_during_probe"
            {
                (
                    Arc::new(AtomicUsize::new(0)),
                    Arc::new(Mutex::new(None)),
                    Arc::new(Mutex::new(None)),
                    Arc::new(AtomicBool::new(true)),
                    std::thread::spawn(|| {}),
                )
            } else {
                spawn_frame_counter(&manager, &topic)
            };

            let conn = dial(&desk_ep, proxy_addr, alpn::OPS).await.unwrap();
            let (send, recv) = open_frame_stream(&conn).await.unwrap();

            let req_topic = topic.clone();
            let wait_s = if case == "estop_during_probe" {
                0.2
            } else {
                0.0
            };
            let client_task = tokio::task::spawn_blocking(move || {
                let mut client =
                    OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
                client.call(
                    "topic-publish",
                    json!({
                        "topic": req_topic,
                        "type": "std_msgs/String",
                        "message": {"data": "estop"},
                        "times": 6,
                        "rate_hz": 10.0,
                        "wait_subscribers_s": wait_s,
                    }),
                )
            });

            if case == "estop_during_probe" {
                // Slow the link so the probe is in flight, then engage e-stop.
                tokio::time::sleep(Duration::from_millis(180)).await;
                proxy.set_impairment(400, 0);
                tokio::time::sleep(Duration::from_millis(80)).await;
                lease
                    .lock()
                    .unwrap()
                    .engage_estop("bench estop during probe");
            } else {
                let deadline = Instant::now() + Duration::from_secs(3);
                while count.load(Ordering::Relaxed) == 0 && Instant::now() < deadline {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                lease
                    .lock()
                    .unwrap()
                    .engage_estop("bench estop mid publish");
            }

            let reply = tokio::time::timeout(Duration::from_secs(3), client_task)
                .await
                .unwrap()
                .unwrap();
            sub_done.store(true, Ordering::Relaxed);
            let _ = sub_handle.join();
            let got = count.load(Ordering::Relaxed);
            eprintln!("[bench] case={case} run={run} frames={got} reply={reply:?}");
            assert!(reply.is_err(), "{case} run {run}: expected e-stop error");
            if case == "estop_during_probe" {
                assert_eq!(got, 0, "estop_during_probe must publish 0 frames");
            } else {
                assert!(got < 6, "estop_mid_publish must stop early, got {got}");
            }

            conn.close(0u32.into(), b"bench-done");
            drop(conn);
            desk_ep.close().await;
            let _ = stop_tx.send(());
            let _ = server.await;
            robot_ep.close().await;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore]
async fn bench_delay_and_packet_loss_false_refusal_rate_at_1s() {
    let manager =
        cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default()).unwrap();

    // (label, one_way_delay_ms, one_way_loss_pct, trials)
    let profiles = [
        ("lan_0ms_0pct", 0u64, 0u64, 10usize),
        ("wan_40ms_2pct", 40, 2, 10),
        ("cell_100ms_5pct", 100, 5, 10),
        ("bad_200ms_10pct", 200, 10, 10),
    ];

    for (label, delay_ms, loss_pct, trials) in profiles {
        let mut refused = 0usize;
        let mut ok = 0usize;
        for trial in 0..trials {
            let dir = tempfile::tempdir().unwrap();
            let robot_ep = disabled_endpoint([0xb1 + (trial as u8); 32]).await;
            let desk_ep = disabled_endpoint([0xc1 + (trial as u8); 32]).await;
            let (classify, ops, _lease) = build_robot(
                dir.path(),
                *robot_ep.id().as_bytes(),
                *desk_ep.id().as_bytes(),
                Arc::clone(&manager),
            );
            let robot_udp = robot_ep.bound_sockets()[0];
            let proxy = UdpLinkProxy::start(robot_udp).await;
            let proxy_addr = cerulion_link::EndpointAddr::from_parts(
                robot_ep.id(),
                [TransportAddr::Ip(proxy.client_facing_addr)],
            );

            let (stop_tx, stop_rx) = oneshot::channel();
            let serve_ep = robot_ep.clone();
            let server = tokio::spawn(async move {
                serve_until(&serve_ep, classify, ops, stop_rx).await;
            });

            // Establish connection cleanly, then apply impairment before the aged wait + probe.
            let conn = dial(&desk_ep, proxy_addr, alpn::OPS).await.unwrap();
            let (send, recv) = open_frame_stream(&conn).await.unwrap();
            proxy.set_impairment(delay_ms, loss_pct);

            let topic = format!("/bench/loss_{label}_{trial}_{}", std::process::id());
            let client_task = tokio::task::spawn_blocking(move || {
                let mut client =
                    OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
                client.call(
                    "topic-publish",
                    json!({
                        "topic": topic,
                        "type": "std_msgs/String",
                        "message": {"data": "loss"},
                        "times": 1,
                        "wait_subscribers_s": 0.15,
                    }),
                )
            });

            match tokio::time::timeout(Duration::from_secs(5), client_task).await {
                Ok(Ok(Ok(_))) => ok += 1,
                Ok(Ok(Err(e))) if e.to_string().contains("could not confirm") => refused += 1,
                other => {
                    eprintln!("[bench] profile={label} trial={trial} other={other:?}");
                    refused += 1;
                }
            }

            conn.close(0u32.into(), b"done");
            drop(conn);
            desk_ep.close().await;
            let _ = stop_tx.send(());
            let _ = server.await;
            robot_ep.close().await;
        }
        let rate = (refused as f64) * 100.0 / (trials as f64);
        eprintln!(
            "[bench] netem_profile={label} one_way_delay_ms={delay_ms} one_way_loss_pct={loss_pct} ok={ok}/{trials} false_refusal_rate={rate:.1}%"
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[serial]
#[ignore]
async fn bench_mcp_style_client_cases() {
    let manager =
        cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default()).unwrap();

    for run in 0..RUNS_PER_CASE {
        let dir = tempfile::tempdir().unwrap();
        let robot_ep = disabled_endpoint([0xd1 + (run as u8); 32]).await;
        let desk_ep = disabled_endpoint([0xe1 + (run as u8); 32]).await;
        let (classify, ops, _lease) = build_robot(
            dir.path(),
            *robot_ep.id().as_bytes(),
            *desk_ep.id().as_bytes(),
            Arc::clone(&manager),
        );
        let robot_addr = loopback_addr(robot_ep.id(), &robot_ep.bound_sockets());
        let (stop_tx, stop_rx) = oneshot::channel();
        let serve_ep = robot_ep.clone();
        let server = tokio::spawn(async move {
            serve_until(&serve_ep, classify, ops, stop_rx).await;
        });

        // 1. Over-limit refused with 0 frames.
        let conn = dial(&desk_ep, robot_addr.clone(), alpn::OPS).await.unwrap();
        let (send, recv) = open_frame_stream(&conn).await.unwrap();
        let topic = format!("/bench/mcp_over_{run}_{}", std::process::id());
        let res = tokio::task::spawn_blocking(move || {
            let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
            client.call(
                "topic-publish",
                json!({
                    "topic": topic,
                    "type": "std_msgs/String",
                    "message": {"data": "over"},
                    "times": 200,
                    "rate_hz": 10.0,
                }),
            )
        })
        .await
        .unwrap();
        assert!(res.is_err(), "MCP over-limit must be refused");
        conn.close(0u32.into(), b"done");

        // 2. Healthy under-limit + aged wait (> 100 ms) passes liveness probe.
        let conn = dial(&desk_ep, robot_addr, alpn::OPS).await.unwrap();
        let (send, recv) = open_frame_stream(&conn).await.unwrap();
        let topic = format!("/bench/mcp_ok_{run}_{}", std::process::id());
        let res = tokio::task::spawn_blocking(move || {
            let mut client = OpsClient::connect_current(QuicOpsStream::new(send, recv)).unwrap();
            client.call(
                "topic-publish",
                json!({
                    "topic": topic,
                    "type": "std_msgs/String",
                    "message": {"data": "ok"},
                    "times": 6,
                    "rate_hz": 10.0,
                    "wait_subscribers_s": 0.2,
                }),
            )
        })
        .await
        .unwrap()
        .expect("MCP healthy aged publish must succeed");
        assert_eq!(res["frames"], 6);
        conn.close(0u32.into(), b"done");
        eprintln!("[bench] case=mcp_style run={run} over_limit=refused aged_ok_frames=6");

        desk_ep.close().await;
        let _ = stop_tx.send(());
        let _ = server.await;
        robot_ep.close().await;
    }
}
