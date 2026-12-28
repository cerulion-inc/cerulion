// SPDX-License-Identifier: AGPL-3.0-only
//! Run serially: serving discovery temporarily selects its owned state root.

use super::*;
use cerulion_core::transport::demand_authorizer::AllowAllAuthorizer;
use cerulion_netd::account_access::{
    AccountAccessReply, AccountAccessRequest, PairedRobot, RobotPath, RobotPresence,
};
use cerulion_netd::account_controller::{AccountControllerConfig, AccountWanController};
use cerulion_netd::registry::DemandRegistry;
use cerulion_netd::shared_endpoint::OutboundServer;

fn schema_query_error_diagnostic(error: &str) -> &'static str {
    const PUBLIC_REASONS: &[&str] = &[
        "'/__cerulion' is in Cerulion's reserved control-plane namespace",
        "robot schema query exceeded its time budget",
        "outbound metadata operation exceeded its time budget",
        "outbound control connection ended",
        "robot returned an incompatible schema reply",
        "robot returned an inconsistent schema result",
        "robot returned an unexpected schema reply",
        "outbound schema reply is invalid",
    ];
    if error.starts_with("dial robot 'producer' over iroh: failed to dial peer ") {
        return "failed to dial peer over iroh";
    }
    PUBLIC_REASONS
        .iter()
        .copied()
        .find(|&reason| reason == error)
        .unwrap_or("unknown schema query error (details withheld)")
}

#[test]
fn shared_endpoint_operation_errors_preserve_canonical_and_observer_delivery() {
    let seed = unique_secret();
    let rt = tokio::runtime::Runtime::new().unwrap();
    let endpoint = rt.block_on(disabled_endpoint(seed));
    let remote = RobotFixture::start("errors_source", Arc::new(claimed_paired(public_of(&seed))));
    let manager = test_manager("errors_host");
    let directory = tempfile::tempdir().unwrap();
    let socket = directory.path().join("outbound.sock");
    let service = OutboundServer::start(
        socket.clone(),
        endpoint.clone(),
        rt.handle().clone(),
        seed,
        manager.clone(),
    )
    .unwrap();
    let mut peers = HashMap::from([(
        "producer".into(),
        WanRobot {
            eid: remote.eid,
            direct_addrs: remote.addrs.clone(),
        },
    )]);
    peers.insert(
        "offline".into(),
        WanRobot {
            eid: EndpointId::from_bytes(&public_of(&unique_secret())).unwrap(),
            direct_addrs: Vec::new(),
        },
    );
    let plane = IrohMirrorPlane::new_shared(
        manager.clone(),
        Arc::new(WanRegistry::new(peers, seed, RelayConfig::Disabled)),
        socket,
    )
    .unwrap();
    let topic = format!("/shared/errors/{}", unique_id());
    let stop = Arc::new(AtomicBool::new(false));
    let producer = spawn_producer(remote.manager.clone(), topic.clone(), stop.clone());
    let canonical = TopicKey::new("producer", &topic);
    let observed = TopicKey::observed("producer", &topic);
    plane.ensure_mirror(&canonical, ORACLE_SCHEMA_HASH).unwrap();
    plane.ensure_mirror(&observed, ORACLE_SCHEMA_HASH).unwrap();
    assert_eq!(service.active_clients().unwrap(), 1);
    for operation in 0..3 {
        match operation {
            0 => assert!(plane
                .query_catalog("offline", Duration::from_millis(500))
                .is_err()),
            1 => assert!(plane
                .ensure_mirror(
                    &TopicKey::new("producer", "/shared/not-produced"),
                    ORACLE_SCHEMA_HASH
                )
                .is_err()),
            2 => {
                let error = plane
                    .query_schema("producer", "/__cerulion", Duration::from_millis(500))
                    .unwrap_err();
                assert!(
                    error.contains("is in Cerulion's reserved control-plane namespace"),
                    "schema query for /__cerulion returned {}",
                    schema_query_error_diagnostic(&error)
                );
            }
            _ => unreachable!(),
        }
        assert!(
            plane.has_reader(&canonical).unwrap(),
            "operation {operation} lost canonical ingress"
        );
        assert!(
            plane.has_reader(&observed).unwrap(),
            "operation {operation} lost observer ingress"
        );
        assert_oracle_and_gap_free(&collect_frames(&manager, &canonical.local_topic(), 3));
        assert_oracle_and_gap_free(&collect_frames(&manager, &observed.local_topic(), 3));
        let deadline = Instant::now() + Duration::from_secs(30);
        while service.active_clients().unwrap() != 1 {
            assert!(
                Instant::now() < deadline,
                "a metadata connection remained live"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    assert_eq!(plane.release_mirror(&canonical), MirrorRelease::Retired);
    assert_eq!(plane.release_mirror(&observed), MirrorRelease::Retired);
    stop.store(true, Ordering::Relaxed);
    producer.join().unwrap();
    drop(plane);
    drop(service);
    rt.block_on(endpoint.close());
}

struct StateRoot(std::ffi::OsString, Option<std::ffi::OsString>);
impl StateRoot {
    fn select(path: &std::path::Path) -> Self {
        let name = std::ffi::OsString::from("CERULION_STATE_ROOT");
        let previous = std::env::var_os(&name);
        std::env::set_var(&name, path);
        Self(name, previous)
    }
}
impl Drop for StateRoot {
    fn drop(&mut self) {
        match &self.1 {
            Some(value) => std::env::set_var(&self.0, value),
            None => std::env::remove_var(&self.0),
        }
    }
}

#[test]
fn shared_endpoint_serving_discovery_lists_two_online_and_one_offline_without_losing_a_reader() {
    let directory = tempfile::tempdir_in("/tmp").unwrap();
    // Select before creating worker threads; restore after every server is reaped.
    let _root = StateRoot::select(directory.path());
    let mut runs = Vec::new();
    for _ in 0..2 {
        let seed = unique_secret();
        let rt = tokio::runtime::Runtime::new().unwrap();
        let endpoint = rt.block_on(disabled_endpoint(seed));
        let a = RobotFixture::start("discover_a", Arc::new(claimed_paired(public_of(&seed))));
        let b = RobotFixture::start("discover_b", Arc::new(claimed_paired(public_of(&seed))));
        let manager = test_manager("discover_owner");
        let service = OutboundServer::start(
            cerulion_netd::shared_endpoint::socket_path(directory.path()),
            endpoint.clone(),
            rt.handle().clone(),
            seed,
            manager.clone(),
        )
        .unwrap();
        let peers: HashMap<String, WanRobot> = HashMap::from([
            (
                "a".into(),
                WanRobot {
                    eid: a.eid,
                    direct_addrs: a.addrs.clone(),
                },
            ),
            (
                "b".into(),
                WanRobot {
                    eid: b.eid,
                    direct_addrs: b.addrs.clone(),
                },
            ),
            (
                "offline".into(),
                WanRobot {
                    eid: EndpointId::from_bytes(&public_of(&unique_secret())).unwrap(),
                    direct_addrs: Vec::new(),
                },
            ),
        ]);
        let pins = peers
            .iter()
            .map(|(name, peer)| PairedRobot {
                name: name.clone(),
                endpoint_key: *peer.eid.as_bytes(),
            })
            .collect::<Vec<_>>();
        let controller = AccountWanController::new(
            manager.clone(),
            WanRegistry::new(peers, seed, RelayConfig::Disabled),
            Arc::new(AllowAllAuthorizer),
            AccountControllerConfig {
                config_home: None,
                network_enabled: true,
                serving_gateway: true,
                epoch_dir: None,
                trusted_direct: HashMap::new(),
            },
        )
        .unwrap();
        controller
            .install_paired_robots(&pins, &mut DemandRegistry::new(Instant::now()))
            .unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let pa = spawn_producer(a.manager.clone(), "/shared/discover/a".into(), stop.clone());
        let pb = spawn_producer(b.manager.clone(), "/shared/discover/b".into(), stop.clone());
        let key = TopicKey::observed("a", "/shared/discover/a");
        controller.ensure_mirror(&key, ORACLE_SCHEMA_HASH).unwrap();
        // A row's path is the connection's selected path when its catalog arrives,
        // and a path iroh has not selected yet reads Unknown. Every discovery dials
        // again, so it is repeated while an online robot's path is Unknown. Each
        // read must still list both robots online with an error-free catalog and the offline
        // one not reached, and no path may be Relayed: the relay is disabled.
        let deadline = Instant::now() + Duration::from_secs(10);
        let robots = loop {
            let AccountAccessReply::Discovery { robots } = controller
                .account_access(&AccountAccessRequest::Discover { budget_ms: 3900 })
                .unwrap()
            else {
                panic!("missing discovery reply");
            };
            let mut paths = Vec::new();
            for name in ["a", "b"] {
                let row = robots.iter().find(|row| row.route == name).unwrap();
                assert_eq!(row.presence, RobotPresence::Online, "{name}");
                assert_eq!(row.catalog.as_ref().unwrap().error, None, "{name}");
                assert!(
                    matches!(row.path, RobotPath::Direct | RobotPath::Unknown),
                    "{name} reported {:?} with the relay disabled",
                    row.path
                );
                paths.push((name, row.path));
            }
            assert!(matches!(
                robots
                    .iter()
                    .find(|row| row.route == "offline")
                    .unwrap()
                    .presence,
                RobotPresence::NotReached { .. }
            ));
            if paths.iter().all(|(_, path)| *path == RobotPath::Direct) {
                break robots;
            }
            assert!(
                Instant::now() < deadline,
                "the online robots never both reported a Direct path; last seen {paths:?}"
            );
            std::thread::sleep(Duration::from_millis(50));
        };
        assert_eq!(robots.len(), 3);
        let mut rows = Vec::new();
        for (name, topic) in [("a", "/shared/discover/a"), ("b", "/shared/discover/b")] {
            let row = robots.iter().find(|row| row.route == name).unwrap();
            assert_eq!(row.presence, RobotPresence::Online);
            assert_eq!(row.path, cerulion_netd::account_access::RobotPath::Direct);
            let catalog = row.catalog.as_ref().unwrap();
            assert_eq!(catalog.error, None);
            assert_eq!(catalog.entries.len(), 1);
            assert_eq!(catalog.entries[0].topic, topic);
            assert_eq!(catalog.entries[0].schema_hash, Some(ORACLE_SCHEMA_HASH));
            rows.push((
                name.to_owned(),
                topic.to_owned(),
                catalog.entries[0].schema_hash,
            ));
        }
        assert!(matches!(
            robots
                .iter()
                .find(|row| row.route == "offline")
                .unwrap()
                .presence,
            RobotPresence::NotReached { .. }
        ));
        assert_oracle_and_gap_free(&collect_frames(&manager, &key.local_topic(), 3));
        runs.push(rows);
        assert_eq!(controller.release_mirror(&key), MirrorRelease::Retired);
        stop.store(true, Ordering::Relaxed);
        pa.join().unwrap();
        pb.join().unwrap();
        drop(controller);
        drop(service);
        rt.block_on(endpoint.close());
    }
    let expected = vec![
        (
            "a".to_owned(),
            "/shared/discover/a".to_owned(),
            Some(ORACLE_SCHEMA_HASH),
        ),
        (
            "b".to_owned(),
            "/shared/discover/b".to_owned(),
            Some(ORACLE_SCHEMA_HASH),
        ),
    ];
    assert_eq!(runs[0], expected);
    assert_eq!(runs[1], expected);
    assert_eq!(runs[0], runs[1]);
}

/// A robot on a current-thread runtime of its own that serves the wire plane
/// until told to freeze, then blocks that runtime: its connection stays open,
/// unclosed and unnoticed by the desk, but nothing on it is ever answered
/// again. Dropping the guard unblocks the runtime, which ends.
struct FrozenRobot {
    eid: EndpointId,
    addrs: Vec<SocketAddr>,
    manager: Arc<TransportManager>,
    freeze: Option<tokio::sync::oneshot::Sender<()>>,
    blocked: std::sync::mpsc::Receiver<()>,
    _thaw: std::sync::mpsc::Sender<()>,
}

impl FrozenRobot {
    fn start(tag: &str, authz: Arc<PairingAuthorizer>) -> Self {
        let manager = test_manager(&format!("robot_{tag}"));
        let plane = Arc::new(WirePlane::with_manager(
            format!("robot-{tag}"),
            manager.clone(),
        ));
        let (bound_tx, bound) = std::sync::mpsc::channel();
        let (freeze, frozen) = tokio::sync::oneshot::channel::<()>();
        let (thaw, thawed) = std::sync::mpsc::channel::<()>();
        let (blocked_tx, blocked) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let runtime = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            runtime.block_on(async move {
                let endpoint = disabled_endpoint(unique_secret()).await;
                bound_tx
                    .send((endpoint.id(), loopback_sockets(&endpoint.bound_sockets())))
                    .unwrap();
                let serve = tokio::spawn(robot_serve_loop(endpoint.clone(), authz, plane));
                let _ = frozen.await;
                // Block the runtime's only thread: no packet is read or sent.
                let _ = blocked_tx.send(());
                let _thawed = thawed.recv();
                serve.abort();
                drop(endpoint);
            });
        });
        let (eid, addrs) = bound
            .recv_timeout(Duration::from_secs(20))
            .expect("the robot binds");
        Self {
            eid,
            addrs,
            manager,
            freeze: Some(freeze),
            blocked,
            _thaw: thaw,
        }
    }

    /// Returns once the robot's runtime is blocked.
    fn freeze(&mut self) {
        if let Some(freeze) = self.freeze.take() {
            let _ = freeze.send(());
            self.blocked
                .recv_timeout(Duration::from_secs(20))
                .expect("the robot freezes");
        }
    }
}

/// A release whose undemand waits on a robot that stopped answering without
/// closing ends soon after the outbound server drops. The robot's runtime is
/// blocked, so its connection stays open and its undemand gets no reply;
/// without the stop allowance the drop's join waits out the 15 s round-trip
/// bound.
#[test]
fn dropping_the_server_bounds_a_release_waiting_on_a_dead_robot() {
    const DROP_BOUND: Duration = Duration::from_secs(5);
    const STEP: Duration = Duration::from_secs(20);
    let seed = unique_secret();
    let rt = tokio::runtime::Runtime::new().unwrap();
    let endpoint = rt.block_on(disabled_endpoint(seed));
    let mut remote = FrozenRobot::start("release_dead", Arc::new(claimed_paired(public_of(&seed))));
    let manager = test_manager("release_dead_host");
    let directory = tempfile::tempdir().unwrap();
    let socket = directory.path().join("outbound.sock");
    let service = OutboundServer::start(
        socket.clone(),
        endpoint.clone(),
        rt.handle().clone(),
        seed,
        manager.clone(),
    )
    .unwrap();
    let plane = IrohMirrorPlane::new_shared(
        manager.clone(),
        Arc::new(WanRegistry::new(
            HashMap::from([(
                "producer".into(),
                WanRobot {
                    eid: remote.eid,
                    direct_addrs: remote.addrs.clone(),
                },
            )]),
            seed,
            RelayConfig::Disabled,
        )),
        socket,
    )
    .unwrap();
    let topic = format!("/shared/release_dead/{}", unique_id());
    let stop = Arc::new(AtomicBool::new(false));
    let producer = spawn_producer(remote.manager.clone(), topic.clone(), stop.clone());
    let key = TopicKey::new("producer", &topic);
    plane.ensure_mirror(&key, ORACLE_SCHEMA_HASH).unwrap();
    assert_oracle_and_gap_free(&collect_frames(&manager, &key.local_topic(), 3));
    // The robot stops answering without closing its connection. Frozen before
    // its producer stops, it cannot end the tap, so the mirror stays live.
    remote.freeze();
    stop.store(true, Ordering::Relaxed);
    producer.join().unwrap();

    // The mirror's reader publishes the topic locally through its injector.
    let local = key.local_topic();
    assert!(
        manager.topic_publisher_count(&local) >= 1,
        "the live mirror publishes locally"
    );

    let release = std::thread::spawn(move || {
        let released = plane.release_mirror(&key);
        drop(plane);
        released
    });
    // A release aborts and joins its reader, which drops its local publisher,
    // before it sends the undemand: once the topic has no publisher, the
    // server's worker is in the release and its undemand is the only step left.
    let waited = Instant::now();
    while manager.topic_publisher_count(&local) != 0 {
        assert!(
            waited.elapsed() < STEP,
            "the release never dropped its reader"
        );
        std::thread::yield_now();
    }
    assert!(
        !release.is_finished(),
        "the release waits on the frozen robot"
    );

    let started = Instant::now();
    drop(service);
    let stopped = started.elapsed();
    let released = release.join().unwrap();
    // The drop joins the server's worker, so the release has its answer by the
    // time the drop returns; timing through the join holds the release itself
    // to the bound, not only the drop.
    let released_in = started.elapsed();
    eprintln!(
        "release_dead_robot: drop_service_ms={} released_in_ms={} released={released:?}",
        stopped.as_millis(),
        released_in.as_millis()
    );
    assert!(
        stopped < DROP_BOUND,
        "dropping the server took {stopped:?}, over the {DROP_BOUND:?} bound"
    );
    assert!(
        released_in < DROP_BOUND,
        "the release finished {released_in:?} after the drop began, over the {DROP_BOUND:?} bound"
    );
    // The drop shuts the control socket before the worker answers, so the
    // release reads no answer and reports the mirror as kept.
    assert_eq!(
        released,
        MirrorRelease::Lingering,
        "the release reported {released:?}"
    );
    drop(remote);
    let _closed = rt.block_on(async { tokio::time::timeout(STEP, endpoint.close()).await });
}
