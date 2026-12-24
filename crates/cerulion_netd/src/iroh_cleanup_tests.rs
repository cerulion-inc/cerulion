// SPDX-License-Identifier: AGPL-3.0-only
//! Retirement retains ownership until real mirror provenance cleanup finishes.

use super::*;
use cerulion_core::TransportConfig;
use std::sync::mpsc;

#[test]
fn a_private_restoration_deadline_closes_the_incomplete_wire_demand() {
    let server_runtime = tokio::runtime::Runtime::new().unwrap();
    let server_endpoint = server_runtime
        .block_on(cerulion_link::build_endpoint(
            cerulion_link::EndpointConfig::new([0x51; 32])
                .with_relay(cerulion_link::RelayConfig::Disabled),
        ))
        .unwrap();
    let addresses = server_endpoint
        .bound_sockets()
        .into_iter()
        .map(|address| {
            let ip = if address.is_ipv4() {
                std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST)
            } else {
                std::net::IpAddr::V6(std::net::Ipv6Addr::LOCALHOST)
            };
            std::net::SocketAddr::new(ip, address.port())
        })
        .collect::<Vec<_>>();
    let server = server_endpoint.clone();
    let (seen_tx, seen_rx) = mpsc::sync_channel(1);
    let serving = server_runtime.spawn(async move {
        let accepted = cerulion_link::accept_one(&server).await.unwrap().unwrap();
        let (_send, mut recv) = cerulion_link::accept_frame_stream(&accepted.connection)
            .await
            .unwrap();
        let bytes = read_frame(&mut recv, DEFAULT_MAX_FRAME_LEN).await.unwrap();
        let request: WireRequest = serde_json::from_slice(&bytes).unwrap();
        assert!(matches!(request, WireRequest::Demand { topic, .. } if topic == "/native/stalled"));
        seen_tx.send(()).unwrap();
        accepted.connection.closed().await;
    });
    let manager = TransportManager::init_for_test(
        TransportConfig::default(),
        cerulion_core::testing::iceoryx_test_config(),
    )
    .unwrap();
    let registry = Arc::new(WanRegistry::new(
        HashMap::new(),
        [0x52; 32],
        cerulion_link::RelayConfig::Disabled,
    ));
    let plane = IrohMirrorPlane::new(manager, registry).unwrap();
    let endpoint = plane.rt.block_on(plane.build_desk_endpoint()).unwrap();
    let connection = plane
        .rt
        .block_on(dial(
            &endpoint,
            direct_addr(server_endpoint.id(), addresses),
            alpn::WIRE,
        ))
        .unwrap();
    let (send, recv) = plane.rt.block_on(open_frame_stream(&connection)).unwrap();
    plane.rt.block_on(async {
        let mut state = plane.inner.lock().await;
        state.endpoint = Some(endpoint);
        state.robots.insert(
            ("robot".into(), false),
            RobotConn {
                connection,
                control_send: send,
                control_recv: recv,
                readers: HashMap::new(),
                control_poisoned: false,
            },
        );
    });
    let key = TopicKey::new("robot", "/native/stalled");
    let started = Instant::now();
    assert_eq!(
        plane
            .ensure_mirror_until(&key, 11, started + Duration::from_millis(70))
            .unwrap_err(),
        "WAN mirror restoration deadline expired"
    );
    assert!(started.elapsed() < Duration::from_millis(250));
    seen_rx.recv_timeout(Duration::from_secs(2)).unwrap();
    let state = plane.inner.try_lock().unwrap();
    let connection = state.robots.get(&("robot".into(), false)).unwrap();
    assert!(connection.control_poisoned);
    assert!(connection.connection.close_reason().is_some());
    drop(state);
    assert!(!plane.has_reader(&key).unwrap());
    server_runtime.block_on(async {
        tokio::time::timeout(Duration::from_secs(2), serving)
            .await
            .unwrap()
            .unwrap();
    });
    plane.invalidate_account().unwrap();
    server_runtime.block_on(server_endpoint.close());
}

#[test]
fn reader_health_distinguishes_absence_busy_and_invalidated_state_without_dialing() {
    let manager = TransportManager::init_for_test(
        TransportConfig::default(),
        cerulion_core::testing::iceoryx_test_config(),
    )
    .unwrap();
    let registry = Arc::new(WanRegistry::new(
        HashMap::new(),
        [0x31; 32],
        cerulion_link::RelayConfig::Disabled,
    ));
    let plane = IrohMirrorPlane::new(manager, registry).unwrap();
    let key = TopicKey::new("robot", "/state");
    assert!(!plane.has_reader(&key).unwrap());
    let held = plane.inner.try_lock().unwrap();
    assert!(plane.has_reader(&key).unwrap_err().contains("busy"));
    assert!(held.endpoint.is_none());
    drop(held);
    plane.invalidate_account().unwrap();
    assert!(plane
        .has_reader(&key)
        .unwrap_err()
        .contains("account changed"));
}

#[test]
fn delayed_old_cleanup_cannot_remove_replacement_provenance() {
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "netd_cleanup_order".into(),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .unwrap();
    let topic = "/retirement/state";
    manager
        .register_mirror_provenance(topic, "old-owner")
        .unwrap();
    let inner = Arc::new(AsyncMutex::new(IrohState {
        endpoint: None,
        robots: HashMap::new(),
        account_invalidated: false,
        shared_endpoint: false,
    }));
    let (entered_tx, entered_rx) = mpsc::sync_channel(1);
    let (continue_tx, continue_rx) = mpsc::sync_channel(1);
    let old_inner = inner.clone();
    let old_manager = manager.clone();
    let old_cleanup = runtime.spawn(async move {
        let state = old_inner.lock().await;
        finish_retirement(state, || {
            entered_tx.send(()).unwrap();
            // This delay is entirely inside the test closure. Shipped cleanup
            // has no timing hook, channel, sleep or altered transport behavior.
            continue_rx.recv_timeout(Duration::from_secs(5)).unwrap();
            assert!(old_manager.unregister_mirror_provenance(topic).unwrap());
        });
    });
    entered_rx.recv_timeout(Duration::from_secs(5)).unwrap();

    // Try-lock is the ordering oracle: replacement cannot own the plane while
    // old cleanup is paused. No elapsed-time assertion decides the outcome.
    let old_cleanup_still_owns_state = inner.try_lock().is_err();
    let replacement_inner = inner.clone();
    let replacement_manager = manager.clone();
    let replacement = runtime.spawn(async move {
        let _state = replacement_inner.lock().await;
        replacement_manager
            .register_mirror_provenance(topic, "replacement-owner")
            .unwrap();
    });
    continue_tx.send(()).unwrap();
    runtime.block_on(async {
        old_cleanup.await.unwrap();
        replacement.await.unwrap();
    });
    assert!(old_cleanup_still_owns_state);
    let records = manager
        .gather_mirror_provenance(Duration::from_millis(300))
        .unwrap();
    let record = records.iter().find(|record| record.topic == topic).unwrap();
    assert_eq!(record.origin_robot, "replacement-owner");
}

/// A stop that lands while a demand retires a poisoned connection lets the
/// retirement finish: the removed connection's reader provenance is gone once
/// the demand returns. The retirement is held at its reader join by a reader
/// task that blocks its thread, so an abort cannot end it until the test lets
/// it go; the robot seeing the connection close says the retirement reached
/// that join.
#[test]
fn a_stop_during_retirement_leaves_no_reader_provenance_behind() {
    const STEP: Duration = Duration::from_secs(10);
    let server_runtime = tokio::runtime::Runtime::new().unwrap();
    let server_endpoint = server_runtime
        .block_on(cerulion_link::build_endpoint(
            cerulion_link::EndpointConfig::new([0x53; 32])
                .with_relay(cerulion_link::RelayConfig::Disabled),
        ))
        .unwrap();
    let addresses = server_endpoint
        .bound_sockets()
        .into_iter()
        .map(|address| {
            let ip = if address.is_ipv4() {
                std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST)
            } else {
                std::net::IpAddr::V6(std::net::Ipv6Addr::LOCALHOST)
            };
            std::net::SocketAddr::new(ip, address.port())
        })
        .collect::<Vec<_>>();
    let server = server_endpoint.clone();
    let (closed_tx, closed_rx) = mpsc::sync_channel(1);
    let serving = server_runtime.spawn(async move {
        let accepted = cerulion_link::accept_one(&server).await.unwrap().unwrap();
        let (_send, _recv) = cerulion_link::accept_frame_stream(&accepted.connection)
            .await
            .unwrap();
        accepted.connection.closed().await;
        closed_tx.send(()).unwrap();
    });
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: "netd_stop_mid_retire".into(),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .unwrap();
    let registry = Arc::new(WanRegistry::new(
        HashMap::new(),
        [0x54; 32],
        cerulion_link::RelayConfig::Disabled,
    ));
    let (stop, stopped) = tokio::sync::watch::channel(false);
    let plane = IrohMirrorPlane::new(manager.clone(), registry)
        .unwrap()
        .with_owner_stop(stopped);
    let endpoint = plane.rt.block_on(plane.build_desk_endpoint()).unwrap();
    let connection = plane
        .rt
        .block_on(dial(
            &endpoint,
            direct_addr(server_endpoint.id(), addresses),
            alpn::WIRE,
        ))
        .unwrap();
    let (mut send, recv) = plane.rt.block_on(open_frame_stream(&connection)).unwrap();
    // A first frame makes the robot accept the control stream.
    plane.rt.block_on(write_frame(&mut send, b"{}")).unwrap();

    // The mirrored topic: its provenance and a reader that blocks its thread.
    let mirrored = TopicKey::new("robot", "/retire/held");
    manager
        .register_mirror_provenance(&mirrored.local_topic(), "robot")
        .unwrap();
    let (entered_tx, entered_rx) = mpsc::sync_channel(1);
    let (release_tx, release_rx) = mpsc::sync_channel::<()>(1);
    let reader = plane.rt.spawn(async move {
        entered_tx.send(()).unwrap();
        let _released = release_rx.recv_timeout(Duration::from_secs(30));
    });
    entered_rx.recv_timeout(STEP).unwrap();
    plane.rt.block_on(async {
        let mut state = plane.inner.lock().await;
        state.endpoint = Some(endpoint);
        state.robots.insert(
            ("robot".into(), false),
            RobotConn {
                connection,
                control_send: send,
                control_recv: recv,
                readers: HashMap::from([(mirrored.topic.clone(), reader)]),
                control_poisoned: true,
            },
        );
    });

    // A demand on the poisoned connection retires it first.
    let plane = Arc::new(plane);
    let demanding = plane.clone();
    let demand = std::thread::spawn(move || {
        demanding.ensure_mirror(&TopicKey::new("robot", "/retire/next"), 11)
    });
    closed_rx
        .recv_timeout(STEP)
        .expect("the retirement closed the connection");
    // The retirement now waits on the held reader; the owner stops.
    stop.send_replace(true);
    release_tx.send(()).unwrap();
    let demanded = demand.join().unwrap();
    assert!(demanded.is_err(), "the stopped demand reports no mirror");

    let left_behind = manager
        .unregister_mirror_provenance(&mirrored.local_topic())
        .unwrap();
    assert!(
        !left_behind,
        "the stop cut the retirement short and left the reader's provenance"
    );
    server_runtime.block_on(async {
        tokio::time::timeout(STEP, serving).await.unwrap().unwrap();
    });
    plane.invalidate_account().unwrap();
    server_runtime.block_on(server_endpoint.close());
}
