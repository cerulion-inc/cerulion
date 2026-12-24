// SPDX-License-Identifier: AGPL-3.0-only
//! Live ROS 2 Humble and Jazzy interop test for cerulion_dds.
//!
//! Exercises the default-featured binary (jazzy/live) against real
//! demo_nodes_cpp talker and listener processes on either ROS 2 Humble
//! (24-byte GID) or ROS 2 Jazzy (16-byte GID):
//!
//! 1. LiveDiscovery decodes ros_discovery_info at runtime and finds both
//!    /talker and /listener with zero decode failures.
//! 2. ROS 2 -> Cerulion: subscribes to rt/chatter (std_msgs::msg::dds_::String_)
//!    and receives a real "Hello World: ..." sample from demo_nodes_cpp talker.
//! 3. Cerulion -> ROS 2: publishes a probe string on rt/chatter and verifies
//!    demo_nodes_cpp listener logs "I heard: [<probe>]".
//!
//! Run in a ROS 2 Humble or Jazzy environment with demo_nodes_cpp talker and
//! listener active:
//!   DDS_IFACE=127.0.0.1 DDS_DOMAIN=42 LISTENER_LOG=/tmp/listener.log \
//!     cargo test -p cerulion_dds --test live_humble_interop_test -- --ignored --nocapture

#![cfg(feature = "live")]

use std::net::IpAddr;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use cerulion_dds::{DdsDiscovery, DiscoveryParams, LiveDiscovery};
use futures::StreamExt;
use ros2_client::ros2::{policy, QosPolicyBuilder};
use ros2_client::rustdds::{
    CDRDeserializerAdapter, CDRSerializerAdapter, DomainParticipantBuilder, TopicKind,
};

fn env_iface() -> IpAddr {
    let raw = std::env::var("DDS_IFACE").unwrap_or_else(|_| {
        panic!(
            "PRECONDITION: set DDS_IFACE=<local-ip> (e.g. 127.0.0.1) with demo_nodes_cpp \
             talker and listener running on DDS_DOMAIN."
        )
    });
    raw.parse()
        .unwrap_or_else(|e| panic!("DDS_IFACE={raw:?} is not a valid IP: {e}"))
}

fn env_domain() -> u16 {
    std::env::var("DDS_DOMAIN")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0)
}

fn env_listener_log() -> PathBuf {
    PathBuf::from(std::env::var("LISTENER_LOG").unwrap_or_else(|_| {
        panic!(
            "PRECONDITION: set LISTENER_LOG=<path> pointing to the live demo_nodes_cpp \
             listener stdout/stderr log."
        )
    }))
}

/// True when the listener log content appended after byte offset start
/// contains needle. Content written by an earlier run before start is
/// ignored, so a reused log file cannot satisfy the check on its own.
fn appended_log_contains(contents: &[u8], start: u64, needle: &str) -> bool {
    let start = usize::try_from(start).unwrap_or(usize::MAX);
    if contents.len() < start {
        // The log was truncated since the offset was taken; judge what is there.
        return String::from_utf8_lossy(contents).contains(needle);
    }
    String::from_utf8_lossy(&contents[start..]).contains(needle)
}

#[test]
#[ignore = "live-peer: needs demo_nodes_cpp talker and listener on DDS_IFACE/DDS_DOMAIN"]
fn live_discovers_nodes_and_exchanges_chatter_both_directions() {
    let iface = env_iface();
    let domain_id = env_domain();
    let listener_log = env_listener_log();

    // 1. Discovery: default-featured binary must decode both 24-byte (Humble)
    //    and 16-byte (Jazzy) ros_discovery_info PEIs at runtime.
    let params = DiscoveryParams {
        only_networks: vec![iface],
        domain_id,
        window: Duration::from_secs(6),
    };
    let result = LiveDiscovery
        .discover(&params)
        .expect("LiveDiscovery should succeed against live ROS 2 peers");

    assert_eq!(
        result.ros_discovery_info_decode_failures, 0,
        "expected zero ros_discovery_info decode failures"
    );

    let node_fqns: Vec<String> = result
        .nodes
        .iter()
        .map(|n| n.fully_qualified_name())
        .collect();
    assert!(
        node_fqns.iter().any(|n| n == "/talker"),
        "expected /talker in decoded ros_discovery_info nodes, got: {node_fqns:?}"
    );
    assert!(
        node_fqns.iter().any(|n| n == "/listener"),
        "expected /listener in decoded ros_discovery_info nodes, got: {node_fqns:?}"
    );
    assert!(
        result
            .endpoints
            .iter()
            .any(|e| e.dds_topic == "rt/chatter" && e.type_name == "std_msgs::msg::dds_::String_"),
        "expected rt/chatter endpoint in discovery snapshot"
    );

    // 2 & 3. Bidirectional message exchange on rt/chatter over raw rustdds.
    let dp = DomainParticipantBuilder::new(domain_id)
        .with_only_networks([iface])
        .build()
        .expect("build rustdds DomainParticipant");

    let qos = QosPolicyBuilder::new()
        .reliable(ros2_client::ros2::Duration::ZERO)
        .durability(policy::Durability::Volatile)
        .history(policy::History::KeepLast { depth: 10 })
        .build();

    let chatter_topic = dp
        .create_topic(
            "rt/chatter".to_string(),
            "std_msgs::msg::dds_::String_".to_string(),
            &qos,
            TopicKind::NoKey,
        )
        .expect("create rt/chatter topic");

    let sub = dp.create_subscriber(&qos).expect("create subscriber");
    let reader = sub
        .create_simple_datareader_no_key::<String, CDRDeserializerAdapter<String>>(
            &chatter_topic,
            Some(qos.clone()),
        )
        .expect("create rt/chatter reader");

    let pub_ = dp.create_publisher(&qos).expect("create publisher");
    let writer = pub_
        .create_datawriter_no_key::<String, CDRSerializerAdapter<String>>(&chatter_topic, Some(qos))
        .expect("create rt/chatter writer");

    // Direction 1: ROS 2 talker -> Cerulion reader.
    let rx_msg = smol::block_on(async {
        let stream = reader.as_async_stream();
        let deadline = Instant::now() + Duration::from_secs(15);
        let timer = smol::Timer::at(deadline);
        futures::pin_mut!(stream, timer);
        loop {
            let next = stream.next();
            futures::pin_mut!(next);
            match futures::future::select(next, timer.as_mut()).await {
                futures::future::Either::Left((Some(Ok(sample)), _)) => {
                    let msg = sample.into_value();
                    if msg.starts_with("Hello World:") {
                        return Some(msg);
                    }
                }
                futures::future::Either::Left((Some(Err(_)), _)) => continue,
                futures::future::Either::Left((None, _)) => return None,
                futures::future::Either::Right((_, _)) => return None,
            }
        }
    });
    assert!(
        rx_msg.is_some(),
        "did not receive a Hello World message from demo_nodes_cpp talker within 15s"
    );

    // Direction 2: Cerulion writer -> ROS 2 listener.
    let log_start = std::fs::metadata(&listener_log)
        .map(|m| m.len())
        .unwrap_or(0);
    let probe = "cerulion-dds-interop-probe";
    let expected_log = format!("I heard: [{probe}]");
    let delivered = smol::block_on(async {
        let deadline = Instant::now() + Duration::from_secs(15);
        while Instant::now() < deadline {
            let _ = writer.write(probe.to_string(), None);
            if let Ok(contents) = std::fs::read(&listener_log) {
                if appended_log_contains(&contents, log_start, &expected_log) {
                    return true;
                }
            }
            smol::Timer::after(Duration::from_millis(200)).await;
        }
        false
    });
    assert!(
        delivered,
        "demo_nodes_cpp listener did not log {expected_log:?} within 15s; log:\n{}",
        std::fs::read_to_string(&listener_log).unwrap_or_default()
    );
}

#[test]
fn listener_check_ignores_probe_line_from_an_earlier_run() {
    let earlier = b"[INFO] I heard: [cerulion-dds-interop-probe]\n";
    let start = earlier.len() as u64;
    assert!(
        !appended_log_contains(earlier, start, "I heard: [cerulion-dds-interop-probe]"),
        "a probe line written before this run must not count"
    );
    let mut current = earlier.to_vec();
    current.extend_from_slice(b"[INFO] I heard: [cerulion-dds-interop-probe]\n");
    assert!(appended_log_contains(
        &current,
        start,
        "I heard: [cerulion-dds-interop-probe]"
    ));
}
