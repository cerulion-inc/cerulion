// SPDX-License-Identifier: AGPL-3.0-only
//! The rmw graph registry `/__cerulion/rmw_graph` over real shared memory.
//!
//! Each arm builds its own managers on an isolated iceoryx2 root, so two
//! managers stand in for two processes on one host. Hostile and silent peers
//! are raw iceoryx2 ports opened with the module's public constants; the
//! failed-open arm opens a service with a different config on purpose.
//! The killed-writer arm runs a real child process and kills it, because a
//! `Dead` owner node exists only after its process is gone.
//!
//! Expected maps are written by hand in each arm. Every arm except the child
//! entry point is `#[serial]`.
//! Root tags stay short: on macOS a doorbell listener is a socket whose path
//! holds the root, and a long root makes the listener fail to open.
//!
//! ```text
//! cargo test -p cerulion_core --test rmw_graph_registry_iox2_test -- --test-threads=1
//! ```

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerulion_core::testing::{child_iceoryx_config, kill_child_holding_ports, IsolatedRoot};
use cerulion_core::transport::dead_node_sweep::sweep_node_config;
use cerulion_core::transport::rmw_graph_registry::{
    decode_frame, encode_snapshot, send_budget, GatherCompleteness, RmwGraphFrameError,
    RmwGraphGather, RmwGraphGatherFold, RmwGraphGatherWindow, RmwGraphWriter,
    MAX_RMW_GRAPH_TOPIC_LEN, MAX_RMW_GRAPH_TYPE_LEN, RMW_GRAPH_DOORBELL_SERVICE_NAME,
    RMW_GRAPH_FRAME_LEN, RMW_GRAPH_MAX_NODES, RMW_GRAPH_MAX_READERS, RMW_GRAPH_MAX_WRITERS,
    RMW_GRAPH_QUEUE_DEPTH, RMW_GRAPH_REGISTRY_SERVICE_NAME,
};
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::TransportError;
use iceoryx2::prelude::{CallbackProgression, NodeBuilder, ServiceName};
use iceoryx2::service::ipc_threadsafe::Service as Ipc;
use iceoryx2::service::port_factory::PortFactory as _;
use serial_test::serial;
use tracing_test::traced_test;

/// A ceiling, never a wait: a settled gather returns as soon as it has heard
/// every live writer.
const SETTLE_WINDOW: Duration = Duration::from_secs(5);

/// The window for an arm whose gather is expected to end `Incomplete`.
const SHORT_WINDOW: Duration = Duration::from_millis(300);

const CHILD_READY: &str = "CHILD_RMW_GRAPH_WRITER_READY";
const CHILD_TOPIC: &str = "/child/joint_states";
const CHILD_TYPE: &str = "sensor_msgs/msg/JointState";

fn manager(tag: &str, config: &iceoryx2::config::Config) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("rmwg_{tag}"),
            ..Default::default()
        },
        config.clone(),
    )
    .expect("manager on the isolated root")
}

/// A raw iceoryx2 node on `config` that never reaps another node.
fn raw_node(config: &iceoryx2::config::Config) -> iceoryx2::node::Node<Ipc> {
    NodeBuilder::new()
        .config(&sweep_node_config(config))
        .create::<Ipc>()
        .expect("raw node")
}

/// The registry service opened the way the module opens it.
fn raw_registry(
    node: &iceoryx2::node::Node<Ipc>,
) -> iceoryx2::service::port_factory::publish_subscribe::PortFactory<Ipc, [u8], ()> {
    let name: ServiceName = RMW_GRAPH_REGISTRY_SERVICE_NAME
        .try_into()
        .expect("service name");
    node.service_builder(&name)
        .publish_subscribe::<[u8]>()
        .subscriber_max_buffer_size(RMW_GRAPH_QUEUE_DEPTH)
        .max_subscribers(RMW_GRAPH_MAX_READERS)
        .max_publishers(RMW_GRAPH_MAX_WRITERS)
        .max_nodes(RMW_GRAPH_MAX_NODES)
        .history_size(0)
        .enable_safe_overflow(true)
        .open_or_create()
        .expect("raw registry service")
}

fn map(rows: &[(&str, &[&str])]) -> BTreeMap<String, BTreeSet<String>> {
    rows.iter()
        .map(|&(topic, types)| {
            (
                topic.to_string(),
                types.iter().map(|t| t.to_string()).collect(),
            )
        })
        .collect()
}

fn settled(rows: &[(&str, &[&str])]) -> RmwGraphGather {
    RmwGraphGather {
        topics: map(rows),
        completeness: GatherCompleteness::Settled,
    }
}

fn gather(reader: &TransportManager, own: Option<u128>, window: Duration) -> RmwGraphGather {
    reader
        .gather_rmw_graph(own, RmwGraphGatherWindow::fixed(window))
        .expect("gather")
}

#[test]
#[serial]
fn a_missing_or_malformed_marker_does_not_hide_another_publisher() {
    use cerulion_core::transport::rmw_graph_registry::{EndpointRecord, QosSnapshot};
    use cerulion_core::wire::MaxSliceLen;

    let root = IsolatedRoot::mint("rg_pub");
    let tm = manager("publisher", &root.config());
    let reader = manager("reader", &root.config()).open_rmw_graph_writer();
    let writer = tm.open_rmw_graph_writer();
    let mut config = tm.default_topic_config();
    config.max_publishers = Some(2);
    let port = tm
        .create_publisher_with_topic_config("/points", MaxSliceLen::const_new(256), 0, config)
        .unwrap();
    let record = EndpointRecord {
        node_name: "source".into(),
        node_namespace: "/arm".into(),
        type_name: "geometry_msgs/msg/Point".into(),
        endpoint_gid: port.publisher_id().to_le_bytes(),
        qos: QosSnapshot {
            reliability: 1,
            durability: 2,
            history: 1,
            requested_depth: 8,
            provisioned_depth: 0,
        },
    };
    let read = || {
        let mut records = Vec::new();
        reader
            .append_remote_publishers("/points", &mut records)
            .expect("publisher lookup");
        let count = reader
            .count_remote_publishers("/points")
            .expect("publisher count");
        assert_eq!(count, records.len(), "count and info must agree");
        records
            .into_iter()
            .map(|r| r.endpoint_gid)
            .collect::<Vec<_>>()
    };
    writer.add("/points", &record.type_name).unwrap();
    assert!(read().is_empty(), "a topic pair alone carries no identity");
    writer.advertise_publisher("/points", &record).unwrap();
    let node = raw_node(&root.config());
    let data = node
        .service_builder(&"/points/data".try_into().unwrap())
        .publish_subscribe::<[u8]>()
        .open()
        .unwrap();
    let other = data
        .publisher_builder()
        .initial_max_slice_len(256)
        .create()
        .unwrap();
    let name = format!("/__cerulion/rmw_publisher/v1/{:032x}", other.id().value());
    let _malformed = node
        .service_builder(&name.as_str().try_into().unwrap())
        .event()
        .create()
        .unwrap();
    assert_eq!(read(), [record.endpoint_gid]);
    writer.withdraw_publisher(record.endpoint_gid);
    assert!(
        read().is_empty(),
        "a data port alone is not a ROS publisher"
    );
    let stranger = manager("stranger", &root.config()).open_rmw_graph_writer();
    stranger.advertise_publisher("/points", &record).unwrap();
    assert!(
        read().is_empty(),
        "the marker must belong to the data port owner"
    );
    stranger.withdraw_publisher(record.endpoint_gid);
    writer.advertise_publisher("/other", &record).unwrap();
    assert!(read().is_empty(), "the topic must match the data service");
}

#[test]
#[serial]
fn subscriber_only_node_cannot_spoof_publisher_markers_even_on_full_topic() {
    use cerulion_core::transport::rmw_graph_registry::{EndpointRecord, QosSnapshot};
    use cerulion_core::wire::MaxSliceLen;
    use iceoryx2::service::builder::publish_subscribe::PublishSubscribeOpenError;

    let root = IsolatedRoot::mint("rg_spoof");
    let pub_a = manager("spoof_pub_a", &root.config());
    let pub_b = manager("spoof_pub_b", &root.config());
    let sub_only = manager("spoof_sub", &root.config());
    let reader = manager("spoof_reader", &root.config()).open_rmw_graph_writer();
    let writer_a = pub_a.open_rmw_graph_writer();
    let writer_b = pub_b.open_rmw_graph_writer();
    let sub_writer = sub_only.open_rmw_graph_writer();

    let qos = QosSnapshot {
        reliability: 1,
        durability: 2,
        history: 1,
        requested_depth: 8,
        provisioned_depth: 0,
    };

    // Pre-create `/spoof/data` with max_nodes = 3 so pub_a, pub_b, and
    // sub_only fill every node slot on the data service.
    let seed_node = raw_node(&root.config());
    let data_name: ServiceName = "/spoof/data".try_into().unwrap();
    let attrs = cerulion_core::transport::wire_header_attribute::data_service_specifier().unwrap();
    let seed = seed_node
        .service_builder(&data_name)
        .publish_subscribe::<[u8]>()
        .max_nodes(3)
        .max_publishers(2)
        .max_subscribers(2)
        .subscriber_max_buffer_size(16)
        .subscriber_max_borrowed_samples(4)
        .history_size(16)
        .enable_safe_overflow(true)
        .create_with_attributes(&attrs)
        .unwrap();

    let mut cfg = pub_a.default_topic_config();
    cfg.max_publishers = Some(2);
    let port_a = pub_a
        .create_publisher_with_topic_config("/spoof", MaxSliceLen::const_new(256), 0, cfg)
        .unwrap();
    drop(seed);
    drop(seed_node);

    let port_b = pub_b
        .create_publisher_with_topic_config("/spoof", MaxSliceLen::const_new(256), 0, cfg)
        .unwrap();
    // Attach sub_only to `/spoof/data` as a subscriber-only node (no publisher
    // port on `/spoof`).
    let _sub = sub_only.create_subscriber("/spoof").unwrap();

    // Anti-vacuity: `/spoof/data` is genuinely full at max_nodes = 3.
    let probe = raw_node(&root.config());
    assert!(matches!(
        probe
            .service_builder(&data_name)
            .publish_subscribe::<[u8]>()
            .open(),
        Err(PublishSubscribeOpenError::ExceedsMaxNumberOfNodes)
    ));

    let gid_a = port_a.publisher_id().to_le_bytes();
    let gid_b = port_b.publisher_id().to_le_bytes();
    let gid_fake = 0x1122_3344_5566_7788_99aa_bbcc_ddee_ff01u128.to_le_bytes();

    let rec_a = EndpointRecord {
        node_name: "real_pub_a".into(),
        node_namespace: "/".into(),
        type_name: "geometry_msgs/msg/Point".into(),
        endpoint_gid: gid_a,
        qos,
    };
    writer_a.advertise_publisher("/spoof", &rec_a).unwrap();

    // sub_only is alive on `/spoof/data`, so it attempts to spoof:
    // 1) pub_b's real publisher GID (owned by pub_b, not sub_only), and
    // 2) an arbitrary fake GID with no publisher port on `/spoof/data`.
    let spoof_real_gid = EndpointRecord {
        node_name: "spoof_real".into(),
        node_namespace: "/".into(),
        type_name: "geometry_msgs/msg/Point".into(),
        endpoint_gid: gid_b,
        qos,
    };
    let spoof_fake_gid = EndpointRecord {
        node_name: "spoof_fake".into(),
        node_namespace: "/".into(),
        type_name: "geometry_msgs/msg/Point".into(),
        endpoint_gid: gid_fake,
        qos,
    };
    sub_writer
        .advertise_publisher("/spoof", &spoof_real_gid)
        .unwrap();
    sub_writer
        .advertise_publisher("/spoof", &spoof_fake_gid)
        .unwrap();

    let mut records = Vec::new();
    reader
        .append_remote_publishers("/spoof", &mut records)
        .expect("publisher lookup must succeed on a full topic");
    let count = reader
        .count_remote_publishers("/spoof")
        .expect("publisher count must succeed on a full topic");
    assert_eq!(
        count, 1,
        "only real_pub_a may be counted; subscriber-only spoofed markers must be ignored"
    );
    assert_eq!(
        records.iter().map(|r| r.endpoint_gid).collect::<Vec<_>>(),
        vec![gid_a],
        "only real_pub_a may be listed; subscriber-only spoofed markers must be rejected"
    );

    // Once sub_only withdraws its spoof and pub_b advertises its own marker,
    // both real publishers are discovered even while `/spoof/data` stays full.
    sub_writer.withdraw_publisher(gid_b);
    let rec_b = EndpointRecord {
        node_name: "real_pub_b".into(),
        node_namespace: "/".into(),
        type_name: "geometry_msgs/msg/Point".into(),
        endpoint_gid: gid_b,
        qos,
    };
    writer_b.advertise_publisher("/spoof", &rec_b).unwrap();

    records.clear();
    reader
        .append_remote_publishers("/spoof", &mut records)
        .expect("publisher lookup after real advertise");
    let count = reader
        .count_remote_publishers("/spoof")
        .expect("publisher count after real advertise");
    assert_eq!(count, 2);
    let mut expected = [gid_a, gid_b];
    expected.sort();
    assert_eq!(
        records.iter().map(|r| r.endpoint_gid).collect::<Vec<_>>(),
        expected
    );

    drop(_sub);
    drop(port_b);
    drop(port_a);
}

#[test]
#[serial]
fn publisher_lookup_reads_remote_publishers_when_data_service_node_slots_are_full() {
    use cerulion_core::transport::rmw_graph_registry::{EndpointRecord, QosSnapshot};
    use cerulion_core::wire::MaxSliceLen;
    use iceoryx2::service::builder::publish_subscribe::PublishSubscribeOpenError;

    let root = IsolatedRoot::mint("rg_full");
    let pub_a = manager("full_a", &root.config());
    let pub_b = manager("full_b", &root.config());
    let reader_tm = manager("full_r", &root.config());
    let writer_a = pub_a.open_rmw_graph_writer();
    let writer_b = pub_b.open_rmw_graph_writer();
    let reader = reader_tm.open_rmw_graph_writer();

    // Pre-create `/full/data` with max_nodes = 2 so pub_a and pub_b fill every
    // node slot on the data service.
    {
        let seed_node = raw_node(&root.config());
        let data_name: ServiceName = "/full/data".try_into().unwrap();
        let attrs =
            cerulion_core::transport::wire_header_attribute::data_service_specifier().unwrap();
        let _seed = seed_node
            .service_builder(&data_name)
            .publish_subscribe::<[u8]>()
            .max_nodes(2)
            .max_publishers(2)
            .max_subscribers(2)
            .subscriber_max_buffer_size(16)
            .subscriber_max_borrowed_samples(4)
            .history_size(16)
            .enable_safe_overflow(true)
            .create_with_attributes(&attrs)
            .unwrap();
        let mut cfg = pub_a.default_topic_config();
        cfg.max_publishers = Some(2);
        let port_a = pub_a
            .create_publisher_with_topic_config("/full", MaxSliceLen::const_new(256), 0, cfg)
            .unwrap();
        // Hold port_a by returning it out of the block after dropping seed_node.
        let gid_a = port_a.publisher_id().to_le_bytes();
        let rec_a = EndpointRecord {
            node_name: "node_a".into(),
            node_namespace: "/".into(),
            type_name: "geometry_msgs/msg/Point".into(),
            endpoint_gid: gid_a,
            qos: QosSnapshot {
                reliability: 1,
                durability: 2,
                history: 1,
                requested_depth: 8,
                provisioned_depth: 0,
            },
        };
        writer_a.advertise_publisher("/full", &rec_a).unwrap();
        drop(_seed);
        drop(seed_node);

        let mut cfg_b = pub_b.default_topic_config();
        cfg_b.max_publishers = Some(2);
        let port_b = pub_b
            .create_publisher_with_topic_config("/full", MaxSliceLen::const_new(256), 0, cfg_b)
            .unwrap();
        let gid_b = port_b.publisher_id().to_le_bytes();
        let rec_b = EndpointRecord {
            node_name: "node_b".into(),
            node_namespace: "/".into(),
            type_name: "geometry_msgs/msg/Point".into(),
            endpoint_gid: gid_b,
            qos: QosSnapshot {
                reliability: 1,
                durability: 2,
                history: 1,
                requested_depth: 8,
                provisioned_depth: 0,
            },
        };
        writer_b.advertise_publisher("/full", &rec_b).unwrap();

        // Anti-vacuity: opening `/full/data` from a third node really fails
        // with ExceedsMaxNumberOfNodes.
        let probe = raw_node(&root.config());
        let data_name: ServiceName = "/full/data".try_into().unwrap();
        assert!(matches!(
            probe
                .service_builder(&data_name)
                .publish_subscribe::<[u8]>()
                .open(),
            Err(PublishSubscribeOpenError::ExceedsMaxNumberOfNodes)
        ));

        let mut records = Vec::new();
        reader
            .append_remote_publishers("/full", &mut records)
            .expect("marker discovery must succeed on a full topic");
        let count = reader
            .count_remote_publishers("/full")
            .expect("marker count must succeed on a full topic");
        assert_eq!(count, 2);
        let mut expected = [gid_a, gid_b];
        expected.sort();
        let got: Vec<[u8; 16]> = records.iter().map(|r| r.endpoint_gid).collect();
        assert_eq!(got, expected);

        // Own node is excluded when pub_a queries: only pub_b is remote.
        assert_eq!(writer_a.count_remote_publishers("/full").unwrap(), 1);
        let mut from_a = Vec::new();
        writer_a
            .append_remote_publishers("/full", &mut from_a)
            .unwrap();
        assert_eq!(from_a.len(), 1);
        assert_eq!(from_a[0].endpoint_gid, gid_b);

        // Withdrawing the marker hides the publisher even while the data port
        // remains alive (e.g. pinned by an outstanding loan).
        writer_a.withdraw_publisher(gid_a);
        assert_eq!(reader.count_remote_publishers("/full").unwrap(), 1);
        let mut after_withdraw = Vec::new();
        reader
            .append_remote_publishers("/full", &mut after_withdraw)
            .unwrap();
        assert_eq!(after_withdraw.len(), 1);
        assert_eq!(after_withdraw[0].endpoint_gid, gid_b);

        drop(port_b);
        drop(port_a);
    }
}

#[test]
#[serial]
fn publisher_lookup_surfaces_errors_and_treats_absence_as_empty() {
    let root = IsolatedRoot::mint("rg_err");
    let reader = manager("err_r", &root.config()).open_rmw_graph_writer();

    // Non-existent topic is a legitimate empty result.
    let mut records = Vec::new();
    assert!(reader
        .append_remote_publishers("/absent", &mut records)
        .is_ok());
    assert!(records.is_empty());
    assert_eq!(reader.count_remote_publishers("/absent").unwrap(), 0);

    // Invalid/overlong topic name surfaces an error rather than Ok(0).
    let overlong = format!("/{}", "a".repeat(300));
    assert!(reader
        .append_remote_publishers(&overlong, &mut records)
        .is_err());
    assert!(reader.count_remote_publishers(&overlong).is_err());
}

#[test]
#[serial]
fn registry_services_never_list_as_topics_while_a_writer_is_live() {
    let root = IsolatedRoot::mint("rg_a");
    let tm = manager("names_w", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer
        .add("/chatter", "std_msgs/msg/String")
        .expect("valid pair");
    assert!(writer.writer_id().is_some(), "the writer is live");

    let mut services = BTreeSet::new();
    <Ipc as iceoryx2::service::Service>::list(&root.config(), |details| {
        services.insert(details.static_details.name().as_str().to_string());
        CallbackProgression::Continue
    })
    .expect("list services");
    assert!(
        services.contains(RMW_GRAPH_REGISTRY_SERVICE_NAME)
            && services.contains(RMW_GRAPH_DOORBELL_SERVICE_NAME),
        "both registry services exist while the writer is live: {services:?}"
    );

    let topics = tm.list_topics().expect("list topics");
    assert!(
        topics
            .iter()
            .all(|t| !t.starts_with("/__cerulion/rmw_graph")),
        "a registry service listed as a topic: {topics:?}"
    );
}

#[test]
#[serial]
fn two_writers_gather_to_the_hand_written_map_and_settle_the_same_way_twice() {
    let root = IsolatedRoot::mint("rg_b");
    let a = manager("two_a", &root.config());
    let b = manager("two_b", &root.config());
    let reader = manager("two_r", &root.config());
    let wa = a.open_rmw_graph_writer();
    let wb = b.open_rmw_graph_writer();
    wa.add("/joint_states", "sensor_msgs/msg/JointState")
        .expect("pair");
    wa.add("/rosout", "rcl_interfaces/msg/Log").expect("pair");
    wb.add("/cmd_vel", "geometry_msgs/msg/Twist").expect("pair");
    wb.add("/rosout", "rcl_interfaces/msg/Log").expect("pair");

    let expected = settled(&[
        ("/cmd_vel", &["geometry_msgs/msg/Twist"]),
        ("/joint_states", &["sensor_msgs/msg/JointState"]),
        ("/rosout", &["rcl_interfaces/msg/Log"]),
    ]);
    let first = gather(&reader, None, SETTLE_WINDOW);
    let second = gather(&reader, None, SETTLE_WINDOW);
    assert_eq!(first, expected);
    assert_eq!(second, expected);

    // A writer does not wait for itself, and its own pairs are not returned.
    assert_eq!(
        gather(&a, wa.writer_id(), SETTLE_WINDOW),
        settled(&[
            ("/cmd_vel", &["geometry_msgs/msg/Twist"]),
            ("/rosout", &["rcl_interfaces/msg/Log"]),
        ])
    );
}

#[test]
#[serial]
fn refcounts_keep_a_pair_until_its_last_endpoint_is_removed() {
    let root = IsolatedRoot::mint("rg_c");
    let tm = manager("refs_w", &root.config());
    let reader = manager("refs_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer
        .add("/scan", "sensor_msgs/msg/LaserScan")
        .expect("pair");
    writer
        .add("/scan", "sensor_msgs/msg/LaserScan")
        .expect("pair");

    writer.remove("/scan", "sensor_msgs/msg/LaserScan");
    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/scan", &["sensor_msgs/msg/LaserScan"])])
    );

    // An unknown pair, and a known topic with an unknown type, change nothing.
    writer.remove("/never_added", "std_msgs/msg/Empty");
    writer.remove("/scan", "sensor_msgs/msg/PointCloud2");
    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/scan", &["sensor_msgs/msg/LaserScan"])])
    );

    // The last endpoint goes: the writer is still heard, with nothing to list.
    writer.remove("/scan", "sensor_msgs/msg/LaserScan");
    assert_eq!(gather(&reader, None, SETTLE_WINDOW), settled(&[]));

    // A new pair after that is a newer generation, and a gather sees it.
    writer
        .add("/cloud", "sensor_msgs/msg/PointCloud2")
        .expect("pair");
    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/cloud", &["sensor_msgs/msg/PointCloud2"])])
    );
}

#[test]
#[serial]
fn a_snapshot_larger_than_one_frame_arrives_whole() {
    let root = IsolatedRoot::mint("rg_d");
    let tm = manager("big_w", &root.config());
    let reader = manager("big_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    // 50 entries of 50 bytes each do not fit one 2048-byte frame.
    let topics: Vec<String> = (0..50)
        .map(|i| format!("/robot/topic_num_{i:03}"))
        .collect();
    for topic in &topics {
        writer
            .add(topic, "sensor_msgs/msg/JointState")
            .expect("pair");
    }
    let frames = encode_snapshot(
        1,
        1,
        topics
            .iter()
            .map(|t| (t.as_str(), "sensor_msgs/msg/JointState")),
    )
    .expect("encode");
    assert_eq!(
        frames.len(),
        2,
        "precondition: the snapshot needs two parts"
    );

    let got = gather(&reader, None, SETTLE_WINDOW);
    assert_eq!(got.completeness, GatherCompleteness::Settled);
    assert_eq!(got.topics.len(), 50);
    assert_eq!(
        got.topics.keys().next().map(String::as_str),
        Some("/robot/topic_num_000")
    );
    assert_eq!(
        got.topics.keys().next_back().map(String::as_str),
        Some("/robot/topic_num_049")
    );
    assert!(got
        .topics
        .values()
        .all(|types| types == &BTreeSet::from(["sensor_msgs/msg/JointState".to_string()])));
}

/// 387 pairs whose topic and type names both take the 256-byte limit. One
/// entry is 516 bytes, so a 2048-byte frame holds 3 and the snapshot needs
/// 129 parts, one more than a reader queue holds.
fn add_a_129_part_snapshot(writer: &RmwGraphWriter) -> Vec<(String, String)> {
    let type_name = format!("pkg/msg/{}", "T".repeat(MAX_RMW_GRAPH_TYPE_LEN - 8));
    let pairs: Vec<(String, String)> = (0..387)
        .map(|i| {
            let head = format!("/big_{i:03}_");
            let topic = format!("{head}{}", "x".repeat(MAX_RMW_GRAPH_TOPIC_LEN - head.len()));
            (topic, type_name.clone())
        })
        .collect();
    for (topic, type_name) in &pairs {
        writer.add(topic, type_name).expect("pair");
    }
    let frames = encode_snapshot(1, 1, pairs.iter().map(|(t, ty)| (t.as_str(), ty.as_str())))
        .expect("encode");
    assert_eq!(
        frames.len(),
        129,
        "precondition: the snapshot needs 129 parts"
    );
    assert!(frames.len() > RMW_GRAPH_QUEUE_DEPTH);
    pairs
}

fn assert_holds_every_pair(
    topics: &BTreeMap<String, BTreeSet<String>>,
    pairs: &[(String, String)],
) {
    assert_eq!(topics.len(), 387);
    let first = topics.keys().next().expect("a first topic");
    assert!(first.starts_with("/big_000_") && first.len() == 256);
    let last = topics.keys().next_back().expect("a last topic");
    assert!(last.starts_with("/big_386_") && last.len() == 256);
    for (topic, type_name) in pairs {
        assert_eq!(
            topics.get(topic),
            Some(&BTreeSet::from([type_name.clone()])),
            "every pair arrives"
        );
    }
}

#[test]
#[serial]
fn a_snapshot_larger_than_the_reader_queue_settles_with_every_pair_before_and_after_a_change() {
    let root = IsolatedRoot::mint("rg_q");
    let tm = manager("deep_w", &root.config());
    let reader = manager("deep_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    let mut pairs = add_a_129_part_snapshot(&writer);

    let got = gather(&reader, None, SETTLE_WINDOW);
    assert_eq!(got.completeness, GatherCompleteness::Settled);
    assert_holds_every_pair(&got.topics, &pairs);

    // A change after the walk moved on: the next gather holds the new set,
    // not parts of the old one.
    let (gone_topic, gone_type) = pairs.remove(0);
    writer.remove(&gone_topic, &gone_type);
    writer.add("/late", "pkg/msg/Late").expect("pair");
    let got = gather(&reader, None, SETTLE_WINDOW);
    assert_eq!(got.completeness, GatherCompleteness::Settled);
    assert_eq!(got.topics.len(), 387);
    assert!(
        !got.topics.contains_key(&gone_topic),
        "the removed pair is gone"
    );
    assert_eq!(
        got.topics.get("/late"),
        Some(&BTreeSet::from(["pkg/msg/Late".to_string()]))
    );
    for (topic, type_name) in &pairs {
        assert_eq!(
            got.topics.get(topic),
            Some(&BTreeSet::from([type_name.clone()]))
        );
    }
}

/// With two writers listed on the service, one send carries 32 parts: an
/// even share of half a 128-frame queue. The pump's own interval sends are
/// held, so the one ring here causes the one send that is counted.
#[test]
#[serial]
fn a_send_carries_its_share_of_half_a_queue_when_two_writers_are_listed() {
    let root = IsolatedRoot::mint("rg_t");
    let tm = manager("share_w", &root.config());
    let other = manager("share_o", &root.config());
    let writer = tm.open_rmw_graph_writer();
    add_a_129_part_snapshot(&writer);
    let other_writer = other.open_rmw_graph_writer();
    other_writer.add("/other", "pkg/msg/Other").expect("pair");
    writer.hold_timed_sends_for_test(true);
    let bell = raw_doorbell_notifier(&raw_node(&root.config()));

    assert_eq!(
        sent_after_one_ring(&writer, &bell),
        32,
        "one send with two writers listed"
    );
}

/// The window of the big-snapshot tests: a bound that only a hang reaches.
/// These tests pin that a writer that keeps answering is heard whole, which
/// does not depend on how fast a loaded host schedules 64 pump threads, so no
/// outcome here may hinge on a clock. How fast a gather rings again is pinned
/// by the pure `next_pass` unit test in `rmw_graph_registry.rs`. The writers'
/// own interval sends are held, so every send comes from a ring.
const BIG_SNAPSHOT_WINDOW: RmwGraphGatherWindow = RmwGraphGatherWindow {
    idle: Duration::from_secs(600),
    limit: Duration::from_secs(600),
};

/// With sixteen writers listed, one send carries 4 parts, so the 129-part
/// snapshot needs 33 sends, one per ring. The gather rings again as each send
/// arrives and hears every writer whole.
#[test]
#[serial]
fn a_snapshot_that_needs_33_sends_settles_whole() {
    let root = IsolatedRoot::mint("rg_p");
    let tm = manager("pace_w", &root.config());
    let reader = manager("pace_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    let pairs = add_a_129_part_snapshot(&writer);
    writer.hold_timed_sends_for_test(true);
    let others: Vec<(Arc<TransportManager>, RmwGraphWriter)> = (0..15)
        .map(|i| {
            let other = manager(&format!("pace_{i:02}"), &root.config());
            let other_writer = other.open_rmw_graph_writer();
            other_writer
                .add(&format!("/pace/{i:02}"), "pkg/msg/Pace")
                .expect("pair");
            other_writer.hold_timed_sends_for_test(true);
            (other, other_writer)
        })
        .collect();
    assert_eq!(
        send_budget(others.len() + 1),
        4,
        "precondition: 4 parts a send"
    );

    let got = reader
        .gather_rmw_graph(None, BIG_SNAPSHOT_WINDOW)
        .expect("gather");
    assert_eq!(got.completeness, GatherCompleteness::Settled);
    assert_eq!(got.topics.len(), 387 + 15);
    for (topic, type_name) in &pairs {
        assert_eq!(
            got.topics.get(topic),
            Some(&BTreeSet::from([type_name.clone()]))
        );
    }
    for i in 0..15 {
        assert_eq!(
            got.topics.get(&format!("/pace/{i:02}")),
            Some(&BTreeSet::from(["pkg/msg/Pace".to_string()]))
        );
    }
}

/// The widest legal graph: 64 writers listed, so one send carries 1 part and
/// the 129-part snapshot needs 129 sends, one per ring. The gather lists every
/// topic of every live writer.
#[test]
#[serial]
fn a_snapshot_that_needs_129_sends_lists_every_topic_of_64_writers() {
    let root = IsolatedRoot::mint("rg_w");
    let tm = manager("wide_w", &root.config());
    let reader = manager("wide_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    let pairs = add_a_129_part_snapshot(&writer);
    writer.hold_timed_sends_for_test(true);
    let others: Vec<(Arc<TransportManager>, RmwGraphWriter)> = (0..RMW_GRAPH_MAX_WRITERS - 1)
        .map(|i| {
            let other = manager(&format!("wide_{i:02}"), &root.config());
            let other_writer = other.open_rmw_graph_writer();
            other_writer
                .add(&format!("/wide/{i:02}"), "pkg/msg/Wide")
                .expect("pair");
            other_writer.hold_timed_sends_for_test(true);
            (other, other_writer)
        })
        .collect();
    assert_eq!(
        send_budget(others.len() + 1),
        1,
        "precondition: 1 part a send"
    );

    let got = reader
        .gather_rmw_graph(None, BIG_SNAPSHOT_WINDOW)
        .expect("gather");
    assert_eq!(got.completeness, GatherCompleteness::Settled);
    assert_eq!(got.topics.len(), 387 + 63);
    for (topic, type_name) in &pairs {
        assert_eq!(
            got.topics.get(topic),
            Some(&BTreeSet::from([type_name.clone()]))
        );
    }
    for i in 0..63 {
        assert_eq!(
            got.topics.get(&format!("/wide/{i:02}")),
            Some(&BTreeSet::from(["pkg/msg/Wide".to_string()]))
        );
    }
}

/// A raw notifier on the doorbell the writers created.
fn raw_doorbell_notifier(
    node: &iceoryx2::node::Node<Ipc>,
) -> iceoryx2::port::notifier::Notifier<Ipc> {
    let doorbell_name: ServiceName = RMW_GRAPH_DOORBELL_SERVICE_NAME
        .try_into()
        .expect("service name");
    node.service_builder(&doorbell_name)
        .event()
        .open()
        .expect("the writers created the doorbell")
        .notifier_builder()
        .create()
        .expect("raw notifier")
}

/// Ring once and return the frames the writer sent for it. The caller holds
/// the writer's interval sends, so the ring causes exactly one send and the
/// count moves once, by that send, when the send ends.
fn sent_after_one_ring(
    writer: &RmwGraphWriter,
    bell: &iceoryx2::port::notifier::Notifier<Ipc>,
) -> u64 {
    let before = writer.frames_sent();
    bell.notify().expect("ring");
    let deadline = Instant::now() + SETTLE_WINDOW;
    let mut now = writer.frames_sent();
    while now == before && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(1));
        now = writer.frames_sent();
    }
    now - before
}

/// The pump's interval sends are held, so each ring causes exactly one send,
/// and each is drained only after it is whole. A writer alone on the service
/// sends 64 parts a send (a queue of 128 holds two sends of each listed
/// writer), and the sends walk on from part to part, so the 129 parts are
/// whole after the third send and not before.
#[test]
#[serial]
fn whole_sends_drained_between_rings_deliver_every_part_on_the_third_ring() {
    let root = IsolatedRoot::mint("rg_r");
    let tm = manager("ring_w", &root.config());
    let writer = tm.open_rmw_graph_writer();
    let pairs = add_a_129_part_snapshot(&writer);
    let writer_id = writer.writer_id().expect("the writer is live");
    writer.hold_timed_sends_for_test(true);

    let node = raw_node(&root.config());
    let subscriber = raw_registry(&node)
        .subscriber_builder()
        .create()
        .expect("raw subscriber");
    let bell = raw_doorbell_notifier(&node);

    let mut fold = RmwGraphGatherFold::new();
    let mut complete = Vec::new();
    for ring in 1..=3 {
        assert_eq!(
            sent_after_one_ring(&writer, &bell),
            64,
            "ring {ring} caused one send of a lone writer"
        );
        let mut received = 0;
        while let Some(sample) = subscriber.receive().expect("receive") {
            fold.ingest(decode_frame(sample.payload()).expect("a valid frame"));
            received += 1;
        }
        assert_eq!(received, 64, "ring {ring} delivered its whole send");
        complete.push(fold.is_writer_complete(writer_id));
    }
    assert_eq!(
        complete,
        vec![false, false, true],
        "64 and 128 parts are not the whole snapshot; 192 cover all 129"
    );
    let got = fold.finish(&BTreeSet::from([writer_id]));
    assert_eq!(got.completeness, GatherCompleteness::Settled);
    assert_holds_every_pair(&got.topics, &pairs);
}

#[test]
#[serial]
fn two_types_on_one_topic_come_back_sorted() {
    let root = IsolatedRoot::mint("rg_e");
    let a = manager("types_a", &root.config());
    let b = manager("types_b", &root.config());
    let reader = manager("types_r", &root.config());
    let wa = a.open_rmw_graph_writer();
    let wb = b.open_rmw_graph_writer();
    wa.add("/odom", "nav_msgs/msg/Odometry").expect("pair");
    wb.add("/odom", "geometry_msgs/msg/PoseStamped")
        .expect("pair");

    let got = gather(&reader, None, SETTLE_WINDOW);
    assert_eq!(
        got,
        settled(&[(
            "/odom",
            &["geometry_msgs/msg/PoseStamped", "nav_msgs/msg/Odometry"]
        )])
    );
    let types: Vec<&str> = got.topics["/odom"].iter().map(String::as_str).collect();
    assert_eq!(
        types,
        vec!["geometry_msgs/msg/PoseStamped", "nav_msgs/msg/Odometry"]
    );
}

#[test]
#[serial]
fn a_gather_with_every_reader_slot_taken_is_an_error_until_one_frees() {
    let root = IsolatedRoot::mint("rg_f");
    let tm = manager("slots_w", &root.config());
    let reader = manager("slots_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer.add("/imu", "sensor_msgs/msg/Imu").expect("pair");

    let node = raw_node(&root.config());
    let service = raw_registry(&node);
    let held: Vec<_> = (0..RMW_GRAPH_MAX_READERS)
        .map(|_| service.subscriber_builder().create().expect("hold a slot"))
        .collect();

    match reader.gather_rmw_graph(None, RmwGraphGatherWindow::fixed(SETTLE_WINDOW)) {
        Err(TransportError::Internal { reason }) => assert!(
            reason.contains("could not create the gather subscriber"),
            "unexpected reason: {reason}"
        ),
        other => panic!("a gather with no reader slot must fail, got {other:?}"),
    }

    drop(held);
    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/imu", &["sensor_msgs/msg/Imu"])])
    );
}

#[test]
#[serial]
fn a_lone_writer_settles_at_once_and_a_ring_is_answered_when_one_is_needed() {
    let root = IsolatedRoot::mint("rg_g");
    let tm = manager("lone_w", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer.add("/tf", "tf2_msgs/msg/TFMessage").expect("pair");

    // A raw listener on the doorbell sees a ring the moment it is sent, so
    // its count does not depend on when the writer's pump runs.
    let node = raw_node(&root.config());
    let doorbell_name: ServiceName = RMW_GRAPH_DOORBELL_SERVICE_NAME
        .try_into()
        .expect("service name");
    let doorbell = node
        .service_builder(&doorbell_name)
        .event()
        .open()
        .expect("the writer created the doorbell");
    let rings = doorbell.listener_builder().create().expect("raw listener");

    assert_eq!(gather(&tm, writer.writer_id(), SETTLE_WINDOW), settled(&[]));
    assert_eq!(
        rings.try_wait(|_| {}).expect("read the doorbell"),
        0,
        "a gather with nobody to hear must not ring"
    );

    // Without its own id the writer is required, so the gather rings and the
    // pump answers.
    assert_eq!(
        gather(&tm, None, SETTLE_WINDOW),
        settled(&[("/tf", &["tf2_msgs/msg/TFMessage"])])
    );
    let deadline = Instant::now() + SETTLE_WINDOW;
    while writer.doorbell_rings_answered() == 0 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(
        writer.doorbell_rings_answered() > 0,
        "the ring was answered"
    );
    assert!(
        rings.try_wait(|_| {}).expect("read the doorbell") > 0,
        "the gather rang"
    );
}

#[test]
#[serial]
fn a_dropped_writer_leaves_the_gather() {
    let root = IsolatedRoot::mint("rg_h");
    let tm = manager("drop_w", &root.config());
    let reader = manager("drop_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer
        .add("/map", "nav_msgs/msg/OccupancyGrid")
        .expect("pair");
    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/map", &["nav_msgs/msg/OccupancyGrid"])])
    );

    drop(writer);
    assert_eq!(gather(&reader, None, SETTLE_WINDOW), settled(&[]));
}

#[test]
#[serial]
fn an_invalid_name_is_refused_and_records_nothing() {
    let root = IsolatedRoot::mint("rg_i");
    let tm = manager("bad_w", &root.config());
    let reader = manager("bad_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    let long_topic = format!("/{}", "a".repeat(MAX_RMW_GRAPH_TOPIC_LEN));

    assert_eq!(
        writer.add("", "std_msgs/msg/String"),
        Err(RmwGraphFrameError::EmptyTopic)
    );
    assert_eq!(writer.add("/a", ""), Err(RmwGraphFrameError::EmptyType));
    assert_eq!(
        writer.add(&long_topic, "std_msgs/msg/String"),
        Err(RmwGraphFrameError::TopicTooLong {
            len: MAX_RMW_GRAPH_TOPIC_LEN + 1
        })
    );
    assert_eq!(
        writer.writer_id(),
        None,
        "a refused pair opens no port and publishes nothing"
    );
    assert_eq!(gather(&reader, None, SETTLE_WINDOW), settled(&[]));

    writer.add("/ok", "std_msgs/msg/String").expect("pair");
    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/ok", &["std_msgs/msg/String"])])
    );
}

#[test]
#[serial]
fn a_failed_open_keeps_the_counts_and_opens_on_the_next_call() {
    let root = IsolatedRoot::mint("rg_j");
    let tm = manager("open_w", &root.config());
    let reader = manager("open_r", &root.config());

    // A service of the same name with fewer publisher slots: every open with
    // the module's constants is refused while it exists.
    let node = raw_node(&root.config());
    let name: ServiceName = RMW_GRAPH_REGISTRY_SERVICE_NAME
        .try_into()
        .expect("service name");
    let blocker = node
        .service_builder(&name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .create()
        .expect("incompatible service");

    let writer = tm.open_rmw_graph_writer();
    writer
        .add("/lidar", "sensor_msgs/msg/PointCloud2")
        .expect("pair");
    writer
        .add("/lidar", "sensor_msgs/msg/PointCloud2")
        .expect("pair");
    assert_eq!(writer.writer_id(), None, "the open was refused");
    assert!(
        reader
            .gather_rmw_graph(None, RmwGraphGatherWindow::fixed(SETTLE_WINDOW))
            .is_err(),
        "a gather cannot open the service either"
    );

    drop(blocker);
    drop(node);
    // One of the two endpoints goes; the open runs again on this call.
    writer.remove("/lidar", "sensor_msgs/msg/PointCloud2");
    assert!(writer.writer_id().is_some(), "the open ran again");
    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/lidar", &["sensor_msgs/msg/PointCloud2"])])
    );
}

#[test]
#[serial]
#[traced_test]
fn hostile_frames_are_skipped_and_the_frames_after_them_still_count() {
    let root = IsolatedRoot::mint("rg_k");
    let tm = manager("hostile_w", &root.config());
    let reader = manager("hostile_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer.add("/good", "pkg/msg/Good").expect("pair");

    let node = raw_node(&root.config());
    let service = raw_registry(&node);
    let raw = service
        .publisher_builder()
        .initial_max_slice_len(RMW_GRAPH_FRAME_LEN)
        .create()
        .expect("raw publisher");
    let raw_id = raw.id().value();
    let real_id = writer.writer_id().expect("the writer is live");
    // A frame that claims the real writer's id, with a newer generation than
    // the real writer will ever send.
    let forged = encode_snapshot(real_id, u32::MAX, [("/forged", "pkg/msg/Forged")])
        .expect("encode")[0]
        .clone();
    let mut bad_magic =
        encode_snapshot(raw_id, 1, [("/x", "pkg/msg/X")]).expect("encode")[0].clone();
    bad_magic[0..2].copy_from_slice(&[0xCE, 0x37]);
    let hostile: Vec<Vec<u8>> = vec![
        vec![0xCE, 0x52, 0x01],
        bad_magic,
        forged,
        // Header for part 0 of 1 claiming 65535 entries, with no entry bytes.
        vec![
            0xCE, 0x52, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
            0xFF, 0xFF,
        ],
    ];
    let valid = encode_snapshot(raw_id, 1, [("/raw/ok", "pkg/msg/Ok")]).expect("encode");

    // The gather rings only after it creates its subscriber. Sending before
    // the ring can split the batch across attachment: the valid tail settles
    // the gather without any of the preceding malformed frames reaching it.
    let doorbell_name: ServiceName = RMW_GRAPH_DOORBELL_SERVICE_NAME
        .try_into()
        .expect("service name");
    let doorbell = node
        .service_builder(&doorbell_name)
        .event()
        .open()
        .expect("the writer created the doorbell");
    let rings = doorbell.listener_builder().create().expect("raw listener");

    // Keep the raw publisher listed until the gather finishes.
    let got = std::thread::scope(|scope| {
        let sender = scope.spawn(|| {
            assert!(
                rings.timed_wait(|_| {}, SETTLE_WINDOW).expect("doorbell") > 0,
                "the gather did not ring after opening its subscriber"
            );
            assert_eq!(
                raw.number_of_connected_subscribers().expect("connections"),
                1,
                "the raw publisher must be connected to the gather subscriber"
            );
            for (index, frame) in hostile.iter().chain(&valid).enumerate() {
                let sample = raw.loan_slice_uninit(frame.len()).expect("loan");
                assert_eq!(
                    sample.write_from_slice(frame).send().expect("send"),
                    1,
                    "raw frame {index} must reach the gather subscriber"
                );
            }
        });
        let got = reader.gather_rmw_graph(None, RmwGraphGatherWindow::fixed(SETTLE_WINDOW));
        sender.join().expect("sender thread");
        got
    });

    assert_eq!(
        got.expect("gather"),
        settled(&[("/good", &["pkg/msg/Good"]), ("/raw/ok", &["pkg/msg/Ok"])])
    );
    assert!(logs_contain("rmw graph registry degraded"));
    assert!(logs_contain("what=\"decode\""));
    assert!(logs_contain("what=\"writer_id\""));
}

#[test]
#[serial]
fn a_silent_peer_makes_the_gather_incomplete_and_keeps_what_was_heard() {
    let root = IsolatedRoot::mint("rg_l");
    let tm = manager("silent_w", &root.config());
    let reader = manager("silent_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer.add("/heard", "pkg/msg/Heard").expect("pair");

    let node = raw_node(&root.config());
    let service = raw_registry(&node);
    let _silent = service.publisher_builder().create().expect("raw publisher");

    assert_eq!(
        gather(&reader, None, SHORT_WINDOW),
        RmwGraphGather {
            topics: map(&[("/heard", &["pkg/msg/Heard"])]),
            completeness: GatherCompleteness::Incomplete {
                live_writers: 2,
                writers_heard: 1,
            },
        }
    );
}

/// A peer that sends a part of a new generation every few milliseconds and
/// never completes one keeps the gather past its idle bound, and the limit
/// still ends it.
#[test]
#[serial]
fn a_peer_that_never_completes_a_generation_is_cut_at_the_limit() {
    const WINDOW: RmwGraphGatherWindow = RmwGraphGatherWindow {
        idle: Duration::from_millis(150),
        limit: Duration::from_millis(900),
    };
    let root = IsolatedRoot::mint("rg_t");
    let tm = manager("churn_w", &root.config());
    let reader = manager("churn_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer.add("/heard", "pkg/msg/Heard").expect("pair");

    let node = raw_node(&root.config());
    let service = raw_registry(&node);
    let raw = service
        .publisher_builder()
        .initial_max_slice_len(RMW_GRAPH_FRAME_LEN)
        .create()
        .expect("raw publisher");
    let raw_id = raw.id().value();
    // The thread is joined before any assertion.
    let stop = Arc::new(AtomicBool::new(false));
    let sender = {
        let stop = Arc::clone(&stop);
        std::thread::spawn(move || {
            let mut generation = 1u32;
            while !stop.load(Ordering::Relaxed) {
                // Part 0 of 2, empty; part 1 never comes.
                let mut frame = encode_snapshot(raw_id, generation, [] as [(&str, &str); 0])
                    .expect("encode")[0]
                    .clone();
                frame[26..28].copy_from_slice(&2u16.to_le_bytes());
                let sample = raw.loan_slice_uninit(frame.len()).expect("loan");
                sample.write_from_slice(&frame).send().expect("send");
                generation += 1;
                std::thread::sleep(Duration::from_millis(5));
            }
        })
    };
    let started = Instant::now();
    let got = reader.gather_rmw_graph(None, WINDOW).expect("gather");
    let took = started.elapsed();
    stop.store(true, Ordering::Relaxed);
    sender.join().expect("sender thread");

    assert_eq!(
        got,
        RmwGraphGather {
            topics: map(&[("/heard", &["pkg/msg/Heard"])]),
            completeness: GatherCompleteness::Incomplete {
                live_writers: 2,
                writers_heard: 1,
            },
        }
    );
    assert!(
        took >= WINDOW.limit - Duration::from_millis(50),
        "new parts kept the gather past its idle bound (took {took:?})"
    );
    assert!(
        took < WINDOW.limit + Duration::from_secs(1),
        "the limit ended the gather (took {took:?})"
    );
}

/// The required writers are read again on every pass: a peer that leaves
/// the publisher list during a gather stops being required, so the gather
/// settles without it and without waiting out its window.
#[test]
#[serial]
fn a_peer_that_leaves_during_a_gather_stops_being_required() {
    let root = IsolatedRoot::mint("rg_s");
    let tm = manager("leave_w", &root.config());
    let reader = manager("leave_r", &root.config());
    let writer = tm.open_rmw_graph_writer();
    writer.add("/stays", "pkg/msg/Stays").expect("pair");

    const HELD: Duration = Duration::from_millis(300);
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let config = root.config();
    let peer = std::thread::spawn(move || {
        let node = raw_node(&config);
        let service = raw_registry(&node);
        let silent = service.publisher_builder().create().expect("raw publisher");
        ready_tx.send(()).expect("signal ready");
        std::thread::sleep(HELD);
        drop(silent);
    });
    ready_rx.recv().expect("the silent peer is listed");

    let start = Instant::now();
    let got = gather(&reader, None, SETTLE_WINDOW);
    let elapsed = start.elapsed();
    peer.join().expect("peer thread");

    assert_eq!(got, settled(&[("/stays", &["pkg/msg/Stays"])]));
    assert!(
        elapsed >= HELD - Duration::from_millis(100),
        "the listed silent peer was required until it left (elapsed {elapsed:?})"
    );
    assert!(
        elapsed < SETTLE_WINDOW - Duration::from_secs(2),
        "the gather settled once the peer left (elapsed {elapsed:?})"
    );
}

/// The child half of the killed-writer arm: a writer with one pair on the
/// parent's root, held until the parent kills this process.
#[test]
#[ignore = "child process entry point, driven by the parent tests in this file"]
fn subprocess_child_holds_a_graph_writer() {
    let Some(config) = child_iceoryx_config() else {
        return;
    };
    let tm = manager("child_w", &config);
    let writer = tm.open_rmw_graph_writer();
    writer.add(CHILD_TOPIC, CHILD_TYPE).expect("pair");
    assert!(writer.writer_id().is_some(), "child writer is live");
    println!("{CHILD_READY}");
    use std::io::Write;
    std::io::stdout().flush().expect("flush the ready marker");
    for _ in 0..600 {
        std::thread::sleep(Duration::from_millis(100));
    }
}

#[test]
#[serial]
fn a_killed_writer_is_not_waited_for_and_its_pairs_are_gone() {
    let root = IsolatedRoot::mint("rg_m");
    let reader = manager("kill_r", &root.config());
    let live = manager("kill_w", &root.config());
    let writer = live.open_rmw_graph_writer();
    writer
        .add("/parent/odom", "nav_msgs/msg/Odometry")
        .expect("pair");

    kill_child_holding_ports(
        "subprocess_child_holds_a_graph_writer",
        &root,
        CHILD_READY,
        Duration::from_millis(200),
    );

    let node = raw_node(&root.config());
    let service = raw_registry(&node);
    let mut publishers = 0usize;
    service.dynamic_config().list_publishers(|_| {
        publishers += 1;
        CallbackProgression::Continue
    });
    assert_eq!(
        publishers, 2,
        "precondition: the killed child's publisher is still listed beside the live one"
    );

    assert_eq!(
        gather(&reader, None, SETTLE_WINDOW),
        settled(&[("/parent/odom", &["nav_msgs/msg/Odometry"])])
    );
}

#[test]
#[serial]
fn change_watcher_wakes_on_remote_transitions_and_ignores_steady_state_and_self() {
    use cerulion_core::transport::rmw_graph_registry::RMW_GRAPH_CHANGE_SERVICE_NAME;
    use std::sync::atomic::AtomicUsize;

    let root = IsolatedRoot::mint("rg_chg");
    let writer_tm = manager("chg_w", &root.config());
    let watcher_tm = manager("chg_r", &root.config());

    let (tx, rx) = std::sync::mpsc::channel::<()>();
    let cb_count = Arc::new(AtomicUsize::new(0));
    let cb_count_t = Arc::clone(&cb_count);
    let watcher = watcher_tm
        .watch_rmw_graph_changes(move || {
            cb_count_t.fetch_add(1, Ordering::Relaxed);
            let _ = tx.send(());
        })
        .expect("start change watcher");

    // No writer yet -> no false wake.
    assert!(
        rx.recv_timeout(Duration::from_millis(120)).is_err(),
        "watcher must not falsely wake with no writer"
    );
    assert_eq!(watcher.wakes(), 0);

    // Remote add wakes the watcher.
    let writer = writer_tm.open_rmw_graph_writer();
    writer
        .add("/chatter", "std_msgs/msg/String")
        .expect("add /chatter");
    rx.recv_timeout(Duration::from_secs(2))
        .expect("remote add must wake watcher");
    assert_eq!(
        gather(&watcher_tm, None, SETTLE_WINDOW),
        settled(&[("/chatter", &["std_msgs/msg/String"])])
    );

    // Steady-state republish (>500ms) and gather doorbell rings must NOT wake watcher.
    while rx.try_recv().is_ok() {}
    let wakes_before_idle = watcher.wakes();
    for _ in 0..3 {
        assert_eq!(
            gather(&watcher_tm, None, SETTLE_WINDOW),
            settled(&[("/chatter", &["std_msgs/msg/String"])])
        );
    }
    assert!(
        rx.recv_timeout(Duration::from_millis(650)).is_err(),
        "steady-state republish and gathers must not wake change watcher"
    );
    assert_eq!(watcher.wakes(), wakes_before_idle);

    // Remote remove wakes the watcher.
    writer.remove("/chatter", "std_msgs/msg/String");
    rx.recv_timeout(Duration::from_secs(2))
        .expect("remote remove must wake watcher");
    assert_eq!(gather(&watcher_tm, None, SETTLE_WINDOW), settled(&[]));

    // Burst of 40 rapid transitions coalesces cleanly with no lingering storm.
    while rx.try_recv().is_ok() {}
    let wakes_before_burst = watcher.wakes();
    for i in 0..20 {
        let t = format!("/burst/{i}");
        writer.add(&t, "std_msgs/msg/String").expect("burst add");
        writer.remove(&t, "std_msgs/msg/String");
    }
    rx.recv_timeout(Duration::from_secs(2))
        .expect("burst must wake watcher at least once");
    // A busy machine can run the watcher thread late, so wait until no wake comes
    // for a quiet window. A storm does not go quiet, or passes the count below.
    let settle_by = Instant::now() + SETTLE_WINDOW;
    while rx.recv_timeout(Duration::from_millis(150)).is_ok() {
        assert!(
            Instant::now() < settle_by,
            "the watcher still wakes {SETTLE_WINDOW:?} after the burst"
        );
    }
    let wakes_after_burst = watcher.wakes() - wakes_before_burst;
    assert!(
        (1..=40).contains(&wakes_after_burst),
        "burst wakes must be bounded (got {wakes_after_burst})"
    );

    // Dropping a writer with live pairs wakes the watcher.
    writer.add("/drop_me", "std_msgs/msg/String").expect("add");
    rx.recv_timeout(Duration::from_secs(2))
        .expect("add before drop");
    while rx.try_recv().is_ok() {}
    drop(writer);
    rx.recv_timeout(Duration::from_secs(2))
        .expect("dropping a writer with live pairs must wake watcher");
    assert_eq!(gather(&watcher_tm, None, SETTLE_WINDOW), settled(&[]));

    // The change service never surfaces as a user topic.
    let topics = watcher_tm.list_topics().expect("list topics");
    assert!(
        topics
            .iter()
            .all(|t| t != RMW_GRAPH_CHANGE_SERVICE_NAME && !t.starts_with("/__cerulion/rmw_graph")),
        "change service must never list as a topic: {topics:?}"
    );

    // Drop watcher before testing solo self-notify elision on writer_tm.
    drop(watcher);
    let solo_wakes = Arc::new(AtomicUsize::new(0));
    let solo_wakes_t = Arc::clone(&solo_wakes);
    let solo_watcher = writer_tm
        .watch_rmw_graph_changes(move || {
            solo_wakes_t.fetch_add(1, Ordering::Relaxed);
        })
        .expect("solo watcher");
    let solo_writer = writer_tm.open_rmw_graph_writer();
    solo_writer
        .add("/solo", "std_msgs/msg/String")
        .expect("solo add");
    solo_writer.remove("/solo", "std_msgs/msg/String");
    std::thread::sleep(Duration::from_millis(80));
    assert_eq!(
        solo_writer.change_notifies_sent(),
        0,
        "solo process with no remote watcher skips change notifications"
    );
    assert_eq!(solo_watcher.wakes(), 0);
    assert_eq!(solo_wakes.load(Ordering::Relaxed), 0);
}

#[test]
#[serial]
fn change_service_and_port_error_arms_degrade_cleanly_and_recover() {
    use cerulion_core::transport::rmw_graph_registry::{
        RMW_GRAPH_CHANGE_MAX_LISTENERS, RMW_GRAPH_CHANGE_MAX_NOTIFIERS,
        RMW_GRAPH_CHANGE_SERVICE_NAME,
    };

    // 1. Incompatible pre-existing change service: watcher start returns Err
    //    and writer degrades cleanly while still publishing snapshots.
    {
        let root = IsolatedRoot::mint("rg_ce1");
        let holder = raw_node(&root.config());
        let name: ServiceName = RMW_GRAPH_CHANGE_SERVICE_NAME
            .try_into()
            .expect("service name");
        let _incompatible = holder
            .service_builder(&name)
            .event()
            .max_listeners(1)
            .max_notifiers(1)
            .open_or_create()
            .expect("incompatible change service");

        let watcher_tm = manager("ce1_r", &root.config());
        let err = watcher_tm
            .watch_rmw_graph_changes(|| {})
            .expect_err("watcher must refuse incompatible change service");
        assert!(
            matches!(err, TransportError::Internal { .. }),
            "unexpected error: {err:?}"
        );

        let writer_tm = manager("ce1_w", &root.config());
        let writer = writer_tm.open_rmw_graph_writer();
        writer
            .add("/degraded", "std_msgs/msg/String")
            .expect("add must still succeed when change service is incompatible");
        assert_eq!(writer.change_notifies_sent(), 0);
        assert_eq!(
            gather(&watcher_tm, None, SETTLE_WINDOW),
            settled(&[("/degraded", &["std_msgs/msg/String"])])
        );
        // Retiring with an incompatible change service degrades cleanly and
        // still withdraws the writer's snapshot.
        writer.retire();
        assert_eq!(writer.change_notifies_sent(), 0);
        assert_eq!(gather(&watcher_tm, None, SETTLE_WINDOW), settled(&[]));
        // Retiring an already-empty writer is a no-op.
        writer.retire();
        assert_eq!(writer.change_notifies_sent(), 0);
    }

    // 2. Listener slot exhaustion: watch_rmw_graph_changes fails cleanly and
    //    recovers once a slot frees.
    {
        let root = IsolatedRoot::mint("rg_ce2");
        let holder = raw_node(&root.config());
        let name: ServiceName = RMW_GRAPH_CHANGE_SERVICE_NAME
            .try_into()
            .expect("service name");
        let service = holder
            .service_builder(&name)
            .event()
            .max_listeners(RMW_GRAPH_CHANGE_MAX_LISTENERS)
            .max_notifiers(RMW_GRAPH_CHANGE_MAX_NOTIFIERS)
            .max_nodes(RMW_GRAPH_MAX_NODES)
            .open_or_create()
            .expect("change service");
        let mut held_listeners: Vec<_> = (0..RMW_GRAPH_CHANGE_MAX_LISTENERS)
            .map(|_| service.listener_builder().create().expect("hold listener"))
            .collect();

        let watcher_tm = manager("ce2_r", &root.config());
        let err = watcher_tm
            .watch_rmw_graph_changes(|| {})
            .expect_err("exhausted listener slots must fail");
        assert!(matches!(err, TransportError::Internal { .. }));

        held_listeners.pop();
        let watcher = watcher_tm
            .watch_rmw_graph_changes(|| {})
            .expect("watcher recovers once a listener slot is free");
        assert_eq!(watcher.wakes(), 0);
    }

    // 3. Notifier slot exhaustion: writer degrades on first add and recovers
    //    on the next add once a notifier slot frees.
    {
        let root = IsolatedRoot::mint("rg_ce3");
        let holder = raw_node(&root.config());
        let name: ServiceName = RMW_GRAPH_CHANGE_SERVICE_NAME
            .try_into()
            .expect("service name");
        let service = holder
            .service_builder(&name)
            .event()
            .max_listeners(RMW_GRAPH_CHANGE_MAX_LISTENERS)
            .max_notifiers(RMW_GRAPH_CHANGE_MAX_NOTIFIERS)
            .max_nodes(RMW_GRAPH_MAX_NODES)
            .open_or_create()
            .expect("change service");
        let mut held_notifiers: Vec<_> = (0..RMW_GRAPH_CHANGE_MAX_NOTIFIERS)
            .map(|_| service.notifier_builder().create().expect("hold notifier"))
            .collect();

        let watcher_tm = manager("ce3_r", &root.config());
        let (tx, rx) = std::sync::mpsc::channel::<()>();
        let _watcher = watcher_tm
            .watch_rmw_graph_changes(move || {
                let _ = tx.send(());
            })
            .expect("watcher");

        let writer_tm = manager("ce3_w", &root.config());
        let writer = writer_tm.open_rmw_graph_writer();
        writer
            .add("/first", "std_msgs/msg/String")
            .expect("add degrades cleanly when notifier slots are full");
        assert_eq!(writer.change_notifies_sent(), 0);

        held_notifiers.pop();
        writer
            .add("/second", "std_msgs/msg/String")
            .expect("second add retries change notifier open");
        rx.recv_timeout(Duration::from_secs(2))
            .expect("watcher wakes once notifier recovers");
        assert!(writer.change_notifies_sent() >= 1);
    }
}

#[test]
#[serial]
fn stale_epoch_remove_after_retire_does_not_delete_new_epoch_registration() {
    let root = IsolatedRoot::mint("rg_ep");
    let writer_tm = manager("ep_w", &root.config());
    let watcher_tm = manager("ep_r", &root.config());

    let (tx, rx) = std::sync::mpsc::channel::<()>();
    let _watcher = watcher_tm
        .watch_rmw_graph_changes(move || {
            let _ = tx.send(());
        })
        .expect("watcher");

    let writer = writer_tm.open_rmw_graph_writer();
    let epoch1 = writer
        .add_in_epoch("/reinit", "std_msgs/msg/String")
        .expect("epoch1 add");
    rx.recv_timeout(Duration::from_secs(2))
        .expect("epoch1 add wakes watcher");
    assert_eq!(
        gather(&watcher_tm, None, SETTLE_WINDOW),
        settled(&[("/reinit", &["std_msgs/msg/String"])])
    );

    // Orderly retire bumps the writer epoch and withdraws epoch1's entry.
    while rx.try_recv().is_ok() {}
    writer.retire();
    rx.recv_timeout(Duration::from_secs(2))
        .expect("retire wakes watcher");
    assert_eq!(gather(&watcher_tm, None, SETTLE_WINDOW), settled(&[]));

    // New context registers the same (topic, type) in epoch2.
    while rx.try_recv().is_ok() {}
    let epoch2 = writer
        .add_in_epoch("/reinit", "std_msgs/msg/String")
        .expect("epoch2 add");
    assert_ne!(epoch1, epoch2, "retire must advance the writer epoch");
    rx.recv_timeout(Duration::from_secs(2))
        .expect("epoch2 add wakes watcher");
    assert_eq!(
        gather(&watcher_tm, None, SETTLE_WINDOW),
        settled(&[("/reinit", &["std_msgs/msg/String"])])
    );

    // Destroying the stale epoch1 handle must be a no-op and preserve epoch2.
    while rx.try_recv().is_ok() {}
    writer.remove_in_epoch("/reinit", "std_msgs/msg/String", epoch1);
    assert!(
        rx.recv_timeout(Duration::from_millis(120)).is_err(),
        "stale epoch1 remove must not spuriously wake watcher"
    );
    assert_eq!(
        gather(&watcher_tm, None, SETTLE_WINDOW),
        settled(&[("/reinit", &["std_msgs/msg/String"])])
    );

    // Destroying the live epoch2 handle removes the entry and wakes watcher.
    writer.remove_in_epoch("/reinit", "std_msgs/msg/String", epoch2);
    rx.recv_timeout(Duration::from_secs(2))
        .expect("epoch2 remove wakes watcher");
    assert_eq!(gather(&watcher_tm, None, SETTLE_WINDOW), settled(&[]));
}

#[cfg(any(target_os = "linux", target_os = "macos"))]
#[test]
#[serial]
fn watcher_wakes_when_remote_publisher_exits_during_appearance_on_change() {
    use cerulion_core::testing::{CHILD_IOX2_PREFIX_ENV, CHILD_IOX2_ROOT_ENV};
    use std::io::{BufRead, BufReader};
    use std::sync::atomic::AtomicUsize;

    let root = IsolatedRoot::mint("rg_rc");
    let watcher_tm = manager("race_r", &root.config());

    let (first_wake_tx, first_wake_rx) = std::sync::mpsc::channel::<()>();
    let (kill_done_tx, kill_done_rx) = std::sync::mpsc::channel::<()>();
    let (second_wake_tx, second_wake_rx) = std::sync::mpsc::channel::<()>();
    let kill_done_rx = Arc::new(std::sync::Mutex::new(kill_done_rx));
    let wake_count = Arc::new(AtomicUsize::new(0));
    let wake_count_cb = Arc::clone(&wake_count);

    // Order the child's abrupt exit INSIDE the first `on_change` callback:
    // if `watch_loop` refreshed `ProcessExitMonitor` only after `on_change`,
    // the child would already be dead before its PID was watched and the
    // second (removal) wake would never arrive.
    let watcher = watcher_tm
        .watch_rmw_graph_changes(move || {
            let prev = wake_count_cb.fetch_add(1, Ordering::SeqCst);
            if prev == 0 {
                let _ = first_wake_tx.send(());
                let _ = kill_done_rx
                    .lock()
                    .expect("kill_done_rx lock")
                    .recv_timeout(Duration::from_secs(10));
            } else {
                let _ = second_wake_tx.send(());
            }
        })
        .expect("start change watcher");

    let exe = std::env::current_exe().expect("running test binary");
    let mut child = std::process::Command::new(exe)
        .args([
            "--exact",
            "subprocess_child_holds_a_graph_writer",
            "--ignored",
            "--nocapture",
            "--test-threads=1",
        ])
        .env(CHILD_IOX2_ROOT_ENV, &root.root)
        .env(CHILD_IOX2_PREFIX_ENV, &root.prefix)
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::null())
        .spawn()
        .expect("spawn child writer");

    let stdout = child.stdout.take().expect("child stdout");
    let (ready_tx, ready_rx) = std::sync::mpsc::channel::<()>();
    std::thread::spawn(move || {
        let mut reader = BufReader::new(stdout);
        let mut line = String::new();
        while reader.read_line(&mut line).unwrap_or(0) > 0 {
            if line.contains(CHILD_READY) {
                let _ = ready_tx.send(());
                break;
            }
            line.clear();
        }
    });

    // Wait for both the child's ready line and the first `on_change` callback.
    ready_rx
        .recv_timeout(Duration::from_secs(30))
        .expect("child writer must report ready");
    first_wake_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("appearance must invoke first on_change");

    // Listener queries the graph while the child is still alive and sees its topic.
    assert_eq!(
        gather(&watcher_tm, None, SETTLE_WINDOW),
        settled(&[(CHILD_TOPIC, &[CHILD_TYPE])])
    );

    // Child exits abruptly with SIGKILL (no change-service notification) while
    // `on_change` #1 is still in flight.
    child.kill().expect("SIGKILL child writer");
    let _ = child.wait();

    // Release `on_change` #1 and assert the blocked listener still gets a removal wake.
    kill_done_tx.send(()).expect("release first on_change");
    second_wake_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("abrupt exit during appearance on_change must still wake blocked listener");
    assert!(watcher.wakes() >= 2);
    assert_eq!(gather(&watcher_tm, None, SETTLE_WINDOW), settled(&[]));
}

#[test]
#[serial]
fn concurrent_watcher_start_and_writer_add_after_registry_removal_never_races() {
    let root = IsolatedRoot::mint("rg_sr");
    let tm = manager("sr_w", &root.config());
    let reader = manager("sr_r", &root.config());

    for i in 0..25 {
        let topic = format!("/stress_race/{i}");
        let barrier = Arc::new(std::sync::Barrier::new(2));
        let barrier_t = Arc::clone(&barrier);
        let tm_t = Arc::clone(&tm);
        let topic_t = topic.clone();

        let writer_thread = std::thread::spawn(move || {
            barrier_t.wait();
            let writer = tm_t.open_rmw_graph_writer();
            writer
                .add(&topic_t, "std_msgs/msg/String")
                .expect("concurrent writer add must not race with watcher service open");
            writer
        });

        barrier.wait();
        let watcher = tm
            .watch_rmw_graph_changes(|| {})
            .expect("concurrent watcher start must not race with writer service open");
        let writer = writer_thread.join().expect("writer thread");

        assert_eq!(
            gather(&reader, None, SETTLE_WINDOW),
            settled(&[(topic.as_str(), &["std_msgs/msg/String"])])
        );

        // Drop both so the registry and change services are removed before the
        // next iteration re-enters the cold creation race window.
        drop(writer);
        drop(watcher);
    }
}

#[test]
#[serial]
fn deferred_notify_keeps_remote_watcher_quiet_until_publisher_marker_exists() {
    use cerulion_core::transport::rmw_graph_registry::{EndpointRecord, QosSnapshot};
    use cerulion_core::wire::MaxSliceLen;

    let root = IsolatedRoot::mint("rg_def");
    let pub_tm = manager("def_pub", &root.config());
    let watcher_tm = manager("def_watch", &root.config());
    let reader = Arc::new(watcher_tm.open_rmw_graph_writer());
    let reader_cb = Arc::clone(&reader);

    let (wake_tx, wake_rx) = std::sync::mpsc::channel::<usize>();
    let _watcher = watcher_tm
        .watch_rmw_graph_changes(move || {
            let count = reader_cb
                .count_remote_publishers("/marker_order")
                .expect("remote publisher count on wake");
            let _ = wake_tx.send(count);
        })
        .expect("start watcher");

    let writer = pub_tm.open_rmw_graph_writer();
    let cfg = pub_tm.default_topic_config();
    let port = pub_tm
        .create_publisher_with_topic_config("/marker_order", MaxSliceLen::const_new(256), 0, cfg)
        .expect("data port");
    let record = EndpointRecord {
        node_name: "talker".into(),
        node_namespace: "/".into(),
        type_name: "geometry_msgs/msg/Point".into(),
        endpoint_gid: port.publisher_id().to_le_bytes(),
        qos: QosSnapshot {
            reliability: 1,
            durability: 2,
            history: 1,
            requested_depth: 10,
            provisioned_depth: 0,
        },
    };

    // Defer remote notification until after the publisher marker is advertised:
    // the topic pair and epoch are recorded immediately, but no watcher wakes
    // while the marker is still absent.
    let mut recorded_epoch = 0u64;
    let epoch = writer
        .add_in_epoch_recording(
            "/marker_order",
            &record.type_name,
            &mut recorded_epoch,
            false,
        )
        .expect("deferred add");
    assert_ne!(epoch, 0);
    assert_eq!(recorded_epoch, epoch);
    assert_eq!(writer.change_notifies_sent(), 0);
    assert!(
        wake_rx.recv_timeout(Duration::from_millis(120)).is_err(),
        "deferred add must not wake remote watcher before publisher marker exists"
    );
    assert_eq!(
        reader
            .count_remote_publishers("/marker_order")
            .expect("count before advertise"),
        0
    );

    // Advertise the marker, then ring: the watcher must observe count == 1 on
    // its very first callback without a second notification.
    writer
        .advertise_publisher("/marker_order", &record)
        .expect("advertise publisher");
    writer.notify_remote_change();
    let seen_on_wake = wake_rx
        .recv_timeout(Duration::from_secs(2))
        .expect("watcher must wake after notify_remote_change");
    assert_eq!(
        seen_on_wake, 1,
        "publisher marker must already be visible when remote watcher wakes"
    );
    assert_eq!(writer.change_notifies_sent(), 1);
}

#[test]
#[serial]
fn retire_clears_publisher_markers_before_notifying_and_reinit_republishes() {
    use cerulion_core::transport::rmw_graph_registry::{EndpointRecord, QosSnapshot};
    use cerulion_core::wire::MaxSliceLen;

    let root = IsolatedRoot::mint("rg_retpub");
    let pub_tm = manager("retpub_w", &root.config());
    let watcher_tm = manager("retpub_r", &root.config());
    let reader = Arc::new(watcher_tm.open_rmw_graph_writer());
    let reader_cb = Arc::clone(&reader);

    let (wake_tx, wake_rx) = std::sync::mpsc::channel::<usize>();
    let _watcher = watcher_tm
        .watch_rmw_graph_changes(move || {
            let count = reader_cb
                .count_remote_publishers("/retire_pub")
                .expect("remote publisher count on wake");
            let _ = wake_tx.send(count);
        })
        .expect("start watcher");

    let writer = pub_tm.open_rmw_graph_writer();
    let cfg = pub_tm.default_topic_config();
    let _port1 = pub_tm
        .create_publisher_with_topic_config("/retire_pub", MaxSliceLen::const_new(256), 0, cfg)
        .expect("data port 1");
    let record1 = EndpointRecord {
        node_name: "talker".into(),
        node_namespace: "/".into(),
        type_name: "geometry_msgs/msg/Point".into(),
        endpoint_gid: _port1.publisher_id().to_le_bytes(),
        qos: QosSnapshot {
            reliability: 1,
            durability: 2,
            history: 1,
            requested_depth: 10,
            provisioned_depth: 0,
        },
    };

    let mut epoch1 = 0u64;
    writer
        .add_in_epoch_recording("/retire_pub", &record1.type_name, &mut epoch1, false)
        .expect("add 1");
    writer
        .advertise_publisher("/retire_pub", &record1)
        .expect("advertise 1");
    writer.notify_remote_change();
    assert_eq!(
        wake_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("wake on add 1"),
        1
    );
    let mut infos = Vec::new();
    reader
        .append_remote_publishers("/retire_pub", &mut infos)
        .expect("append before retire");
    assert_eq!(infos.len(), 1);
    assert_eq!(infos[0].endpoint_gid, record1.endpoint_gid);

    // Orderly retire while `_port1` is still alive and `withdraw_publisher` was
    // never called: markers must be cleared BEFORE the removal wake fires.
    writer.retire();
    assert_eq!(
        wake_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("wake on retire"),
        0,
        "retire must clear publisher markers before notifying remote watchers"
    );
    assert_eq!(
        reader
            .count_remote_publishers("/retire_pub")
            .expect("count after retire"),
        0
    );
    infos.clear();
    reader
        .append_remote_publishers("/retire_pub", &mut infos)
        .expect("append after retire");
    assert!(
        infos.is_empty(),
        "retired publisher must not appear in append_remote_publishers"
    );

    // Re-init + new publisher becomes visible again, and stale withdraw is a no-op.
    let _port2 = pub_tm
        .create_publisher_with_topic_config("/retire_pub", MaxSliceLen::const_new(256), 0, cfg)
        .expect("data port 2");
    let record2 = EndpointRecord {
        endpoint_gid: _port2.publisher_id().to_le_bytes(),
        ..record1.clone()
    };
    let mut epoch2 = 0u64;
    writer
        .add_in_epoch_recording("/retire_pub", &record2.type_name, &mut epoch2, false)
        .expect("add 2");
    writer
        .advertise_publisher("/retire_pub", &record2)
        .expect("advertise 2");
    writer.notify_remote_change();
    assert_eq!(
        wake_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("wake on add 2"),
        1
    );
    writer.withdraw_publisher(record1.endpoint_gid);
    assert_eq!(
        reader
            .count_remote_publishers("/retire_pub")
            .expect("count after stale withdraw"),
        1
    );
    infos.clear();
    reader
        .append_remote_publishers("/retire_pub", &mut infos)
        .expect("append after reinit");
    assert_eq!(infos.len(), 1);
    assert_eq!(infos[0].endpoint_gid, record2.endpoint_gid);
}
