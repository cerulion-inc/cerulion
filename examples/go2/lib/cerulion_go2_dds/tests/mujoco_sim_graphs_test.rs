// SPDX-License-Identifier: AGPL-3.0-only
//! Regression tests for the Go2 and G1 MuJoCo simulation graphs and bridge
//! configs, plus backwards-compatibility checks on the hardware configs.

use std::net::{IpAddr, Ipv4Addr};
use std::path::PathBuf;

// Parse the shipped graph YAML directly; the public node API does not expose graph configuration.
use cerulion_core::graph::config::GraphConfig;
use dds_bridge::config::BridgeConfig;

fn go2_workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("cerulion_go2_dds lives under examples/go2/lib/")
        .to_path_buf()
}

fn read_graph_config(rel_path: &str) -> (String, GraphConfig) {
    let path = go2_workspace_root().join(rel_path);
    let raw = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", path.display()));
    let parsed: GraphConfig = serde_yaml::from_str(&raw)
        .unwrap_or_else(|e| panic!("failed to parse {} as GraphConfig: {e}", path.display()));
    (raw, parsed)
}

fn load_bridge_config(rel_path: &str) -> BridgeConfig {
    let path = go2_workspace_root().join(rel_path);
    BridgeConfig::from_file(&path)
        .unwrap_or_else(|e| panic!("failed to parse {} as BridgeConfig: {e}", path.display()))
}

#[test]
fn go2_mujoco_graph_omits_camera_and_declares_four_bridge_ports() {
    let (raw, graph) = read_graph_config("graphs/go2.mujoco.yaml");

    assert!(
        !graph.nodes.iter().any(|n| n.node_type == "camera_jpeg"),
        "graphs/go2.mujoco.yaml must not include a camera_jpeg node"
    );
    for node in &graph.nodes {
        for input in &node.inputs {
            assert_ne!(
                input.source, "/go2/camera/h264",
                "graphs/go2.mujoco.yaml must not subscribe to /go2/camera/h264"
            );
        }
        for output in &node.outputs {
            assert_ne!(
                output.topic.as_deref(),
                Some("/go2/camera/h264"),
                "graphs/go2.mujoco.yaml must not publish /go2/camera/h264"
            );
        }
    }
    // Check non-comment YAML lines do not reference /go2/camera/h264.
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with('#') {
            continue;
        }
        assert!(
            !trimmed.contains("/go2/camera/h264"),
            "non-comment line in graphs/go2.mujoco.yaml must not reference /go2/camera/h264: {trimmed}"
        );
    }

    assert_eq!(
        graph.nodes.len(),
        1,
        "graphs/go2.mujoco.yaml should declare only the dds_bridge node"
    );
    let bridge_node = &graph.nodes[0];
    assert_eq!(bridge_node.node_type, "dds_bridge");

    let ports: Vec<(&str, &str, Option<&str>)> = bridge_node
        .outputs
        .iter()
        .map(|o| (o.name.as_str(), o.schema.as_str(), o.topic.as_deref()))
        .collect();
    assert_eq!(
        ports,
        vec![
            (
                "cloud",
                "sensor_msgs/PointCloud2",
                Some("/go2/utlidar/cloud")
            ),
            ("odom", "nav_msgs/Odometry", Some("/go2/odom")),
            ("twist", "geometry_msgs/TwistStamped", Some("/go2/twist_in")),
            ("request_json", "std_msgs/String", Some("/go2/request_json")),
        ],
        "graphs/go2.mujoco.yaml must declare all four fixed dds_bridge ports"
    );

    let go2_sim_cfg = load_bridge_config("graphs/go2.mujoco.bridge.yaml");
    assert_eq!(
        go2_sim_cfg.only_networks,
        vec![IpAddr::V4(Ipv4Addr::LOCALHOST)]
    );
    assert_eq!(go2_sim_cfg.typed_mappings().len(), 1);
    assert_eq!(
        go2_sim_cfg.typed_mappings()[0].1.cerulion_topic,
        "/go2/odom"
    );
}

#[test]
fn g1_mujoco_bridge_config_pins_loopback_and_matches_g1_hardware_mappings() {
    let g1_hw = load_bridge_config("graphs/g1.bridge.yaml");
    let g1_sim = load_bridge_config("graphs/g1.mujoco.bridge.yaml");

    assert_eq!(g1_sim.domain_id, g1_hw.domain_id);
    assert_eq!(
        g1_sim.only_networks,
        vec![IpAddr::V4(Ipv4Addr::LOCALHOST)],
        "graphs/g1.mujoco.bridge.yaml must pin only_networks to 127.0.0.1"
    );
    assert!(
        g1_hw.only_networks.is_empty(),
        "graphs/g1.bridge.yaml must keep only_networks empty for hardware GO2_IFACE fallback"
    );

    let hw_mappings: Vec<_> = g1_hw
        .mappings
        .iter()
        .map(|m| {
            (
                m.dds_topic.as_str(),
                m.ros_type.as_str(),
                m.cerulion_topic.as_str(),
                m.qos,
                m.route,
                m.max_slice_len,
            )
        })
        .collect();
    let sim_mappings: Vec<_> = g1_sim
        .mappings
        .iter()
        .map(|m| {
            (
                m.dds_topic.as_str(),
                m.ros_type.as_str(),
                m.cerulion_topic.as_str(),
                m.qos,
                m.route,
                m.max_slice_len,
            )
        })
        .collect();
    assert_eq!(
        sim_mappings, hw_mappings,
        "graphs/g1.mujoco.bridge.yaml must carry the exact same mappings as graphs/g1.bridge.yaml"
    );

    let (_raw, g1_graph) = read_graph_config("graphs/g1_bridge.yaml");
    let bridge_node = g1_graph
        .nodes
        .iter()
        .find(|n| n.node_type == "dds_bridge")
        .expect("graphs/g1_bridge.yaml must declare a dds_bridge node");
    let odom_out = bridge_node
        .outputs
        .iter()
        .find(|o| o.name == "odom")
        .expect("graphs/g1_bridge.yaml must declare an odom output");
    assert_eq!(
        odom_out.topic.as_deref(),
        Some(g1_sim.typed_mappings()[0].1.cerulion_topic.as_str())
    );
}

#[test]
fn hardware_bridge_graph_and_configs_remain_backwards_compatible() {
    let (_raw, hw_graph) = read_graph_config("graphs/bridge.yaml");
    assert!(
        hw_graph.nodes.iter().any(|n| n.node_type == "dds_bridge"),
        "graphs/bridge.yaml must retain dds_bridge"
    );
    let camera_node = hw_graph
        .nodes
        .iter()
        .find(|n| n.node_type == "camera_jpeg")
        .expect("graphs/bridge.yaml must retain camera_jpeg for hardware");
    assert!(
        camera_node
            .inputs
            .iter()
            .any(|i| i.source == "/go2/camera/h264"),
        "graphs/bridge.yaml camera_jpeg must stay subscribed to /go2/camera/h264"
    );

    let go2_hw = load_bridge_config("graphs/go2.bridge.yaml");
    assert_eq!(go2_hw.domain_id, 0);
    assert!(
        go2_hw.only_networks.is_empty(),
        "graphs/go2.bridge.yaml must keep only_networks empty for hardware"
    );
    let hw_topics: Vec<&str> = go2_hw
        .mappings
        .iter()
        .map(|m| m.dds_topic.as_str())
        .collect();
    assert_eq!(
        hw_topics,
        vec!["/utlidar/cloud", "/sportmodestate", "/frontvideostream"]
    );
}
