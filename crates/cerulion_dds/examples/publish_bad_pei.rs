use std::net::IpAddr;
use std::time::{Duration, Instant};

use ros2_client::ros2::{policy, QosPolicyBuilder};
use ros2_client::rustdds::{CDRSerializerAdapter, DomainParticipantBuilder, TopicKind};

fn main() {
    let iface: IpAddr = std::env::var("DDS_IFACE")
        .unwrap_or_else(|_| "127.0.0.1".into())
        .parse()
        .expect("valid DDS_IFACE");
    let domain_id: u16 = std::env::var("DDS_DOMAIN")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(45);
    let secs: u64 = std::env::var("RUN_SECS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(15);

    let dp = DomainParticipantBuilder::new(domain_id)
        .with_only_networks([iface])
        .build()
        .expect("build participant");
    let qos = QosPolicyBuilder::new()
        .reliable(ros2_client::ros2::Duration::ZERO)
        .durability(policy::Durability::TransientLocal)
        .history(policy::History::KeepAll)
        .build();
    let topic = dp
        .create_topic(
            "ros_discovery_info".to_string(),
            "rmw_dds_common::msg::dds_::ParticipantEntitiesInfo_".to_string(),
            &qos,
            TopicKind::NoKey,
        )
        .expect("create ros_discovery_info topic");
    let pub_ = dp.create_publisher(&qos).expect("create publisher");
    let writer = pub_
        .create_datawriter_no_key::<String, CDRSerializerAdapter<String>>(&topic, Some(qos))
        .expect("create writer");

    // A CDR-encoded String ("not-a-valid-pei", 20 bytes total) is invalid under
    // both 16-byte and 24-byte ParticipantEntitiesInfo layouts, producing real
    // undecodable samples on ros_discovery_info.
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let _ = writer.write("not-a-valid-pei".to_string(), None);
        std::thread::sleep(Duration::from_millis(500));
    }
}
