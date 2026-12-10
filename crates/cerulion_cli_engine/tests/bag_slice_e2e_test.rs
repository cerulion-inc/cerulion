// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end tests for `cerulion bag slice`.

#![cfg(unix)]

use std::collections::BTreeMap;
use std::path::Path;

use cerulion_bag::{
    BagCompleteness, BagReader, BagSchemaCatalog, BagWriter, BagWriterConfig, ChunkCompression,
    TopicSchema, TraceRingRecord, RESERVED_PREFIX, SCHEMA_DOCS_ATTACHMENT,
};
use cerulion_cli_engine::bag_cmd::bag_info;
use cerulion_cli_engine::bag_slice::{bag_slice, render_slice_summary, SliceOptions};
use cerulion_core::wire::WireHeader;
use cerulion_core::SchemaHashName;

fn make_wire_frame(schema_hash: u64, seq: u32, ts_ns: u64, fill: u8) -> Vec<u8> {
    let payload_len = 64usize;
    let total_size = WireHeader::SIZE + payload_len;
    let mut hdr = WireHeader::new(schema_hash, seq, ts_ns);
    hdr.total_size = total_size as u32;
    let mut frame = vec![fill; total_size];
    frame[..WireHeader::SIZE].copy_from_slice(hdr.as_bytes());
    frame
}

fn write_multi_topic_bag(path: &Path, compression: ChunkCompression) {
    let topics = vec![
        TopicSchema {
            topic: "/imu".into(),
            schema_name: "sensor_msgs/Imu".into(),
            schema_hash: 0x1111_2222_3333_4444,
            wire_fixed_size: 64,
        },
        TopicSchema {
            topic: "/cmd_vel".into(),
            schema_name: "geometry_msgs/Twist".into(),
            schema_hash: 0x5555_6666_7777_8888,
            wire_fixed_size: 64,
        },
        TopicSchema {
            topic: "/camera/info".into(),
            schema_name: "sensor_msgs/CameraInfo".into(),
            schema_hash: 0x9999_AAAA_BBBB_CCCC,
            wire_fixed_size: 64,
        },
    ];
    let cfg = BagWriterConfig {
        chunk_max_bytes: 2048,
        compression,
        ..Default::default()
    };
    let mut w = BagWriter::create(path, cfg, &topics).expect("create input bag");

    w.write_attachment("graph.yaml", "application/yaml", 0, 0, b"nodes: {}\n")
        .expect("write graph attachment");

    let catalog = BagSchemaCatalog::new(
        Vec::new(),
        vec![
            SchemaHashName {
                schema_hash: 0x1111_2222_3333_4444,
                qualified: "sensor_msgs/Imu".into(),
            },
            SchemaHashName {
                schema_hash: 0x5555_6666_7777_8888,
                qualified: "geometry_msgs/Twist".into(),
            },
        ],
    );
    w.write_schema_catalog(&catalog)
        .expect("write schema catalog");

    let mut meta = BTreeMap::new();
    meta.insert("site".into(), "north-bay".into());
    meta.insert("mission".into(), "inspect-01".into());
    w.write_metadata("mission_meta", &meta)
        .expect("write metadata");

    // 10 ticks at timestamps 100, 200, ..., 1000 ns across 3 topics + trace.
    for i in 1..=10u32 {
        let ts = (i as u64) * 100;
        let imu = make_wire_frame(0x1111_2222_3333_4444, i, ts, i as u8);
        w.write_message("/imu", i, ts, ts, &[&imu]).unwrap();

        let cmd = make_wire_frame(0x5555_6666_7777_8888, i, ts, (i + 10) as u8);
        w.write_message("/cmd_vel", i, ts, ts, &[&cmd]).unwrap();

        let cam = make_wire_frame(0x9999_AAAA_BBBB_CCCC, i, ts, (i + 20) as u8);
        w.write_message("/camera/info", i, ts, ts, &[&cam]).unwrap();

        let rec = TraceRingRecord {
            step: i as u64,
            fire_time_ns: ts,
            duration_ns: 10,
            node_idx: 0,
            global_level: 0,
            record_type: 1,
            reserved: 0,
        };
        w.write_scheduler_trace(i, ts, ts, &rec).unwrap();
    }

    w.finalize().expect("finalize input bag");
}

#[test]
fn slice_filters_zstd_bag_by_time_and_topics_preserving_schemas_attachments_and_metadata() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("full.mcap");
    let output = dir.path().join("sliced.mcap");
    write_multi_topic_bag(&input, ChunkCompression::zstd_default());
    let input_bytes_before = std::fs::read(&input).unwrap();

    // Window [300, 700] inclusive -> ticks 3, 4, 5, 6, 7 (5 ticks).
    // Topics /imu and /cmd_vel -> 5 * 2 = 10 user messages + 5 trace messages = 15 total.
    let report = bag_slice(
        &input,
        &output,
        &SliceOptions {
            t0: Some(300),
            t1: Some(700),
            topics: vec!["/imu".into(), "/cmd_vel".into()],
            compression: None, // preserve Zstd from input
        },
    )
    .expect("bag_slice succeeds");

    assert_eq!(report.messages_written, 15);
    assert_eq!(report.messages_skipped, 25);
    assert_eq!(report.topics_kept, vec!["/cmd_vel", "/imu"]);
    assert_eq!(report.attachments_copied, 2);
    assert_eq!(report.metadata_copied, 1);
    assert_eq!(report.compression, ChunkCompression::zstd_default());
    assert!(render_slice_summary(&report).contains("15 written"));

    // Input bag untouched byte-for-byte.
    assert_eq!(std::fs::read(&input).unwrap(), input_bytes_before);

    // Output bag is finalized, Zstd-compressed, and passes BagReader + bag_info.
    let reader = BagReader::open(&output).expect("open sliced bag");
    assert!(matches!(
        reader.completeness().unwrap(),
        BagCompleteness::Finalized
    ));
    assert_eq!(
        reader.detected_chunk_compression().unwrap(),
        ChunkCompression::zstd_default()
    );

    let user_channels: Vec<String> = reader
        .channels()
        .unwrap()
        .into_iter()
        .filter(|c| !c.topic.starts_with(RESERVED_PREFIX))
        .map(|c| c.topic)
        .collect();
    assert_eq!(user_channels, vec!["/cmd_vel", "/imu"]);

    let msgs: Vec<_> = reader
        .messages()
        .unwrap()
        .collect::<Result<Vec<_>, _>>()
        .unwrap();
    assert_eq!(msgs.len(), 15);
    for m in &msgs {
        assert!(
            (300..=700).contains(&m.log_time),
            "message timestamp {} outside [300, 700]",
            m.log_time
        );
        if !m.topic.starts_with(RESERVED_PREFIX) {
            assert!(m.topic == "/imu" || m.topic == "/cmd_vel");
        }
    }

    // Attachments (graph.yaml + SCHEMA_DOCS_ATTACHMENT) preserved verbatim.
    let graph = reader
        .attachment("graph.yaml")
        .unwrap()
        .expect("graph.yaml preserved");
    assert_eq!(graph.data, b"nodes: {}\n");
    assert!(
        reader.attachment(SCHEMA_DOCS_ATTACHMENT).unwrap().is_some(),
        "schema catalog attachment preserved"
    );

    // Metadata records preserved verbatim.
    let metas = reader.metadata().unwrap();
    assert_eq!(metas.len(), 1);
    assert_eq!(metas[0].name, "mission_meta");
    assert_eq!(
        metas[0].metadata.get("site").map(String::as_str),
        Some("north-bay")
    );

    // `cerulion bag info` opens and renders the sliced bag cleanly.
    let info = bag_info(&output, None).expect("bag_info succeeds on sliced bag");
    assert!(info.contains("/imu"), "bag_info missing /imu:\n{info}");
    assert!(
        info.contains("/cmd_vel"),
        "bag_info missing /cmd_vel:\n{info}"
    );
    assert!(
        !info.contains("/camera/info"),
        "bag_info should not list filtered-out /camera/info:\n{info}"
    );
}

#[test]
fn slice_can_override_compression_in_both_directions() {
    let dir = tempfile::tempdir().unwrap();
    let zstd_in = dir.path().join("in_zstd.mcap");
    let raw_out = dir.path().join("out_raw.mcap");
    let zstd_out = dir.path().join("out_zstd.mcap");
    write_multi_topic_bag(&zstd_in, ChunkCompression::zstd_default());

    bag_slice(
        &zstd_in,
        &raw_out,
        &SliceOptions {
            t0: Some(100),
            t1: Some(200),
            topics: Vec::new(),
            compression: Some(ChunkCompression::None),
        },
    )
    .expect("slice zstd -> none");

    let r_raw = BagReader::open(&raw_out).unwrap();
    assert_eq!(
        r_raw.detected_chunk_compression().unwrap(),
        ChunkCompression::None
    );

    bag_slice(
        &raw_out,
        &zstd_out,
        &SliceOptions {
            t0: None,
            t1: None,
            topics: Vec::new(),
            compression: Some(ChunkCompression::zstd_default()),
        },
    )
    .expect("slice none -> zstd");

    let r_zstd = BagReader::open(&zstd_out).unwrap();
    assert_eq!(
        r_zstd.detected_chunk_compression().unwrap(),
        ChunkCompression::zstd_default()
    );
}

#[test]
fn slice_refuses_invalid_bounds_same_path_existing_output_and_unknown_topic() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("in.mcap");
    write_multi_topic_bag(&input, ChunkCompression::None);

    // 1. t0 > t1
    let bad_bounds_out = dir.path().join("bad_bounds.mcap");
    let err = bag_slice(
        &input,
        &bad_bounds_out,
        &SliceOptions {
            t0: Some(500),
            t1: Some(400),
            ..Default::default()
        },
    )
    .unwrap_err();
    assert!(err.to_string().contains("--t0"));
    assert!(!bad_bounds_out.exists());

    // 2. output == input
    let err = bag_slice(&input, &input, &SliceOptions::default()).unwrap_err();
    assert!(err.to_string().contains("input"));

    // 3. output already exists
    let existing = dir.path().join("existing.mcap");
    std::fs::write(&existing, b"keep").unwrap();
    let err = bag_slice(&input, &existing, &SliceOptions::default()).unwrap_err();
    assert!(err.to_string().contains("already exists"));
    assert_eq!(std::fs::read(&existing).unwrap(), b"keep");

    // 4. missing topic
    let missing_out = dir.path().join("missing.mcap");
    let err = bag_slice(
        &input,
        &missing_out,
        &SliceOptions {
            topics: vec!["/imu".into(), "/does_not_exist".into()],
            ..Default::default()
        },
    )
    .unwrap_err();
    assert!(err.to_string().contains("/does_not_exist"));
    assert!(!missing_out.exists());

    // 5. reserved topic passed in --topics
    let reserved_out = dir.path().join("reserved.mcap");
    let err = bag_slice(
        &input,
        &reserved_out,
        &SliceOptions {
            topics: vec!["__cerulion/scheduler_trace".into()],
            ..Default::default()
        },
    )
    .unwrap_err();
    assert!(err.to_string().contains("reserved"));
    assert!(!reserved_out.exists());
}
