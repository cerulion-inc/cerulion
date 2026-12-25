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

#[test]
fn slice_reads_channels_from_data_section_when_summary_omits_repeated_channels() {
    use cerulion_bag::legacy_fixture::{write_upstream_bag_with_options, UpstreamBagOptions};

    let dir = tempfile::tempdir().unwrap();
    let base_path = dir.path().join("base.mcap");
    write_multi_topic_bag(&base_path, ChunkCompression::None);
    let base_bytes = std::fs::read(&base_path).unwrap();

    // Rewrite via upstream mcap writer with Statistics enabled, repeated
    // Channel/Schema records disabled, and an extra empty declared channel.
    let empty_topic = TopicSchema {
        topic: "/empty_declared".into(),
        schema_name: "std_msgs/Empty".into(),
        schema_hash: 0xDEAD_BEEF_CAFE_0001,
        wire_fixed_size: 8,
    };
    let upstream_bytes = write_upstream_bag_with_options(
        &base_bytes,
        &UpstreamBagOptions {
            repeat_channels: false,
            use_attachment_index: true,
            use_metadata_index: true,
            use_chunk_index: false,
            use_statistics: true,
            zstd: true,
        },
        &[empty_topic],
        &[],
    );
    let upstream_path = dir.path().join("no_repeat_channels.mcap");
    std::fs::write(&upstream_path, &upstream_bytes).unwrap();

    // Slicing without --topics keeps every user message and declared empty channel.
    let out_all = dir.path().join("sliced_all.mcap");
    let report = bag_slice(
        &upstream_path,
        &out_all,
        &SliceOptions {
            t0: Some(300),
            t1: Some(500),
            topics: Vec::new(),
            compression: None,
        },
    )
    .expect("slice without --topics succeeds");
    // 3 ticks (300, 400, 500) x (3 user + 1 trace) = 12 messages.
    assert_eq!(report.messages_written, 12);
    assert!(report.topics_kept.contains(&"/imu".to_string()));
    assert!(report.topics_kept.contains(&"/empty_declared".to_string()));
    assert_eq!(report.compression, ChunkCompression::zstd_default());

    // Naming the empty declared channel explicitly in --topics also succeeds.
    let out_empty = dir.path().join("sliced_empty_topic.mcap");
    let report_empty = bag_slice(
        &upstream_path,
        &out_empty,
        &SliceOptions {
            t0: Some(300),
            t1: Some(500),
            topics: vec!["/empty_declared".into()],
            compression: None,
        },
    )
    .expect("slice selecting empty declared channel succeeds");
    assert_eq!(report_empty.topics_kept, vec!["/empty_declared"]);
}

#[test]
fn slice_preserves_unindexed_attachments_and_metadata_from_data_section() {
    use cerulion_bag::legacy_fixture::{write_upstream_bag_with_options, UpstreamBagOptions};

    let dir = tempfile::tempdir().unwrap();
    let base_path = dir.path().join("base.mcap");
    write_multi_topic_bag(&base_path, ChunkCompression::None);
    let base_bytes = std::fs::read(&base_path).unwrap();

    let mut extra_meta = BTreeMap::new();
    extra_meta.insert("operator".into(), "field-team".into());
    let upstream_bytes = write_upstream_bag_with_options(
        &base_bytes,
        &UpstreamBagOptions {
            repeat_channels: true,
            use_attachment_index: false,
            use_metadata_index: false,
            use_chunk_index: true,
            use_statistics: true,
            zstd: false,
        },
        &[],
        &[("field_notes", extra_meta)],
    );
    let upstream_path = dir.path().join("unindexed.mcap");
    std::fs::write(&upstream_path, &upstream_bytes).unwrap();

    let output = dir.path().join("sliced_unindexed.mcap");
    let report = bag_slice(
        &upstream_path,
        &output,
        &SliceOptions {
            t0: Some(100),
            t1: Some(300),
            topics: vec!["/imu".into()],
            compression: None,
        },
    )
    .expect("slice succeeds with unindexed attachments and metadata");

    assert_eq!(report.attachments_copied, 2);
    assert_eq!(report.metadata_copied, 2);

    let sliced = BagReader::open(&output).expect("open sliced bag");
    assert_eq!(
        sliced
            .attachment("graph.yaml")
            .unwrap()
            .expect("graph.yaml preserved")
            .data,
        b"nodes: {}\n"
    );
    assert!(sliced.attachment(SCHEMA_DOCS_ATTACHMENT).unwrap().is_some());
    let metas = sliced.metadata().unwrap();
    assert_eq!(metas.len(), 2);
    assert!(metas.iter().any(|m| m.name == "mission_meta"));
    assert!(metas.iter().any(|m| {
        m.name == "field_notes"
            && m.metadata.get("operator").map(String::as_str) == Some("field-team")
    }));
}

#[test]
fn slice_refuses_over_limit_zstd_chunk_without_writing_output() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("valid_zstd.mcap");
    write_multi_topic_bag(&input, ChunkCompression::zstd_default());
    let mut bytes = std::fs::read(&input).unwrap();

    // Locate the first Chunk record and forge uncompressed_size to 10 GiB.
    let mut pos = cerulion_bag::record::MAGIC.len();
    let chunk_pos = loop {
        assert!(pos + 9 <= bytes.len());
        let opcode = bytes[pos];
        let len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
        if opcode == cerulion_bag::record::op::CHUNK {
            break pos;
        }
        pos += 9 + len;
    };
    let hdr = chunk_pos + 9;
    assert_eq!(&bytes[hdr + 32..hdr + 36], b"zstd");
    let ten_gib: u64 = 10 * 1024 * 1024 * 1024;
    bytes[hdr + 16..hdr + 24].copy_from_slice(&ten_gib.to_le_bytes());

    let bomb_path = dir.path().join("bomb_zstd.mcap");
    std::fs::write(&bomb_path, &bytes).unwrap();
    let output = dir.path().join("should_not_exist.mcap");

    let err = bag_slice(&bomb_path, &output, &SliceOptions::default()).unwrap_err();
    assert!(
        err.to_string().contains("exceeding") || err.to_string().contains("limit"),
        "expected bounded zstd limit error, got: {err}"
    );
    assert!(!output.exists(), "output must not be created on failure");
}

#[test]
fn slice_refuses_unupgradable_kept_v1_frame_before_installing_output() {
    use cerulion_bag::legacy_fixture::downgrade_bag_to_v1_editing;

    let dir = tempfile::tempdir().unwrap();
    let base_path = dir.path().join("base.mcap");
    write_multi_topic_bag(&base_path, ChunkCompression::None);
    let base_bytes = std::fs::read(&base_path).unwrap();

    // Damage the 3rd /imu frame (log_time = 300) so it is shorter than the
    // 32-byte v1 header and cannot be upgraded.
    let mut imu_seen = 0u32;
    let v1_damaged = downgrade_bag_to_v1_editing(&base_bytes, |topic, frame| {
        if topic == "/imu" {
            imu_seen += 1;
            if imu_seen == 3 {
                frame.truncate(12);
            }
        }
    });
    let v1_path = dir.path().join("v1_damaged.mcap");
    std::fs::write(&v1_path, &v1_damaged).unwrap();

    // Slicing a window that INCLUDES the damaged frame (t = 300) must refuse
    // and write no output file.
    let bad_out = dir.path().join("bad_v1_slice.mcap");
    let err = bag_slice(
        &v1_path,
        &bad_out,
        &SliceOptions {
            t0: Some(200),
            t1: Some(400),
            topics: vec!["/imu".into()],
            compression: None,
        },
    )
    .unwrap_err();
    assert!(
        err.to_string().contains("cannot be upgraded"),
        "expected un-upgradable v1 refusal, got: {err}"
    );
    assert!(!bad_out.exists(), "refused slice must not create output");

    // Slicing a window that EXCLUDES the damaged frame (t in [500, 700])
    // succeeds cleanly because every kept frame upgrades to the current header.
    let good_out = dir.path().join("good_v1_slice.mcap");
    let report = bag_slice(
        &v1_path,
        &good_out,
        &SliceOptions {
            t0: Some(500),
            t1: Some(700),
            topics: vec!["/imu".into()],
            compression: None,
        },
    )
    .expect("slice excluding damaged v1 frame succeeds");
    // 3 /imu frames + 3 trace frames = 6 messages.
    assert_eq!(report.messages_written, 6);
    let sliced = BagReader::open(&good_out).unwrap();
    assert!(sliced.legacy_wire_header_topics().unwrap().is_empty());
}

#[test]
fn slice_preserves_early_and_late_schema_catalog_copies() {
    use cerulion_core::{SchemaDoc, SchemaEncoding};

    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("multi_cat.mcap");
    let output = dir.path().join("multi_cat_sliced.mcap");

    let early_hash = 0x1111_2222_3333_4444u64;
    let late_hash = 0x5555_6666_7777_8888u64;
    let topics = vec![
        TopicSchema {
            topic: "/early".into(),
            schema_name: "acme/Early".into(),
            schema_hash: early_hash,
            wire_fixed_size: 64,
        },
        TopicSchema {
            topic: "/late".into(),
            schema_name: "acme/Late".into(),
            schema_hash: late_hash,
            wire_fixed_size: 64,
        },
    ];
    let mut w = BagWriter::create(&input, BagWriterConfig::default(), &topics).unwrap();
    let early_cat = BagSchemaCatalog::new(
        vec![SchemaDoc {
            qualified: "acme/Early".into(),
            encoding: SchemaEncoding::Msg,
            text: "uint32 a\n".into(),
            deps: vec![],
        }],
        vec![SchemaHashName {
            schema_hash: early_hash,
            qualified: "acme/Early".into(),
        }],
    );
    w.write_schema_catalog(&early_cat).unwrap();
    let f0 = make_wire_frame(early_hash, 1, 100, 1);
    w.write_message("/early", 1, 100, 100, &[&f0]).unwrap();

    let late_cat = BagSchemaCatalog::new(
        vec![
            SchemaDoc {
                qualified: "acme/Early".into(),
                encoding: SchemaEncoding::Msg,
                text: "uint32 a\n".into(),
                deps: vec![],
            },
            SchemaDoc {
                qualified: "acme/Late".into(),
                encoding: SchemaEncoding::Msg,
                text: "float64 b\n".into(),
                deps: vec![],
            },
        ],
        vec![
            SchemaHashName {
                schema_hash: early_hash,
                qualified: "acme/Early".into(),
            },
            SchemaHashName {
                schema_hash: late_hash,
                qualified: "acme/Late".into(),
            },
        ],
    );
    w.write_schema_catalog(&late_cat).unwrap();
    let f1 = make_wire_frame(late_hash, 1, 200, 2);
    w.write_message("/late", 1, 200, 200, &[&f1]).unwrap();
    w.finalize().unwrap();

    bag_slice(
        &input,
        &output,
        &SliceOptions {
            t0: Some(100),
            t1: Some(200),
            topics: vec![],
            compression: None,
        },
    )
    .expect("slice succeeds");

    let reader = BagReader::open(&output).unwrap();
    let catalog_attachments: Vec<_> = reader
        .attachments()
        .unwrap()
        .into_iter()
        .filter(|a| a.name == cerulion_bag::SCHEMA_DOCS_ATTACHMENT)
        .collect();
    assert_eq!(
        catalog_attachments.len(),
        2,
        "sliced bag must retain both __cerulion/schemas.json catalog attachments"
    );
    let (source_attachments, _) = BagReader::open(&input)
        .unwrap()
        .data_section_attachments_and_metadata()
        .unwrap();
    let source_catalogs: Vec<Vec<u8>> = source_attachments
        .into_iter()
        .filter(|a| a.name == cerulion_bag::SCHEMA_DOCS_ATTACHMENT)
        .map(|a| a.data)
        .collect();
    let (output_attachments, _) = reader.data_section_attachments_and_metadata().unwrap();
    let output_catalogs: Vec<Vec<u8>> = output_attachments
        .into_iter()
        .filter(|a| a.name == cerulion_bag::SCHEMA_DOCS_ATTACHMENT)
        .map(|a| a.data)
        .collect();
    assert_eq!(source_catalogs.len(), 2, "precondition: two source copies");
    assert_ne!(
        source_catalogs[0], source_catalogs[1],
        "precondition: the early and late copies differ"
    );
    assert_eq!(
        output_catalogs, source_catalogs,
        "sliced bag must keep both catalog copies byte for byte, in file order"
    );
    let cat = reader
        .schema_catalog()
        .expect("sliced bag must preserve merged schema catalog");
    assert_eq!(cat.name_for_hash(early_hash), Some("acme/Early"));
    assert_eq!(cat.name_for_hash(late_hash), Some("acme/Late"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/Early"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/Late"));
}
