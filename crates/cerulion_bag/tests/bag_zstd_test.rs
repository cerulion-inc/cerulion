// SPDX-License-Identifier: AGPL-3.0-only
//! Deterministic single-threaded Zstd chunk compression and bounded reader
//! decompression tests for `cerulion_bag`.

use std::collections::BTreeMap;
use std::io::Cursor;

use cerulion_bag::{
    BagCompleteness, BagError, BagReader, BagWriter, BagWriterConfig, ChunkCompression,
    TopicSchema, TraceRingRecord, DEFAULT_ZSTD_LEVEL,
};

fn sensor_topics() -> Vec<TopicSchema> {
    vec![
        TopicSchema {
            topic: "/imu".into(),
            schema_name: "sensor_msgs/Imu".into(),
            schema_hash: 0x1122_3344_5566_7788,
            wire_fixed_size: 256,
        },
        TopicSchema {
            topic: "/cmd_vel".into(),
            schema_name: "geometry_msgs/Twist".into(),
            schema_hash: 0x8877_6655_4433_2211,
            wire_fixed_size: 64,
        },
    ]
}

fn telemetry_payload(seq: u32, len: usize) -> Vec<u8> {
    // Repetitive structured telemetry payload representative of sensor frames.
    let mut buf = vec![0u8; len];
    buf[0..4].copy_from_slice(&seq.to_le_bytes());
    for chunk in buf[4..].chunks_mut(16) {
        for (i, b) in chunk.iter_mut().enumerate() {
            *b = ((i as u8).wrapping_mul(3)) ^ ((seq & 0x0F) as u8);
        }
    }
    buf
}

fn write_sample_bag(
    path: &std::path::Path,
    compression: ChunkCompression,
    chunk_max_bytes: usize,
    count: u32,
) {
    let cfg = BagWriterConfig {
        chunk_max_bytes,
        compression,
        ..Default::default()
    };
    let mut w = BagWriter::create(path, cfg, &sensor_topics()).expect("create bag");
    w.write_attachment("graph.yaml", "application/yaml", 0, 0, b"nodes: {}\n")
        .expect("write attachment");
    let mut meta = BTreeMap::new();
    meta.insert("robot".to_string(), "spot-01".to_string());
    meta.insert("site".to_string(), "yard-a".to_string());
    w.write_metadata("session", &meta).expect("write metadata");

    for seq in 0..count {
        let ts = 1_000_000_000u64 + (seq as u64) * 10_000_000;
        let imu = telemetry_payload(seq, 256);
        w.write_message("/imu", seq, ts, ts, &[&imu])
            .expect("write /imu");
        if seq % 2 == 0 {
            let twist = telemetry_payload(seq, 64);
            w.write_message("/cmd_vel", seq / 2, ts + 1_000, ts + 1_000, &[&twist])
                .expect("write /cmd_vel");
        }
        if seq % 10 == 0 {
            let rec = TraceRingRecord {
                step: seq as u64,
                fire_time_ns: ts,
                duration_ns: 500,
                node_idx: 1,
                global_level: 0,
                record_type: 1,
                reserved: 0,
            };
            w.write_scheduler_trace(seq / 10, ts, ts, &rec)
                .expect("write trace");
        }
    }
    w.finalize().expect("finalize bag");
}

#[test]
fn zstd_chunks_are_byte_deterministic_over_3x_smaller_and_readable_by_both_readers() {
    let dir = std::env::temp_dir().join(format!("cerulion_zstd_det_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p_zstd_a = dir.join("zstd_a.mcap");
    let p_zstd_b = dir.join("zstd_b.mcap");
    let p_raw = dir.join("raw.mcap");

    let count = 400;
    let chunk_cap = 32 * 1024;
    write_sample_bag(
        &p_zstd_a,
        ChunkCompression::zstd_default(),
        chunk_cap,
        count,
    );
    write_sample_bag(
        &p_zstd_b,
        ChunkCompression::Zstd {
            level: DEFAULT_ZSTD_LEVEL,
        },
        chunk_cap,
        count,
    );
    write_sample_bag(&p_raw, ChunkCompression::None, chunk_cap, count);

    let bytes_a = std::fs::read(&p_zstd_a).unwrap();
    let bytes_b = std::fs::read(&p_zstd_b).unwrap();
    let bytes_raw = std::fs::read(&p_raw).unwrap();

    // 1. Strict byte-identity across independent writes.
    assert_eq!(
        bytes_a, bytes_b,
        "identical Zstd writes must be byte-identical"
    );

    // 2. Substantial compression ratio (>3x smaller than uncompressed).
    assert!(
        bytes_raw.len() > bytes_a.len() * 3,
        "expected Zstd bag ({} B) to be >3x smaller than uncompressed ({} B)",
        bytes_a.len(),
        bytes_raw.len()
    );

    // 3. Upstream `mcap` crate oracle reads summary, chunk indexes, messages, and metadata.
    let summary = mcap::Summary::read(&bytes_a)
        .expect("upstream summary read")
        .expect("summary present");
    assert!(
        summary.chunk_indexes.len() >= 2,
        "expected multiple chunks, got {}",
        summary.chunk_indexes.len()
    );
    for ci in &summary.chunk_indexes {
        assert_eq!(ci.compression, "zstd");
        assert!(ci.compressed_size < ci.uncompressed_size);
        assert!(ci.chunk_length > ci.compressed_size);
    }
    assert_eq!(summary.metadata_indexes.len(), 1);
    let m =
        mcap::read::metadata(&bytes_a, &summary.metadata_indexes[0]).expect("upstream metadata");
    assert_eq!(m.name, "session");
    assert_eq!(m.metadata.get("robot").map(String::as_str), Some("spot-01"));

    let upstream_msgs: Vec<_> = mcap::MessageStream::new(&bytes_a)
        .expect("upstream MessageStream")
        .collect::<Result<Vec<_>, _>>()
        .expect("upstream messages decode");
    let raw_msgs: Vec<_> = mcap::MessageStream::new(&bytes_raw)
        .expect("raw MessageStream")
        .collect::<Result<Vec<_>, _>>()
        .expect("raw messages decode");
    assert_eq!(upstream_msgs.len(), raw_msgs.len());
    for (z, r) in upstream_msgs.iter().zip(raw_msgs.iter()) {
        assert_eq!(z.channel.topic, r.channel.topic);
        assert_eq!(z.sequence, r.sequence);
        assert_eq!(z.log_time, r.log_time);
        assert_eq!(z.publish_time, r.publish_time);
        assert_eq!(z.data.as_ref(), r.data.as_ref());
    }

    // 4. Cerulion `BagReader` reads frames, index, walk resume, trace, metadata, and completeness.
    let reader_z = BagReader::open(&p_zstd_a).expect("open zstd bag");
    let reader_r = BagReader::open(&p_raw).expect("open raw bag");
    assert!(matches!(
        reader_z.completeness().expect("completeness"),
        BagCompleteness::Finalized
    ));
    assert_eq!(
        reader_z.detected_chunk_compression().unwrap(),
        ChunkCompression::zstd_default()
    );
    assert_eq!(
        reader_r.detected_chunk_compression().unwrap(),
        ChunkCompression::None
    );

    let idx_z = reader_z.user_message_index().expect("zstd index");
    let idx_r = reader_r.user_message_index().expect("raw index");
    assert_eq!(idx_z.len(), idx_r.len());
    for (topic, spans_r) in &idx_r {
        let spans_z = idx_z.get(topic).expect("topic present");
        assert_eq!(spans_z.len(), spans_r.len());
        for (sz, sr) in spans_z.iter().zip(spans_r.iter()) {
            // Uncompressed spans stay strictly inside mmap (zero-copy).
            assert!(sr.offset + sr.len <= reader_r.bytes().len());
            assert_eq!(reader_z.frame(sz), reader_r.frame(sr));
        }
    }

    // Trace records decode identically through FrameWalker.
    let trace_z = reader_z.scheduler_trace().expect("zstd trace");
    let trace_r = reader_r.scheduler_trace().expect("raw trace");
    assert_eq!(trace_z.len(), (count / 10) as usize);
    assert_eq!(trace_z, trace_r);

    // Walk resume across Zstd chunks yields identical frames.
    let mut walk = reader_z.user_frames().expect("start walk");
    let mut resumed_frames = Vec::new();
    while let Some((ch, span)) = walk.next_user_frame().expect("step walk") {
        resumed_frames.push((walk.topic(ch).to_string(), reader_z.frame(&span).to_vec()));
        let pos = walk.into_position();
        walk = reader_z.resume_user_frames(pos).expect("resume walk");
    }
    let expected_user_count = count as usize + (count / 2) as usize;
    assert_eq!(resumed_frames.len(), expected_user_count);

    // Metadata round-trip via BagReader.
    let metas = reader_z.metadata().expect("metadata");
    assert_eq!(metas.len(), 1);
    assert_eq!(metas[0].name, "session");
    assert_eq!(
        metas[0].metadata.get("site").map(String::as_str),
        Some("yard-a")
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn bag_reader_reads_upstream_mcap_writer_zstd_bags() {
    let mut buf = Vec::new();
    {
        let opts = mcap::WriteOptions::new()
            .compression(Some(mcap::Compression::Zstd))
            .chunk_size(Some(4096));
        let mut writer = opts.create(Cursor::new(&mut buf)).expect("mcap writer");
        let ch = writer
            .add_channel(0, "/upstream", "raw", &BTreeMap::new())
            .expect("add channel");
        for i in 0..50u32 {
            let data = telemetry_payload(i, 128);
            writer
                .write_to_known_channel(
                    &mcap::records::MessageHeader {
                        channel_id: ch,
                        sequence: i,
                        log_time: 1000 + i as u64,
                        publish_time: 1000 + i as u64,
                    },
                    &data,
                )
                .expect("write msg");
        }
        writer.finish().expect("finish");
    }

    let reader = BagReader::from_bytes(buf);
    assert!(matches!(
        reader.completeness().expect("completeness"),
        BagCompleteness::Finalized
    ));
    assert_eq!(
        reader.detected_chunk_compression().unwrap(),
        ChunkCompression::zstd_default()
    );
    let idx = reader.user_message_index().expect("index");
    let spans = idx.get("/upstream").expect("/upstream present");
    assert_eq!(spans.len(), 50);
    for (i, span) in spans.iter().enumerate() {
        assert_eq!(
            reader.frame(span),
            telemetry_payload(i as u32, 128).as_slice()
        );
    }
}

/// Locate the first Chunk record's `(record_start, header_start)` in a bag.
fn find_first_chunk_record(bytes: &[u8]) -> usize {
    let mut pos = cerulion_bag::record::MAGIC.len();
    while pos + 9 <= bytes.len() {
        let opcode = bytes[pos];
        let len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
        if opcode == cerulion_bag::record::op::CHUNK {
            return pos;
        }
        pos += 9 + len;
    }
    panic!("no Chunk record found in bag");
}

#[test]
fn zstd_corrupt_crc_mismatch_and_zip_bomb_are_refused_loudly() {
    let dir = std::env::temp_dir().join(format!("cerulion_zstd_adv_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("valid_zstd.mcap");
    write_sample_bag(&path, ChunkCompression::zstd_default(), 64 * 1024, 20);
    let valid_bytes = std::fs::read(&path).unwrap();
    let chunk_pos = find_first_chunk_record(&valid_bytes);
    // Chunk layout after 9-byte record frame:
    //   +0..8   message_start_time
    //   +8..16  message_end_time
    //   +16..24 uncompressed_size
    //   +24..28 uncompressed_crc
    //   +28..32 compression string len (=4)
    //   +32..36 "zstd"
    //   +36..44 compressed_size
    //   +44..   compressed payload
    let hdr = chunk_pos + 9;
    assert_eq!(&valid_bytes[hdr + 32..hdr + 36], b"zstd");

    // 1. CRC32 mismatch on Zstd chunk.
    let mut bad_crc = valid_bytes.clone();
    bad_crc[hdr + 24] ^= 0xFF;
    let r_crc = BagReader::from_bytes(bad_crc);
    assert!(matches!(
        r_crc.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Malformed { .. })
    ));
    let err = r_crc.user_message_index().unwrap_err();
    assert!(
        matches!(err, BagError::Malformed { .. }),
        "expected CRC mismatch Malformed error, got {err:?}"
    );

    // 2. Corrupt Zstd payload bytes.
    let mut bad_payload = valid_bytes.clone();
    bad_payload[hdr + 44] ^= 0xFF;
    bad_payload[hdr + 45] ^= 0x55;
    let r_corrupt = BagReader::from_bytes(bad_payload);
    assert!(matches!(
        r_corrupt.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression { .. })
    ));
    assert!(matches!(
        r_corrupt.user_message_index().unwrap_err(),
        BagError::Compression { .. }
    ));

    // 3. Zip-bomb: forged huge uncompressed_size (10 GiB) refused BEFORE allocating.
    let mut huge_claim = valid_bytes.clone();
    let ten_gib: u64 = 10 * 1024 * 1024 * 1024;
    huge_claim[hdr + 16..hdr + 24].copy_from_slice(&ten_gib.to_le_bytes());
    let r_huge = BagReader::from_bytes(huge_claim);
    assert!(matches!(
        r_huge.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression { .. })
    ));
    assert!(matches!(
        r_huge.user_message_index().unwrap_err(),
        BagError::Compression { .. }
    ));

    // 4. Zip-bomb lying with a tiny claimed uncompressed_size (actual data expands past it).
    let mut tiny_claim = valid_bytes.clone();
    let tiny: u64 = 16;
    tiny_claim[hdr + 16..hdr + 24].copy_from_slice(&tiny.to_le_bytes());
    let r_tiny = BagReader::from_bytes(tiny_claim);
    assert!(matches!(
        r_tiny.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression { .. })
    ));
    assert!(matches!(
        r_tiny.user_message_index().unwrap_err(),
        BagError::Compression { .. }
    ));

    // 5. Per-chunk cap seam refuses a legitimate chunk larger than the cap.
    let r_capped = BagReader::from_bytes(valid_bytes);
    r_capped.set_max_decompressed_chunk_bytes_for_test(128);
    assert!(matches!(
        r_capped.user_message_index().unwrap_err(),
        BagError::Compression { .. }
    ));

    let _ = std::fs::remove_dir_all(&dir);
}
