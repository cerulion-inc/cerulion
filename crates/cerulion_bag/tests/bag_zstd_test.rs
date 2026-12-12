// SPDX-License-Identifier: AGPL-3.0-only
//! Deterministic single-threaded Zstd chunk compression and bounded reader
//! decompression tests for `cerulion_bag`.

use std::collections::BTreeMap;
use std::io::Cursor;

use cerulion_bag::{
    BagCompleteness, BagError, BagReader, BagWriter, BagWriterConfig, ChunkCompression,
    CompressionErrorKind, TopicSchema, TraceRingRecord, DEFAULT_ZSTD_LEVEL,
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

    // 2. Corrupt Zstd payload bytes -> Codec error.
    let mut bad_payload = valid_bytes.clone();
    bad_payload[hdr + 44] ^= 0xFF;
    bad_payload[hdr + 45] ^= 0x55;
    let r_corrupt = BagReader::from_bytes(bad_payload);
    assert!(matches!(
        r_corrupt.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression {
            kind: CompressionErrorKind::Codec,
            ..
        })
    ));
    assert!(matches!(
        r_corrupt.user_message_index().unwrap_err(),
        BagError::Compression {
            kind: CompressionErrorKind::Codec,
            ..
        }
    ));

    // 3. Zip-bomb: forged huge uncompressed_size (10 GiB) refused BEFORE allocating -> LimitExceeded.
    let mut huge_claim = valid_bytes.clone();
    let ten_gib: u64 = 10 * 1024 * 1024 * 1024;
    huge_claim[hdr + 16..hdr + 24].copy_from_slice(&ten_gib.to_le_bytes());
    let r_huge = BagReader::from_bytes(huge_claim);
    assert!(matches!(
        r_huge.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            ..
        })
    ));
    assert!(matches!(
        r_huge.user_message_index().unwrap_err(),
        BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            ..
        }
    ));

    // 4. Zip-bomb lying with a tiny claimed uncompressed_size (actual data expands past it) -> Codec.
    let mut tiny_claim = valid_bytes.clone();
    let tiny: u64 = 16;
    tiny_claim[hdr + 16..hdr + 24].copy_from_slice(&tiny.to_le_bytes());
    let r_tiny = BagReader::from_bytes(tiny_claim);
    assert!(matches!(
        r_tiny.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression {
            kind: CompressionErrorKind::Codec,
            ..
        })
    ));
    assert!(matches!(
        r_tiny.user_message_index().unwrap_err(),
        BagError::Compression {
            kind: CompressionErrorKind::Codec,
            ..
        }
    ));

    // 5. Per-chunk cap seam refuses a legitimate chunk larger than the cap
    //    through completeness(), user_message_index() and streaming messages() -> LimitExceeded.
    let r_capped = BagReader::from_bytes(valid_bytes.clone());
    r_capped.set_max_decompressed_chunk_bytes_for_test(128);
    assert!(matches!(
        r_capped.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            ..
        })
    ));
    assert!(matches!(
        r_capped.user_message_index().unwrap_err(),
        BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            ..
        }
    ));
    let stream_err = r_capped
        .messages()
        .expect("messages iter")
        .collect::<Result<Vec<_>, _>>()
        .unwrap_err();
    assert!(
        matches!(
            stream_err,
            BagError::Compression {
                kind: CompressionErrorKind::LimitExceeded,
                ..
            }
        ),
        "expected per-chunk LimitExceeded Compression error from messages(), got {stream_err:?}"
    );

    // 6. Per-bag cap seam refuses completeness() and streaming messages() across chunks -> LimitExceeded.
    let r_bag_capped = BagReader::from_bytes(valid_bytes.clone());
    r_bag_capped.set_max_decompressed_bag_bytes_for_test(128);
    assert!(matches!(
        r_bag_capped.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            ..
        })
    ));
    let bag_stream_err = r_bag_capped
        .messages()
        .expect("messages iter")
        .collect::<Result<Vec<_>, _>>()
        .unwrap_err();
    assert!(
        matches!(
            bag_stream_err,
            BagError::Compression {
                kind: CompressionErrorKind::LimitExceeded,
                ..
            }
        ),
        "expected per-bag LimitExceeded Compression error from messages(), got {bag_stream_err:?}"
    );

    // 7. Unknown compression codec -> Unsupported.
    let mut bad_codec = valid_bytes;
    bad_codec[hdr + 32..hdr + 36].copy_from_slice(b"lz4x");
    let r_codec = BagReader::from_bytes(bad_codec);
    assert!(matches!(
        r_codec.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Compression {
            kind: CompressionErrorKind::Unsupported,
            ..
        })
    ));
    assert!(matches!(
        r_codec.user_message_index().unwrap_err(),
        BagError::Compression {
            kind: CompressionErrorKind::Unsupported,
            ..
        }
    ));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn zstd_trailing_empty_payload_resolves_in_as_recorded_walk_without_panicking() {
    let dir = std::env::temp_dir().join(format!("cerulion_zstd_empty_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("trailing_empty.mcap");
    let cfg = BagWriterConfig {
        chunk_max_bytes: 64 * 1024,
        compression: ChunkCompression::zstd_default(),
        ..Default::default()
    };
    let mut w = BagWriter::create(&path, cfg, &sensor_topics()).expect("create bag");
    w.write_message("/imu", 0, 100, 100, &[&[1u8, 2, 3, 4]])
        .expect("write non-empty");
    // Final user message in the last Zstd chunk has a 0-byte payload so its
    // FrameSpan offset lands exactly at map_len + decomp.arena.len().
    w.write_message("/imu", 1, 200, 200, &[&[]])
        .expect("write empty");
    w.finalize().expect("finalize");

    let reader = BagReader::open(&path).expect("open bag");
    let mut walk = reader
        .user_frames_as_recorded()
        .expect("start as-recorded walk");
    let mut payloads = Vec::new();
    while let Some((ch, span)) = walk.next_user_frame().expect("step walk") {
        assert_eq!(walk.topic(ch), "/imu");
        payloads.push(reader.frame(&span).to_vec());
    }
    assert_eq!(payloads, vec![vec![1, 2, 3, 4], Vec::new()]);

    let _ = std::fs::remove_dir_all(&dir);
}

fn append_footer(out: &mut Vec<u8>, summary_start: u64, summary_offset_start: u64, crc: u32) {
    out.push(cerulion_bag::record::op::FOOTER);
    out.extend_from_slice(&20u64.to_le_bytes());
    out.extend_from_slice(&summary_start.to_le_bytes());
    out.extend_from_slice(&summary_offset_start.to_le_bytes());
    out.extend_from_slice(&crc.to_le_bytes());
    out.extend_from_slice(&cerulion_bag::record::MAGIC);
}

#[test]
fn mixed_zstd_then_uncompressed_legacy_v1_bag_walks_and_upgrades_all_frames() {
    use cerulion_bag::legacy_fixture::{downgrade_frame, v1_descriptor_bytes};
    use cerulion_bag::{SchemaDescriptor, SCHEMA_ENCODING};
    use cerulion_core::wire::WireHeader;

    let schema_hash = 0x1122_3344_5566_7788u64;
    let desc = SchemaDescriptor::new(schema_hash, 24);
    let v1_desc = v1_descriptor_bytes(&desc);

    let make_v2 = |seq: u32, fill: u8| -> Vec<u8> {
        let total = WireHeader::SIZE + 24;
        let mut h = WireHeader::new(schema_hash, seq, 1000 + seq as u64);
        h.total_size = total as u32;
        h.offset_table_offset = total as u32;
        let mut buf = vec![fill; total];
        buf[..WireHeader::SIZE].copy_from_slice(h.as_bytes());
        buf
    };

    let want0 = make_v2(0, 0xAA);
    let want1 = make_v2(1, 0xBB);
    let v1_0 = downgrade_frame(&want0);
    let v1_1 = downgrade_frame(&want1);

    // Build an MCAP file containing a Zstd chunk (holding frame 0) followed by
    // an uncompressed chunk (holding frame 1), both on the same v1 channel.
    let mut bag = Vec::new();
    bag.extend_from_slice(&cerulion_bag::record::MAGIC);
    cerulion_bag::record::encode_header(&mut bag, cerulion_bag::PROFILE, "mixed_test");
    cerulion_bag::record::encode_schema(
        &mut bag,
        1,
        "geometry_msgs/Vector3",
        SCHEMA_ENCODING,
        &v1_desc,
    );
    cerulion_bag::record::encode_channel(&mut bag, 1, 1, "/v3", SCHEMA_ENCODING, &[]);

    // First chunk: Zstd-compressed holding v1_0.
    let mut chunk1_body = Vec::new();
    cerulion_bag::record::encode_message_frame(&mut chunk1_body, 1, 0, 1000, 1000, v1_0.len());
    chunk1_body.extend_from_slice(&v1_0);
    let chunk1_crc = crc32fast::hash(&chunk1_body);
    let chunk1_zstd = zstd::bulk::compress(&chunk1_body, 3).expect("compress zstd chunk");
    let mut chunk1_hdr = Vec::new();
    cerulion_bag::record::encode_chunk_header(
        &mut chunk1_hdr,
        1000,
        1000,
        chunk1_body.len() as u64,
        chunk1_crc,
        "zstd",
        chunk1_zstd.len() as u64,
    );
    bag.extend_from_slice(&chunk1_hdr);
    bag.extend_from_slice(&chunk1_zstd);

    // Second chunk: uncompressed holding v1_1.
    let mut chunk2_body = Vec::new();
    cerulion_bag::record::encode_message_frame(&mut chunk2_body, 1, 1, 2000, 2000, v1_1.len());
    chunk2_body.extend_from_slice(&v1_1);
    let chunk2_crc = crc32fast::hash(&chunk2_body);
    let mut chunk2_hdr = Vec::new();
    cerulion_bag::record::encode_chunk_header(
        &mut chunk2_hdr,
        2000,
        2000,
        chunk2_body.len() as u64,
        chunk2_crc,
        "",
        chunk2_body.len() as u64,
    );
    bag.extend_from_slice(&chunk2_hdr);
    bag.extend_from_slice(&chunk2_body);

    cerulion_bag::record::encode_data_end(&mut bag, 0);
    let summary_start = bag.len() as u64;
    cerulion_bag::record::encode_schema(
        &mut bag,
        1,
        "geometry_msgs/Vector3",
        SCHEMA_ENCODING,
        &v1_desc,
    );
    cerulion_bag::record::encode_channel(&mut bag, 1, 1, "/v3", SCHEMA_ENCODING, &[]);
    append_footer(&mut bag, summary_start, 0, 0);

    let reader = BagReader::from_bytes(bag);
    let idx = reader
        .user_message_index()
        .expect("mixed Zstd + uncompressed v1 walk succeeds");
    let spans = idx.get("/v3").expect("/v3 present");
    assert_eq!(spans.len(), 2);
    assert_eq!(reader.frame(&spans[0]), want0.as_slice());
    assert_eq!(reader.frame(&spans[1]), want1.as_slice());
}

#[test]
fn nested_uncompressed_chunk_inside_zstd_chunk_is_rejected_cleanly() {
    // Craft a valid-framed Zstd chunk whose decompressed body contains a
    // nested uncompressed Chunk record holding a Message.
    let mut inner_body = Vec::new();
    cerulion_bag::record::encode_message_frame(&mut inner_body, 1, 0, 100, 100, 4);
    inner_body.extend_from_slice(b"boom");
    let inner_crc = crc32fast::hash(&inner_body);

    let mut outer_uncompressed = Vec::new();
    cerulion_bag::record::encode_chunk_header(
        &mut outer_uncompressed,
        100,
        100,
        inner_body.len() as u64,
        inner_crc,
        "",
        inner_body.len() as u64,
    );
    outer_uncompressed.extend_from_slice(&inner_body);

    let outer_crc = crc32fast::hash(&outer_uncompressed);
    let outer_zstd = zstd::bulk::compress(&outer_uncompressed, 3).expect("compress outer");

    let mut bag = Vec::new();
    bag.extend_from_slice(&cerulion_bag::record::MAGIC);
    cerulion_bag::record::encode_header(&mut bag, cerulion_bag::PROFILE, "nested_chunk_test");
    cerulion_bag::record::encode_channel(&mut bag, 1, 0, "/nested", "raw", &[]);
    cerulion_bag::record::encode_chunk_header(
        &mut bag,
        100,
        100,
        outer_uncompressed.len() as u64,
        outer_crc,
        "zstd",
        outer_zstd.len() as u64,
    );
    bag.extend_from_slice(&outer_zstd);
    cerulion_bag::record::encode_data_end(&mut bag, 0);
    let summary_start = bag.len() as u64;
    cerulion_bag::record::encode_channel(&mut bag, 1, 0, "/nested", "raw", &[]);
    append_footer(&mut bag, summary_start, 0, 0);

    let reader = BagReader::from_bytes(bag);
    let err = reader.user_message_index().unwrap_err();
    assert!(
        matches!(err, BagError::Malformed { .. }),
        "expected Malformed error for nested chunk in user_message_index, got {err:?}"
    );
    assert!(matches!(
        reader.completeness().expect("completeness"),
        BagCompleteness::TornTail(BagError::Malformed { .. })
    ));
    let stream_err = reader
        .messages()
        .expect("messages iter")
        .collect::<Result<Vec<_>, _>>()
        .unwrap_err();
    assert!(
        matches!(stream_err, BagError::Malformed { .. }),
        "expected Malformed error for nested chunk in messages(), got {stream_err:?}"
    );
}
