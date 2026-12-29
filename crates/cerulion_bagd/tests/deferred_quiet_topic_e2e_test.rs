// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end tests for deferred channel registration of quiet attach-mode taps.
//!
//! When `ensure_writer(true)` fires (e.g., `schema_wait` elapsed) while an
//! initial attach-mode tap has not yet published a frame, `cerulion_bagd` must
//! leave that tap unregistered instead of locking it into `placeholder_schema()`
//! (hash 0, name `"unknown"`). When the tap's first frame arrives, its channel
//! is registered with the real `schema_hash` and resolved schema name BEFORE
//! that frame is written. If the tap never speaks before finalize, it is
//! registered as an empty channel at finalize so `bag info` still shows it with
//! 0 messages.

mod common;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::Duration;

use cerulion_bag::{BagReader, BagSchemaCatalog};
use cerulion_bagd::{run_bagd, BagdConfig, BagdError, BagdSummary, TapSpec};
use cerulion_core::message::ShmMessage;
use cerulion_core::transport::TransportManager;
use cerulion_core::wire::WireHeader;
use native_ros2_messages::geometry_msgs::Twist;
use native_ros2_messages::std_msgs::UInt32;

use common::*;

const LIVENESS_CEILING: Duration = Duration::from_secs(10);

fn spawn_bagd(
    mgr: Arc<TransportManager>,
    cfg: BagdConfig,
    shutdown: Arc<AtomicBool>,
) -> JoinHandle<Result<BagdSummary, BagdError>> {
    std::thread::spawn(move || run_bagd(mgr, cfg, shutdown))
}

fn test_cfg(out: std::path::PathBuf, taps: Vec<TapSpec>, ready: std::path::PathBuf) -> BagdConfig {
    let mut cfg = BagdConfig::new(out, taps);
    cfg.flush_interval = Duration::from_millis(20);
    cfg.ready_file = Some(ready);
    cfg.status_period = None;
    cfg.schema_wait = Duration::from_millis(400);
    cfg
}

fn data_msgs_for(reader: &BagReader, topic: &str) -> Vec<cerulion_bag::BagMessage> {
    let (msgs, completeness) = reader.recover_messages().expect("recover_messages");
    assert!(
        completeness.is_finalized(),
        "bag must be Finalized, got {completeness:?}"
    );
    msgs.into_iter().filter(|m| m.topic == topic).collect()
}

/// Wait (bounded by `timeout`) until at least `expected` durable frames for
/// `topic` appear in `out`. Requires `chunk_max_bytes = 1` so each flushed
/// frame closes a durable chunk immediately.
fn wait_for_topic_frames(
    out: &std::path::Path,
    topic: &str,
    expected: usize,
    timeout: Duration,
) -> bool {
    let snapshot = unique_out("wait_snap");
    let deadline = std::time::Instant::now() + timeout;
    let mut found = false;
    while std::time::Instant::now() < deadline {
        if std::fs::copy(out, &snapshot).is_ok() {
            if let Ok(reader) = BagReader::open(&snapshot) {
                if let Ok((msgs, _)) = reader.recover_messages() {
                    if msgs.iter().filter(|m| m.topic == topic).count() >= expected {
                        found = true;
                        break;
                    }
                }
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    cleanup(&snapshot);
    found
}

// ============================================================================
// 1. 3-second quiet start on an initial attach-mode tap (schema_wait < 3s):
//    real schema name, non-zero schema_hash, all frames recorded, matching
//    descriptor and wire header hashes on every frame.
// ============================================================================

#[test]
fn quiet_initial_tap_after_3s_registers_real_schema_and_name() {
    let mgr = make_manager(16);
    let topic_busy = unique_topic("quiet3s_busy");
    let topic_quiet = unique_topic("quiet3s_late");
    let out = unique_out("quiet3s");
    let ready = unique_out("quiet3s_ready");

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let mut pub_quiet = publisher(&mgr, &topic_quiet, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_busy), TapSpec::attach(&topic_quiet)],
        ready.clone(),
    );
    // Fires well before the 3-second quiet window ends.
    cfg.schema_wait = Duration::from_millis(400);
    cfg.chunk_max_bytes = 1;

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    settle();

    // Busy topic speaks immediately so we also verify the bag opens early.
    let busy_frame = build_frame(UInt32::SCHEMA_HASH, 0, 1_000, &7u32.to_le_bytes());
    pub_busy.publish_raw(&busy_frame).expect("publish busy");
    assert!(
        wait_for_file(&out, LIVENESS_CEILING),
        "bag file should be created after schema_wait while quiet tap is still silent"
    );

    // Stay quiet for 3 full seconds past bag creation.
    std::thread::sleep(Duration::from_secs(3));

    // Now the quiet topic publishes Twist frames.
    let mut quiet_frames = Vec::new();
    for seq in 0..4u32 {
        let payload = vec![(seq + 1) as u8; 48];
        let frame = build_frame(
            Twist::SCHEMA_HASH,
            seq,
            3_000_000_000 + u64::from(seq) * 10_000,
            &payload,
        );
        pub_quiet.publish_raw(&frame).expect("publish quiet");
        quiet_frames.push(frame);
    }

    assert!(
        wait_for_topic_frames(&out, &topic_quiet, quiet_frames.len(), LIVENESS_CEILING),
        "quiet frames did not flush to disk before timeout"
    );
    shutdown.store(true, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("bagd thread join")
        .expect("run_bagd Ok");
    assert_eq!(summary.messages, 5);
    assert_eq!(summary.dropped_unwritten, 0);

    let reader = BagReader::open(&out).expect("open bag");
    let quiet_chan = reader
        .channels()
        .expect("channels")
        .into_iter()
        .find(|c| c.topic == topic_quiet)
        .expect("quiet channel present");
    let desc = quiet_chan.descriptor.expect("cerulion descriptor");
    assert_eq!(quiet_chan.schema_name, "geometry_msgs/Twist");
    assert_eq!(desc.schema_hash, Twist::SCHEMA_HASH);
    assert_ne!(desc.schema_hash, 0);

    let recorded = data_msgs_for(&reader, &topic_quiet);
    assert_eq!(recorded.len(), quiet_frames.len());
    for (msg, expected) in recorded.iter().zip(&quiet_frames) {
        assert_eq!(&msg.data, expected);
        let hdr = WireHeader::read_from_buf(&msg.data).expect("valid wire header");
        assert_eq!(
            hdr.schema_hash, desc.schema_hash,
            "every frame's wire hash must match the channel descriptor"
        );
    }

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

// ============================================================================
// 2. A topic that never sends anything: stopping finishes cleanly and the bag
//    contains the topic with 0 messages (also exercises empty initial topics).
// ============================================================================

#[test]
fn silent_tap_registers_empty_channel_at_finalize() {
    let mgr = make_manager(16);
    let topic_silent = unique_topic("never_speaks");
    let out = unique_out("never_speaks");
    let ready = unique_out("never_speaks_ready");

    // Publisher exists at start, stays silent for the entire recording.
    let _pub_silent = publisher(&mgr, &topic_silent, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_silent)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(250);

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    // Wait until BagWriter::create has opened the bag with zero initial user
    // channels (all taps deferred).
    assert!(
        wait_for_file(&out, LIVENESS_CEILING),
        "bag file should open cleanly even when all taps are initially silent"
    );

    std::thread::sleep(Duration::from_millis(150));
    shutdown.store(true, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("bagd thread join")
        .expect("run_bagd Ok");
    assert_eq!(summary.messages, 0);
    assert_eq!(summary.dropped_unwritten, 0);

    let reader = BagReader::open(&out).expect("open bag");
    let chan = reader
        .channels()
        .expect("channels")
        .into_iter()
        .find(|c| c.topic == topic_silent)
        .expect("silent topic must be registered at finalize");
    let desc = chan.descriptor.expect("cerulion descriptor");
    assert_eq!(chan.schema_name, "unknown");
    assert_eq!(desc.schema_hash, 0);
    assert!(
        data_msgs_for(&reader, &topic_silent).is_empty(),
        "silent topic must have 0 messages"
    );

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

// ============================================================================
// 3. Multiple quiet topics with different message types/hashes: each resolves
//    to its own distinct schema name and hash with all frames intact.
// ============================================================================

#[test]
fn multiple_quiet_topics_resolve_distinct_schemas_and_hashes() {
    let mgr = make_manager(16);
    let topic_u32 = unique_topic("multi_quiet_u32");
    let topic_twist = unique_topic("multi_quiet_twist");
    let topic_custom = unique_topic("multi_quiet_custom");
    let out = unique_out("multi_quiet");
    let ready = unique_out("multi_quiet_ready");

    let mut pub_u32 = publisher(&mgr, &topic_u32, 256);
    let mut pub_twist = publisher(&mgr, &topic_twist, 256);
    let mut pub_custom = publisher(&mgr, &topic_custom, 256);

    let custom_text = "uint32 seq_tag\nfloat64 value\n";
    let custom_hash = cerulion_core::codegen::parse_rosmsg(custom_text, "Reading", Some("probe"))
        .expect("parse custom msg")
        .schema_hash();

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![
            TapSpec::attach(&topic_u32),
            TapSpec::attach(&topic_twist),
            TapSpec::attach(&topic_custom),
        ],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(250);
    cfg.chunk_max_bytes = 1;
    cfg.schema_catalog = Some(BagSchemaCatalog::new(
        vec![cerulion_core::SchemaDoc {
            qualified: "probe/Reading".into(),
            encoding: cerulion_core::SchemaEncoding::Msg,
            text: custom_text.into(),
            deps: vec![],
        }],
        vec![cerulion_core::SchemaHashName {
            qualified: "probe/Reading".into(),
            schema_hash: custom_hash,
        }],
    ));

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    assert!(
        wait_for_file(&out, LIVENESS_CEILING),
        "bag file should open with all 3 taps deferred"
    );
    settle();

    // Stagger first frames across all 3 quiet topics after bag creation.
    let f_u32 = [
        build_frame(UInt32::SCHEMA_HASH, 0, 100, &10u32.to_le_bytes()),
        build_frame(UInt32::SCHEMA_HASH, 1, 200, &11u32.to_le_bytes()),
    ];
    for f in &f_u32 {
        pub_u32.publish_raw(f).expect("publish u32");
    }
    assert!(
        wait_for_topic_frames(&out, &topic_u32, f_u32.len(), LIVENESS_CEILING),
        "u32 frames did not flush before timeout"
    );

    let f_custom = [
        build_frame(custom_hash, 0, 300, &[0xAB; 12]),
        build_frame(custom_hash, 1, 400, &[0xCD; 12]),
    ];
    for f in &f_custom {
        pub_custom.publish_raw(f).expect("publish custom");
    }
    assert!(
        wait_for_topic_frames(&out, &topic_custom, f_custom.len(), LIVENESS_CEILING),
        "custom frames did not flush before timeout"
    );

    let f_twist = [
        build_frame(Twist::SCHEMA_HASH, 0, 500, &[0x33; 48]),
        build_frame(Twist::SCHEMA_HASH, 1, 600, &[0x44; 48]),
    ];
    for f in &f_twist {
        pub_twist.publish_raw(f).expect("publish twist");
    }

    assert!(
        wait_for_topic_frames(&out, &topic_twist, f_twist.len(), LIVENESS_CEILING),
        "twist frames did not flush before timeout"
    );
    shutdown.store(true, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("bagd thread join")
        .expect("run_bagd Ok");
    assert_eq!(summary.messages, 6);
    assert_eq!(summary.dropped_unwritten, 0);

    let reader = BagReader::open(&out).expect("open bag");
    let catalog = reader.schema_catalog().expect("schema catalog");
    assert_eq!(catalog.name_for_hash(custom_hash), Some("probe/Reading"));

    let channels = reader.channels().expect("channels");
    for (topic, expected_name, expected_hash, expected_frames) in [
        (
            &topic_u32,
            "std_msgs/UInt32",
            UInt32::SCHEMA_HASH,
            &f_u32[..],
        ),
        (
            &topic_twist,
            "geometry_msgs/Twist",
            Twist::SCHEMA_HASH,
            &f_twist[..],
        ),
        (&topic_custom, "probe/Reading", custom_hash, &f_custom[..]),
    ] {
        let chan = channels
            .iter()
            .find(|c| &c.topic == topic)
            .expect("channel present");
        let desc = chan.descriptor.expect("descriptor");
        assert_eq!(chan.schema_name, expected_name, "{topic}");
        assert_eq!(desc.schema_hash, expected_hash, "{topic}");

        let recorded: Vec<Vec<u8>> = data_msgs_for(&reader, topic)
            .into_iter()
            .map(|m| m.data)
            .collect();
        assert_eq!(recorded, expected_frames, "{topic}");
    }

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

// ============================================================================
// 4. First message ordering/latency: first message on a quiet topic is not
//    lost, delayed to finalize, or reordered relative to interleaved busy
//    topic messages.
// ============================================================================

#[test]
fn quiet_topic_first_message_is_not_lost_delayed_or_reordered_against_busy_topic() {
    let mgr = make_manager(16);
    let topic_busy = unique_topic("order_busy");
    let topic_quiet = unique_topic("order_quiet");
    let out = unique_out("order_interleave");
    let ready = unique_out("order_interleave_ready");

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let mut pub_quiet = publisher(&mgr, &topic_quiet, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_busy), TapSpec::attach(&topic_quiet)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(250);
    // Close a durable chunk per message so we can deterministically wait for
    // quiet_frame_0 to hit disk before publishing trailing busy frames.
    cfg.chunk_max_bytes = 1;

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    settle();

    // Busy topic starts immediately so bag creation completes on schema_wait.
    let mut busy_expected = Vec::new();
    for seq in 0..5u32 {
        let ts = 1_000 + u64::from(seq) * 100;
        let frame = build_frame(UInt32::SCHEMA_HASH, seq, ts, &seq.to_le_bytes());
        pub_busy.publish_raw(&frame).expect("publish busy pre");
        busy_expected.push((seq, ts, frame));
    }
    assert!(
        wait_for_file(&out, LIVENESS_CEILING),
        "bag file should open while quiet topic is still silent"
    );

    // Interleave quiet topic's VERY FIRST message between busy frames, then
    // keep publishing on busy for several flush intervals so we prove the
    // quiet topic's first message flushed immediately (not held until finalize).
    let quiet_ts_0 = 2_000u64;
    let quiet_frame_0 = build_frame(Twist::SCHEMA_HASH, 0, quiet_ts_0, &[0x11; 48]);
    pub_quiet
        .publish_raw(&quiet_frame_0)
        .expect("publish quiet 0");

    // Wait for proof that quiet_0 flushed to disk before publishing trailing
    // busy frames (no scheduling-dependent fixed sleep).
    assert!(
        wait_for_topic_frames(&out, &topic_quiet, 1, LIVENESS_CEILING),
        "quiet_frame_0 never flushed to disk before timeout"
    );

    for seq in 5..10u32 {
        let ts = 3_000 + u64::from(seq - 5) * 100;
        let frame = build_frame(UInt32::SCHEMA_HASH, seq, ts, &seq.to_le_bytes());
        pub_busy.publish_raw(&frame).expect("publish busy post");
        busy_expected.push((seq, ts, frame));
    }

    let quiet_ts_1 = 4_000u64;
    let quiet_frame_1 = build_frame(Twist::SCHEMA_HASH, 1, quiet_ts_1, &[0x22; 48]);
    pub_quiet
        .publish_raw(&quiet_frame_1)
        .expect("publish quiet 1");

    assert!(
        wait_for_topic_frames(&out, &topic_busy, busy_expected.len(), LIVENESS_CEILING),
        "trailing busy frames did not flush before timeout"
    );
    assert!(
        wait_for_topic_frames(&out, &topic_quiet, 2, LIVENESS_CEILING),
        "quiet_frame_1 did not flush before timeout"
    );
    shutdown.store(true, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("bagd thread join")
        .expect("run_bagd Ok");
    assert_eq!(summary.messages, 12);
    assert_eq!(summary.dropped_unwritten, 0);

    // Verify independent MCAP stream ordering: quiet_0 must appear BEFORE the
    // trailing busy frames (proving it was written on its own batch, not
    // delayed to finalize) and each channel record precedes its messages.
    let raw = std::fs::read(&out).expect("read mcap");
    let stream: Vec<_> = mcap::MessageStream::new(&raw)
        .expect("mcap stream")
        .map(|m| m.expect("valid mcap message"))
        .filter(|m| m.channel.topic == topic_busy || m.channel.topic == topic_quiet)
        .collect();
    let pos_quiet_0 = stream
        .iter()
        .position(|m| m.channel.topic == topic_quiet && m.sequence == 0)
        .expect("quiet frame 0 present");
    let pos_busy_5 = stream
        .iter()
        .position(|m| m.channel.topic == topic_busy && m.sequence == 5)
        .expect("busy frame 5 present");
    let pos_quiet_1 = stream
        .iter()
        .position(|m| m.channel.topic == topic_quiet && m.sequence == 1)
        .expect("quiet frame 1 present");
    assert!(
        pos_quiet_0 < pos_busy_5,
        "quiet topic's first message (pos {pos_quiet_0}) must flush before trailing busy \
         messages (pos {pos_busy_5}), proving it is neither delayed nor reordered"
    );
    assert!(
        pos_busy_5 < pos_quiet_1,
        "quiet topic's second message (pos {pos_quiet_1}) must follow busy frame 5 (pos {pos_busy_5})"
    );

    // Verify per-topic exact sequence, timestamp, and payload fidelity.
    let reader = BagReader::open(&out).expect("open bag");
    let busy_msgs = data_msgs_for(&reader, &topic_busy);
    assert_eq!(busy_msgs.len(), busy_expected.len());
    for (msg, (seq, ts, expected_data)) in busy_msgs.iter().zip(&busy_expected) {
        assert_eq!(msg.sequence, *seq);
        assert_eq!(msg.publish_time, *ts);
        assert_eq!(&msg.data, expected_data);
    }

    let quiet_msgs = data_msgs_for(&reader, &topic_quiet);
    assert_eq!(quiet_msgs.len(), 2);
    assert_eq!(quiet_msgs[0].sequence, 0);
    assert_eq!(quiet_msgs[0].publish_time, quiet_ts_0);
    assert_eq!(quiet_msgs[0].data, quiet_frame_0);
    assert_eq!(quiet_msgs[1].sequence, 1);
    assert_eq!(quiet_msgs[1].publish_time, quiet_ts_1);
    assert_eq!(quiet_msgs[1].data, quiet_frame_1);

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

// ============================================================================
// 5. Crash / unfinalized bag before the quiet topic's first frame: active
//    topic frames are durably on disk, and NO hash-0 placeholder channel has
//    been written prematurely for the quiet topic.
// ============================================================================

#[test]
fn unfinalized_bag_has_no_premature_placeholder_for_quiet_topic() {
    let mgr = make_manager(16);
    let topic_active = unique_topic("unfin_active");
    let topic_quiet = unique_topic("unfin_quiet");
    let out = unique_out("unfin_quiet");
    let snapshot = unique_out("unfin_quiet_snapshot");
    let ready = unique_out("unfin_quiet_ready");

    let mut pub_active = publisher(&mgr, &topic_active, 256);
    let _pub_quiet = publisher(&mgr, &topic_quiet, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![
            TapSpec::attach(&topic_active),
            TapSpec::attach(&topic_quiet),
        ],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(250);
    // Close a durable chunk per message so active frames hit disk immediately
    // while the bag is still unfinalized.
    cfg.chunk_max_bytes = 1;

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    settle();

    let mut active_frames = Vec::new();
    for seq in 0..3u32 {
        let frame = build_frame(
            UInt32::SCHEMA_HASH,
            seq,
            1_000 + u64::from(seq) * 100,
            &seq.to_le_bytes(),
        );
        pub_active.publish_raw(&frame).expect("publish active");
        active_frames.push(frame);
    }

    // Wait until the unfinalized bag on disk contains all 3 durable active frames.
    let deadline = std::time::Instant::now() + LIVENESS_CEILING;
    let mut durable = false;
    while std::time::Instant::now() < deadline {
        if std::fs::copy(&out, &snapshot).is_ok() {
            if let Ok(reader) = BagReader::open(&snapshot) {
                if let Ok((msgs, completeness)) = reader.recover_messages() {
                    let count = msgs.iter().filter(|m| m.topic == topic_active).count();
                    if !completeness.is_finalized() && count == active_frames.len() {
                        durable = true;
                        break;
                    }
                }
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(
        durable,
        "active frames never became durable in the unfinalized bag before timeout"
    );

    // Inspect the unfinalized snapshot (simulating SIGKILL before finalize).
    let unfin_reader = BagReader::open(&snapshot).expect("open unfinalized snapshot");
    let (unfin_msgs, completeness) = unfin_reader
        .recover_messages()
        .expect("recover unfinalized messages");
    assert!(
        !completeness.is_finalized(),
        "snapshot must be unfinalized (mid-run crash state)"
    );
    let recovered_active: Vec<Vec<u8>> = unfin_msgs
        .into_iter()
        .filter(|m| m.topic == topic_active)
        .map(|m| m.data)
        .collect();
    assert_eq!(recovered_active, active_frames);

    // Scan raw MCAP records directly (ignoring end magic on an unfinalized
    // file) to inspect every Channel + Schema record written so far.
    let unfin_bytes = std::fs::read(&snapshot).expect("read unfinalized snapshot");
    let linear = mcap::read::LinearReader::new_with_options(
        &unfin_bytes,
        mcap::read::Options::IgnoreEndMagic.into(),
    )
    .expect("linear reader over unfinalized bag");
    let mut schemas = std::collections::BTreeMap::<u16, String>::new();
    let mut unfin_channels = Vec::<(String, String)>::new();
    for rec in linear {
        match rec {
            Ok(mcap::records::Record::Schema { header, .. }) => {
                schemas.insert(header.id, header.name);
            }
            Ok(mcap::records::Record::Channel(ch)) => {
                let schema_name = schemas.get(&ch.schema_id).cloned().unwrap_or_default();
                unfin_channels.push((ch.topic, schema_name));
            }
            Ok(_) => {}
            Err(_) => break,
        }
    }
    let active_chan = unfin_channels
        .iter()
        .find(|(t, _)| t == &topic_active)
        .expect("active channel present in unfinalized bag");
    assert_eq!(active_chan.1, "std_msgs/UInt32");
    assert!(
        unfin_channels.iter().all(|(t, _)| t != &topic_quiet),
        "quiet topic must NOT have a premature hash-0 placeholder channel before finalize; \
         got channels: {unfin_channels:?}"
    );

    // Shut down cleanly so the worker thread exits, then verify finalize
    // registers the still-silent topic as an empty channel.
    shutdown.store(true, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("bagd thread join")
        .expect("run_bagd Ok");
    assert_eq!(summary.messages, active_frames.len() as u64);
    assert_eq!(summary.dropped_unwritten, 0);

    let final_reader = BagReader::open(&out).expect("open finalized bag");
    assert!(
        final_reader
            .channels()
            .expect("finalized channels")
            .iter()
            .any(|c| c.topic == topic_quiet),
        "quiet topic should be registered as empty only at finalize"
    );

    cleanup(&snapshot);
    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

// ============================================================================
// 6. Duplicate silent topic is rejected before opening or truncating the
//    destination bag file.
// ============================================================================

#[test]
fn duplicate_quiet_topic_rejected_without_overwriting_existing_file() {
    let mgr = make_manager(16);
    let topic_dup = unique_topic("dup_quiet");
    let out = unique_out("dup_quiet");
    let ready = unique_out("dup_quiet_ready");

    let _pub_dup = publisher(&mgr, &topic_dup, 256);

    // Pre-populate the destination with sentinel bytes to prove it is never
    // opened or truncated when duplicate quiet topics are configured.
    let sentinel = b"existing-bag-sentinel-bytes";
    std::fs::write(&out, sentinel).expect("write sentinel");

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_dup), TapSpec::attach(&topic_dup)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(150);

    let err = run_bagd(mgr.clone(), cfg, shutdown).expect_err("duplicate quiet topic must fail");
    assert!(
        matches!(
            err,
            BagdError::Bag(cerulion_bag::BagError::DuplicateTopic { ref topic })
                if topic == &topic_dup
        ),
        "expected DuplicateTopic({topic_dup}), got {err:?}"
    );
    assert_eq!(
        std::fs::read(&out).expect("read sentinel"),
        sentinel,
        "destination file must not be overwritten or truncated on duplicate quiet topic"
    );

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

// ============================================================================
// 7. Real SIGKILL subprocess tests + late custom type + rotation single-copy
//    catalog + duplicate publishing topic sha256 preservation.
// ============================================================================

// The layout hashes of the two definitions in `custom_two_type_catalog`. The
// recorder drops a binding that its definition does not reproduce.
const EARLY_CUSTOM_HASH: u64 = 0x154D_3CC0_F294_D65E;
const LATE_CUSTOM_HASH: u64 = 0x4F95_245F_DFD5_4C61;

#[test]
fn the_custom_catalog_binds_each_definition_to_its_own_hash() {
    for (name, text, hash) in [
        (
            "EarlySensor",
            "uint32 seq\nfloat32 val\n",
            EARLY_CUSTOM_HASH,
        ),
        (
            "LateSensor",
            "int64 stamp\nfloat64 reading\n",
            LATE_CUSTOM_HASH,
        ),
    ] {
        let schema = cerulion_core::codegen::parse_rosmsg(text, name, Some("acme")).unwrap();
        assert_eq!(schema.schema_hash(), hash, "{name}");
    }
}

fn custom_two_type_catalog() -> BagSchemaCatalog {
    use cerulion_core::{SchemaDoc, SchemaEncoding, SchemaHashName};
    BagSchemaCatalog::new(
        vec![
            SchemaDoc {
                qualified: "acme/EarlySensor".into(),
                encoding: SchemaEncoding::Msg,
                text: "uint32 seq\nfloat32 val\n".into(),
                deps: vec![],
            },
            SchemaDoc {
                qualified: "acme/LateSensor".into(),
                encoding: SchemaEncoding::Msg,
                text: "int64 stamp\nfloat64 reading\n".into(),
                deps: vec![],
            },
        ],
        vec![
            SchemaHashName {
                schema_hash: EARLY_CUSTOM_HASH,
                qualified: "acme/EarlySensor".into(),
            },
            SchemaHashName {
                schema_hash: LATE_CUSTOM_HASH,
                qualified: "acme/LateSensor".into(),
            },
        ],
    )
}

/// Child-process entry point for the real SIGKILL subprocess tests below.
/// Never runs as part of the normal suite (`#[ignore]`); spawned by parent
/// tests via `std::env::current_exe()`.
#[test]
#[ignore]
fn sigkill_recorder_subprocess_entry() {
    let Ok(iox2_json) = std::env::var("BAGD_SIGKILL_IOX2_JSON") else {
        return;
    };
    let out = std::path::PathBuf::from(std::env::var("BAGD_SIGKILL_OUT").expect("OUT"));
    let ready = std::path::PathBuf::from(std::env::var("BAGD_SIGKILL_READY").expect("READY"));
    let topics_raw = std::env::var("BAGD_SIGKILL_TOPICS").expect("TOPICS");
    let cat_path = std::env::var("BAGD_SIGKILL_CATALOG_PATH").expect("CATALOG_PATH");
    let schema_wait_ms: u64 = std::env::var("BAGD_SIGKILL_SCHEMA_WAIT_MS")
        .expect("SCHEMA_WAIT_MS")
        .parse()
        .expect("u64 schema_wait_ms");

    let config = cerulion_core::TransportConfig {
        node_name: "cerulion_bagd_sigkill_child".into(),
        clock: Arc::new(cerulion_core::VirtualClock::new()),
        subscriber_buffer_size: 16,
        network: None,
    };
    let mgr = TransportManager::init_with_ix_config_json(config, &iox2_json)
        .expect("child init_with_ix_config_json");
    let taps: Vec<TapSpec> = topics_raw
        .split(',')
        .filter(|s| !s.is_empty())
        .map(TapSpec::attach)
        .collect();
    let cat_bytes = std::fs::read(&cat_path).expect("read catalog file");
    let catalog = BagSchemaCatalog::decode(&cat_bytes).expect("decode catalog");

    let mut cfg = test_cfg(out, taps, ready);
    cfg.schema_wait = Duration::from_millis(schema_wait_ms);
    cfg.chunk_max_bytes = 1;
    cfg.schema_catalog = Some(catalog);

    let shutdown = Arc::new(AtomicBool::new(false));
    let _ = run_bagd(mgr, cfg, shutdown);
}

fn spawn_sigkill_child(
    iox2_json: &str,
    out: &std::path::Path,
    ready: &std::path::Path,
    topics: &[&str],
    cat_path: &std::path::Path,
    schema_wait_ms: u64,
) -> std::process::Child {
    std::process::Command::new(std::env::current_exe().expect("current_exe"))
        .args([
            "--exact",
            "sigkill_recorder_subprocess_entry",
            "--ignored",
            "--nocapture",
        ])
        .env("BAGD_SIGKILL_IOX2_JSON", iox2_json)
        .env("BAGD_SIGKILL_OUT", out)
        .env("BAGD_SIGKILL_READY", ready)
        .env("BAGD_SIGKILL_TOPICS", topics.join(","))
        .env("BAGD_SIGKILL_CATALOG_PATH", cat_path)
        .env("BAGD_SIGKILL_SCHEMA_WAIT_MS", schema_wait_ms.to_string())
        .spawn()
        .expect("spawn bagd sigkill child")
}

/// Inspect channels, message counts, and whether a schema catalog carrying
/// `acme/LateSensor` appeared before the first message on `late_topic`.
struct LinearScanReport {
    channels: std::collections::BTreeMap<String, String>,
    msg_counts: std::collections::BTreeMap<String, usize>,
    catalog_precedes_first_late_msg: Option<bool>,
}

fn scan_unfinalized_or_finalized(
    path: &std::path::Path,
    late_topic: Option<&str>,
) -> LinearScanReport {
    let bytes = std::fs::read(path).expect("read bag bytes");
    let linear = mcap::read::LinearReader::new_with_options(
        &bytes,
        mcap::read::Options::IgnoreEndMagic.into(),
    )
    .expect("linear reader");
    let mut schemas = std::collections::BTreeMap::<u16, String>::new();
    let mut channel_id_to_topic = std::collections::BTreeMap::<u16, String>::new();
    let mut channels = std::collections::BTreeMap::<String, String>::new();
    let mut msg_counts = std::collections::BTreeMap::<String, usize>::new();
    let mut saw_late_catalog = false;
    let mut catalog_precedes_first_late_msg = None;

    for rec in linear {
        match rec {
            Ok(mcap::records::Record::Schema { header, .. }) => {
                schemas.insert(header.id, header.name);
            }
            Ok(mcap::records::Record::Channel(ch)) => {
                let sname = schemas.get(&ch.schema_id).cloned().unwrap_or_default();
                channel_id_to_topic.insert(ch.id, ch.topic.clone());
                channels.insert(ch.topic, sname);
            }
            Ok(mcap::records::Record::Attachment { header, data, .. }) => {
                if header.name == cerulion_bag::SCHEMA_DOCS_ATTACHMENT {
                    if let Ok(cat) = BagSchemaCatalog::decode(&data) {
                        if cat.docs.iter().any(|d| d.qualified == "acme/LateSensor") {
                            saw_late_catalog = true;
                        }
                    }
                }
            }
            Ok(mcap::records::Record::Message { header, .. }) => {
                if let Some(topic) = channel_id_to_topic.get(&header.channel_id) {
                    *msg_counts.entry(topic.clone()).or_insert(0) += 1;
                    if late_topic == Some(topic.as_str())
                        && catalog_precedes_first_late_msg.is_none()
                    {
                        catalog_precedes_first_late_msg = Some(saw_late_catalog);
                    }
                }
            }
            Ok(mcap::records::Record::Chunk { data, .. }) => {
                let mut pos = 0usize;
                while pos + 9 <= data.len() {
                    let opcode = data[pos];
                    let len =
                        u64::from_le_bytes(data[pos + 1..pos + 9].try_into().unwrap()) as usize;
                    let body_start = pos + 9;
                    let Some(body_end) = body_start.checked_add(len) else {
                        break;
                    };
                    if body_end > data.len() {
                        break;
                    }
                    pos = body_end;
                    if let Ok(mcap::records::Record::Message { header, .. }) =
                        mcap::parse_record(opcode, &data[body_start..body_end])
                    {
                        if let Some(topic) = channel_id_to_topic.get(&header.channel_id) {
                            *msg_counts.entry(topic.clone()).or_insert(0) += 1;
                            if late_topic == Some(topic.as_str())
                                && catalog_precedes_first_late_msg.is_none()
                            {
                                catalog_precedes_first_late_msg = Some(saw_late_catalog);
                            }
                        }
                    }
                }
            }
            Ok(_) => {}
            Err(_) => break,
        }
    }
    LinearScanReport {
        channels,
        msg_counts,
        catalog_precedes_first_late_msg,
    }
}

#[test]
fn sigkill_busy_custom_and_late_custom_after_both_sent() {
    use std::os::unix::process::ExitStatusExt;

    let (mgr, iox2_json) = make_manager_with_json(16);
    let topic_busy = unique_topic("sigkill_both_busy");
    let topic_late = unique_topic("sigkill_both_late");
    let out = unique_out("sigkill_both");
    let ready = unique_out("sigkill_both_ready");
    let cat_path = unique_out("sigkill_both_cat");
    std::fs::write(&cat_path, custom_two_type_catalog().encode().unwrap()).unwrap();

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let mut pub_late = publisher(&mgr, &topic_late, 256);

    let mut child = spawn_sigkill_child(
        &iox2_json,
        &out,
        &ready,
        &[&topic_busy, &topic_late],
        &cat_path,
        250,
    );
    assert!(wait_for_file(&ready, LIVENESS_CEILING), "ready file");
    settle();

    // Publish busy frames and wait until bag is created + busy frames are on disk.
    for seq in 0..3u32 {
        let f = build_frame(
            EARLY_CUSTOM_HASH,
            seq,
            1_000 + u64::from(seq) * 100,
            &[1; 8],
        );
        pub_busy.publish_raw(&f).unwrap();
    }
    assert!(
        wait_for_topic_frames(&out, &topic_busy, 3, LIVENESS_CEILING),
        "busy frames did not flush before late topic"
    );

    // Now the late custom topic speaks for the first time.
    for seq in 0..2u32 {
        let f = build_frame(
            LATE_CUSTOM_HASH,
            seq,
            5_000 + u64::from(seq) * 100,
            &[2; 16],
        );
        pub_late.publish_raw(&f).unwrap();
    }
    assert!(
        wait_for_topic_frames(&out, &topic_late, 2, LIVENESS_CEILING),
        "late frames did not flush before SIGKILL"
    );

    // Hard SIGKILL the recorder child process.
    child.kill().expect("SIGKILL child");
    let status = child.wait().expect("reap child");
    assert_eq!(status.signal(), Some(9), "child must die from SIGKILL");

    let reader = BagReader::open(&out).expect("open SIGKILL bag");
    let (_, completeness) = reader.recover_messages().expect("recover messages");
    assert!(
        !completeness.is_finalized(),
        "SIGKILL bag must be unfinalized"
    );

    let cat = reader
        .schema_catalog()
        .expect("SIGKILL bag must carry merged early + late schema catalog");
    assert_eq!(
        cat.name_for_hash(EARLY_CUSTOM_HASH),
        Some("acme/EarlySensor")
    );
    assert_eq!(cat.name_for_hash(LATE_CUSTOM_HASH), Some("acme/LateSensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/EarlySensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/LateSensor"));

    let scan = scan_unfinalized_or_finalized(&out, Some(&topic_late));
    assert_eq!(
        scan.channels.get(&topic_busy).map(String::as_str),
        Some("acme/EarlySensor")
    );
    assert_eq!(
        scan.channels.get(&topic_late).map(String::as_str),
        Some("acme/LateSensor")
    );
    assert_eq!(scan.msg_counts.get(&topic_busy).copied().unwrap_or(0), 3);
    assert_eq!(scan.msg_counts.get(&topic_late).copied().unwrap_or(0), 2);
    assert_eq!(
        scan.catalog_precedes_first_late_msg,
        Some(true),
        "fuller schema catalog must precede late topic's first message on disk"
    );

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
    let _ = std::fs::remove_file(&cat_path);
}

#[test]
fn sigkill_busy_custom_and_late_topic_before_late_sends() {
    use std::os::unix::process::ExitStatusExt;

    let (mgr, iox2_json) = make_manager_with_json(16);
    let topic_busy = unique_topic("sigkill_before_busy");
    let topic_late = unique_topic("sigkill_before_late");
    let out = unique_out("sigkill_before");
    let ready = unique_out("sigkill_before_ready");
    let cat_path = unique_out("sigkill_before_cat");
    std::fs::write(&cat_path, custom_two_type_catalog().encode().unwrap()).unwrap();

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let _pub_late = publisher(&mgr, &topic_late, 256);

    let mut child = spawn_sigkill_child(
        &iox2_json,
        &out,
        &ready,
        &[&topic_busy, &topic_late],
        &cat_path,
        250,
    );
    assert!(wait_for_file(&ready, LIVENESS_CEILING), "ready file");
    settle();

    for seq in 0..3u32 {
        let f = build_frame(
            EARLY_CUSTOM_HASH,
            seq,
            1_000 + u64::from(seq) * 100,
            &[3; 8],
        );
        pub_busy.publish_raw(&f).unwrap();
    }
    assert!(
        wait_for_topic_frames(&out, &topic_busy, 3, LIVENESS_CEILING),
        "busy frames did not flush before SIGKILL"
    );

    child.kill().expect("SIGKILL child");
    let status = child.wait().expect("reap child");
    assert_eq!(status.signal(), Some(9), "child must die from SIGKILL");

    let reader = BagReader::open(&out).expect("open SIGKILL bag");
    let (_, completeness) = reader.recover_messages().expect("recover messages");
    assert!(
        !completeness.is_finalized(),
        "SIGKILL bag must be unfinalized"
    );

    // Busy custom type definition MUST already be in __cerulion/schemas.json
    // even though the quiet topic never spoke and finalize never ran.
    let cat = reader
        .schema_catalog()
        .expect("SIGKILL bag must already carry busy custom type schema catalog");
    assert_eq!(
        cat.name_for_hash(EARLY_CUSTOM_HASH),
        Some("acme/EarlySensor")
    );
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/EarlySensor"));

    let scan = scan_unfinalized_or_finalized(&out, None);
    assert_eq!(
        scan.channels.get(&topic_busy).map(String::as_str),
        Some("acme/EarlySensor")
    );
    assert_eq!(scan.msg_counts.get(&topic_busy).copied().unwrap_or(0), 3);
    assert!(
        !scan.channels.contains_key(&topic_late),
        "SIGKILL bag must not list a quiet topic that never sent: {:?}",
        scan.channels
    );

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
    let _ = std::fs::remove_file(&cat_path);
}

#[test]
fn sigkill_both_busy_custom_topics_killed_partway() {
    use std::os::unix::process::ExitStatusExt;

    let (mgr, iox2_json) = make_manager_with_json(16);
    let topic_a = unique_topic("sigkill_partway_a");
    let topic_b = unique_topic("sigkill_partway_b");
    let out = unique_out("sigkill_partway");
    let ready = unique_out("sigkill_partway_ready");
    let cat_path = unique_out("sigkill_partway_cat");
    std::fs::write(&cat_path, custom_two_type_catalog().encode().unwrap()).unwrap();

    let mut pub_a = publisher(&mgr, &topic_a, 256);
    let mut pub_b = publisher(&mgr, &topic_b, 256);

    let mut child = spawn_sigkill_child(
        &iox2_json,
        &out,
        &ready,
        &[&topic_a, &topic_b],
        &cat_path,
        250,
    );
    assert!(wait_for_file(&ready, LIVENESS_CEILING), "ready file");
    settle();

    for seq in 0..4u32 {
        let fa = build_frame(
            EARLY_CUSTOM_HASH,
            seq,
            1_000 + u64::from(seq) * 100,
            &[4; 8],
        );
        let fb = build_frame(
            LATE_CUSTOM_HASH,
            seq,
            1_050 + u64::from(seq) * 100,
            &[5; 16],
        );
        pub_a.publish_raw(&fa).unwrap();
        pub_b.publish_raw(&fb).unwrap();
    }
    assert!(wait_for_topic_frames(&out, &topic_a, 4, LIVENESS_CEILING));
    assert!(wait_for_topic_frames(&out, &topic_b, 4, LIVENESS_CEILING));

    child.kill().expect("SIGKILL child");
    let status = child.wait().expect("reap child");
    assert_eq!(status.signal(), Some(9), "child must die from SIGKILL");

    let reader = BagReader::open(&out).expect("open SIGKILL bag");
    let (_, completeness) = reader.recover_messages().expect("recover messages");
    assert!(!completeness.is_finalized());

    let cat = reader
        .schema_catalog()
        .expect("SIGKILL bag must carry both custom definitions");
    assert_eq!(
        cat.name_for_hash(EARLY_CUSTOM_HASH),
        Some("acme/EarlySensor")
    );
    assert_eq!(cat.name_for_hash(LATE_CUSTOM_HASH), Some("acme/LateSensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/EarlySensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/LateSensor"));

    let scan = scan_unfinalized_or_finalized(&out, None);
    assert_eq!(
        scan.channels.get(&topic_a).map(String::as_str),
        Some("acme/EarlySensor")
    );
    assert_eq!(
        scan.channels.get(&topic_b).map(String::as_str),
        Some("acme/LateSensor")
    );
    assert_eq!(scan.msg_counts.get(&topic_a).copied().unwrap_or(0), 4);
    assert_eq!(scan.msg_counts.get(&topic_b).copied().unwrap_or(0), 4);

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
    let _ = std::fs::remove_file(&cat_path);
}

#[test]
fn late_custom_type_on_normally_closed_bag_writes_definition_before_first_message() {
    let mgr = make_manager(16);
    let topic_busy = unique_topic("late_custom_busy");
    let topic_late = unique_topic("late_custom_late");
    let out = unique_out("late_custom_closed");
    let ready = unique_out("late_custom_closed_ready");

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let mut pub_late = publisher(&mgr, &topic_late, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_busy), TapSpec::attach(&topic_late)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(250);
    cfg.chunk_max_bytes = 1;
    cfg.schema_catalog = Some(custom_two_type_catalog());

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(wait_for_file(&ready, LIVENESS_CEILING));
    settle();

    let f0 = build_frame(EARLY_CUSTOM_HASH, 0, 1_000, &[1; 8]);
    pub_busy.publish_raw(&f0).unwrap();
    assert!(wait_for_topic_frames(
        &out,
        &topic_busy,
        1,
        LIVENESS_CEILING
    ));

    let f1 = build_frame(LATE_CUSTOM_HASH, 0, 5_000, &[2; 16]);
    pub_late.publish_raw(&f1).unwrap();
    assert!(wait_for_topic_frames(
        &out,
        &topic_late,
        1,
        LIVENESS_CEILING
    ));

    shutdown.store(true, Ordering::Relaxed);
    let summary = handle.join().unwrap().unwrap();
    assert_eq!(summary.messages, 2);

    let reader = BagReader::open(&out).unwrap();
    let cat = reader
        .schema_catalog()
        .expect("closed bag must carry merged early + late custom catalog");
    assert_eq!(
        cat.name_for_hash(EARLY_CUSTOM_HASH),
        Some("acme/EarlySensor")
    );
    assert_eq!(cat.name_for_hash(LATE_CUSTOM_HASH), Some("acme/LateSensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/EarlySensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/LateSensor"));

    let scan = scan_unfinalized_or_finalized(&out, Some(&topic_late));
    assert_eq!(
        scan.catalog_precedes_first_late_msg,
        Some(true),
        "fuller schema catalog must precede late topic's first message in finalized bag"
    );

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

#[test]
fn rotation_keeps_early_and_late_catalog_definitions_in_single_copy_on_rotated_file() {
    let mgr = make_manager(32);
    let topic_busy = unique_topic("rot_cat_busy");
    let topic_late = unique_topic("rot_cat_late");
    let out = unique_out("rot_cat");
    let ready = unique_out("rot_cat_ready");

    let mut pub_busy = publisher(&mgr, &topic_busy, 4096);
    let mut pub_late = publisher(&mgr, &topic_late, 4096);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_busy), TapSpec::attach(&topic_late)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(250);
    cfg.chunk_max_bytes = 1;
    // Small size cap so publishing after late registration triggers rotation.
    cfg.size_cap_bytes = Some(4096);
    cfg.schema_catalog = Some(custom_two_type_catalog());

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(wait_for_file(&ready, LIVENESS_CEILING));
    settle();

    // Early frame opens file 0 with only the busy topic's schema.
    let f0 = build_frame(EARLY_CUSTOM_HASH, 0, 1_000, &[0xAA; 64]);
    pub_busy.publish_raw(&f0).unwrap();
    assert!(wait_for_topic_frames(
        &out,
        &topic_busy,
        1,
        LIVENESS_CEILING
    ));

    // Late topic registers and appends the fuller catalog on file 0.
    let f_late = build_frame(LATE_CUSTOM_HASH, 0, 2_000, &[0xBB; 64]);
    pub_late.publish_raw(&f_late).unwrap();
    assert!(wait_for_topic_frames(
        &out,
        &topic_late,
        1,
        LIVENESS_CEILING
    ));

    // Push enough payload to force rotation into file 1.
    for seq in 1..20u32 {
        let f = build_frame(
            EARLY_CUSTOM_HASH,
            seq,
            3_000 + u64::from(seq) * 100,
            &[0xCC; 512],
        );
        pub_busy.publish_raw(&f).unwrap();
    }
    std::thread::sleep(Duration::from_millis(150));

    shutdown.store(true, Ordering::Relaxed);
    let summary = handle.join().unwrap().unwrap();
    assert!(
        summary.bag_paths.len() >= 2,
        "expected rotation into >= 2 files, got {:?}",
        summary.bag_paths
    );

    // The rotated file (file 1) must have ONE cumulative catalog copy holding
    // BOTH early and late definitions.
    let rotated_reader = BagReader::open(&summary.bag_paths[1]).unwrap();
    let catalog_copies: Vec<_> = rotated_reader
        .attachments()
        .unwrap()
        .into_iter()
        .filter(|a| a.name == cerulion_bag::SCHEMA_DOCS_ATTACHMENT)
        .collect();
    assert_eq!(
        catalog_copies.len(),
        1,
        "rotated file must start with exactly ONE cumulative catalog copy, got {}",
        catalog_copies.len()
    );
    let cat = rotated_reader
        .schema_catalog()
        .expect("rotated file must carry merged schema catalog");
    assert_eq!(
        cat.name_for_hash(EARLY_CUSTOM_HASH),
        Some("acme/EarlySensor")
    );
    assert_eq!(cat.name_for_hash(LATE_CUSTOM_HASH), Some("acme/LateSensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/EarlySensor"));
    assert!(cat.docs.iter().any(|d| d.qualified == "acme/LateSensor"));

    for p in &summary.bag_paths {
        cleanup(p);
    }
    let _ = std::fs::remove_file(&ready);
}

/// Minimal FIPS 180-4 SHA-256 for asserting an existing destination file is
/// untouched without adding a dev-dependency.
fn sha256(data: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut msg = data.to_vec();
    let bit_len = (data.len() as u64) * 8;
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());
    for chunk in msg.as_chunks::<64>().0 {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(chunk[i * 4..i * 4 + 4].try_into().unwrap());
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        for (slot, delta) in h.iter_mut().zip([a, b, c, d, e, f, g, hh]) {
            *slot = slot.wrapping_add(delta);
        }
    }
    let mut out = [0u8; 32];
    for (i, word) in h.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes());
    }
    out
}

#[test]
fn duplicate_publishing_topic_rejected_without_touching_existing_file() {
    let mgr = make_manager(16);
    let topic_dup = unique_topic("dup_publishing");
    let out = unique_out("dup_publishing");
    let ready = unique_out("dup_publishing_ready");

    let mut pub_dup = publisher(&mgr, &topic_dup, 256);

    let sentinel = b"existing-bag-file-must-stay-byte-identical-on-duplicate-topic";
    std::fs::write(&out, sentinel).expect("write sentinel");
    let hash_before = sha256(&std::fs::read(&out).expect("read sentinel before"));

    let stop_pub = Arc::new(AtomicBool::new(false));
    let stop_pub_bg = stop_pub.clone();
    let pub_thread = std::thread::spawn(move || {
        let mut seq = 0u32;
        while !stop_pub_bg.load(Ordering::Relaxed) {
            let f = build_frame(
                UInt32::SCHEMA_HASH,
                seq,
                1_000 + u64::from(seq),
                &seq.to_le_bytes(),
            );
            let _ = pub_dup.publish_raw(&f);
            seq = seq.wrapping_add(1);
            std::thread::sleep(Duration::from_millis(5));
        }
    });

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_dup), TapSpec::attach(&topic_dup)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(250);

    let err = run_bagd(mgr.clone(), cfg, shutdown).expect_err("duplicate topic must fail");
    stop_pub.store(true, Ordering::Relaxed);
    pub_thread.join().expect("publisher thread join");

    assert!(
        matches!(
            err,
            BagdError::Bag(cerulion_bag::BagError::DuplicateTopic { ref topic })
                if topic == &topic_dup
        ),
        "expected DuplicateTopic({topic_dup}), got {err:?}"
    );
    let hash_after = sha256(&std::fs::read(&out).expect("read sentinel after"));
    assert_eq!(
        hash_before, hash_after,
        "existing destination file sha256 must not change on duplicate publishing topic"
    );

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

#[test]
fn deferred_tap_waits_for_valid_header_after_headerless_frame() {
    let mgr = make_manager(16);
    let topic_busy = unique_topic("hdrless_busy");
    let topic_quiet = unique_topic("hdrless_late");
    let out = unique_out("hdrless_late");
    let ready = unique_out("hdrless_late_ready");

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let mut pub_quiet = publisher(&mgr, &topic_quiet, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_busy), TapSpec::attach(&topic_quiet)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(150);
    cfg.chunk_max_bytes = 1;

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    settle();

    let busy0 = build_frame(UInt32::SCHEMA_HASH, 0, 1_000, &1u32.to_le_bytes());
    pub_busy.publish_raw(&busy0).expect("publish busy0");
    assert!(
        wait_for_file(&out, LIVENESS_CEILING),
        "bag file should be created after schema_wait while quiet tap is silent"
    );
    assert!(
        wait_for_topic_frames(&out, &topic_busy, 1, LIVENESS_CEILING),
        "busy0 never reached disk"
    );

    // First frame on the deferred tap has no valid WireHeader.
    let bad_frame = b"short";
    pub_quiet
        .publish_raw(bad_frame)
        .expect("publish headerless");
    // Force a full drain + flush cycle via the busy topic.
    let busy1 = build_frame(UInt32::SCHEMA_HASH, 1, 1_500, &2u32.to_le_bytes());
    pub_busy.publish_raw(&busy1).expect("publish busy1");
    assert!(
        wait_for_topic_frames(&out, &topic_busy, 2, LIVENESS_CEILING),
        "busy1 never reached disk"
    );

    // Now publish a valid frame; deferred registration must use its real schema.
    let valid_frame = build_frame(UInt32::SCHEMA_HASH, 0, 2_000, &42u32.to_le_bytes());
    pub_quiet.publish_raw(&valid_frame).expect("publish valid");
    assert!(
        wait_for_topic_frames(&out, &topic_quiet, 2, LIVENESS_CEILING),
        "quiet tap frames never reached disk"
    );

    shutdown.store(true, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("bagd thread join")
        .expect("bagd clean exit");
    assert_eq!(summary.messages, 4, "2 busy + 2 quiet frames recorded");

    let reader = BagReader::open(&out).expect("open bag");
    let quiet_chan = reader
        .channels()
        .expect("channels")
        .into_iter()
        .find(|c| c.topic == topic_quiet)
        .expect("quiet channel present");
    let desc = quiet_chan.descriptor.expect("cerulion descriptor");
    assert_eq!(
        desc.schema_hash,
        UInt32::SCHEMA_HASH,
        "deferred channel must use the real schema_hash after a headerless first frame"
    );
    assert_ne!(
        quiet_chan.schema_name, "unknown",
        "deferred channel must resolve the real schema name"
    );
    let msgs = data_msgs_for(&reader, &topic_quiet);
    assert_eq!(msgs.len(), 2, "both headerless and valid frames preserved");
    assert_eq!(msgs[0].data.as_slice(), bad_frame);
    assert_eq!(msgs[1].data.as_slice(), valid_frame.as_slice());

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

#[test]
fn headerless_only_deferred_tap_does_not_block_shutdown() {
    let mgr = make_manager(16);
    let topic_busy = unique_topic("hdronly_busy");
    let topic_quiet = unique_topic("hdronly_late");
    let out = unique_out("hdronly");
    let ready = unique_out("hdronly_ready");

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let mut pub_quiet = publisher(&mgr, &topic_quiet, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_busy), TapSpec::attach(&topic_quiet)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(150);
    cfg.chunk_max_bytes = 1;

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());
    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    settle();

    let busy0 = build_frame(UInt32::SCHEMA_HASH, 0, 1_000, &1u32.to_le_bytes());
    pub_busy.publish_raw(&busy0).expect("publish busy0");
    assert!(
        wait_for_topic_frames(&out, &topic_busy, 1, LIVENESS_CEILING),
        "busy0 never reached disk"
    );

    pub_quiet.publish_raw(b"short").expect("publish headerless");
    let busy1 = build_frame(UInt32::SCHEMA_HASH, 1, 1_500, &2u32.to_le_bytes());
    pub_busy.publish_raw(&busy1).expect("publish busy1");
    assert!(
        wait_for_topic_frames(&out, &topic_busy, 2, LIVENESS_CEILING),
        "busy1 never reached disk"
    );

    shutdown.store(true, Ordering::Relaxed);
    let deadline = std::time::Instant::now() + LIVENESS_CEILING;
    while !handle.is_finished() && std::time::Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(20));
    }
    let finished = handle.is_finished();
    assert!(
        finished,
        "recorder did not finish shutdown after a headerless-only deferred tap"
    );
    let summary = handle.join().expect("join").expect("clean exit");
    assert_eq!(summary.messages, 3, "2 busy + 1 headerless frame recorded");
    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

#[test]
fn reserved_silent_topic_rejected_without_touching_existing_file() {
    let mgr = make_manager(16);
    let out = unique_out("reserved_silent");
    let ready = unique_out("reserved_silent_ready");
    let reserved = "__cerulion/probe".to_string();
    let _pub_reserved = publisher(&mgr, &reserved, 256);

    let sentinel = b"existing-bag-sentinel-bytes";
    std::fs::write(&out, sentinel).expect("write sentinel");

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(out.clone(), vec![TapSpec::attach(&reserved)], ready.clone());
    cfg.schema_wait = Duration::from_millis(150);

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let deadline = std::time::Instant::now() + Duration::from_secs(3);
    while !handle.is_finished() && std::time::Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(20));
    }
    let finished_early = handle.is_finished();
    shutdown.store(true, Ordering::Relaxed);
    let deadline = std::time::Instant::now() + LIVENESS_CEILING;
    while !handle.is_finished() && std::time::Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(20));
    }
    let result = handle.join().expect("join");
    let after = std::fs::read(&out).expect("read destination");
    println!(
        "finished_early={finished_early} result={result:?} unchanged={}",
        after == sentinel
    );
    assert!(
        matches!(result, Err(BagdError::Bag(cerulion_bag::BagError::ReservedTopicPrefix { ref topic })) if topic == &reserved),
        "expected ReservedTopicPrefix({reserved}), got {result:?}"
    );
    assert_eq!(after, sentinel, "destination untouched");
    cleanup(&out);
    let _ = std::fs::remove_file(&ready);
}

#[test]
fn deferred_tap_learns_real_schema_after_headerless_flood_past_staging_cap() {
    // The quiet tap's receive queue is deeper than the whole flood, so no
    // published frame can be lost in the queue whatever the scheduling. Every
    // headerless frame is then either staged (at most the 4 MiB staging cap)
    // or dropped past the cap and counted in frames_lost, so the accounting
    // identity below holds on any schedule.
    const HEADERLESS_SENT: usize = 560_000;
    let mgr = make_manager(HEADERLESS_SENT + 4096);
    let topic_busy = unique_topic("hdrflood_busy");
    let topic_quiet = unique_topic("hdrflood_quiet");
    let out = unique_out("hdrflood");
    let ready = unique_out("hdrflood_ready");

    let mut pub_busy = publisher(&mgr, &topic_busy, 256);
    let mut pub_quiet = publisher(&mgr, &topic_quiet, 256);

    let shutdown = Arc::new(AtomicBool::new(false));
    let mut cfg = test_cfg(
        out.clone(),
        vec![TapSpec::attach(&topic_busy), TapSpec::attach(&topic_quiet)],
        ready.clone(),
    );
    cfg.schema_wait = Duration::from_millis(150);

    let handle = spawn_bagd(mgr.clone(), cfg, shutdown.clone());
    let _stop = ShutdownOnDrop(shutdown.clone());

    assert!(
        wait_for_file(&ready, LIVENESS_CEILING),
        "ready-file never appeared"
    );
    settle();

    let busy0 = build_frame(UInt32::SCHEMA_HASH, 0, 1_000, &1u32.to_le_bytes());
    pub_busy.publish_raw(&busy0).expect("publish busy0");
    assert!(
        wait_for_file(&out, LIVENESS_CEILING),
        "bag file should be created after schema_wait while quiet tap is silent"
    );

    // Flood 560,000 8-byte headerless frames (> 4 MiB staging cap of 524,288 frames),
    // then 3 valid std_msgs/UInt32 frames, then normal stop.
    let bad_frame = [0xAAu8; 8];
    for _ in 0..HEADERLESS_SENT {
        pub_quiet
            .publish_raw(&bad_frame)
            .expect("publish headerless");
    }
    let valid_frames: Vec<Vec<u8>> = (0u32..3)
        .map(|i| {
            build_frame(
                UInt32::SCHEMA_HASH,
                i,
                2_000 + u64::from(i),
                &(100 + i).to_le_bytes(),
            )
        })
        .collect();
    for vf in &valid_frames {
        pub_quiet.publish_raw(vf).expect("publish valid");
    }

    shutdown.store(true, Ordering::Relaxed);
    let summary = handle
        .join()
        .expect("bagd thread join")
        .expect("bagd clean exit");

    let reader = BagReader::open(&out).expect("open bag");
    let quiet_chan = reader
        .channels()
        .expect("channels")
        .into_iter()
        .find(|c| c.topic == topic_quiet)
        .expect("quiet channel present");
    let desc = quiet_chan.descriptor.expect("cerulion descriptor");
    let msgs = data_msgs_for(&reader, &topic_quiet);
    let valid_recorded: Vec<&[u8]> = msgs
        .iter()
        .filter(|m| WireHeader::read_from_buf(&m.data).is_some())
        .map(|m| m.data.as_slice())
        .collect();
    let headerless_recorded = msgs
        .iter()
        .filter(|m| WireHeader::read_from_buf(&m.data).is_none())
        .count();
    let topic_health = summary
        .record_health
        .topics
        .get(&topic_quiet)
        .expect("quiet topic health row");

    eprintln!(
        "PROBE_RESULT schema_name={} desc_hash=0x{:016X} quiet_msgs={} headerless_recorded={} valid_recorded={} summary_frames_lost={} topic_frames_lost={} dropped_unwritten={}",
        quiet_chan.schema_name,
        desc.schema_hash,
        msgs.len(),
        headerless_recorded,
        valid_recorded.len(),
        summary.frames_lost,
        topic_health.frames_lost,
        summary.dropped_unwritten,
    );

    cleanup(&out);
    let _ = std::fs::remove_file(&ready);

    assert_eq!(
        desc.schema_hash,
        UInt32::SCHEMA_HASH,
        "deferred channel must carry the real UInt32 schema_hash after headerless flood"
    );
    assert_eq!(
        quiet_chan.schema_name, "std_msgs/UInt32",
        "deferred channel must resolve std_msgs/UInt32"
    );
    assert_eq!(
        valid_recorded.len(),
        3,
        "all 3 valid UInt32 frames must be recorded under the real channel"
    );
    for (got, want) in valid_recorded.iter().zip(valid_frames.iter()) {
        assert_eq!(
            *got,
            want.as_slice(),
            "valid frame payload must match byte-for-byte"
        );
    }
    // Staging holds at most 4 MiB, which is 524,288 headerless 8-byte frames,
    // so the flood must have pushed the tap past the cap.
    assert!(
        headerless_recorded <= 524_288,
        "staged headerless frames must fit the 4 MiB cap, got {headerless_recorded}"
    );
    assert_eq!(
        headerless_recorded as u64 + topic_health.frames_lost,
        HEADERLESS_SENT as u64,
        "every sent headerless frame is either recorded or counted in frames_lost (recorded={headerless_recorded}, frames_lost={})",
        topic_health.frames_lost,
    );
    assert_eq!(
        summary.frames_lost, topic_health.frames_lost,
        "summary frames_lost must equal the quiet topic row"
    );
    assert!(
        topic_health.frames_lost > 0,
        "the flood exceeds the staging cap, so some headerless frames are dropped and counted"
    );
}
