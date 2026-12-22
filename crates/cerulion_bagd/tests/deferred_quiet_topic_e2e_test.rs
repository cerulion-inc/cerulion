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
