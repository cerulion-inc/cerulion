// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion bag play` of a recording made with the schema hash before hash
//! recipe 4, over REAL iceoryx2.
//!
//! Every hash here is a literal. The recorded ones are wire captures taken
//! under the earlier recipe (the 2026-07-27 Jazzy capture of
//! `geometry_msgs/PoseStamped` and `sensor_msgs/Imu`), and the current ones
//! are the values a stock ROS 2 publisher under `rmw_cerulion` puts on the
//! wire now (`LIVE_RMW_MEASURED_HASHES` in `native_ros2_messages`). The bags
//! are hand-built frames; no hash is computed by the code under test and
//! pasted back.
//!
//! Parallel-safe: per-test SHM roots and per-test topic names.

#![cfg(unix)]

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerulion_bag::legacy_fixture::{
    downgrade_bag_to_v1, restamp_bag_with_earlier_hash, restamp_bag_with_earlier_hash_editing,
};
use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
use cerulion_cli_engine::bag_cmd::{self, PlayOptions};
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::WireHeader;

/// `geometry_msgs/PoseStamped`: carries `std_msgs/Header`, so its hash moved.
const POSE_STAMPED_EARLIER: u64 = 0x7bae_8da2_598b_0993;
const POSE_STAMPED_CURRENT: u64 = 0x3fc2_d60f_d831_0b34;
/// `sensor_msgs/Imu`: carries `std_msgs/Header`, so its hash moved.
const IMU_EARLIER: u64 = 0xa993_49e4_f040_ba93;
const IMU_CURRENT: u64 = 0x9601_8018_53cd_9e4a;
/// `geometry_msgs/Pose`: fixed only, the same hash under both recipes.
const POSE_BOTH: u64 = 0x8db0_61f3_f9ba_ff7d;

fn unique() -> u64 {
    static N: AtomicU64 = AtomicU64::new(0);
    (std::process::id() as u64) << 20 | N.fetch_add(1, Ordering::Relaxed)
}

fn manager(tag: &str) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("earlier_{tag}_{}", unique()),
            ..Default::default()
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("init_for_test")
}

/// A wire frame built by hand: 40-byte header then `payload`.
fn frame(hash: u64, seq: u32, stamp_ns: u64, payload: &[u8]) -> Vec<u8> {
    let total = WireHeader::SIZE + payload.len();
    let header = WireHeader {
        schema_hash: hash,
        total_size: total as u32,
        offset_table_offset: 0,
        offset_table_count: 0,
        sequence: seq,
        timestamp_ns: stamp_ns,
        step_tag: cerulion_core::wire::StepTag::UNTAGGED,
    };
    let mut buf = vec![0u8; total];
    header.write_to_buf(&mut buf[..WireHeader::SIZE]);
    buf[WireHeader::SIZE..].copy_from_slice(payload);
    buf
}

/// What a frame is: `(seq, stamp, payload)`.
type Spec = (u32, u64, &'static [u8]);

const SPEC: [Spec; 3] = [
    (7, 1_000_000_000, &[0xDE, 0xAD]),
    (8, 1_010_000_000, &[0xBE, 0xEF, 0x01]),
    (9, 1_020_000_000, &[0x42]),
];

/// Write a current-recipe bag holding `SPEC` on `topic` under `name`.
fn current_bag(dir: &Path, topic: &str, name: &str, current: u64) -> PathBuf {
    let path = dir.join("current.mcap");
    let schema = TopicSchema {
        topic: topic.to_string(),
        schema_name: name.to_string(),
        schema_hash: current,
        wire_fixed_size: 0,
    };
    let mut w = BagWriter::create(&path, BagWriterConfig::default(), &[schema]).expect("create");
    let frames: Vec<Vec<u8>> = SPEC.iter().map(|s| frame(current, s.0, s.1, s.2)).collect();
    w.write_chunk(|scope| {
        for (f, s) in frames.iter().zip(SPEC) {
            scope.write_message(topic, s.0, s.1, s.1, &[&f[..]])?;
        }
        Ok(())
    })
    .expect("chunk");
    w.finalize().expect("finalize");
    path
}

/// [`current_bag`] rewritten as the earlier release wrote it: stamped with
/// `recorded` in its descriptor and in every frame.
fn earlier_bag(dir: &Path, topic: &str, name: &str, current: u64, recorded: u64) -> PathBuf {
    let path = current_bag(dir, topic, name, current);
    let hashes = BTreeMap::from([(topic.to_string(), recorded)]);
    let restamped = restamp_bag_with_earlier_hash(&std::fs::read(&path).unwrap(), &hashes);
    let out = dir.join("earlier.mcap");
    std::fs::write(&out, restamped).unwrap();
    out
}

fn drain(sub: &cerulion_core::CerulionSubscriber) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let _ = sub.try_receive(|msg| {
        let header = msg.header();
        let payload = msg.payload();
        let mut buf = vec![0u8; WireHeader::SIZE + payload.len()];
        header.write_to_buf(&mut buf[..WireHeader::SIZE]);
        buf[WireHeader::SIZE..].copy_from_slice(payload);
        out.push(buf);
    });
    out
}

/// Play `bag` looping and collect at least `want` frames of `topic`. Returns
/// them with the banner and the summary.
fn play_and_collect(
    mgr: &Arc<TransportManager>,
    bag: &Path,
    topic: &str,
    want: usize,
) -> (Vec<Vec<u8>>, String, bag_cmd::PlaySummary) {
    let sub = mgr.create_subscriber(topic).expect("subscriber");
    let running = Arc::new(AtomicBool::new(true));
    let (m, p, flag) = (Arc::clone(mgr), bag.to_path_buf(), Arc::clone(&running));
    let handle = std::thread::spawn(move || {
        let mut banner = Vec::new();
        let r = bag_cmd::bag_play_with_manager(
            &m,
            &p,
            PlayOptions {
                rate: 1.0,
                repeat: true,
                ..Default::default()
            },
            flag,
            &mut banner,
        );
        (r, String::from_utf8_lossy(&banner).into_owned())
    });
    let deadline = Instant::now() + Duration::from_secs(20);
    let mut got = Vec::new();
    while got.len() < want && Instant::now() < deadline {
        got.extend(drain(&sub));
        std::thread::sleep(Duration::from_millis(1));
    }
    got.extend(drain(&sub));
    running.store(false, Ordering::Relaxed);
    let (summary, banner) = handle.join().expect("player thread");
    (got, banner, summary.expect("play"))
}

/// Play `bag` once with no subscriber and return the summary and banner.
fn play_once(mgr: &Arc<TransportManager>, bag: &Path) -> (bag_cmd::PlaySummary, String) {
    let mut banner = Vec::new();
    let summary = bag_cmd::bag_play_with_manager(
        mgr,
        bag,
        PlayOptions::default(),
        Arc::new(AtomicBool::new(true)),
        &mut banner,
    )
    .expect("play");
    (summary, String::from_utf8_lossy(&banner).into_owned())
}

/// The frames a subscriber must see: `SPEC` stamped with `hash`.
fn oracle(hash: u64) -> Vec<Vec<u8>> {
    SPEC.iter().map(|s| frame(hash, s.0, s.1, s.2)).collect()
}

/// Every received frame is one of the oracle frames, and every oracle frame
/// arrived at least once (the loop repeats them).
fn assert_delivers(got: &[Vec<u8>], oracle: &[Vec<u8>]) {
    assert!(!got.is_empty(), "no frame reached the subscriber");
    for f in got {
        assert!(
            oracle.contains(f),
            "a received frame is not an oracle frame: header hash 0x{:016x}",
            u64::from_le_bytes(f[..8].try_into().unwrap())
        );
    }
    for o in oracle {
        assert!(got.contains(o), "an oracle frame never arrived");
    }
}

/// A recording of a type whose hash moved reaches a subscriber with the hash
/// a build computes now, every other byte as recorded.
#[test]
fn an_earlier_recipe_recording_plays_with_the_current_hash() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/pose/{}", unique());
    let bag = earlier_bag(
        dir.path(),
        &topic,
        "geometry_msgs/PoseStamped",
        POSE_STAMPED_CURRENT,
        POSE_STAMPED_EARLIER,
    );
    let r = cerulion_bag::BagReader::open(&bag).unwrap();
    let d = r.channels().unwrap()[0].descriptor.unwrap();
    assert_eq!(
        (d.hash_recipe, d.schema_hash),
        (3, POSE_STAMPED_EARLIER),
        "PRECONDITION: the fixture is an earlier-recipe recording"
    );
    drop(r);

    let (got, banner, summary) = play_and_collect(&manager("moved"), &bag, &topic, 6);
    assert_delivers(&got, &oracle(POSE_STAMPED_CURRENT));
    assert_eq!(summary.topics[0].rejected, 0);
    assert!(
        banner.contains("before hash recipe 4") && banner.contains(&topic),
        "the banner names the rewritten topic, got: {banner}"
    );
}

/// A recording of a type that kept its hash plays as recorded and the banner
/// says nothing about a rewrite.
#[test]
fn an_earlier_recipe_type_that_kept_its_hash_plays_unchanged() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/kept/{}", unique());
    let bag = earlier_bag(
        dir.path(),
        &topic,
        "geometry_msgs/Pose",
        POSE_BOTH,
        POSE_BOTH,
    );
    let (got, banner, summary) = play_and_collect(&manager("kept"), &bag, &topic, 6);
    assert_delivers(&got, &oracle(POSE_BOTH));
    assert_eq!(summary.topics[0].rejected, 0);
    assert!(!banner.contains("before hash recipe 4"), "got: {banner}");
}

/// A recording from the release with the 32-byte header AND the earlier hash
/// is upgraded in one pass: the 40-byte layout and the current hash.
#[test]
fn a_32_byte_header_earlier_recipe_recording_plays_in_one_pass() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/v1/{}", unique());
    let bag = earlier_bag(
        dir.path(),
        &topic,
        "sensor_msgs/Imu",
        IMU_CURRENT,
        IMU_EARLIER,
    );
    let v1 = dir.path().join("v1.mcap");
    std::fs::write(&v1, downgrade_bag_to_v1(&std::fs::read(&bag).unwrap())).unwrap();
    let r = cerulion_bag::BagReader::open(&v1).unwrap();
    assert_eq!(r.legacy_wire_header_topics().unwrap(), vec![topic.clone()]);
    drop(r);

    let (got, _banner, summary) = play_and_collect(&manager("v1"), &v1, &topic, 6);
    assert_delivers(&got, &oracle(IMU_CURRENT));
    assert_eq!(summary.topics[0].rejected, 0);
}

/// A hash no definition reproduces is published as recorded, the banner says
/// so, and nothing is guessed.
#[test]
fn an_earlier_hash_no_definition_reproduces_is_published_as_recorded() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/unknown/{}", unique());
    let unknown = 0x0123_4567_89ab_cdef;
    let bag = earlier_bag(
        dir.path(),
        &topic,
        "acme/NotAType",
        POSE_STAMPED_CURRENT,
        unknown,
    );
    let (got, banner, _summary) = play_and_collect(&manager("unknown"), &bag, &topic, 6);
    assert_delivers(&got, &oracle(unknown));
    assert!(
        banner.contains("no single definition in the recording or on this machine")
            && banner.contains(&topic),
        "got: {banner}"
    );
}

/// A frame that does not carry its channel's recorded hash is not rewritten:
/// the player counts it as rejected and delivers nothing for it.
#[test]
fn a_frame_that_does_not_carry_the_recorded_hash_is_rejected_not_rewritten() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/stray/{}", unique());
    let current = current_bag(
        dir.path(),
        &topic,
        "geometry_msgs/PoseStamped",
        POSE_STAMPED_CURRENT,
    );
    // The middle frame (sequence 8) carries a hash the descriptor never recorded.
    let stray: u64 = 0xfeed_face_cafe_beef;
    let hashes = BTreeMap::from([(topic.clone(), POSE_STAMPED_EARLIER)]);
    let edited = restamp_bag_with_earlier_hash_editing(
        &std::fs::read(&current).unwrap(),
        &hashes,
        |_, f| {
            if WireHeader::read_from_buf(f).map(|h| h.sequence) == Some(8) {
                f[..8].copy_from_slice(&stray.to_le_bytes());
            }
        },
    );
    let bag2 = dir.path().join("stray.mcap");
    std::fs::write(&bag2, edited).unwrap();

    let mgr = manager("stray");
    let (summary, _banner) = play_once(&mgr, &bag2);
    assert_eq!(summary.topics[0].injected, 2, "the two good frames play");
    assert_eq!(summary.topics[0].rejected, 1, "the stray frame is rejected");
}

/// A stray frame on a channel whose hash did not change is not published
/// either: every frame of an earlier-recipe channel must carry its recorded hash.
#[test]
fn a_stray_frame_on_a_channel_that_kept_its_hash_is_not_published() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/kept_stray/{}", unique());
    let current = current_bag(dir.path(), &topic, "geometry_msgs/Pose", POSE_BOTH);
    let stray: u64 = 0xfeed_face_cafe_beef;
    let hashes = BTreeMap::from([(topic.clone(), POSE_BOTH)]);
    let edited = restamp_bag_with_earlier_hash_editing(
        &std::fs::read(&current).unwrap(),
        &hashes,
        |_, f| {
            if WireHeader::read_from_buf(f).map(|h| h.sequence) == Some(8) {
                f[..8].copy_from_slice(&stray.to_le_bytes());
            }
        },
    );
    let bag2 = dir.path().join("kept_stray.mcap");
    std::fs::write(&bag2, edited).unwrap();

    let mgr = manager("kept_stray");
    let sub = mgr.create_subscriber(&topic).expect("subscriber");
    let (summary, _banner) = play_once(&mgr, &bag2);
    assert_eq!(summary.topics[0].injected, 2, "the two good frames play");
    assert_eq!(summary.topics[0].rejected, 1, "the stray frame is rejected");
    let seqs: Vec<u32> = drain(&sub)
        .iter()
        .map(|f| WireHeader::read_from_buf(f).unwrap().sequence)
        .collect();
    assert!(!seqs.contains(&8), "the stray frame reached the subscriber");
}

/// A frame in an earlier-recipe channel that already carries the CURRENT hash
/// would pass the subscriber's check if it were published as it is, so the
/// player refuses it and counts it as rejected.
#[test]
fn a_frame_that_already_carries_the_current_hash_is_not_published() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/stray_current/{}", unique());
    let current = current_bag(
        dir.path(),
        &topic,
        "geometry_msgs/PoseStamped",
        POSE_STAMPED_CURRENT,
    );
    let hashes = BTreeMap::from([(topic.clone(), POSE_STAMPED_EARLIER)]);
    let edited = restamp_bag_with_earlier_hash_editing(
        &std::fs::read(&current).unwrap(),
        &hashes,
        |_, f| {
            if WireHeader::read_from_buf(f).map(|h| h.sequence) == Some(8) {
                f[..8].copy_from_slice(&POSE_STAMPED_CURRENT.to_le_bytes());
            }
        },
    );
    let bag2 = dir.path().join("stray_current.mcap");
    std::fs::write(&bag2, edited).unwrap();

    let mgr = manager("stray_current");
    let sub = mgr.create_subscriber(&topic).expect("subscriber");
    let (summary, _banner) = play_once(&mgr, &bag2);
    assert_eq!(summary.topics[0].injected, 2, "the two good frames play");
    assert_eq!(summary.topics[0].rejected, 1, "the stray frame is rejected");
    let seqs: Vec<u32> = drain(&sub)
        .iter()
        .map(|f| WireHeader::read_from_buf(f).unwrap().sequence)
        .collect();
    assert!(!seqs.contains(&8), "the stray frame reached the subscriber");
}

/// Two plays of one earlier-recipe recording publish byte-identical frames.
#[test]
fn two_plays_of_an_earlier_recipe_recording_are_identical() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/twice/{}", unique());
    let bag = earlier_bag(
        dir.path(),
        &topic,
        "geometry_msgs/PoseStamped",
        POSE_STAMPED_CURRENT,
        POSE_STAMPED_EARLIER,
    );
    let (first, banner_a, _) = play_and_collect(&manager("twice_a"), &bag, &topic, 6);
    let (second, banner_b, _) = play_and_collect(&manager("twice_b"), &bag, &topic, 6);
    assert_delivers(&first, &oracle(POSE_STAMPED_CURRENT));
    assert_delivers(&second, &oracle(POSE_STAMPED_CURRENT));
    assert_eq!(
        banner_a.replace(&bag.display().to_string(), ""),
        banner_b.replace(&bag.display().to_string(), "")
    );
}

/// `bag migrate` of an earlier-recipe recording writes a bag that plays with the
/// current hash and needs no remap: no banner line about the earlier hash, no
/// rejected frame, and the subscriber receives the oracle frames. The input has
/// 32-byte headers as well, so one pass upgrades both.
#[test]
fn a_migrated_earlier_recipe_recording_plays_with_the_current_hash() {
    use cerulion_cli_engine::bag_migrate::{
        bag_migrate, MigrateOptions, MigrateOutcome, MigrationStamp,
    };

    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/earlier/migrated/{}", unique());
    let earlier = earlier_bag(
        dir.path(),
        &topic,
        "sensor_msgs/Imu",
        IMU_CURRENT,
        IMU_EARLIER,
    );
    let v1 = dir.path().join("v1.mcap");
    std::fs::write(&v1, downgrade_bag_to_v1(&std::fs::read(&earlier).unwrap())).unwrap();
    let migrated = dir.path().join("migrated.mcap");
    let mut confirm = |_: &str| -> cerulion_cli_engine::error::CliResult<bool> {
        unreachable!("--yes was passed")
    };
    let report = bag_migrate(
        &v1,
        &MigrateOptions {
            out: Some(migrated.clone()),
            assume_yes: true,
            ..Default::default()
        },
        MigrationStamp::at_epoch_ns(1_753_000_000_000_000_000),
        false,
        &mut confirm,
    )
    .expect("migrate");
    assert_eq!(report.outcome, MigrateOutcome::Written);

    let r = cerulion_bag::BagReader::open(&migrated).unwrap();
    let d = r.channels().unwrap()[0].descriptor.unwrap();
    assert_eq!(
        (d.hash_recipe, d.schema_hash),
        (4, IMU_CURRENT),
        "PRECONDITION: the output states the current recipe and hash"
    );
    drop(r);

    let (got, banner, summary) = play_and_collect(&manager("migrated"), &migrated, &topic, 6);
    assert_delivers(&got, &oracle(IMU_CURRENT));
    assert_eq!(summary.topics[0].rejected, 0);
    assert!(
        !banner.contains("before hash recipe 4"),
        "a migrated bag needs no rewrite on play, got: {banner}"
    );
}
