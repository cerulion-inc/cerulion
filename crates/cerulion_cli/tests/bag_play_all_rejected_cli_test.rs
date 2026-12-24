// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end CLI exit-code and banner wording pins for `cerulion bag play`
//! and `cerulion bag info` on placeholder schema-hash-0 bags.

#![cfg(unix)]

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
use cerulion_core::wire::{StepTag, WireHeader};

const NONZERO_HASH: u64 = 0x1234_5678_9abc_def0;

fn cerulion_bin() -> &'static str {
    env!("CARGO_BIN_EXE_cerulion")
}

fn wire_frame(hash: u64, seq: u32, stamp_ns: u64, payload: &[u8]) -> Vec<u8> {
    let total = WireHeader::SIZE + payload.len();
    let header = WireHeader {
        schema_hash: hash,
        total_size: total as u32,
        offset_table_offset: 0,
        offset_table_count: 0,
        sequence: seq,
        timestamp_ns: stamp_ns,
        step_tag: StepTag::UNTAGGED,
    };
    let mut buf = vec![0u8; total];
    header.write_to_buf(&mut buf[..WireHeader::SIZE]);
    buf[WireHeader::SIZE..].copy_from_slice(payload);
    buf
}

fn write_bag(
    dir: &Path,
    name: &str,
    channels: &[(&str, &str, u64)],
    frames: &[(&str, u32, u64, Vec<u8>)],
) -> PathBuf {
    let path = dir.join(name);
    let schemas: Vec<TopicSchema> = channels
        .iter()
        .map(|(topic, schema_name, hash)| TopicSchema {
            topic: (*topic).to_string(),
            schema_name: (*schema_name).to_string(),
            schema_hash: *hash,
            wire_fixed_size: 0,
        })
        .collect();
    let mut writer =
        BagWriter::create(&path, BagWriterConfig::default(), &schemas).expect("create bag");
    if !frames.is_empty() {
        writer
            .write_chunk(|scope| {
                for (topic, seq, ts, bytes) in frames {
                    scope.write_message(*topic, *seq, *ts, *ts, &[bytes.as_slice()])?;
                }
                Ok(())
            })
            .expect("write chunk");
    }
    writer.finalize().expect("finalize bag");
    path
}

fn run_cerulion(base: &Path, prefix: &str, args: &[&str]) -> Output {
    let home = base.join("home");
    let shm = base.join("shm");
    std::fs::create_dir_all(&home).unwrap();
    std::fs::create_dir_all(&shm).unwrap();
    let iox_cfg = base.join("iox2.toml");
    std::fs::write(
        &iox_cfg,
        format!(
            "[global]\nroot-path = \"{}/\"\nprefix = \"{prefix}_{}_\"\n",
            shm.display(),
            std::process::id()
        ),
    )
    .unwrap();
    Command::new(cerulion_bin())
        .args(args)
        .env("HOME", &home)
        .env("IOX2_CONFIG_FILE", &iox_cfg)
        .env("CERULION_NETWORK", "off")
        .output()
        .expect("spawn cerulion")
}

#[test]
fn bag_play_exits_nonzero_when_all_frames_are_rejected_for_hash_zero() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/cli_quiet_only_{}", std::process::id());
    let frames: Vec<(&str, u32, u64, Vec<u8>)> = (0..3u32)
        .map(|i| {
            let ts = 1_000_000_000 + u64::from(i) * 10_000_000;
            (
                topic.as_str(),
                i,
                ts,
                wire_frame(NONZERO_HASH, i, ts, &[i as u8; 16]),
            )
        })
        .collect();
    let bag = write_bag(
        dir.path(),
        "quiet.mcap",
        &[(topic.as_str(), "unknown", 0)],
        &frames,
    );
    let bag_str = bag.to_str().unwrap();

    // `bag info` separates placeholder hash 0 from real unresolvable hashes.
    let info = run_cerulion(dir.path(), "infoq", &["bag", "info", bag_str]);
    assert_eq!(info.status.code(), Some(0));
    let info_out = String::from_utf8_lossy(&info.stdout);
    assert!(
        info_out.contains("[no schema recorded (placeholder hash 0)]"),
        "expected placeholder marker in bag info:\n{info_out}"
    );
    assert!(
        info_out.contains("opened before the topic sent anything"),
        "expected hash-0 explanation in bag info:\n{info_out}"
    );
    assert!(
        !info_out.contains("byte-verbatim"),
        "bag info must not claim byte-verbatim playback for hash 0:\n{info_out}"
    );

    // `bag play` prints the summary, reports the rejected topic and reason, and exits 1.
    let play = run_cerulion(
        dir.path(),
        "playq",
        &["bag", "play", bag_str, "--rate", "100"],
    );
    let stdout = String::from_utf8_lossy(&play.stdout);
    let stderr = String::from_utf8_lossy(&play.stderr);
    assert_eq!(
        play.status.code(),
        Some(1),
        "all-rejected bag play must exit 1\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        stdout.contains("total published: 0"),
        "summary must be printed before exiting:\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        stderr.contains(&topic) && stderr.contains("records schema hash 0"),
        "stderr must name topic and hash-0 reason:\n{stderr}"
    );
}

#[test]
fn bag_play_partial_rejection_exits_zero_with_warning_and_honors_topics_filter() {
    let dir = tempfile::tempdir().unwrap();
    let normal = format!("/cli_partial_normal_{}", std::process::id());
    let quiet = format!("/cli_partial_quiet_{}", std::process::id());
    let mut frames: Vec<(&str, u32, u64, Vec<u8>)> = Vec::new();
    for i in 0..3u32 {
        let ts = 1_000_000_000 + u64::from(i) * 10_000_000;
        frames.push((
            normal.as_str(),
            i,
            ts,
            wire_frame(NONZERO_HASH, i, ts, &[i as u8; 16]),
        ));
        frames.push((
            quiet.as_str(),
            i,
            ts,
            wire_frame(NONZERO_HASH, i, ts, &[i as u8; 16]),
        ));
    }
    let bag = write_bag(
        dir.path(),
        "partial.mcap",
        &[
            (normal.as_str(), "unknown", NONZERO_HASH),
            (quiet.as_str(), "unknown", 0),
        ],
        &frames,
    );
    let bag_str = bag.to_str().unwrap();

    // Playing all topics: exit 0 with a warning naming the fully rejected topic.
    let all = run_cerulion(
        dir.path(),
        "parta",
        &["bag", "play", bag_str, "--rate", "100"],
    );
    let all_out = String::from_utf8_lossy(&all.stdout);
    let all_err = String::from_utf8_lossy(&all.stderr);
    assert_eq!(
        all.status.code(),
        Some(0),
        "partial rejection must exit 0\nstdout:\n{all_out}\nstderr:\n{all_err}"
    );
    assert!(
        all_out.contains(&format!("warning: {quiet}: 0 frames played and 3 rejected")),
        "partial rejection summary must warn about {quiet}:\n{all_out}"
    );

    // Selecting only `quiet`: all-rejected -> exit 1.
    let quiet_only = run_cerulion(
        dir.path(),
        "partq",
        &["bag", "play", bag_str, "--rate", "100", "--topics", &quiet],
    );
    let quiet_out = String::from_utf8_lossy(&quiet_only.stdout);
    let quiet_err = String::from_utf8_lossy(&quiet_only.stderr);
    assert_eq!(
        quiet_only.status.code(),
        Some(1),
        "--topics {quiet} must exit 1\nstdout:\n{quiet_out}\nstderr:\n{quiet_err}"
    );
    assert!(
        quiet_out.contains("total published: 0"),
        "filtered all-rejected summary must report 0 published:\n{quiet_out}"
    );
    assert!(
        quiet_err.contains(&format!(
            "{quiet}: 3 frame(s) rejected (the channel records schema hash 0"
        )),
        "filtered all-rejected error must name {quiet} and its rejection:\n{quiet_err}"
    );

    // Selecting only `normal`: clean -> exit 0 and no warning.
    let normal_only = run_cerulion(
        dir.path(),
        "partn",
        &["bag", "play", bag_str, "--rate", "100", "--topics", &normal],
    );
    let normal_out = String::from_utf8_lossy(&normal_only.stdout);
    assert_eq!(normal_only.status.code(), Some(0));
    assert!(
        !normal_out.contains("warning:"),
        "clean --topics {normal} must not warn:\n{normal_out}"
    );
}

#[test]
fn bag_info_hash_zero_note_does_not_claim_matching_hash_zero_frames_are_rejected() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/cli_raw_hash_zero_{}", std::process::id());
    let frames: Vec<(&str, u32, u64, Vec<u8>)> = (0..3u32)
        .map(|i| {
            let ts = 1_000_000_000 + u64::from(i) * 10_000_000;
            (topic.as_str(), i, ts, wire_frame(0, i, ts, &[i as u8; 16]))
        })
        .collect();
    let bag = write_bag(
        dir.path(),
        "raw_zero.mcap",
        &[(topic.as_str(), "unknown", 0)],
        &frames,
    );
    let bag_str = bag.to_str().unwrap();

    // A raw publisher may stamp hash 0 itself, so the channel hash and the
    // frame hashes agree and playback publishes every frame.
    let play = run_cerulion(
        dir.path(),
        "playz",
        &["bag", "play", bag_str, "--rate", "100"],
    );
    let stdout = String::from_utf8_lossy(&play.stdout);
    let stderr = String::from_utf8_lossy(&play.stderr);
    assert_eq!(
        play.status.code(),
        Some(0),
        "hash-0 channel with hash-0 frames must play\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        stdout.contains("total published: 3"),
        "hash-0 frames must be published\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );

    let info = run_cerulion(dir.path(), "infoz", &["bag", "info", bag_str]);
    let info_out = String::from_utf8_lossy(&info.stdout);
    assert_eq!(info.status.code(), Some(0));
    assert!(
        info_out.contains("[no schema recorded (placeholder hash 0)]"),
        "expected placeholder marker in bag info:\n{info_out}"
    );
    assert!(
        !info_out.contains("will reject its frames"),
        "bag info must not claim bag play rejects frames that match hash 0:\n{info_out}"
    );
    assert!(
        info_out.contains("plays frames that carry hash 0"),
        "bag info must say hash-0 frames play:\n{info_out}"
    );
}

#[test]
fn bag_play_names_the_decode_cause_for_malformed_frames_and_the_hash_cause_for_schema_mismatches() {
    let dir = tempfile::tempdir().unwrap();
    let malformed = format!("/cli_malformed_{}", std::process::id());
    let mismatch = format!("/cli_mismatch_{}", std::process::id());
    // Hand oracle: 12 bytes cannot hold the 40-byte wire header, so these
    // frames are structurally undecodable. The mismatch frames are well
    // formed and carry a nonzero hash on a channel that records hash 0.
    let malformed_bytes = vec![0xA5u8; 12];
    let frames: Vec<(&str, u32, u64, Vec<u8>)> = vec![
        (
            malformed.as_str(),
            0,
            1_000_000_000,
            malformed_bytes.clone(),
        ),
        (
            mismatch.as_str(),
            0,
            1_005_000_000,
            wire_frame(NONZERO_HASH, 0, 1_005_000_000, &[0u8; 16]),
        ),
        (
            malformed.as_str(),
            1,
            1_010_000_000,
            malformed_bytes.clone(),
        ),
        (
            mismatch.as_str(),
            1,
            1_015_000_000,
            wire_frame(NONZERO_HASH, 1, 1_015_000_000, &[1u8; 16]),
        ),
    ];
    let bag = write_bag(
        dir.path(),
        "malformed_and_mismatch.mcap",
        &[
            (malformed.as_str(), "unknown", 0),
            (mismatch.as_str(), "unknown", 0),
        ],
        &frames,
    );
    let bag_str = bag.to_str().unwrap();

    let play = run_cerulion(
        dir.path(),
        "playm",
        &["bag", "play", bag_str, "--rate", "100"],
    );
    let stdout = String::from_utf8_lossy(&play.stdout);
    let stderr = String::from_utf8_lossy(&play.stderr);
    assert_eq!(
        play.status.code(),
        Some(1),
        "all-rejected bag play must exit 1\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        stdout.contains("total published: 0"),
        "summary must report 0 published\nstdout:\n{stdout}"
    );
    let malformed_line = stderr
        .lines()
        .find(|l| l.contains(&format!("{malformed}: ")))
        .unwrap_or_else(|| panic!("stderr must name {malformed}:\n{stderr}"));
    let mismatch_line = stderr
        .lines()
        .find(|l| l.contains(&format!("{mismatch}: ")))
        .unwrap_or_else(|| panic!("stderr must name {mismatch}:\n{stderr}"));
    assert!(
        malformed_line.contains("2 frame(s) rejected")
            && malformed_line.contains("could not be decoded as Cerulion wire frames"),
        "malformed frames must be reported as a decode failure:\n{malformed_line}"
    );
    assert!(
        !malformed_line.contains("failed wire validation against hash 0"),
        "malformed frames must not be blamed on the recorded hash:\n{malformed_line}"
    );
    assert!(
        mismatch_line.contains("2 frame(s) rejected")
            && mismatch_line.contains(
                "the channel records schema hash 0, so no type was recorded for it, and the frames failed wire validation against hash 0"
            ),
        "schema mismatches must be reported against the recorded hash:\n{mismatch_line}"
    );
    assert!(
        !mismatch_line.contains("could not be decoded"),
        "schema mismatches must not be reported as decode failures:\n{mismatch_line}"
    );
}

#[test]
fn bag_play_lists_both_causes_when_one_hash_zero_topic_mixes_malformed_and_mismatched_frames() {
    let dir = tempfile::tempdir().unwrap();
    let topic = format!("/cli_mixed_{}", std::process::id());
    let ok = format!("/cli_mixed_ok_{}", std::process::id());
    // Hand oracle: on the hash-0 topic, one 12-byte frame is undecodable and
    // one well-formed nonzero-hash frame is a schema mismatch. The second
    // topic plays normally, so this run is a partial rejection (exit 0).
    let mut size_mismatch = wire_frame(0, 2, 1_020_000_000, &[2u8; 16]);
    size_mismatch[8..12].copy_from_slice(&999u32.to_le_bytes());
    let frames: Vec<(&str, u32, u64, Vec<u8>)> = vec![
        (topic.as_str(), 0, 1_000_000_000, vec![0xA5u8; 12]),
        (
            ok.as_str(),
            0,
            1_002_000_000,
            wire_frame(NONZERO_HASH, 0, 1_002_000_000, &[0u8; 16]),
        ),
        (
            topic.as_str(),
            1,
            1_010_000_000,
            wire_frame(NONZERO_HASH, 1, 1_010_000_000, &[1u8; 16]),
        ),
        (topic.as_str(), 2, 1_020_000_000, size_mismatch),
    ];
    let bag = write_bag(
        dir.path(),
        "mixed.mcap",
        &[
            (topic.as_str(), "unknown", 0),
            (ok.as_str(), "unknown", NONZERO_HASH),
        ],
        &frames,
    );
    let bag_str = bag.to_str().unwrap();

    let play = run_cerulion(
        dir.path(),
        "playx",
        &["bag", "play", bag_str, "--rate", "100"],
    );
    let stdout = String::from_utf8_lossy(&play.stdout);
    let stderr = String::from_utf8_lossy(&play.stderr);
    assert_eq!(
        play.status.code(),
        Some(0),
        "partial rejection must exit 0\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let warning = stdout
        .lines()
        .find(|l| l.starts_with(&format!("warning: {topic}: ")))
        .unwrap_or_else(|| panic!("summary must warn about {topic}:\n{stdout}"));
    assert!(
        warning.contains("0 frames played and 3 rejected"),
        "{warning}"
    );
    assert!(
        warning.contains("1 schema hash mismatch(es)")
            && warning.contains("failed wire validation against hash 0")
            && warning.contains("2 could not be decoded as Cerulion wire frames"),
        "mixed rejections must list each cause with its count:\n{warning}"
    );
}
