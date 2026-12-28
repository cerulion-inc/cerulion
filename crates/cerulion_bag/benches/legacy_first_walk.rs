// SPDX-License-Identifier: AGPL-3.0-only
//! Release timing and peak-RSS harness for [`BagReader::user_frames`] first-walk
//! performance across current, changed-hash, kept-hash, version 1, and
//! adversarial legacy bags.
//!
//! Timing mode (default, 200k frames, 15 runs x 3 sessions):
//!   cargo bench -p cerulion_bag --bench legacy_first_walk -- --frames 200000 --runs 15 --sessions 3
//!
//! RSS mode (1M frames, generate fixture first, then open with `BagReader::open` in a fresh process):
//!   cargo bench -p cerulion_bag --bench legacy_first_walk -- --write-fixture /tmp/bag.mcap --rss-case adversarial_alternating --frames 1000000
//!   /usr/bin/time -l target/release/deps/legacy_first_walk-* --rss-file /tmp/bag.mcap --rss-case adversarial_alternating --frames 1000000

#![allow(
    clippy::print_stdout,
    reason = "benchmark binary reports timing and verification summaries to stdout"
)]

use std::hint::black_box;
use std::io::Cursor;
use std::time::Instant;

use cerulion_bag::{BagReader, HashRemap, DESCRIPTOR_LEN};

const POSE_STAMPED_R3: u64 = 0x7bae_8da2_598b_0993;
const POSE_STAMPED_R4: u64 = 0x3fc2_d60f_d831_0b34;
const POSE: u64 = 0x8db0_61f3_f9ba_ff7d;
const STRAY_A: u64 = 0x0BAD_0BAD_0BAD_0BAD;
const STRAY_B: u64 = 0x0BAD_0BAD_0BAD_0BEE;

fn descriptor(wire_header_version: u16, recipe: u32, hash: u64, fixed_size: u32) -> Vec<u8> {
    let mut d = Vec::with_capacity(DESCRIPTOR_LEN);
    d.extend_from_slice(&2u16.to_le_bytes()); // descriptor format version 2
    d.extend_from_slice(&recipe.to_le_bytes());
    d.extend_from_slice(&hash.to_le_bytes());
    d.extend_from_slice(&fixed_size.to_le_bytes());
    d.extend_from_slice(&wire_header_version.to_le_bytes());
    assert_eq!(d.len(), DESCRIPTOR_LEN);
    d
}

/// `geometry_msgs/Pose` body: seven little-endian f64 (position, orientation).
fn pose_body(seq: u32) -> Vec<u8> {
    let mut b = Vec::with_capacity(56);
    let k = f64::from(seq);
    for v in [k, k + 0.5, 0.25, 0.0, 0.0, 0.0, 1.0] {
        b.extend_from_slice(&v.to_le_bytes());
    }
    assert_eq!(b.len(), 56);
    b
}

/// `geometry_msgs/PoseStamped` body: the 56-byte pose fixed section, one
/// offset-table entry for `header`, then the `std_msgs/Header` sub-frame
/// (stamp, one entry for `frame_id`, the frame id bytes).
fn pose_stamped_body(seq: u32) -> Vec<u8> {
    let frame_id = b"map";
    let mut header = Vec::new();
    header.extend_from_slice(&(seq as i32).to_le_bytes()); // stamp.sec
    header.extend_from_slice(&1_000u32.to_le_bytes()); // stamp.nanosec
    header.extend_from_slice(&16u32.to_le_bytes()); // entry.offset
    header.extend_from_slice(&(frame_id.len() as u32).to_le_bytes());
    header.extend_from_slice(frame_id);
    let mut b = pose_body(seq);
    b.extend_from_slice(&64u32.to_le_bytes()); // entry.offset = 56 + 8
    b.extend_from_slice(&(header.len() as u32).to_le_bytes());
    b.extend_from_slice(&header);
    b
}

/// A current (40-byte header) frame carrying `body`. `table` is
/// `Some(offset)` of the body's offset table, or `None` for a fixed-only body.
fn current_frame(hash: u64, seq: u32, body: &[u8], table: Option<u32>) -> Vec<u8> {
    let total = (40 + body.len()) as u32;
    let mut f = Vec::with_capacity(total as usize);
    f.extend_from_slice(&hash.to_le_bytes());
    f.extend_from_slice(&total.to_le_bytes());
    f.extend_from_slice(&table.unwrap_or(total).to_le_bytes()); // offset_table_offset
    f.extend_from_slice(&u32::from(table.is_some()).to_le_bytes()); // offset_table_count
    f.extend_from_slice(&seq.to_le_bytes());
    f.extend_from_slice(&1000u64.to_le_bytes()); // timestamp_ns
    f.extend_from_slice(&0u64.to_le_bytes()); // step_tag
    f.extend_from_slice(body);
    assert_eq!(f.len(), total as usize);
    f
}

/// A version 1 (32-byte header) frame carrying `body`.
fn v1_frame(hash: u64, seq: u32, body: &[u8], table: Option<u32>) -> Vec<u8> {
    let total = (32 + body.len()) as u32;
    let mut f = Vec::with_capacity(total as usize);
    f.extend_from_slice(&hash.to_le_bytes());
    f.extend_from_slice(&total.to_le_bytes());
    f.extend_from_slice(&table.map_or(total, |t| t - 8).to_le_bytes()); // offset_table_offset
    f.extend_from_slice(&u32::from(table.is_some()).to_le_bytes()); // offset_table_count
    f.extend_from_slice(&seq.to_le_bytes());
    f.extend_from_slice(&1000u64.to_le_bytes()); // timestamp_ns
    f.extend_from_slice(body);
    assert_eq!(f.len(), total as usize);
    f
}

fn build_bag(
    topic: &str,
    schema_name: &str,
    header_version: u16,
    recipe: u32,
    hash: u64,
    frames: usize,
    make_frame: impl Fn(usize) -> Vec<u8>,
) -> Vec<u8> {
    let mut buf = Cursor::new(Vec::new());
    {
        let mut w = mcap::WriteOptions::new()
            .compression(None)
            .create(&mut buf)
            .expect("create mcap writer");
        let schema = w
            .add_schema(
                schema_name,
                "cerulion",
                &descriptor(header_version, recipe, hash, 56),
            )
            .expect("add schema");
        let channel = w
            .add_channel(schema, topic, "cerulion", &Default::default())
            .expect("add channel");
        for i in 0..frames {
            let payload = make_frame(i);
            w.write_to_known_channel(
                &mcap::records::MessageHeader {
                    channel_id: channel,
                    sequence: i as u32,
                    log_time: (i as u64) + 10,
                    publish_time: (i as u64) + 10,
                },
                &payload,
            )
            .expect("write frame");
        }
        w.finish().expect("finish bag");
    }
    buf.into_inner()
}

fn remap_table() -> HashRemap {
    let mut t = HashRemap::new();
    t.insert(POSE_STAMPED_R3, POSE_STAMPED_R4);
    t.insert(POSE, POSE);
    t
}

fn run_reader(
    case: &str,
    reader: BagReader,
    install_remap: bool,
    expected_frames: usize,
) -> (f64, u64, u64) {
    if install_remap {
        reader
            .install_hash_remap(remap_table())
            .expect("install remap");
    }
    let start = Instant::now();
    let mut walk = reader.user_frames().expect("start user_frames");
    let mut count = 0usize;
    let mut checksum = 0u64;
    let mut first_len = 0usize;
    let mut first_hash = 0u64;
    while let Some((_ch, span)) = walk.next_user_frame().expect("next frame") {
        let f = reader.frame(&span);
        if count == 0 {
            first_len = f.len();
            first_hash = u64::from_le_bytes(f[0..8].try_into().expect("8-byte hash"));
        }
        checksum = checksum.wrapping_add(u64::from(f[0]));
        count += 1;
    }
    let elapsed_ms = start.elapsed().as_secs_f64() * 1000.0;
    black_box(checksum);
    assert_eq!(
        count, expected_frames,
        "{case}: walked frame count mismatch"
    );
    let expected_len = if matches!(
        case,
        "kept_hash" | "adversarial_alternating" | "adversarial_cycles"
    ) {
        40 + 56 // Pose: header + fixed body
    } else {
        40 + 56 + 8 + 8 + 8 + 3 // PoseStamped: header + pose + table + header sub-frame ("map")
    };
    assert_eq!(
        first_len, expected_len,
        "{case}: served frame length (upgraded if v1)"
    );
    if case == "changed_hash" {
        assert_eq!(
            first_hash, POSE_STAMPED_R4,
            "{case}: hash must be rewritten to R4"
        );
    } else if case == "v1" {
        assert!(
            !reader
                .legacy_wire_header_topics()
                .expect("topics")
                .is_empty(),
            "v1 case must actually exercise version 1 upgrade"
        );
    }
    (
        elapsed_ms,
        reader.hash_remap_miss_count(),
        reader.legacy_passthrough_count(),
    )
}

fn run_once(
    case: &str,
    bytes: &[u8],
    install_remap: bool,
    expected_frames: usize,
) -> (f64, u64, u64) {
    let reader = BagReader::from_bytes(bytes.to_vec());
    run_reader(case, reader, install_remap, expected_frames)
}

fn case_meta(name: &str, frames: usize) -> (bool, u64) {
    match name {
        "current" | "v1" => (false, 0),
        "changed_hash" | "kept_hash" => (true, 0),
        "adversarial_alternating" => (true, frames as u64),
        "adversarial_cycles" => (true, (0..frames).filter(|i| i % 3 != 2).count() as u64),
        other => panic!("unknown case: {other}"),
    }
}

fn median(samples: &mut [f64]) -> f64 {
    samples.sort_by(|a, b| a.total_cmp(b));
    let mid = samples.len() / 2;
    if samples.len().is_multiple_of(2) {
        (samples[mid - 1] + samples[mid]) * 0.5
    } else {
        samples[mid]
    }
}

fn parse_arg_usize(args: &[String], flag: &str, default: usize) -> usize {
    args.windows(2)
        .find(|w| w[0] == flag)
        .and_then(|w| w[1].parse().ok())
        .unwrap_or(default)
}

fn parse_arg_str<'a>(args: &'a [String], flag: &str) -> Option<&'a str> {
    args.windows(2)
        .find(|w| w[0] == flag)
        .map(|w| w[1].as_str())
}

fn build_case(name: &str, frames: usize) -> (Vec<u8>, bool, u64) {
    match name {
        "current" => {
            let f = current_frame(POSE_STAMPED_R4, 0, &pose_stamped_body(0), Some(96));
            (
                build_bag(
                    "/pose",
                    "geometry_msgs/PoseStamped",
                    2,
                    4,
                    POSE_STAMPED_R4,
                    frames,
                    |_| f.clone(),
                ),
                false,
                0,
            )
        }
        "changed_hash" => {
            let f = current_frame(POSE_STAMPED_R3, 0, &pose_stamped_body(0), Some(96));
            (
                build_bag(
                    "/pose",
                    "geometry_msgs/PoseStamped",
                    2,
                    3,
                    POSE_STAMPED_R3,
                    frames,
                    |_| f.clone(),
                ),
                true,
                0,
            )
        }
        "kept_hash" => {
            let f = current_frame(POSE, 0, &pose_body(0), None);
            (
                build_bag(
                    "/pose_fixed",
                    "geometry_msgs/Pose",
                    2,
                    3,
                    POSE,
                    frames,
                    |_| f.clone(),
                ),
                true,
                0,
            )
        }
        "v1" => {
            let f = v1_frame(POSE_STAMPED_R4, 0, &pose_stamped_body(0), Some(96));
            (
                build_bag(
                    "/pose",
                    "geometry_msgs/PoseStamped",
                    1,
                    4,
                    POSE_STAMPED_R4,
                    frames,
                    |_| f.clone(),
                ),
                false,
                0,
            )
        }
        "adversarial_alternating" => {
            let fa = current_frame(STRAY_A, 0, &pose_body(0), None);
            let fb = current_frame(STRAY_B, 1, &pose_body(1), None);
            (
                build_bag(
                    "/pose_fixed",
                    "geometry_msgs/Pose",
                    2,
                    3,
                    POSE,
                    frames,
                    |i| {
                        if i.is_multiple_of(2) {
                            fa.clone()
                        } else {
                            fb.clone()
                        }
                    },
                ),
                true,
                frames as u64,
            )
        }
        "adversarial_cycles" => {
            let fm = current_frame(STRAY_A, 0, &pose_body(0), None);
            let fh = current_frame(POSE, 1, &pose_body(1), None);
            let expected_misses = (0..frames).filter(|i| i % 3 != 2).count() as u64;
            (
                build_bag(
                    "/pose_fixed",
                    "geometry_msgs/Pose",
                    2,
                    3,
                    POSE,
                    frames,
                    |i| {
                        if i % 3 == 2 {
                            fh.clone()
                        } else {
                            fm.clone()
                        }
                    },
                ),
                true,
                expected_misses,
            )
        }
        other => panic!("unknown case: {other}"),
    }
}

fn main() {
    let args: Vec<String> = std::env::args_os()
        .map(|a| a.to_string_lossy().into_owned())
        .collect();
    if let Some(path) = parse_arg_str(&args, "--write-fixture") {
        let case = parse_arg_str(&args, "--rss-case").expect("--write-fixture requires --rss-case");
        let frames = parse_arg_usize(&args, "--frames", 1_000_000);
        let (bytes, _, _) = build_case(case, frames);
        std::fs::write(path, &bytes).expect("write fixture bag");
        println!(
            "wrote_fixture={path} case={case} frames={frames} bytes={}",
            bytes.len()
        );
        return;
    }

    if let Some(path) = parse_arg_str(&args, "--rss-file") {
        let case = parse_arg_str(&args, "--rss-case").expect("--rss-file requires --rss-case");
        let frames = parse_arg_usize(&args, "--frames", 1_000_000);
        let (install_remap, expected_misses) = case_meta(case, frames);
        let reader = BagReader::open(path).expect("open fixture bag");
        let (ms, misses, passthrough) = run_reader(case, reader, install_remap, frames);
        assert_eq!(misses, expected_misses, "{case}: miss count mismatch");
        assert_eq!(passthrough, 0, "{case}: unexpected passthrough");
        println!("rss_case={case} frames={frames} elapsed_ms={ms:.2} misses={misses}");
        return;
    }

    if let Some(case) = parse_arg_str(&args, "--rss-case") {
        let frames = parse_arg_usize(&args, "--frames", 1_000_000);
        let (bytes, install_remap, expected_misses) = build_case(case, frames);
        let (ms, misses, passthrough) = run_once(case, &bytes, install_remap, frames);
        assert_eq!(misses, expected_misses, "{case}: miss count mismatch");
        assert_eq!(passthrough, 0, "{case}: unexpected passthrough");
        println!("rss_case={case} frames={frames} elapsed_ms={ms:.2} misses={misses}");
        return;
    }

    let frames = parse_arg_usize(&args, "--frames", 200_000);
    let runs = parse_arg_usize(&args, "--runs", 15);
    let sessions = parse_arg_usize(&args, "--sessions", 3);

    let cases = ["current", "changed_hash", "kept_hash", "v1"];
    let built: Vec<(&str, Vec<u8>, bool, u64)> = cases
        .iter()
        .map(|&name| {
            let (bytes, remap, expected_misses) = build_case(name, frames);
            (name, bytes, remap, expected_misses)
        })
        .collect();

    println!("frames={frames} runs={runs} sessions={sessions}");
    for (name, bytes, install_remap, expected_misses) in &built {
        let mut all_samples = Vec::with_capacity(runs * sessions);
        let mut session_medians = Vec::with_capacity(sessions);
        for _s in 0..sessions {
            let mut s_samples = Vec::with_capacity(runs);
            for _r in 0..runs {
                let (ms, misses, passthrough) = run_once(name, bytes, *install_remap, frames);
                assert_eq!(misses, *expected_misses);
                assert_eq!(passthrough, 0);
                s_samples.push(ms);
                all_samples.push(ms);
            }
            session_medians.push(median(&mut s_samples));
        }
        let overall_med = median(&mut all_samples);
        let min_ms = all_samples[0];
        let max_ms = all_samples[all_samples.len() - 1];
        println!(
            "case={name} median_ms={overall_med:.2} min_ms={min_ms:.2} max_ms={max_ms:.2} session_medians={session_medians:?}"
        );
    }
}
