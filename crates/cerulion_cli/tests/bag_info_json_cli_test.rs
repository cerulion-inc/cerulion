// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end CLI tests for `cerulion bag info <BAG> --json`.
//!
//! Runs the real `cerulion` binary against the checked-in recorded bag
//! `tests/fixtures/obstacle_avoidance.mcap` (copy of the checked-in sample
//! recording) and bags
//! derived directly from that real recording (copying its real channels,
//! wire frames, graph, and trace records, modifying only the specific
//! attachment, slice, or file bytes under test). Verifies:
//! - JSON schema shape, version, field values, and allowed enums
//! - Real multi-worker recording replayability and determinism
//! - Flashback capture triggers, timestamps, evidence, and replayability
//! - Short runs without checkpoints still allow `rerun_from_start`
//! - Mid-run captures without checkpoints never claim `resume_saved_window`
//! - Sliced captures with stale checkpoint steps are rejected
//! - Unfinalized bags and missing files fail/report cleanly
//! - Leading-dash and non-UTF-8 bag paths are handled safely in `next_step.command`
//! - Human-readable `cerulion bag info <BAG>` output is unchanged without `--json`

#![cfg(unix)]

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use cerulion_bag::{BagReader, BagWriter, BagWriterConfig, TopicSchema};

fn bin() -> &'static str {
    env!("CARGO_BIN_EXE_cerulion")
}

fn real_sample_bag() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/obstacle_avoidance.mcap")
}

fn run_cli(args: &[&str]) -> Output {
    Command::new(bin())
        .args(args)
        .env("CERULION_NETWORK", "off")
        .output()
        .expect("spawn cerulion binary")
}

fn parse_json(out: &Output) -> serde_json::Value {
    assert!(
        out.status.success(),
        "expected exit 0, got {:?}\nstdout:\n{}\nstderr:\n{}",
        out.status.code(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    serde_json::from_slice(&out.stdout).unwrap_or_else(|e| {
        panic!(
            "stdout is not valid JSON ({e}):\n{}",
            String::from_utf8_lossy(&out.stdout)
        )
    })
}

/// Derive a test bag from a real recorded bag by re-writing its real channels
/// and recorded user frames, optionally filtering/rewriting scheduler trace
/// records and attachments. Used for scenarios that require modifying a real
/// recording (for example, stripping attachments, slicing trace steps, or
/// injecting a Flashback capture manifest or legacy `fuse:` graph key).
fn derive_from_real_bag(
    source: &Path,
    dest: &Path,
    include_trace_from_step: Option<u64>,
    keep_attachment: impl Fn(&str) -> bool,
    extra_attachments: &[(&str, &str, &[u8])],
) {
    let reader = BagReader::open(source).expect("open real source bag");
    let channels = reader.channels().expect("read source channels");
    let topics: Vec<TopicSchema> = channels
        .iter()
        .filter(|c| !c.topic.starts_with("__cerulion/"))
        .map(|c| {
            let desc = c
                .descriptor
                .as_ref()
                .expect("source channel has Cerulion schema descriptor");
            TopicSchema {
                topic: c.topic.clone(),
                schema_name: c.schema_name.clone(),
                schema_hash: desc.schema_hash,
                wire_fixed_size: desc.wire_fixed_size,
            }
        })
        .collect();

    let mut writer =
        BagWriter::create(dest, BagWriterConfig::default(), &topics).expect("create derived bag");

    let mut walk = reader
        .user_frames_as_recorded()
        .expect("walk source user frames");
    let mut seq = 0u32;
    while let Some((channel_id, span)) = walk.next_user_frame().expect("next source frame") {
        let topic = walk.topic(channel_id);
        let bytes = reader.frame(&span);
        let ts = cerulion_core::wire::WireHeader::read_from_buf(bytes)
            .map(|h| h.timestamp_ns)
            .unwrap_or(0);
        seq = seq.wrapping_add(1);
        writer
            .write_message(topic, seq, ts, ts, &[bytes])
            .expect("write derived user frame");
    }

    if let Some(min_step) = include_trace_from_step {
        let mut trace_seq = 0u32;
        for item in reader.trace_records().expect("walk source trace") {
            let rec = item.expect("decode source trace record");
            if rec.step < min_step {
                continue;
            }
            writer
                .write_scheduler_trace(trace_seq, rec.fire_time_ns, rec.fire_time_ns, &rec)
                .expect("write derived trace record");
            trace_seq = trace_seq.wrapping_add(1);
        }
    }

    for att in reader.attachments().expect("read source attachments") {
        if keep_attachment(&att.name) {
            writer
                .write_attachment(&att.name, &att.media_type, 0, 0, &att.data)
                .expect("copy source attachment");
        }
    }
    for &(name, media_type, bytes) in extra_attachments {
        writer
            .write_attachment(name, media_type, 0, 0, bytes)
            .expect("write extra attachment");
    }

    writer.finalize().expect("finalize derived bag");
}

#[test]
fn real_recorded_bag_reports_schema_replayability_and_determinism() {
    let bag = real_sample_bag();
    let bag_str = bag.to_str().unwrap();

    let out = run_cli(&["bag", "info", bag_str, "--json"]);
    let json = parse_json(&out);

    assert_eq!(json["report_version"], 1);
    assert_eq!(json["kind"], "recording");
    assert_eq!(json["finalized"], true);
    assert_eq!(json["completeness"]["status"], "finalized");
    assert_eq!(json["summary"]["total_frames"], 480);
    assert_eq!(json["summary"]["topic_count"], 2);
    assert_eq!(json["summary"]["span_ns"], 4_779_980_375u64);
    assert_eq!(json["trigger"]["status"], "not_applicable");

    assert_eq!(
        json["replayability"]["play_recorded_messages"]["status"],
        "supported"
    );
    assert_eq!(
        json["replayability"]["rerun_from_start"]["status"],
        "supported"
    );
    assert_eq!(
        json["replayability"]["resume_saved_window"]["status"],
        "unsupported"
    );
    assert!(json["limiting_reason"].is_null());
    assert_eq!(json["next_step"]["action"], "resim");
    assert!(json["next_step"]["command"]
        .as_str()
        .unwrap()
        .contains("--resim all"));
    assert!(!json["next_step"]["command"]
        .as_str()
        .unwrap()
        .contains("--verify"));
    assert!(!json["evidence"].as_array().unwrap().is_empty());
    assert!(!json["unknowns"].as_array().unwrap().is_empty());

    // Determinism: a second run produces byte-for-byte identical JSON.
    let out2 = run_cli(&["bag", "info", bag_str, "--json"]);
    assert_eq!(out.stdout, out2.stdout);

    // Human-readable output without --json matches bag_cmd::bag_info byte-for-byte.
    let human_cli = run_cli(&["bag", "info", bag_str]);
    assert!(human_cli.status.success());
    let human_engine = cerulion_cli_engine::bag_cmd::bag_info(&bag, None).expect("engine bag_info");
    assert_eq!(
        String::from_utf8(human_cli.stdout).unwrap(),
        human_engine,
        "human-readable output must stay byte-for-byte identical"
    );
}

#[test]
fn derived_flashback_captures_report_trigger_resume_and_sliced_mismatch() {
    let source = real_sample_bag();
    let reader = BagReader::open(&source).expect("open source");
    // Find the real earliest rank's last step-boundary timestamp so the derived
    // Flashback manifest's `resim_covered_through_ns` stays within the retained
    // trace endpoint for every worker rank.
    let mut per_rank_last_ns = std::collections::BTreeMap::<u32, u64>::new();
    for rec in reader
        .trace_records()
        .expect("trace")
        .filter_map(Result::ok)
    {
        if rec.record_type == cerulion_core::trace_ring::RECORD_TYPE_STEP_BOUNDARY
            && !rec.is_departure_boundary()
        {
            per_rank_last_ns.insert(rec.rank(), rec.fire_time_ns);
        }
    }
    let last_target_ns = *per_rank_last_ns
        .values()
        .min()
        .expect("source has step boundaries");

    let tmp = tempfile::tempdir().expect("tempdir");

    // 1. Mid-run Flashback capture derived from real recording starting at step 50
    //    with matching embedded checkpoint at step 49.
    let mid_run = tmp.path().join("flashback_mid_run.mcap");
    let mid_run_manifest = serde_json::json!({
        "version": 1,
        "seq": 4,
        "pinned": true,
        "recorder": "flashback",
        "frames": 480,
        "span_ms": 30000,
        "achieved_span_ms": 20000,
        "coverage_shortfall_ms": 10000,
        "floor_ns": 10_000_000_000u64,
        "achieved_from_ns": 20_000_000_000u64,
        "ended_ns": 40_000_000_000u64,
        "topics_with_no_frames": 0,
        "window_span_ms": 30000,
        "window_cap_bytes": 1_073_741_824u64,
        "truncated_frames": 0,
        "headerless_frames": 0,
        "causes": [
            {
                "kind": "monitor_verdict",
                "subject": "stalled:local:/cmd_vel",
                "detail": "no frame for 500ms"
            }
        ],
        "causes_dropped": 0,
        "causes_dropped_exact": true,
        "anchor": {
            "embedded": true,
            "run_id": 1,
            "step": 49,
            "nodes": 2,
            "complete": 2,
            "records": 2,
            "resimmable": true,
            "resim_covered_through_ns": last_target_ns,
            "resimmable_reason": "Capture carries a complete anchor and trace."
        }
    });
    derive_from_real_bag(
        &source,
        &mid_run,
        Some(50),
        |name| name != "__cerulion/flashback.json",
        &[(
            "__cerulion/flashback.json",
            "application/json",
            mid_run_manifest.to_string().as_bytes(),
        )],
    );

    let out = run_cli(&["bag", "info", mid_run.to_str().unwrap(), "--json"]);
    let json = parse_json(&out);
    assert_eq!(json["report_version"], 1);
    assert_eq!(json["kind"], "flashback_capture");
    assert_eq!(json["trigger"]["status"], "known");
    assert!(
        json["trigger"]["timestamp_ns"].is_null(),
        "capture close (ended_ns) must not be reported as trigger timestamp_ns"
    );
    assert_eq!(json["trigger"]["timestamp_clock"], "unknown");
    assert_eq!(json["trigger"]["window"]["ended_ns"], 40_000_000_000u64);
    assert_eq!(json["trigger"]["causes"][0]["kind"], "monitor_verdict");
    assert_eq!(
        json["trigger"]["causes"][0]["subject"],
        "stalled:local:/cmd_vel"
    );
    assert_eq!(json["trigger"]["window"]["seq"], 4);
    assert_eq!(json["trigger"]["window"]["pinned"], true);
    assert_eq!(
        json["replayability"]["play_recorded_messages"]["status"],
        "supported"
    );
    assert_eq!(
        json["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    // Derived mid-run bag carries no `__cerulion/state` records, so checkpoint
    // verification refuses resume rather than trusting `resimmable: true` alone.
    assert_eq!(
        json["replayability"]["resume_saved_window"]["status"],
        "unsupported"
    );
    assert_eq!(
        json["limiting_reason"]["code"],
        "missing_or_invalid_checkpoint_records"
    );
    assert_eq!(json["next_step"]["action"], "play_recorded_messages");

    // 2. Sliced mid-run Flashback capture: trace trimmed to step 60 while keeping
    //    the source manifest's `anchor.step: 49` and `resimmable: true` verbatim.
    let sliced = tmp.path().join("flashback_sliced_head.mcap");
    derive_from_real_bag(
        &source,
        &sliced,
        Some(60),
        |name| name != "__cerulion/flashback.json",
        &[(
            "__cerulion/flashback.json",
            "application/json",
            mid_run_manifest.to_string().as_bytes(),
        )],
    );
    let out_sliced = run_cli(&["bag", "info", sliced.to_str().unwrap(), "--json"]);
    let json_sliced = parse_json(&out_sliced);
    assert_eq!(
        json_sliced["replayability"]["resume_saved_window"]["status"],
        "unsupported"
    );
    assert_eq!(
        json_sliced["limiting_reason"]["code"],
        "missing_or_invalid_checkpoint_records"
    );
    assert_eq!(json_sliced["next_step"]["action"], "play_recorded_messages");

    // 3. Short Flashback capture from step 0 without a checkpoint still allows rerun.
    let short = tmp.path().join("short_run.mcap");
    let short_manifest = serde_json::json!({
        "version": 1,
        "seq": 1,
        "pinned": false,
        "ended_ns": 2_000_000_000u64,
        "causes": [
            {
                "kind": "manual",
                "subject": "operator",
                "detail": "quick test"
            }
        ],
        "anchor": {
            "embedded": false,
            "reason": "no_checkpoint_yet",
            "resimmable": true,
            "resimmable_reason": "Capture begins at step 0; no checkpoint required."
        }
    });
    derive_from_real_bag(
        &source,
        &short,
        Some(0),
        |name| name != "__cerulion/flashback.json",
        &[(
            "__cerulion/flashback.json",
            "application/json",
            short_manifest.to_string().as_bytes(),
        )],
    );
    let out_short = run_cli(&["bag", "info", short.to_str().unwrap(), "--json"]);
    let json_short = parse_json(&out_short);
    assert_eq!(
        json_short["replayability"]["rerun_from_start"]["status"],
        "supported"
    );
    assert_eq!(
        json_short["replayability"]["resume_saved_window"]["status"],
        "unsupported"
    );
    assert!(json_short["limiting_reason"].is_null());
    assert_eq!(json_short["next_step"]["action"], "resim");

    // 4. Multi-worker free-run mid-run Flashback capture reports free_run_resume_unsupported.
    let no_ckpt = tmp.path().join("mid_run_no_ckpt.mcap");
    let no_ckpt_manifest = serde_json::json!({
        "version": 1,
        "seq": 2,
        "ended_ns": 60_000_000_000u64,
        "causes": [
            {
                "kind": "estop",
                "subject": "safety",
                "detail": "button pressed"
            }
        ],
        "anchor": {
            "embedded": false,
            "reason": "evicted",
            "resimmable": false,
            "resimmable_reason": "No checkpoint available for step 50."
        }
    });
    derive_from_real_bag(
        &source,
        &no_ckpt,
        Some(50),
        |name| name != "__cerulion/flashback.json",
        &[(
            "__cerulion/flashback.json",
            "application/json",
            no_ckpt_manifest.to_string().as_bytes(),
        )],
    );
    let out_nc = run_cli(&["bag", "info", no_ckpt.to_str().unwrap(), "--json"]);
    let json_nc = parse_json(&out_nc);
    assert_eq!(
        json_nc["replayability"]["play_recorded_messages"]["status"],
        "supported"
    );
    assert_eq!(
        json_nc["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    assert_eq!(
        json_nc["replayability"]["resume_saved_window"]["status"],
        "unsupported"
    );
    assert_eq!(
        json_nc["limiting_reason"]["code"],
        "free_run_resume_unsupported"
    );
    assert_eq!(json_nc["next_step"]["action"], "play_recorded_messages");
}

#[test]
fn derived_bare_recording_truncated_bag_and_missing_file() {
    let source = real_sample_bag();
    let tmp = tempfile::tempdir().expect("tempdir");

    // 1. Bare topic recording derived from the real bag (user frames only, no graph/trace).
    let bare = tmp.path().join("bare.mcap");
    derive_from_real_bag(&source, &bare, None, |_| false, &[]);
    let out = run_cli(&["bag", "info", bare.to_str().unwrap(), "--json"]);
    let json = parse_json(&out);
    assert_eq!(json["kind"], "recording");
    assert_eq!(json["trigger"]["status"], "not_applicable");
    assert_eq!(json["summary"]["total_frames"], 480);
    assert_eq!(
        json["replayability"]["play_recorded_messages"]["status"],
        "supported"
    );
    assert_eq!(
        json["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    assert_eq!(
        json["replayability"]["resume_saved_window"]["status"],
        "unsupported"
    );
    assert_eq!(json["limiting_reason"]["code"], "missing_graph_yaml");
    assert_eq!(json["next_step"]["action"], "play_recorded_messages");

    // 2. Unfinalized/truncated bag derived by chopping the MCAP footer off the real bag.
    let raw = std::fs::read(&source).expect("read real bag bytes");
    let torn = tmp.path().join("torn.mcap");
    std::fs::write(&torn, &raw[..raw.len().saturating_sub(128)]).expect("write truncated bag");
    let torn_out = run_cli(&["bag", "info", torn.to_str().unwrap(), "--json"]);
    let torn_json = parse_json(&torn_out);
    assert_eq!(torn_json["finalized"], false);
    assert_eq!(torn_json["kind"], "unknown");
    assert_eq!(torn_json["trigger"]["status"], "unknown");
    assert_eq!(
        torn_json["replayability"]["play_recorded_messages"]["status"],
        "unsupported"
    );
    assert_eq!(torn_json["limiting_reason"]["code"], "bag_not_finalized");
    assert_eq!(torn_json["next_step"]["action"], "re_record");

    // 3. Missing bag file: non-zero exit, stderr error, empty stdout.
    let missing: PathBuf = tmp.path().join("does_not_exist.mcap");
    let err_out = run_cli(&["bag", "info", missing.to_str().unwrap(), "--json"]);
    assert!(!err_out.status.success());
    assert!(
        err_out.stdout.is_empty(),
        "stdout must be empty on error, got: {}",
        String::from_utf8_lossy(&err_out.stdout)
    );
    assert!(!err_out.stderr.is_empty());
}

#[test]
fn derived_legacy_fuse_graph_and_missing_trace_manifest() {
    let source = real_sample_bag();
    let reader = BagReader::open(&source).expect("open source");
    let orig_graph = reader
        .attachment("graph.yaml")
        .expect("read graph.yaml")
        .expect("source has graph.yaml");
    let orig_yaml = std::str::from_utf8(&orig_graph.data).expect("utf-8 graph");
    let legacy_yaml = orig_yaml.replacen(
        "- id: ",
        "- fuse:\n    max_consecutive_panics: 3\n  id: ",
        1,
    );
    assert_ne!(legacy_yaml, orig_yaml, "injected legacy fuse key");

    let tmp = tempfile::tempdir().expect("tempdir");

    // 1. Real recording with legacy `fuse:` key in graph.yaml is accepted.
    let legacy_bag = tmp.path().join("legacy_fuse.mcap");
    derive_from_real_bag(
        &source,
        &legacy_bag,
        Some(0),
        |name| name != "graph.yaml",
        &[("graph.yaml", "application/yaml", legacy_yaml.as_bytes())],
    );
    let out = run_cli(&["bag", "info", legacy_bag.to_str().unwrap(), "--json"]);
    let json = parse_json(&out);
    assert_eq!(
        json["replayability"]["rerun_from_start"]["status"],
        "supported"
    );
    assert!(json["limiting_reason"].is_null());

    // 2. Real recording with worker trace manifests stripped is rejected.
    let no_manifest = tmp.path().join("no_trace_manifest.mcap");
    derive_from_real_bag(
        &source,
        &no_manifest,
        Some(0),
        |name| !name.starts_with("__cerulion/trace_manifest_rank"),
        &[],
    );
    let out_nm = run_cli(&["bag", "info", no_manifest.to_str().unwrap(), "--json"]);
    let json_nm = parse_json(&out_nm);
    assert_eq!(
        json_nm["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    assert_eq!(json_nm["limiting_reason"]["code"], "missing_trace_manifest");
}

#[test]
fn cli_leading_dash_and_non_utf8_bag_paths_are_handled_safely() {
    let source = real_sample_bag();
    let tmp = tempfile::tempdir().expect("tempdir");

    // 1. Relative path starting with `-`: `next_step.command` prefixes `./`.
    let dash_path = tmp.path().join("-capture.mcap");
    std::fs::copy(&source, &dash_path).expect("copy real bag to -capture.mcap");
    let dash_out = Command::new(bin())
        .current_dir(tmp.path())
        .args(["bag", "info", "--json", "--", "-capture.mcap"])
        .env("CERULION_NETWORK", "off")
        .output()
        .expect("spawn cerulion on leading-dash bag");
    let dash_json = parse_json(&dash_out);
    let cmd = dash_json["next_step"]["command"]
        .as_str()
        .expect("command present for valid UTF-8 path");
    assert_eq!(cmd, "cerulion bag play ./-capture.mcap --resim all");

    // 2. Non-UTF-8 path: CLI succeeds and omits lossy `next_step.command`.
    // macOS APFS rejects non-UTF-8 filenames with EILSEQ (os error 92).
    #[cfg(target_os = "linux")]
    {
        use std::ffi::OsString;
        use std::os::unix::ffi::OsStringExt;

        let mut raw_name = b"capture_".to_vec();
        raw_name.push(0xff);
        raw_name.extend_from_slice(b".mcap");
        let non_utf8_path = tmp.path().join(OsString::from_vec(raw_name));
        std::fs::copy(&source, &non_utf8_path).expect("copy real bag to non-utf8 path");
        let non_utf8_out = Command::new(bin())
            .arg("bag")
            .arg("info")
            .arg(&non_utf8_path)
            .arg("--json")
            .env("CERULION_NETWORK", "off")
            .output()
            .expect("spawn cerulion on non-utf8 bag");
        let non_utf8_json = parse_json(&non_utf8_out);
        assert_eq!(non_utf8_json["report_version"], 1);
        assert_eq!(non_utf8_json["next_step"]["action"], "resim");
        assert!(
            non_utf8_json["next_step"]["command"].is_null(),
            "non-UTF-8 path must omit lossy command, got: {}",
            non_utf8_json["next_step"]["command"]
        );
    }
}

/// Parity test: derive bags from the real `obstacle_avoidance.mcap`
/// fixture and compare `cerulion bag info --json` directly against what
/// `cerulion bag play --resim all` (and `--verify`) decides on the SAME bag.
#[test]
fn report_matches_replay_refusals_on_real_derived_bags() {
    let source = real_sample_bag();
    let tmp = tempfile::tempdir().expect("tempdir");

    // 1. Finding 1: zstd-compressed real bag with 64 bytes flipped in the first chunk.
    let zstd_bag = tmp.path().join("zstd_corrupt.mcap");
    let slice_out = run_cli(&[
        "bag",
        "slice",
        source.to_str().unwrap(),
        "-o",
        zstd_bag.to_str().unwrap(),
        "--compression",
        "zstd",
    ]);
    assert!(
        slice_out.status.success(),
        "bag slice --compression zstd failed: {}",
        String::from_utf8_lossy(&slice_out.stderr)
    );
    let mut raw = std::fs::read(&zstd_bag).expect("read zstd bag");
    let mut pos = 8usize;
    let mut corrupted = false;
    while pos + 9 <= raw.len() {
        let op = raw[pos];
        let len = u64::from_le_bytes(raw[pos + 1..pos + 9].try_into().unwrap()) as usize;
        if op == 0x06 && len > 80 {
            for b in &mut raw[pos + 9 + 48..pos + 9 + 80] {
                *b ^= 0xff;
            }
            corrupted = true;
            break;
        }
        pos = pos.saturating_add(9).saturating_add(len);
    }
    assert!(corrupted, "expected a zstd chunk in sliced bag");
    std::fs::write(&zstd_bag, &raw).expect("write corrupt zstd bag");

    let info_zstd = run_cli(&["bag", "info", zstd_bag.to_str().unwrap(), "--json"]);
    let json_zstd = parse_json(&info_zstd);
    assert_eq!(json_zstd["finalized"], false);
    assert_eq!(json_zstd["completeness"]["status"], "torn_tail");
    assert_eq!(
        json_zstd["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    let replay_zstd = run_cli(&["bag", "play", zstd_bag.to_str().unwrap(), "--resim", "all"]);
    assert_eq!(
        replay_zstd.status.code(),
        Some(2),
        "replay must refuse corrupt zstd bag with exit 2: {}",
        String::from_utf8_lossy(&replay_zstd.stderr)
    );

    // 2. Finding 4: window_capture: true in record_coverage.json without flashback.json.
    let win_no_fb = tmp.path().join("window_no_flashback.mcap");
    let win_cov = serde_json::json!({
        "version": 1,
        "window_capture": true,
        "armed_before_producers": false,
        "enumerated": true,
        "all_schemas_exact": true,
        "tapped": {},
        "untapped": {},
        "drain_completed_before_close": true,
        "enumeration_failures": 0
    });
    let win_cov_bytes = serde_json::to_vec(&win_cov).expect("win_cov json");
    derive_from_real_bag(
        &source,
        &win_no_fb,
        None,
        |name| name != "__cerulion/flashback.json" && name != "__cerulion/record_coverage.json",
        &[(
            "__cerulion/record_coverage.json",
            "application/json",
            &win_cov_bytes,
        )],
    );
    let info_win = run_cli(&["bag", "info", win_no_fb.to_str().unwrap(), "--json"]);
    let json_win = parse_json(&info_win);
    assert_eq!(json_win["kind"], "flashback_capture");
    assert_eq!(json_win["trigger"]["status"], "unknown");

    // 3. Finding 6: invalid node_external map in recorder.json.
    let bad_driver = tmp.path().join("bad_driver_stamp.mcap");
    let bad_rec = serde_json::json!({
        "trace_format": cerulion_core::trace_ring::SUPPORTED_TRACE_FORMAT,
        "coordination": "lockstep",
        "node_external": {
            "laser_scanner": false,
            "safety_controller": "no"
        }
    });
    let bad_rec_bytes = serde_json::to_vec(&bad_rec).expect("bad_rec json");
    derive_from_real_bag(
        &source,
        &bad_driver,
        None,
        |name| name != "__cerulion/recorder.json",
        &[(
            "__cerulion/recorder.json",
            "application/json",
            &bad_rec_bytes,
        )],
    );
    let info_drv = run_cli(&["bag", "info", bad_driver.to_str().unwrap(), "--json"]);
    let json_drv = parse_json(&info_drv);
    assert_eq!(
        json_drv["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    let replay_drv = run_cli(&[
        "bag",
        "play",
        bad_driver.to_str().unwrap(),
        "--resim",
        "all",
    ]);
    assert_eq!(
        replay_drv.status.code(),
        Some(2),
        "replay must refuse invalid node_external with exit 2: {}",
        String::from_utf8_lossy(&replay_drv.stderr)
    );

    // 4. Audit Gap 1: non-object __cerulion/env.json.
    let bad_env = tmp.path().join("bad_env.mcap");
    derive_from_real_bag(
        &source,
        &bad_env,
        None,
        |name| name != "__cerulion/env.json",
        &[("__cerulion/env.json", "application/json", b"[1, 2, 3]")],
    );
    let info_env = run_cli(&["bag", "info", bad_env.to_str().unwrap(), "--json"]);
    let json_env = parse_json(&info_env);
    assert_eq!(
        json_env["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    let replay_env = run_cli(&["bag", "play", bad_env.to_str().unwrap(), "--resim", "all"]);
    assert_eq!(
        replay_env.status.code(),
        Some(2),
        "replay must refuse non-object env.json with exit 2: {}",
        String::from_utf8_lossy(&replay_env.stderr)
    );
}

#[test]
fn r8_unreadable_trace_refuses_resim_and_matches_bag_play() {
    let source = real_sample_bag();
    let tmp = tempfile::tempdir().expect("tempdir");
    let bad_trace = tmp.path().join("unreadable_trace.mcap");

    let reader = BagReader::open(&source).expect("open source bag");
    let channels = reader.channels().expect("channels");
    let topics: Vec<TopicSchema> = channels
        .iter()
        .filter(|c| !c.topic.starts_with("__cerulion/"))
        .map(|c| {
            let desc = c
                .descriptor
                .as_ref()
                .expect("source channel has Cerulion schema descriptor");
            TopicSchema {
                topic: c.topic.clone(),
                schema_name: c.schema_name.clone(),
                schema_hash: desc.schema_hash,
                wire_fixed_size: desc.wire_fixed_size,
            }
        })
        .collect();
    let mut writer = BagWriter::create(&bad_trace, BagWriterConfig::default(), &topics)
        .expect("create bad trace bag");
    let mut walk = reader
        .user_frames_as_recorded()
        .expect("walk source user frames");
    let mut seq = 0u32;
    while let Some((channel_id, span)) = walk.next_user_frame().expect("next source frame") {
        let topic = walk.topic(channel_id);
        let bytes = reader.frame(&span);
        let ts = cerulion_core::wire::WireHeader::read_from_buf(bytes)
            .map(|h| h.timestamp_ns)
            .unwrap_or(0);
        seq = seq.wrapping_add(1);
        writer
            .write_message(topic, seq, ts, ts, &[bytes])
            .expect("write derived user frame");
    }
    // Isolate two scheduler trace records into their own chunk, then merge them
    // into one valid MCAP Message record whose payload is larger than
    // TRACE_RECORD_SIZE (keeping total chunk length, all MCAP offsets, and
    // framing intact). `completeness()` stays Finalized and user frames stay
    // playable while `reader.trace_records()` fails with BadTraceRecordLen.
    writer.flush_chunk().expect("flush user chunk");
    let mut trace_seq = 0u32;
    for item in reader.trace_records().expect("walk source trace").take(2) {
        let rec = item.expect("decode source trace record");
        writer
            .write_scheduler_trace(trace_seq, rec.fire_time_ns, rec.fire_time_ns, &rec)
            .expect("write trace record");
        trace_seq = trace_seq.wrapping_add(1);
    }
    assert_eq!(
        trace_seq, 2,
        "source bag must carry at least 2 trace records"
    );
    for att in reader.attachments().expect("read source attachments") {
        writer
            .write_attachment(&att.name, &att.media_type, 0, 0, &att.data)
            .expect("copy source attachment");
    }
    writer.finalize().expect("finalize");

    let mut raw = std::fs::read(&bad_trace).expect("read finalized bag");
    let mut pos = 8usize;
    let mut last_chunk_body = None;
    let mut data_end_body = None;
    while pos + 9 <= raw.len() {
        let op = raw[pos];
        let len = u64::from_le_bytes(raw[pos + 1..pos + 9].try_into().unwrap()) as usize;
        let body = pos + 9;
        if op == 0x06 && body + len <= raw.len() {
            last_chunk_body = Some((body, len));
        }
        if op == 0x0F && body + 4 <= raw.len() {
            data_end_body = Some(body);
            break;
        }
        pos = body + len;
    }
    let (body, _len) = last_chunk_body.expect("trace chunk present");
    raw[body + 24..body + 28].copy_from_slice(&0u32.to_le_bytes());
    let comp_len = u32::from_le_bytes(raw[body + 28..body + 32].try_into().unwrap()) as usize;
    let records_len = u64::from_le_bytes(
        raw[body + 32 + comp_len..body + 32 + comp_len + 8]
            .try_into()
            .unwrap(),
    );
    let first_rec = body + 32 + comp_len + 8;
    assert_eq!(
        raw[first_rec], 0x05,
        "expected Message opcode in trace chunk"
    );
    let merged_len = records_len - 9;
    raw[first_rec + 1..first_rec + 9].copy_from_slice(&merged_len.to_le_bytes());
    if let Some(de) = data_end_body {
        raw[de..de + 4].copy_from_slice(&0u32.to_le_bytes());
    }
    std::fs::write(&bad_trace, &raw).expect("write corrupted trace chunk");

    let info = run_cli(&["bag", "info", bad_trace.to_str().unwrap(), "--json"]);
    let json = parse_json(&info);
    assert_eq!(
        json["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    assert_eq!(
        json["replayability"]["resume_saved_window"]["status"],
        "unsupported"
    );
    assert_eq!(
        json["limiting_reason"]["code"],
        "unreadable_scheduler_trace"
    );
    assert_eq!(json["next_step"]["action"], "play_recorded_messages");
    assert!(
        !json["next_step"]["command"]
            .as_str()
            .unwrap_or("")
            .contains("--resim"),
        "must not recommend --resim all for unreadable trace: {}",
        json["next_step"]
    );

    let replay = run_cli(&["bag", "play", bad_trace.to_str().unwrap(), "--resim", "all"]);
    assert!(
        !replay.status.success(),
        "bag play --resim all must exit nonzero on undecodable scheduler trace"
    );
    assert_eq!(
        replay.status.code(),
        Some(2),
        "replay must exit 2 on undecodable scheduler trace: {}",
        String::from_utf8_lossy(&replay.stderr)
    );
}
