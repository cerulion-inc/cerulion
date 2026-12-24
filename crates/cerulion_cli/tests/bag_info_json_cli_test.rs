// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end CLI tests for `cerulion bag info <BAG> --json`.
//!
//! Runs the real `cerulion` binary against real `.mcap` bags written with
//! `cerulion_bag::BagWriter` and verifies:
//! - JSON schema shape, version, field values, and allowed enums
//! - Flashback capture triggers, timestamps, evidence, and replayability
//! - Short runs without checkpoints still allow `rerun_from_start`
//! - Mid-run captures without checkpoints never claim `resume_saved_window`
//! - Unfinalized bags and missing files fail/report cleanly
//! - Human-readable `cerulion bag info <BAG>` output is unchanged without `--json`
//! - Output is deterministic across repeated invocations

#![cfg(unix)]

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
use cerulion_core::trace_ring::{TraceRingRecord, RECORD_TYPE_STEP_BOUNDARY};
use cerulion_core::wire::WireHeader;

fn bin() -> &'static str {
    env!("CARGO_BIN_EXE_cerulion")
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

fn valid_graph_yaml() -> &'static [u8] {
    b"name: trace-demo\nnodes:\n  - id: probe\n    type: probe_node\n    outputs:\n      - name: out\n        schema: geometry_msgs/Vector3\n"
}

fn valid_trace_manifest_rank0() -> &'static [u8] {
    br#"{"node_ids":["probe"]}"#
}

fn frame_bytes(seq: u32, ts_ns: u64, schema_hash: u64) -> Vec<u8> {
    let mut buf = vec![0u8; WireHeader::SIZE + 8];
    let mut hdr = WireHeader::new(schema_hash, seq, ts_ns);
    hdr.total_size = buf.len() as u32;
    hdr.write_to_buf(&mut buf);
    buf
}

fn write_bag(
    path: &Path,
    frames: &[(u32, u64)],
    trace_steps: &[u64],
    attachments: &[(&str, &str, &[u8])],
    finalize: bool,
) {
    let schema_hash = 0x0123_4567_89ab_cdef;
    let topics = vec![TopicSchema {
        topic: "/imu".to_string(),
        schema_name: "sensor_msgs/msg/Imu".to_string(),
        schema_hash,
        wire_fixed_size: 8,
    }];
    let mut writer =
        BagWriter::create(path, BagWriterConfig::default(), &topics).expect("create bag writer");
    for &(seq, ts) in frames {
        let data = frame_bytes(seq, ts, schema_hash);
        writer
            .write_message("/imu", seq, ts, ts, &[data.as_slice()])
            .expect("write frame");
    }
    for (idx, &step) in trace_steps.iter().enumerate() {
        let rec = TraceRingRecord {
            step,
            fire_time_ns: (step + 1) * 10_000_000,
            duration_ns: 0,
            node_idx: 0,
            global_level: 0,
            record_type: RECORD_TYPE_STEP_BOUNDARY,
            reserved: 0,
        };
        writer
            .write_scheduler_trace(idx as u32, rec.fire_time_ns, rec.fire_time_ns, &rec)
            .expect("write trace");
    }
    for &(name, media_type, bytes) in attachments {
        writer
            .write_attachment(name, media_type, 0, 0, bytes)
            .expect("write attachment");
    }
    if finalize {
        writer.finalize().expect("finalize bag");
    } else {
        // Drop without finalizing to simulate a torn/unfinalized bag.
        drop(writer);
    }
}

#[test]
fn flashback_mid_run_capture_with_checkpoint_reports_trigger_and_resume_supported() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let bag = tmp.path().join("flashback_mid_run.mcap");
    let flashback_json = serde_json::json!({
        "version": 1,
        "seq": 4,
        "pinned": true,
        "recorder": "flashback",
        "frames": 3,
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
            "nodes": 1,
            "complete": 1,
            "records": 1,
            "resimmable": true,
            "resim_covered_through_ns": 530_000_000u64,
            "resimmable_reason": "Capture carries a complete anchor and trace."
        }
    });
    write_bag(
        &bag,
        &[
            (1, 20_000_000_000),
            (2, 30_000_000_000),
            (3, 40_000_000_000),
        ],
        &[50, 51, 52],
        &[
            ("graph.yaml", "application/yaml", valid_graph_yaml()),
            (
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                valid_trace_manifest_rank0(),
            ),
            (
                "__cerulion/flashback.json",
                "application/json",
                flashback_json.to_string().as_bytes(),
            ),
        ],
        true,
    );

    let bag_str = bag.to_str().unwrap();
    let out = run_cli(&["bag", "info", bag_str, "--json"]);
    let json = parse_json(&out);

    assert_eq!(json["report_version"], 1);
    assert_eq!(json["kind"], "flashback_capture");
    assert_eq!(json["finalized"], true);
    assert_eq!(json["completeness"]["status"], "finalized");
    assert_eq!(json["summary"]["total_frames"], 3);
    assert_eq!(json["summary"]["topic_count"], 1);

    assert_eq!(json["trigger"]["status"], "known");
    assert_eq!(json["trigger"]["timestamp_ns"], 40_000_000_000u64);
    assert_eq!(json["trigger"]["timestamp_clock"], "recorder_clock");
    assert_eq!(json["trigger"]["causes"][0]["kind"], "monitor_verdict");
    assert_eq!(
        json["trigger"]["causes"][0]["subject"],
        "stalled:local:/cmd_vel"
    );
    assert_eq!(json["trigger"]["causes"][0]["detail"], "no frame for 500ms");
    assert_eq!(json["trigger"]["window"]["seq"], 4);
    assert_eq!(json["trigger"]["window"]["pinned"], true);
    assert_eq!(json["trigger"]["window"]["coverage_shortfall_ms"], 10000);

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
        "supported"
    );
    assert!(json["limiting_reason"].is_null());
    assert_eq!(json["next_step"]["action"], "resim_verify");
    assert!(json["next_step"]["command"]
        .as_str()
        .unwrap()
        .contains("--resim all --verify"));
    assert!(!json["evidence"].as_array().unwrap().is_empty());
    assert!(!json["unknowns"].as_array().unwrap().is_empty());

    // Determinism: a second run produces byte-for-byte identical JSON.
    let out2 = run_cli(&["bag", "info", bag_str, "--json"]);
    assert_eq!(out.stdout, out2.stdout);
}

#[test]
fn short_flashback_without_checkpoint_supports_rerun_from_start() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let bag = tmp.path().join("short_run.mcap");
    let flashback_json = serde_json::json!({
        "version": 1,
        "seq": 1,
        "pinned": false,
        "frames": 2,
        "span_ms": 2000,
        "achieved_span_ms": 2000,
        "coverage_shortfall_ms": 0,
        "floor_ns": 0,
        "achieved_from_ns": 0,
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
    write_bag(
        &bag,
        &[(1, 1_000_000_000), (2, 2_000_000_000)],
        &[0, 1, 2],
        &[
            ("graph.yaml", "application/yaml", valid_graph_yaml()),
            (
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                valid_trace_manifest_rank0(),
            ),
            (
                "__cerulion/flashback.json",
                "application/json",
                flashback_json.to_string().as_bytes(),
            ),
        ],
        true,
    );

    let out = run_cli(&["bag", "info", bag.to_str().unwrap(), "--json"]);
    let json = parse_json(&out);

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
    assert_eq!(json["next_step"]["action"], "resim_verify");
}

#[test]
fn mid_run_flashback_without_checkpoint_reports_limiting_reason_and_play_next_step() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let bag = tmp.path().join("mid_run_no_ckpt.mcap");
    let flashback_json = serde_json::json!({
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
            "resimmable_reason": "No checkpoint available for step 100."
        }
    });
    write_bag(
        &bag,
        &[(1, 50_000_000_000), (2, 60_000_000_000)],
        &[100, 101],
        &[
            ("graph.yaml", "application/yaml", valid_graph_yaml()),
            (
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                valid_trace_manifest_rank0(),
            ),
            (
                "__cerulion/flashback.json",
                "application/json",
                flashback_json.to_string().as_bytes(),
            ),
        ],
        true,
    );

    let out = run_cli(&["bag", "info", bag.to_str().unwrap(), "--json"]);
    let json = parse_json(&out);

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
    assert_eq!(json["limiting_reason"]["code"], "no_checkpoint");
    assert_eq!(json["next_step"]["action"], "play_recorded_messages");
}

#[test]
fn bare_topic_recording_and_unfinalized_bag_and_missing_file() {
    let tmp = tempfile::tempdir().expect("tempdir");

    // 1. Bare topic recording (no graph.yaml, no trace)
    let bare = tmp.path().join("bare.mcap");
    write_bag(&bare, &[(1, 1000), (2, 2000)], &[], &[], true);
    let out = run_cli(&["bag", "info", bare.to_str().unwrap(), "--json"]);
    let json = parse_json(&out);
    assert_eq!(json["kind"], "recording");
    assert_eq!(json["trigger"]["status"], "not_applicable");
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

    // 2. Human-readable output without --json matches bag_cmd::bag_info byte-for-byte.
    let human_cli = run_cli(&["bag", "info", bare.to_str().unwrap()]);
    assert!(human_cli.status.success());
    let human_engine =
        cerulion_cli_engine::bag_cmd::bag_info(&bare, None).expect("engine bag_info");
    assert_eq!(
        String::from_utf8(human_cli.stdout).unwrap(),
        human_engine,
        "human-readable output must stay byte-for-byte identical"
    );

    // 3. Unfinalized bag
    let torn = tmp.path().join("torn.mcap");
    write_bag(&torn, &[(1, 1000)], &[], &[], false);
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

    // 4. Missing bag file: non-zero exit, stderr error, empty stdout.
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
fn legacy_fuse_key_in_recorded_graph_yaml_is_accepted() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let bag = tmp.path().join("legacy_fuse.mcap");
    let legacy_graph = b"name: legacy-demo\nnodes:\n  - id: probe\n    type: probe_node\n    fuse:\n      max_consecutive_panics: 3\n    outputs:\n      - name: out\n        schema: geometry_msgs/Vector3\n";
    write_bag(
        &bag,
        &[(1, 10_000_000), (2, 20_000_000)],
        &[0, 1],
        &[
            ("graph.yaml", "application/yaml", legacy_graph),
            (
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                valid_trace_manifest_rank0(),
            ),
        ],
        true,
    );

    let out = run_cli(&["bag", "info", bag.to_str().unwrap(), "--json"]);
    let json = parse_json(&out);
    assert_eq!(
        json["replayability"]["rerun_from_start"]["status"],
        "supported"
    );
    assert!(json["limiting_reason"].is_null());

    // Without a worker trace manifest, re-execution must be reported unsupported.
    let no_manifest = tmp.path().join("no_trace_manifest.mcap");
    write_bag(
        &no_manifest,
        &[(1, 10_000_000), (2, 20_000_000)],
        &[0, 1],
        &[("graph.yaml", "application/yaml", valid_graph_yaml())],
        true,
    );
    let out_nm = run_cli(&["bag", "info", no_manifest.to_str().unwrap(), "--json"]);
    let json_nm = parse_json(&out_nm);
    assert_eq!(
        json_nm["replayability"]["rerun_from_start"]["status"],
        "unsupported"
    );
    assert_eq!(json_nm["limiting_reason"]["code"], "missing_trace_manifest");
}
