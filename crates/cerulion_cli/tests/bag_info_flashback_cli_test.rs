// SPDX-License-Identifier: AGPL-3.0-only
#![cfg(unix)]

use std::path::Path;
use std::process::Command;

use cerulion_bag::{
    BagReader, BagWriter, BagWriterConfig, TopicSchema, TraceRingRecord, SCHEDULER_TRACE_TOPIC,
};
use cerulion_cli_engine::bag_cmd::{read_flashback_manifest, FlashbackReading};
use cerulion_core::wire::WireHeader;

fn write_bag(path: &Path, capture: Option<&[u8]>, window_capture: bool) {
    let mut writer = BagWriter::create(path, BagWriterConfig::default(), &[]).unwrap();
    if window_capture {
        let coverage = cerulion_bagd::RecordCoverage {
            version: cerulion_bagd::RECORD_COVERAGE_VERSION,
            window_capture: true,
            ..Default::default()
        };
        writer
            .write_attachment(
                "__cerulion/record_coverage.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&coverage).unwrap(),
            )
            .unwrap();
    }
    if let Some(capture) = capture {
        writer
            .write_attachment(
                "__cerulion/flashback.json",
                "application/json",
                0,
                0,
                capture,
            )
            .unwrap();
    }
    writer.finalize().unwrap();
}

fn info(path: &Path) -> String {
    let mut command = offline_cli();
    let out = command.args(["bag", "info"]).arg(path).output().unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8(out.stdout).unwrap()
}

fn offline_cli() -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    command
        .env("CERULION_NETWORK", "off")
        .env("DO_NOT_TRACK", "1");
    command
}

#[test]
fn a_slice_without_the_source_trace_never_inherits_its_replay_verdict() {
    let dir = tempfile::tempdir().unwrap();
    let source = dir.path().join("source.mcap");
    let slice = dir.path().join("slice.mcap");
    let migrated = dir.path().join("migrated.mcap");
    let mut writer = BagWriter::create(
        &source,
        BagWriterConfig::default(),
        &[TopicSchema {
            topic: "/sensor".into(),
            schema_name: "sensor/Reading".into(),
            schema_hash: 0xabcd,
            wire_fixed_size: 41,
        }],
    )
    .unwrap();
    let manifest = br#"{
        "causes": [{"kind": "manual", "subject": "", "detail": "calibration"}],
        "causes_dropped": 4, "causes_dropped_exact": false,
        "anchor": {"resimmable": true, "resimmable_reason": "Run cerulion bag play <bag> --resim all."}
    }"#;
    writer
        .write_attachment(
            "__cerulion/flashback.json",
            "application/json",
            0,
            0,
            manifest,
        )
        .unwrap();
    writer.write_attachment(
        "graph.yaml", "application/yaml", 0, 0,
        b"name: legacy\nprefix: replaytest\nnodes:\n  - id: pub1\n    type: test_pub\n    policy:\n      depth: 4\n"
    ).unwrap();
    writer
        .write_scheduler_trace(
            0,
            100,
            100,
            &TraceRingRecord {
                step: 0,
                fire_time_ns: 100,
                duration_ns: 0,
                node_idx: 0,
                global_level: 0,
                record_type: 1,
                reserved: 0,
            },
        )
        .unwrap();
    let mut header = WireHeader::new(0xabcd, 1, 200);
    header.total_size = (WireHeader::SIZE + 1) as u32;
    writer
        .write_message("/sensor", 1, 200, 200, &[header.as_bytes(), &[7]])
        .unwrap();
    writer.finalize().unwrap();

    let original = info(&source);
    assert!(
        original.contains("recorded replay eligibility: yes (replay not run)"),
        "{original}"
    );
    assert!(
        original.contains("cerulion bag play <bag> --resim all"),
        "{original}"
    );
    let out = offline_cli()
        .args(["bag", "slice"])
        .arg(&source)
        .arg("-o")
        .arg(&slice)
        .args(["--t0", "200"])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );

    let topics = |path: &Path| {
        BagReader::open(path)
            .unwrap()
            .messages()
            .unwrap()
            .map(|message| message.unwrap().topic.to_string())
            .collect::<Vec<_>>()
    };
    assert_eq!(topics(&source), [SCHEDULER_TRACE_TOPIC, "/sensor"]);
    assert_eq!(topics(&slice), ["/sensor"]);
    assert_eq!(
        BagReader::open(&slice)
            .unwrap()
            .attachment("__cerulion/flashback.json")
            .unwrap()
            .unwrap()
            .data,
        manifest
    );
    let out = offline_cli()
        .args(["bag", "migrate"])
        .arg(&slice)
        .arg("-o")
        .arg(&migrated)
        .arg("--yes")
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert_eq!(topics(&migrated), ["/sensor"]);
    for path in [&slice, &migrated] {
        let reader = BagReader::open(path).unwrap();
        let FlashbackReading::SourceOnly(evidence) = read_flashback_manifest(&reader) else {
            panic!("a derived bag must mark copied Flashback evidence as source-only");
        };
        assert_eq!(evidence.anchor.unwrap().resimmable, Some(true));
        assert_eq!(
            (evidence.causes_dropped, evidence.causes_dropped_exact),
            (Some(4), Some(false))
        );
        let report = info(path);
        assert!(report.contains("flashback source capture:"), "{report}");
        assert!(report.contains("manual: calibration"), "{report}");
        assert!(
            report.contains("omitted distinct triggers: at least 1, at most 4"),
            "{report}"
        );
        assert!(
            report.contains("replay eligibility: unknown (manifest describes the source capture)"),
            "{report}"
        );
        assert!(!report.contains("eligibility: yes"), "{report}");
        assert!(!report.contains("--resim"), "{report}");
    }
}

#[test]
fn omitted_triggers_report_exact_counts_and_bounds_without_guessing() {
    let dir = tempfile::tempdir().unwrap();
    let cases: [(&[u8], &str); 6] = [
        (
            br#"{"causes_dropped":4,"causes_dropped_exact":true}"#,
            "omitted distinct triggers: 4 (exact)",
        ),
        (
            br#"{"causes_dropped":4,"causes_dropped_exact":false}"#,
            "omitted distinct triggers: at least 1, at most 4",
        ),
        (
            br#"{"causes_dropped":4}"#,
            "omitted distinct triggers: at least 1 (recorded count: 4; exactness unknown)",
        ),
        (
            br#"{"causes":[]}"#,
            "omitted distinct triggers: unknown (not recorded)",
        ),
        (
            br#"{"causes_dropped":"4","causes_dropped_exact":true,"anchor":{"resimmable":true}}"#,
            "omitted distinct triggers: unknown",
        ),
        (
            br#"{"causes_dropped":0,"causes_dropped_exact":false}"#,
            "omitted distinct triggers: unknown (recorded count: 0; exactness unknown)",
        ),
    ];
    for (idx, (manifest, expected)) in cases.into_iter().enumerate() {
        let bag = dir.path().join(format!("omissions-{idx}.mcap"));
        write_bag(&bag, Some(manifest), true);
        let report = info(&bag);
        assert!(
            report.lines().any(|line| line.trim() == expected),
            "{report}"
        );
        assert!(!report.contains("eligibility: yes"), "{report}");
    }
}

#[test]
fn a_standalone_capture_reports_each_trigger_and_its_recorded_replay_limit() {
    let dir = tempfile::tempdir().unwrap();
    let original = dir.path().join("original.mcap");
    let copy = dir.path().join("portable.mcap");
    write_bag(
        &original,
        Some(
            br#"{
            "seq": 3,
            "causes": [
                {"kind": "process_fault", "subject": "worker", "detail": "exited"},
                {"kind": "manual", "subject": "", "detail": "operator note\n\u001b"}
            ],
            "anchor": {
                "resimmable": false,
                "resimmable_reason": "No scheduler trace.",
                "per_rank": {"0": {"step": 7}}
            }
        }"#,
        ),
        true,
    );
    std::fs::write(original.with_extension("mcap.cause"), "sidecar-only note").unwrap();
    std::fs::copy(&original, &copy).unwrap();

    let expected = [
        "    process_fault [worker]: exited",
        "    manual: operator note\u{fffd}\u{fffd}",
        "  recorded replay eligibility: no",
        "  recorded reason: No scheduler trace.",
    ];
    for path in [&original, &copy] {
        let out = info(path);
        let lines: Vec<_> = out.lines().collect();
        for line in expected {
            assert!(lines.contains(&line), "{out}");
        }
        assert!(!out.contains("sidecar-only note"), "{out}");
    }
}

#[test]
fn a_positive_recorder_verdict_does_not_claim_replay_was_verified() {
    let dir = tempfile::tempdir().unwrap();
    let bag = dir.path().join("capture.mcap");
    write_bag(
        &bag,
        Some(
            br#"{
            "causes": [],
            "causes_dropped": 0, "causes_dropped_exact": true,
            "anchor": {"resimmable": true, "resimmable_reason": "Trace starts at step 0."}
        }"#,
        ),
        true,
    );
    let out = info(&bag);
    assert!(out.contains("capture triggers: none recorded"), "{out}");
    assert!(!out.contains("omitted distinct triggers"), "{out}");
    assert!(
        out.contains("recorded replay eligibility: yes (replay not run)"),
        "{out}"
    );
    assert!(
        out.contains("recorded reason: Trace starts at step 0."),
        "{out}"
    );
}

#[test]
fn missing_or_malformed_capture_evidence_does_not_mean_replay_is_ineligible() {
    let dir = tempfile::tempdir().unwrap();
    let cases: [(&str, Option<&[u8]>, &str); 3] = [
        (
            "legacy",
            Some(br#"{"span_ms": 2000, "anchor": {"embedded": true}}"#),
            "not recorded",
        ),
        ("missing", None, "capture manifest missing"),
        ("malformed", Some(b"{"), "MALFORMED"),
    ];
    for (name, attachment, detail) in cases {
        let bag = dir.path().join(format!("{name}.mcap"));
        write_bag(&bag, attachment, true);
        let out = info(&bag);
        assert!(out.contains("capture triggers: unknown"), "{out}");
        assert!(
            out.contains("recorded replay eligibility: unknown"),
            "{out}"
        );
        assert!(out.contains(detail), "{out}");
    }

    let bag = dir.path().join("no-reason.mcap");
    write_bag(&bag, Some(br#"{"anchor": {"resimmable": false}}"#), true);
    let out = info(&bag);
    assert!(
        out.lines()
            .any(|line| line == "  recorded replay eligibility: no"),
        "{out}"
    );
    assert!(
        out.contains("recorded reason: unknown (not recorded)"),
        "{out}"
    );

    let bag = dir.path().join("ordinary.mcap");
    write_bag(&bag, None, false);
    let out = info(&bag);
    assert!(!out.contains("capture triggers"), "{out}");
    assert!(!out.contains("recorded replay eligibility"), "{out}");
}

#[test]
fn an_unreadable_header_does_not_turn_a_manifest_into_current_file_evidence() {
    let dir = tempfile::tempdir().unwrap();
    let bag = dir.path().join("header-unreadable.mcap");
    write_bag(&bag, Some(br#"{"anchor":{"resimmable":true}}"#), false);
    let mut bytes = std::fs::read(&bag).unwrap();
    assert_eq!(bytes[8], 0x01);
    bytes[8] = 0x80;
    std::fs::write(&bag, bytes).unwrap();
    let reader = BagReader::open(&bag).unwrap();
    assert_eq!(
        read_flashback_manifest(&reader),
        FlashbackReading::HeaderUnreadable
    );
    let report = info(&bag);
    assert!(report.contains("MCAP header unreadable"), "{report}");
    assert!(
        report.contains("recorded replay eligibility: unknown"),
        "{report}"
    );
    assert!(!report.contains("eligibility: yes"), "{report}");
}
