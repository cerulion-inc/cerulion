// SPDX-License-Identifier: AGPL-3.0-only
#![cfg(unix)]

use std::path::Path;
use std::process::Command;

use cerulion_bag::{BagWriter, BagWriterConfig};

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
    let out = Command::new(env!("CARGO_BIN_EXE_cerulion"))
        .args(["bag", "info"])
        .arg(path)
        .env("CERULION_NETWORK", "off")
        .env("DO_NOT_TRACK", "1")
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8(out.stdout).unwrap()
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
            "anchor": {"resimmable": true, "resimmable_reason": "Trace starts at step 0."}
        }"#,
        ),
        true,
    );
    let out = info(&bag);
    assert!(out.contains("capture triggers: none recorded"), "{out}");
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
