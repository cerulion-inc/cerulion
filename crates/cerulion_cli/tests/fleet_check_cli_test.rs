// SPDX-License-Identifier: AGPL-3.0-only
//! Handwritten qualification vectors through the installed command shape.

use serde_json::{json, Value};
use std::process::{Command, Output};

const BUILD: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

fn inventory() -> Value {
    json!({"version":1,"pairs":[
        {"model":"rotary","firmware":"2","expect":"pass"},
        {"model":"rotary","firmware":"1","expect":"refuse"}
    ]})
}

fn evidence() -> Value {
    json!({"version":1,"receipts":[
        {"job":"retired","run_id":"run-1","build_id":BUILD,"model":"rotary","firmware":"1",
         "observed_model":"rotary","observed_firmware":"1","status":"refuse","commands":0},
        {"job":"drive","run_id":"run-1","build_id":BUILD,"model":"rotary","firmware":"2",
         "observed_model":"rotary","observed_firmware":"2","status":"pass","commands":9}
    ]})
}

fn invoke(pairs: &str, results: &str, run: &str, build: &str, json: bool) -> Output {
    let dir = tempfile::tempdir().unwrap();
    let inv = dir.path().join("fleet.json");
    let file = dir.path().join("fleet results.json");
    std::fs::write(&inv, pairs).unwrap();
    std::fs::write(&file, results).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    command
        .env_clear()
        .env("HOME", dir.path())
        .env("CERULION_NETWORK", "off")
        .current_dir(dir.path())
        .args([
            "fleet",
            "check",
            "--inventory",
            "fleet.json",
            "--evidence",
            "fleet results.json",
            "--run-id",
            run,
            "--build-id",
            build,
        ]);
    if json {
        command.arg("--json");
    }
    let out = command.output().unwrap();
    assert_eq!(std::fs::read_to_string(inv).unwrap(), pairs);
    assert_eq!(std::fs::read_to_string(file).unwrap(), results);
    assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 2);
    out
}

fn check(results: &Value, code: i32) -> Value {
    check_snapshot(&inventory(), results, code)
}

fn check_snapshot(pairs: &Value, results: &Value, code: i32) -> Value {
    let out = invoke(
        &pairs.to_string(),
        &results.to_string(),
        "run-1",
        BUILD,
        true,
    );
    assert_eq!(out.status.code(), Some(code), "{out:?}");
    assert!(out.stderr.is_empty(), "{out:?}");
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(report["ok"], code == 0, "{report}");
    report
}

#[test]
fn distinguishes_withdrawal_from_support_in_inventory_order() {
    let mut results = evidence();
    let mut extra = results["receipts"][1].clone();
    extra["job"] = json!("drive_again");
    results["receipts"].as_array_mut().unwrap().push(extra);
    assert_eq!(
        check(&results, 0),
        json!({
            "version":1,"ok":true,"run_id":"run-1","build_id":BUILD,"checks":[
                {"model":"rotary","firmware":"2","expect":"pass","state":"verified","reason":"Passed with commands"},
                {"model":"rotary","firmware":"1","expect":"refuse","state":"verified","reason":"Refused without commands"}
            ],"errors":[]
        })
    );
    let human = invoke(
        &inventory().to_string(),
        &results.to_string(),
        "run-1",
        BUILD,
        false,
    );
    assert!(human.status.success());
    let text = String::from_utf8(human.stdout).unwrap();
    for fragment in [
        "v1 model-only",
        "run-1",
        BUILD,
        "rotary 2",
        "rotary 1",
        "Refused without commands",
    ] {
        assert!(text.contains(fragment), "{text}");
    }
}

fn units() -> (Value, Value) {
    let pairs = json!({"version":2,"pairs":[
        {"unit":"west","model":"rotary","firmware":"2","expect":"pass"},
        {"unit":"east","model":"rotary","firmware":"2","expect":"pass"}
    ]});
    let results = json!({"version":2,"receipts":[
        {"job":"east-test","run_id":"run-1","build_id":BUILD,"unit":"east","model":"rotary","firmware":"2",
         "observed_unit":"east","observed_model":"rotary","observed_firmware":"2","status":"pass","commands":1},
        {"job":"west-test","run_id":"run-1","build_id":BUILD,"unit":"west","model":"rotary","firmware":"2",
         "observed_unit":"west","observed_model":"rotary","observed_firmware":"2","status":"pass","commands":1}
    ]});
    (pairs, results)
}

#[test]
fn independent_decisions_check_order_length_and_missing_observations() {
    let (mut pairs, mut jobs) = units();
    pairs["pairs"][0]["expected_decisions"] = json!(["adjust", "review", "ok"]);
    let report = check_snapshot(&pairs, &jobs, 1);
    assert_eq!(report["checks"][1]["state"], "verified");
    assert!(report["checks"][0]["reason"]
        .as_str()
        .unwrap()
        .contains("recorded 0"));
    for labels in [
        json!(["adjust", "ok", "review"]),
        json!(["adjust", "review"]),
        json!(["adjust", "review", "ok", "ok"]),
    ] {
        jobs["receipts"][1]["decisions"] = labels;
        check_snapshot(&pairs, &jobs, 1);
    }
    jobs["receipts"][1]["decisions"] = json!(["adjust", "review", "ok"]);
    check_snapshot(&pairs, &jobs, 0);
    pairs["pairs"][0]["expect"] = json!("refuse");
    assert!(
        invoke(&pairs.to_string(), &jobs.to_string(), "run-1", BUILD, true)
            .stdout
            .is_empty()
    );
}

#[test]
#[cfg(unix)]
fn a_marker_blocks_old_complete_snapshots_before_and_during_a_check() {
    let dir = tempfile::tempdir().unwrap();
    let (pairs, jobs) = units();
    std::fs::write(dir.path().join("fleet.json"), pairs.to_string()).unwrap();
    let out = Command::new("python3")
        .current_dir(dir.path())
        .env_clear()
        .env("PATH", std::env::var_os("PATH").unwrap())
        .env("HOME", dir.path())
        .env("CERULION_NETWORK", "off")
        .args([
            "-I",
            "-c",
            r#"
import errno, os, subprocess, sys, time
from pathlib import Path
data = sys.argv[1].encode()
cmd = sys.argv[2:]
marker, evidence = Path(".in-progress"), Path("results.json")
evidence.write_bytes(data)
assert subprocess.run(cmd, capture_output=True, timeout=5).returncode == 0
for create in [marker.touch, marker.mkdir, lambda: marker.symlink_to("missing")]:
    create()
    p = subprocess.run(cmd, capture_output=True, timeout=5)
    assert p.returncode != 0 and not p.stdout and b".in-progress" in p.stderr, p
    marker.rmdir() if marker.is_dir() else marker.unlink()

# The FIFO writer can only open after the reader passed the first guard.
evidence.unlink()
os.mkfifo(evidence)
p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
try:
    for _ in range(500):
        try:
            fd = os.open(evidence, os.O_WRONLY | os.O_NONBLOCK)
            break
        except OSError as exc:
            assert exc.errno == errno.ENXIO
            time.sleep(.01)
    else:
        raise AssertionError("checker never opened the evidence")
    with os.fdopen(fd, "wb") as f:
        marker.touch()
        f.write(data)
    stdout, stderr = p.communicate(timeout=5)
    assert p.returncode != 0 and not stdout and b".in-progress" in stderr, (stdout, stderr)
finally:
    if p.poll() is None:
        p.kill()
        p.wait(timeout=5)
"#,
        ])
        .arg(jobs.to_string())
        .arg(env!("CARGO_BIN_EXE_cerulion"))
        .args([
            "fleet",
            "check",
            "--inventory",
            "fleet.json",
            "--evidence",
            "results.json",
            "--run-id",
            "run-1",
            "--build-id",
            BUILD,
            "--json",
        ])
        .output()
        .unwrap();
    assert!(out.status.success(), "{out:?}");
}

#[test]
fn identical_models_need_independent_unit_receipts() {
    let (pairs, mut results) = units();
    let report = check_snapshot(&pairs, &results, 0);
    assert_eq!(report["version"], 2);
    assert_eq!(
        report["checks"][0],
        json!({"unit":"west","model":"rotary","firmware":"2",
        "expect":"pass","state":"verified","reason":"Passed with commands"})
    );
    assert_eq!(report["checks"][1]["unit"], "east");
    results["receipts"].as_array_mut().unwrap().pop();
    let partial = check_snapshot(&pairs, &results, 1);
    assert_eq!(partial["checks"][0]["unit"], "west");
    assert_eq!(partial["checks"][0]["state"], "missing");
    assert_eq!(partial["checks"][1]["state"], "verified");
    let out = invoke(
        &pairs.to_string(),
        &results.to_string(),
        "run-1",
        BUILD,
        false,
    );
    assert_eq!(out.status.code(), Some(1));
    let text = String::from_utf8(out.stdout).unwrap();
    assert!(
        text.lines()
            .any(|line| line.contains("west") && line.contains("missing") && line.contains("Run")),
        "{text}"
    );
}

#[test]
fn a_wrong_unit_fails_the_requested_case_even_beside_a_good_job() {
    let (pairs, mut results) = units();
    let mut swapped = results["receipts"][1].clone();
    swapped["job"] = json!("swap");
    swapped["observed_unit"] = json!("east");
    results["receipts"].as_array_mut().unwrap().push(swapped);
    let report = check_snapshot(&pairs, &results, 1);
    let west = &report["checks"][0];
    assert_eq!(west["unit"], "west");
    assert_eq!(west["state"], "failed");
    let reason = west["reason"].as_str().unwrap();
    for fragment in ["west", "east", "swap", "rerun"] {
        assert!(reason.contains(fragment), "{reason}");
    }
    assert_eq!(report["checks"][1]["state"], "verified");
    results["receipts"][2]["unit"] = json!("north");
    let report = check_snapshot(&pairs, &results, 1);
    assert!(report["errors"][0].as_str().unwrap().contains("north"));
}

#[test]
fn one_unit_can_require_different_firmware_outcomes() {
    let mut pairs = inventory();
    let mut results = evidence();
    pairs["version"] = json!(2);
    results["version"] = json!(2);
    for pair in pairs["pairs"].as_array_mut().unwrap() {
        pair["unit"] = json!("west");
    }
    for job in results["receipts"].as_array_mut().unwrap() {
        job["unit"] = json!("west");
        job["observed_unit"] = json!("west");
    }
    let report = check_snapshot(&pairs, &results, 0);
    assert_eq!(report["checks"][1]["expect"], "refuse");
    assert_eq!(report["checks"][1]["reason"], "Refused without commands");
    results["receipts"][0]["observed_unit"] = Value::Null;
    results["receipts"][0]["status"] = json!("unverified");
    let report = check_snapshot(&pairs, &results, 1);
    assert_eq!(report["checks"][0]["state"], "verified");
    assert_eq!(report["checks"][1]["state"], "unverified");
}

fn reject(pairs: &Value, results: &Value) {
    let out = invoke(
        &pairs.to_string(),
        &results.to_string(),
        "run-1",
        BUILD,
        true,
    );
    assert_eq!(out.status.code(), Some(1), "{out:?}");
    assert!(out.stdout.is_empty() && !out.stderr.is_empty(), "{out:?}");
}

#[test]
fn only_unverified_jobs_allow_an_explicit_unknown_command_count() {
    let (pairs, mut results) = units();
    results["receipts"][0]["commands"] = Value::Null;
    for status in ["pass", "refuse", "fail"] {
        results["receipts"][0]["status"] = json!(status);
        reject(&pairs, &results);
    }
    results["receipts"][0]["status"] = json!("unverified");
    for count in [Value::Null, json!(0), json!(7)] {
        results["receipts"][0]["commands"] = count;
        let report = check_snapshot(&pairs, &results, 1);
        let row = &report["checks"][1];
        assert_eq!(row["state"], "unverified");
        assert!(row["reason"]
            .as_str()
            .unwrap()
            .contains("Command count unknown"));
    }
    results["receipts"][0]
        .as_object_mut()
        .unwrap()
        .remove("commands");
    reject(&pairs, &results);
}

#[test]
fn reused_jobs_and_stale_unit_evidence_block_coverage() {
    let (pairs, mut results) = units();
    results["receipts"][1]["run_id"] = json!("previous");
    let report = check_snapshot(&pairs, &results, 1);
    assert_eq!(report["checks"][0]["state"], "failed");
    assert_eq!(report["checks"][1]["state"], "verified");
    let (_, mut results) = units();
    results["receipts"][1]["job"] = json!("east-test");
    let report = check_snapshot(&pairs, &results, 1);
    assert_eq!(report["checks"][0]["state"], "failed");
    assert_eq!(report["checks"][1]["state"], "failed");
    assert!(report["errors"][0].as_str().unwrap().contains("east-test"));
}

#[test]
fn unit_fields_are_mandatory_in_v2_and_forbidden_in_v1() {
    let (pairs, results) = units();
    reject(&pairs, &evidence());
    reject(&inventory(), &results);
    let mut duplicate = pairs.clone();
    duplicate["pairs"][1]["unit"] = json!("west");
    reject(&duplicate, &results);
    let mut missing = pairs.clone();
    missing["pairs"][0].as_object_mut().unwrap().remove("unit");
    reject(&missing, &results);
    for field in ["unit", "observed_unit"] {
        let mut missing = results.clone();
        missing["receipts"][1]
            .as_object_mut()
            .unwrap()
            .remove(field);
        missing["receipts"][1]["status"] = json!("unverified");
        reject(&pairs, &missing);
        for value in [
            Value::Null,
            json!(""),
            json!("a/b"),
            json!("x".repeat(129)),
            json!(1),
        ] {
            let mut bad = results.clone();
            bad["receipts"][0][field] = value;
            reject(&pairs, &bad);
        }
        for value in [Value::Null, json!("west")] {
            let mut bad = evidence();
            bad["receipts"][0][field] = value;
            reject(&inventory(), &bad);
        }
    }
    let mut bad = inventory();
    bad["pairs"][0]["unit"] = json!("west");
    reject(&bad, &evidence());
}

#[test]
fn a_partial_snapshot_reports_the_missing_pair_and_verified_withdrawal_verbatim() {
    let mut results = evidence();
    results["receipts"].as_array_mut().unwrap().pop();
    let run = || {
        invoke(
            &inventory().to_string(),
            &results.to_string(),
            "run-1",
            BUILD,
            true,
        )
    };
    let first = run();
    assert_eq!(first.status.code(), Some(1));
    assert_eq!(
        serde_json::from_slice::<Value>(&first.stdout).unwrap(),
        json!({
            "version":1,"ok":false,"run_id":"run-1","build_id":BUILD,"checks":[
                {"model":"rotary","firmware":"2","expect":"pass","state":"missing","reason":"No receipt"},
                {"model":"rotary","firmware":"1","expect":"refuse","state":"verified","reason":"Refused without commands"}
            ],"errors":[]
        })
    );
    assert_eq!(first.stdout, run().stdout);
}

#[test]
fn reports_all_missing_pairs_and_never_credits_the_wrong_identity() {
    let mut results = evidence();
    results["receipts"] = json!([]);
    let report = check(&results, 1);
    assert_eq!(report["checks"][0]["state"], "missing");
    assert_eq!(report["checks"][1]["state"], "missing");
    let mut results = evidence();
    results["receipts"][0]["status"] = json!("unverified");
    results["receipts"][0]["observed_model"] = Value::Null;
    results["receipts"][0]["observed_firmware"] = Value::Null;
    results["receipts"][1]["observed_firmware"] = json!("1");
    let report = check(&results, 1);
    assert_eq!(report["checks"][0]["state"], "failed");
    assert!(report["checks"][0]["reason"]
        .as_str()
        .unwrap()
        .contains("rotary 1"));
    assert_eq!(report["checks"][1]["state"], "unverified");
}

#[test]
fn a_good_job_never_hides_a_bad_one_in_either_order() {
    for (index, field, value, state) in [
        (1, "run_id", json!("old"), "failed"),
        (1, "build_id", json!("a".repeat(64)), "failed"),
        (1, "observed_model", json!("table"), "failed"),
        (1, "status", json!("refuse"), "failed"),
        (1, "status", json!("fail"), "failed"),
        (1, "status", json!("unverified"), "unverified"),
        (1, "commands", json!(0), "failed"),
        (0, "status", json!("pass"), "failed"),
        (0, "commands", json!(1), "failed"),
    ] {
        let mut results = evidence();
        let jobs = results["receipts"].as_array_mut().unwrap();
        let mut bad = jobs[index].clone();
        bad["job"] = json!("bad");
        bad[field] = value;
        jobs.push(bad);
        let report = check(&results, 1);
        let row = &report["checks"][1 - index];
        assert_eq!(row["state"], state, "{report}");
        assert!(row["reason"].as_str().unwrap().contains("bad"), "{report}");
        results["receipts"].as_array_mut().unwrap().reverse();
        assert_eq!(check(&results, 1), report);
    }
}

#[test]
fn unknown_pairs_and_reused_jobs_invalidate_complete_coverage() {
    let mut results = evidence();
    let mut unknown = results["receipts"][1].clone();
    unknown["job"] = json!("extra");
    unknown["firmware"] = json!("3");
    results["receipts"].as_array_mut().unwrap().push(unknown);
    let report = check(&results, 1);
    assert!(report["errors"][0].as_str().unwrap().contains("rotary 3"));
    let mut results = evidence();
    results["receipts"][0]["job"] = json!("drive");
    let report = check(&results, 1);
    assert!(report["errors"][0].as_str().unwrap().contains("drive"));
    assert_eq!(report["checks"][0]["state"], "failed");
    assert_eq!(report["checks"][1]["state"], "failed");
}

#[test]
fn rejects_empty_malformed_or_ambiguous_inputs_without_a_success_report() {
    let inv = inventory().to_string();
    let jobs = evidence().to_string();
    let reject = |i: &str, e: &str, run: &str, build: &str| {
        let out = invoke(i, e, run, build, true);
        assert_eq!(out.status.code(), Some(1), "{out:?}");
        assert!(out.stdout.is_empty() && !out.stderr.is_empty(), "{out:?}");
    };
    for input in [
        String::new(),
        r#"{"version":1,"pairs":[]}"#.into(),
        inv.replace("\"version\":1", "\"version\":1,\"version\":1"),
        inv.replace("\"pass\"", r#"{"pass":null}"#),
        inv.replace("\"version\":1", "\"version\":1.0"),
        inv.replace("\"expect\"", "\"extra\":0,\"expect\""),
        inv.replace("\"1\"", "1"),
        inv.replace("\"1\"", "\"2\""),
        inv.replace("\"1\"", "\"2\"").replace("refuse", "pass"),
        json!([1, inventory()["pairs"]]).to_string(),
        json!({"version":1,"pairs":[["rotary","2","pass"]]}).to_string(),
    ] {
        reject(&input, &jobs, "run-1", BUILD);
    }
    for input in [
        String::new(),
        format!("{jobs} false"),
        jobs.replace("\"version\":1", "\"version\":2"),
        jobs.replace("\"commands\":9", "\"commands\":-1"),
        jobs.replace("\"commands\":9", "\"commands\":1.5"),
        jobs.replace("\"commands\":9", "\"commands\":18446744073709551616"),
        jobs.replace("\"job\"", "\"extra\":0,\"job\""),
        jobs.replace("drive", "bad job"),
        jobs.replace("drive", &"a".repeat(129)),
        jobs.replace("\"pass\"", "\"error\""),
        jobs.replace(BUILD, &BUILD.to_uppercase()),
        jobs.replace("\"observed_model\":\"rotary\",", "")
            .replace("pass", "unverified"),
        jobs.replace("\"observed_model\":\"rotary\"", "\"observed_model\":null"),
    ] {
        reject(&inv, &input, "run-1", BUILD);
    }
    for run in ["", "µ", "run/1"] {
        reject(&inv, &jobs, run, BUILD);
    }
    for build in ["", "abc", &"g".repeat(64), &BUILD.to_uppercase()] {
        reject(&inv, &jobs, "run-1", build);
    }
}

#[test]
fn a_failure_never_hides_an_unresolved_attempt_in_recovery_advice() {
    let (pairs, mut results) = units();
    let mut lost = results["receipts"][1].clone();
    lost["status"] = json!("unverified");
    lost["commands"] = Value::Null;
    lost["job"] = json!("lost");
    let check_advice = |results: &Value| {
        let report = check_snapshot(&pairs, results, 1);
        let row = &report["checks"][0];
        assert_eq!(row["state"], "failed");
        let reason = row["reason"].as_str().unwrap();
        assert!(
            reason.contains("reconcile") && !reason.contains("rerun"),
            "{reason}"
        );
    };
    results["receipts"][1]["status"] = json!("fail");
    results["receipts"]
        .as_array_mut()
        .unwrap()
        .push(lost.clone());
    check_advice(&results);
    results["receipts"].as_array_mut().unwrap().reverse();
    check_advice(&results);
    lost["observed_unit"] = json!("east");
    results["receipts"] = json!([lost]);
    check_advice(&results);
    let report = check_snapshot(&pairs, &results, 1);
    assert!(report["checks"][1]["reason"]
        .as_str()
        .unwrap()
        .contains("reconcile"));
}

#[test]
#[cfg(unix)]
fn an_unwritable_report_is_a_command_error_in_either_format() {
    let root = tempfile::tempdir().unwrap();
    let inv = root.path().join("inventory.json");
    std::fs::write(&inv, inventory().to_string()).unwrap();
    std::fs::write(root.path().join("results.json"), evidence().to_string()).unwrap();
    for json in [false, true] {
        let (writer, reader) = std::os::unix::net::UnixStream::pair().unwrap();
        drop(reader);
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion"));
        cmd.env_clear()
            .env("HOME", root.path())
            .env("CERULION_NETWORK", "off")
            .current_dir(root.path())
            .args([
                "fleet",
                "check",
                "--inventory",
                "inventory.json",
                "--evidence",
                "results.json",
                "--run-id",
                "run-1",
                "--build-id",
                BUILD,
            ])
            .stdout(std::os::fd::OwnedFd::from(writer));
        if json {
            cmd.arg("--json");
        }
        let out = cmd.output().unwrap();
        assert_eq!(out.status.code(), Some(1), "{out:?}");
        assert!(String::from_utf8_lossy(&out.stderr).contains("cannot write fleet report"));
    }
}

#[test]
fn library_callers_cannot_accept_an_unfinished_snapshot() {
    let root = tempfile::tempdir().unwrap();
    let inv = root.path().join("inventory.json");
    let results = root.path().join("results.json");
    std::fs::write(&inv, inventory().to_string()).unwrap();
    std::fs::write(&results, evidence().to_string()).unwrap();
    let check = || cerulion_cli_engine::fleet::check(&inv, &results, "run-1", BUILD);
    assert!(check().unwrap().ok);
    std::fs::write(root.path().join(".in-progress"), "").unwrap();
    assert!(check().is_err());
}
