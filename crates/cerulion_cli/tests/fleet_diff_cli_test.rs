// SPDX-License-Identifier: AGPL-3.0-only
//! Compare real local snapshots after their declared source files are gone.
#![cfg(unix)]

use serde_json::{json, Value};
use std::fs;
use std::os::unix::fs::symlink;
use std::path::Path;
use std::process::{Command, Output};

fn cli(root: &Path) -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    cmd.current_dir(root)
        .env_clear()
        .env("HOME", root)
        .env("CERULION_NETWORK", "off")
        .env("PATH", std::env::var_os("PATH").unwrap())
        .arg("fleet");
    cmd
}

fn read(file: &Path) -> Value {
    serde_json::from_slice(&fs::read(file).unwrap()).unwrap()
}

fn collect(root: &Path, run: &str, units: &[&str], files: &[&str]) {
    let name = if run == "again" { "old" } else { run };
    let pairs: Vec<_> = units
        .iter()
        .map(|unit| {
            json!({
                "unit":unit,"model":"arm","firmware":"1",
                "expect":if run == "withdraw" { "refuse" } else { "pass" }
            })
        })
        .collect();
    fs::write(
        root.join("fleet.json"),
        json!({"version":2,"pairs":pairs}).to_string(),
    )
    .unwrap();
    fs::write(root.join("list.json"), json!(files).to_string()).unwrap();
    for file in files {
        fs::write(root.join(file), name).unwrap();
    }
    fs::write(
        root.join("test.py"),
        r#"
import os, sys
from cerulion_fleet import record
unit = os.environ["FLEET_UNIT"]
status = {"west":"fail", "east":"unverified"}.get(unit, "pass") if sys.argv[1]=="new" else "pass"
if sys.argv[1] == "withdraw": status = "refuse"
if sys.argv[1] == "swap" and unit == "west":
    record(unit="north", model="arm", firmware="1", status="fail", commands=0)
else:
    record(unit=unit, model="arm", firmware="1", status=status, commands=int(status!="refuse"))
"#,
    )
    .unwrap();
    let mut cmd = cli(root);
    cmd.args([
        "test",
        "--inputs",
        "list.json",
        "--runtime-id",
        &format!("runtime-{name}"),
        "--run-id",
        run,
        "--out",
        run,
    ]);
    if name == "new" {
        cmd.args(["--unit", "west", "--unit", "east", "--unit", "added"]);
    }
    let out = cmd
        .args(["--", "python3", "test.py", name])
        .output()
        .unwrap();
    assert_eq!(
        out.status.code(),
        Some(i32::from(matches!(name, "new" | "swap"))),
        "{out:?}"
    );
    for file in files
        .iter()
        .copied()
        .chain(["list.json", "fleet.json", "test.py"])
    {
        fs::remove_file(root.join(file)).unwrap();
    }
}

fn diff(root: &Path, old: &str, new: &str, code: i32) -> Output {
    let out = cli(root)
        .args(["diff", "--baseline", old, "--candidate", new, "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(code), "{out:?}");
    if code == 2 {
        assert!(out.stdout.is_empty(), "{out:?}");
        assert!(!out.stderr.is_empty());
        assert!(!out.stderr.contains(&27));
    } else {
        assert!(out.stderr.is_empty(), "{out:?}");
    }
    out
}

fn handoff(root: &Path, candidate: &str, recovery: &str, code: i32) -> Value {
    let out = cli(root)
        .args([
            "diff",
            "--baseline",
            "old",
            "--candidate",
            candidate,
            "--recovery",
            recovery,
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(code), "{out:?}");
    if code == 2 {
        assert!(out.stdout.is_empty() && !out.stderr.is_empty());
        return Value::Null;
    }
    assert!(out.stderr.is_empty(), "{out:?}");
    serde_json::from_slice(&out.stdout).unwrap()
}

#[test]
fn passing_cases_can_change_behavior_and_identical_builds_can_fail_recovery() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    for run in ["old", "again", "swap"] {
        collect(root, run, &["west"], &["rule"]);
    }
    let record = |run: &str, labels: Value| {
        let path = root.join(run).join("fleet-results.json");
        let mut data = read(&path);
        data["receipts"][0]["decisions"] = labels;
        fs::write(path, data.to_string()).unwrap();
    };
    record("old", json!(["ok", "review"]));
    let missing = handoff(root, "swap", "again", 1);
    assert_eq!(
        missing["recovery"]["cases"][0]["baseline"]["receipt"]["decisions"],
        json!(["ok", "review"])
    );
    assert!(missing.get("decision_changes").is_none());
    assert_eq!(
        missing["recovery"]["decision_changes"][0]["after"],
        json!([])
    );
    record("again", json!(["ok", "ok"]));
    let drift = handoff(root, "swap", "again", 1);
    assert_eq!(drift["recovery"]["ok"], true);
    assert_eq!(drift["recovery"]["matches_baseline"], true);
    assert_eq!(drift["recovery"]["restored"], false);
    let report: Value = serde_json::from_slice(&diff(root, "old", "again", 0).stdout).unwrap();
    assert_eq!(report["cases"], json!([]));
    assert_eq!(
        report["decision_changes"],
        json!([{
            "unit":"west","model":"arm","firmware":"1",
            "before":["ok","review"],"after":["ok","ok"]
        }])
    );
    record("again", json!(["ok", "review"]));
    assert_eq!(
        handoff(root, "swap", "again", 0)["recovery"]["decision_changes"],
        json!([])
    );
    for bad in [
        Value::Null,
        json!([]),
        json!(["."]),
        json!(["a b"]),
        json!(["x".repeat(65)]),
        json!(vec!["ok"; 65]),
    ] {
        record("again", bad);
        diff(root, "old", "again", 2);
    }
}

#[test]
fn recovery_joins_all_three_runs_by_case_and_requires_the_exact_verified_build() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    for run in ["old", "again", "withdraw"] {
        collect(root, run, &["west", "east", "north"], &["routes.json"]);
    }
    collect(root, "swap", &["north", "east", "west"], &["routes.json"]);
    let mut report = handoff(root, "swap", "again", 0);
    let recovery = report.as_object_mut().unwrap().remove("recovery").unwrap();
    assert_eq!(
        report,
        serde_json::from_slice::<Value>(&diff(root, "old", "swap", 1).stdout).unwrap()
    );
    assert_eq!(
        report["files"],
        json!([{"path":"routes.json","change":"modified"}])
    );
    assert_eq!(recovery["restored"], true);
    assert_eq!(recovery["build_id"], report["baseline"]["build_id"]);
    assert_eq!(recovery["files"], json!([]));
    let cases = recovery["cases"].as_array().unwrap();
    assert_eq!(cases.len(), 3);
    assert_eq!(cases[0]["unit"], "west");
    assert_eq!(
        cases[0]["candidate"],
        json!({
            "expect":"pass","state":"failed","receipt":{
                "status":"fail","observed_unit":"north","observed_model":"arm",
                "observed_firmware":"1","reported_commands":0
            }
        })
    );
    for run in ["baseline", "recovery"] {
        assert_eq!(cases[0][run]["receipt"]["observed_unit"], "west");
        assert_eq!(cases[0][run]["receipt"]["reported_commands"], 1);
    }
    assert_eq!(cases[1]["candidate"]["receipt"]["observed_unit"], "east");
    let wrong = handoff(root, "swap", "withdraw", 1);
    assert_eq!(wrong["recovery"]["ok"], true);
    assert_eq!(wrong["recovery"]["matches_baseline"], false);
    assert_eq!(wrong["recovery"]["restored"], false);
    assert_eq!(
        wrong["recovery"]["cases"][0]["recovery"]["state"],
        "verified_refusal"
    );
    assert_eq!(
        wrong["recovery"]["changed"],
        json!(["inventory", "runtime", "command"])
    );

    collect(
        root,
        "new",
        &["west", "east", "north", "added"],
        &["routes.json"],
    );
    let args = [
        "diff",
        "--baseline",
        "old",
        "--candidate",
        "new",
        "--recovery",
        "again",
    ];
    let out = cli(root).args(args).output().unwrap();
    assert_eq!(out.status.code(), Some(0), "{out:?}");
    assert!(out.stderr.is_empty(), "{out:?}");
    let text = String::from_utf8(out.stdout).unwrap();
    for expected in [
        "old -> new (blocked)",
        "Recovery again: restored",
        "reported commands: unknown",
    ] {
        assert!(text.contains(expected), "{text}");
    }
    for json in [false, true] {
        let (writer, reader) = std::os::unix::net::UnixStream::pair().unwrap();
        drop(reader);
        let mut cmd = cli(root);
        cmd.args(args).stdout(std::os::fd::OwnedFd::from(writer));
        if json {
            cmd.arg("--json");
        }
        let out = cmd.output().unwrap();
        assert_eq!(out.status.code(), Some(2), "{out:?}");
        assert!(String::from_utf8_lossy(&out.stderr).contains("Cannot write fleet verdict"));
    }
    let partial = handoff(root, "new", "again", 0);
    let rows = &partial["recovery"]["cases"];
    assert_eq!(rows[1]["candidate"]["state"], "unverified");
    assert_eq!(
        rows[1]["candidate"]["receipt"]["reported_commands"],
        Value::Null
    );
    assert_eq!(
        rows[2]["candidate"],
        json!({"expect":"pass","state":"missing","receipt":null})
    );
    assert_eq!(rows[3]["recovery"], Value::Null);
    let evidence = root.join("again/fleet-results.json");
    let mut failed = read(&evidence);
    failed["receipts"][0]["status"] = json!("fail");
    fs::write(evidence, failed.to_string()).unwrap();
    let failed = handoff(root, "swap", "again", 1);
    assert_eq!(failed["recovery"]["matches_baseline"], true);
    assert_eq!(failed["recovery"]["ok"], false);
    assert_eq!(failed["recovery"]["restored"], false);
}

#[test]
fn recovery_rejects_stale_ambiguous_or_unresolved_evidence_without_a_report() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    for run in ["old", "swap", "again"] {
        collect(root, run, &["west"], &["routes.json"]);
    }
    handoff(root, "swap", "old", 2);
    handoff(root, "swap", "swap", 2);
    handoff(root, "again", "swap", 2);
    let folder = root.join("again");
    let marker = folder.join(".in-progress");
    symlink("missing", &marker).unwrap();
    handoff(root, "swap", "again", 2);
    fs::remove_file(marker).unwrap();
    let file = folder.join("fleet-results.json");
    let saved = read(&file);
    let old = read(&root.join("old/fleet-results.json"));
    for field in ["run_id", "job"] {
        let mut stale = saved.clone();
        stale["receipts"][0][field] = old["receipts"][0][field].clone();
        fs::write(&file, stale.to_string()).unwrap();
        handoff(root, "swap", "again", 2);
    }
    let mut extra = saved["receipts"][0].clone();
    extra["job"] = json!("duplicate-case");
    let mut repeated = saved.clone();
    repeated["receipts"].as_array_mut().unwrap().push(extra);
    fs::write(&file, repeated.to_string()).unwrap();
    handoff(root, "swap", "again", 2);
    fs::write(&file, "{").unwrap();
    handoff(root, "swap", "again", 2);
}

#[test]
fn distinguishes_withdrawal_from_success_and_reinstatement() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    for run in ["old", "withdraw", "again"] {
        collect(root, run, &["west"], &["shared.conf"]);
    }
    for (old, new, before, after) in [
        ("old", "withdraw", "verified", "verified_refusal"),
        ("withdraw", "again", "verified_refusal", "verified"),
    ] {
        let out = diff(root, old, new, 0);
        let result: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(
            result["cases"],
            json!([{
                "unit":"west","model":"arm","firmware":"1","before":before,"after":after
            }])
        );
    }
}

#[test]
fn compares_saved_names_and_checker_states_even_for_exit_zero_failures() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    collect(
        root,
        "old",
        &["west", "east", "north", "removed"],
        &["shared.conf", "old.txt"],
    );
    collect(
        root,
        "new",
        &["west", "east", "north", "added"],
        &["shared.conf", "nai\u{308}ve 🚀.txt"],
    );
    let baseline = read(&root.join("old/fleet-run.json"));
    let candidate = read(&root.join("new/fleet-run.json"));
    let results = read(&root.join("new/fleet-results.json"));
    let west = results["receipts"][0]["job"].as_str().unwrap();
    assert_eq!(read(&root.join("new").join(west).join("exit.json")), 0);
    // A saved file name is only a label. It is not resolved against this directory.
    symlink("loop", root.join("shared.conf")).unwrap();
    let out = diff(root, "old", "new", 1);
    assert_eq!(
        serde_json::from_slice::<Value>(&out.stdout).unwrap(),
        json!({
            "version":1,
            "baseline":{"run_id":"old","build_id":baseline["build_id"],"ok":true},
            "candidate":{"run_id":"new","build_id":candidate["build_id"],"ok":false},
            "files":[{"path":"nai\u{308}ve 🚀.txt","change":"added"},{"path":"old.txt","change":"removed"},
                     {"path":"shared.conf","change":"modified"}],
            "changed":["inventory","runtime","command"],
            "cases":[
                {"unit":"west","model":"arm","firmware":"1","before":"verified","after":"failed"},
                {"unit":"east","model":"arm","firmware":"1","before":"verified","after":"unverified"},
                {"unit":"north","model":"arm","firmware":"1","before":"verified","after":"missing"},
                {"unit":"removed","model":"arm","firmware":"1","before":"verified","after":"absent"},
                {"unit":"added","model":"arm","firmware":"1","before":"absent","after":"verified"}
            ]
        })
    );
    assert_eq!(out.stdout, diff(root, "old", "new", 1).stdout);
    diff(root, "new", "old", 2);
    diff(root, "old", "old", 2);
    fs::remove_file(root.join("shared.conf")).unwrap();
    collect(
        root,
        "again",
        &["west", "east", "north", "removed"],
        &["shared.conf", "old.txt"],
    );
    let same = diff(root, "old", "again", 0);
    let report: Value = serde_json::from_slice(&same.stdout).unwrap();
    for field in ["cases", "files", "changed"] {
        assert_eq!(report[field], json!([]));
    }
}

#[test]
fn stale_or_malformed_snapshots_produce_no_report() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    collect(root, "base", &["west"], &["policy.txt"]);
    collect(root, "copy", &["west"], &["policy.txt"]);
    let folder = root.join("copy");
    let duplicate = root.join("duplicate");
    fs::create_dir(&duplicate).unwrap();
    for name in [
        "command.json",
        "fleet.json",
        "fleet-run.json",
        "fleet-results.json",
    ] {
        fs::copy(folder.join(name), duplicate.join(name)).unwrap();
    }
    let copied = diff(root, "copy", "duplicate", 2);
    assert!(String::from_utf8_lossy(&copied.stderr).contains("distinct run IDs"));
    diff(root, "base", "copy", 0);
    let receipt = read(&folder.join("fleet-results.json"))["receipts"][0].clone();
    let mut unknown = receipt.clone();
    unknown["unit"] = json!("other");
    for (name, key, value) in [
        ("fleet-results.json", "receipts", json!([receipt, receipt])),
        ("fleet-results.json", "receipts", json!([unknown])),
        ("fleet-run.json", "version", json!(1)),
        ("fleet-run.json", "run_id", json!("wrong")),
        ("command.json", "command", json!("0".repeat(64))),
        (
            "command.json",
            "files",
            json!({"policy.txt":"0".repeat(64)}),
        ),
        ("command.json", "unknown", json!(0)),
        ("fleet-results.json", "version", json!(1)),
    ] {
        let file = folder.join(name);
        let original = fs::read(&file).unwrap();
        let mut altered = read(&file);
        altered[key] = value;
        fs::write(&file, altered.to_string()).unwrap();
        diff(root, "base", "copy", 2);
        fs::write(file, original).unwrap();
    }
    for name in [
        "command.json",
        "fleet.json",
        "fleet-run.json",
        "fleet-results.json",
    ] {
        let file = folder.join(name);
        let original = fs::read_to_string(&file).unwrap();
        fs::write(&file, original.replacen('{', "{\"version\":2,", 1)).unwrap();
        diff(root, "base", "copy", 2);
        fs::remove_file(&file).unwrap();
        symlink(duplicate.join(name), &file).unwrap();
        diff(root, "base", "copy", 2);
        fs::remove_file(&file).unwrap();
        fs::write(file, original).unwrap();
    }
    let inv = folder.join("fleet.json");
    fs::write(&inv, format!("{}\n", fs::read_to_string(&inv).unwrap())).unwrap();
    diff(root, "base", "copy", 2);
    fs::copy(root.join("base/fleet.json"), &inv).unwrap();
    let file = folder.join("command.json");
    let original = fs::read_to_string(&file).unwrap();
    let duplicate = original.replace(
        "\"policy.txt\":",
        &format!("\"policy.txt\":\"{}\",\"policy.txt\":", "0".repeat(64)),
    );
    assert_ne!(original, duplicate);
    fs::write(&file, duplicate).unwrap();
    diff(root, "base", "copy", 2);
    fs::write(&file, original).unwrap();
    let marker = folder.join(".in-progress");
    symlink("missing", &marker).unwrap();
    diff(root, "base", "copy", 2);
    diff(root, "copy", "base", 2);
    fs::remove_file(&marker).unwrap();
    symlink(&folder, root.join("alias")).unwrap();
    diff(root, "base", "alias", 2);
    diff(root, "base", "alias/", 2);
}

#[test]
fn matching_build_id_cannot_hide_invalid_file_names_or_digests() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    collect(root, "base", &["west"], &["policy.txt"]);
    collect(root, "copy", &["west"], &["policy.txt"]);
    // Rebind the run and receipts with Python's canonical digest, so a
    // mismatch alone cannot make these invalid inputs fail the test.
    for (name, digit) in [
        ("policy.txt", "0"),
        ("../policy.txt", "0"),
        ("   ", "0"),
        ("bad\x1b[31m", "0"),
        ("bad\u{202e}txt", "0"),
        ("policy.txt", "G"),
    ] {
        let status = Command::new("python3")
            .current_dir(root.join("copy"))
            .args([
                "-I",
                "-c",
                r#"
import hashlib, json, pathlib, sys
manifest, run, results = map(pathlib.Path, ["command.json", "fleet-run.json", "fleet-results.json"])
inputs = json.loads(manifest.read_bytes())
inputs.update(files={sys.argv[1]: sys.argv[2]*64}, collector="a"*64)
manifest.write_text(json.dumps(inputs, sort_keys=True))
build = hashlib.sha256(manifest.read_bytes()).hexdigest()
run.write_text(json.dumps(dict(json.loads(run.read_bytes()), build_id=build)))
evidence = json.loads(results.read_bytes())
evidence["receipts"][0]["build_id"] = build
results.write_text(json.dumps(evidence))
"#,
                name,
                digit,
            ])
            .status()
            .unwrap();
        assert!(status.success());
        if name == "policy.txt" && digit == "0" {
            let out = diff(root, "base", "copy", 0);
            let report: Value = serde_json::from_slice(&out.stdout).unwrap();
            assert_eq!(
                report["changed"],
                json!(["runtime", "command", "collector"])
            );
        } else {
            diff(root, "base", "copy", 2);
        }
    }
}
