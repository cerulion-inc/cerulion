// SPDX-License-Identifier: AGPL-3.0-only
//! Verify a real local collection with a separate runner ledger.
#![cfg(unix)]

use serde_json::{json, Value};
use std::fs;
use std::os::unix::fs::symlink;
use std::path::{Path, PathBuf};
use std::process::Command;

fn cli(root: &Path) -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    cmd.env_clear()
        .env("HOME", root)
        .env("PATH", std::env::var_os("PATH").unwrap())
        .env("CERULION_NETWORK", "off")
        .current_dir(root)
        .arg("fleet");
    cmd
}

fn read(path: &Path) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

fn collect(root: &Path) -> PathBuf {
    collect_run(root, "one")
}

fn collect_run(root: &Path, run: &str) -> PathBuf {
    collect_attempt(root, run, false)
}

fn collect_attempt(root: &Path, run: &str, fail: bool) -> PathBuf {
    collect_with_pin(root, run, fail, false)
}

fn collect_with_pin(root: &Path, run: &str, fail: bool, ci_only: bool) -> PathBuf {
    let mut pair = json!({"unit":"west","model":"arm","firmware":"1","expect":"pass"});
    if !ci_only {
        pair["expected_decisions"] = json!(["hold"]);
    }
    fs::write(
        root.join("fleet.json"),
        serde_json::to_vec_pretty(&json!({"version":2,"pairs":[pair]})).unwrap(),
    )
    .unwrap();
    fs::write(root.join("inputs.json"), r#"["fixture.py"]"#).unwrap();
    fs::write(
        root.join("fixture.py"),
        r#"
from pathlib import Path
from cerulion_fleet import record
import json, os
job = os.environ['FLEET_JOB']
with open('ledger','x') as f: f.write(job)
if os.environ.get('TEST_EARLY_EXIT'): raise SystemExit(17)
report = dict(session=job, serial='west', kind='arm', revision='1',
              labels=['hold'], samples=[-1,1], config=dict(active=True))
with (Path(os.environ['FLEET_RESULT']).parent / (job+'.json')).open('x') as f:
    json.dump(report,f)
record(unit='west', model='arm', firmware='1', status='pass', commands=2, decisions=['hold'])
"#,
    )
    .unwrap();
    let mut cmd = cli(root);
    if fail {
        cmd.env("TEST_EARLY_EXIT", "1");
    }
    let out = cmd
        .args([
            "test",
            "--inputs",
            "inputs.json",
            "--runtime-id",
            "test",
            "--run-id",
            run,
            "--",
            "python3",
            "fixture.py",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(i32::from(fail)), "{out:?}");
    let q = root.join("qualification");
    let job = fs::read_to_string(root.join("ledger")).unwrap();
    // Freeze the collector's freshly issued build and digests before edits.
    // The expected fields, identity, count and session come from outside the archive.
    let identity = read(&q.join("command.json"));
    let mut ci = json!({
        "version":1, "run_id":run, "build_id":read(&q.join("fleet-run.json"))["build_id"],
        "inventory_sha256":identity["inventory"], "files":identity["files"],
        "unit_field":"serial","model_field":"kind","firmware_field":"revision",
        "session_field":"session","decisions_field":"labels",
        "cases":[{"job":job,"unit":"west","model":"arm","firmware":"1","commands":2,
                  "fields":{"samples":[-1,1],"config":{"active":true}}}]
    });
    if ci_only {
        ci["cases"][0]["fields"]["labels"] = json!(["hold"]);
    }
    fs::write(root.join("ci.json"), ci.to_string()).unwrap();
    q.join(job)
}

#[test]
fn offline_collector_id_matches_the_collected_manifest() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let out = cli(root)
        .arg("collector-id")
        .env("PATH", "")
        .output()
        .unwrap();
    assert!(out.status.success(), "{out:?}");
    let id: Value = serde_json::from_slice(&out.stdout).unwrap();
    collect(root);
    let manifest = read(&root.join("qualification/command.json"));
    assert_eq!(id, json!({"collector": manifest["collector"]}));
    assert_eq!(id["collector"].as_str().unwrap().len(), 64);
}

fn verify(root: &Path, code: i32, args: &[&str]) -> String {
    let out = cli(root)
        .args([
            "verify",
            "--requirements",
            "ci.json",
            "--inputs",
            "inputs.json",
            "--qualification",
            "qualification",
        ])
        .args(args)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(code), "{out:?}");
    assert_eq!(out.stdout.is_empty(), code == 2);
    assert_eq!(out.stderr.is_empty(), code != 2);
    assert!(!root.join("executed").exists());
    let output = String::from_utf8([out.stdout, out.stderr].concat()).unwrap();
    assert!(!output.contains("private-value"), "{output}");
    output
}

#[test]
fn independent_typed_decisions_bind_results_receipts_and_report_without_inventory_labels() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let job = collect_with_pin(root, "one", false, true);
    let path = root.join("ci.json");
    let ci = read(&path);
    verify(root, 0, &["--json"]);
    for invalid in [json!(true), json!([1]), json!([]), json!(["two words"])] {
        let mut edited = ci.clone();
        edited["cases"][0]["fields"]["labels"] = invalid;
        fs::write(&path, edited.to_string()).unwrap();
        verify(root, 2, &["--json"]);
    }
    let mut changed = ci.clone();
    changed["cases"][0]["fields"]["labels"] = json!(["private-value"]);
    fs::write(&path, changed.to_string()).unwrap();
    let out = verify(root, 1, &["--json"]);
    for field in [
        "report.labels",
        "result.json",
        "receipt.json",
        "fleet-results.json",
    ] {
        assert!(out.contains(field), "{out}");
    }
    fs::write(&path, ci.to_string()).unwrap();
    let result = job.join("result.json");
    let mut edited = read(&result);
    edited["decisions"] = json!(["private-value"]);
    fs::write(result, edited.to_string()).unwrap();
    assert!(verify(root, 1, &["--json"]).contains("result.json"));
}

#[test]
fn verification_requires_external_pins_and_accepts_literal_unix_paths() {
    use std::os::unix::ffi::OsStrExt;
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let job = collect(root);
    let ci = root.join("ci.json");
    let original = read(&ci);
    for (digest, code) in [
        ("a".repeat(63), 2),
        ("A".repeat(64), 2),
        ("a".repeat(64), 1),
    ] {
        let mut edited = original.clone();
        edited["files"]["fixture.py"] = json!(digest);
        fs::write(&ci, edited.to_string()).unwrap();
        verify(root, code, &["--json"]);
    }
    fs::write(&ci, original.to_string()).unwrap();
    let embedded = job.join("ros-logs/pins.json");
    fs::copy(&ci, &embedded).unwrap();
    // APFS rejects invalid UTF-8 before the CLI can open the file.
    let basename: &[u8] = if cfg!(target_os = "macos") {
        b"ci-\xc3\xa9.json"
    } else {
        b"ci-\xff.json"
    };
    let literal = root.join(std::ffi::OsStr::from_bytes(basename));
    fs::rename(&ci, &literal).unwrap();
    for (path, code) in [(&embedded, 2), (&literal, 0)] {
        let out = cli(root)
            .args([
                "verify",
                "--qualification",
                "qualification",
                "--inputs",
                "inputs.json",
                "--json",
                "--requirements",
            ])
            .arg(path)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(code), "{out:?}");
        assert_eq!(out.stdout.is_empty(), code == 2);
    }
}

#[test]
fn supplied_release_inventory_must_match_even_when_the_qualification_is_intact() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    collect(root);
    let args = &["--inventory", "release.json", "--json"];
    let release = root.join("release.json");
    verify(root, 2, args);
    fs::copy(root.join("fleet.json"), &release).unwrap();
    verify(root, 0, args);
    fs::write(&release, r#"{"version":2,"pairs":[]}"#).unwrap();
    let absent = verify(root, 2, args);
    assert!(absent.contains("Release inventory differs"));
    assert!(absent.contains("west arm firmware 1"));
    let mut changed = read(&root.join("fleet.json"));
    changed["pairs"][0]["firmware"] = json!("private-value");
    fs::write(&release, changed.to_string()).unwrap();
    assert_eq!(verify(root, 2, args), absent);
    fs::write(&release, read(&root.join("fleet.json")).to_string()).unwrap();
    assert!(!verify(root, 2, args).contains("Missing approved targets"));
    fs::remove_file(&release).unwrap();
    symlink(root.join("fleet.json"), &release).unwrap();
    verify(root, 2, args);
}

#[test]
fn checks_exact_typed_fields_and_reports_only_public_keys() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let job = collect(root);
    let report = job.join(format!(
        "{}.json",
        job.file_name().unwrap().to_str().unwrap()
    ));
    let json = &["--json"];
    let expected = json!({"version":1,"ok":true,"checks":[{"unit":"west","model":"arm","firmware":"1","mismatches":[]}],"errors":[]});
    let out = verify(root, 0, json);
    assert_eq!(serde_json::from_str::<Value>(&out).unwrap(), expected);
    assert_eq!(out, verify(root, 0, json));
    let dir = root.join("reports");
    fs::create_dir(&dir).unwrap();
    let external = dir.join(report.file_name().unwrap());
    fs::rename(&report, &external).unwrap();
    let args = &["--reports", "reports", "--json"];
    assert_eq!(out, verify(root, 0, args));
    let original = read(&external);
    for (field, value) in [
        ("serial", json!("private-value")),
        ("kind", json!("other")),
        ("revision", json!(1)),
        ("session", json!("private-value")),
        ("labels", json!(["private-value"])),
        ("samples", json!([-1, true])),
        ("samples", json!([1, -1])),
        ("config", json!({"active":1})),
    ] {
        let mut edited = original.clone();
        edited[field] = value;
        fs::write(&external, edited.to_string()).unwrap();
        let out = verify(root, 1, args);
        assert!(out.contains(&format!("report.{field}")));
        assert!(verify(root, 1, &["--reports", "reports"]).contains("unit west arm 1: check"));
    }
    for value in [r#"{"active":false,"active":true}"#, r#"{"active":1.0}"#] {
        let edited = original.to_string().replace(r#"{"active":true}"#, value);
        fs::write(&external, edited).unwrap();
        assert!(verify(root, 1, args).contains("invalid vendor report"));
    }
    fs::remove_file(&external).unwrap();
    symlink(&report, &external).unwrap();
    assert!(verify(root, 1, args).contains("vendor report"));
}

#[test]
fn rejects_repeated_unresolved_aliased_and_mutually_consistent_edits() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let job = collect(root);
    let q = root.join("qualification");
    let ci = root.join("ci.json");
    let json = &["--json"];
    let original = read(&ci);
    for (field, value, code) in [
        ("session_field", json!("serial"), 2),
        ("build_id", json!("a".repeat(64)), 1),
        ("run_id", json!("prior"), 1),
        ("inventory_sha256", json!("f".repeat(64)), 2),
        (
            "cases",
            json!([original["cases"][0], original["cases"][0]]),
            2,
        ),
    ] {
        let mut edited = original.clone();
        edited[field] = value;
        fs::write(&ci, edited.to_string()).unwrap();
        verify(root, code, json);
    }
    let mut other = original.clone();
    other["run_id"] = json!("private-value");
    other["cases"][0]["job"] = json!("e".repeat(32));
    fs::write(&ci, other.to_string()).unwrap();
    assert!(verify(root, 2, json).contains("Same build, different run ID"));
    other["build_id"] = json!("a".repeat(64));
    fs::write(&ci, other.to_string()).unwrap();
    assert!(!verify(root, 2, json).contains("Same build"));
    fs::write(&ci, original.to_string()).unwrap();
    symlink("absent", q.join(".in-progress")).unwrap();
    verify(root, 2, json);
    fs::remove_file(q.join(".in-progress")).unwrap();
    fs::create_dir(q.join("orphan")).unwrap();
    verify(root, 2, json);
    fs::remove_dir(q.join("orphan")).unwrap();
    for file in ["request.json", "exit.json", "result.json", "receipt.json"] {
        let path = job.join(file);
        let bytes = fs::read(&path).unwrap();
        fs::write(&path, "false").unwrap();
        assert!(verify(root, 1, json).contains(file));
        fs::write(&path, bytes).unwrap();
    }
    let evidence = q.join("fleet-results.json");
    let mut aggregate = read(&evidence);
    let mut duplicate = aggregate.clone();
    duplicate["receipts"]
        .as_array_mut()
        .unwrap()
        .push(aggregate["receipts"][0].clone());
    fs::write(&evidence, duplicate.to_string()).unwrap();
    verify(root, 2, json);
    aggregate["receipts"][0]["commands"] = json!(3);
    fs::write(&evidence, aggregate.to_string()).unwrap();
    for name in ["result.json", "receipt.json"] {
        let mut edited = read(&job.join(name));
        edited["commands"] = json!(3);
        fs::write(job.join(name), edited.to_string()).unwrap();
    }
    let out = verify(root, 1, json);
    for name in ["result.json", "receipt.json", "fleet-results.json"] {
        assert!(out.contains(name));
    }
    let path = root.join("fixture.py");
    fs::write(&path, "open('executed','w').close()").unwrap();
    verify(root, 2, json);
    fs::rename(&path, root.join("other")).unwrap();
    symlink("other", &path).unwrap();
    verify(root, 2, json);
}

#[test]
fn release_requires_a_separate_order_and_both_inventories() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let job = collect(root);
    let release = root.join("release");
    let inputs = release.join("inputs");
    let reports = release.join("reports");
    fs::create_dir_all(&inputs).unwrap();
    fs::create_dir(&reports).unwrap();
    let name = format!("{}.json", job.file_name().unwrap().to_str().unwrap());
    fs::rename(job.join(&name), reports.join(&name)).unwrap();
    fs::rename(root.join("qualification"), release.join("qualification")).unwrap();
    for file in ["inputs.json", "fixture.py"] {
        fs::rename(root.join(file), inputs.join(file)).unwrap();
    }
    let run = |code, requirements: &str, extra: &[&str]| {
        let out = cli(root)
            .args([
                "verify",
                "--release",
                "release",
                "--requirements",
                requirements,
                "--json",
            ])
            .args(extra)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(code), "{out:?}");
        assert_eq!(out.stdout.is_empty(), code == 2);
        if code == 2 {
            return Value::Null;
        }
        let doc: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(doc["run_id"], "one");
        assert_eq!(doc["build_id"], read(&root.join("ci.json"))["build_id"]);
        assert_eq!(doc["ok"], code == 0);
        doc
    };
    let inventory = release.join("inventory.json");
    run(2, "ci.json", &[]);
    fs::copy(root.join("fleet.json"), &inventory).unwrap();
    let ok = run(0, "ci.json", &[]);
    assert_eq!(ok, run(0, "ci.json", &[]));
    run(2, "ci.json", &["--reports", "release/reports"]);
    run(2, "release/inventory.json", &[]);
    fs::write(inputs.join("unlisted"), "unexpected").unwrap();
    run(2, "ci.json", &[]);
    fs::remove_file(inputs.join("unlisted")).unwrap();
    fs::write(inventory, r#"{"version":2,"pairs":[]}"#).unwrap();
    assert!(run(1, "ci.json", &[])["errors"][0]
        .as_str()
        .unwrap()
        .contains("west arm firmware 1"));
}

#[test]
fn fingerprint_matches_a_real_run_without_reexecuting_its_command() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    collect(root);
    let saved = read(&root.join("qualification/fleet-run.json"));
    let manifest = read(&root.join("qualification/command.json"));
    // Supply a valid job so executing the fixture would recreate the ledger.
    fs::remove_file(root.join("ledger")).unwrap();
    let query = |runtime: &str, cmd: &str, status: i32| {
        let out = cli(root)
            .env("FLEET_JOB", "probe")
            .args([
                "fingerprint",
                "--inputs",
                "inputs.json",
                "--runtime-id",
                runtime,
                "--",
                "python3",
                cmd,
            ])
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(status), "{out:?}");
        assert!(!root.join("ledger").exists());
        if status == 0 {
            assert!(out.stderr.is_empty());
            serde_json::from_slice::<Value>(&out.stdout).unwrap()
        } else {
            assert!(out.stdout.is_empty());
            Value::Null
        }
    };
    let original = query("test", "fixture.py", 0);
    assert_eq!(
        original,
        json!({"manifest":manifest,"build_id":saved["build_id"]})
    );
    for (runtime, cmd, field) in [
        ("tést", "fixture.py", "runtime"),
        ("test", "other command", "command"),
    ] {
        let changed = query(runtime, cmd, 0);
        assert_ne!(changed["build_id"], original["build_id"]);
        assert_ne!(changed["manifest"][field], original["manifest"][field]);
    }
    fs::write(root.join("fixture.py"), b"changed").unwrap();
    let source = query("test", "fixture.py", 0);
    assert_ne!(source["build_id"], original["build_id"]);
    fs::write(root.join("fleet.json"), b"{}").unwrap();
    let inventory = query("test", "fixture.py", 0);
    assert_ne!(inventory["build_id"], source["build_id"]);
    assert_eq!(saved, read(&root.join("qualification/fleet-run.json")));
    fs::remove_file(root.join("fixture.py")).unwrap();
    symlink(root.join("fleet.json"), root.join("fixture.py")).unwrap();
    query("test", "fixture.py", 2);
    fs::write(root.join("inputs.json"), r#"["../private"]"#).unwrap();
    query("test", "fixture.py", 2);
}
