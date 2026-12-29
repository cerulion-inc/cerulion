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

#[test]
fn delivery_preserves_the_hold_and_selects_only_verified_originals() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    for stage in ["reference", "proposal", "rollback", "restored"] {
        let work = root.join(stage);
        fs::create_dir(&work).unwrap();
        let job = collect_run(&work, stage);
        let archive = root.join("vault").join(stage);
        fs::create_dir_all(archive.join("inputs")).unwrap();
        fs::create_dir(archive.join("reports")).unwrap();
        let report = format!("{}.json", job.file_name().unwrap().to_str().unwrap());
        fs::rename(job.join(&report), archive.join("reports").join(report)).unwrap();
        fs::rename(work.join("fleet.json"), archive.join("inventory.json")).unwrap();
        fs::rename(work.join("qualification"), archive.join("qualification")).unwrap();
        if stage == "reference" {
            let logs = archive
                .join("qualification")
                .join(job.file_name().unwrap())
                .join("ros-logs");
            fs::create_dir(logs.join("a")).unwrap();
            fs::create_dir(logs.join("b")).unwrap();
            fs::write(logs.join("b/Ec"), "same bytes").unwrap();
        }
        for file in ["inputs.json", "fixture.py"] {
            fs::rename(work.join(file), archive.join("inputs").join(file)).unwrap();
        }
    }
    let producer = Command::new("python3")
        .current_dir(root)
        .args([
            "-I",
            "-B",
            "-c",
            r#"
from pathlib import Path
import json,runpy,shutil,sys
stage=runpy.run_path(sys.argv[1])["delivery_stage"]
def seal(name, n, **kw):
    return stage(name,n,Path('vault')/name,json.loads((Path(name)/'ci.json').read_bytes()),**kw)
plan=dict(version=1, stages=[seal('reference',0),seal('proposal',1),
    seal('rollback',2,same_build_as='reference'),seal('restored',3,same_build_as='proposal')])
Path('register.json').write_text(json.dumps(plan))
shutil.copytree('vault','delivery')
shutil.copytree('vault','broken')
"#,
        ])
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/fleet/ci_record.py"))
        .output()
        .unwrap();
    assert!(producer.status.success(), "{producer:?}");
    #[cfg(any(target_os = "linux", target_os = "macos"))]
    {
        let approvals = root.join("approvals");
        fs::create_dir(&approvals).unwrap();
        for row in read(&root.join("register.json"))["stages"]
            .as_array()
            .unwrap()
        {
            let stage = row["name"].as_str().unwrap();
            let record = json!({"version":1,"stage":stage,"ordinal":row["ordinal"],
                "project_passed":true,"requirements":read(&root.join(stage).join("ci.json"))});
            fs::write(approvals.join(format!("{stage}.json")), record.to_string()).unwrap();
        }
        let seal = |file: &str, code: i32| {
            let out = cli(root)
                .args([
                    "seal",
                    "--exports",
                    "vault",
                    "--approvals",
                    "approvals",
                    "--output",
                    file,
                ])
                .output()
                .unwrap();
            assert_eq!(out.status.code(), Some(code), "{out:?}");
            assert!(!String::from_utf8_lossy(&out.stdout).contains("samples"));
        };
        seal("new.json", 0);
        seal("new.json", 2);
        assert_eq!(
            read(&root.join("new.json")),
            read(&root.join("register.json"))
        );
        seal("vault/register.json", 2);
        let path = approvals.join("proposal.json");
        let original = read(&path);
        for field in ["project_passed", "stage", "ordinal", "requirements"] {
            let mut bad = original.clone();
            match field {
                "project_passed" => bad[field] = json!(false),
                "stage" => bad[field] = json!("restored"),
                "ordinal" => bad[field] = json!(0),
                _ => bad[field] = read(&root.join("restored/ci.json")),
            }
            fs::write(&path, bad.to_string()).unwrap();
            seal("held.json", 2);
            assert!(!root.join("held.json").exists());
        }
    }
    let run = |code, args: &[&str]| {
        let out = cli(root)
            .args([
                "receive",
                "--delivery",
                "delivery",
                "--register",
                "register.json",
                "--json",
            ])
            .args(args)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(code), "{out:?}");
        assert_eq!(out.stdout.is_empty(), code == 2);
        if code == 2 {
            return Value::Null;
        }
        let result: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(result["selection_ok"], code == 0);
        result
    };
    assert_eq!(run(0, &[])["delivery_ok"], true);
    // Under the old name-first framing, a/ + b/Ec and a/Eb/ + a/c
    // had identical bytes: the directory-end tag could start a name.
    let job = fs::read_to_string(root.join("reference/ledger")).unwrap();
    let logs = root
        .join("delivery/reference/qualification")
        .join(job)
        .join("ros-logs");
    fs::rename(logs.join("b/Ec"), logs.join("a/c")).unwrap();
    fs::rename(logs.join("b"), logs.join("a/Eb")).unwrap();
    let held = run(1, &[]);
    assert_eq!(held["delivery_ok"], false);
    assert_eq!(
        held["stages"][0]["issues"],
        json!(["Export bytes or members differ from CI"])
    );
    fs::rename(logs.join("a/Eb"), logs.join("b")).unwrap();
    fs::rename(logs.join("a/c"), logs.join("b/Ec")).unwrap();
    let active = [
        "--active-inputs",
        "app",
        "--active-inventory",
        "approved.json",
    ];
    fs::create_dir(root.join("app")).unwrap();
    for name in ["fixture.py", "inputs.json"] {
        let file = Path::new("inputs").join(name);
        fs::copy(
            root.join("delivery/restored").join(file),
            root.join("app").join(name),
        )
        .unwrap();
    }
    fs::copy(
        root.join("delivery/restored/inventory.json"),
        root.join("approved.json"),
    )
    .unwrap();
    let checked = run(0, &active);
    assert_eq!(checked["cycle"]["retained"], json!(["west/arm/1"]));
    assert_eq!(checked["cycle"]["changed_decisions"], json!({}));
    let note = cli(root)
        .args([
            "receive",
            "--delivery",
            "delivery",
            "--register",
            "register.json",
        ])
        .args(active)
        .output()
        .unwrap();
    assert!(note.status.success());
    let text = String::from_utf8(note.stdout).unwrap();
    assert!(text.contains("| west/arm/1 | retained | unchanged |"));
    assert!(text.contains("No deployment approval."));
    assert!(!text.contains("hold"));
    let other = root.join("app/fixture.py");
    let saved = fs::read(&other).unwrap();
    fs::write(&other, "unrelated").unwrap();
    let drift = cli(root)
        .args([
            "receive",
            "--delivery",
            "delivery",
            "--register",
            "register.json",
        ])
        .args(active)
        .output()
        .unwrap();
    assert_eq!(drift.status.code(), Some(2));
    assert!(drift.stdout.is_empty());
    assert!(String::from_utf8(drift.stderr)
        .unwrap()
        .contains("matches neither reference nor restoration"));
    fs::write(other, saved).unwrap();
    run(2, &active[..2]);
    run(
        2,
        &[
            "--active-inputs",
            "delivery/restored/inputs",
            "--active-inventory",
            "approved.json",
        ],
    );
    fs::write(root.join("app/extra"), "").unwrap();
    run(2, &active);
    fs::remove_file(root.join("app/extra")).unwrap();
    fs::write(root.join("approved.json"), "{}").unwrap();
    run(2, &active);
    let reg = root.join("register.json");
    let valid = read(&reg);
    for field in ["run_id", "job", "ordinal", "earlier", "name"] {
        let mut bad = valid.clone();
        let list = &mut bad["stages"];
        match field {
            "run_id" => {
                list[1]["requirements"]["run_id"] = list[0]["requirements"]["run_id"].clone()
            }
            "job" => {
                list[1]["requirements"]["cases"][0]["job"] =
                    list[0]["requirements"]["cases"][0]["job"].clone()
            }
            "ordinal" => list[1]["ordinal"] = json!(0),
            "earlier" => list[1]["same_build_as"] = json!("restored"),
            _ => list[0]["name"] = json!(".."),
        }
        fs::write(&reg, bad.to_string()).unwrap();
        run(2, &[]);
    }
    fs::write(&reg, valid.to_string()).unwrap();
    let received = root.join("delivery");
    let vault = &["--vault", "vault"];
    let reports = received.join("proposal/reports");
    let report = fs::read_dir(reports)
        .unwrap()
        .next()
        .unwrap()
        .unwrap()
        .path();
    let bytes = fs::read(&report).unwrap();
    let mut changed = read(&report);
    changed["samples"] = json!([-1, "private-reading", 987654321]);
    fs::write(&report, changed.to_string()).unwrap();
    let mismatch = run(1, &[]);
    let issue = mismatch["stages"][1]["issues"][0].as_str().unwrap();
    assert!(issue.contains("report.samples in reports/"));
    assert!(issue.contains(report.file_name().unwrap().to_str().unwrap()));
    assert!(issue.ends_with("positions (1-based): 2, 3"));
    assert!(!mismatch.to_string().contains("private-reading"));
    assert!(!mismatch.to_string().contains("987654321"));
    assert_eq!(run(0, vault)["stages"][1]["issues"][0], issue);
    fs::write(&report, bytes).unwrap();
    let marker = received.join("restored/qualification/.in-progress");
    fs::write(&marker, "").unwrap();
    run(2, vault);
    fs::remove_file(marker).unwrap();
    fs::rename(received.join("restored"), root.join("swap")).unwrap();
    fs::rename(received.join("proposal"), received.join("restored")).unwrap();
    fs::rename(root.join("swap"), received.join("proposal")).unwrap();
    assert_eq!(run(1, &[])["stages"][3]["delivered_stage"], "proposal");
    let repaired = run(0, vault);
    assert_eq!(repaired["delivery_ok"], false);
    assert_eq!(repaired["stages"][3]["selected"], "vault");
    assert_eq!(repaired, run(0, vault));
    assert_eq!(run(1, &[])["stages"][1]["delivered_stage"], "restored");
    let file = root.join("broken/restored/qualification/.lock");
    fs::write(file, "changed").unwrap();
    let blocked = run(1, &["--vault", "broken"]);
    assert!(blocked["stages"][3]["selected"].is_null());
    run(2, &["--vault", "delivery"]);
}

#[test]
fn a_missing_report_alone_cannot_explain_a_rejected_launch() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let job = collect_attempt(root, "submitted", true);
    assert_eq!(read(&job.join("receipt.json"))["status"], "unverified");
    fs::create_dir(root.join("reports")).unwrap();
    let output = Command::new("python3")
        .current_dir(root)
        .args([
            "-I",
            "-B",
            "-c",
            r#"
from pathlib import Path
import json,sys
sys.path.insert(0,sys.argv[1])
from release_sequence import _closed_failures, _verify, Stage, fingerprint
folder=Path('export')
folder.mkdir()
(folder/'inputs').mkdir()
for name in ['inputs.json','fixture.py']:
    Path(name).rename(folder/'inputs'/name)
for name in ['qualification','reports']:
    Path(name).rename(folder/name)
Path('fleet.json').rename(folder/'inventory.json')
ci=Path('ci.json')
doc=json.loads(ci.read_bytes())
job=doc['cases'][0]['job']
attempt=folder/'qualification'/job
def check(exits):
    pin=Stage(1,doc['run_id'],doc['build_id'],(job,),fingerprint(folder))
    report=_verify(sys.argv[2],folder,ci,'submitted',pin)
    _closed_failures(folder,doc,report,exits)
def refuse(exits):
    try: check(exits)
    except (ValueError,OSError): return
    raise AssertionError("incomplete failure generated a note")
check({job:17})
refuse(None)
refuse({job:3})
# A release inventory mismatch blocks before the CLI checks any jobs.
# Even with a matching producer digest, that is not a completed rejection.
inventory=folder/'inventory.json'
original=inventory.read_bytes()
inventory.write_bytes(original+b'\n')
refuse(None)
inventory.write_bytes(original)
check({job:17})
for key in ['receipt.json','exit.json','request.json']:
    path=attempt/key
    saved=path.read_bytes()
    path.unlink()
    refuse({job:17})
    path.write_bytes(saved)
(attempt/'exit.json').write_text('124')
refuse({job:124})
"#,
        ])
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/fleet"))
        .arg(env!("CARGO_BIN_EXE_cerulion"))
        .env("CERULION_NETWORK", "off")
        .output()
        .unwrap();
    assert!(output.status.success(), "{output:?}");
}

#[test]
fn an_archived_restoration_does_not_certify_the_active_workspace() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let evidence = root.join("evidence");
    let policy = root.join("policy");
    fs::create_dir_all(&policy).unwrap();
    for label in ["reference", "submitted", "proposal", "rollback", "restored"] {
        let folder = evidence.join(label);
        fs::create_dir_all(&folder).unwrap();
        let job = collect_attempt(&folder, label, label == "submitted");
        let reports = folder.join("reports");
        fs::create_dir(&reports).unwrap();
        if label != "submitted" {
            let name = format!("{}.json", job.file_name().unwrap().to_str().unwrap());
            fs::rename(job.join(&name), reports.join(name)).unwrap();
        }
        fs::rename(folder.join("ci.json"), policy.join(format!("{label}.json"))).unwrap();
        fs::remove_file(folder.join("ledger")).unwrap();
        fs::rename(folder.join("fleet.json"), folder.join("inventory.json")).unwrap();
        fs::create_dir(folder.join("inputs")).unwrap();
        for name in ["fixture.py", "inputs.json"] {
            fs::rename(folder.join(name), folder.join("inputs").join(name)).unwrap();
        }
    }
    let output = Command::new("python3")
        .current_dir(root)
        .args([
            "-I",
            "-B",
            "-c",
            r#"
import json,shutil,subprocess,sys
from pathlib import Path
sys.path.insert(0,sys.argv[1])
from release_sequence import (STAGES, Stage, _verify, _closed_failures, fingerprint,
                              review_workspace, prepare_recovery)
root=Path("evidence")
pins={}
for ordinal,label in enumerate(STAGES):
    ci=json.loads(Path("policy",label+".json").read_bytes())
    pins[label]=dict(ordinal=ordinal,run_id=label,build_id=ci["build_id"],
                     jobs=[ci["cases"][0]["job"]],digest=fingerprint(root/label))
record=Path("pins.json")
record.write_text(json.dumps(pins))
app=Path("app")
inventory=Path("active.json")
shutil.copytree(root/"restored/inputs",app)
shutil.copyfile(root/"restored/inventory.json",inventory)
def review(callback=lambda *_:True,tree=app,targets=inventory):
    return review_workspace(root,"policy",record,active_inputs=tree,active_inventory=targets,
                            check_project=callback,cli=sys.argv[2],
                            submitted_exits={pins["submitted"]["jobs"][0]:17})
def refuse(**kwargs):
    try: review(**kwargs)
    except (ValueError,OSError): return
    raise AssertionError("mismatched active files accepted")
note=review()
assert "west" in note and "Active" in note
# A completed run with only a public sample discrepancy is reviewable.
# A release-wide input mismatch is not, even if the CLI emits job rows too.
baseline=root/"reference"
criteria=json.loads(Path("policy/reference.json").read_bytes())
criteria["cases"][0]["fields"]["samples"]=[0,1]
alternate=Path("alternate.json")
alternate.write_text(json.dumps(criteria))
pin=Stage(**pins["reference"])
checked=_verify(sys.argv[2],baseline,alternate,"submitted",pin)
assert checked["checks"][0]["mismatches"]==["report.samples"]
_closed_failures(baseline,criteria,checked,None)
criteria["files"]["fixture.py"]=fingerprint(baseline)
alternate.write_text(json.dumps(criteria))
try:
    _verify(sys.argv[2],baseline,alternate,"submitted",pin)
except ValueError as exc:
    assert "incomplete coverage" in str(exc)
else:
    raise AssertionError("global input mismatch accepted as a report discrepancy")
assert fingerprint(baseline)==pin.digest
spare=Path("policy/spare.json")
spare.touch()
refuse()
spare.unlink()
proposal=root/"proposal"
orphan=proposal/"qualification/orphan"
def add_directory(*_):
    orphan.mkdir()
    return True
refuse(callback=add_directory)
assert orphan.is_dir()
orphan.rmdir()
report=next((proposal/"reports").glob("*.json"))
lock=proposal/"qualification/.lock"
for path,data in [(report,json.dumps(dict(json.loads(report.read_bytes()),extra=True)).encode()),
                  (lock,b"unexpected")]:
    old=path.read_bytes()
    path.write_bytes(data)
    pins["proposal"]["digest"]=fingerprint(proposal)
    record.write_text(json.dumps(pins))
    refuse()
    path.write_bytes(old)
    pins["proposal"]["digest"]=fingerprint(proposal)
    record.write_text(json.dumps(pins))
assert review()==note
refuse(tree=root/"restored/inputs")
refuse(targets=root/"restored/inventory.json")
refuse(callback=lambda *_:False)
extra=app/"extra"
extra.touch()
refuse()
extra.unlink()
code=app/"fixture.py"
saved=code.read_bytes()
code.unlink()
refuse()
code.symlink_to((root/"restored/inputs/fixture.py").resolve())
refuse()
code.unlink()
code.write_bytes(saved)
def change(*_):
    code.write_bytes(b"changed")
    return True
refuse(callback=change)
code.write_bytes(saved)
code.write_bytes(b"private-source")
extra=app/"private-name"
extra.touch()
inventory.write_text(json.dumps({"version":2,"pairs":[{"unit":"private-name"}]}))
try:
    review()
except ValueError as exc:
    assert "fixture.py" in str(exc) and "west" in str(exc) and "private" not in str(exc)
else:
    raise AssertionError("changed file and missing target accepted")
code.write_bytes(saved)
extra.unlink()
inventory.write_bytes(b"not JSON")
refuse()
inventory.write_bytes(b"{}")
refuse()
site=Path("site")
site.mkdir()
shutil.copytree(app,site/"app")
shutil.copytree(root,site/"runs")
shutil.copyfile(inventory,site/"inventory.json")
(site/"app/fixture.py").write_text("stale")
dest=Path("new")
def prepare(callback):
    return prepare_recovery(site,dest,"policy",record,evidence="runs",
                            active_inputs="app",active_inventory="inventory.json",
                            check_project=callback,cli=sys.argv[2],
                            submitted_exits={pins["submitted"]["jobs"][0]:17})
def block(callback):
    try: prepare(callback)
    except (ValueError,OSError): return
    raise AssertionError("unverified recovery copy")
source=fingerprint(site)
readonly=[site/"app/fixture.py",site/"inventory.json",site/"app",site]
for path in readonly:
    path.chmod(0o555 if path.is_dir() else 0o444)
block(lambda *_:False)
assert not dest.exists()
def alter(folder,results):
    (folder.parent/"extra").touch()
    return True
block(alter)
assert not dest.exists()
result=prepare(lambda *_:True)
assert sorted(result["changes"])==["app/fixture.py","inventory.json"]
assert (dest/"app/fixture.py").read_bytes()==saved
assert fingerprint(site)==source
for path in reversed(readonly):
    assert not path.stat().st_mode & 0o222
    path.chmod(0o700 if path.is_dir() else 0o600)
good=fingerprint(dest)
block(lambda *_:True)
assert fingerprint(dest)==good

# A completed negative observation with a successful process exit is not
# an interrupted launch. Collect a fresh submission with its own job ledger.
submitted=root/"submitted"
submitted.rename("early-exit")
submitted.mkdir()
shutil.copyfile(root/"reference/inventory.json",submitted/"inventory.json")
inputs=submitted/"inputs"
inputs.mkdir()
(inputs/"inputs.json").write_text('["fixture.py"]')
(submitted/"reports").mkdir()
(inputs/"fixture.py").write_text("""
from cerulion_fleet import record
from pathlib import Path
import os,json
job=os.environ["FLEET_JOB"]
Path("../../../ledger").write_text(job)
report=dict(session=job,serial="west",kind="arm",revision="1",samples=[0,1],labels=["hold"])
Path("../reports",job+".json").write_text(json.dumps(report))
record(unit="west",model="arm",firmware="1",status="fail",commands=1)
""")
cmd=[sys.argv[2],"fleet","test","--inputs","inputs.json","--runtime-id","test",
     "--run-id","observed","--inventory","../inventory.json","--out","../qualification",
     "--",sys.executable,"-B","fixture.py"]
assert subprocess.run(cmd,cwd=inputs,timeout=30).returncode==1
job=Path("ledger").read_text()
q=submitted/"qualification"
manifest=json.loads((q/"command.json").read_bytes())
build=json.loads((q/"fleet-run.json").read_bytes())["build_id"]
ci=dict(version=1,run_id="observed",build_id=build,files=manifest["files"],
        inventory_sha256=manifest["inventory"],session_field="session",unit_field="serial",
        model_field="kind",firmware_field="revision",decisions_field="labels",
        cases=[dict(job=job,unit="west",model="arm",firmware="1",commands=2,fields=dict(samples=[-1,1]))])
Path("policy/submitted.json").write_text(json.dumps(ci))
pins["submitted"].update(run_id="observed",jobs=[job],build_id=build)
def observed(exits=None):
    pins["submitted"]["digest"]=fingerprint(submitted)
    record.write_text(json.dumps(pins))
    return review_workspace(root,"policy",record,active_inputs=dest/"app",
                            active_inventory=dest/"inventory.json",cli=sys.argv[2],
                            submitted_exits=exits,check_project=confirm)
reviews=[]
def confirm(folder,results):
    reviews.append(folder)
    return "report.samples" in results["submitted"]["checks"][0]["mismatches"]
assert "west" in observed() and reviews==[root]
def reject(exits=None):
    try: observed(exits)
    except (OSError,ValueError): return
    raise AssertionError("incomplete or inconsistent observation accepted")
reject({job:17})
vendor=submitted/"reports"/(job+".json")
for path,key,value in [(vendor,"session","stale"),(vendor,"serial","east"),
                       (q/job/"receipt.json","commands",True),(q/job/"result.json","commands",2),
                       (q/job/"request.json","unit","east")]:
    original=path.read_bytes()
    path.unlink()
    reject()
    path.write_text(json.dumps(dict(json.loads(original),**{key:value})))
    reject()
    path.write_bytes(original)
assert reviews==[root]
"#,
        ])
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/fleet"))
        .arg(env!("CARGO_BIN_EXE_cerulion"))
        .env("CERULION_NETWORK", "off")
        .output()
        .unwrap();
    assert!(output.status.success(), "{output:?}");
}

#[test]
#[cfg(any(target_os = "linux", target_os = "macos"))]
fn prepare_requires_complete_independent_events_and_omits_logs() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let job_dir = collect(root);
    let job = fs::read_to_string(root.join("ledger")).unwrap();
    let f = cli(root)
        .args([
            "fingerprint",
            "--inputs",
            "inputs.json",
            "--runtime-id",
            "test",
            "--",
            "python3",
            "fixture.py",
        ])
        .output()
        .unwrap();
    assert!(f.status.success());
    let plan = root.join("plan");
    let events = plan.join("events");
    let source = root.join("source");
    let out = root.join("packet");
    fs::create_dir_all(&events).unwrap();
    fs::create_dir_all(source.join("reports")).unwrap();
    fs::create_dir(source.join("inputs")).unwrap();
    fs::write(plan.join("fingerprint.json"), f.stdout).unwrap();
    let mut expected = read(&root.join("ci.json"));
    for key in ["files", "inventory_sha256", "build_id"] {
        expected.as_object_mut().unwrap().remove(key);
    }
    expected["cases"][0].as_object_mut().unwrap().remove("job");
    fs::write(plan.join("expected.json"), expected.to_string()).unwrap();
    let start = events.join(format!("{job}.start"));
    let end = events.join(format!("{job}.end"));
    let launch =
        json!({"job":job,"run_id":"one","unit":"west","model":"arm","firmware":"1","start":20});
    let done = json!({"job":job,"run_id":"one","end":21,"exit":0});
    fs::write(&start, launch.to_string()).unwrap();
    let name = format!("{job}.json");
    let report = source.join("reports").join(&name);
    fs::rename(job_dir.join(name), &report).unwrap();
    fs::write(job_dir.join("test.log"), "private-value").unwrap();
    fs::rename(root.join("qualification"), source.join("qualification")).unwrap();
    fs::copy(root.join("fleet.json"), source.join("inventory.json")).unwrap();
    for name in ["inputs.json", "fixture.py"] {
        fs::copy(root.join(name), source.join("inputs").join(name)).unwrap();
    }
    let prepare = |code| {
        let p = cli(root)
            .args([
                "prepare", "--plan", "plan", "--source", "source", "--output", "packet",
            ])
            .output()
            .unwrap();
        assert_eq!(p.status.code(), Some(code), "{p:?}");
        assert!(!String::from_utf8_lossy(&p.stderr).contains("private-value"));
    };
    prepare(2);
    for (key, value) in [
        ("run_id", json!("two")),
        ("end", json!(20)),
        ("exit", json!(1)),
        ("job", json!("other")),
    ] {
        let mut wrong = done.clone();
        wrong[key] = value;
        fs::write(&end, wrong.to_string()).unwrap();
        prepare(2);
    }
    fs::write(&end, done.to_string()).unwrap();
    let original = fs::read(&report).unwrap();
    let mut unreviewed = read(&report);
    unreviewed["unreviewed"] = json!("private-value");
    fs::write(&report, unreviewed.to_string()).unwrap();
    prepare(2);
    fs::write(&report, original).unwrap();
    fs::write(events.join("extra.end"), done.to_string()).unwrap();
    prepare(2);
    fs::remove_file(events.join("extra.end")).unwrap();
    assert!(!out.exists());
    prepare(0);
    prepare(2);
    assert_eq!(read(&out.join("ci.json")), read(&root.join("ci.json")));
    assert!(!out
        .join("release/qualification")
        .join(job)
        .join("test.log")
        .exists());
    assert!(cli(root)
        .args([
            "verify",
            "--release",
            "packet/release",
            "--requirements",
            "packet/ci.json"
        ])
        .status()
        .unwrap()
        .success());
}

#[test]
fn a_changed_cycle_reports_replacements_decision_positions_and_unscored_units() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let setup = Command::new("python3")
        .current_dir(root)
        .env_clear()
        .env("HOME", root)
        .env("PATH", std::env::var_os("PATH").unwrap())
        .env("CERULION_NETWORK", "off")
        .args(["-I", "-B", "-c", r#"
import json, os, runpy, shutil, subprocess, sys
from pathlib import Path
stage = runpy.run_path(sys.argv[2])['delivery_stage']
def save(path, data):
    path.write_text(json.dumps(data))
def read(path):
    return json.loads(path.read_bytes())
stages = []
# CI pins each run's observations separately, even for identical builds.
# Reference and restoration agree; proposal and rollback differ at 2 and 3.
observations = {
    'reference': ([1,2], ['hold','go']),
    'proposal': ([1,2,0], ['go','go','hold']),
    'rollback': ([2,1], ['go','hold']),
    'restored': ([0,1], ['hold','go']),
}
for ordinal, name in enumerate(['reference','proposal','rollback','restored']):
    new = ordinal % 2 == 1
    samples, labels = observations[name]
    units = ['west','east','north' if new else 'south']
    work = Path(name)
    (work/'reports').mkdir(parents=True)
    save(work/'fleet.json',dict(version=2,pairs=[
        dict(unit=u,model='arm',firmware='1',expect='pass') for u in units]))
    save(work/'inputs.json',['policy.json'])
    save(work/'policy.json',1 if new else 2)
    subprocess.run([sys.argv[1],'fleet','test','--run-id',name,'--inputs','inputs.json',
        '--runtime-id','fixture','--','python3','-c',"""
from cerulion_fleet import record
import json, os
from pathlib import Path
job, unit = os.environ['FLEET_JOB'], os.environ['FLEET_UNIT']
Path(unit).write_text(job)
report = dict(session=job,serial=unit,kind='arm',revision='1',sample=10)
if unit=='west':
    threshold = json.loads(Path('policy.json').read_bytes())
    report['labels'] = ['go' if x >= threshold else 'hold' for x in json.loads(os.environ['TEST_SAMPLES'])]
Path('reports',job+'.json').write_text(json.dumps(report))
record(unit=unit, model='arm', firmware='1', status='pass', commands=1, decisions=report.get('labels'))
"""],cwd=work,check=True,env=dict(os.environ,TEST_SAMPLES=json.dumps(samples)))
    export = Path('runs',name)
    (export/'inputs').mkdir(parents=True)
    for f in ['inputs.json','policy.json']:
        (work/f).rename(export/'inputs'/f)
    (work/'fleet.json').rename(export/'inventory.json')
    for f in ['qualification','reports']:
        (work/f).rename(export/f)
    q = export/'qualification'
    manifest = read(q/'command.json')
    ci = dict(version=1,run_id=name,build_id=read(q/'fleet-run.json')['build_id'],
        inventory_sha256=manifest['inventory'],files=manifest['files'],
        session_field='session',unit_field='serial',model_field='kind',
        firmware_field='revision',decisions_field='labels',cases=[
        dict(unit=u,model='arm',firmware='1',job=(work/u).read_text(),commands=1,
             fields=dict(sample=10,**({'labels':labels} if u=='west' else {}))) for u in units])
    stages.append(stage(name, ordinal, export, ci, same_build_as=[None,None,'reference','proposal'][ordinal]))
save(Path('register.json'),dict(version=1,stages=stages))
shutil.copytree('runs/restored/inputs','app')
shutil.copyfile('runs/restored/inventory.json','approved.json')
"#])
        .arg(env!("CARGO_BIN_EXE_cerulion"))
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/fleet/ci_record.py"))
        .output().unwrap();
    assert!(setup.status.success(), "{setup:?}");
    let args = [
        "receive",
        "--delivery",
        "runs",
        "--register",
        "register.json",
        "--active-inputs",
        "app",
        "--active-inventory",
        "approved.json",
    ];
    let json = cli(root).args(args).arg("--json").output().unwrap();
    assert!(json.status.success(), "{json:?}");
    let report: Value = serde_json::from_slice(&json.stdout).unwrap();
    assert_eq!(
        report["cycle"],
        json!({
            "changed_inputs":["policy.json"],"added":["north/arm/1"],"removed":["south/arm/1"],
            "retained":["east/arm/1","west/arm/1"],"changed_decisions":{"west/arm/1":[2,3]},
            "unscored":["east/arm/1"]
        })
    );
    let out = cli(root).args(args).output().unwrap();
    assert!(out.status.success(), "{out:?}");
    let text = String::from_utf8(out.stdout).unwrap();
    for row in [
        "    policy.json",
        "### Proposal compared with rollback",
        "| north/arm/1 | proposal only | n/a |",
        "| south/arm/1 | rollback only | n/a |",
        "| east/arm/1 | retained | not comparable |",
        "| west/arm/1 | retained | 2, 3 |",
    ] {
        assert!(text.lines().any(|line| line == row), "{text}");
    }
}
