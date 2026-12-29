// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end fleet collection with a Python test and a separate fixture module.
#![cfg(unix)]

use serde_json::{json, Value};
use std::fs;
use std::path::Path;
use std::process::{Command, Output};

const BUILD: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
const TEST: &[&str] = &["--", "python3", "-m", "unittest", "-q", "test_cell"];

fn workspace() -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    fs::create_dir(root.join("fixture")).unwrap();
    fs::write(
        root.join("fleet.json"),
        r#"{"version":2,"pairs":[
        {"unit":"west","model":"rotary","firmware":"2","expect":"pass"},
        {"unit":"east","model":"rotary","firmware":"2","expect":"refuse"}
    ]}"#,
    )
    .unwrap();
    fs::write(
        root.join("fixture/observations.py"),
        r#"
CASES = {
    'west': ('west', 'rotary', '2', 'pass', 1),
    'east': ('east', 'rotary', '2', 'refuse', 0),
}
"#,
    )
    .unwrap();
    fs::write(
        root.join("fixture/sitecustomize.py"),
        r#"
import os
if 'FLEET_JOB' not in os.environ:
    open('startup-hook-ran', 'w').close()
"#,
    )
    .unwrap();
    fs::write(root.join("test_cell.py"), r#"
import os, unittest
from pathlib import Path
from observations import CASES
import cerulion_fleet
from cerulion_fleet import record

class TestCell(unittest.TestCase):
    def test_observation(self):
        unit, model, firmware, status, commands = CASES[os.environ['FLEET_UNIT']]
        self.assertEqual((model, firmware), (os.environ['FLEET_MODEL'], os.environ['FLEET_FIRMWARE']))
        with open('calls', 'a') as log:
            print(unit, file=log)
        Path('module').write_text(cerulion_fleet.__file__)
        record(unit=unit, model=model, firmware=firmware, status=status, commands=commands)
"#).unwrap();
    dir
}

fn fleet_test(root: &Path) -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    cmd.current_dir(root)
        .env_clear()
        .env("HOME", root)
        .env("PATH", std::env::var_os("PATH").unwrap())
        .env("PYTHONPATH", root.join("fixture"))
        .env("CERULION_NETWORK", "off")
        .args(["fleet", "test"]);
    cmd
}

fn command(root: &Path) -> Command {
    let mut cmd = fleet_test(root);
    cmd.args(["--run-id", "run-1", "--build-id", BUILD]);
    cmd
}

fn run(root: &Path, flags: &[&str], test: &[&str], code: i32) -> Output {
    let out = command(root).args(flags).args(test).output().unwrap();
    assert_eq!(out.status.code(), Some(code), "{out:?}");
    assert!(!root.join("startup-hook-ran").exists());
    if let Ok(path) = fs::read_to_string(root.join("module")) {
        assert!(!Path::new(&path).parent().unwrap().exists());
    }
    out
}

fn read(path: &Path) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

const LOCAL: &[&str] = &[
    "--inputs",
    "inputs.json",
    "--runtime-id",
    "image@sha256:1234",
];

fn local(root: &Path, flags: &[&str], test: &[&str], code: i32) -> String {
    let out = fleet_test(root)
        .args(LOCAL)
        .args(flags)
        .args(test)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(code), "{out:?}");
    String::from_utf8(out.stderr).unwrap()
}

#[test]
fn local_resume_binds_the_original_run_to_declared_files_and_runtime() {
    let dir = workspace();
    let root = dir.path();
    let policy = root.join("fixture/policy.txt");
    fs::write(&policy, "v1").unwrap();
    fs::write(
        root.join("inputs.json"),
        r#"["fixture/policy.txt","test_cell.py"]"#,
    )
    .unwrap();
    let initial = local(root, &["--unit", "west"], TEST, 1);
    // A host using the engine directly must pin the same inputs as the CLI.
    let argv: Vec<_> = TEST[1..].iter().map(std::ffi::OsString::from).collect();
    let fingerprint = cerulion_cli_engine::fleet::collector::fingerprint(
        Path::new("fleet.json"),
        Path::new("inputs.json"),
        "image@sha256:1234",
        &argv,
    )
    .current_dir(root)
    .output()
    .unwrap();
    assert!(fingerprint.status.success(), "{fingerprint:?}");
    let pin: Value = serde_json::from_slice(&fingerprint.stdout).unwrap();
    assert_eq!(
        pin["manifest"],
        read(&root.join("qualification/command.json"))
    );
    assert_eq!(
        pin["manifest"]["collector"],
        cerulion_cli_engine::fleet::collector::id()
    );
    assert_eq!(fs::read_to_string(root.join("calls")).unwrap(), "west\n");
    let manifest = root.join("qualification/fleet-run.json");
    let ids = read(&manifest);
    let run_id = ids["run_id"].as_str().unwrap();
    let build_id = ids["build_id"].as_str().unwrap();
    assert!(initial.contains(run_id) && initial.contains(build_id));
    fs::write(&policy, "v2").unwrap();
    assert!(local(root, &["--resume"], TEST, 2).contains("fixture/policy.txt"));
    fs::write(&policy, "v1").unwrap();
    let switched = fleet_test(root)
        .args(["--resume", "--run-id", run_id, "--build-id", build_id])
        .args(TEST)
        .output()
        .unwrap();
    assert_eq!(switched.status.code(), Some(2));
    let runtime = fleet_test(root)
        .args([
            "--resume",
            "--inputs",
            "inputs.json",
            "--runtime-id",
            "other",
        ])
        .args(TEST)
        .output()
        .unwrap();
    assert_eq!(runtime.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&runtime.stderr).contains("runtime"));
    local(root, &["--resume", "--run-id", "wrong"], TEST, 2);
    local(root, &["--resume"], &["--", "python3", "test_cell.py"], 2);
    assert_eq!(fs::read_to_string(root.join("calls")).unwrap(), "west\n");
    local(root, &["--resume"], TEST, 0);
    assert_eq!(read(&manifest), ids);
    assert_eq!(
        fs::read_to_string(root.join("calls")).unwrap(),
        "west\neast\n"
    );
    local(root, &["--out", "second", "--unit", "west"], TEST, 1);
    let second = read(&root.join("second/fleet-run.json"));
    assert_ne!(second["run_id"], ids["run_id"]);
    assert_eq!(second["build_id"], ids["build_id"]);
    run(root, &["--out", "ci", "--unit", "west"], TEST, 1);
    assert!(local(root, &["--resume", "--out", "ci"], TEST, 2).contains("switch"));
}

#[test]
fn local_inputs_must_be_explicit_unique_regular_files_before_launch() {
    use std::os::unix::fs::symlink;
    let dir = workspace();
    let root = dir.path();
    let list = root.join("inputs.json");
    symlink("test_cell.py", root.join("linked")).unwrap();
    symlink("fixture", root.join("via")).unwrap();
    fs::hard_link(root.join("fixture/observations.py"), root.join("hard")).unwrap();
    for flags in [
        &["--inputs", "inputs.json"][..],
        &["--runtime-id", "runtime"],
        &["--build-id", BUILD],
        &["--inputs", "inputs.json", "--runtime-id", "  "],
        &[
            "--inputs",
            "inputs.json",
            "--runtime-id",
            "runtime",
            "--build-id",
            BUILD,
        ],
    ] {
        let out = fleet_test(root).args(flags).args(TEST).output().unwrap();
        assert_eq!(out.status.code(), Some(2), "{flags:?}: {out:?}");
    }
    for bad in [
        "not JSON",
        "[]",
        "{}",
        "[42]",
        r#"[""]"#,
        r#"["../outside"]"#,
        r#"["/absolute"]"#,
        r#"["*.py"]"#,
        r#"["missing"]"#,
        r#"["fixture"]"#,
        r#"["linked"]"#,
        r#"["via/sitecustomize.py"]"#,
        r#"["hard"]"#,
        r#"["test_cell.py","test_cell.py"]"#,
    ] {
        fs::write(&list, bad).unwrap();
        local(root, &[], TEST, 2);
    }
    assert!(!root.join("calls").exists());
    assert!(!root.join("qualification").exists());
}

#[test]
fn editing_a_declared_input_during_a_job_keeps_successes_unverified() {
    let dir = workspace();
    let root = dir.path();
    fs::write(root.join("fixture/policy.txt"), "v1").unwrap();
    fs::write(root.join("fixture/list.json"), r#"["policy.txt"]"#).unwrap();
    let out = fleet_test(root)
        .args([
            "--inputs",
            "fixture/list.json",
            "--runtime-id",
            "runtime",
            "--",
            "sh",
            "-ec",
            r#"echo v2 >fixture/policy.txt
exec python3 -m unittest -q test_cell"#,
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2), "{out:?}");
    assert!(String::from_utf8_lossy(&out.stderr).contains("Input changed: policy.txt"));
    let results = read(&root.join("qualification/fleet-results.json"));
    assert_eq!(results["receipts"][0]["status"], "unverified");
    assert_eq!(results["receipts"][1]["status"], "unverified");
    assert!(root.join("qualification/.in-progress").exists());
}

#[test]
fn metadata_drift_blocks_publication_even_when_content_and_mtime_match() {
    let dir = workspace();
    let root = dir.path();
    let policy = root.join("policy.txt");
    fs::write(&policy, "unchanged").unwrap();
    let modified = policy.metadata().unwrap().modified().unwrap();
    fs::write(root.join("inputs.json"), r#"["policy.txt"]"#).unwrap();
    let out = fleet_test(root)
        .args([
            "--inputs",
            "inputs.json",
            "--runtime-id",
            "runtime",
            "--",
            "sh",
            "-ec",
            "chmod u+x policy.txt\nexec python3 -m unittest -q test_cell",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2), "{out:?}");
    let message = String::from_utf8_lossy(&out.stderr);
    assert!(message.contains("Input changed during testing: policy.txt. File metadata changed."));
    assert!(message.contains("Stage stable copies inside CI"));
    assert_eq!(fs::read_to_string(&policy).unwrap(), "unchanged");
    assert_eq!(policy.metadata().unwrap().modified().unwrap(), modified);
    assert_eq!(
        fs::read_to_string(root.join("calls")).unwrap(),
        "west\neast\n"
    );
    let results = read(&root.join("qualification/fleet-results.json"));
    assert_eq!(results["receipts"][0]["status"], "unverified");
    assert_eq!(results["receipts"][1]["status"], "unverified");
    assert!(root.join("qualification/.in-progress").exists());
}

#[test]
fn interruption_at_final_validation_keeps_detached_copies_unverified_in_both_modes() {
    use std::os::unix::fs::PermissionsExt;
    for local_mode in [false, true] {
        let dir = workspace();
        let root = dir.path();
        fs::write(root.join("inputs.json"), r#"["test_cell.py"]"#).unwrap();
        // Interrupt this collector at the second real checker launch, without a timer.
        let wrapper = root.join("python3");
        fs::write(
            &wrapper,
            r#"#!/bin/sh
export PATH="$ORIGINAL_PATH"
shift 4
exec python3 -I -S -B -c '
import os, signal, sys
checks = 0
def interrupt_final(event, fields):
    global checks
    if event == "subprocess.Popen" and fields[1][1:3] == ["fleet", "check"]:
        checks += 1
        if checks == 2:
            os.kill(os.getpid(), signal.SIGTERM)
sys.addaudithook(interrupt_final)
exec(sys.argv.pop(1))
' "$@"
"#,
        )
        .unwrap();
        fs::set_permissions(wrapper, fs::Permissions::from_mode(0o700)).unwrap();
        let mut cmd = fleet_test(root);
        cmd.env("ORIGINAL_PATH", std::env::var_os("PATH").unwrap())
            .env("PATH", root);
        if local_mode {
            cmd.args(LOCAL);
        } else {
            cmd.args(["--run-id", "run-1", "--build-id", BUILD]);
        }
        let out = cmd.args(TEST).output().unwrap();
        assert_eq!(out.status.code(), Some(130), "{out:?}");
        let journal = root.join("qualification");
        assert!(journal.join(".in-progress").exists());
        let copy = root.join("detached");
        fs::create_dir(&copy).unwrap();
        for file in ["fleet.json", "fleet-run.json", "fleet-results.json"] {
            fs::copy(journal.join(file), copy.join(file)).unwrap();
        }
        let ids = read(&copy.join("fleet-run.json"));
        let evidence = read(&copy.join("fleet-results.json"));
        for (i, expected) in ["pass", "refuse"].iter().enumerate() {
            let receipt = &evidence["receipts"][i];
            let job = journal.join(receipt["job"].as_str().unwrap());
            let mut original = read(&job.join("receipt.json"));
            assert_eq!(original["status"], *expected);
            original["status"] = json!("unverified");
            original["commands"] = Value::Null;
            assert_eq!(&original, receipt);
        }
        let gate = Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .current_dir(copy)
            .env_clear()
            .env("HOME", root)
            .env("CERULION_NETWORK", "off")
            .args([
                "fleet",
                "check",
                "--json",
                "--inventory",
                "fleet.json",
                "--evidence",
                "fleet-results.json",
                "--run-id",
                ids["run_id"].as_str().unwrap(),
                "--build-id",
                ids["build_id"].as_str().unwrap(),
            ])
            .output()
            .unwrap();
        assert_eq!(gate.status.code(), Some(1), "{gate:?}");
        let report: Value = serde_json::from_slice(&gate.stdout).unwrap();
        assert_eq!(report["ok"], false);
        for row in report["checks"].as_array().unwrap() {
            assert_eq!(row["state"], "unverified");
            let reason = row["reason"].as_str().unwrap();
            assert!(
                reason.contains("reconcile") && !reason.contains("rerun"),
                "{reason}"
            );
        }
        if local_mode {
            local(root, &["--resume"], TEST, 2);
        } else {
            run(root, &["--resume"], TEST, 2);
        }
        assert_eq!(
            fs::read_to_string(root.join("calls")).unwrap(),
            "west\neast\n"
        );
    }
}

#[test]
fn installed_runner_collects_only_missing_cases_and_preserves_python_imports() {
    let dir = workspace();
    let root = dir.path();
    let folder = root.join("qualification");
    let subset = run(root, &["--unit", "east"], TEST, 1);
    assert!(String::from_utf8_lossy(&subset.stderr).contains("--resume"));
    assert_eq!(fs::read_to_string(root.join("calls")).unwrap(), "east\n");
    assert_eq!(
        read(&folder.join("fleet.json")),
        read(&root.join("fleet.json"))
    );
    assert_eq!(
        read(&folder.join("fleet-run.json")),
        json!({"version":2,"run_id":"run-1","build_id":BUILD})
    );
    run(root, &[], TEST, 2);
    run(root, &["--resume"], TEST, 0);
    run(root, &["--resume"], TEST, 0);
    assert_eq!(
        fs::read_to_string(root.join("calls")).unwrap(),
        "east\nwest\n"
    );
    let results = read(&folder.join("fleet-results.json"));
    assert_eq!(results["receipts"][0]["status"], "refuse");
    assert_eq!(results["receipts"][1]["observed_unit"], "west");
    assert_eq!(results["receipts"][1]["commands"], 1);
}

#[test]
fn commands_get_private_ros_logs_and_nested_latest_links_do_not_block_resume() {
    let dir = workspace();
    let root = dir.path();
    let test = [
        "--",
        "sh",
        "-ec",
        r#"
test -n "$ROS_LOG_DIR"
mkdir "$ROS_LOG_DIR/session"
ln -s session "$ROS_LOG_DIR/latest"
echo "$FLEET_UNIT" > "$ROS_LOG_DIR/latest/unit"
exec python3 -m unittest -q test_cell
"#,
    ];
    run(root, &["--jobs", "2"], &test, 0);
    let folder = root.join("qualification");
    let evidence = read(&folder.join("fleet-results.json"));
    for (index, unit) in ["west", "east"].iter().enumerate() {
        let job = evidence["receipts"][index]["job"].as_str().unwrap();
        let log = folder.join(job).join("ros-logs/latest/unit");
        assert_eq!(fs::read_to_string(log).unwrap().trim(), *unit);
    }
    run(root, &["--resume"], &test, 0);
    assert_eq!(read(&folder.join("fleet-results.json")), evidence);

    let custom = root.join("operator logs");
    fs::create_dir(&custom).unwrap();
    let out = command(root)
        .env("ROS_LOG_DIR", &custom)
        .args(["--unit", "west", "--out", "another run"])
        .args(test)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(1), "{out:?}");
    assert_eq!(
        fs::read_to_string(custom.join("latest/unit")).unwrap(),
        "west\n"
    );
}

#[test]
fn a_failed_unit_blocks_its_later_cases_but_not_independent_diagnostics_or_logs() {
    let dir = workspace();
    let root = dir.path();
    add_second_west_case(root);
    let script = r#"
import os
from cerulion_fleet import record
from observations import CASES
unit, model, firmware, status, commands = CASES[os.environ["FLEET_UNIT"]]
with open("calls", "a") as f:
    print(unit, os.environ["FLEET_FIRMWARE"], file=f)
record(unit=unit, model=model, firmware=firmware,
       status="fail" if unit=="west" else status, commands=commands)
"#;
    let test = ["--", "python3", "-c", script];
    let out = run(root, &[], &test, 1);
    let text = String::from_utf8(out.stdout).unwrap();
    assert!(text.contains("west rotary 2: failed"), "{text}");
    assert!(text.contains("west rotary 1: missing"), "{text}");
    assert!(text.contains("east rotary 2: verified"), "{text}");
    let results = read(&root.join("qualification/fleet-results.json"));
    assert_eq!(results["receipts"][0]["status"], "fail");
    assert_eq!(results["receipts"][1]["status"], "refuse");
    let failed = run(root, &["--resume"], &test, 1);
    assert!(String::from_utf8_lossy(&failed.stderr).contains("fresh run"));
    assert_eq!(
        fs::read_to_string(root.join("calls")).unwrap(),
        "west 2\neast 2\n"
    );
}

#[test]
fn a_passing_test_with_wrong_decisions_stops_later_jobs_on_that_unit() {
    let dir = workspace();
    let root = dir.path();
    add_second_west_case(root);
    let path = root.join("fleet.json");
    let mut inventory = read(&path);
    inventory["pairs"][0]["expected_decisions"] = json!(["adjust", "review"]);
    fs::write(path, inventory.to_string()).unwrap();
    let script = r#"
import os
from cerulion_fleet import record
from observations import CASES
unit, model, firmware, status, commands = CASES[os.environ["FLEET_UNIT"]]
record(unit=unit, model=model, firmware=firmware, status=status, commands=commands,
       decisions=['adjust','ok'] if unit=='west' else None)
"#;
    let out = run(root, &[], &["--", "python3", "-c", script], 1);
    let text = String::from_utf8(out.stdout).unwrap();
    for expected in [
        "west rotary 2: failed",
        "mismatched positions: 2",
        "west rotary 1: missing",
        "east rotary 2: verified",
    ] {
        assert!(text.contains(expected), "{text}");
    }
    assert_eq!(
        read(&root.join("qualification/fleet-results.json"))["receipts"]
            .as_array()
            .unwrap()
            .len(),
        2
    );
}

fn add_second_west_case(root: &Path) {
    let mut inventory = read(&root.join("fleet.json"));
    inventory["pairs"].as_array_mut().unwrap().insert(
        1,
        json!({"unit":"west","model":"rotary","firmware":"1","expect":"refuse"}),
    );
    fs::write(root.join("fleet.json"), inventory.to_string()).unwrap();
}

fn add_units(root: &Path, names: &[&str]) {
    let mut inventory = read(&root.join("fleet.json"));
    for name in names {
        inventory["pairs"]
            .as_array_mut()
            .unwrap()
            .push(json!({"unit":name,"model":"rotary","firmware":"2","expect":"pass"}));
    }
    fs::write(root.join("fleet.json"), inventory.to_string()).unwrap();
}

#[test]
fn two_slots_overlap_refill_and_publish_in_inventory_order_before_safe_resume() {
    let dir = workspace();
    let root = dir.path();
    add_second_west_case(root);
    add_units(root, &["north", "south"]);
    let script = r#"
import json, os, time
from pathlib import Path
from cerulion_fleet import record

def await_file(path):
    for _ in range(300):
        if Path(path).exists():
            return
        time.sleep(.01)
    raise AssertionError(path)

unit, fw = os.environ["FLEET_UNIT"], os.environ["FLEET_FIRMWARE"]
Path(unit + fw).touch(exist_ok=False)
finished = [json.loads(p.read_text()) for p in Path("qualification").glob("*/receipt.json")]
if (unit, fw) == ("west", "2"):
    await_file("refilled")
    record(unit="west", model="rotary", firmware="2", status="pass", commands=1)
elif unit == "east":
    await_file("west2")
    record(unit="east", model="rotary", firmware="2", status="refuse", commands=0)
elif unit == "north":
    assert [(r["unit"], r["status"]) for r in finished] == [("east", "refuse")]
    Path("refilled").touch()
    record(unit="north", model="rotary", firmware="2", status="pass", commands=1)
elif (unit, fw) == ("west", "1"):
    assert any((r["unit"], r["firmware"], r["status"]) == ("west", "2", "pass") for r in finished)
    record(unit="west", model="rotary", firmware="1", status="refuse", commands=0)
else:
    record(unit="south", model="rotary", firmware="2", status="pass", commands=1)
"#;
    let test = ["--", "python3", "-c", script];
    let selected = [
        "--jobs", "2", "--unit", "west", "--unit", "east", "--unit", "north",
    ];
    run(root, &selected, &test, 1);
    assert!(!root.join("south2").exists());
    let results = root.join("qualification/fleet-results.json");
    let partial = read(&results);
    let receipts = partial["receipts"].as_array().unwrap();
    let cases: Vec<_> = receipts
        .iter()
        .map(|r| (r["unit"].as_str().unwrap(), r["firmware"].as_str().unwrap()))
        .collect();
    assert_eq!(
        cases,
        [("west", "2"), ("west", "1"), ("east", "2"), ("north", "2")]
    );
    run(root, &["--resume", "--jobs", "2"], &test, 0);
    run(root, &["--resume"], &test, 0);
    let complete = read(&results);
    assert_eq!(&complete["receipts"].as_array().unwrap()[..4], receipts);
    assert_eq!(complete["receipts"][4]["unit"], "south");
}

#[test]
fn concurrent_failure_and_timeout_stop_only_their_own_queues() {
    let dir = workspace();
    let root = dir.path();
    add_second_west_case(root);
    add_units(root, &["north"]);
    let mut inventory = read(&root.join("fleet.json"));
    inventory["pairs"]
        .as_array_mut()
        .unwrap()
        .push(json!({"unit":"east","model":"rotary","firmware":"1","expect":"pass"}));
    fs::write(root.join("fleet.json"), inventory.to_string()).unwrap();
    let script = r#"
import os, signal, time
from cerulion_fleet import record
unit = os.environ["FLEET_UNIT"]
with open("calls", "a") as f:
    print(unit, os.environ["FLEET_FIRMWARE"], file=f)
if unit == "east":
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    record(unit="east", model="rotary", firmware="2", status="refuse", commands=0)
    time.sleep(8)
elif unit == "west":
    record(unit="west", model="rotary", firmware="2", status="fail", commands=0)
else:
    record(unit="north", model="rotary", firmware="2", status="pass", commands=1)
"#;
    let test = ["--", "python3", "-c", script];
    run(root, &["--jobs", "2", "--timeout-seconds", "1"], &test, 1);
    let evidence = read(&root.join("qualification/fleet-results.json"));
    let statuses: Vec<_> = evidence["receipts"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| r["status"].as_str().unwrap())
        .collect();
    assert_eq!(statuses, ["fail", "unverified", "pass"]);
    run(root, &["--jobs", "2", "--resume"], &test, 1);
    let calls = fs::read_to_string(root.join("calls")).unwrap();
    let mut cases: Vec<_> = calls.lines().collect();
    cases.sort_unstable();
    assert_eq!(cases, ["east 2", "north 2", "west 2"]);
}

#[test]
fn a_late_pass_is_unverified_and_the_next_unit_sees_the_checkpoint_but_no_live_child() {
    let dir = workspace();
    let root = dir.path();
    add_second_west_case(root);
    let script = r#"
import json, os, signal, subprocess, sys, time
from pathlib import Path
from cerulion_fleet import record
from observations import CASES
unit, model, firmware, status, commands = CASES[os.environ["FLEET_UNIT"]]
with open("calls", "a") as f:
    print(unit, os.environ["FLEET_FIRMWARE"], file=f)
if unit == "west":
    def late_pass(*args):
        record(unit=unit, model=model, firmware=firmware, status=status, commands=commands)
        sys.exit(0)
    signal.signal(signal.SIGTERM, late_pass)
    subprocess.Popen([sys.executable, "-c", """
import signal, os, time
signal.signal(signal.SIGTERM, signal.SIG_IGN)
with open('child', 'w') as f:
    print(os.getpid(), file=f)
time.sleep(8)
"""])
    time.sleep(8)
else:
    checkpoint, = Path("qualification").glob("*/receipt.json")
    assert json.loads(checkpoint.read_text())["status"] == "unverified"
    aggregate = json.loads(Path("qualification/fleet-results.json").read_text())
    assert aggregate["receipts"][0]["status"] == "unverified"
    try:
        os.kill(int(Path("child").read_text()), 0)
    except ProcessLookupError:
        pass
    else:
        raise AssertionError("descendant survived")
    record(unit=unit, model=model, firmware=firmware, status=status, commands=commands)
"#;
    let test = ["--", "python3", "-c", script];
    let out = run(root, &["--timeout-seconds", "1"], &test, 1);
    let text = String::from_utf8(out.stdout).unwrap();
    assert!(text.contains("west rotary 2: unverified"), "{text}");
    assert!(text.contains("west rotary 1: missing"), "{text}");
    assert!(text.contains("east rotary 2: verified"), "{text}");
    let folder = root.join("qualification");
    let results = read(&folder.join("fleet-results.json"));
    let west = &results["receipts"][0];
    assert_eq!(west["status"], "unverified");
    assert_eq!(west.get("commands"), Some(&Value::Null));
    let job = folder.join(west["job"].as_str().unwrap());
    assert_eq!(
        read(&job.join("receipt.json")).get("commands"),
        Some(&Value::Null)
    );
    assert_eq!(read(&job.join("result.json"))["status"], "pass");
    assert_eq!(read(&job.join("exit.json")), 124);
    assert!(fs::read_to_string(job.join("test.log"))
        .unwrap()
        .contains("Timeout"));
    assert_eq!(results["receipts"][1]["status"], "refuse");
    assert_eq!(results["receipts"][1]["commands"], 0);
    let failed = run(root, &["--resume"], &test, 1);
    assert!(String::from_utf8_lossy(&failed.stderr).contains("fresh run"));
    assert_eq!(
        fs::read_to_string(root.join("calls")).unwrap(),
        "west 2\neast 2\n"
    );
}

#[test]
fn a_normal_exit_cleans_up_background_children_and_a_changed_checkpoint_blocks_resume() {
    let dir = workspace();
    let root = dir.path();
    let script = r#"
from cerulion_fleet import record
import subprocess, sys
from pathlib import Path
p = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(8)"])
Path("background").write_text(str(p.pid))
record(unit="west", model="rotary", firmware="2", status="pass", commands=1)
"#;
    let test = ["--", "python3", "-c", script];
    run(root, &["--unit", "west"], &test, 1);
    let probe = Command::new("python3")
        .current_dir(root)
        .args([
            "-I",
            "-c",
            r#"
import os, time
from pathlib import Path
pid = int(Path("background").read_text())
for _ in range(100):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        break
    time.sleep(.01)
else:
    raise AssertionError("background child survived its parent")
"#,
        ])
        .output()
        .unwrap();
    assert!(probe.status.success(), "{probe:?}");
    let folder = root.join("qualification");
    let results = read(&folder.join("fleet-results.json"));
    let mut receipt = results["receipts"][0].clone();
    let job = folder.join(receipt["job"].as_str().unwrap());
    receipt["commands"] = json!(2);
    fs::write(job.join("receipt.json"), receipt.to_string()).unwrap();
    fs::remove_file(root.join("background")).unwrap();
    run(root, &["--resume"], &test, 2);
    assert!(!root.join("background").exists());
}

#[test]
fn interruption_saves_completed_cases_and_a_killed_collector_cannot_retry() {
    let test = [
        "--",
        "python3",
        "-c",
        r#"
import os, subprocess, sys, time
from pathlib import Path
from cerulion_fleet import record
unit = os.environ["FLEET_UNIT"]
with open("calls", "a") as f:
    print(unit, file=f)
if unit == "west":
    record(unit="west", model="rotary", firmware="2", status="pass", commands=1)
else:
    parent = os.getppid()
    Path(unit).write_text(str(os.getpid()))
    if unit == "north":
        subprocess.Popen([sys.executable, "-c", """
import os, signal, time
from pathlib import Path
signal.signal(signal.SIGTERM, signal.SIG_IGN)
Path("descendant").write_text(str(os.getpid()))
time.sleep(8)
"""])
    for _ in range(500):
        if os.getppid() != parent:
            break
        time.sleep(.01)
"#,
    ];
    for sig in ["SIGTERM", "SIGKILL"] {
        let dir = workspace();
        let root = dir.path();
        let mut cli = command(root);
        if sig == "SIGTERM" {
            add_units(root, &["north", "south"]);
            cli.args(["--jobs", "2"]);
        }
        let output = Command::new("python3")
            .current_dir(root)
            .env_clear()
            .envs(cli.get_envs().map(|(k, v)| (k, v.unwrap())))
            .env("TMPDIR", root)
            .args([
                "-I",
                "-c",
                r#"
import os, signal, subprocess, sys, time
from pathlib import Path
sig = getattr(signal, sys.argv[1])
markers = [Path("east")]
if sig == signal.SIGTERM:
    markers.extend([Path("north"), Path("descendant")])
p = subprocess.Popen(sys.argv[2:])
try:
    for _ in range(500):
        if all(path.exists() and path.stat().st_size for path in markers):
            break
        time.sleep(.01)
    children = [int(path.read_text()) for path in markers]
    argv = sys.argv[2:]
    argv.insert(argv.index("--"), "--resume")
    locked = subprocess.run(argv, timeout=3, capture_output=True)
    assert locked.returncode == 2 and b"Unresolved" not in locked.stderr, locked
    p.send_signal(sig)
    assert p.wait(timeout=5) == (130 if sig == signal.SIGTERM else -sig)
    if sig == signal.SIGTERM:
        for child in children:
            for _ in range(100):
                try:
                    os.kill(child, 0)
                except ProcessLookupError:
                    break
                time.sleep(.01)
            else:
                raise AssertionError('test survived interruption')
finally:
    if p.poll() is None:
        p.kill()
        p.wait(timeout=5)
"#,
                sig,
            ])
            .arg(cli.get_program())
            .args(cli.get_args())
            .args(test)
            .output()
            .unwrap();
        assert!(output.status.success(), "{output:?}");
        let folder = root.join("qualification");
        assert!(folder.join(".in-progress").is_file());
        let mut checkpoints: Vec<_> = fs::read_dir(&folder)
            .unwrap()
            .map(|entry| entry.unwrap().path().join("receipt.json"))
            .filter(|path| path.is_file())
            .map(|path| read(&path))
            .collect();
        assert_eq!(checkpoints.len(), 1);
        assert_eq!(checkpoints[0]["unit"], "west");
        assert_eq!(checkpoints[0]["status"], "pass");
        if sig == "SIGTERM" {
            checkpoints[0]["status"] = json!("unverified");
            checkpoints[0]["commands"] = Value::Null;
            assert_eq!(
                read(&folder.join("fleet-results.json"))["receipts"],
                json!(checkpoints)
            );
        }
        let out = run(root, &["--resume", "--jobs", "2"], &test, 2);
        assert!(String::from_utf8_lossy(&out.stderr).contains("Unresolved"));
        let calls = fs::read_to_string(root.join("calls")).unwrap();
        let mut units: Vec<_> = calls.lines().collect();
        units.sort_unstable();
        if sig == "SIGTERM" {
            assert_eq!(units, ["east", "north", "west"]);
        } else {
            assert_eq!(units, ["east", "west"]);
        }
    }
}

#[test]
fn a_partial_unverified_run_cannot_be_resumed_even_with_another_unit_selected() {
    for script in [
        "open('calls','a').write('x')",
        "open('calls','a').write('x'); import os; os.environ['FLEET_JOB']='other'; from cerulion_fleet import record; record(unit='west',model='rotary',firmware='2',status='pass',commands=1)",
        "open('calls','a').write('x'); from cerulion_fleet import record; record(unit='west',model='rotary',firmware=2,status='pass',commands=1)",
        "open('calls','a').write('x'); from cerulion_fleet import record; record(unit='west',model='rotary',firmware='2',status='pass',commands=1); raise SystemExit(4)",
    ] {
        let dir = workspace();
        let root = dir.path();
        let test = ["--", "python3", "-c", script];
        run(root, &["--unit", "west"], &test, 1);
        let out = run(root, &["--resume", "--unit", "east"], &test, 1);
        assert!(String::from_utf8_lossy(&out.stderr).contains("fresh run"));
        assert_eq!(fs::read_to_string(root.join("calls")).unwrap(),"x");
        assert_eq!(read(&root.join("qualification/fleet-results.json"))["receipts"][0]["status"], "unverified");
    }
}

#[test]
fn explicit_argv_is_required_and_custom_paths_are_literal() {
    let dir = workspace();
    let root = dir.path();
    run(root, &[], &[], 2);
    run(root, &[], &TEST[1..], 2);
    run(root, &["--cli", "other"], TEST, 2);
    run(root, &["--unit", "unknown"], TEST, 2);
    for invalid in ["0", "-1", "1.5", "86401"] {
        run(root, &["--timeout-seconds", invalid], TEST, 2);
    }
    for invalid in ["0", "-1", "1.5", "33", "auto", ""] {
        run(root, &["--jobs", invalid], TEST, 2);
    }
    run(root, &["--jobs"], TEST, 2);
    run(root, &["--jobs", "2", "--jobs", "3"], TEST, 2);
    assert!(!root.join("qualification").exists());
    assert!(!root.join("calls").exists());
    fs::rename(root.join("fleet.json"), root.join("units list.json")).unwrap();
    let flags = [
        "--inventory",
        "units list.json",
        "--out",
        "my results",
        "--unit",
        "east",
        "--unit",
        "west",
    ];
    run(root, &flags, TEST, 0);
    assert_eq!(
        fs::read_to_string(root.join("calls")).unwrap(),
        "west\neast\n"
    );
    assert!(root.join("my results/fleet-results.json").is_file());
}

#[test]
fn stale_or_unresolved_snapshots_never_start_another_test() {
    let dir = workspace();
    let root = dir.path();
    run(root, &["--unit", "west"], TEST, 1);
    let folder = root.join("qualification");
    run(
        root,
        &["--resume"],
        &["--", "python3", "-c", "open('unexpected', 'x')"],
        2,
    );
    assert!(!root.join("unexpected").exists());
    let manifest = folder.join("fleet-run.json");
    let original = fs::read(&manifest).unwrap();
    fs::write(
        &manifest,
        json!({"version":2,"run_id":"old","build_id":BUILD}).to_string(),
    )
    .unwrap();
    run(root, &["--resume"], TEST, 2);
    fs::write(&manifest, original).unwrap();
    let marker = folder.join(".in-progress");
    fs::File::create(&marker).unwrap();
    let interrupted = run(root, &["--resume", "--jobs", "2"], TEST, 2);
    assert!(String::from_utf8_lossy(&interrupted.stderr).contains("Unresolved"));
    fs::remove_file(marker).unwrap();
    fs::create_dir(folder.join("unfinished")).unwrap();
    let out = run(root, &["--resume"], TEST, 2);
    assert!(String::from_utf8_lossy(&out.stderr).contains("Unresolved"));
    assert_eq!(fs::read_to_string(root.join("calls")).unwrap(), "west\n");
}

#[test]
fn vendor_json_requires_a_fresh_session_successful_exit_and_checked_observations() {
    let dir = workspace();
    let root = dir.path();
    fs::write(
        root.join("vendor.py"),
        r#"
import json, os, sys
from observations import CASES
case = sys.argv[1]
serial, model, version, outcome, count = CASES[os.environ['STATION']]
assert 'FLEET_RESULT' not in os.environ
report = dict(session=os.environ['SESSION'], serial=serial, model=model,
              version=version, outcome=outcome, count=count)
report.update(offset=10, samples=[-10,1])
if case == 'cancel':
    report.update(offset=11, samples=[-11,0])
if case == 'coerce': report['samples'][1] = True
if case == 'absent': del report['offset']
if case == 'stale': report['session'] = 'prior'
if case == 'swap': report['serial'] = 'other'
if case == 'bad': report['count'] = -1
if outcome == 'pass' and case != 'missing':
    report['labels'] = ['review', 'ok'] if case != 'invalid' else ['unsafe label']
with open(os.environ['REPORT'], 'x') as f:
    json.dump(report, f)
if case == 'late': sys.exit(3)
"#,
    )
    .unwrap();
    fs::write(
        root.join("adapter.py"),
        r#"
import sys
from cerulion_fleet import run_json_test
def accepted(report):
    if report['count'] < 0: raise ValueError('bad measurements')
    return report['outcome'], report['count']
run_json_test([sys.executable, 'vendor.py', sys.argv[1]],
              unit_env='STATION', session_env='SESSION', report_env='REPORT',
              session_field='session', identity_fields=('serial','model','version'),
              expected_fields=None if sys.argv[1]=='null' else dict(offset=10, samples=[-10,1]),
              decisions_field='labels', check=accepted)
"#,
    )
    .unwrap();
    for case in [
        "normal", "late", "stale", "bad", "swap", "missing", "invalid", "cancel", "coerce",
        "absent", "null",
    ] {
        let argv = ["--", "python3", "adapter.py", case];
        run(root, &["--out", case], &argv, i32::from(case != "normal"));
        let folder = root.join(case);
        let evidence = read(&folder.join("fleet-results.json"));
        let rows = evidence["receipts"].as_array().unwrap();
        assert_eq!(rows.len(), 2);
        for row in rows {
            let job = row["job"].as_str().unwrap();
            let report = read(&folder.join(job).join(format!("{job}.json")));
            if case == "cancel" {
                let log = fs::read_to_string(folder.join(job).join("test.log")).unwrap();
                assert!(log.contains("offset; samples positions: 1, 2"), "{log}");
            }
            assert_eq!(report["session"] == job, case != "stale");
            if row["status"] == "pass" {
                assert_eq!(row["decisions"], json!(["review", "ok"]));
            } else {
                assert!(row.get("decisions").is_none());
            }
            match case {
                "missing" | "invalid" if row["unit"] == "east" => {
                    assert_eq!(row["status"], "refuse")
                }
                "normal" => {
                    assert_eq!(row["observed_unit"], row["unit"]);
                    assert_eq!(row["status"], report["outcome"]);
                }
                "swap" => assert_eq!(row["observed_unit"], "other"),
                _ => assert_eq!(row["status"], "unverified"),
            }
        }
    }
}

#[test]
fn explicit_logs_cannot_occupy_the_attempt_namespace() {
    let dir = workspace();
    let root = dir.path();
    for logs in ["qualification", "qualification/operator-logs"] {
        let out = command(root)
            .env("ROS_LOG_DIR", logs)
            .args(["--unit", "west"])
            .args(TEST)
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2), "{out:?}");
        assert!(String::from_utf8_lossy(&out.stderr).contains("ROS_LOG_DIR outside --out"));
        assert!(!root.join("qualification").exists());
        assert!(!root.join("calls").exists());
    }
    run(root, &["--unit", "west"], TEST, 1);
    run(root, &["--resume"], TEST, 0);
    assert_eq!(
        fs::read_to_string(root.join("calls")).unwrap(),
        "west\neast\n"
    );
}

#[test]
fn a_missing_count_does_not_erase_observed_identity() {
    let dir = workspace();
    let root = dir.path();
    let script="from cerulion_fleet import record; record(unit='east',model='rotary',firmware='2',status='unverified',commands=None)";
    run(
        root,
        &["--unit", "west"],
        &["--", "python3", "-c", script],
        1,
    );
    let result = read(&root.join("qualification/fleet-results.json"));
    let job = &result["receipts"][0];
    assert_eq!(job["observed_unit"], "east");
    assert_eq!(job["observed_model"], "rotary");
    assert_eq!(job["observed_firmware"], "2");
    assert_eq!(job["status"], "unverified");
    assert!(job["commands"].is_null());
}
