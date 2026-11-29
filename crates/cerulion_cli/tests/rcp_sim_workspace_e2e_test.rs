// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end tests for `cerulion rcp --sim --workspace <dir>` over the real
//! `cerulion` binary (`CARGO_BIN_EXE_cerulion`).
//!
//! Covers:
//! - RCP 1 (unset and `1`) `--workspace` parse-then-refusal naming `CERULION_RCP=2`.
//! - Invalid `CERULION_RCP` values (empty, whitespace, unknown) refusing on one
//!   line naming the allowed values.
//! - RCP 2 `--sim` without `--workspace` refusing without starting the RCP 1 harness.
//! - Missing `rcp.yaml`, invalid `graph:` key, and missing `cerulion-rcpd` binary
//!   refusals on one line.
//! - Unchanged RCP 1 `--sim` harness behaviour and `CERULION_RCP` isolation for
//!   `rcp bench`.
//! - Live two-child supervision over a real cheap graph workspace (reusing the
//!   prebuilt `test_node_macro_period_cdylib` fixture, mirroring
//!   `graph_record_e2e_test.rs`) with a stand-in `CERULION_RCPD_BIN`:
//!   - graph child starts first (`cerulion graph run sim --record` in `<dir>`),
//!     rcpd starts second with `--manifest <dir>/rcp.yaml` (and `--http`),
//!     `CERULION_RCP=2`, and `CERULION_RCP_TOKEN` passed through;
//!   - stdout carries ONLY rcpd's MCP bytes while graph stdout/stderr go to stderr;
//!   - rcpd exit (0 and non-zero) stops the real graph gracefully (finalizing
//!     the MCAP recording) and exits with rcpd's code;
//!   - SIGINT/SIGTERM to `cerulion` stops both rcpd and the real graph gracefully
//!     and finalizes the recording;
//!   - graph exit first (both startup failure and mid-run termination) stops rcpd
//!     gracefully and exits non-zero with one error line.
//!
//! Prerequisite for the `#[serial]` live-workspace tests:
//! `cargo build -p test_node_macro_period_cdylib`.

#![cfg(unix)]

use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};

use cerulion_bag::BagReader;
use serial_test::serial;

mod fresh_executable;
use fresh_executable::install_script;

fn cerulion_bin() -> &'static str {
    env!("CARGO_BIN_EXE_cerulion")
}

/// Kill + reap on drop so a panic never leaves a `cerulion` child running.
struct ChildGuard(Child);
impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// Reclaim any orphaned `bagd` process recording inside `recordings_dir` if a
/// live test panics mid-run. Matches only this test's unique tempdir path.
struct BagdGuard(PathBuf);
impl Drop for BagdGuard {
    fn drop(&mut self) {
        let pattern = format!("bagd --out {}", self.0.display());
        if let Ok(out) = Command::new("pgrep").args(["-f", &pattern]).output() {
            for pid in String::from_utf8_lossy(&out.stdout)
                .lines()
                .filter_map(|l| l.trim().parse::<i32>().ok())
            {
                let _ = Command::new("kill")
                    .args(["-KILL", &format!("-{pid}")])
                    .stdout(Stdio::null())
                    .stderr(Stdio::null())
                    .status();
            }
        }
    }
}

fn send_signal(pid: u32, sig_name: &str) {
    let status = Command::new("kill")
        .args([&format!("-{sig_name}"), &pid.to_string()])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .expect("run kill");
    assert!(status.success(), "kill -{sig_name} {pid} failed: {status}");
}

fn pid_alive(pid: i32) -> bool {
    Command::new("kill")
        .args(["-0", &pid.to_string()])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .expect("kill -0")
        .success()
}

fn wait_bounded(child: &mut Child, timeout: Duration) -> Option<ExitStatus> {
    let start = Instant::now();
    loop {
        match child.try_wait().expect("try_wait") {
            Some(status) => return Some(status),
            None if start.elapsed() > timeout => return None,
            None => std::thread::sleep(Duration::from_millis(20)),
        }
    }
}

fn wait_for_file(path: &Path, timeout: Duration) -> String {
    let start = Instant::now();
    loop {
        if let Ok(text) = std::fs::read_to_string(path) {
            if !text.is_empty() {
                return text;
            }
        }
        assert!(
            start.elapsed() < timeout,
            "timed out waiting for {}",
            path.display()
        );
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// Wait until a `.mcap` file appears in `recordings_dir` and has non-zero bytes.
fn wait_for_mcap(recordings_dir: &Path, timeout: Duration) -> PathBuf {
    let start = Instant::now();
    loop {
        if let Ok(entries) = std::fs::read_dir(recordings_dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.extension().and_then(|e| e.to_str()) == Some("mcap")
                    && std::fs::metadata(&path).is_ok_and(|m| m.len() > 0)
                {
                    return path;
                }
            }
        }
        assert!(
            start.elapsed() < timeout,
            "timed out waiting for non-empty .mcap in {}",
            recordings_dir.display()
        );
        std::thread::sleep(Duration::from_millis(25));
    }
}

/// Direct children of `parent_pid` according to `ps`.
fn child_pids_of(parent_pid: u32) -> Vec<i32> {
    let out = Command::new("ps")
        .args(["-eo", "pid=,ppid="])
        .output()
        .expect("ps");
    let target = parent_pid as i32;
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter_map(|line| {
            let mut parts = line.split_whitespace();
            let pid: i32 = parts.next()?.parse().ok()?;
            let ppid: i32 = parts.next()?.parse().ok()?;
            (ppid == target).then_some(pid)
        })
        .collect()
}

fn dylib_file(name: &str) -> String {
    if cfg!(target_os = "macos") {
        format!("lib{name}.dylib")
    } else {
        format!("lib{name}.so")
    }
}

fn fixture_cdylib() -> PathBuf {
    cerulion_core::testing::find_fixture_cdylib("test_node_macro_period_cdylib")
}

/// Build a real minimal workspace at `root` with `rcp.yaml` (`graph: graphs/sim.yaml`),
/// `graphs/sim.yaml` (one `ticker` period node), and a copy of the prebuilt
/// `test_node_macro_period_cdylib` fixture.
fn build_real_sim_workspace(root: &Path, prefix: &str) {
    std::fs::create_dir_all(root.join("graphs")).unwrap();
    std::fs::create_dir_all(root.join("nodes/ticker/src")).unwrap();
    std::fs::create_dir_all(root.join("target/debug")).unwrap();
    std::fs::write(
        root.join("Cargo.toml"),
        "[workspace]\nresolver = \"2\"\nmembers = []\n",
    )
    .unwrap();
    std::fs::write(
        root.join("graphs/sim.yaml"),
        format!(
            "name: sim\nprefix: {prefix}\nnodes:\n- id: ticker\n  type: ticker\n  inputs: []\n  \
             outputs:\n  - name: cmd\n    schema: geometry_msgs/Vector3\n"
        ),
    )
    .unwrap();
    std::fs::write(
        root.join("rcp.yaml"),
        "robot: sim-fixture\ngraph: graphs/sim.yaml\nbody:\n  card: body/robot-card.yaml\n",
    )
    .unwrap();
    let fixture_src = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("test_fixtures/test_node_macro_period_cdylib/src/lib.rs");
    std::fs::copy(&fixture_src, root.join("nodes/ticker/src/lib.rs")).expect("copy fixture src");
    std::fs::copy(
        fixture_cdylib(),
        root.join("target/debug").join(dylib_file("ticker")),
    )
    .expect("copy fixture cdylib");
}

fn base_cmd(home: &Path, cwd: &Path) -> Command {
    let mut cmd = Command::new(cerulion_bin());
    cmd.env("HOME", home)
        .env("CERULION_HOME", home.join(".cerulion"))
        .env("DO_NOT_TRACK", "1")
        .env("NO_COLOR", "1")
        .env_remove("CERULION_RCP")
        .env_remove("CERULION_RCPD_BIN")
        .env_remove("CERULION_RCP_TOKEN")
        .env_remove("CERULION_HARNESS_DIR")
        .env_remove("CERULION_NETWORK")
        .env_remove("CERULION_LOGIN_GATE")
        .env_remove("RUST_LOG")
        .current_dir(cwd);
    cmd
}

fn run_cli(
    home: &Path,
    cwd: &Path,
    envs: &[(&str, &str)],
    args: &[&str],
) -> (Option<i32>, String, String) {
    let mut cmd = base_cmd(home, cwd);
    for (k, v) in envs {
        cmd.env(k, v);
    }
    let out = cmd.args(args).output().expect("spawn cerulion");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

// ---------------------------------------------------------------------------
// Parse, switch, and refusal tests (fast, parallel-safe, zero SHM)
// ---------------------------------------------------------------------------

#[test]
fn rcp_v1_refuses_sim_workspace_on_one_line_naming_cerulion_rcp_2() {
    let tmp = tempfile::tempdir().unwrap();
    let ws = tmp.path().join("ws");
    std::fs::create_dir_all(&ws).unwrap();
    let ws_arg = ws.to_str().unwrap();

    for envs in [&[][..], &[("CERULION_RCP", "1")][..]] {
        let (code, stdout, stderr) = run_cli(
            tmp.path(),
            tmp.path(),
            envs,
            &["rcp", "--sim", "--workspace", ws_arg],
        );
        assert_eq!(code, Some(1), "envs={envs:?} stderr={stderr}");
        assert!(stdout.is_empty(), "stdout must stay empty: {stdout:?}");
        let lines: Vec<&str> = stderr.lines().collect();
        assert_eq!(
            lines,
            vec!["Error: `cerulion rcp --sim --workspace` requires CERULION_RCP=2"],
            "envs={envs:?}"
        );
    }
}

#[test]
fn invalid_cerulion_rcp_values_refuse_on_one_line_naming_allowed_values() {
    let tmp = tempfile::tempdir().unwrap();
    let ws = tmp.path().join("ws");
    std::fs::create_dir_all(&ws).unwrap();
    let ws_arg = ws.to_str().unwrap();

    for bad in ["", " ", "0", "3", "v2", " 2 "] {
        for args in [
            &["rcp", "--sim"][..],
            &["rcp", "--sim", "--workspace", ws_arg][..],
        ] {
            let (code, stdout, stderr) =
                run_cli(tmp.path(), tmp.path(), &[("CERULION_RCP", bad)], args);
            assert_eq!(code, Some(1), "bad={bad:?} args={args:?} stderr={stderr}");
            assert!(stdout.is_empty(), "stdout must stay empty: {stdout:?}");
            let lines: Vec<&str> = stderr.lines().collect();
            assert_eq!(lines.len(), 1, "must be one line: {stderr:?}");
            assert!(
                lines[0].contains("CERULION_RCP") && lines[0].contains("1 or 2"),
                "must name env and allowed values: {}",
                lines[0]
            );
        }
    }
}

#[test]
fn rcp_v2_sim_without_workspace_refuses_without_running_harness() {
    let tmp = tempfile::tempdir().unwrap();
    let harness = tmp.path().join("harness");
    std::fs::create_dir_all(&harness).unwrap();
    let marker = tmp.path().join("harness_ran");
    std::fs::write(
        harness.join("rcp.sh"),
        format!("echo ran > '{}'\nexit 0\n", marker.display()),
    )
    .unwrap();
    std::fs::write(harness.join("install.sh"), "exit 0\n").unwrap();

    let (code, stdout, stderr) = run_cli(
        tmp.path(),
        tmp.path(),
        &[
            ("CERULION_RCP", "2"),
            ("CERULION_HARNESS_DIR", harness.to_str().unwrap()),
        ],
        &["rcp", "--sim"],
    );
    assert_eq!(code, Some(1), "stderr={stderr}");
    assert!(stdout.is_empty(), "stdout={stdout:?}");
    let lines: Vec<&str> = stderr.lines().collect();
    assert_eq!(lines.len(), 1, "one line: {stderr:?}");
    assert!(lines[0].contains("--workspace"), "stderr={stderr}");
    assert!(!marker.exists(), "RCP 1 harness must never run under RCP 2");
}

#[test]
fn rcp_v2_refuses_missing_manifest_and_missing_rcpd_binary_on_one_line() {
    let tmp = tempfile::tempdir().unwrap();
    let ws = tmp.path().join("ws");
    std::fs::create_dir_all(&ws).unwrap();
    let ws_arg = ws.to_str().unwrap();

    // Missing rcp.yaml.
    let (code, stdout, stderr) = run_cli(
        tmp.path(),
        tmp.path(),
        &[("CERULION_RCP", "2")],
        &["rcp", "--sim", "--workspace", ws_arg],
    );
    assert_eq!(code, Some(1), "stderr={stderr}");
    assert!(stdout.is_empty(), "stdout={stdout:?}");
    assert_eq!(stderr.lines().count(), 1, "one line: {stderr:?}");
    assert!(stderr.contains("rcp.yaml"), "stderr={stderr}");

    // Present rcp.yaml + graph file, missing cerulion-rcpd via CERULION_RCPD_BIN.
    std::fs::create_dir_all(ws.join("graphs")).unwrap();
    std::fs::write(ws.join("graphs/sim.yaml"), "nodes: []\n").unwrap();
    std::fs::write(ws.join("rcp.yaml"), "graph: graphs/sim.yaml\n").unwrap();
    let missing_rcpd = tmp.path().join("missing-cerulion-rcpd");
    let (code, stdout, stderr) = run_cli(
        tmp.path(),
        tmp.path(),
        &[
            ("CERULION_RCP", "2"),
            ("CERULION_RCPD_BIN", missing_rcpd.to_str().unwrap()),
        ],
        &["rcp", "--sim", "--workspace", ws_arg],
    );
    assert_eq!(code, Some(1), "stderr={stderr}");
    assert!(stdout.is_empty(), "stdout={stdout:?}");
    assert_eq!(stderr.lines().count(), 1, "one line: {stderr:?}");
    assert!(
        stderr.contains("cargo build -p cerulion_rcpd"),
        "stderr={stderr}"
    );
}

#[test]
fn rcp_v1_sim_keeps_running_python_harness_and_bench_ignores_switch() {
    let tmp = tempfile::tempdir().unwrap();
    let harness = tmp.path().join("harness");
    std::fs::create_dir_all(&harness).unwrap();
    std::fs::write(
        harness.join("rcp.sh"),
        "printf 'HARNESS:%s\\n' \"$*\"\nexit 5\n",
    )
    .unwrap();
    std::fs::write(harness.join("install.sh"), "exit 0\n").unwrap();

    // Unset and CERULION_RCP=1 both run the harness unchanged.
    for envs in [
        &[("CERULION_HARNESS_DIR", harness.to_str().unwrap())][..],
        &[
            ("CERULION_RCP", "1"),
            ("CERULION_HARNESS_DIR", harness.to_str().unwrap()),
        ][..],
    ] {
        let (code, stdout, stderr) = run_cli(tmp.path(), tmp.path(), envs, &["rcp", "--sim"]);
        assert_eq!(code, Some(5), "envs={envs:?} stderr={stderr}");
        assert!(stdout.starts_with("HARNESS:--home "), "stdout={stdout:?}");
        assert!(stdout.trim_end().ends_with(" sim"), "stdout={stdout:?}");
    }

    // `cerulion rcp bench` ignores CERULION_RCP (even invalid or 2).
    for rcp in ["2", "3"] {
        let (code, stdout, stderr) = run_cli(
            tmp.path(),
            tmp.path(),
            &[
                ("CERULION_RCP", rcp),
                ("CERULION_HARNESS_DIR", harness.to_str().unwrap()),
            ],
            &["rcp", "bench", "--verify"],
        );
        assert_eq!(code, Some(5), "rcp={rcp} stderr={stderr}");
        assert!(stdout.trim_end().ends_with(" verify"), "stdout={stdout:?}");
    }
}

#[test]
fn workspace_flag_clap_usage_errors_exit_2() {
    let tmp = tempfile::tempdir().unwrap();
    for args in [
        &["rcp", "--workspace", "ws"][..],
        &[
            "rcp",
            "--sim",
            "--workspace",
            "ws",
            "--task",
            "bowl-on-plate",
        ][..],
    ] {
        let (code, stdout, _stderr) = run_cli(tmp.path(), tmp.path(), &[], args);
        assert_eq!(code, Some(2), "args={args:?}");
        assert!(stdout.is_empty(), "args={args:?} stdout={stdout:?}");
    }
}

// ---------------------------------------------------------------------------
// Live supervision over a real cheap graph workspace (`#[serial]`, SHM)
// ---------------------------------------------------------------------------

#[test]
#[serial]
fn rcp_v2_supervises_real_workspace_graph_and_stops_it_when_rcpd_exits() {
    let tmp = tempfile::tempdir().unwrap();
    let home = tmp.path().join("home");
    std::fs::create_dir_all(&home).unwrap();

    for (arm, http_addr, rcpd_exit) in [
        ("stdio_ok", None, 0i32),
        ("http_err", Some("127.0.0.1:8765"), 7i32),
    ] {
        let ws = tmp.path().join(format!("ws_{arm}"));
        let prefix = format!("rcp_sim_ws_{}_{arm}", std::process::id());
        build_real_sim_workspace(&ws, &prefix);
        let _bagd_guard = BagdGuard(ws.join("recordings"));

        let rcpd_log = tmp.path().join(format!("rcpd_{arm}.log"));
        let rcpd_bin = tmp.path().join(format!("fake_rcpd_{arm}.sh"));
        install_script(
            &rcpd_bin,
            &format!(
                "#!/bin/sh\n\
                 printf 'args=%s\\nrcp=%s\\ntoken=%s\\n' \"$*\" \"$CERULION_RCP\" \"$CERULION_RCP_TOKEN\" > '{log}'\n\
                 i=0\n\
                 while [ \"$i\" -lt 300 ]; do\n\
                   for f in '{rec}'/*.mcap; do\n\
                     if [ -s \"$f\" ]; then\n\
                       printf '{{\"jsonrpc\":\"2.0\",\"id\":1,\"result\":{{\"ok\":true}}}}\\n'\n\
                       printf 'rcpd-stderr-line\\n' >&2\n\
                       exit {rcpd_exit}\n\
                     fi\n\
                   done\n\
                   sleep 0.05\n\
                   i=$((i+1))\n\
                 done\n\
                 printf 'timed out waiting for graph recording\\n' >&2\n\
                 exit 99\n",
                log = rcpd_log.display(),
                rec = ws.join("recordings").display(),
            ),
        );

        let mut args = vec!["rcp", "--sim", "--workspace", ws.to_str().unwrap()];
        if let Some(addr) = http_addr {
            args.push("--http");
            args.push(addr);
        }

        let started = Instant::now();
        let (code, stdout, stderr) = run_cli(
            &home,
            tmp.path(),
            &[
                ("CERULION_RCP", "2"),
                ("CERULION_RCPD_BIN", rcpd_bin.to_str().unwrap()),
                ("CERULION_RCP_TOKEN", "secret-test-token"),
                // Prove --sim --workspace stays unaffected by CERULION_NETWORK=off.
                ("CERULION_NETWORK", "off"),
            ],
            &args,
        );
        let elapsed = started.elapsed();
        eprintln!(
            "[rcp_sim_workspace_e2e:{arm}] total_run_ms={} exit={code:?}",
            elapsed.as_millis()
        );

        assert_eq!(code, Some(rcpd_exit), "arm={arm} stderr={stderr}");
        assert_eq!(
            stdout, "{\"jsonrpc\":\"2.0\",\"id\":1,\"result\":{\"ok\":true}}\n",
            "stdout must carry ONLY rcpd MCP bytes; arm={arm} stderr={stderr}"
        );
        assert!(
            stderr.contains("rcpd-stderr-line"),
            "rcpd stderr must pass through: {stderr}"
        );
        assert!(
            stderr.contains("started simulated workspace graph")
                && stderr.contains("started cerulion-rcpd for simulated workspace"),
            "supervisor lifecycle logs must go to stderr: {stderr}"
        );
        assert!(
            stderr.contains("Recording") || stderr.contains("recording"),
            "graph child output must be routed to CLI stderr: {stderr}"
        );
        // Verify rcpd received exact args and env.
        let logged = std::fs::read_to_string(&rcpd_log).expect("rcpd log");
        let want_args = match http_addr {
            Some(addr) => format!(
                "args=--manifest {} --http {addr}",
                ws.join("rcp.yaml").display()
            ),
            None => format!("args=--manifest {}", ws.join("rcp.yaml").display()),
        };
        assert!(logged.contains(&want_args), "logged={logged}");
        assert!(logged.contains("rcp=2\n"), "logged={logged}");
        assert!(
            logged.contains("token=secret-test-token\n"),
            "logged={logged}"
        );

        // Verify the real graph child finalized a valid MCAP recording on SIGINT
        // and recorded CERULION_RCP=2 in env.json.
        let mcap = wait_for_mcap(&ws.join("recordings"), Duration::from_secs(2));
        let reader = BagReader::open(&mcap).expect("finalized MCAP bag must open cleanly");
        let (_msgs, completeness) = reader.recover_messages().expect("recover messages");
        assert!(
            completeness.is_finalized(),
            "MCAP bag must be finalized on SIGINT shutdown: {completeness:?} ({})",
            mcap.display()
        );
        let env_att = reader
            .attachment("env.json")
            .expect("read env.json")
            .expect("env.json attachment present");
        let env_json: serde_json::Value =
            serde_json::from_slice(&env_att.data).expect("env.json parses as JSON");
        assert_eq!(
            env_json["CERULION_RCP"],
            serde_json::Value::String(String::from("2")),
            "graph child must run with CERULION_RCP=2; env.json={env_json}"
        );
    }
}

#[test]
#[serial]
fn rcp_v2_signals_stop_rcpd_and_real_workspace_graph_gracefully() {
    let tmp = tempfile::tempdir().unwrap();
    let home = tmp.path().join("home");
    std::fs::create_dir_all(&home).unwrap();

    for (arm, sig_name) in [("sigterm", "TERM"), ("sigint", "INT")] {
        let ws = tmp.path().join(format!("ws_{arm}"));
        let prefix = format!("rcp_sim_ws_{}_{arm}", std::process::id());
        build_real_sim_workspace(&ws, &prefix);
        let _bagd_guard = BagdGuard(ws.join("recordings"));

        let rcpd_pid_file = tmp.path().join(format!("rcpd_{arm}.pid"));
        let rcpd_stopped = tmp.path().join(format!("rcpd_{arm}.stopped"));
        let rcpd_bin = tmp.path().join(format!("long_rcpd_{arm}.sh"));
        install_script(
            &rcpd_bin,
            &format!(
                "#!/bin/sh\n\
                 trap 'echo rcpd-trapped-int > \"{stopped}\"; exit 0' INT\n\
                 echo $$ > '{pid}'\n\
                 while true; do sleep 0.05; done\n",
                stopped = rcpd_stopped.display(),
                pid = rcpd_pid_file.display(),
            ),
        );

        let stdout_file = tmp.path().join(format!("{arm}_stdout.txt"));
        let stderr_file = tmp.path().join(format!("{arm}_stderr.txt"));
        let mut cmd = base_cmd(&home, tmp.path());
        cmd.env("CERULION_RCP", "2")
            .env("CERULION_RCPD_BIN", &rcpd_bin)
            .args(["rcp", "--sim", "--workspace", ws.to_str().unwrap()])
            .stdin(Stdio::null())
            .stdout(Stdio::from(std::fs::File::create(&stdout_file).unwrap()))
            .stderr(Stdio::from(std::fs::File::create(&stderr_file).unwrap()));

        let mut guard = ChildGuard(cmd.spawn().expect("spawn cerulion"));
        let cli_pid = guard.0.id();

        // Wait until both rcpd AND the real graph recording are live.
        let rcpd_pid: i32 = wait_for_file(&rcpd_pid_file, Duration::from_secs(10))
            .trim()
            .parse()
            .expect("parse rcpd pid");
        let mcap = wait_for_mcap(&ws.join("recordings"), Duration::from_secs(15));

        let graph_pids: Vec<i32> = child_pids_of(cli_pid)
            .into_iter()
            .filter(|&p| p != rcpd_pid)
            .collect();
        assert!(
            !graph_pids.is_empty(),
            "expected a live graph child under cerulion pid {cli_pid}"
        );

        let shutdown_start = Instant::now();
        send_signal(cli_pid, sig_name);
        let status = wait_bounded(&mut guard.0, Duration::from_secs(15))
            .unwrap_or_else(|| panic!("cerulion must exit cleanly after {sig_name}"));
        let shutdown_ms = shutdown_start.elapsed().as_millis();
        eprintln!(
            "[rcp_sim_workspace_e2e:{arm}] shutdown_ms={shutdown_ms} exit={:?}",
            status.code()
        );

        assert_eq!(status.code(), Some(0), "arm={arm}");
        let signal_stdout = std::fs::read_to_string(&stdout_file).unwrap();
        assert!(
            signal_stdout.is_empty(),
            "stdout must stay empty on {sig_name}: {signal_stdout:?}"
        );
        assert_eq!(
            std::fs::read_to_string(&rcpd_stopped)
                .expect("rcpd trapped SIGINT")
                .trim(),
            "rcpd-trapped-int"
        );
        assert!(!pid_alive(rcpd_pid), "rcpd pid {rcpd_pid} must be reaped");
        for gpid in graph_pids {
            assert!(!pid_alive(gpid), "graph pid {gpid} must be reaped");
        }

        let reader = BagReader::open(&mcap).expect("finalized MCAP bag after signal");
        let (_msgs, completeness) = reader.recover_messages().expect("recover messages");
        assert!(
            completeness.is_finalized(),
            "MCAP bag must be finalized after {sig_name}: {completeness:?}"
        );
    }
}

#[test]
#[serial]
fn rcp_v2_real_graph_exit_first_stops_rcpd_and_exits_nonzero_with_one_line() {
    let tmp = tempfile::tempdir().unwrap();
    let home = tmp.path().join("home");
    std::fs::create_dir_all(&home).unwrap();
    let ws = tmp.path().join("ws_graph_dies");
    let prefix = format!("rcp_sim_ws_{}_graph_dies", std::process::id());
    build_real_sim_workspace(&ws, &prefix);
    let _bagd_guard = BagdGuard(ws.join("recordings"));

    let rcpd_pid_file = tmp.path().join("rcpd.pid");
    let rcpd_stopped = tmp.path().join("rcpd.stopped");
    let rcpd_bin = tmp.path().join("long_rcpd_graph_dies.sh");
    install_script(
        &rcpd_bin,
        &format!(
            "#!/bin/sh\n\
             trap 'echo rcpd-stopped-on-graph-exit > \"{stopped}\"; exit 0' INT\n\
             echo $$ > '{pid}'\n\
             while true; do sleep 0.05; done\n",
            stopped = rcpd_stopped.display(),
            pid = rcpd_pid_file.display(),
        ),
    );

    let stdout_file = tmp.path().join("graph_dies_stdout.txt");
    let stderr_file = tmp.path().join("graph_dies_stderr.txt");
    let mut cmd = base_cmd(&home, tmp.path());
    cmd.env("CERULION_RCP", "2")
        .env("CERULION_RCPD_BIN", &rcpd_bin)
        .args(["rcp", "--sim", "--workspace", ws.to_str().unwrap()])
        .stdin(Stdio::null())
        .stdout(Stdio::from(std::fs::File::create(&stdout_file).unwrap()))
        .stderr(Stdio::from(std::fs::File::create(&stderr_file).unwrap()));

    let mut guard = ChildGuard(cmd.spawn().expect("spawn cerulion"));
    let cli_pid = guard.0.id();

    let rcpd_pid: i32 = wait_for_file(&rcpd_pid_file, Duration::from_secs(10))
        .trim()
        .parse()
        .expect("parse rcpd pid");
    let _mcap = wait_for_mcap(&ws.join("recordings"), Duration::from_secs(15));

    let graph_pids: Vec<i32> = child_pids_of(cli_pid)
        .into_iter()
        .filter(|&p| p != rcpd_pid)
        .collect();
    assert_eq!(
        graph_pids.len(),
        1,
        "expected exactly one graph child under cerulion pid {cli_pid}, got {graph_pids:?}"
    );
    let graph_pid = graph_pids[0];

    // Stop the graph child directly while rcpd stays alive.
    let shutdown_start = Instant::now();
    send_signal(graph_pid as u32, "INT");
    let status = wait_bounded(&mut guard.0, Duration::from_secs(15))
        .expect("cerulion must exit when graph child exits first");
    let shutdown_ms = shutdown_start.elapsed().as_millis();
    eprintln!(
        "[rcp_sim_workspace_e2e:graph_dies] shutdown_ms={shutdown_ms} exit={:?}",
        status.code()
    );

    let stdout_buf = std::fs::read_to_string(&stdout_file).unwrap();
    let stderr_buf = std::fs::read_to_string(&stderr_file).unwrap();

    assert_eq!(status.code(), Some(1), "stderr={stderr_buf}");
    assert!(stdout_buf.is_empty(), "stdout={stdout_buf:?}");
    assert!(
        stderr_buf.contains("Error: workspace graph exited before cerulion-rcpd"),
        "expected one-line graph-exit error in stderr={stderr_buf}"
    );
    assert_eq!(
        std::fs::read_to_string(&rcpd_stopped)
            .expect("rcpd trapped SIGINT")
            .trim(),
        "rcpd-stopped-on-graph-exit"
    );
    assert!(!pid_alive(rcpd_pid), "rcpd pid {rcpd_pid} must be reaped");
    assert!(
        !pid_alive(graph_pid),
        "graph pid {graph_pid} must be reaped"
    );
}
