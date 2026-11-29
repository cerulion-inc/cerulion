// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end tests for `cerulion rcp --sim --workspace <dir>` over `cerulion`.
//! Prerequisites for the `#[serial]` tests: `cargo build -p test_node_macro_period_cdylib -p cerulion_rcpd`.

#![cfg(unix)]

use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use cerulion_bag::BagReader;
use serial_test::serial;

mod fresh_executable;
use fresh_executable::install_script;

struct BagdGuard(PathBuf);
impl Drop for BagdGuard {
    fn drop(&mut self) {
        let pat = format!("bagd --out {}", self.0.display());
        let _ = Command::new("pkill").args(["-KILL", "-f", &pat]).output();
    }
}

fn run_cli(
    home: &Path,
    cwd: &Path,
    envs: &[(&str, &str)],
    args: &[&str],
) -> (Option<i32>, String, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    c.env("HOME", home)
        .env("CERULION_HOME", home.join(".cerulion"));
    c.envs([("DO_NOT_TRACK", "1"), ("NO_COLOR", "1")])
        .current_dir(cwd);
    for k in "CARGO_TARGET_DIR CERULION_RCP CERULION_RCPD_BIN CERULION_RCP_TOKEN CERULION_HARNESS_DIR CERULION_NETWORK CERULION_LOGIN_GATE RUST_LOG".split_whitespace() {
        c.env_remove(k);
    }
    let o = c
        .envs(envs.iter().copied())
        .args(args)
        .output()
        .expect("spawn cerulion");
    let out = String::from_utf8_lossy(&o.stdout).into();
    let err = String::from_utf8_lossy(&o.stderr).into();
    (o.status.code(), out, err)
}

#[test]
fn rcp_sim_workspace_refusal_wiring_v1_routing_and_graph_exit_first() {
    let tmp = tempfile::tempdir().unwrap();
    let r = tmp.path();
    let (ws, hd, mark) = (r.join("ws"), r.join("h"), r.join("ran"));
    fs::create_dir_all(ws.join("graphs")).unwrap();
    fs::create_dir_all(&hd).unwrap();
    let sh = format!(
        "echo x > '{}'\nprintf 'H:%s\\n' \"$*\"\nexit 5\n",
        mark.display()
    );
    fs::write(hd.join("rcp.sh"), sh).unwrap();
    fs::write(hd.join("install.sh"), "exit 0\n").unwrap();
    let (w, h) = (ws.to_str().unwrap(), hd.to_str().unwrap());
    let run = |e: &[(&str, &str)], a: &[&str]| run_cli(r, r, e, a);
    let sw = ["rcp", "--sim", "--workspace", w];
    let (v2, hd_env) = (("CERULION_RCP", "2"), ("CERULION_HARNESS_DIR", h));
    let refuse = |e: &[(&str, &str)], a: &[&str], want: &str| {
        let (code, out, err) = run(e, a);
        assert!(
            code == Some(1) && out.is_empty() && err.lines().count() == 1 && err.contains(want),
            "err={err:?}"
        );
    };
    let v1_msg = "Error: `cerulion rcp --sim --workspace` requires CERULION_RCP=2";
    refuse(&[], &sw, v1_msg);
    refuse(
        &[("CERULION_RCP", "3")],
        &["rcp", "--sim"],
        "allowed values are 1, 2",
    );
    refuse(&[v2, hd_env], &["rcp", "--sim"], "--workspace");
    refuse(&[v2], &sw, "rcp.yaml");
    assert!(!mark.exists());

    fs::write(ws.join("Cargo.toml"), "[workspace]\nmembers = []\n").unwrap();
    fs::write(ws.join("rcp.yaml"), "graph: graphs/missing.yaml\n").unwrap();
    let nr = r.join("no-rcpd");
    let no_r = ("CERULION_RCPD_BIN", nr.to_str().unwrap());
    refuse(&[v2, no_r], &sw, "cargo build -p cerulion_rcpd");

    // Graph-exit-first over real binary (missing graph delegates to `graph run`): full exact Error line.
    let fake = r.join("wait.sh");
    install_script(
        &fake,
        "#!/bin/sh\ntrap 'exit 0' INT\nwhile true; do sleep 0.05; done\n",
    );
    let (code, out, err) = run(&[v2, ("CERULION_RCPD_BIN", fake.to_str().unwrap())], &sw);
    let want =
        "Error: workspace graph exited before cerulion-rcpd (exit status 1); stopped cerulion-rcpd";
    assert!(
        code == Some(1) && out.is_empty() && err.contains("missing"),
        "err={err}"
    );
    assert_eq!(err.lines().last(), Some(want), "err={err}");

    // RCP 1 `--sim` still runs harness; `rcp bench` ignores CERULION_RCP.
    let (c1, o1, _) = run(&[hd_env], &["rcp", "--sim"]);
    let (c2, o2, _) = run(
        &[("CERULION_RCP", "3"), hd_env],
        &["rcp", "bench", "--verify"],
    );
    assert!(c1 == Some(5) && o1.trim_end().ends_with(" sim"));
    assert!(c2 == Some(5) && o2.trim_end().ends_with(" verify"));
}

#[test]
#[serial]
fn rcp_v2_live_workspace_supervision_and_finalized_recording() {
    let tmp = tempfile::tempdir().unwrap();
    let (p, home, ws) = (tmp.path(), tmp.path().join("home"), tmp.path().join("ws"));
    for d in ["graphs", "nodes/ticker/src", "target/debug"] {
        fs::create_dir_all(ws.join(d)).unwrap();
    }
    fs::create_dir_all(&home).unwrap();
    let g = format!("name: sim\nprefix: rcp_sim_ws_{}\nnodes:\n- id: ticker\n  type: ticker\n  inputs: []\n  outputs:\n  - name: cmd\n    schema: geometry_msgs/Vector3\n", std::process::id());
    for (rel, body) in [
        (
            "Cargo.toml",
            "[workspace]\nresolver = \"2\"\nmembers = []\n",
        ),
        ("rcp.yaml", "robot: sim-fixture\ngraph: graphs/sim.yaml\n"),
        ("graphs/sim.yaml", g.as_str()),
    ] {
        fs::write(ws.join(rel), body).unwrap();
    }
    let cr = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let fx = cr.join("test_fixtures/test_node_macro_period_cdylib/src/lib.rs");
    fs::copy(fx, ws.join("nodes/ticker/src/lib.rs")).unwrap();
    let lib = format!(
        "{}ticker{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    );
    let cdylib = cerulion_core::testing::find_fixture_cdylib("test_node_macro_period_cdylib");
    fs::copy(cdylib, ws.join("target/debug").join(lib)).unwrap();
    let _bagd = BagdGuard(ws.join("recordings"));

    // Put a bare-named executable in caller cwd `p` and a different same-named imposter first on
    // PATH so the test pins relative-override anchoring alongside workspace cwd and `--local`.
    let (log, local_bin, path_dir) = (p.join("rcpd.log"), p.join("my-rcpd"), p.join("path_bin"));
    fs::create_dir_all(&path_dir).unwrap();
    let imposter = path_dir.join("my-rcpd");
    install_script(
        &imposter,
        "#!/bin/sh\nprintf '{\"from\":\"path\"}\\n'\nexit 42\n",
    );
    let body = format!(
        "#!/bin/sh\nprintf 'args=%s\\ncwd=%s\\nrcp=%s\\ntok=%s\\n' \"$*\" \"$(pwd -P)\" \"$CERULION_RCP\" \"$CERULION_RCP_TOKEN\" > '{}'\n\
         i=0; while [ \"$i\" -lt 300 ]; do for f in '{}'/*.mcap; do [ -s \"$f\" ] && {{ printf '{{\"ok\":1}}\\n'; printf 'rcpd-err\\n' >&2; exit 0; }}; done; sleep 0.05; i=$((i+1)); done; exit 99\n",
        log.display(), ws.join("recordings").display()
    );
    install_script(&local_bin, &body);
    let orig_path = std::env::var("PATH").unwrap_or_default();
    let path_with_imposter = format!("{}:{orig_path}", path_dir.display());
    let envs = [
        ("CERULION_RCP", "2"),
        ("CERULION_RCPD_BIN", "my-rcpd"),
        ("CERULION_RCP_TOKEN", "tok"),
        ("PATH", path_with_imposter.as_str()),
    ];
    let (code, out, err) = run_cli(&home, p, &envs, &["rcp", "--sim", "--workspace", "ws"]);
    assert!(
        code == Some(0) && out == "{\"ok\":1}\n",
        "code={code:?} out={out:?} err={err}"
    );
    assert!(err.contains("rcpd-err") && err.contains("started simulated workspace graph"));
    assert!(err.to_ascii_lowercase().contains("recording"));
    // The launcher anchors `--workspace` to its own working directory, which
    // the OS reports with symbolic links resolved (macOS `/var` is a link to
    // `/private/var`), so both lines carry the canonical workspace.
    let canon_ws = fs::canonicalize(&ws).unwrap();
    let want_log = format!(
        "args=--manifest {}\ncwd={}\nrcp=2\ntok=tok\n",
        canon_ws.join("rcp.yaml").display(),
        canon_ws.display()
    );
    assert_eq!(fs::read_to_string(&log).unwrap(), want_log);

    let ok = |f: &PathBuf| {
        f.extension() == Some("mcap".as_ref()) && fs::metadata(f).is_ok_and(|m| m.len() > 0)
    };
    let mcap = fs::read_dir(ws.join("recordings"))
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .find(ok)
        .expect(".mcap");
    let reader = BagReader::open(&mcap).unwrap();
    assert!(reader.recover_messages().unwrap().1.is_finalized());
    let raw = reader.attachment("env.json").unwrap().unwrap().data;
    let env_json: serde_json::Value = serde_json::from_slice(&raw).unwrap();
    assert_eq!(env_json["CERULION_RCP"], serde_json::json!("2"));
}

#[test]
#[serial]
fn rcp_v2_live_workspace_anchors_relative_cerulion_home() {
    let tmp = tempfile::tempdir().unwrap();
    let p = fs::canonicalize(tmp.path()).unwrap();
    let (home, ws) = (p.join("home"), p.join("ws"));
    for d in ["graphs", "nodes/ticker/src", "target/debug"] {
        fs::create_dir_all(ws.join(d)).unwrap();
    }
    fs::create_dir_all(&home).unwrap();
    let g = format!(
        "name: sim\nprefix: rcp_rel_home_{}\nnodes:\n- id: ticker\n  type: ticker\n  inputs: []\n  outputs:\n  - name: cmd\n    schema: geometry_msgs/Vector3\n",
        std::process::id()
    );
    for (rel, body) in [
        (
            "Cargo.toml",
            "[workspace]\nresolver = \"2\"\nmembers = []\n",
        ),
        ("rcp.yaml", "robot: sim-rel-home\ngraph: graphs/sim.yaml\n"),
        ("graphs/sim.yaml", g.as_str()),
    ] {
        fs::write(ws.join(rel), body).unwrap();
    }
    let cr = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let fx = cr.join("test_fixtures/test_node_macro_period_cdylib/src/lib.rs");
    fs::copy(fx, ws.join("nodes/ticker/src/lib.rs")).unwrap();
    let lib = format!(
        "{}ticker{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    );
    let cdylib = cerulion_core::testing::find_fixture_cdylib("test_node_macro_period_cdylib");
    fs::copy(cdylib, ws.join("target/debug").join(lib)).unwrap();
    let _bagd = BagdGuard(ws.join("recordings"));

    let (log, rcpd) = (p.join("rcpd.log"), p.join("rel-home-rcpd.sh"));
    let body = format!(
        "#!/bin/sh\nprintf 'home=%s\\n' \"$CERULION_HOME\" > '{}'\n\
         i=0; while [ \"$i\" -lt 300 ]; do for f in '{}'/*.mcap; do [ -s \"$f\" ] && {{ printf '{{\"ok\":1}}\\n'; exit 0; }}; done; sleep 0.05; i=$((i+1)); done; exit 99\n",
        log.display(),
        ws.join("recordings").display()
    );
    install_script(&rcpd, &body);
    let envs = [
        ("CERULION_RCP", "2"),
        ("CERULION_HOME", ".state"),
        ("CERULION_RCPD_BIN", rcpd.to_str().unwrap()),
    ];
    let (code, out, err) = run_cli(&home, &p, &envs, &["rcp", "--sim", "--workspace", "ws"]);
    assert!(
        code == Some(0) && out == "{\"ok\":1}\n",
        "code={code:?} out={out:?} err={err}"
    );
    let want_home = p.join(".state");
    assert_eq!(
        fs::read_to_string(&log).unwrap(),
        format!("home={}\n", want_home.display())
    );
    assert!(
        want_home.join("runs").is_dir(),
        "expected graph run dir under {}",
        want_home.display()
    );
    assert!(
        !ws.join(".state").exists(),
        "graph must not create relative CERULION_HOME inside workspace"
    );
    let ok = |f: &PathBuf| {
        f.extension() == Some("mcap".as_ref()) && fs::metadata(f).is_ok_and(|m| m.len() > 0)
    };
    let mcap = fs::read_dir(ws.join("recordings"))
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .find(ok)
        .expect(".mcap");
    let reader = BagReader::open(&mcap).unwrap();
    assert!(reader.recover_messages().unwrap().1.is_finalized());
    let raw = reader.attachment("env.json").unwrap().unwrap().data;
    let env_json: serde_json::Value = serde_json::from_slice(&raw).unwrap();
    assert_eq!(
        env_json["CERULION_HOME"],
        serde_json::json!(want_home.to_string_lossy().as_ref())
    );
}

#[test]
#[serial]
fn rcp_v2_real_daemon_reads_graph_from_custom_namespace_outside_workspace() {
    let tmp = tempfile::tempdir().unwrap();
    let (p, home, ws) = (tmp.path(), tmp.path().join("home"), tmp.path().join("ws"));
    for d in ["config", "graphs", "nodes/ticker/src", "target/debug"] {
        fs::create_dir_all(ws.join(d)).unwrap();
    }
    fs::create_dir_all(&home).unwrap();
    let pid = std::process::id();
    let prefix = format!("rcp_ns_e2e_{pid:08x}_");
    let topic_prefix = format!("rcp_real_ws_{pid}");
    let g = format!(
        "name: sim\nprefix: {topic_prefix}\nnodes:\n- id: ticker\n  type: ticker\n  inputs: []\n  outputs:\n  - name: cmd\n    schema: geometry_msgs/Vector3\n"
    );
    for (rel, body) in [
        (
            "Cargo.toml",
            "[workspace]\nresolver = \"2\"\nmembers = []\n",
        ),
        (
            "config/iceoryx2.toml",
            &format!("[global]\nprefix = \"{prefix}\"\n"),
        ),
        ("rcp.yaml", "robot: sim-real\ngraph: graphs/sim.yaml\n"),
        ("graphs/sim.yaml", g.as_str()),
    ] {
        fs::write(ws.join(rel), body).unwrap();
    }
    let cr = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let fx = cr.join("test_fixtures/test_node_macro_period_cdylib/src/lib.rs");
    fs::copy(fx, ws.join("nodes/ticker/src/lib.rs")).unwrap();
    let lib = format!(
        "{}ticker{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    );
    let cdylib = cerulion_core::testing::find_fixture_cdylib("test_node_macro_period_cdylib");
    fs::copy(cdylib, ws.join("target/debug").join(lib)).unwrap();
    let _bagd = BagdGuard(ws.join("recordings"));

    let bin = PathBuf::from(env!("CARGO_BIN_EXE_cerulion"));
    let rcpd = bin
        .parent()
        .unwrap()
        .join(format!("cerulion-rcpd{}", std::env::consts::EXE_SUFFIX));
    assert!(
        rcpd.is_file(),
        "build cerulion-rcpd first (`cargo build -p cerulion_rcpd`): missing {}",
        rcpd.display()
    );

    let mut cmd = Command::new(&bin);
    cmd.env("HOME", &home)
        .env("CERULION_HOME", home.join(".cerulion"))
        .env("CERULION_RCP", "2")
        .envs([("DO_NOT_TRACK", "1"), ("NO_COLOR", "1")])
        .current_dir(p)
        .args(["rcp", "--sim", "--workspace", "ws"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    for k in "CARGO_TARGET_DIR CERULION_RCPD_BIN CERULION_RCP_TOKEN CERULION_HARNESS_DIR CERULION_NETWORK CERULION_LOGIN_GATE RUST_LOG".split_whitespace() {
        cmd.env_remove(k);
    }
    let mut child = cmd.spawn().expect("spawn cerulion");
    let mut stdin = child.stdin.take().unwrap();
    let mut stdout = BufReader::new(child.stdout.take().unwrap());

    let send = |w: &mut std::process::ChildStdin, msg: serde_json::Value| -> bool {
        writeln!(w, "{msg}").is_ok() && w.flush().is_ok()
    };
    let recv = |r: &mut BufReader<std::process::ChildStdout>| -> Option<serde_json::Value> {
        let mut line = String::new();
        let n = r.read_line(&mut line).ok()?;
        (n > 0).then(|| serde_json::from_str(&line).ok()).flatten()
    };

    let init = send(
        &mut stdin,
        serde_json::json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2025-06-18",
                "capabilities": {},
                "clientInfo": {"name": "rcp-e2e-test", "version": "1"}
            }
        }),
    )
    .then(|| recv(&mut stdout))
    .flatten();
    let rcp_num = init.as_ref().and_then(|v| {
        v["result"]["capabilities"]["experimental"]["cerulion.rcp"]["number"].as_u64()
    });
    let want_topic = format!("/{topic_prefix}/ticker/cmd");
    let mut saw_topic = false;
    let mut last_graph = String::new();
    if rcp_num == Some(2)
        && send(
            &mut stdin,
            serde_json::json!({
                "jsonrpc": "2.0",
                "method": "notifications/initialized",
                "params": {}
            }),
        )
    {
        let deadline = Instant::now() + Duration::from_secs(15);
        let mut req_id = 2u64;
        while Instant::now() < deadline {
            if !send(
                &mut stdin,
                serde_json::json!({
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "method": "resources/read",
                    "params": {"uri": "robot://graph"}
                }),
            ) {
                break;
            }
            req_id += 1;
            let Some(reply) = recv(&mut stdout) else {
                break;
            };
            if let Some(text) = reply["result"]["contents"][0]["text"].as_str() {
                last_graph = text.to_string();
                if let Ok(doc) = serde_json::from_str::<serde_json::Value>(text) {
                    let live_topic = doc["catalog"]["entries"].as_array().is_some_and(|entries| {
                        entries.iter().any(|t| {
                            t["topic"].as_str() == Some(want_topic.as_str())
                                && t["producer_count"].as_u64().unwrap_or(0) >= 1
                        })
                    });
                    let live_run = doc["runs"]["records"].as_array().is_some_and(|runs| {
                        runs.iter().any(|r| {
                            r["graph_name"].as_str() == Some("sim")
                                && r["state"].as_str() == Some("live")
                        })
                    });
                    if live_topic && live_run {
                        saw_topic = true;
                        break;
                    }
                }
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    }
    drop(stdin);
    let output = child.wait_with_output().expect("wait cerulion");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(rcp_num, Some(2), "init={init:?} stderr={stderr}");
    assert!(
        saw_topic,
        "real cerulion-rcpd did not observe {want_topic} in custom iceoryx2 namespace; last_graph={last_graph} stderr={stderr}"
    );
    assert!(
        output.status.success(),
        "status={:?} stderr={stderr}",
        output.status
    );
    let ok = |f: &PathBuf| {
        f.extension() == Some("mcap".as_ref()) && fs::metadata(f).is_ok_and(|m| m.len() > 0)
    };
    let mcap = fs::read_dir(ws.join("recordings"))
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .find(ok)
        .expect(".mcap");
    let reader = BagReader::open(&mcap).unwrap();
    assert!(reader.recover_messages().unwrap().1.is_finalized());
}
