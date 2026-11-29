// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end tests for `cerulion rcp --sim --workspace <dir>` over `cerulion`.
//! Prerequisite for the `#[serial]` live-workspace test: `cargo build -p test_node_macro_period_cdylib`.

#![cfg(unix)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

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

    let (log, once) = (p.join("rcpd.log"), p.join("once.sh"));
    let body = format!(
        "#!/bin/sh\nprintf 'args=%s\\nrcp=%s\\ntok=%s\\n' \"$*\" \"$CERULION_RCP\" \"$CERULION_RCP_TOKEN\" > '{}'\n\
         i=0; while [ \"$i\" -lt 300 ]; do for f in '{}'/*.mcap; do [ -s \"$f\" ] && {{ printf '{{\"ok\":1}}\\n'; printf 'rcpd-err\\n' >&2; exit 0; }}; done; sleep 0.05; i=$((i+1)); done; exit 99\n",
        log.display(), ws.join("recordings").display()
    );
    install_script(&once, &body);
    let (o, w) = (once.to_str().unwrap(), ws.to_str().unwrap());
    let envs = [
        ("CERULION_RCP", "2"),
        ("CERULION_RCPD_BIN", o),
        ("CERULION_RCP_TOKEN", "tok"),
        ("CERULION_NETWORK", "off"),
    ];
    let (code, out, err) = run_cli(&home, p, &envs, &["rcp", "--sim", "--workspace", w]);
    assert!(
        code == Some(0) && out == "{\"ok\":1}\n",
        "code={code:?} out={out:?} err={err}"
    );
    assert!(err.contains("rcpd-err") && err.contains("started simulated workspace graph"));
    assert!(err.to_ascii_lowercase().contains("recording"));
    let want_log = format!(
        "args=--manifest {}\nrcp=2\ntok=tok\n",
        ws.join("rcp.yaml").display()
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
