// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion rcp --sim --workspace <dir>` under `CERULION_RCP=2`: plan and
//! supervise the workspace graph child and `cerulion-rcpd`.

use std::ffi::{OsStr, OsString};
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use crate::connect_cmd::{
    exit_code_of, forward_shutdown_to_child, resolve_sibling_bin_for_exe, ChildName, SiblingBin,
};
use crate::error::{CliError, CliResult};
use crate::rcp_cmd::{Rcp, RCP_ENV};

const WORKSPACE_REQUIRES_RCP_V2: &str = "`cerulion rcp --sim --workspace` requires CERULION_RCP=2";
const RCP_V2_REQUIRES_WORKSPACE: &str = "`cerulion rcp --sim` under CERULION_RCP=2 requires --workspace <dir> (or set CERULION_RCP=1 for the RCP 1 harness)";

/// Sibling-binary descriptor for `cerulion-rcpd`.
pub(crate) const RCPD_BIN: SiblingBin = SiblingBin {
    stem: "cerulion-rcpd",
    env_var: "CERULION_RCPD_BIN",
    missing_override_suffix:
        "; build it with `cargo build -p cerulion_rcpd` or update CERULION_RCPD_BIN",
    not_found_suffix: "; build it with `cargo build -p cerulion_rcpd` or set CERULION_RCPD_BIN",
};

/// Which `--sim` path `cerulion rcp --sim` takes for a resolved [`Rcp`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SimDispatch {
    /// RCP 1 without `--workspace`: run the Python harness.
    HarnessV1,
    /// RCP 2 with `--workspace <dir>`: supervise the workspace graph and rcpd.
    WorkspaceV2(PathBuf),
}

/// Choose the `--sim` path for `rcp` and optional `--workspace`. PURE.
pub fn decide_sim_dispatch(rcp: Rcp, workspace: Option<&Path>) -> CliResult<SimDispatch> {
    match (rcp, workspace) {
        (Rcp::V1, None) => Ok(SimDispatch::HarnessV1),
        (Rcp::V1, Some(_)) => Err(CliError::Validation(WORKSPACE_REQUIRES_RCP_V2.into())),
        (Rcp::V2, Some(dir)) => Ok(SimDispatch::WorkspaceV2(dir.to_path_buf())),
        (Rcp::V2, None) => Err(CliError::Validation(RCP_V2_REQUIRES_WORKSPACE.into())),
    }
}

#[derive(Debug, PartialEq, Eq)]
struct ChildSpec {
    program: PathBuf,
    argv: Vec<OsString>,
    cwd: Option<PathBuf>,
    env: [(&'static str, &'static str); 1],
    /// True: stdin null, stdout routed to parent stderr, stderr inherited. False: all inherited.
    graph_stdio: bool,
}

/// Two-child launch plan for `cerulion rcp --sim --workspace`.
#[derive(Debug, PartialEq, Eq)]
pub struct SimWorkspacePlan {
    graph: ChildSpec,
    rcpd: ChildSpec,
}

#[derive(serde::Deserialize)]
struct ManifestGraph {
    graph: String,
}

/// Pure plan builder returning the two fixed child specs. Reads only `graph:`
/// (`graphs/<name>.yaml`) from `rcp.yaml`; children own all other validation. PURE.
fn build_sim_workspace_plan(
    ws: &Path,
    yaml: &str,
    http: Option<&str>,
    cerulion_bin: &Path,
    rcpd_bin: &Path,
) -> CliResult<SimWorkspacePlan> {
    let mf = ws.join("rcp.yaml");
    let doc: ManifestGraph = serde_yaml::from_str(yaml).map_err(|e| {
        let s = e.to_string();
        let m = s.split_whitespace().collect::<Vec<_>>().join(" ");
        CliError::Validation(format!(
            "could not read `graph:` from '{}': {m}",
            mf.display()
        ))
    })?;
    let raw = doc.graph.strip_prefix("./").unwrap_or(&doc.graph);
    let graph = Path::new(raw)
        .strip_prefix("graphs")
        .ok()
        .filter(|p| p.components().count() == 1 && p.extension() == Some(OsStr::new("yaml")))
        .and_then(|p| p.file_stem().and_then(OsStr::to_str))
        .filter(|s| !s.is_empty() && !s.starts_with('-'))
        .ok_or_else(|| {
            let (g, m) = (doc.graph.escape_debug(), mf.display());
            CliError::Validation(format!(
                "`graph:` '{g}' in '{m}' must name graphs/<name>.yaml"
            ))
        })?;
    let mut rcpd_argv = vec![OsString::from("--manifest"), mf.into_os_string()];
    if let Some(addr) = http {
        // `--http=ADDR` binds ADDR so rcpd validates it and never parses '-' as another flag.
        rcpd_argv.push(format!("--http={addr}").into());
    }
    let env = [(RCP_ENV, "2")];
    let graph = ChildSpec {
        program: cerulion_bin.into(),
        argv: ["graph", "run", graph, "--record"]
            .map(OsString::from)
            .into(),
        cwd: Some(ws.into()),
        env,
        graph_stdio: true,
    };
    let rcpd = ChildSpec {
        program: rcpd_bin.into(),
        argv: rcpd_argv,
        cwd: None,
        env,
        graph_stdio: false,
    };
    Ok(SimWorkspacePlan { graph, rcpd })
}

/// Read `<workspace>/rcp.yaml`, resolve `cerulion-rcpd`, and build the plan.
pub fn prepare_sim_workspace(workspace: &Path, http: Option<&str>) -> CliResult<SimWorkspacePlan> {
    let mf = workspace.join("rcp.yaml");
    let yaml = std::fs::read_to_string(&mf).map_err(|e| {
        let (w, m) = (workspace.display(), mf.display());
        let msg = if e.kind() == ErrorKind::NotFound {
            format!("workspace '{w}' has no rcp.yaml (expected '{m}')")
        } else {
            format!("could not read '{m}': {e}")
        };
        CliError::Validation(msg)
    })?;
    let bin = std::env::current_exe()?;
    let rcpd = resolve_sibling_bin_for_exe(&RCPD_BIN, &bin)?;
    build_sim_workspace_plan(workspace, &yaml, http, &bin, &rcpd)
}

struct OwnedChild {
    child: Child,
    label: ChildName,
    leads_group: bool,
    reaped: bool,
}

impl OwnedChild {
    fn spawn(spec: &ChildSpec, label: ChildName, leads_group: bool) -> CliResult<Self> {
        let mut cmd = Command::new(&spec.program);
        cmd.args(&spec.argv).envs(spec.env);
        if let Some(cwd) = &spec.cwd {
            cmd.current_dir(cwd);
        }
        if spec.graph_stdio {
            #[cfg(unix)]
            let out = std::os::fd::AsFd::as_fd(&std::io::stderr())
                .try_clone_to_owned()
                .map(Stdio::from)
                .map_err(|e| CliError::Validation(format!("dup stderr: {e}")))?;
            #[cfg(not(unix))]
            let out = Stdio::null();
            cmd.stdin(Stdio::null()).stdout(out);
        }
        #[cfg(unix)]
        if leads_group {
            // Own process group so SIGKILL backstop and Drop reap the whole graph subtree.
            std::os::unix::process::CommandExt::process_group(&mut cmd, 0);
        }
        crate::child_signals::make_sigint_deliverable(&mut cmd);
        let child = cmd.spawn().map_err(|e| {
            let h = if e.kind() == ErrorKind::NotFound && !label.not_found_hint.is_empty() {
                format!("; {}", label.not_found_hint)
            } else {
                String::new()
            };
            let p = spec.program.display();
            CliError::Validation(format!("failed to spawn '{p}': {e}{h}"))
        })?;
        Ok(Self {
            child,
            label,
            leads_group,
            reaped: false,
        })
    }

    fn try_wait(&mut self, running: &AtomicBool) -> CliResult<Option<ExitStatus>> {
        if self.reaped {
            return Ok(None);
        }
        let n = self.label.name;
        for _ in 0..5 {
            match self.child.try_wait() {
                Ok(Some(s)) => {
                    self.reaped = true;
                    return Ok(Some(s));
                }
                Ok(None) => return Ok(None),
                Err(e) if e.kind() == ErrorKind::Interrupted => {
                    if !running.load(Ordering::SeqCst) {
                        return Ok(None);
                    }
                }
                Err(e) => return Err(CliError::Validation(format!("waiting on {n} failed: {e}"))),
            }
        }
        Err(CliError::Validation(format!(
            "waiting on {n} was interrupted 5 times in a row"
        )))
    }

    fn stop_gracefully(&mut self) -> Option<ExitStatus> {
        if self.reaped {
            return None;
        }
        let s = match self.child.try_wait() {
            Ok(Some(s)) => Some(s),
            _ => forward_shutdown_to_child(&mut self.child, &self.label, self.leads_group),
        };
        self.reaped = true;
        s
    }
}

impl Drop for OwnedChild {
    fn drop(&mut self) {
        if !self.reaped {
            if self.leads_group {
                crate::node_cmd::kill_process_group(self.child.id());
            }
            let _ = self.child.kill();
            let _ = self.child.wait();
            self.reaped = true;
        }
    }
}

fn format_exit_status(status: ExitStatus) -> String {
    if let Some(code) = status.code() {
        return format!("exit status {code}");
    }
    #[cfg(unix)]
    if let Some(sig) = std::os::unix::process::ExitStatusExt::signal(&status) {
        return format!("signal {sig}");
    }
    String::from("unknown status")
}

/// Spawn the graph child (in its own process group), then `cerulion-rcpd`, and supervise both.
pub fn supervise_sim_workspace(
    plan: &SimWorkspacePlan,
    running: Arc<AtomicBool>,
) -> CliResult<i32> {
    let (g, r) = (Duration::from_secs(10), Duration::from_secs(5));
    supervise(plan, running, g, r, |_| {})
}

fn child_lbl(name: &'static str, hint: &'static str, shutdown_grace: Duration) -> ChildName {
    ChildName {
        name,
        not_found_hint: hint,
        shutdown_grace,
    }
}

fn supervise(
    plan: &SimWorkspacePlan,
    running: Arc<AtomicBool>,
    g_grace: Duration,
    r_grace: Duration,
    after_graph_spawn: impl FnOnce(u32),
) -> CliResult<i32> {
    let g_lbl = child_lbl("the workspace graph", "", g_grace);
    let r_lbl = child_lbl(
        "cerulion-rcpd",
        RCPD_BIN.not_found_suffix.trim_start_matches("; "),
        r_grace,
    );
    let mut graph = OwnedChild::spawn(&plan.graph, g_lbl, true)?;
    let gpid = graph.child.id();
    tracing::info!(
        rcp = 2u8,
        graph_pid = gpid,
        "started simulated workspace graph"
    );
    after_graph_spawn(gpid);
    if !running.load(Ordering::SeqCst) {
        graph.stop_gracefully();
        return Ok(130);
    }
    let mut rcpd = match OwnedChild::spawn(&plan.rcpd, r_lbl, false) {
        Ok(c) => c,
        Err(e) => {
            graph.stop_gracefully();
            return Err(e);
        }
    };
    let rpid = rcpd.child.id();
    tracing::info!(
        rcp = 2u8,
        graph_pid = gpid,
        rcpd_pid = rpid,
        "started cerulion-rcpd"
    );
    let res = (|| loop {
        if let Some(s) = rcpd.try_wait(&running)? {
            graph.stop_gracefully();
            return Ok(exit_code_of(s));
        }
        if !running.load(Ordering::SeqCst) {
            let rs = rcpd.stop_gracefully();
            graph.stop_gracefully();
            return Ok(rs.map(exit_code_of).unwrap_or(1));
        }
        if let Some(gs) = graph.try_wait(&running)? {
            if let Ok(Some(rs)) = rcpd.try_wait(&running) {
                return Ok(exit_code_of(rs));
            }
            if !running.load(Ordering::SeqCst) {
                return Ok(rcpd.stop_gracefully().map(exit_code_of).unwrap_or(1));
            }
            let st = format_exit_status(gs);
            return Err(CliError::Validation(format!(
                "workspace graph exited before cerulion-rcpd ({st}); stopped cerulion-rcpd"
            )));
        }
        std::thread::sleep(Duration::from_millis(25));
    })();
    if res.is_err() {
        rcpd.stop_gracefully();
        graph.stop_gracefully();
    }
    res
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    fn os(items: &[&str]) -> Vec<OsString> {
        items.iter().map(OsString::from).collect()
    }

    #[test]
    fn dispatch_plan_and_prepare_oracles() {
        let ws = Path::new("ws");
        let (bin, rcpd) = (Path::new("/b/cerulion"), Path::new("/b/rcpd"));
        let ok_d = |r, w| decide_sim_dispatch(r, w).unwrap();
        let err_d = |r, w| decide_sim_dispatch(r, w).unwrap_err().to_string();
        assert_eq!(ok_d(Rcp::V1, None), SimDispatch::HarnessV1);
        assert_eq!(ok_d(Rcp::V2, Some(ws)), SimDispatch::WorkspaceV2(ws.into()));
        assert_eq!(err_d(Rcp::V1, Some(ws)), WORKSPACE_REQUIRES_RCP_V2);
        assert_eq!(err_d(Rcp::V2, None), RCP_V2_REQUIRES_WORKSPACE);

        let y = "robot: sim\ngraph: ./graphs/sim.yaml\nunknown_future: 1\n";
        let plan = |yaml, http| build_sim_workspace_plan(ws, yaml, http, bin, rcpd);
        for (http, extra) in [
            (None, None),
            (Some("127.0.0.1:8765"), Some("--http=127.0.0.1:8765")),
        ] {
            let p = plan(y, http).unwrap();
            let mut argv = os(&["--manifest", "ws/rcp.yaml"]);
            if let Some(f) = extra {
                argv.push(f.into());
            }
            let (g, r) = (&p.graph, &p.rcpd);
            assert_eq!(g.argv, os(&["graph", "run", "sim", "--record"]));
            assert!(g.program == bin && g.cwd.as_deref() == Some(ws));
            assert!(g.env == [(RCP_ENV, "2")] && g.graph_stdio && !r.graph_stdio);
            assert!(r.program == rcpd && r.argv == argv && r.cwd.is_none());
            assert!(r.env == [(RCP_ENV, "2")] && plan(y, http).unwrap() == p);
        }
        let bads = [
            "",
            "robot: s\n",
            "graph: 1\n",
            "graph: sim.yaml\n",
            "graph: graphs/-x.yaml\n",
            "graph: graphs/../graphs/s.yaml\n",
        ];
        for b in bads {
            let e = plan(b, None).unwrap_err().to_string();
            assert!(e.contains("ws/rcp.yaml") && !e.contains('\n'), "{e}");
        }
        let dir = tempfile::tempdir().unwrap();
        let d = dir.path();
        let e = prepare_sim_workspace(d, None).unwrap_err().to_string();
        let want = format!(
            "workspace '{}' has no rcp.yaml (expected '{}')",
            d.display(),
            d.join("rcp.yaml").display()
        );
        assert_eq!(e, want);
    }

    #[cfg(unix)]
    #[test]
    fn supervision_table_and_error_arms() {
        use crate::fresh_executable::install_script;
        use std::os::unix::process::ExitStatusExt;
        use std::time::Instant;

        let raw = ExitStatus::from_raw;
        assert_eq!(format_exit_status(raw(0)), "exit status 0");
        assert_eq!(format_exit_status(raw(3 << 8)), "exit status 3");
        assert_eq!(format_exit_status(raw(9)), "signal 9");
        assert_eq!((exit_code_of(raw(9)), exit_code_of(raw(2))), (137, 130));

        let alive = |p: i32| {
            Command::new("kill")
                .args(["-0", &p.to_string()])
                .output()
                .unwrap()
                .status
                .success()
        };
        let wait_pid = |p: PathBuf| -> i32 {
            let t = Instant::now();
            loop {
                if let Ok(Ok(n)) = fs::read_to_string(&p).map(|s| s.trim().parse()) {
                    return n;
                }
                assert!(
                    t.elapsed() < Duration::from_secs(10),
                    "timeout {}",
                    p.display()
                );
                std::thread::sleep(Duration::from_millis(10));
            }
        };
        let gone = |p: i32| {
            let t = Instant::now();
            while alive(p) {
                assert!(t.elapsed() < Duration::from_secs(5), "pid {p} survived");
                std::thread::sleep(Duration::from_millis(10));
            }
        };
        let dir = tempfile::tempdir().unwrap();
        let (sh, ws) = (dir.path().join("s.sh"), dir.path().join("ws"));
        fs::create_dir_all(&ws).unwrap();
        install_script(
            &sh,
            "#!/bin/sh\nr=\"$1\"; m=\"${2%%:*}\"; a=\"${2#*:}\"; [ \"$a\" = \"$m\" ] && a=\"\"; d=\"$3\"\ncase \"$m\" in\n\
             trap) trap \"printf '%s\\n' '$r' >> '$d/stop'; exit 0\" INT; printf '%s:%s:%s\\n' \"$r\" \"$CERULION_RCP\" \"$(pwd -P)\" >> \"$d/start\"; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; while true; do sleep 0.05; done ;;\n\
             stub) trap '' INT; [ \"$a\" = gc ] && { sleep 10 & printf '%s\\n' \"$!\" > \"$d/gc.t\" && mv \"$d/gc.t\" \"$d/gc.pid\"; }; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; while true; do sleep 0.05; done ;;\n\
             wait) w=\"$d/graph.pid\"; [ \"$r\" = graph ] && w=\"$d/rcpd.pid\"; i=0; while [ ! -s \"$w\" ] && [ \"$i\" -lt 400 ]; do sleep 0.01; i=$((i+1)); done; printf '%s:%s\\n' \"$r\" \"$CERULION_RCP\" >> \"$d/start\"; eval \"$a\" ;;\n\
             esac\n",
        );
        let mk = |r: &str, mode: &str, d: &Path| ChildSpec {
            program: sh.clone(),
            argv: os(&[r, mode, &d.display().to_string()]),
            cwd: (r == "graph").then(|| ws.clone()),
            env: [(RCP_ENV, "2")],
            graph_stdio: r == "graph",
        };
        let g = Duration::from_millis(150);
        let cases = [
            ("rcpd_0", "trap", "wait:exit 0", false, Ok(0)),
            ("rcpd_42", "trap", "wait:exit 42", false, Ok(42)),
            ("rcpd_sig", "trap", "wait:kill -INT $$", false, Ok(130)),
            ("stub_gc", "stub:gc", "wait:exit 0", false, Ok(0)),
            ("graph_0", "wait:exit 0", "trap", false, Err("workspace graph exited before cerulion-rcpd (exit status 0); stopped cerulion-rcpd")),
            ("graph_sig", "wait:kill -TERM $$", "trap", false, Err("workspace graph exited before cerulion-rcpd (signal 15); stopped cerulion-rcpd")),
            ("stub_rcpd", "wait:exit 1", "stub", false, Err("workspace graph exited before cerulion-rcpd (exit status 1); stopped cerulion-rcpd")),
            ("parent_sig", "trap", "trap", true, Ok(0)),
        ];
        for (name, gm, rm, psig, want) in cases {
            let d = dir.path().join(name);
            fs::create_dir_all(&d).unwrap();
            let p = SimWorkspacePlan {
                graph: mk("graph", gm, &d),
                rcpd: mk("rcpd", rm, &d),
            };
            let r = Arc::new(AtomicBool::new(true));
            let trig = psig.then(|| {
                let (r2, d2) = (Arc::clone(&r), d.clone());
                std::thread::spawn(move || {
                    wait_pid(d2.join("graph.pid"));
                    wait_pid(d2.join("rcpd.pid"));
                    r2.store(false, Ordering::SeqCst);
                })
            });
            let res = supervise(&p, r, g, g, |_| {});
            if let Some(h) = trig {
                h.join().unwrap();
            }
            for (need, f) in [
                (!gm.starts_with("wait"), "graph.pid"),
                (!rm.starts_with("wait"), "rcpd.pid"),
                (gm == "stub:gc", "gc.pid"),
            ] {
                if need {
                    gone(wait_pid(d.join(f)));
                }
            }
            match want {
                Ok(c) => assert_eq!(res.expect(name), c, "{name}"),
                Err(m) => assert_eq!(res.expect_err(name).to_string(), m, "{name}"),
            }
            if name == "rcpd_0" {
                let c = fs::canonicalize(&ws).unwrap();
                let got = fs::read_to_string(d.join("start")).unwrap();
                assert_eq!(got, format!("graph:2:{}\nrcpd:2\n", c.display()));
            }
            if psig {
                assert_eq!(fs::read_to_string(d.join("stop")).unwrap(), "rcpd\ngraph\n");
            }
        }

        // Spawn failures, early shutdown before rcpd starts, and Drop process-group kill.
        let (mark, msh) = (dir.path().join("ran"), dir.path().join("m.sh"));
        install_script(&msh, &format!("#!/bin/sh\necho x > '{}'\n", mark.display()));
        let (no_g, no_r) = (dir.path().join("no-g"), dir.path().join("no-r"));
        let plan_of = |gb, rb| {
            build_sim_workspace_plan(&ws, "graph: graphs/sim.yaml\n", None, gb, rb).unwrap()
        };
        let r0 = Arc::new(AtomicBool::new(true));
        let e = supervise(&plan_of(&no_g, &msh), r0, g, g, |_| {})
            .unwrap_err()
            .to_string();
        assert!(e.contains("no-g") && !e.contains('\n') && !mark.exists());

        for (tag, bad_r) in [("leak", true), ("early", false)] {
            let d = dir.path().join(tag);
            fs::create_dir_all(&d).unwrap();
            let rcpd = plan_of(&sh, if bad_r { &no_r } else { &msh }).rcpd;
            let p = SimWorkspacePlan {
                graph: mk("graph", "trap", &d),
                rcpd,
            };
            let r = Arc::new(AtomicBool::new(true));
            let flip = Arc::clone(&r);
            let res = supervise(&p, r, Duration::from_secs(2), g, |pid| {
                assert_eq!(wait_pid(d.join("graph.pid")) as u32, pid);
                assert!(alive(pid as i32));
                if !bad_r {
                    flip.store(false, Ordering::SeqCst);
                }
            });
            if bad_r {
                let e = res.unwrap_err().to_string();
                assert!(e.contains("cargo build -p cerulion_rcpd") && !e.contains('\n'));
            } else {
                assert!(res.unwrap() == 130 && !mark.exists());
            }
            gone(wait_pid(d.join("graph.pid")));
        }

        let d = dir.path().join("drop");
        fs::create_dir_all(&d).unwrap();
        let owned =
            OwnedChild::spawn(&mk("graph", "stub:gc", &d), child_lbl("g", "", g), true).unwrap();
        let (gp, gcp) = (wait_pid(d.join("graph.pid")), wait_pid(d.join("gc.pid")));
        assert!(alive(gp) && alive(gcp));
        drop(owned);
        gone(gp);
        gone(gcp);
    }
}
