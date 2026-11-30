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
#[cfg(unix)]
use std::time::Instant;

use cerulion_pairing::identity::CERULION_HOME_ENV;

use crate::connect_cmd::{
    exit_code_of, forward_shutdown_to_child, resolve_sibling_bin_for_exe, ChildName, SiblingBin,
};
use crate::error::{CliError, CliResult};
use crate::rcp_cmd::{Rcp, RCP_ENV};
#[cfg(unix)]
use crate::run_dir::{
    run_manifest_state_ring_consumer, StateRingConsumerReport, RUN_MANIFEST_FILE,
};

const WORKSPACE_REQUIRES_RCP_V2: &str = "`cerulion rcp --sim --workspace` requires CERULION_RCP=2";
const RCP_V2_REQUIRES_WORKSPACE: &str = "`cerulion rcp --sim` under CERULION_RCP=2 requires --workspace <dir> (or set CERULION_RCP=1 for the RCP 1 harness)";
const GRAPH_READY_TIMEOUT: Duration = Duration::from_secs(60);
/// Headroom above `graph run`'s inner teardown budgets so the outer launcher
/// does not kill a graph finishing at the edge of its own deadlines.
const GRAPH_SHUTDOWN_HEADROOM: Duration = Duration::from_secs(5);
/// Graceful shutdown budget for the workspace graph child, derived from
/// `graph_cmd::DRAIN_DEADLINE`, `graph_cmd::RECORDING_FINALIZE_DEADLINE`,
/// `ipc_cleanup::EXIT_HYGIENE_BUDGET`, and [`GRAPH_SHUTDOWN_HEADROOM`].
#[cfg(unix)]
const GRAPH_SHUTDOWN_GRACE: Duration = crate::graph_cmd::DRAIN_DEADLINE
    .saturating_add(crate::graph_cmd::RECORDING_FINALIZE_DEADLINE)
    .saturating_add(crate::ipc_cleanup::EXIT_HYGIENE_BUDGET)
    .saturating_add(GRAPH_SHUTDOWN_HEADROOM);
#[cfg(not(unix))]
const GRAPH_SHUTDOWN_GRACE: Duration = crate::graph_cmd::DRAIN_DEADLINE
    .saturating_add(crate::ipc_cleanup::EXIT_HYGIENE_BUDGET)
    .saturating_add(GRAPH_SHUTDOWN_HEADROOM);
#[cfg(unix)]
const _: () = assert!(
    GRAPH_SHUTDOWN_GRACE.as_secs()
        > crate::graph_cmd::DRAIN_DEADLINE.as_secs()
            + crate::graph_cmd::RECORDING_FINALIZE_DEADLINE.as_secs()
            + crate::ipc_cleanup::EXIT_HYGIENE_BUDGET.as_secs()
);
#[cfg(not(unix))]
const _: () = assert!(
    GRAPH_SHUTDOWN_GRACE.as_secs()
        > crate::graph_cmd::DRAIN_DEADLINE.as_secs()
            + crate::ipc_cleanup::EXIT_HYGIENE_BUDGET.as_secs()
);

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
    env: Vec<(&'static str, OsString)>,
    /// True: stdin null, stdout routed to parent stderr, stderr inherited. False: all inherited.
    graph_stdio: bool,
}

/// Two-child launch plan for `cerulion rcp --sim --workspace`.
#[derive(Debug, PartialEq, Eq)]
pub struct SimWorkspacePlan {
    graph_name: String,
    graph: ChildSpec,
    rcpd: ChildSpec,
}

#[cfg(unix)]
impl SimWorkspacePlan {
    /// Run directory root derived from the anchored `CERULION_HOME` passed to
    /// both children, so parent readiness polling and the graph child always
    /// observe the same path.
    fn runs_root(&self) -> CliResult<PathBuf> {
        self.graph
            .env
            .iter()
            .find_map(|(k, v)| (*k == CERULION_HOME_ENV).then(|| PathBuf::from(v).join("runs")))
            .ok_or_else(|| {
                CliError::Validation(
                    "cannot resolve a run directory: neither CERULION_HOME nor a home \
                     directory is set"
                        .to_string(),
                )
            })
    }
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
    cerulion_home: Option<&Path>,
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
    let graph_name = Path::new(raw)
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
    // Both children run with `cwd = ws`; keep `--manifest` resolvable from `ws` even for relative inputs.
    let manifest_arg = if ws.is_absolute() {
        mf
    } else {
        PathBuf::from("rcp.yaml")
    };
    let mut rcpd_argv = vec![OsString::from("--manifest"), manifest_arg.into_os_string()];
    if let Some(addr) = http {
        // `--http=ADDR` binds ADDR so rcpd validates it and never parses '-' as another flag.
        rcpd_argv.push(format!("--http={addr}").into());
    }
    let mut env = vec![(RCP_ENV, OsString::from("2"))];
    if let Some(home) = cerulion_home {
        env.push((CERULION_HOME_ENV, home.as_os_str().to_os_string()));
    }
    let graph = ChildSpec {
        program: cerulion_bin.into(),
        argv: ["graph", "run", graph_name, "--local", "--record"]
            .map(OsString::from)
            .into(),
        cwd: Some(ws.into()),
        env: env.clone(),
        graph_stdio: true,
    };
    let rcpd = ChildSpec {
        program: rcpd_bin.into(),
        argv: rcpd_argv,
        cwd: Some(ws.into()),
        env,
        graph_stdio: false,
    };
    Ok(SimWorkspacePlan {
        graph_name: graph_name.to_string(),
        graph,
        rcpd,
    })
}

/// Anchor a relative path (including a bare filename) against `base` without
/// resolving symlinks or searching `PATH`. PURE.
fn anchor_to_dir(path: &Path, base: &Path) -> PathBuf {
    if path.is_absolute() {
        return path.to_path_buf();
    }
    let mut out = base.to_path_buf();
    for comp in path.components() {
        if !matches!(comp, std::path::Component::CurDir) {
            out.push(comp);
        }
    }
    out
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
    let caller_cwd = std::env::current_dir()?;
    let abs_ws = anchor_to_dir(workspace, &caller_cwd);
    let bin = anchor_to_dir(&std::env::current_exe()?, &caller_cwd);
    let rcpd = anchor_to_dir(&resolve_sibling_bin_for_exe(&RCPD_BIN, &bin)?, &caller_cwd);
    let cerulion_home =
        crate::auth::cerulion_config_dir().map(|dir| anchor_to_dir(&dir, &caller_cwd));
    build_sim_workspace_plan(&abs_ws, &yaml, http, &bin, &rcpd, cerulion_home.as_deref())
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
        cmd.args(&spec.argv)
            .envs(spec.env.iter().map(|(k, v)| (*k, v.as_os_str())));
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

fn graph_exited_before_rcpd(status: ExitStatus) -> CliError {
    let st = format_exit_status(status);
    CliError::Validation(format!(
        "workspace graph exited before cerulion-rcpd ({st}); stopped cerulion-rcpd"
    ))
}

fn check_graph_shutdown(status: Option<ExitStatus>) -> CliResult<()> {
    match status {
        Some(s) if s.success() => Ok(()),
        Some(s) => {
            let st = format_exit_status(s);
            Err(CliError::Validation(format!(
                "workspace graph did not shut down cleanly after cerulion-rcpd exited ({st})"
            )))
        }
        None => Err(CliError::Validation(
            "workspace graph did not report an exit status during shutdown".into(),
        )),
    }
}

#[cfg(unix)]
fn format_wait_duration(timeout: Duration) -> String {
    if timeout.subsec_millis() == 0 {
        format!("{}s", timeout.as_secs())
    } else {
        format!("{}ms", timeout.as_millis())
    }
}

/// Whether `run_json` belongs to `graph_name` running as `expected_pid` and carries
/// the post-bring-up `state_ring_consumer` rewrite written once topics, workers, and
/// recording are up. PURE.
#[cfg(unix)]
fn is_run_manifest_ready(run_json: &[u8], expected_pid: u32, expected_graph: &str) -> bool {
    let Ok(doc) = serde_json::from_slice::<serde_json::Value>(run_json) else {
        return false;
    };
    doc.get("supervisor_pid")
        .and_then(serde_json::Value::as_u64)
        == Some(u64::from(expected_pid))
        && doc.get("graph_name").and_then(serde_json::Value::as_str) == Some(expected_graph)
        && run_manifest_state_ring_consumer(run_json) != StateRingConsumerReport::Absent
}

/// Scan direct child run directories under `runs_root` for a ready `run.json` matching
/// `expected_pid` and `expected_graph`. Missing directories or transient read errors
/// return `false` so polling keeps waiting until the graph finishes bring-up.
#[cfg(unix)]
fn has_ready_run_manifest(runs_root: &Path, expected_pid: u32, expected_graph: &str) -> bool {
    let Ok(entries) = std::fs::read_dir(runs_root) else {
        return false;
    };
    for entry in entries.flatten() {
        let path = entry.path().join(RUN_MANIFEST_FILE);
        if let Ok(bytes) = std::fs::read(&path) {
            if is_run_manifest_ready(&bytes, expected_pid, expected_graph) {
                return true;
            }
        }
    }
    false
}

enum GraphReadyWait {
    Ready,
    Interrupted,
}

#[cfg(unix)]
fn wait_for_graph_ready(
    graph: &mut OwnedChild,
    graph_name: &str,
    runs_root: &Path,
    running: &AtomicBool,
    timeout: Duration,
) -> CliResult<GraphReadyWait> {
    let gpid = graph.child.id();
    let deadline = Instant::now() + timeout;
    loop {
        if !running.load(Ordering::SeqCst) {
            return Ok(GraphReadyWait::Interrupted);
        }
        if has_ready_run_manifest(runs_root, gpid, graph_name) {
            return Ok(GraphReadyWait::Ready);
        }
        if let Some(gs) = graph.try_wait(running)? {
            if !running.load(Ordering::SeqCst) {
                return Ok(GraphReadyWait::Interrupted);
            }
            return Err(graph_exited_before_rcpd(gs));
        }
        if Instant::now() >= deadline {
            let waited = format_wait_duration(timeout);
            return Err(CliError::Validation(format!(
                "workspace graph did not become ready within {waited}; stopped workspace graph"
            )));
        }
        std::thread::sleep(Duration::from_millis(25));
    }
}

#[cfg(not(unix))]
fn wait_for_graph_ready(
    graph: &mut OwnedChild,
    _graph_name: &str,
    _runs_root: &Path,
    running: &AtomicBool,
    _timeout: Duration,
) -> CliResult<GraphReadyWait> {
    if !running.load(Ordering::SeqCst) {
        return Ok(GraphReadyWait::Interrupted);
    }
    if let Some(gs) = graph.try_wait(running)? {
        if !running.load(Ordering::SeqCst) {
            return Ok(GraphReadyWait::Interrupted);
        }
        return Err(graph_exited_before_rcpd(gs));
    }
    Ok(GraphReadyWait::Ready)
}

/// Spawn the graph child (in its own process group), wait until it is ready, then
/// spawn `cerulion-rcpd` and supervise both.
pub fn supervise_sim_workspace(
    plan: &SimWorkspacePlan,
    running: Arc<AtomicBool>,
) -> CliResult<i32> {
    #[cfg(unix)]
    let runs_root = plan.runs_root()?;
    #[cfg(not(unix))]
    let runs_root = PathBuf::new();
    let r_grace = Duration::from_secs(5);
    supervise(
        plan,
        running,
        &runs_root,
        GRAPH_READY_TIMEOUT,
        GRAPH_SHUTDOWN_GRACE,
        r_grace,
        |_| {},
    )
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
    runs_root: &Path,
    ready_timeout: Duration,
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
    match wait_for_graph_ready(
        &mut graph,
        &plan.graph_name,
        runs_root,
        &running,
        ready_timeout,
    ) {
        Ok(GraphReadyWait::Ready) => {}
        Ok(GraphReadyWait::Interrupted) => {
            graph.stop_gracefully();
            return Ok(130);
        }
        Err(e) => {
            graph.stop_gracefully();
            return Err(e);
        }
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
            let rcode = exit_code_of(s);
            let gs = graph.stop_gracefully();
            if rcode == 0 {
                check_graph_shutdown(gs)?;
            }
            return Ok(rcode);
        }
        if !running.load(Ordering::SeqCst) {
            let rs = rcpd.stop_gracefully();
            let gs = graph.stop_gracefully();
            let rcode = rs.map(exit_code_of).unwrap_or(1);
            if rcode == 0 {
                check_graph_shutdown(gs)?;
            }
            return Ok(rcode);
        }
        if let Some(gs) = graph.try_wait(&running)? {
            if let Ok(Some(rs)) = rcpd.try_wait(&running) {
                let rcode = exit_code_of(rs);
                if rcode == 0 {
                    check_graph_shutdown(Some(gs))?;
                }
                return Ok(rcode);
            }
            if !running.load(Ordering::SeqCst) {
                let rcode = rcpd.stop_gracefully().map(exit_code_of).unwrap_or(1);
                if rcode == 0 {
                    check_graph_shutdown(Some(gs))?;
                }
                return Ok(rcode);
            }
            return Err(graph_exited_before_rcpd(gs));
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

    fn os(items: &[&str]) -> Vec<OsString> {
        items.iter().map(OsString::from).collect()
    }

    #[test]
    fn dispatch_plan_and_prepare_oracles() {
        let rel_ws = Path::new("ws");
        let abs_ws = Path::new("/w/ws");
        let (bin, rcpd) = (Path::new("/b/cerulion"), Path::new("/b/rcpd"));
        let ok_d = |r, w| decide_sim_dispatch(r, w).unwrap();
        let err_d = |r, w| decide_sim_dispatch(r, w).unwrap_err().to_string();
        assert_eq!(ok_d(Rcp::V1, None), SimDispatch::HarnessV1);
        assert_eq!(
            ok_d(Rcp::V2, Some(rel_ws)),
            SimDispatch::WorkspaceV2(rel_ws.into())
        );
        assert_eq!(err_d(Rcp::V1, Some(rel_ws)), WORKSPACE_REQUIRES_RCP_V2);
        assert_eq!(err_d(Rcp::V2, None), RCP_V2_REQUIRES_WORKSPACE);

        let y = "robot: sim\ngraph: ./graphs/sim.yaml\nunknown_future: 1\n";
        let home = Path::new("/caller/.state");
        for (ws, want_mf) in [(rel_ws, "rcp.yaml"), (abs_ws, "/w/ws/rcp.yaml")] {
            for (cerulion_home, want_env) in [
                (
                    Some(home),
                    vec![
                        (RCP_ENV, OsString::from("2")),
                        (CERULION_HOME_ENV, OsString::from("/caller/.state")),
                    ],
                ),
                (None, vec![(RCP_ENV, OsString::from("2"))]),
            ] {
                let plan =
                    |yaml, http| build_sim_workspace_plan(ws, yaml, http, bin, rcpd, cerulion_home);
                for (http, extra) in [
                    (None, None),
                    (Some("127.0.0.1:8765"), Some("--http=127.0.0.1:8765")),
                ] {
                    let p = plan(y, http).unwrap();
                    let mut argv = os(&["--manifest", want_mf]);
                    if let Some(f) = extra {
                        argv.push(f.into());
                    }
                    let (g, r) = (&p.graph, &p.rcpd);
                    assert_eq!(p.graph_name, "sim");
                    assert_eq!(g.argv, os(&["graph", "run", "sim", "--local", "--record"]));
                    assert!(g.program == bin && g.cwd.as_deref() == Some(ws));
                    assert!(g.env == want_env && g.graph_stdio && !r.graph_stdio);
                    assert!(r.program == rcpd && r.argv == argv && r.cwd.as_deref() == Some(ws));
                    assert!(r.env == want_env && plan(y, http).unwrap() == p);
                    #[cfg(unix)]
                    match cerulion_home {
                        Some(h) => assert_eq!(p.runs_root().unwrap(), h.join("runs")),
                        None => assert!(p
                            .runs_root()
                            .unwrap_err()
                            .to_string()
                            .contains(CERULION_HOME_ENV)),
                    }
                }
            }
        }
        let plan = |yaml, http| build_sim_workspace_plan(rel_ws, yaml, http, bin, rcpd, Some(home));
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

        let base = Path::new("/caller/dir");
        assert_eq!(
            anchor_to_dir(Path::new("/abs/rcpd"), base),
            PathBuf::from("/abs/rcpd")
        );
        assert_eq!(
            anchor_to_dir(Path::new(".state"), base),
            PathBuf::from("/caller/dir/.state")
        );
        assert_eq!(
            anchor_to_dir(Path::new("cerulion-rcpd"), base),
            PathBuf::from("/caller/dir/cerulion-rcpd")
        );
        assert_eq!(
            anchor_to_dir(Path::new("./sub/cerulion-rcpd"), base),
            PathBuf::from("/caller/dir/sub/cerulion-rcpd")
        );
        assert_eq!(
            anchor_to_dir(Path::new("../ws"), base),
            PathBuf::from("/caller/dir/../ws")
        );
    }

    #[cfg(unix)]
    #[test]
    fn run_manifest_readiness_oracle() {
        assert_eq!(format_wait_duration(Duration::from_secs(60)), "60s");
        assert_eq!(format_wait_duration(Duration::from_millis(250)), "250ms");
        let ready = br#"{"supervisor_pid":42,"graph_name":"sim","state_ring_consumer":"standing"}"#;
        let ready_none =
            br#"{"supervisor_pid":42,"graph_name":"sim","state_ring_consumer":"none: off"}"#;
        let ready_future =
            br#"{"supervisor_pid":42,"graph_name":"sim","state_ring_consumer":{"v":2}}"#;
        assert!(is_run_manifest_ready(ready, 42, "sim"));
        assert!(is_run_manifest_ready(ready, 42, "sim"));
        assert!(is_run_manifest_ready(ready_none, 42, "sim"));
        assert!(is_run_manifest_ready(ready_future, 42, "sim"));
        for bad in [
            &br#"{"supervisor_pid":42,"graph_name":"sim"}"#[..],
            &br#"{"supervisor_pid":42,"graph_name":"sim","trace_rings":"declared"}"#[..],
            &br#"{"supervisor_pid":99,"graph_name":"sim","state_ring_consumer":"standing"}"#[..],
            &br#"{"supervisor_pid":42,"graph_name":"other","state_ring_consumer":"standing"}"#[..],
            &br#"not json"#[..],
            &br#"[]"#[..],
        ] {
            assert!(!is_run_manifest_ready(bad, 42, "sim"));
        }
    }

    #[cfg(unix)]
    #[test]
    fn supervision_table_and_error_arms() {
        use crate::fresh_executable::install_script;
        use std::fs;
        use std::os::unix::process::ExitStatusExt;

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
        // Stand-in child: when role=graph, publishes a ready run.json under `$4/sim-$$/` unless mode is `unready` or `die`.
        install_script(
            &sh,
            "#!/bin/sh\nr=\"$1\"; m=\"${2%%:*}\"; a=\"${2#*:}\"; [ \"$a\" = \"$m\" ] && a=\"\"; d=\"$3\"; rr=\"$4\"\n\
             pub_ready() { [ \"$r\" = graph ] && { mkdir -p \"$rr/sim-$$\"; printf '{\"supervisor_pid\":%s,\"graph_name\":\"sim\",\"state_ring_consumer\":\"standing\"}\\n' \"$$\" > \"$rr/sim-$$/run.json.tmp\" && mv \"$rr/sim-$$/run.json.tmp\" \"$rr/sim-$$/run.json\"; }; }\n\
             case \"$m\" in\n\
             trap) trap \"printf '%s\\n' '$r' >> '$d/stop'; exit 0\" INT; printf '%s:%s:%s\\n' \"$r\" \"$CERULION_RCP\" \"$(pwd -P)\" >> \"$d/start\"; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; pub_ready; while true; do sleep 0.05; done ;;\n\
             trap_exit) trap \"exit $a\" INT; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; pub_ready; while true; do sleep 0.05; done ;;\n\
             slow_stop) trap \"sleep $a; exit 0\" INT; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; pub_ready; while true; do sleep 0.05; done ;;\n\
             stub) trap '' INT; [ \"$a\" = gc ] && { sleep 10 & printf '%s\\n' \"$!\" > \"$d/gc.t\" && mv \"$d/gc.t\" \"$d/gc.pid\"; }; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; pub_ready; while true; do sleep 0.05; done ;;\n\
             wait) pub_ready; w=\"$d/graph.pid\"; [ \"$r\" = graph ] && w=\"$d/rcpd.pid\"; i=0; while [ ! -s \"$w\" ] && [ \"$i\" -lt 400 ]; do sleep 0.01; i=$((i+1)); done; printf '%s:%s:%s\\n' \"$r\" \"$CERULION_RCP\" \"$(pwd -P)\" >> \"$d/start\"; eval \"$a\" ;;\n\
             delayed) trap 'exit 0' INT; mkdir -p \"$rr/sim-$$\"; printf '{\"supervisor_pid\":%s,\"graph_name\":\"sim\"}\\n' \"$$\" > \"$rr/sim-$$/run.json\"; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; sleep 0.15; printf 'graph_ready\\n' >> \"$d/order\"; pub_ready; while true; do sleep 0.05; done ;;\n\
             unready) mkdir -p \"$rr/sim-$$\"; printf '{\"supervisor_pid\":%s,\"graph_name\":\"sim\"}\\n' \"$$\" > \"$rr/sim-$$/run.json\"; printf '%s\\n' \"$$\" > \"$d/$r.t\" && mv \"$d/$r.t\" \"$d/$r.pid\"; while true; do sleep 0.05; done ;;\n\
             die) eval \"$a\" ;;\n\
             esac\n",
        );
        let mk = |r: &str, mode: &str, d: &Path, rr: &Path| ChildSpec {
            program: sh.clone(),
            argv: os(&[r, mode, &d.display().to_string(), &rr.display().to_string()]),
            cwd: Some(ws.clone()),
            env: vec![(RCP_ENV, OsString::from("2"))],
            graph_stdio: r == "graph",
        };
        // A clean stop gets a long budget, so a slow runner cannot turn it into a
        // kill. A child that ignores SIGINT keeps the short one: its kill is the
        // outcome under test.
        let (g, patient, ready_t) = (
            Duration::from_millis(150),
            Duration::from_secs(5),
            Duration::from_secs(5),
        );
        let stop_budget = |mode: &str| if mode.starts_with("stub") { g } else { patient };
        let cases = [
            ("rcpd_0", "trap", "wait:exit 0", false, Ok(0)),
            ("rcpd_42", "trap", "wait:exit 42", false, Ok(42)),
            ("rcpd_sig", "trap", "wait:kill -INT $$", false, Ok(130)),
            ("stub_gc", "stub:gc", "wait:exit 0", false, Err("workspace graph did not shut down cleanly after cerulion-rcpd exited (signal 9)")),
            ("stub_rcpd_42", "stub", "wait:exit 42", false, Ok(42)),
            ("graph_stop_7", "trap_exit:7", "wait:exit 0", false, Err("workspace graph did not shut down cleanly after cerulion-rcpd exited (exit status 7)")),
            ("graph_0", "wait:exit 0", "trap", false, Err("workspace graph exited before cerulion-rcpd (exit status 0); stopped cerulion-rcpd")),
            ("graph_sig", "wait:kill -TERM $$", "trap", false, Err("workspace graph exited before cerulion-rcpd (signal 15); stopped cerulion-rcpd")),
            ("stub_rcpd", "wait:exit 1", "stub", false, Err("workspace graph exited before cerulion-rcpd (exit status 1); stopped cerulion-rcpd")),
            ("parent_sig", "trap", "trap", true, Ok(0)),
            ("parent_sig_stub_graph", "stub", "trap", true, Err("workspace graph did not shut down cleanly after cerulion-rcpd exited (signal 9)")),
        ];
        for (name, gm, rm, psig, want) in cases {
            let (d, rr) = (
                dir.path().join(name),
                dir.path().join(format!("{name}_runs")),
            );
            fs::create_dir_all(&d).unwrap();
            let p = SimWorkspacePlan {
                graph_name: "sim".into(),
                graph: mk("graph", gm, &d, &rr),
                rcpd: mk("rcpd", rm, &d, &rr),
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
            let res = supervise(
                &p,
                r,
                &rr,
                ready_t,
                stop_budget(gm),
                stop_budget(rm),
                |_| {},
            );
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
                assert_eq!(
                    got,
                    format!("graph:2:{}\nrcpd:2:{}\n", c.display(), c.display())
                );
            }
            if name == "parent_sig" {
                assert_eq!(fs::read_to_string(d.join("stop")).unwrap(), "rcpd\ngraph\n");
            }
        }

        // Injected teardown deadline: slow graph finishes cleanly within budget, killed when over.
        // The killed graph would take 30 s, so a late deadline check still finds it running.
        for (tag, mode, grace, want_ok) in [
            ("slow_stop_ok", "slow_stop:0.15", patient, true),
            (
                "slow_stop_killed",
                "slow_stop:30",
                Duration::from_millis(40),
                false,
            ),
        ] {
            let (d, rr) = (dir.path().join(tag), dir.path().join(format!("{tag}_runs")));
            fs::create_dir_all(&d).unwrap();
            let p = SimWorkspacePlan {
                graph_name: "sim".into(),
                graph: mk("graph", mode, &d, &rr),
                rcpd: mk("rcpd", "wait:exit 0", &d, &rr),
            };
            let res = supervise(
                &p,
                Arc::new(AtomicBool::new(true)),
                &rr,
                ready_t,
                grace,
                g,
                |_| {},
            );
            gone(wait_pid(d.join("graph.pid")));
            if want_ok {
                assert_eq!(res.expect(tag), 0, "{tag}");
            } else {
                assert_eq!(
                    res.expect_err(tag).to_string(),
                    "workspace graph did not shut down cleanly after cerulion-rcpd exited (signal 9)",
                    "{tag}"
                );
            }
        }

        // Readiness gate with stand-in graph: delayed ready, never ready (timeout), exits early.
        let (mark, msh) = (dir.path().join("ran"), dir.path().join("m.sh"));
        install_script(&msh, &format!("#!/bin/sh\necho x > '{}'\n", mark.display()));
        let order_rcpd = dir.path().join("order_rcpd.sh");
        install_script(
            &order_rcpd,
            "#!/bin/sh\nprintf 'rcpd_started\\n' >> \"$1/order\"\nexit 0\n",
        );
        {
            let (d, rr) = (dir.path().join("ready_gate"), dir.path().join("ready_runs"));
            fs::create_dir_all(&d).unwrap();
            let p = SimWorkspacePlan {
                graph_name: "sim".into(),
                graph: mk("graph", "delayed", &d, &rr),
                rcpd: ChildSpec {
                    program: order_rcpd,
                    argv: os(&[&d.display().to_string()]),
                    cwd: Some(ws.clone()),
                    env: vec![(RCP_ENV, OsString::from("2"))],
                    graph_stdio: false,
                },
            };
            let res = supervise(
                &p,
                Arc::new(AtomicBool::new(true)),
                &rr,
                ready_t,
                patient,
                patient,
                |_| {},
            );
            assert_eq!(res.unwrap(), 0);
            gone(wait_pid(d.join("graph.pid")));
            assert_eq!(
                fs::read_to_string(d.join("order")).unwrap(),
                "graph_ready\nrcpd_started\n"
            );
        }
        {
            let (d, rr) = (
                dir.path().join("never_ready"),
                dir.path().join("never_runs"),
            );
            fs::create_dir_all(&d).unwrap();
            let p = SimWorkspacePlan {
                graph_name: "sim".into(),
                graph: mk("graph", "unready", &d, &rr),
                rcpd: ChildSpec {
                    program: msh.clone(),
                    argv: vec![],
                    cwd: Some(ws.clone()),
                    env: vec![(RCP_ENV, OsString::from("2"))],
                    graph_stdio: false,
                },
            };
            let err = supervise(
                &p,
                Arc::new(AtomicBool::new(true)),
                &rr,
                Duration::from_millis(200),
                g,
                g,
                |_| {},
            )
            .unwrap_err()
            .to_string();
            assert_eq!(
                err,
                "workspace graph did not become ready within 200ms; stopped workspace graph"
            );
            assert!(!mark.exists());
            gone(wait_pid(d.join("graph.pid")));
        }
        for (tag, die_cmd, want) in [
            (
                "early_exit_code",
                "die:exit 1",
                "workspace graph exited before cerulion-rcpd (exit status 1); stopped cerulion-rcpd",
            ),
            (
                "early_exit_sig",
                "die:kill -TERM $$",
                "workspace graph exited before cerulion-rcpd (signal 15); stopped cerulion-rcpd",
            ),
        ] {
            let (d, rr) = (dir.path().join(tag), dir.path().join(format!("{tag}_runs")));
            fs::create_dir_all(&d).unwrap();
            let p = SimWorkspacePlan {
                graph_name: "sim".into(),
                graph: mk("graph", die_cmd, &d, &rr),
                rcpd: ChildSpec {
                    program: msh.clone(),
                    argv: vec![],
                    cwd: Some(ws.clone()),
                    env: vec![(RCP_ENV, OsString::from("2"))],
                    graph_stdio: false,
                },
            };
            let err = supervise(&p, Arc::new(AtomicBool::new(true)), &rr, ready_t, g, g, |_| {})
                .unwrap_err()
                .to_string();
            assert_eq!(err, want, "{tag}");
            assert!(!mark.exists(), "{tag}");
        }

        // Spawn failures, early shutdown before rcpd starts, and Drop process-group kill.
        let (no_g, no_r) = (dir.path().join("no-g"), dir.path().join("no-r"));
        let plan_of = |gb, rb| {
            build_sim_workspace_plan(&ws, "graph: graphs/sim.yaml\n", None, gb, rb, None).unwrap()
        };
        let r0 = Arc::new(AtomicBool::new(true));
        let e = supervise(&plan_of(&no_g, &msh), r0, dir.path(), ready_t, g, g, |_| {})
            .unwrap_err()
            .to_string();
        assert!(e.contains("no-g") && !e.contains('\n') && !mark.exists());

        for (tag, bad_r) in [("leak", true), ("early", false)] {
            let (d, rr) = (dir.path().join(tag), dir.path().join(format!("{tag}_runs")));
            fs::create_dir_all(&d).unwrap();
            let rcpd = plan_of(&sh, if bad_r { &no_r } else { &msh }).rcpd;
            let p = SimWorkspacePlan {
                graph_name: "sim".into(),
                graph: mk("graph", if bad_r { "trap" } else { "unready" }, &d, &rr),
                rcpd,
            };
            let r = Arc::new(AtomicBool::new(true));
            let flip = Arc::clone(&r);
            let res = supervise(&p, r, &rr, ready_t, Duration::from_secs(2), g, |pid| {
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

        let (d, rr) = (dir.path().join("drop"), dir.path().join("drop_runs"));
        fs::create_dir_all(&d).unwrap();
        let owned = OwnedChild::spawn(
            &mk("graph", "stub:gc", &d, &rr),
            child_lbl("g", "", g),
            true,
        )
        .unwrap();
        let (gp, gcp) = (wait_pid(d.join("graph.pid")), wait_pid(d.join("gc.pid")));
        assert!(alive(gp) && alive(gcp));
        drop(owned);
        gone(gp);
        gone(gcp);
    }
}
