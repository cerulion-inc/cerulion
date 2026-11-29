// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion rcp --sim --workspace <dir>` under `CERULION_RCP=2`: locate
//! `cerulion-rcpd`, plan the supervised graph-run and rcpd child processes, and
//! supervise both by PID.
//!
//! Under RCP 1, `--workspace` parses and refuses with one line naming
//! `CERULION_RCP=2`, while `cerulion rcp --sim` without `--workspace` keeps
//! launching the Python harness ([`crate::harness_cmd`]).
//!
//! Under RCP 2, the launcher requires `<dir>/rcp.yaml`, reads ONLY its
//! `graph:` key to find the graph name (`graphs/<name>.yaml`), leaves all other
//! manifest checks to `cerulion-rcpd`, starts `cerulion graph run <name>
//! --record` first with cwd `<dir>` and both its stdout and stderr routed to
//! this process's stderr (stdout stays MCP-only), then starts
//! `cerulion-rcpd --manifest <dir>/rcp.yaml` (plus `--http ADDR` when given)
//! with inherited stdio. Both children receive `CERULION_RCP=2` and inherit the
//! rest of the environment unchanged (including `CERULION_RCP_TOKEN`).

use std::ffi::{OsStr, OsString};
use std::io::ErrorKind;
use std::path::{Component, Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use crate::connect_cmd::{exit_code_of, forward_shutdown_to_child, ChildName};
use crate::error::{CliError, CliResult};
use crate::rcp_cmd::{parse_rcp_env, Rcp, RCP_ENV};

/// Environment variable overriding the `cerulion-rcpd` binary path.
pub const RCPD_BIN_ENV: &str = "CERULION_RCPD_BIN";

/// Expected manifest file name at the root of a simulated robot workspace.
pub const MANIFEST_FILE: &str = "rcp.yaml";

/// Polling interval for the two-child supervision loop.
const SUPERVISE_POLL_INTERVAL: Duration = Duration::from_millis(25);

/// Consecutive `EINTR` wait errors allowed before failing a poll.
const MAX_CONSECUTIVE_WAIT_ERRORS: usize = 5;

/// Grace window for `cerulion graph run --record` to stop and finalize its
/// recording after SIGINT before the SIGKILL backstop.
pub const SIM_GRAPH_SHUTDOWN_GRACE: Duration = Duration::from_secs(10);

/// Grace window for `cerulion-rcpd` to shut down after SIGINT before the
/// SIGKILL backstop.
pub const SIM_RCPD_SHUTDOWN_GRACE: Duration = Duration::from_secs(5);

/// The refusal printed when `--workspace` is passed under RCP 1.
pub const WORKSPACE_REQUIRES_RCP_V2: &str =
    "`cerulion rcp --sim --workspace` requires CERULION_RCP=2";

/// The refusal printed when `cerulion rcp --sim` omits `--workspace` under RCP 2.
pub const RCP_V2_SIM_REQUIRES_WORKSPACE: &str =
    "`cerulion rcp --sim` under CERULION_RCP=2 requires --workspace <dir> (or set CERULION_RCP=1 for the RCP 1 harness)";

/// The `cerulion-rcpd` binary name (+ platform exe suffix).
fn rcpd_bin_name() -> String {
    format!("cerulion-rcpd{}", std::env::consts::EXE_SUFFIX)
}

/// Which `--sim` path `cerulion rcp --sim` takes for a resolved [`Rcp`] switch.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SimDispatch {
    /// RCP 1 without `--workspace`: run the Python harness as before.
    HarnessV1,
    /// RCP 2 with `--workspace <dir>`: supervise the workspace graph and rcpd.
    WorkspaceV2(PathBuf),
}

/// Choose the `--sim` path for the resolved [`Rcp`] switch and optional
/// `--workspace` directory. PURE.
///
/// # Errors
///
/// Under RCP 1 with `--workspace`, refuses with one line naming
/// `CERULION_RCP=2`. Under RCP 2 without `--workspace`, refuses with one line
/// naming `--workspace`.
pub fn decide_sim_dispatch(rcp: Rcp, workspace: Option<&Path>) -> CliResult<SimDispatch> {
    match (rcp, workspace) {
        (Rcp::V1, None) => Ok(SimDispatch::HarnessV1),
        (Rcp::V1, Some(_)) => Err(CliError::Validation(WORKSPACE_REQUIRES_RCP_V2.to_string())),
        (Rcp::V2, Some(dir)) => Ok(SimDispatch::WorkspaceV2(dir.to_path_buf())),
        (Rcp::V2, None) => Err(CliError::Validation(
            RCP_V2_SIM_REQUIRES_WORKSPACE.to_string(),
        )),
    }
}

/// Parsed CLI flags for `cerulion rcp --sim --workspace`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimWorkspaceArgs {
    /// `--workspace <dir>`.
    pub workspace: PathBuf,
    /// Optional `--http <addr>`.
    pub http: Option<String>,
}

/// How one standard stream of a supervised child is routed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChildStdio {
    /// Connected to the null device so the child never reads the MCP stream.
    Null,
    /// Inherited directly from `cerulion`.
    Inherit,
    /// Duplicated to `cerulion`'s stderr so stdout remains MCP-only.
    ParentStderr,
}

/// Standard stream routing for one supervised child process.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StdioRouting {
    pub stdin: ChildStdio,
    pub stdout: ChildStdio,
    pub stderr: ChildStdio,
}

/// One child process specification in [`SimWorkspacePlan`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChildPlan {
    /// Executable to spawn.
    pub program: PathBuf,
    /// Arguments passed after the executable.
    pub argv: Vec<OsString>,
    /// Working directory (`None` inherits the CLI's current directory).
    pub cwd: Option<PathBuf>,
    /// Environment overrides applied on top of the inherited environment.
    pub env: Vec<(String, String)>,
    /// Standard stream wiring.
    pub stdio: StdioRouting,
}

/// Complete launch plan for `cerulion rcp --sim --workspace <dir>`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimWorkspacePlan {
    /// Started first: `cerulion graph run <graph> --record` in `<dir>`.
    pub graph: ChildPlan,
    /// Started second: `cerulion-rcpd --manifest <dir>/rcp.yaml [--http ADDR]`.
    pub rcpd: ChildPlan,
}

/// Collapse a multi-line error string into one line.
fn single_line(text: &str) -> String {
    text.lines()
        .map(str::trim)
        .filter(|line| !line.is_empty())
        .collect::<Vec<_>>()
        .join(" ")
}

/// Extract the `cerulion graph run` graph name from ONLY the `graph:` key of
/// an `rcp.yaml` document. PURE.
///
/// All other manifest keys are ignored so `cerulion-rcpd` remains the sole
/// authority on manifest validation.
///
/// # Errors
///
/// Invalid YAML, non-mapping root, missing/non-string `graph:`, or a path that
/// does not name a workspace graph under `graphs/<name>.yaml`.
pub fn extract_manifest_graph_name(yaml: &str, manifest_path: &Path) -> CliResult<String> {
    let doc: serde_yaml::Value = serde_yaml::from_str(yaml).map_err(|e| {
        CliError::Validation(format!(
            "could not parse '{}': {}",
            manifest_path.display(),
            single_line(&e.to_string())
        ))
    })?;
    let Some(map) = doc.as_mapping() else {
        return Err(CliError::Validation(format!(
            "'{}' must be a YAML mapping with a `graph:` key (for example `graph: graphs/sim.yaml`)",
            manifest_path.display()
        )));
    };
    let key = serde_yaml::Value::String(String::from("graph"));
    let raw = match map.get(&key) {
        None | Some(serde_yaml::Value::Null) => {
            return Err(CliError::Validation(format!(
                "'{}' must set `graph:` (for example `graph: graphs/sim.yaml`)",
                manifest_path.display()
            )));
        }
        Some(serde_yaml::Value::String(s)) => s.as_str(),
        Some(_) => {
            return Err(CliError::Validation(format!(
                "`graph:` in '{}' must be a string path under graphs/<name>.yaml",
                manifest_path.display()
            )));
        }
    };
    graph_name_from_manifest_value(raw, manifest_path)
}

/// Convert a manifest `graph:` string (`graphs/<name>.yaml`) to the `<name>`
/// `cerulion graph run` accepts. PURE.
fn graph_name_from_manifest_value(raw: &str, manifest_path: &Path) -> CliResult<String> {
    let invalid = || {
        CliError::Validation(format!(
            "`graph:` '{}' in '{}' must name a workspace graph under graphs/<name>.yaml",
            raw.escape_debug(),
            manifest_path.display()
        ))
    };
    if raw.is_empty() || raw.chars().any(|c| c.is_control()) {
        return Err(invalid());
    }
    let mut normal: Vec<&str> = Vec::new();
    for component in Path::new(raw).components() {
        match component {
            Component::CurDir => {}
            Component::Normal(seg) => {
                let Some(text) = seg.to_str() else {
                    return Err(invalid());
                };
                normal.push(text);
            }
            Component::Prefix(_) | Component::RootDir | Component::ParentDir => {
                return Err(invalid());
            }
        }
    }
    if normal.len() != 2 || normal[0] != "graphs" {
        return Err(invalid());
    }
    let Some(stem) = normal[1].strip_suffix(".yaml") else {
        return Err(invalid());
    };
    if stem.is_empty() || stem.starts_with('-') || stem.trim() != stem {
        return Err(invalid());
    }
    Ok(stem.to_string())
}

/// Validate `--http ADDR` against argv-injection / blank values while leaving
/// address syntax validation to `cerulion-rcpd`. PURE.
fn validate_http_arg(addr: &str) -> CliResult<&str> {
    if addr.is_empty()
        || addr.starts_with('-')
        || addr.chars().any(|c| c.is_control() || c.is_whitespace())
    {
        return Err(CliError::Validation(format!(
            "invalid --http address '{}'; pass HOST:PORT (for example 127.0.0.1:8765)",
            addr.escape_debug()
        )));
    }
    Ok(addr)
}

/// Locate the `cerulion-rcpd` binary from an explicit override or beside the
/// running `cerulion` executable (both invoked and canonicalized directories).
/// PURE (filesystem predicate injected).
///
/// Mirrors [`crate::connect_cmd::resolve_connectd_bin_from_dirs`]:
/// `CERULION_RCPD_BIN` wins when set (and must exist; never falls through),
/// else `cerulion-rcpd` beside `exe_dir`, else beside `resolved_dir` (deduped).
///
/// # Errors
///
/// One line naming the missing binary and `cargo build -p cerulion_rcpd`.
pub fn resolve_rcpd_bin_from_dirs(
    env_override: Option<PathBuf>,
    exe_dir: &Path,
    resolved_dir: Option<&Path>,
    exists: &dyn Fn(&Path) -> bool,
) -> CliResult<PathBuf> {
    if let Some(path) = env_override {
        return if exists(&path) {
            Ok(path)
        } else {
            Err(CliError::Validation(format!(
                "{RCPD_BIN_ENV} points to '{}', which does not exist; build it with `cargo build -p cerulion_rcpd` or update {RCPD_BIN_ENV}",
                path.display()
            )))
        };
    }
    let mut tried: Vec<PathBuf> = Vec::new();
    for dir in [Some(exe_dir), resolved_dir].into_iter().flatten() {
        let candidate = dir.join(rcpd_bin_name());
        if tried.contains(&candidate) {
            continue;
        }
        if exists(&candidate) {
            return Ok(candidate);
        }
        tried.push(candidate);
    }
    let looked = tried
        .iter()
        .enumerate()
        .map(|(i, p)| format!("({}) {}", i + 1, p.display()))
        .collect::<Vec<_>>()
        .join(" ");
    Err(CliError::Validation(format!(
        "`cerulion-rcpd` was not found beside `cerulion` (looked at {looked}); build it with `cargo build -p cerulion_rcpd` or set {RCPD_BIN_ENV}"
    )))
}

/// Production `cerulion-rcpd` binary lookup beside `exe` (and its
/// canonicalized target), overridden by `CERULION_RCPD_BIN`.
fn resolve_rcpd_bin_for_exe(exe: &Path) -> CliResult<PathBuf> {
    let env_override = std::env::var_os(RCPD_BIN_ENV).map(PathBuf::from);
    let exe_dir = exe.parent().ok_or_else(|| {
        CliError::Validation(format!(
            "could not determine the directory of `cerulion` to locate `cerulion-rcpd`; build it with `cargo build -p cerulion_rcpd` or set {RCPD_BIN_ENV}"
        ))
    })?;
    let resolved = std::fs::canonicalize(exe).ok();
    let resolved_dir = resolved.as_deref().and_then(Path::parent);
    resolve_rcpd_bin_from_dirs(env_override, exe_dir, resolved_dir, &|p| p.is_file())
}

/// Production `cerulion-rcpd` binary lookup: `CERULION_RCPD_BIN`, else beside
/// `std::env::current_exe()` and its canonicalized target.
///
/// # Errors
///
/// As [`resolve_rcpd_bin_from_dirs`], or if the current executable path cannot
/// be read.
pub fn resolve_rcpd_bin() -> CliResult<PathBuf> {
    let exe = std::env::current_exe().map_err(|e| {
        CliError::Validation(format!("could not locate current `cerulion` binary: {e}"))
    })?;
    resolve_rcpd_bin_for_exe(&exe)
}

/// Build the pure two-child launch plan from args, `CERULION_RCP`, manifest
/// text, and resolved binaries. PURE.
///
/// # Errors
///
/// Invalid `CERULION_RCP`, RCP 1 refusal, invalid `--http`, or missing/invalid
/// `graph:` key in `manifest_yaml`.
pub fn plan_sim_workspace(
    args: &SimWorkspaceArgs,
    rcp_env: Option<&OsStr>,
    manifest_yaml: &str,
    cerulion_bin: &Path,
    rcpd_bin: &Path,
) -> CliResult<SimWorkspacePlan> {
    let rcp = parse_rcp_env(rcp_env)?;
    plan_sim_workspace_for_rcp(args, rcp, manifest_yaml, cerulion_bin, rcpd_bin)
}

/// [`plan_sim_workspace`] taking an already-parsed [`Rcp`] value so the CLI
/// reads [`RCP_ENV`] once per invocation. PURE.
pub fn plan_sim_workspace_for_rcp(
    args: &SimWorkspaceArgs,
    rcp: Rcp,
    manifest_yaml: &str,
    cerulion_bin: &Path,
    rcpd_bin: &Path,
) -> CliResult<SimWorkspacePlan> {
    if rcp != Rcp::V2 {
        return Err(CliError::Validation(WORKSPACE_REQUIRES_RCP_V2.to_string()));
    }
    let http = args.http.as_deref().map(validate_http_arg).transpose()?;
    let manifest_path = args.workspace.join(MANIFEST_FILE);
    let graph_name = extract_manifest_graph_name(manifest_yaml, &manifest_path)?;
    Ok(assemble_sim_workspace_plan(
        &args.workspace,
        manifest_path,
        graph_name,
        http,
        rcp,
        cerulion_bin,
        rcpd_bin,
    ))
}

fn assemble_sim_workspace_plan(
    workspace: &Path,
    manifest_path: PathBuf,
    graph_name: String,
    http: Option<&str>,
    rcp: Rcp,
    cerulion_bin: &Path,
    rcpd_bin: &Path,
) -> SimWorkspacePlan {
    let rcp_pair = (RCP_ENV.to_string(), rcp.as_str().to_string());
    let graph = ChildPlan {
        program: cerulion_bin.to_path_buf(),
        argv: vec![
            OsString::from("graph"),
            OsString::from("run"),
            OsString::from(graph_name),
            OsString::from("--record"),
        ],
        cwd: Some(workspace.to_path_buf()),
        env: vec![rcp_pair.clone()],
        stdio: StdioRouting {
            stdin: ChildStdio::Null,
            stdout: ChildStdio::ParentStderr,
            stderr: ChildStdio::Inherit,
        },
    };

    let mut rcpd_argv = vec![OsString::from("--manifest"), manifest_path.into_os_string()];
    if let Some(addr) = http {
        rcpd_argv.push(OsString::from("--http"));
        rcpd_argv.push(OsString::from(addr));
    }
    let rcpd = ChildPlan {
        program: rcpd_bin.to_path_buf(),
        argv: rcpd_argv,
        cwd: None,
        env: vec![rcp_pair],
        stdio: StdioRouting {
            stdin: ChildStdio::Inherit,
            stdout: ChildStdio::Inherit,
            stderr: ChildStdio::Inherit,
        },
    };

    SimWorkspacePlan { graph, rcpd }
}

/// Read `<dir>/rcp.yaml`, check that the named graph file exists, resolve
/// `cerulion` and `cerulion-rcpd`, and build the [`SimWorkspacePlan`].
///
/// # Errors
///
/// Non-V2 `rcp`, invalid `--http`, missing workspace directory,
/// missing/unreadable/invalid `rcp.yaml`, missing graph file, or missing
/// `cerulion-rcpd` binary.
pub fn prepare_sim_workspace(args: &SimWorkspaceArgs, rcp: Rcp) -> CliResult<SimWorkspacePlan> {
    if rcp != Rcp::V2 {
        return Err(CliError::Validation(WORKSPACE_REQUIRES_RCP_V2.to_string()));
    }
    let http = args.http.as_deref().map(validate_http_arg).transpose()?;
    if !args.workspace.is_dir() {
        return Err(CliError::Validation(format!(
            "workspace '{}' does not exist or is not a directory",
            args.workspace.display()
        )));
    }
    let manifest_path = args.workspace.join(MANIFEST_FILE);
    let manifest_yaml = std::fs::read_to_string(&manifest_path).map_err(|e| {
        if e.kind() == ErrorKind::NotFound {
            CliError::Validation(format!(
                "workspace '{}' has no {MANIFEST_FILE} (expected '{}')",
                args.workspace.display(),
                manifest_path.display()
            ))
        } else {
            CliError::Validation(format!("could not read '{}': {e}", manifest_path.display()))
        }
    })?;
    let graph_name = extract_manifest_graph_name(&manifest_yaml, &manifest_path)?;
    let graph_file = args
        .workspace
        .join("graphs")
        .join(format!("{graph_name}.yaml"));
    if !graph_file.is_file() {
        return Err(CliError::Validation(format!(
            "graph '{}' named by '{}' does not exist",
            graph_file.display(),
            manifest_path.display()
        )));
    }
    let cerulion_bin = std::env::current_exe().map_err(|e| {
        CliError::Validation(format!("could not locate current `cerulion` binary: {e}"))
    })?;
    let rcpd_bin = resolve_rcpd_bin_for_exe(&cerulion_bin)?;
    Ok(assemble_sim_workspace_plan(
        &args.workspace,
        manifest_path,
        graph_name,
        http,
        rcp,
        &cerulion_bin,
        &rcpd_bin,
    ))
}

/// Convert a [`ChildStdio`] directive into a `std::process::Stdio`.
fn to_process_stdio(routing: ChildStdio) -> CliResult<Stdio> {
    match routing {
        ChildStdio::Null => Ok(Stdio::null()),
        ChildStdio::Inherit => Ok(Stdio::inherit()),
        ChildStdio::ParentStderr => dup_parent_stderr(),
    }
}

#[cfg(unix)]
fn dup_parent_stderr() -> CliResult<Stdio> {
    use std::os::fd::AsFd;
    let owned = std::io::stderr()
        .as_fd()
        .try_clone_to_owned()
        .map_err(|e| {
            CliError::Validation(format!("could not duplicate stderr for graph child: {e}"))
        })?;
    Ok(Stdio::from(owned))
}

#[cfg(not(unix))]
fn dup_parent_stderr() -> CliResult<Stdio> {
    Ok(Stdio::null())
}

/// Spawn one planned child with SIGINT made deliverable.
fn spawn_planned_child(plan: &ChildPlan, not_found_hint: Option<&str>) -> CliResult<Child> {
    let mut cmd = Command::new(&plan.program);
    cmd.args(&plan.argv);
    if let Some(cwd) = &plan.cwd {
        cmd.current_dir(cwd);
    }
    for (k, v) in &plan.env {
        cmd.env(k, v);
    }
    cmd.stdin(to_process_stdio(plan.stdio.stdin)?);
    cmd.stdout(to_process_stdio(plan.stdio.stdout)?);
    cmd.stderr(to_process_stdio(plan.stdio.stderr)?);
    crate::child_signals::make_sigint_deliverable(&mut cmd);
    cmd.spawn().map_err(|e| {
        if e.kind() == ErrorKind::NotFound {
            if let Some(hint) = not_found_hint {
                return CliError::Validation(format!(
                    "failed to spawn '{}': {e}; {hint}",
                    plan.program.display()
                ));
            }
        }
        CliError::Validation(format!("failed to spawn '{}': {e}", plan.program.display()))
    })
}

/// An owned child process that kills and reaps itself on drop unless disarmed
/// after explicit teardown.
struct OwnedChild {
    child: Child,
    reaped: bool,
}

impl OwnedChild {
    fn new(child: Child) -> Self {
        Self {
            child,
            reaped: false,
        }
    }

    fn pid(&self) -> u32 {
        self.child.id()
    }

    fn try_wait(&mut self, name: &str, running: &AtomicBool) -> CliResult<Option<ExitStatus>> {
        if self.reaped {
            return Ok(None);
        }
        for _ in 0..MAX_CONSECUTIVE_WAIT_ERRORS {
            match self.child.try_wait() {
                Ok(Some(status)) => {
                    self.reaped = true;
                    return Ok(Some(status));
                }
                Ok(None) => return Ok(None),
                Err(e) if e.kind() == ErrorKind::Interrupted => {
                    if !running.load(Ordering::SeqCst) {
                        return Ok(None);
                    }
                    continue;
                }
                Err(e) => {
                    return Err(CliError::Validation(format!(
                        "waiting on {name} failed: {e}"
                    )));
                }
            }
        }
        Err(CliError::Validation(format!(
            "waiting on {name} was interrupted {MAX_CONSECUTIVE_WAIT_ERRORS} times in a row"
        )))
    }

    fn stop_gracefully(&mut self, label: &ChildName) -> Option<ExitStatus> {
        if self.reaped {
            return None;
        }
        if let Ok(Some(status)) = self.child.try_wait() {
            self.reaped = true;
            return Some(status);
        }
        let status = forward_shutdown_to_child(&mut self.child, label);
        self.reaped = true;
        status
    }
}

impl Drop for OwnedChild {
    fn drop(&mut self) {
        if !self.reaped {
            let _ = self.child.kill();
            let _ = self.child.wait();
            self.reaped = true;
        }
    }
}

/// Format an `ExitStatus` for a one-line user error message.
fn format_exit_status(status: ExitStatus) -> String {
    if let Some(code) = status.code() {
        return format!("exit status {code}");
    }
    #[cfg(unix)]
    {
        use std::os::unix::process::ExitStatusExt;
        if let Some(sig) = status.signal() {
            return format!("signal {sig}");
        }
    }
    String::from("unknown status")
}

/// Spawn the graph child first, then `cerulion-rcpd`, and supervise both by
/// PID with the default shutdown grace windows.
///
/// - When `rcpd` exits first: stops the graph child gracefully (SIGINT, bounded
///   wait, then SIGKILL) and returns `rcpd`'s exit code.
/// - On SIGINT/SIGTERM (`running` flipped to `false`): stops `rcpd` gracefully,
///   then stops the graph child gracefully, and returns `rcpd`'s exit code.
/// - When the graph child exits first: stops `rcpd` gracefully and returns an
///   error with one line so the CLI exits non-zero.
pub fn supervise_sim_workspace(
    plan: &SimWorkspacePlan,
    running: Arc<AtomicBool>,
) -> CliResult<i32> {
    supervise_sim_workspace_with_grace(
        plan,
        running,
        SIM_GRAPH_SHUTDOWN_GRACE,
        SIM_RCPD_SHUTDOWN_GRACE,
    )
}

/// [`supervise_sim_workspace`] with explicit per-child shutdown grace bounds.
pub fn supervise_sim_workspace_with_grace(
    plan: &SimWorkspacePlan,
    running: Arc<AtomicBool>,
    graph_grace: Duration,
    rcpd_grace: Duration,
) -> CliResult<i32> {
    let graph_label = ChildName {
        name: "the workspace graph",
        not_found_hint: "",
        shutdown_grace: graph_grace,
    };
    let rcpd_label = ChildName {
        name: "cerulion-rcpd",
        not_found_hint: "build it with `cargo build -p cerulion_rcpd` or set CERULION_RCPD_BIN",
        shutdown_grace: rcpd_grace,
    };

    let mut graph = OwnedChild::new(spawn_planned_child(&plan.graph, None)?);
    tracing::info!(
        rcp = 2u8,
        graph_pid = graph.pid(),
        "started simulated workspace graph"
    );

    if !running.load(Ordering::SeqCst) {
        let _ = graph.stop_gracefully(&graph_label);
        return Ok(130);
    }

    let mut rcpd = match spawn_planned_child(&plan.rcpd, Some(rcpd_label.not_found_hint)) {
        Ok(child) => OwnedChild::new(child),
        Err(err) => {
            let _ = graph.stop_gracefully(&graph_label);
            return Err(err);
        }
    };
    tracing::info!(
        rcp = 2u8,
        graph_pid = graph.pid(),
        rcpd_pid = rcpd.pid(),
        "started cerulion-rcpd for simulated workspace"
    );

    loop {
        match rcpd.try_wait(rcpd_label.name, &running) {
            Ok(Some(rcpd_status)) => {
                let _ = graph.stop_gracefully(&graph_label);
                return Ok(exit_code_of(rcpd_status));
            }
            Ok(None) => {}
            Err(err) => {
                let _ = rcpd.stop_gracefully(&rcpd_label);
                let _ = graph.stop_gracefully(&graph_label);
                return Err(err);
            }
        }

        if !running.load(Ordering::SeqCst) {
            let rcpd_status = rcpd.stop_gracefully(&rcpd_label);
            let _ = graph.stop_gracefully(&graph_label);
            return Ok(rcpd_status.map(exit_code_of).unwrap_or(1));
        }

        match graph.try_wait(graph_label.name, &running) {
            Ok(Some(graph_status)) => {
                // Re-check rcpd and the shutdown signal before blaming the
                // graph: a simultaneous terminal Ctrl-C or rcpd exit between
                // the top of the loop and this poll follows normal shutdown.
                if let Ok(Some(rcpd_status)) = rcpd.try_wait(rcpd_label.name, &running) {
                    return Ok(exit_code_of(rcpd_status));
                }
                if !running.load(Ordering::SeqCst) {
                    let rcpd_status = rcpd.stop_gracefully(&rcpd_label);
                    return Ok(rcpd_status.map(exit_code_of).unwrap_or(1));
                }
                let _ = rcpd.stop_gracefully(&rcpd_label);
                return Err(CliError::Validation(format!(
                    "workspace graph exited before cerulion-rcpd ({}); stopped cerulion-rcpd",
                    format_exit_status(graph_status)
                )));
            }
            Ok(None) => {}
            Err(err) => {
                let _ = rcpd.stop_gracefully(&rcpd_label);
                let _ = graph.stop_gracefully(&graph_label);
                return Err(err);
            }
        }

        std::thread::sleep(SUPERVISE_POLL_INTERVAL);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SO101_MANIFEST: &str = "\
robot: so101-sim
graph: graphs/sim.yaml
body:
  card: body/robot-card.yaml
  urdf: body/robot.urdf
driver:
  command_topic: /so101/rcp/command
  outcome_topic: /so101/rcp/outcome
  observation_topic: /so101/rcp/observation
  cameras:
    front: /so101/cameras/front
    wrist: /so101/cameras/wrist
limits:
  estop_clear: agent
";

    fn os_vec(items: &[&str]) -> Vec<OsString> {
        items.iter().map(OsString::from).collect()
    }

    #[test]
    fn decide_sim_dispatch_routes_v1_and_v2_and_refuses_mismatches() {
        assert_eq!(
            decide_sim_dispatch(Rcp::V1, None).expect("V1 without workspace"),
            SimDispatch::HarnessV1
        );
        let ws = Path::new("examples/rcp_so101");
        assert_eq!(
            decide_sim_dispatch(Rcp::V2, Some(ws)).expect("V2 with workspace"),
            SimDispatch::WorkspaceV2(ws.to_path_buf())
        );

        let v1_ws_err = decide_sim_dispatch(Rcp::V1, Some(ws))
            .expect_err("V1 must refuse --workspace")
            .to_string();
        assert_eq!(
            v1_ws_err,
            "`cerulion rcp --sim --workspace` requires CERULION_RCP=2"
        );
        assert!(!v1_ws_err.contains('\n'));

        let v2_bare_err = decide_sim_dispatch(Rcp::V2, None)
            .expect_err("V2 without --workspace must refuse")
            .to_string();
        assert_eq!(
            v2_bare_err,
            "`cerulion rcp --sim` under CERULION_RCP=2 requires --workspace <dir> (or set CERULION_RCP=1 for the RCP 1 harness)"
        );
        assert!(!v2_bare_err.contains('\n'));
    }

    #[test]
    fn launch_plan_matches_hand_written_oracle_for_stdio_and_http() {
        let cerulion_bin = Path::new("/bin/cerulion");
        let rcpd_bin = Path::new("/bin/cerulion-rcpd");
        let workspace = PathBuf::from("examples/rcp_so101");

        let stdio_plan = plan_sim_workspace(
            &SimWorkspaceArgs {
                workspace: workspace.clone(),
                http: None,
            },
            Some(OsStr::new("2")),
            SO101_MANIFEST,
            cerulion_bin,
            rcpd_bin,
        )
        .expect("stdio plan");

        let expected_stdio = SimWorkspacePlan {
            graph: ChildPlan {
                program: PathBuf::from("/bin/cerulion"),
                argv: os_vec(&["graph", "run", "sim", "--record"]),
                cwd: Some(PathBuf::from("examples/rcp_so101")),
                env: vec![("CERULION_RCP".to_string(), "2".to_string())],
                stdio: StdioRouting {
                    stdin: ChildStdio::Null,
                    stdout: ChildStdio::ParentStderr,
                    stderr: ChildStdio::Inherit,
                },
            },
            rcpd: ChildPlan {
                program: PathBuf::from("/bin/cerulion-rcpd"),
                argv: os_vec(&["--manifest", "examples/rcp_so101/rcp.yaml"]),
                cwd: None,
                env: vec![("CERULION_RCP".to_string(), "2".to_string())],
                stdio: StdioRouting {
                    stdin: ChildStdio::Inherit,
                    stdout: ChildStdio::Inherit,
                    stderr: ChildStdio::Inherit,
                },
            },
        };
        assert_eq!(stdio_plan, expected_stdio);

        let http_plan = plan_sim_workspace(
            &SimWorkspaceArgs {
                workspace: workspace.clone(),
                http: Some("127.0.0.1:8765".to_string()),
            },
            Some(OsStr::new("2")),
            SO101_MANIFEST,
            cerulion_bin,
            rcpd_bin,
        )
        .expect("http plan");

        let expected_http = SimWorkspacePlan {
            graph: expected_stdio.graph.clone(),
            rcpd: ChildPlan {
                program: PathBuf::from("/bin/cerulion-rcpd"),
                argv: os_vec(&[
                    "--manifest",
                    "examples/rcp_so101/rcp.yaml",
                    "--http",
                    "127.0.0.1:8765",
                ]),
                cwd: None,
                env: vec![("CERULION_RCP".to_string(), "2".to_string())],
                stdio: StdioRouting {
                    stdin: ChildStdio::Inherit,
                    stdout: ChildStdio::Inherit,
                    stderr: ChildStdio::Inherit,
                },
            },
        };
        assert_eq!(http_plan, expected_http);

        // Determinism: planning twice yields the identical plan.
        let http_plan_again = plan_sim_workspace(
            &SimWorkspaceArgs {
                workspace,
                http: Some("127.0.0.1:8765".to_string()),
            },
            Some(OsStr::new("2")),
            SO101_MANIFEST,
            cerulion_bin,
            rcpd_bin,
        )
        .expect("second http plan");
        assert_eq!(http_plan, http_plan_again);
    }

    #[test]
    fn launch_plan_refuses_rcp_v1_wrong_env_and_bad_http() {
        let args = SimWorkspaceArgs {
            workspace: PathBuf::from("examples/rcp_so101"),
            http: None,
        };
        let cerulion_bin = Path::new("/bin/cerulion");
        let rcpd_bin = Path::new("/bin/cerulion-rcpd");

        for env in [None, Some(OsStr::new("1"))] {
            let err = plan_sim_workspace(&args, env, SO101_MANIFEST, cerulion_bin, rcpd_bin)
                .expect_err("RCP 1 must refuse --workspace")
                .to_string();
            assert_eq!(
                err,
                "`cerulion rcp --sim --workspace` requires CERULION_RCP=2"
            );
        }

        for bad_env in ["", "0", "3", " 2 "] {
            let err = plan_sim_workspace(
                &args,
                Some(OsStr::new(bad_env)),
                SO101_MANIFEST,
                cerulion_bin,
                rcpd_bin,
            )
            .expect_err("wrong CERULION_RCP must refuse")
            .to_string();
            assert!(err.contains("CERULION_RCP"), "{err}");
            assert!(err.contains("1 or 2"), "{err}");
            assert!(!err.contains('\n'), "{err}");
        }

        for bad_http in ["", " ", "--stdio", "-p", "127.0.0.1:8765\n"] {
            let err = plan_sim_workspace(
                &SimWorkspaceArgs {
                    workspace: PathBuf::from("examples/rcp_so101"),
                    http: Some(bad_http.to_string()),
                },
                Some(OsStr::new("2")),
                SO101_MANIFEST,
                cerulion_bin,
                rcpd_bin,
            )
            .expect_err("bad --http must refuse")
            .to_string();
            assert!(err.contains("--http"), "{err}");
            assert!(!err.contains('\n'), "{err}");
        }
    }

    #[test]
    fn extract_manifest_graph_name_reads_only_graph_key_and_rejects_bad_paths() {
        let manifest = Path::new("ws/rcp.yaml");

        // Happy + edge paths: unknown future keys are left to cerulion-rcpd.
        assert_eq!(
            extract_manifest_graph_name(
                "graph: graphs/sim.yaml\nunknown_future_key: 42\n",
                manifest
            )
            .expect("standard graph path"),
            "sim"
        );
        assert_eq!(
            extract_manifest_graph_name("graph: ./graphs/aspire_arm.yaml\n", manifest)
                .expect("leading dot-slash"),
            "aspire_arm"
        );

        // Error and adversarial arms: all single-line refusals.
        for bad_yaml in [
            "",
            "robot: so101-sim\n",
            "graph:\n",
            "graph: 123\n",
            "graph: []\n",
            "- list_root\n",
            "graph: [\n",
            "graph: \"\"\n",
            "graph: sim.yaml\n",
            "graph: other/sim.yaml\n",
            "graph: graphs/sim.yml\n",
            "graph: graphs/.yaml\n",
            "graph: graphs/-flag.yaml\n",
            "graph: graphs/nested/sim.yaml\n",
            "graph: graphs/../graphs/sim.yaml\n",
            "graph: /abs/graphs/sim.yaml\n",
            "graph: \"graphs/sim .yaml\"\n",
            "graph: \"graphs/sim\\n.yaml\"\n",
        ] {
            let err = extract_manifest_graph_name(bad_yaml, manifest)
                .expect_err(&format!("must refuse {bad_yaml:?}"))
                .to_string();
            assert!(err.contains("ws/rcp.yaml"), "names manifest: {err}");
            assert!(!err.contains('\n'), "single line: {err}");
        }
    }

    #[test]
    fn resolve_rcpd_bin_follows_override_then_exe_dir_then_canonical_dir() {
        let link_dir = Path::new("/w/bin");
        let real_dir = Path::new("/w/cerulion/target/debug");
        let bin_name = rcpd_bin_name();
        let link_bin = link_dir.join(&bin_name);
        let real_bin = real_dir.join(&bin_name);
        let override_bin = PathBuf::from("/custom/cerulion-rcpd");

        // Override wins when it exists.
        assert_eq!(
            resolve_rcpd_bin_from_dirs(
                Some(override_bin.clone()),
                link_dir,
                Some(real_dir),
                &|p| p == override_bin || p == link_bin || p == real_bin
            )
            .expect("override wins"),
            override_bin
        );

        // Missing override refuses on one line and never falls through.
        for bad_override in [override_bin.clone(), PathBuf::new()] {
            let err = resolve_rcpd_bin_from_dirs(
                Some(bad_override.clone()),
                link_dir,
                Some(real_dir),
                &|p| p == link_bin || p == real_bin,
            )
            .expect_err("missing override must refuse")
            .to_string();
            assert_eq!(
                err,
                format!(
                    "CERULION_RCPD_BIN points to '{}', which does not exist; build it with `cargo build -p cerulion_rcpd` or update CERULION_RCPD_BIN",
                    bad_override.display()
                )
            );
            assert!(!err.contains('\n'));
        }

        // Invoked exe_dir beats resolved_dir when both exist.
        assert_eq!(
            resolve_rcpd_bin_from_dirs(None, link_dir, Some(real_dir), &|p| {
                p == link_bin || p == real_bin
            })
            .expect("exe_dir wins"),
            link_bin
        );

        // Symlinked cerulion falls back to canonicalized real_dir.
        assert_eq!(
            resolve_rcpd_bin_from_dirs(None, link_dir, Some(real_dir), &|p| p == real_bin)
                .expect("resolved_dir fallback"),
            real_bin
        );

        // Missing everywhere refuses on ONE line naming both dirs and build command.
        let err = resolve_rcpd_bin_from_dirs(None, link_dir, Some(real_dir), &|_| false)
            .expect_err("missing everywhere")
            .to_string();
        assert_eq!(
            err,
            format!(
                "`cerulion-rcpd` was not found beside `cerulion` (looked at (1) {} (2) {}); build it with `cargo build -p cerulion_rcpd` or set CERULION_RCPD_BIN",
                link_bin.display(),
                real_bin.display()
            )
        );
        assert!(!err.contains('\n'));

        // Same exe_dir and resolved_dir dedupes cleanly.
        let err = resolve_rcpd_bin_from_dirs(None, real_dir, Some(real_dir), &|_| false)
            .expect_err("deduped missing")
            .to_string();
        assert!(err.contains("(1) "), "{err}");
        assert!(!err.contains("(2) "), "{err}");
    }

    #[test]
    fn prepare_sim_workspace_reports_missing_workspace_manifest_graph_and_rcpd() {
        let _lock = crate::test_env::env_lock();
        let prev = std::env::var_os(RCPD_BIN_ENV);
        struct Restore(Option<OsString>);
        impl Drop for Restore {
            fn drop(&mut self) {
                match &self.0 {
                    Some(v) => std::env::set_var(RCPD_BIN_ENV, v),
                    None => std::env::remove_var(RCPD_BIN_ENV),
                }
            }
        }
        let _restore = Restore(prev);

        let dir = tempfile::tempdir().expect("tempdir");

        // Missing workspace directory.
        let missing_dir = dir.path().join("no-such-ws");
        let err = prepare_sim_workspace(
            &SimWorkspaceArgs {
                workspace: missing_dir.clone(),
                http: None,
            },
            Rcp::V2,
        )
        .expect_err("missing workspace dir")
        .to_string();
        assert!(err.contains(&missing_dir.display().to_string()), "{err}");
        assert!(!err.contains('\n'));

        // Missing rcp.yaml.
        let ws = dir.path().join("ws");
        std::fs::create_dir_all(&ws).expect("ws dir");
        let err = prepare_sim_workspace(
            &SimWorkspaceArgs {
                workspace: ws.clone(),
                http: None,
            },
            Rcp::V2,
        )
        .expect_err("missing rcp.yaml")
        .to_string();
        assert_eq!(
            err,
            format!(
                "workspace '{}' has no rcp.yaml (expected '{}')",
                ws.display(),
                ws.join("rcp.yaml").display()
            )
        );
        assert!(!err.contains('\n'));

        // Missing graph file named by rcp.yaml.
        std::fs::write(ws.join("rcp.yaml"), "graph: graphs/sim.yaml\n").expect("write rcp.yaml");
        let err = prepare_sim_workspace(
            &SimWorkspaceArgs {
                workspace: ws.clone(),
                http: None,
            },
            Rcp::V2,
        )
        .expect_err("missing graph file")
        .to_string();
        assert_eq!(
            err,
            format!(
                "graph '{}' named by '{}' does not exist",
                ws.join("graphs/sim.yaml").display(),
                ws.join("rcp.yaml").display()
            )
        );
        assert!(!err.contains('\n'));

        // Missing cerulion-rcpd via CERULION_RCPD_BIN.
        std::fs::create_dir_all(ws.join("graphs")).expect("graphs dir");
        std::fs::write(ws.join("graphs/sim.yaml"), "nodes: []\n").expect("write graph");
        let missing_rcpd = dir.path().join("no-rcpd-here");
        std::env::set_var(RCPD_BIN_ENV, &missing_rcpd);
        let err = prepare_sim_workspace(
            &SimWorkspaceArgs {
                workspace: ws.clone(),
                http: None,
            },
            Rcp::V2,
        )
        .expect_err("missing rcpd")
        .to_string();
        assert!(err.contains("cargo build -p cerulion_rcpd"), "{err}");
        assert!(!err.contains('\n'));

        // RCP 1 refuses even before touching disk.
        let err = prepare_sim_workspace(
            &SimWorkspaceArgs {
                workspace: missing_dir,
                http: None,
            },
            Rcp::V1,
        )
        .expect_err("V1 refuses")
        .to_string();
        assert_eq!(err, WORKSPACE_REQUIRES_RCP_V2);
    }

    #[cfg(unix)]
    mod supervision_tests {
        use super::*;
        use crate::fresh_executable::install_script;
        use std::time::Instant;

        fn pid_alive(pid: i32) -> bool {
            // kill(pid, 0) checks existence without delivering a signal.
            let out = Command::new("kill")
                .args(["-0", &pid.to_string()])
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status()
                .expect("run kill -0");
            out.success()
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
                std::thread::sleep(Duration::from_millis(10));
            }
        }

        fn base_plan(ws: &Path, graph_bin: &Path, rcpd_bin: &Path) -> SimWorkspacePlan {
            SimWorkspacePlan {
                graph: ChildPlan {
                    program: graph_bin.to_path_buf(),
                    argv: os_vec(&["graph", "run", "sim", "--record"]),
                    cwd: Some(ws.to_path_buf()),
                    env: vec![("CERULION_RCP".to_string(), "2".to_string())],
                    stdio: StdioRouting {
                        stdin: ChildStdio::Null,
                        stdout: ChildStdio::ParentStderr,
                        stderr: ChildStdio::Inherit,
                    },
                },
                rcpd: ChildPlan {
                    program: rcpd_bin.to_path_buf(),
                    argv: vec![
                        OsString::from("--manifest"),
                        ws.join("rcp.yaml").into_os_string(),
                    ],
                    cwd: None,
                    env: vec![("CERULION_RCP".to_string(), "2".to_string())],
                    stdio: StdioRouting {
                        stdin: ChildStdio::Inherit,
                        stdout: ChildStdio::Inherit,
                        stderr: ChildStdio::Inherit,
                    },
                },
            }
        }

        #[test]
        fn rcpd_exit_stops_graph_gracefully_and_preserves_order_and_exit_code() {
            for rcpd_code in [0i32, 42i32] {
                let dir = tempfile::tempdir().expect("tempdir");
                let ws = dir.path().join("ws");
                std::fs::create_dir_all(&ws).expect("ws");
                let order_log = dir.path().join("order.log");
                let graph_stopped = dir.path().join("graph_stopped.txt");
                let graph_pid_file = dir.path().join("graph.pid");
                let graph_bin = dir.path().join("fake_graph.sh");
                let rcpd_bin = dir.path().join("fake_rcpd.sh");

                // Unrelated sibling process that supervision must never signal.
                let bystander = Command::new("sleep")
                    .arg("30")
                    .spawn()
                    .expect("spawn bystander");
                struct BystanderGuard(Child);
                impl Drop for BystanderGuard {
                    fn drop(&mut self) {
                        let _ = self.0.kill();
                        let _ = self.0.wait();
                    }
                }
                let bystander_pid = bystander.id() as i32;
                let _bystander_guard = BystanderGuard(bystander);

                install_script(
                    &graph_bin,
                    &format!(
                        "#!/bin/sh\n\
                         trap 'echo stopped-by-sigint > \"{stopped}\"; exit 0' INT\n\
                         printf 'graph:%s:%s\\n' \"$CERULION_RCP\" \"$(pwd -P)\" >> '{order}'\n\
                         echo $$ > '{pid}'\n\
                         while true; do sleep 0.05; done\n",
                        pid = graph_pid_file.display(),
                        order = order_log.display(),
                        stopped = graph_stopped.display(),
                    ),
                );
                install_script(
                    &rcpd_bin,
                    &format!(
                        "#!/bin/sh\n\
                         i=0\n\
                         while [ ! -s '{pid}' ] && [ \"$i\" -lt 200 ]; do sleep 0.01; i=$((i+1)); done\n\
                         printf 'rcpd:%s:%s\\n' \"$CERULION_RCP\" \"$*\" >> '{order}'\n\
                         exit {rcpd_code}\n",
                        pid = graph_pid_file.display(),
                        order = order_log.display(),
                    ),
                );

                let plan = base_plan(&ws, &graph_bin, &rcpd_bin);
                let running = Arc::new(AtomicBool::new(true));
                let code = supervise_sim_workspace_with_grace(
                    &plan,
                    running,
                    Duration::from_secs(3),
                    Duration::from_secs(3),
                )
                .expect("supervision succeeds with rcpd exit code");
                assert_eq!(code, rcpd_code);

                let stopped = std::fs::read_to_string(&graph_stopped).expect("graph trapped INT");
                assert_eq!(stopped.trim(), "stopped-by-sigint");

                let graph_pid: i32 = std::fs::read_to_string(&graph_pid_file)
                    .expect("graph pid")
                    .trim()
                    .parse()
                    .expect("parse pid");
                assert!(
                    !pid_alive(graph_pid),
                    "graph pid {graph_pid} must be reaped"
                );
                assert!(
                    pid_alive(bystander_pid),
                    "unrelated bystander pid {bystander_pid} must not be stopped"
                );

                let order = std::fs::read_to_string(&order_log).expect("order log");
                let lines: Vec<&str> = order.lines().collect();
                assert_eq!(lines.len(), 2, "{lines:?}");
                let canonical_ws = std::fs::canonicalize(&ws).expect("canonical ws");
                assert_eq!(lines[0], format!("graph:2:{}", canonical_ws.display()));
                assert_eq!(
                    lines[1],
                    format!("rcpd:2:--manifest {}", ws.join("rcp.yaml").display())
                );
            }
        }

        #[test]
        fn rcpd_exit_kills_graph_when_graph_ignores_sigint() {
            let dir = tempfile::tempdir().expect("tempdir");
            let ws = dir.path().join("ws");
            std::fs::create_dir_all(&ws).expect("ws");
            let graph_pid_file = dir.path().join("graph.pid");
            let graph_bin = dir.path().join("stubborn_graph.sh");
            let rcpd_bin = dir.path().join("quick_rcpd.sh");

            install_script(
                &graph_bin,
                &format!(
                    "#!/bin/sh\n\
                     trap '' INT\n\
                     echo $$ > '{pid}'\n\
                     while true; do sleep 0.05; done\n",
                    pid = graph_pid_file.display(),
                ),
            );
            install_script(
                &rcpd_bin,
                &format!(
                    "#!/bin/sh\n\
                     i=0\n\
                     while [ ! -s '{pid}' ] && [ \"$i\" -lt 200 ]; do sleep 0.01; i=$((i+1)); done\n\
                     exit 0\n",
                    pid = graph_pid_file.display(),
                ),
            );

            let plan = base_plan(&ws, &graph_bin, &rcpd_bin);
            let started = Instant::now();
            let code = supervise_sim_workspace_with_grace(
                &plan,
                Arc::new(AtomicBool::new(true)),
                Duration::from_millis(150),
                Duration::from_secs(2),
            )
            .expect("SIGKILL backstop reaps stubborn graph");
            assert_eq!(code, 0);
            assert!(
                started.elapsed() < Duration::from_secs(3),
                "backstop must bound shutdown"
            );
            let graph_pid: i32 = std::fs::read_to_string(&graph_pid_file)
                .expect("graph pid")
                .trim()
                .parse()
                .expect("parse pid");
            assert!(
                !pid_alive(graph_pid),
                "stubborn graph pid {graph_pid} must be killed and reaped"
            );
        }

        #[test]
        fn graph_exit_first_stops_rcpd_and_returns_one_line_error() {
            for graph_exit_code in [0i32, 3i32] {
                let dir = tempfile::tempdir().expect("tempdir");
                let ws = dir.path().join("ws");
                std::fs::create_dir_all(&ws).expect("ws");
                let rcpd_ready = dir.path().join("rcpd.ready");
                let rcpd_stopped = dir.path().join("rcpd.stopped");
                let rcpd_pid_file = dir.path().join("rcpd.pid");
                let graph_bin = dir.path().join("exiting_graph.sh");
                let rcpd_bin = dir.path().join("long_rcpd.sh");

                install_script(
                    &graph_bin,
                    &format!(
                        "#!/bin/sh\n\
                         i=0\n\
                         while [ ! -s '{ready}' ] && [ \"$i\" -lt 200 ]; do sleep 0.01; i=$((i+1)); done\n\
                         exit {graph_exit_code}\n",
                        ready = rcpd_ready.display(),
                    ),
                );
                install_script(
                    &rcpd_bin,
                    &format!(
                        "#!/bin/sh\n\
                         trap 'echo stopped-by-sigint > \"{stopped}\"; exit 0' INT\n\
                         echo $$ > '{pid}'\n\
                         echo ready > '{ready}'\n\
                         while true; do sleep 0.05; done\n",
                        pid = rcpd_pid_file.display(),
                        stopped = rcpd_stopped.display(),
                        ready = rcpd_ready.display(),
                    ),
                );

                let plan = base_plan(&ws, &graph_bin, &rcpd_bin);
                let err = supervise_sim_workspace_with_grace(
                    &plan,
                    Arc::new(AtomicBool::new(true)),
                    Duration::from_secs(3),
                    Duration::from_secs(3),
                )
                .expect_err("graph exit before rcpd must fail")
                .to_string();
                assert_eq!(
                    err,
                    format!(
                        "workspace graph exited before cerulion-rcpd (exit status {graph_exit_code}); stopped cerulion-rcpd"
                    )
                );
                assert!(!err.contains('\n'));
                assert_eq!(
                    std::fs::read_to_string(&rcpd_stopped)
                        .expect("rcpd trapped INT")
                        .trim(),
                    "stopped-by-sigint"
                );
                let rcpd_pid: i32 = std::fs::read_to_string(&rcpd_pid_file)
                    .expect("rcpd pid")
                    .trim()
                    .parse()
                    .expect("parse pid");
                assert!(!pid_alive(rcpd_pid), "rcpd pid {rcpd_pid} must be reaped");
            }
        }

        #[test]
        fn graph_exit_kills_rcpd_when_rcpd_ignores_sigint() {
            let dir = tempfile::tempdir().expect("tempdir");
            let ws = dir.path().join("ws");
            std::fs::create_dir_all(&ws).expect("ws");
            let rcpd_ready = dir.path().join("rcpd.ready");
            let rcpd_pid_file = dir.path().join("rcpd.pid");
            let graph_bin = dir.path().join("exiting_graph_backstop.sh");
            let rcpd_bin = dir.path().join("stubborn_rcpd.sh");

            install_script(
                &graph_bin,
                &format!(
                    "#!/bin/sh\n\
                     i=0\n\
                     while [ ! -s '{ready}' ] && [ \"$i\" -lt 200 ]; do sleep 0.01; i=$((i+1)); done\n\
                     exit 1\n",
                    ready = rcpd_ready.display(),
                ),
            );
            install_script(
                &rcpd_bin,
                &format!(
                    "#!/bin/sh\n\
                     trap '' INT\n\
                     echo $$ > '{pid}'\n\
                     echo ready > '{ready}'\n\
                     while true; do sleep 0.05; done\n",
                    pid = rcpd_pid_file.display(),
                    ready = rcpd_ready.display(),
                ),
            );

            let plan = base_plan(&ws, &graph_bin, &rcpd_bin);
            let started = Instant::now();
            let err = supervise_sim_workspace_with_grace(
                &plan,
                Arc::new(AtomicBool::new(true)),
                Duration::from_secs(2),
                Duration::from_millis(150),
            )
            .expect_err("graph exit before stubborn rcpd must fail")
            .to_string();
            assert_eq!(
                err,
                "workspace graph exited before cerulion-rcpd (exit status 1); stopped cerulion-rcpd"
            );
            assert!(
                started.elapsed() < Duration::from_secs(3),
                "backstop must bound rcpd shutdown"
            );
            let rcpd_pid: i32 = std::fs::read_to_string(&rcpd_pid_file)
                .expect("rcpd pid")
                .trim()
                .parse()
                .expect("parse pid");
            assert!(
                !pid_alive(rcpd_pid),
                "stubborn rcpd pid {rcpd_pid} must be killed and reaped"
            );
        }

        #[test]
        fn parent_shutdown_signal_stops_both_children_gracefully() {
            let dir = tempfile::tempdir().expect("tempdir");
            let ws = dir.path().join("ws");
            std::fs::create_dir_all(&ws).expect("ws");
            let graph_ready = dir.path().join("graph.ready");
            let rcpd_ready = dir.path().join("rcpd.ready");
            let graph_stopped = dir.path().join("graph.stopped");
            let rcpd_stopped = dir.path().join("rcpd.stopped");
            let graph_bin = dir.path().join("graph_wait.sh");
            let rcpd_bin = dir.path().join("rcpd_wait.sh");

            install_script(
                &graph_bin,
                &format!(
                    "#!/bin/sh\n\
                     trap 'echo graph-int > \"{stopped}\"; exit 0' INT\n\
                     echo $$ > '{ready}'\n\
                     while true; do sleep 0.05; done\n",
                    stopped = graph_stopped.display(),
                    ready = graph_ready.display(),
                ),
            );
            install_script(
                &rcpd_bin,
                &format!(
                    "#!/bin/sh\n\
                     trap 'echo rcpd-int > \"{stopped}\"; exit 0' INT\n\
                     echo $$ > '{ready}'\n\
                     while true; do sleep 0.05; done\n",
                    stopped = rcpd_stopped.display(),
                    ready = rcpd_ready.display(),
                ),
            );

            let plan = base_plan(&ws, &graph_bin, &rcpd_bin);
            let running = Arc::new(AtomicBool::new(true));
            let trigger = Arc::clone(&running);
            let g_ready = graph_ready.clone();
            let r_ready = rcpd_ready.clone();
            let handle = std::thread::spawn(move || {
                wait_for_file(&g_ready, Duration::from_secs(5));
                wait_for_file(&r_ready, Duration::from_secs(5));
                trigger.store(false, Ordering::SeqCst);
            });

            let code = supervise_sim_workspace_with_grace(
                &plan,
                running,
                Duration::from_secs(3),
                Duration::from_secs(3),
            )
            .expect("graceful shutdown returns rcpd exit code");
            handle.join().expect("trigger thread");
            assert_eq!(code, 0);
            assert_eq!(
                std::fs::read_to_string(&rcpd_stopped)
                    .expect("rcpd stopped")
                    .trim(),
                "rcpd-int"
            );
            assert_eq!(
                std::fs::read_to_string(&graph_stopped)
                    .expect("graph stopped")
                    .trim(),
                "graph-int"
            );
        }

        #[test]
        fn rcpd_spawn_failure_stops_already_started_graph_child() {
            let dir = tempfile::tempdir().expect("tempdir");
            let ws = dir.path().join("ws");
            std::fs::create_dir_all(&ws).expect("ws");
            let graph_pid_file = dir.path().join("graph.pid");
            let graph_bin = dir.path().join("graph_leak_check.sh");
            let missing_rcpd = dir.path().join("does-not-exist-rcpd");

            install_script(
                &graph_bin,
                &format!(
                    "#!/bin/sh\n\
                     trap 'exit 0' INT\n\
                     echo $$ > '{pid}'\n\
                     while true; do sleep 0.05; done\n",
                    pid = graph_pid_file.display(),
                ),
            );

            let plan = base_plan(&ws, &graph_bin, &missing_rcpd);
            let err = supervise_sim_workspace_with_grace(
                &plan,
                Arc::new(AtomicBool::new(true)),
                Duration::from_secs(2),
                Duration::from_secs(2),
            )
            .expect_err("missing rcpd binary must error at spawn")
            .to_string();
            assert!(err.contains("cargo build -p cerulion_rcpd"), "{err}");
            assert!(!err.contains('\n'));
            if let Ok(pid_text) = std::fs::read_to_string(&graph_pid_file) {
                if let Ok(pid) = pid_text.trim().parse::<i32>() {
                    assert!(!pid_alive(pid), "graph pid {pid} must not leak");
                }
            }
        }
    }
}
