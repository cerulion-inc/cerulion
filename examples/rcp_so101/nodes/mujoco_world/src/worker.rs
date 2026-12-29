//! Starting and stopping the MuJoCo worker process.
//!
//! MuJoCo, its renderer and the viewer live in a Python child process; the
//! node only moves bytes. They talk over one Unix socket pair: the worker's end
//! is its stdin and stdout (it moves the protocol off fd 1 before it imports
//! anything), and the node's end is non-blocking and is the node's wake fd.

use std::io;
use std::os::fd::OwnedFd;
use std::os::unix::net::UnixStream;
use std::os::unix::process::CommandExt;
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

use cerulion_core::prelude::tracing;

/// The worker script, relative to the workspace root, which is the working
/// directory of every `cerulion graph run` process.
const WORKER_SCRIPT: &str = "nodes/mujoco_world/worker/world.py";

/// The environment variable that names another Python interpreter.
pub const PYTHON_ENV: &str = "MUJOCO_WORLD_PYTHON";

/// The dynamic loader's fallback search path on macOS.
pub const LIBRARY_PATH_ENV: &str = "DYLD_FALLBACK_LIBRARY_PATH";

/// The interpreter `uv sync --project sim` makes. On macOS the viewer needs
/// MuJoCo's `mjpython` launcher.
pub fn default_python() -> &'static str {
    if cfg!(target_os = "macos") {
        "sim/.venv/bin/mjpython"
    } else {
        "sim/.venv/bin/python"
    }
}

/// The fallback library path `mjpython` needs to find `libpython`.
///
/// A `uv` environment links to a standalone Python whose library sits in that
/// Python's own `lib` folder, which the loader does not search, so the worker
/// gets that folder in front of the inherited path (or macOS's default).
/// `None` when the interpreter's folder has no `python3` link to follow.
fn mjpython_library_path(python: &Path, inherited: &str) -> Option<String> {
    let real = std::fs::canonicalize(python.parent()?.join("python3")).ok()?;
    let lib = real.parent()?.parent()?.join("lib");
    let rest = if inherited.is_empty() {
        "/usr/local/lib:/usr/lib"
    } else {
        inherited
    };
    lib.is_dir().then(|| format!("{}:{rest}", lib.display()))
}

/// The worker's command line: `args` are flag, value pairs. `-B`: the worker
/// writes no bytecode, so a run leaves the node's folder byte for byte as
/// shipped. `-I`: no user site packages and no environment `PYTHON*` settings.
pub fn command(python: &str, args: &[(&str, &str)], headless: bool, library_path: &str) -> Command {
    let mut cmd = Command::new(python);
    cmd.args(["-B", "-I", WORKER_SCRIPT]);
    for (flag, value) in args {
        cmd.arg(flag).arg(value);
    }
    if headless {
        cmd.arg("--headless");
    }
    if cfg!(target_os = "macos") {
        if let Some(path) = mjpython_library_path(Path::new(python), library_path) {
            cmd.env(LIBRARY_PATH_ENV, path);
        }
    }
    // Its own process group: Ctrl+C on `cerulion graph run` stops the graph,
    // and the graph stops the worker by closing the socket. A worker that got
    // the signal too would die first and look like a crash.
    cmd.process_group(0);
    cmd
}

/// Start `cmd` with one end of a new socket pair as its stdin and stdout;
/// return it with the node's end.
pub fn spawn(mut cmd: Command) -> io::Result<(Child, UnixStream)> {
    let (ours, theirs) = UnixStream::pair()?;
    ours.set_nonblocking(true)?;
    let child_in: OwnedFd = theirs.try_clone()?.into();
    cmd.stdin(Stdio::from(child_in))
        .stdout(Stdio::from(OwnedFd::from(theirs)))
        .stderr(Stdio::inherit());
    Ok((cmd.spawn()?, ours))
}

/// The error for a worker that did not exit successfully.
fn exit_error(pid: u32, status: std::process::ExitStatus, killed: bool) -> io::Error {
    let how = if killed {
        "did not exit after its socket closed, was killed and ended with"
    } else {
        "exited with"
    };
    io::Error::other(format!("MuJoCo worker (pid {pid}) {how} {status}"))
}

/// Wait for the worker to exit after its socket closed; kill it after
/// `grace`. Runs at teardown only, never on the tick path. A worker that
/// exits with a nonzero status or a signal, or that has to be killed, is an
/// error, so `shutdown()` does not report a crashed worker as a clean stop.
pub fn stop(mut child: Child, grace: Duration) -> io::Result<()> {
    let pid = child.id();
    let deadline = Instant::now() + grace;
    while Instant::now() < deadline {
        if let Some(status) = child.try_wait()? {
            tracing::info!(node_id = "mujoco_world", pid, %status, "MuJoCo worker exited");
            return if status.success() {
                Ok(())
            } else {
                Err(exit_error(pid, status, false))
            };
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    child.kill()?;
    let status = child.wait()?;
    tracing::warn!(
        node_id = "mujoco_world",
        pid,
        %status,
        "MuJoCo worker did not exit after its socket closed and was killed"
    );
    Err(exit_error(pid, status, true))
}
