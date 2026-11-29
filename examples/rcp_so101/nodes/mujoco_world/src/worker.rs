//! Starting and stopping the MuJoCo worker process.
//!
//! The worker is a child process, never a thread of this node: MuJoCo, its
//! renderer and the viewer live in Python, and the node only moves bytes. The
//! two talk over one Unix socket pair: the worker's end is its stdin and
//! stdout (it moves the protocol off fd 1 before it imports anything), and the
//! node's end is non-blocking and handed to the runtime as the node's wake fd.

use std::io;
use std::os::fd::OwnedFd;
use std::os::unix::net::UnixStream;
use std::os::unix::process::CommandExt;
use std::path::Path;
use std::process::{Child, Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};

/// The worker script, relative to the workspace root.
pub const WORKER_SCRIPT: &str = "nodes/mujoco_world/worker/world.py";

/// The environment variable that names another Python interpreter.
pub const PYTHON_ENV: &str = "MUJOCO_WORLD_PYTHON";

/// The dynamic loader's fallback search path on macOS.
pub const LIBRARY_PATH_ENV: &str = "DYLD_FALLBACK_LIBRARY_PATH";

/// What macOS searches when the fallback path is unset.
const DEFAULT_LIBRARY_PATH: &str = "/usr/local/lib:/usr/lib";

/// The interpreter `uv sync --project sim` makes, relative to the workspace
/// root. On macOS the viewer needs MuJoCo's `mjpython` launcher.
pub fn default_python() -> &'static str {
    if cfg!(target_os = "macos") {
        "sim/.venv/bin/mjpython"
    } else {
        "sim/.venv/bin/python"
    }
}

/// What the worker is started with. Paths are relative to the workspace root,
/// which is the working directory of every `cerulion graph run` process.
pub struct WorkerArgs<'a> {
    /// The Python interpreter.
    pub python: &'a str,
    /// The MJCF scene.
    pub scene: &'a str,
    /// The robot URDF whose joint names the World publishes.
    pub urdf: &'a str,
    /// The MJCF camera behind the `front` output.
    pub front_camera: &'a str,
    /// The MJCF camera behind the `wrist` output.
    pub wrist_camera: &'a str,
    /// Run without the viewer window.
    pub headless: bool,
    /// The fallback library path of the environment the run started in.
    pub library_path: &'a str,
}

/// The fallback library path `mjpython` needs to find `libpython`.
///
/// `mjpython` loads the interpreter its virtual environment links to, and a
/// `uv` environment links to a standalone Python whose library sits in that
/// Python's own `lib` folder, which the loader does not search. So on macOS the
/// worker gets that folder in front of the inherited path. `None` when the
/// interpreter's folder has no `python3` link to follow.
fn mjpython_library_path(python: &Path, inherited: &str) -> Option<String> {
    let real = std::fs::canonicalize(python.parent()?.join("python3")).ok()?;
    let lib = real.parent()?.parent()?.join("lib");
    if !lib.is_dir() {
        return None;
    }
    let rest = if inherited.is_empty() {
        DEFAULT_LIBRARY_PATH
    } else {
        inherited
    };
    Some(format!("{}:{rest}", lib.display()))
}

/// Start the worker and return it with the node's end of the socket.
pub fn spawn(args: &WorkerArgs<'_>) -> io::Result<(Child, UnixStream)> {
    for (what, path) in [
        ("the Python interpreter", args.python),
        ("the worker script", WORKER_SCRIPT),
        ("the scene", args.scene),
        ("the robot URDF", args.urdf),
    ] {
        if !Path::new(path).exists() {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("{what} `{path}` does not exist"),
            ));
        }
    }
    let (ours, theirs) = UnixStream::pair()?;
    ours.set_nonblocking(true)?;
    let child_in: OwnedFd = theirs.try_clone()?.into();
    let child_out: OwnedFd = theirs.into();
    let mut cmd = Command::new(args.python);
    cmd.arg("-I")
        .arg(WORKER_SCRIPT)
        .arg("--scene")
        .arg(args.scene)
        .arg("--urdf")
        .arg(args.urdf)
        .arg("--front-camera")
        .arg(args.front_camera)
        .arg("--wrist-camera")
        .arg(args.wrist_camera);
    if args.headless {
        cmd.arg("--headless");
    }
    if cfg!(target_os = "macos") {
        if let Some(path) = mjpython_library_path(Path::new(args.python), args.library_path) {
            cmd.env(LIBRARY_PATH_ENV, path);
        }
    }
    // Its own process group: Ctrl+C on `cerulion graph run` stops the graph,
    // and the graph stops the worker by closing the socket. A worker that got
    // the signal too would die first and look like a crash.
    cmd.process_group(0)
        .stdin(Stdio::from(child_in))
        .stdout(Stdio::from(child_out))
        .stderr(Stdio::inherit());
    let child = cmd.spawn()?;
    Ok((child, ours))
}

/// Close the socket and wait for the worker to exit.
///
/// The worker exits when it reads end of file. One that has not exited after
/// `grace` is killed. This runs at teardown only, never on the tick path.
pub fn stop(mut child: Child, sock: UnixStream, grace: Duration) -> io::Result<StopOutcome> {
    drop(sock);
    let deadline = Instant::now() + grace;
    loop {
        if let Some(status) = child.try_wait()? {
            return Ok(StopOutcome::Exited(status));
        }
        if Instant::now() >= deadline {
            child.kill()?;
            return Ok(StopOutcome::Killed(child.wait()?));
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// How the worker ended.
#[derive(Debug)]
pub enum StopOutcome {
    /// It exited on its own after the socket closed.
    Exited(ExitStatus),
    /// It did not exit within the grace time and was killed.
    Killed(ExitStatus),
}
