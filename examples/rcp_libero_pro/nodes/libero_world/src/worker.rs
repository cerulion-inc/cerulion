//! A Unix socket pair carries frames and wakes the node. The worker moves the
//! protocol off stdout before importing the simulator.

use std::io;
use std::os::fd::OwnedFd;
use std::os::unix::net::UnixStream;
use std::os::unix::process::CommandExt;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

use cerulion_core::prelude::tracing;

const WORKER_SCRIPT: &str = "nodes/libero_world/worker/world.py";
pub const PYTHON_ENV: &str = "LIBERO_WORLD_PYTHON";
pub const DEPTH_ENV: &str = "CERULION_LIBERO_DEPTH";

pub fn depth_enabled(setting: &str, default: bool) -> bool {
    match setting {
        "1" | "true" => true,
        "0" | "false" => false,
        "" => default,
        other => {
            tracing::warn!(
                node_id = super::NODE,
                value = other,
                default,
                "unrecognized CERULION_LIBERO_DEPTH value; using graph default"
            );
            default
        }
    }
}

pub fn command(python: &str, args: &[(&str, &str)], depth: bool, gl: &str) -> Command {
    let mut cmd = Command::new(python);
    cmd.args(["-B", "-I", WORKER_SCRIPT]);
    for (flag, value) in args {
        cmd.arg(flag).arg(value);
    }
    cmd.env("PYTHONDONTWRITEBYTECODE", "1")
        .env(DEPTH_ENV, if depth { "1" } else { "0" });
    if depth {
        cmd.arg("--depth");
    }
    if cfg!(target_os = "linux") && !gl.is_empty() {
        cmd.env("MUJOCO_GL", gl);
    }
    // Ctrl+C stops the graph, which closes the socket and lets the worker exit.
    cmd.process_group(0);
    cmd
}

pub fn spawn(mut cmd: Command) -> io::Result<(Child, UnixStream)> {
    let (ours, theirs) = UnixStream::pair()?;
    ours.set_nonblocking(true)?;
    cmd.stdin(Stdio::from(OwnedFd::from(theirs.try_clone()?)))
        .stdout(Stdio::from(OwnedFd::from(theirs)))
        .stderr(Stdio::inherit());
    Ok((cmd.spawn()?, ours))
}

/// Wait for the worker after closing its socket; kill it if teardown stalls.
pub fn stop(mut child: Child, grace: Duration) -> io::Result<()> {
    let pid = child.id();
    let deadline = Instant::now() + grace;
    loop {
        if let Some(status) = child.try_wait()? {
            tracing::info!(node_id = super::NODE, pid, %status, "LIBERO worker exited");
            return Ok(());
        }
        if Instant::now() >= deadline {
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    child.kill()?;
    let status = child.wait()?;
    tracing::warn!(
        node_id = super::NODE,
        pid,
        %status,
        "LIBERO worker did not exit after its socket closed and was killed"
    );
    Ok(())
}
