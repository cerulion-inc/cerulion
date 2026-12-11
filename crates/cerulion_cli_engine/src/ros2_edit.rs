use std::fs::{self, DirBuilder, File};
use std::io;
use std::os::unix::fs::{DirBuilderExt, MetadataExt};
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicI32, AtomicU64, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::Deserialize;

use crate::graph_cmd::{ChildGuard, ChildPoll};

const POLL: Duration = Duration::from_millis(15);
const GRACE: Duration = Duration::from_secs(5);
const EDIT_STATUS_ENV: &str = "CERULION_RMW_EDIT_STATUS_FILE";
const SIGNALS: [libc::c_int; 4] = [libc::SIGINT, libc::SIGTERM, libc::SIGHUP, libc::SIGQUIT];
static SIGNAL: AtomicI32 = AtomicI32::new(0);
static NEXT_STATUS: AtomicU64 = AtomicU64::new(0);

struct PrivateStatus {
    dir: PathBuf,
    path: PathBuf,
}

impl PrivateStatus {
    fn new() -> io::Result<Self> {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        let mut builder = DirBuilder::new();
        builder.mode(0o700);
        for _ in 0..64 {
            let seq = NEXT_STATUS.fetch_add(1, Ordering::Relaxed);
            let nanos = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(0, |d| d.as_nanos());
            let dir = base.join(format!("cerulion-ros2-edit-{pid}-{nanos:x}-{seq}"));
            match builder.create(&dir) {
                Ok(()) => {
                    let path = dir.join("status.json");
                    return Ok(Self { dir, path });
                }
                Err(err) if err.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(err) => return Err(err),
            }
        }
        Err(io::Error::new(
            io::ErrorKind::AlreadyExists,
            "could not allocate a private status directory for ROS 2 edit replay",
        ))
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for PrivateStatus {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

extern "C" fn on_signal(signal: libc::c_int) {
    let _ = SIGNAL.compare_exchange(0, signal, Ordering::Relaxed, Ordering::Relaxed);
}

struct Signals {
    previous: Vec<(libc::c_int, libc::sigaction)>,
    mask: Option<libc::sigset_t>,
}

impl Signals {
    fn install() -> io::Result<Self> {
        SIGNAL.store(0, Ordering::Relaxed);
        let mut reset = Self {
            previous: Vec::new(),
            mask: None,
        };
        // SAFETY: `action`, `old`, and `set` are properly initialized POSIX structs
        // and `on_signal` is an async-signal-safe handler writing only to an atomic.
        unsafe {
            let mut action: libc::sigaction = std::mem::zeroed();
            action.sa_sigaction = on_signal as *const () as libc::sighandler_t;
            libc::sigemptyset(&mut action.sa_mask);
            let mut set = std::mem::zeroed();
            libc::sigemptyset(&mut set);
            for signal in SIGNALS {
                let mut current = std::mem::zeroed();
                if libc::sigaction(signal, std::ptr::null(), &mut current) != 0 {
                    return Err(io::Error::last_os_error());
                }
                if current.sa_sigaction == libc::SIG_IGN {
                    continue;
                }
                let mut old = std::mem::zeroed();
                if libc::sigaction(signal, &action, &mut old) != 0 {
                    return Err(io::Error::last_os_error());
                }
                reset.previous.push((signal, old));
                libc::sigaddset(&mut set, signal);
            }
            let mut old = std::mem::zeroed();
            let err = libc::pthread_sigmask(libc::SIG_UNBLOCK, &set, &mut old);
            if err != 0 {
                return Err(io::Error::from_raw_os_error(err));
            }
            reset.mask = Some(old);
        }
        Ok(reset)
    }
}

impl Drop for Signals {
    fn drop(&mut self) {
        // SAFETY: restores the signal mask and actions previously captured by `install`.
        unsafe {
            if let Some(mask) = &self.mask {
                libc::pthread_sigmask(libc::SIG_SETMASK, mask, std::ptr::null_mut());
            }
            for (signal, old) in &self.previous {
                libc::sigaction(*signal, old, std::ptr::null_mut());
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Revision {
    device: u64,
    inode: u64,
    modified: (i64, i64),
}

impl Revision {
    fn at(path: &Path) -> Option<Self> {
        let meta = fs::metadata(path).ok()?;
        Some(Self {
            device: meta.dev(),
            inode: meta.ino(),
            modified: (meta.mtime(), meta.mtime_nsec()),
        })
    }
}

#[derive(Clone, Copy, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
enum Status {
    Running,
    Complete,
    Stopped,
    Refused,
    CaptureFailed,
}

#[derive(Deserialize)]
struct ReportStatus {
    status: Status,
}

struct ReportWatch<'a> {
    path: Option<&'a Path>,
    seen: Option<Revision>,
    terminal: Option<Status>,
}

impl<'a> ReportWatch<'a> {
    fn new(path: Option<&'a Path>) -> Self {
        Self {
            path,
            seen: path.and_then(Revision::at),
            terminal: None,
        }
    }

    fn observe(&mut self) {
        let Some(path) = self.path else {
            return;
        };
        let revision = Revision::at(path);
        if revision.is_some() && revision != self.seen {
            self.seen = revision;
            if let Some(report) = File::open(path)
                .ok()
                .and_then(|f| serde_json::from_reader::<_, ReportStatus>(f).ok())
            {
                if report.status != Status::Running {
                    self.terminal = Some(report.status);
                }
            }
        }
    }
}

pub(super) fn supervise(mut command: Command, watch_status: bool) -> io::Result<i32> {
    let _signals = Signals::install()?;
    let private_status = if watch_status {
        Some(PrivateStatus::new()?)
    } else {
        None
    };
    if let Some(status) = &private_status {
        command.env(EDIT_STATUS_ENV, status.path());
    } else {
        command.env_remove(EDIT_STATUS_ENV);
    }
    let mut report = ReportWatch::new(private_status.as_ref().map(PrivateStatus::path));
    command.process_group(0);
    crate::child_signals::make_sigint_deliverable(&mut command);
    let child = command.spawn()?;
    let pgid = child.id() as libc::pid_t;
    let mut child = ChildGuard::new_group_leader(child, "ros2 edit replay".into());
    let mut shutdown = None;
    let mut forwarded = false;
    loop {
        report.observe();
        match child.try_status_reaping_group() {
            ChildPoll::Exited(status) => {
                report.observe();
                let code = status
                    .code()
                    .unwrap_or_else(|| status.signal().map_or(1, |s| 128 + s));
                return Ok(match report.terminal {
                    Some(Status::Complete) => 0,
                    Some(Status::Refused | Status::CaptureFailed) if code == 0 => 1,
                    _ => code,
                });
            }
            ChildPoll::Lost => {
                return Err(io::Error::other("could not wait for the ROS 2 edit replay"))
            }
            ChildPoll::Running => {}
        }
        let signal = SIGNAL.load(Ordering::Relaxed);
        if signal != 0 && !forwarded {
            // SAFETY: `-pgid` targets the owned child process group created above.
            if unsafe { libc::kill(-pgid, signal) } != 0 {
                let error = io::Error::last_os_error();
                if error.raw_os_error() != Some(libc::ESRCH) {
                    tracing::warn!(error = %error, "could not signal the ROS 2 edit replay group");
                }
            }
            forwarded = true;
        }
        if forwarded || report.terminal.is_some() {
            let deadline = *shutdown.get_or_insert_with(|| Instant::now() + GRACE);
            if Instant::now() >= deadline {
                child.kill_group_and_reap();
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "the ROS 2 edit replay did not shut down",
                ));
            }
        }
        std::thread::sleep(POLL);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    #[test]
    fn private_status_creates_owner_only_dir_and_removes_it_on_drop() {
        let status = PrivateStatus::new().expect("create private status directory");
        let dir = status
            .path()
            .parent()
            .expect("status path lives inside private directory")
            .to_path_buf();
        assert_eq!(dir, status.dir);
        let mode = fs::metadata(&dir)
            .expect("stat private status directory")
            .permissions()
            .mode();
        assert_eq!(mode & 0o777, 0o700, "private status dir must be owner-only");
        fs::write(status.path(), b"{\"status\":\"complete\"}").expect("write status file");
        assert!(status.path().exists());
        drop(status);
        assert!(
            !dir.exists(),
            "dropping PrivateStatus must remove its private directory and contents"
        );
    }
}
