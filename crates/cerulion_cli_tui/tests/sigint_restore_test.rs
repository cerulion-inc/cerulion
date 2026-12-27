// SPDX-License-Identifier: AGPL-3.0-only
//! PTY-based regression tests verifying that `cerulion_cli_tui::run()` restores
//! terminal state (raw mode disabled, alternate screen left, mouse capture
//! disabled, cursor shown) and exits cleanly on external SIGINT/SIGTERM as well
//! as on `q` and Ctrl-C keypresses.

#![cfg(unix)]

use std::process::Command;

const CHILD_ENV: &str = "CERULION_TUI_PTY_CHILD";

const PTY_DRIVER: &str = r#"
import fcntl, os, pty, select, signal, struct, subprocess, sys, termios, time

exe = sys.argv[1]
mode = sys.argv[2]

def read_available(fd, timeout=0.2):
    out = bytearray()
    deadline = time.monotonic() + timeout
    while True:
        rem = deadline - time.monotonic()
        if rem <= 0:
            break
        r, _, _ = select.select([fd], [], [], rem)
        if not r:
            break
        try:
            chunk = os.read(fd, 65536)
            if not chunk:
                break
            out.extend(chunk)
        except OSError:
            break
    return bytes(out)

def tty_flags(fd):
    lflag = termios.tcgetattr(fd)[3]
    return {
        "ICANON": bool(lflag & termios.ICANON),
        "ECHO": bool(lflag & termios.ECHO),
        "ISIG": bool(lflag & termios.ISIG),
    }

master, slave = pty.openpty()
fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 24, 80, 0, 0))

env = os.environ.copy()
env["CERULION_TUI_PTY_CHILD"] = mode
env.setdefault("TERM", "xterm-256color")

child_test = "pty_child_occupied_handler" if mode == "occupied" else "pty_child_run_tui"

proc = subprocess.Popen(
    [exe, "--exact", child_test, "--nocapture"],
    stdin=slave,
    stdout=slave,
    stderr=slave,
    env=env,
    close_fds=True,
)

if mode == "occupied":
    out = bytearray()
    exit_deadline = time.monotonic() + 10.0
    while proc.poll() is None and time.monotonic() < exit_deadline:
        out.extend(read_available(master, 0.1))
    out.extend(read_available(master, 0.2))
    if proc.poll() is None:
        proc.kill()
        proc.wait()
        os.close(master)
        os.close(slave)
        sys.stderr.write("mode=occupied: child did not exit within timeout\n")
        sys.exit(4)
    rc = proc.returncode
    after = tty_flags(slave)
    os.close(master)
    os.close(slave)
    raw = bytes(out)
    checks = {
        "returncode_is_0": rc == 0,
        "icanon_stayed_on": after["ICANON"],
        "echo_stayed_on": after["ECHO"],
        "never_entered_altscreen": b"\x1b[?1049h" not in raw,
    }
    failed = [k for k, ok in checks.items() if not ok]
    if failed:
        sys.stderr.write(
            f"mode=occupied: failed checks {failed}; returncode={rc}, after={after}\n"
        )
        sys.exit(1)
    sys.exit(0)

out = bytearray()
deadline = time.monotonic() + 10.0
entered = False
while time.monotonic() < deadline:
    out.extend(read_available(master, 0.1))
    flags = tty_flags(slave)
    if b"\x1b[?1049h" in out and not flags["ICANON"] and not flags["ECHO"]:
        entered = True
        break

if not entered:
    proc.kill()
    proc.wait()
    flags = tty_flags(slave)
    os.close(master)
    os.close(slave)
    sys.stderr.write(f"mode={mode}: TUI never entered raw+altscreen; flags={flags}\n")
    sys.exit(2)

if mode == "sigint_stalled":
    # Stop draining master and alternate window sizes with Tab keypresses so
    # full ratatui redraws fill the PTY output buffer and block terminal.draw
    # on stdout write.
    for i in range(60):
        cols = 120 if i % 2 == 0 else 80
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 40, cols, 0, 0))
        os.write(master, b"\t")
        time.sleep(0.01)
    os.kill(proc.pid, signal.SIGINT)
    exit_deadline = time.monotonic() + 10.0
    while proc.poll() is None and time.monotonic() < exit_deadline:
        time.sleep(0.05)
    if proc.poll() is None:
        proc.kill()
        proc.wait()
        os.close(master)
        os.close(slave)
        sys.stderr.write("mode=sigint_stalled: TUI did not exit within timeout\n")
        sys.exit(4)
    rc = proc.returncode
    after = tty_flags(slave)
    os.close(master)
    os.close(slave)
    checks = {
        "returncode_is_0": rc == 0,
        "icanon_restored": after["ICANON"],
        "echo_restored": after["ECHO"],
    }
    failed = [k for k, ok in checks.items() if not ok]
    if failed:
        sys.stderr.write(
            f"mode=sigint_stalled: failed checks {failed}; returncode={rc}, after={after}\n"
        )
        sys.exit(1)
    sys.exit(0)

if mode == "sigint":
    os.kill(proc.pid, signal.SIGINT)
elif mode == "sigterm":
    os.kill(proc.pid, signal.SIGTERM)
elif mode == "key_q":
    os.write(master, b"q")
elif mode == "key_ctrl_c":
    os.write(master, b"\x03")
else:
    proc.kill()
    proc.wait()
    sys.exit(3)

exit_deadline = time.monotonic() + 10.0
while proc.poll() is None and time.monotonic() < exit_deadline:
    out.extend(read_available(master, 0.1))
out.extend(read_available(master, 0.2))

if proc.poll() is None:
    proc.kill()
    proc.wait()
    os.close(master)
    os.close(slave)
    sys.stderr.write(f"mode={mode}: TUI did not exit within timeout\n")
    sys.exit(4)

rc = proc.returncode
after = tty_flags(slave)
os.close(master)
os.close(slave)

raw = bytes(out)
checks = {
    "returncode_is_0": rc == 0,
    "icanon_restored": after["ICANON"],
    "echo_restored": after["ECHO"],
    "left_altscreen": b"\x1b[?1049l" in raw,
    "disabled_mouse": b"\x1b[?1000l" in raw,
    "showed_cursor": b"\x1b[?25h" in raw,
}
failed = [k for k, ok in checks.items() if not ok]
if failed:
    sys.stderr.write(
        f"mode={mode}: failed checks {failed}; returncode={rc}, after={after}\n"
    )
    sys.exit(1)
"#;

fn run_pty_case(mode: &str) {
    let exe = std::env::current_exe().expect("current test executable path");
    let output = Command::new("python3")
        .arg("-c")
        .arg(PTY_DRIVER)
        .arg(&exe)
        .arg(mode)
        .output()
        .expect("spawn python3 PTY driver");

    assert!(
        output.status.success(),
        "PTY case `{mode}` failed (status={:?}):\nstdout:\n{}\nstderr:\n{}",
        output.status,
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
}

#[test]
fn pty_child_run_tui() {
    if std::env::var_os(CHILD_ENV).is_none() {
        return;
    }
    cerulion_cli_tui::run().expect("TUI exited with error");
}

#[test]
fn pty_child_occupied_handler() {
    if std::env::var_os(CHILD_ENV).as_deref() != Some(std::ffi::OsStr::new("occupied")) {
        return;
    }
    ctrlc::set_handler(|| {}).expect("install pre-existing signal handler");
    let err = cerulion_cli_tui::run()
        .expect_err("run() must fail when another ctrlc handler is already installed");
    assert!(
        !err.to_string().is_empty(),
        "expected non-empty error message on MultipleHandlers"
    );
}

#[test]
fn external_sigint_restores_terminal_and_exits_zero() {
    run_pty_case("sigint");
}

#[test]
fn external_sigterm_restores_terminal_and_exits_zero() {
    run_pty_case("sigterm");
}

#[test]
fn external_sigint_with_stalled_stdout_restores_raw_mode_and_exits_zero() {
    run_pty_case("sigint_stalled");
}

#[test]
fn occupied_signal_handler_fails_before_entering_raw_mode() {
    run_pty_case("occupied");
}

#[test]
fn keypress_q_restores_terminal_and_exits_zero() {
    run_pty_case("key_q");
}

#[test]
fn keypress_ctrl_c_restores_terminal_and_exits_zero() {
    run_pty_case("key_ctrl_c");
}
