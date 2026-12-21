// SPDX-License-Identifier: AGPL-3.0-only
//! Integration tests for `cerulion_cli::term_style` against the real `cerulion` binary.
//!
//! Proves the non-negotiable invariant:
//! - Piped stdout, `NO_COLOR=1`, `CI=1`, and `TERM=dumb` emit ZERO `0x1b` bytes
//!   and ZERO animation.
//! - Existing CLI invocations (`--version`, `--help`) keep their plain output
//!   and exit codes unchanged.
//! - On a real Unix PTY with truecolor enabled, `cerulion __welcome` emits the
//!   exact canonical dark and light lockup assets, and still emits zero `0x1b`
//!   bytes when `NO_COLOR=1`, `CI=1`, or `TERM=dumb` is set.

use std::process::Command;

use cerulion_cli::term_style::{render_lockup, StyleConfig, Theme, INTERNAL_WELCOME_ARG};

fn cerulion_bin() -> Command {
    Command::new(env!("CARGO_BIN_EXE_cerulion"))
}

fn clean_command() -> Command {
    let mut cmd = cerulion_bin();
    cmd.env_remove("NO_COLOR")
        .env_remove("CI")
        .env_remove("CERULION_THEME")
        .env_remove("COLORFGBG")
        .env_remove("LC_ALL")
        .env_remove("LC_CTYPE")
        .env_remove("LANG")
        .env("LC_ALL", "C.UTF-8")
        .env("TERM", "xterm-256color")
        .env("CERULION_LOGIN_GATE", "off");
    cmd
}

#[test]
fn piped_stdout_welcome_and_demo_emit_zero_ansi_bytes() {
    for args in [
        vec![INTERNAL_WELCOME_ARG],
        vec![INTERNAL_WELCOME_ARG, "--demo"],
        vec![INTERNAL_WELCOME_ARG, "--dark", "--demo"],
        vec![INTERNAL_WELCOME_ARG, "--light", "--demo"],
        vec![INTERNAL_WELCOME_ARG, "--ascii", "--demo"],
    ] {
        let out = clean_command()
            .args(&args)
            .output()
            .expect("spawn cerulion");
        assert!(
            out.status.success(),
            "args {args:?} failed with status {:?}, stderr: {}",
            out.status,
            String::from_utf8_lossy(&out.stderr)
        );
        assert!(
            !out.stdout.contains(&0x1b),
            "piped stdout for {args:?} must contain zero ESC bytes"
        );
        assert!(
            !out.stderr.contains(&0x1b),
            "piped stderr for {args:?} must contain zero ESC bytes"
        );
        assert!(
            !out.stdout.is_empty(),
            "piped stdout for {args:?} should not be empty"
        );
    }
}

#[test]
fn no_color_ci_and_term_dumb_emit_zero_ansi_bytes() {
    let cases: &[(&str, &str)] = &[("NO_COLOR", "1"), ("CI", "1"), ("TERM", "dumb")];

    for &(var, val) in cases {
        for extra in [
            vec![INTERNAL_WELCOME_ARG],
            vec![INTERNAL_WELCOME_ARG, "--demo"],
        ] {
            let out = clean_command()
                .env(var, val)
                .args(&extra)
                .output()
                .expect("spawn cerulion");
            assert!(
                out.status.success(),
                "{var}={val} {extra:?} failed: {:?}",
                out.status
            );
            assert!(
                !out.stdout.contains(&0x1b),
                "{var}={val} {extra:?} emitted ESC in stdout"
            );
            assert!(
                !out.stderr.contains(&0x1b),
                "{var}={val} {extra:?} emitted ESC in stderr"
            );
            if var == "TERM" && val == "dumb" {
                let text = String::from_utf8(out.stdout).expect("utf8");
                assert!(
                    text.is_ascii(),
                    "TERM=dumb must emit pure 7-bit ASCII, got non-ASCII bytes"
                );
            }
        }
    }
}

#[test]
fn existing_cli_version_and_help_remain_plain_with_zero_ansi() {
    for flag in ["--version", "--help"] {
        let out = clean_command().arg(flag).output().expect("spawn cerulion");
        assert!(out.status.success(), "cerulion {flag} should exit 0");
        assert!(
            !out.stdout.contains(&0x1b),
            "cerulion {flag} stdout must contain zero ESC bytes"
        );
        assert!(
            !out.stderr.contains(&0x1b),
            "cerulion {flag} stderr must contain zero ESC bytes"
        );
    }
}

#[test]
fn c_and_posix_locales_fall_back_to_pure_ascii_with_zero_ansi() {
    for locale in ["C", "POSIX"] {
        let out = clean_command()
            .env("LC_ALL", locale)
            .arg(INTERNAL_WELCOME_ARG)
            .output()
            .expect("spawn cerulion");
        assert!(out.status.success(), "LC_ALL={locale} failed");
        assert!(
            !out.stdout.contains(&0x1b),
            "LC_ALL={locale} must emit zero ESC bytes"
        );
        let text = String::from_utf8(out.stdout).expect("utf8");
        assert!(
            text.is_ascii(),
            "LC_ALL={locale} must fall back to pure 7-bit ASCII"
        );
    }
}

#[cfg(unix)]
mod pty_tests {
    use super::*;
    use std::io::Read;
    use std::os::fd::{FromRawFd, OwnedFd};
    use std::process::Stdio;

    /// Spawn `cerulion` with stdout attached to a real Unix PTY slave and
    /// return the captured bytes and exit status.
    fn run_on_pty(args: &[&str], envs: &[(&str, &str)]) -> (std::process::ExitStatus, Vec<u8>) {
        let mut master_fd: libc::c_int = -1;
        let mut slave_fd: libc::c_int = -1;
        let rc = unsafe {
            libc::openpty(
                &mut master_fd,
                &mut slave_fd,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        };
        assert_eq!(rc, 0, "openpty failed");

        // Disable ONLCR on the slave so the kernel PTY line discipline does not
        // translate `\n` to `\r\n`, allowing exact byte-for-byte comparison.
        unsafe {
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(slave_fd, &mut tio) == 0 {
                tio.c_oflag &= !libc::OPOST;
                let _ = libc::tcsetattr(slave_fd, libc::TCSANOW, &tio);
            }
        }

        let master = unsafe { OwnedFd::from_raw_fd(master_fd) };
        let slave = unsafe { OwnedFd::from_raw_fd(slave_fd) };

        let mut cmd = clean_command();
        cmd.args(args)
            .stdin(Stdio::null())
            .stdout(Stdio::from(slave))
            .stderr(Stdio::piped());
        for &(k, v) in envs {
            cmd.env(k, v);
        }

        let mut child = cmd.spawn().expect("spawn cerulion on pty");
        // Drop `cmd` so the parent closes its copy of the PTY slave fd and the
        // master receives EOF as soon as the child exits.
        drop(cmd);
        let mut reader = std::fs::File::from(master);
        let mut buf = Vec::new();
        let _ = reader.read_to_end(&mut buf);
        let status = child.wait().expect("wait child");
        (status, buf)
    }

    #[test]
    fn real_pty_renders_exact_dark_and_light_truecolor_lockups() {
        let (status_dark, out_dark) =
            run_on_pty(&[INTERNAL_WELCOME_ARG], &[("CERULION_THEME", "dark")]);
        assert!(status_dark.success());
        assert_eq!(
            out_dark,
            render_lockup(&StyleConfig::truecolor(Theme::Dark)).as_bytes()
        );

        let (status_light, out_light) =
            run_on_pty(&[INTERNAL_WELCOME_ARG], &[("CERULION_THEME", "light")]);
        assert!(status_light.success());
        assert_eq!(
            out_light,
            render_lockup(&StyleConfig::truecolor(Theme::Light)).as_bytes()
        );
    }

    #[test]
    fn real_pty_still_emits_zero_ansi_under_no_color_ci_and_term_dumb() {
        for &(var, val) in &[("NO_COLOR", "1"), ("CI", "1"), ("TERM", "dumb")] {
            let (status, out) = run_on_pty(&[INTERNAL_WELCOME_ARG, "--demo"], &[(var, val)]);
            assert!(status.success(), "pty {var}={val} failed");
            assert!(
                !out.contains(&0x1b),
                "pty {var}={val} must emit zero ESC bytes"
            );
        }
    }
}
