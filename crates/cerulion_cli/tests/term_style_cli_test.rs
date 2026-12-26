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

use cerulion_cli::term_style::INTERNAL_WELCOME_ARG;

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

#[test]
fn bad_welcome_flags_exit_2_with_error_and_supported_options_on_stderr() {
    const SUPPORTED: &str = "--theme dark|light, --dark, --light, --ascii, --demo";

    let utf8_cases: &[(&[&str], &str)] = &[
        (
            &[INTERNAL_WELCOME_ARG, "--bogus"],
            "error: unknown option '--bogus' for __welcome; supported options: --theme dark|light, --dark, --light, --ascii, --demo\n",
        ),
        (
            &[INTERNAL_WELCOME_ARG, "--theme"],
            "error: missing value for --theme; supported options: --theme dark|light, --dark, --light, --ascii, --demo\n",
        ),
        (
            &[INTERNAL_WELCOME_ARG, "--theme", "sepia"],
            "error: unknown --theme value 'sepia'; supported options: --theme dark|light, --dark, --light, --ascii, --demo\n",
        ),
    ];

    for &(args, expected_stderr) in utf8_cases {
        let out = clean_command().args(args).output().expect("spawn cerulion");
        assert_eq!(
            out.status.code(),
            Some(2),
            "args {args:?} must exit with code 2"
        );
        assert!(
            out.stdout.is_empty(),
            "args {args:?} must emit no stdout, got: {:?}",
            String::from_utf8_lossy(&out.stdout)
        );
        assert!(
            !out.stderr.contains(&0x1b),
            "args {args:?} stderr must emit zero ESC bytes"
        );
        let stderr = String::from_utf8(out.stderr).expect("valid utf8 stderr");
        assert_eq!(stderr, expected_stderr, "stderr mismatch for {args:?}");
        assert!(stderr.contains(SUPPORTED));
    }

    #[cfg(unix)]
    {
        use std::ffi::OsString;
        use std::os::unix::ffi::OsStringExt;

        let non_utf8 = OsString::from_vec(vec![0xff, 0xfe]);
        let non_utf8_cases: &[(Vec<OsString>, &str)] = &[
            (
                vec![OsString::from(INTERNAL_WELCOME_ARG), non_utf8.clone()],
                "error: invalid non-UTF-8 option for __welcome; supported options: --theme dark|light, --dark, --light, --ascii, --demo\n",
            ),
            (
                vec![
                    OsString::from(INTERNAL_WELCOME_ARG),
                    OsString::from("--theme"),
                    non_utf8,
                ],
                "error: invalid non-UTF-8 value for --theme; supported options: --theme dark|light, --dark, --light, --ascii, --demo\n",
            ),
        ];

        for (args, expected_stderr) in non_utf8_cases {
            let out = clean_command().args(args).output().expect("spawn cerulion");
            assert_eq!(
                out.status.code(),
                Some(2),
                "non-UTF-8 args must exit with code 2"
            );
            assert!(out.stdout.is_empty(), "non-UTF-8 args must emit no stdout");
            assert!(
                !out.stderr.contains(&0x1b),
                "non-UTF-8 args stderr must emit zero ESC bytes"
            );
            let stderr = String::from_utf8(out.stderr).expect("valid utf8 stderr");
            assert_eq!(stderr, *expected_stderr);
        }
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
        run_on_pty_with_size(args, envs, None, false)
    }

    fn run_on_pty_with_size(
        args: &[&str],
        envs: &[(&str, &str)],
        size: Option<(u16, u16)>,
        keep_opost: bool,
    ) -> (std::process::ExitStatus, Vec<u8>) {
        let mut master_fd: libc::c_int = -1;
        let mut slave_fd: libc::c_int = -1;
        let mut ws = size.map(|(rows, cols)| libc::winsize {
            ws_row: rows,
            ws_col: cols,
            ws_xpixel: 0,
            ws_ypixel: 0,
        });
        let winp = ws.as_mut().map_or(std::ptr::null_mut(), std::ptr::from_mut);
        let rc = unsafe {
            libc::openpty(
                &mut master_fd,
                &mut slave_fd,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                winp,
            )
        };
        assert_eq!(rc, 0, "openpty failed");

        if !keep_opost {
            // Disable ONLCR on the slave so the kernel PTY line discipline does not
            // translate `\n` to `\r\n`, allowing exact byte-for-byte comparison.
            unsafe {
                let mut tio: libc::termios = std::mem::zeroed();
                if libc::tcgetattr(slave_fd, &mut tio) == 0 {
                    tio.c_oflag &= !libc::OPOST;
                    let _ = libc::tcsetattr(slave_fd, libc::TCSANOW, &tio);
                }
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

    /// Canonical truecolor lockup artwork, copied byte-for-byte from the
    /// approved design assets. Fixed bytes, independent of the renderer under
    /// test, so a consistently wrong renderer cannot satisfy the comparison.
    const DARK_LOCKUP_ARTWORK: &[u8] = include_bytes!("golden/term_style/cerulion-lockup-dark.ans");
    const LIGHT_LOCKUP_ARTWORK: &[u8] =
        include_bytes!("golden/term_style/cerulion-lockup-light.ans");
    /// The version placeholder baked into the artwork assets.
    const ARTWORK_VERSION_PLACEHOLDER: &[u8] = b"v2.2.0";

    /// The fixed artwork with its version placeholder replaced by the package
    /// version the binary prints, checked separately by the caller.
    fn expected_artwork(artwork: &[u8]) -> Vec<u8> {
        let placeholder = ARTWORK_VERSION_PLACEHOLDER;
        let at = artwork
            .windows(placeholder.len())
            .position(|w| w == placeholder)
            .expect("artwork carries the version placeholder");
        assert!(
            !artwork[at + placeholder.len()..]
                .windows(placeholder.len())
                .any(|w| w == placeholder),
            "artwork carries the version placeholder exactly once"
        );
        let version = format!("v{}", env!("CARGO_PKG_VERSION"));
        [
            &artwork[..at],
            version.as_bytes(),
            &artwork[at + placeholder.len()..],
        ]
        .concat()
    }

    fn assert_lockup_matches_artwork(out: &[u8], artwork: &[u8], theme: &str) {
        assert_eq!(
            out,
            expected_artwork(artwork).as_slice(),
            "{theme} PTY lockup must equal the fixed canonical artwork bytes"
        );
        let version = format!("v{}", env!("CARGO_PKG_VERSION"));
        assert!(
            out.windows(version.len()).any(|w| w == version.as_bytes()),
            "{theme} PTY lockup must print the package version {version}"
        );
    }

    #[test]
    fn real_pty_renders_exact_dark_and_light_truecolor_lockups() {
        let (status_dark, out_dark) =
            run_on_pty(&[INTERNAL_WELCOME_ARG], &[("CERULION_THEME", "dark")]);
        assert!(status_dark.success());
        assert_lockup_matches_artwork(&out_dark, DARK_LOCKUP_ARTWORK, "dark");

        let (status_light, out_light) =
            run_on_pty(&[INTERNAL_WELCOME_ARG], &[("CERULION_THEME", "light")]);
        assert!(status_light.success());
        assert_lockup_matches_artwork(&out_light, LIGHT_LOCKUP_ARTWORK, "light");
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

    /// Minimal VT100 screen emulator with deferred wrap (`xenl`) sufficient to
    /// verify in-place motion redraws (`CUU`, `ED`, `EL`, `\r`, `\n`, SGR).
    fn emulate_vt100(stream: &str, cols: usize) -> Vec<String> {
        let mut lines: Vec<Vec<char>> = vec![Vec::new()];
        let mut row = 0usize;
        let mut col = 0usize;
        let mut pending_wrap = false;
        let mut chars = stream.chars().peekable();

        while let Some(ch) = chars.next() {
            if ch == '\x1b' && chars.peek() == Some(&'[') {
                chars.next();
                let mut params = String::new();
                let mut final_ch = None;
                for c in chars.by_ref() {
                    if ('@'..='~').contains(&c) {
                        final_ch = Some(c);
                        break;
                    }
                    params.push(c);
                }
                match final_ch {
                    Some('A') => {
                        let count = params.parse::<usize>().unwrap_or(1).max(1);
                        row = row.saturating_sub(count);
                        pending_wrap = false;
                    }
                    Some('J') => {
                        let mode = params.parse::<usize>().unwrap_or(0);
                        if mode == 0 {
                            if lines.len() <= row {
                                lines.resize_with(row + 1, Vec::new);
                            }
                            lines[row].truncate(col);
                            lines.truncate(row + 1);
                            pending_wrap = false;
                        }
                    }
                    Some('K') => {
                        let mode = params.parse::<usize>().unwrap_or(0);
                        if lines.len() <= row {
                            lines.resize_with(row + 1, Vec::new);
                        }
                        if mode == 2 {
                            lines[row].clear();
                        } else if mode == 0 {
                            lines[row].truncate(col);
                        }
                        pending_wrap = false;
                    }
                    _ => {}
                }
                continue;
            }

            match ch {
                '\r' => {
                    col = 0;
                    pending_wrap = false;
                }
                '\n' => {
                    row += 1;
                    if lines.len() <= row {
                        lines.resize_with(row + 1, Vec::new);
                    }
                    pending_wrap = false;
                }
                _ => {
                    if pending_wrap {
                        row += 1;
                        col = 0;
                        pending_wrap = false;
                        if lines.len() <= row {
                            lines.resize_with(row + 1, Vec::new);
                        }
                    }
                    if lines.len() <= row {
                        lines.resize_with(row + 1, Vec::new);
                    }
                    let line = &mut lines[row];
                    if col >= line.len() {
                        line.resize(col + 1, ' ');
                    }
                    line[col] = ch;
                    if col + 1 == cols {
                        pending_wrap = true;
                    } else {
                        col += 1;
                    }
                }
            }
        }

        lines
            .into_iter()
            .map(|r| r.into_iter().collect::<String>().trim_end().to_owned())
            .collect()
    }

    /// Replay the PTY stream on a screen of the given columns where every printed
    /// character takes one cell, and report the rows above the animation that
    /// an in-place redraw cleared.
    ///
    /// Returns the final screen, the row where the animation started, and the
    /// number of cursor-up moves that reached above that row.
    fn replay_single_cell_screen(stream: &str, cols: usize) -> (Vec<String>, usize, usize) {
        let mut lines: Vec<Vec<char>> = vec![Vec::new()];
        let mut row = 0usize;
        let mut col = 0usize;
        let mut pending_wrap = false;
        let mut animation_start: Option<usize> = None;
        let mut over_rewinds = 0usize;
        let mut chars = stream.chars().peekable();

        while let Some(ch) = chars.next() {
            if ch == '\x1b' && chars.peek() == Some(&'[') {
                chars.next();
                let mut params = String::new();
                let mut final_ch = None;
                for c in chars.by_ref() {
                    if ('@'..='~').contains(&c) {
                        final_ch = Some(c);
                        break;
                    }
                    params.push(c);
                }
                match final_ch {
                    Some('l') if params == "?25" => {
                        if animation_start.is_none() {
                            animation_start = Some(row);
                        }
                    }
                    Some('A') => {
                        let count = params.parse::<usize>().unwrap_or(1).max(1);
                        if let Some(start) = animation_start {
                            if count > row.saturating_sub(start) {
                                over_rewinds += 1;
                            }
                        }
                        row = row.saturating_sub(count);
                        pending_wrap = false;
                    }
                    Some('J') if params.parse::<usize>().unwrap_or(0) == 0 => {
                        lines[row].truncate(col);
                        lines.truncate(row + 1);
                        pending_wrap = false;
                    }
                    Some('K') if params.parse::<usize>().unwrap_or(0) == 2 => {
                        lines[row].clear();
                        pending_wrap = false;
                    }
                    _ => {}
                }
                continue;
            }
            match ch {
                '\r' => {
                    col = 0;
                    pending_wrap = false;
                }
                '\n' => {
                    row += 1;
                    if lines.len() <= row {
                        lines.resize_with(row + 1, Vec::new);
                    }
                    pending_wrap = false;
                }
                _ => {
                    if pending_wrap {
                        row += 1;
                        col = 0;
                        pending_wrap = false;
                        if lines.len() <= row {
                            lines.resize_with(row + 1, Vec::new);
                        }
                    }
                    if lines.len() <= row {
                        lines.resize_with(row + 1, Vec::new);
                    }
                    let line = &mut lines[row];
                    if col >= line.len() {
                        line.resize(col + 1, ' ');
                    }
                    line[col] = ch;
                    if col + 1 == cols {
                        pending_wrap = true;
                    } else {
                        col += 1;
                    }
                }
            }
        }
        let screen = lines
            .into_iter()
            .map(|r| r.into_iter().collect::<String>().trim_end().to_owned())
            .collect();
        (screen, animation_start.unwrap_or(0), over_rewinds)
    }

    #[test]
    fn real_pty_demo_under_japanese_locale_keeps_output_above_the_animation() {
        // A Japanese UTF-8 shell locale does not mean the terminal draws East
        // Asian Ambiguous glyphs two cells wide. Model a terminal that draws
        // every glyph in one cell and check that no redraw moves above the
        // animation or erases the welcome card and step block printed before it.
        for cols in [45u16, 41, 40, 31, 20] {
            let (status, out) = run_on_pty_with_size(
                &[INTERNAL_WELCOME_ARG, "--demo"],
                &[
                    ("CERULION_THEME", "dark"),
                    ("LC_ALL", "ja_JP.UTF-8"),
                    ("LC_CTYPE", "ja_JP.UTF-8"),
                    ("LANG", "ja_JP.UTF-8"),
                ],
                Some((120, cols)),
                true,
            );
            assert!(status.success(), "pty demo at {cols} cols failed");
            let text = String::from_utf8(out).expect("valid utf8 pty output");
            let (screen, animation_start, over_rewinds) =
                replay_single_cell_screen(&text, usize::from(cols));
            assert!(
                animation_start > 0,
                "cols={cols}: welcome card precedes the demo"
            );
            assert_eq!(
                over_rewinds, 0,
                "cols={cols}: a redraw moved above the animation start row {animation_start}:\n{screen:#?}"
            );
            let above = screen[..animation_start].join("\n");
            assert!(
                above.contains("Workspace ready"),
                "cols={cols}: step block above the demo was erased:\n{screen:#?}"
            );
            assert!(
                screen[..animation_start]
                    .iter()
                    .filter(|l| !l.is_empty())
                    .count()
                    >= 10,
                "cols={cols}: welcome card above the demo lost rows:\n{screen:#?}"
            );
            let demo_rows: Vec<&str> = screen[animation_start..]
                .iter()
                .map(String::as_str)
                .filter(|line| {
                    [
                        "Resolving",
                        "Streaming",
                        "Verifying",
                        "pipeline",
                        "REC",
                        "Hz",
                    ]
                    .iter()
                    .any(|marker| line.contains(marker))
                })
                .collect();
            assert!(
                !demo_rows.is_empty() && demo_rows.iter().all(|line| line.is_ascii()),
                "cols={cols}: animated demo frames must use single-cell ASCII glyphs:\n{screen:#?}"
            );
            let below = screen[animation_start..].join("");
            assert_eq!(
                below.matches("pipeline").count(),
                1,
                "cols={cols}: progress bar should appear once:\n{screen:#?}"
            );
        }
    }

    #[test]
    fn real_pty_demo_leaves_no_stray_lines_on_narrow_terminals() {
        for &(cols, expected_content_rows) in &[(41u16, 4usize), (40, 4), (20, 7)] {
            let (status, out) = run_on_pty_with_size(
                &[INTERNAL_WELCOME_ARG, "--demo"],
                &[("CERULION_THEME", "dark")],
                Some((120, cols)),
                true,
            );
            assert!(status.success(), "pty demo at {cols} cols failed");

            let text = String::from_utf8(out).expect("valid utf8 pty output");
            let start = text
                .find("\x1b[?25l")
                .expect("motion demo must hide cursor on TTY");
            let end = text[start..]
                .find("\x1b[?25h")
                .map(|rel| start + rel)
                .expect("motion demo must restore cursor on TTY");
            let motion_stream = &text[start + "\x1b[?25l".len()..end];

            let screen = emulate_vt100(motion_stream, usize::from(cols));
            let non_empty: Vec<&str> = screen
                .iter()
                .map(String::as_str)
                .filter(|line| !line.is_empty())
                .collect();
            let joined = non_empty.join("");

            assert_eq!(
                non_empty.len(),
                expected_content_rows,
                "cols={cols}: expected {expected_content_rows} non-empty rows after redraw, got {}:\n{non_empty:#?}",
                non_empty.len()
            );
            assert!(
                !joined.contains("Resolving graph"),
                "cols={cols}: stray earlier spinner line left behind:\n{non_empty:#?}"
            );
            assert!(
                !joined.contains("Streaming shared-memory"),
                "cols={cols}: stray mid-animation spinner line left behind:\n{non_empty:#?}"
            );
            assert_eq!(
                joined.matches("Verifying deterministic").count(),
                1,
                "cols={cols}: final spinner line should appear once:\n{non_empty:#?}"
            );
            assert_eq!(
                joined.matches("pipeline").count(),
                1,
                "cols={cols}: progress bar should appear once:\n{non_empty:#?}"
            );
            assert!(
                joined.contains("100%"),
                "cols={cols}: final progress bar must reach 100%:\n{non_empty:#?}"
            );
            assert_eq!(
                joined.matches("REC").count(),
                1,
                "cols={cols}: REC badge should appear once:\n{non_empty:#?}"
            );
        }
    }
}
