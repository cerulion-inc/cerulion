// SPDX-License-Identifier: AGPL-3.0-only
//! Unit and snapshot tests for `cerulion_cli::term_style`.

use std::sync::atomic::AtomicBool;
use std::time::Duration;

use super::*;

const EXPECTED_DARK_SHA256: &str =
    "7cc810d275efa296fd8b6116736eae52831b8bab0a6f972df90cf3a05dbde543";
const EXPECTED_LIGHT_SHA256: &str =
    "9d5d62c699bf19b26f8e608bea87cb257e43e7c38a8864cef0d77f94d539d15f";

fn expected_plain_grid() -> String {
    concat!(
        "        /*#%#%+/\\+%#%#*\\                                                      \n",
        "       +*##@##@##@##@##*+                                                     \n",
        "    ###@##@##@####@##@##@###                                                  \n",
        "  *@##@##@##%#%##%#%##@##@##@*                                                \n",
        " %@##@##@#/          \\#@##@##@%                                               \n",
        "/@##@##@%              %@##@##@\\                                              \n",
        "@##@##@% ⠰⣶⣶⣶⡄    ⢠⣶⣶⣶⠆ %@##@##@                                              \n",
        "##@##@#+   ⠈⠉⠛    ⠛⠉⠁   +#@##@##   ▄▀▀▀ █▀▀▀ █▀▀▄ █  █ █    ▀█▀ ▄▀▀▄ █▄  █    \n",
        "#@##@##@/              \\@##@##@#   █    █▀▀  █▄▄▀ █  █ █     █  █  █ █ ▀▄█    \n",
        "@##+%#@###   ⣰    ⣆   ###@#%+##@   ▀▄▄▄ █▄▄▄ █  █ ▀▄▄▀ █▄▄▄ ▄█▄ ▀▄▄▀ █  ▀█    \n",
        "+##/#@##@#+  ⠙⢿⣿⣿⡿⠋  +#@##@#\\##+   ───────────────────────────────────────    \n",
        " @ /@##@##/   ⢀⣿⣿⡀   \\##@##@\\ @                                               \n",
        "    ##@##@#####**#####@##@##       v2.2.0 · robot runtime · record · replay   \n",
        "    *@##%##@#+    +#@##%##@*                                                  \n",
        "     /#@#/@##@####@##@\\#@#\\                                                   \n",
        "        *+ #@##@@##@# +*                                                      \n",
        "            /%@##@%\\                                                          \n",
        "               ++                                                             \n",
    )
    .to_owned()
}

/// Minimal FIPS 180-4 SHA-256 implementation so tests verify canonical lockup
/// digests without adding a crate dependency.
fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];

    let bit_len = (data.len() as u64) * 8;
    let mut msg = data.to_vec();
    msg.push(0x80);
    while (msg.len() % 64) != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in msg.as_chunks::<64>().0 {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[i * 4],
                chunk[i * 4 + 1],
                chunk[i * 4 + 2],
                chunk[i * 4 + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }

    let mut hex = String::with_capacity(64);
    for word in h {
        use std::fmt::Write as _;
        let _ = write!(hex, "{word:08x}");
    }
    hex
}

fn strip_ansi(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut chars = input.chars().peekable();
    while let Some(ch) = chars.next() {
        if ch == '\x1b' {
            if chars.peek() == Some(&'[') {
                chars.next();
                for c in chars.by_ref() {
                    if ('@'..='~').contains(&c) {
                        break;
                    }
                }
            }
        } else {
            out.push(ch);
        }
    }
    out
}

#[test]
fn dark_truecolor_lockup_matches_canonical_sha256_byte_for_byte() {
    let rendered = render_lockup_with_version(&StyleConfig::truecolor(Theme::Dark), "2.2.0");
    assert_eq!(sha256_hex(rendered.as_bytes()), EXPECTED_DARK_SHA256);
    assert_eq!(strip_ansi(&rendered), expected_plain_grid());
}

#[test]
fn light_truecolor_lockup_matches_canonical_sha256_byte_for_byte() {
    let rendered = render_lockup_with_version(&StyleConfig::truecolor(Theme::Light), "2.2.0");
    assert_eq!(sha256_hex(rendered.as_bytes()), EXPECTED_LIGHT_SHA256);
    assert_eq!(strip_ansi(&rendered), expected_plain_grid());
}

#[test]
fn render_lockup_uses_cargo_pkg_version() {
    let cfg = StyleConfig::truecolor(Theme::Dark);
    let rendered = render_lockup(&cfg);
    assert_eq!(
        rendered,
        render_lockup_with_version(&cfg, env!("CARGO_PKG_VERSION"))
    );
    assert!(rendered.contains(&format!("v{}", env!("CARGO_PKG_VERSION"))));
}

#[test]
fn lockup_grid_dimensions_and_plain_snapshots_are_exact() {
    let expected = expected_plain_grid();
    let lines: Vec<&str> = expected.lines().collect();
    assert_eq!(lines.len(), LOCKUP_HEIGHT);
    for (idx, line) in lines.iter().enumerate() {
        assert_eq!(
            line.chars().count(),
            LOCKUP_WIDTH,
            "row {idx} must be {LOCKUP_WIDTH} columns"
        );
    }

    // NO_COLOR snapshot
    let no_color_cfg = StyleConfig::detect_from(
        &EnvSnapshot {
            no_color: Some("1".into()),
            term: Some("xterm-256color".into()),
            ..EnvSnapshot::default()
        },
        true,
    );
    let no_color_out = render_lockup_with_version(&no_color_cfg, "2.2.0");
    assert!(!no_color_out.as_bytes().contains(&0x1b));
    assert_eq!(no_color_out, expected);

    // Piped stdout snapshot
    let piped_cfg = StyleConfig::detect_from(
        &EnvSnapshot {
            term: Some("xterm-256color".into()),
            ..EnvSnapshot::default()
        },
        false,
    );
    let piped_out = render_lockup_with_version(&piped_cfg, "2.2.0");
    assert!(!piped_out.as_bytes().contains(&0x1b));
    assert_eq!(piped_out, expected);

    // CI snapshot (including empty CI=)
    for ci_val in ["", "1", "true"] {
        let ci_cfg = StyleConfig::detect_from(
            &EnvSnapshot {
                ci: Some(ci_val.into()),
                term: Some("xterm-256color".into()),
                ..EnvSnapshot::default()
            },
            true,
        );
        assert!(!ci_cfg.allows_color(), "CI={ci_val:?} must disable color");
        assert!(
            !ci_cfg.allows_animation(),
            "CI={ci_val:?} must disable animation"
        );
        let ci_out = render_lockup_with_version(&ci_cfg, "2.2.0");
        assert!(!ci_out.as_bytes().contains(&0x1b));
        assert_eq!(ci_out, expected);
    }

    // TERM=dumb snapshot (also falls back to ASCII)
    let dumb_cfg = StyleConfig::detect_from(
        &EnvSnapshot {
            term: Some("dumb".into()),
            ..EnvSnapshot::default()
        },
        true,
    );
    assert!(!dumb_cfg.allows_color());
    assert!(!dumb_cfg.allows_animation());
    assert!(!dumb_cfg.unicode);
    let dumb_out = render_lockup_with_version(&dumb_cfg, "2.2.0");
    assert!(!dumb_out.as_bytes().contains(&0x1b));
    assert!(dumb_out.is_ascii());
    assert_eq!(dumb_out.lines().count(), LOCKUP_HEIGHT);
    for (idx, line) in dumb_out.lines().enumerate() {
        assert_eq!(line.len(), LOCKUP_WIDTH, "ASCII row {idx} width");
    }
}

#[test]
fn custom_version_replaces_version_token_without_breaking_ansi() {
    let rendered = render_lockup_with_version(&StyleConfig::truecolor(Theme::Dark), "3.0.0");
    assert!(rendered.contains("v3.0.0"));
    assert!(!rendered.contains("v2.2.0"));
    assert!(rendered.contains("\x1b[38;2;230;234;241mv3.0.0\x1b[0m"));
}

#[test]
fn design_tokens_match_linear_spec_hex_values() {
    assert_eq!(OBSIDIAN, Rgb::from_hex(0x0B0F17));

    assert_eq!(DARK_PALETTE.ember, Rgb::from_hex(0xFF7A1A));
    assert_eq!(DARK_PALETTE.cerulean, Rgb::from_hex(0x3898FF));
    assert_eq!(DARK_PALETTE.cyan, Rgb::from_hex(0x22D3EE));
    assert_eq!(DARK_PALETTE.emerald, Rgb::from_hex(0x34D399));
    assert_eq!(DARK_PALETTE.amber, Rgb::from_hex(0xFBBF24));
    assert_eq!(DARK_PALETTE.coral, Rgb::from_hex(0xF87171));
    assert_eq!(DARK_PALETTE.violet, Rgb::from_hex(0xA78BFA));

    assert_eq!(LIGHT_PALETTE.ember, Rgb::from_hex(0xD9560B));
    assert_eq!(LIGHT_PALETTE.cerulean, Rgb::from_hex(0x005ACB));
    assert_eq!(LIGHT_PALETTE.cyan, Rgb::from_hex(0x0E7490));
    assert_eq!(LIGHT_PALETTE.emerald, Rgb::from_hex(0x0F8A5F));
    assert_eq!(LIGHT_PALETTE.amber, Rgb::from_hex(0x9A6700));
    assert_eq!(LIGHT_PALETTE.coral, Rgb::from_hex(0xCF222E));
    assert_eq!(LIGHT_PALETTE.violet, Rgb::from_hex(0x6D4FD1));
}

#[test]
fn theme_detection_honors_override_colorfgbg_and_dark_default() {
    assert_eq!(detect_theme(&EnvSnapshot::default()), Theme::Dark);

    assert_eq!(
        detect_theme(&EnvSnapshot {
            colorfgbg: Some("0;15".into()),
            ..EnvSnapshot::default()
        }),
        Theme::Light
    );
    assert_eq!(
        detect_theme(&EnvSnapshot {
            colorfgbg: Some("0;7".into()),
            ..EnvSnapshot::default()
        }),
        Theme::Light
    );
    assert_eq!(
        detect_theme(&EnvSnapshot {
            colorfgbg: Some("15;0".into()),
            ..EnvSnapshot::default()
        }),
        Theme::Dark
    );
    assert_eq!(
        detect_theme(&EnvSnapshot {
            colorfgbg: Some("15;default;0".into()),
            ..EnvSnapshot::default()
        }),
        Theme::Dark
    );
    assert_eq!(
        detect_theme(&EnvSnapshot {
            colorfgbg: Some("garbage".into()),
            ..EnvSnapshot::default()
        }),
        Theme::Dark
    );

    // Explicit CERULION_THEME overrides COLORFGBG.
    assert_eq!(
        detect_theme(&EnvSnapshot {
            cerulion_theme: Some("dark".into()),
            colorfgbg: Some("0;15".into()),
            ..EnvSnapshot::default()
        }),
        Theme::Dark
    );
    assert_eq!(
        detect_theme(&EnvSnapshot {
            cerulion_theme: Some("LIGHT".into()),
            colorfgbg: Some("15;0".into()),
            ..EnvSnapshot::default()
        }),
        Theme::Light
    );
}

#[test]
fn no_color_empty_value_does_not_disable_color_but_non_empty_always_does() {
    let empty = StyleConfig::detect_from(
        &EnvSnapshot {
            no_color: Some(std::ffi::OsString::new()),
            term: Some("xterm-256color".into()),
            ..EnvSnapshot::default()
        },
        true,
    );
    assert!(empty.allows_color());
    assert!(empty.allows_animation());

    for val in ["1", "0", "true", "yes"] {
        let cfg = StyleConfig::detect_from(
            &EnvSnapshot {
                no_color: Some(val.into()),
                term: Some("xterm-256color".into()),
                ..EnvSnapshot::default()
            },
            true,
        );
        assert!(!cfg.allows_color(), "NO_COLOR={val} must disable color");
        assert!(
            !cfg.allows_animation(),
            "NO_COLOR={val} must disable animation"
        );
    }
}

#[test]
fn all_shared_primitives_emit_zero_ansi_when_plain_and_pure_ascii_when_ascii() {
    let configs = [
        ("plain_unicode", StyleConfig::plain_unicode()),
        ("plain_ascii", StyleConfig::plain_ascii()),
    ];

    for (name, cfg) in configs {
        let step = StepBlock::new(
            StepStatus::Success,
            "Build complete",
            &["3 nodes staged", "0 warnings"],
        )
        .render(&cfg);
        let bar = ProgressBar::new(0.65, 20).with_label("replay").render(&cfg);
        let rec_on = RecBadge::new(true, Some("run.mcap")).render(&cfg);
        let rec_off = RecBadge::new(false, Some("run.mcap")).render(&cfg);
        let spark = Sparkline::new(&[10.0, 20.0, 35.0, 50.0, 48.5]).render(&cfg);
        let empty_spark = Sparkline::new(&[]).render(&cfg);
        let diff = render_diff_hunk(
            &cfg,
            &[
                DiffHunkLine::new(DiffLineKind::Header, "@@ -1,3 +1,3 @@"),
                DiffHunkLine::new(DiffLineKind::Context, "period_ms: 10"),
                DiffHunkLine::new(DiffLineKind::Removed, "depth: 4"),
                DiffHunkLine::new(DiffLineKind::Added, "depth: 8"),
            ],
        );
        let shortcuts =
            ShortcutStrip::new(&[Shortcut::new("q", "quit"), Shortcut::new("/", "filter")])
                .render(&cfg);
        let err = ActionableError::new(
            "bag not found",
            "path `missing.mcap` does not exist",
            "cerulion bag record --all -o run.mcap",
        )
        .render(&cfg);
        let shimmer = shimmer_text(&cfg, "Streaming topics", 3);
        let spinner = SpinnerState::new("Compiling").render(&cfg);

        for piece in [
            &step,
            &bar,
            &rec_on,
            &rec_off,
            &spark,
            &empty_spark,
            &diff,
            &shortcuts,
            &err,
            &shimmer,
            &spinner,
        ] {
            assert!(
                !piece.as_bytes().contains(&0x1b),
                "{name} must emit zero ANSI bytes, got: {piece:?}"
            );
            if !cfg.unicode {
                assert!(
                    piece.is_ascii(),
                    "{name} must emit pure 7-bit ASCII, got: {piece:?}"
                );
            }
        }
    }
}

#[test]
fn truecolor_primitives_contain_expected_semantics_and_are_deterministic() {
    for theme in [Theme::Dark, Theme::Light] {
        let cfg = StyleConfig::truecolor(theme);

        let bar_a = ProgressBar::new(0.5, 16).with_label("sync").render(&cfg);
        let bar_b = ProgressBar::new(0.5, 16).with_label("sync").render(&cfg);
        assert_eq!(bar_a, bar_b);
        assert!(bar_a.contains("\x1b[38;2;"));
        assert!(strip_ansi(&bar_a).contains(" 50%"));

        // Edge clamping for progress bar (NaN, negative, >1.0).
        assert!(strip_ansi(&ProgressBar::new(f32::NAN, 8).render(&cfg)).contains("  0%"));
        assert!(strip_ansi(&ProgressBar::new(-0.5, 8).render(&cfg)).contains("  0%"));
        assert!(strip_ansi(&ProgressBar::new(1.5, 8).render(&cfg)).contains("100%"));

        // Sparkline handles NaN/Inf/constant samples without panicking.
        let weird_spark = Sparkline::new(&[f64::NAN, f64::INFINITY, -5.0, 25.0]).render(&cfg);
        assert!(strip_ansi(&weird_spark).contains("25.0 Hz"));

        // Actionable error preserves all three fields.
        let err = ActionableError::new("failed", "reason", "cerulion doctor").render(&cfg);
        let plain_err = strip_ansi(&err);
        assert!(plain_err.contains("error: failed"));
        assert!(plain_err.contains("why: reason"));
        assert!(plain_err.contains("next: cerulion doctor"));
    }
}

#[test]
fn motion_guard_hides_and_restores_cursor_on_tty_and_emits_zero_ansi_when_disabled() {
    // Truecolor TTY: hides cursor, redraws in place, restores cursor on finish.
    let mut tty_buf = Vec::new();
    {
        let cfg = StyleConfig::truecolor(Theme::Dark);
        let mut guard = MotionGuard::new(&mut tty_buf, &cfg);
        assert!(guard.is_animating());
        guard
            .draw_frame(&["line 1".into(), "line 2".into()])
            .expect("frame 1");
        guard
            .draw_frame(&["line 1b".into(), "line 2b".into()])
            .expect("frame 2");
        guard.finish().expect("finish");
    }
    let tty_out = String::from_utf8(tty_buf).expect("valid utf8");
    assert!(tty_out.starts_with("\x1b[?25l"), "hides cursor");
    assert!(tty_out.contains("\x1b[1A\r"), "rewinds in place");
    assert!(tty_out.contains("\x1b[2K"), "clears line");
    assert!(
        tty_out.ends_with("\x1b[0m\x1b[?25h"),
        "resets SGR and restores cursor"
    );

    // Drop without explicit finish still restores cursor.
    let mut drop_buf = Vec::new();
    {
        let cfg = StyleConfig::truecolor(Theme::Dark);
        let mut guard = MotionGuard::new(&mut drop_buf, &cfg);
        guard.draw_frame(&["frame".into()]).expect("frame");
    }
    let drop_out = String::from_utf8(drop_buf).expect("valid utf8");
    assert!(drop_out.ends_with("\x1b[0m\x1b[?25h"));

    // Plain / non-TTY: ZERO ANSI escapes across run_motion_demo.
    let mut plain_buf = Vec::new();
    let running = AtomicBool::new(true);
    run_motion_demo(
        &StyleConfig::plain_unicode(),
        &mut plain_buf,
        &running,
        10,
        Duration::from_millis(50),
    )
    .expect("plain demo");
    assert!(
        !plain_buf.contains(&0x1b),
        "plain motion demo must emit zero ESC bytes"
    );
    let plain_str = String::from_utf8(plain_buf).expect("valid utf8");
    assert!(plain_str.contains("100%"));
    assert!(plain_str.contains("REC"));
    assert!(plain_str.contains("Hz"));

    // Early stop via AtomicBool (simulating Ctrl-C) still restores cursor cleanly.
    let mut cancel_buf = Vec::new();
    let cancelled = AtomicBool::new(false);
    run_motion_demo(
        &StyleConfig::truecolor(Theme::Dark),
        &mut cancel_buf,
        &cancelled,
        10,
        Duration::from_millis(10),
    )
    .expect("cancelled demo");
    // Stopped before drawing frame 0, so cursor was never hidden and output is empty.
    assert!(cancel_buf.is_empty());
}

#[test]
fn motion_guard_clears_shrinking_and_wrapped_frames() {
    let mut buf = Vec::new();
    {
        let cfg = StyleConfig::truecolor(Theme::Dark);
        let mut guard = MotionGuard::new(&mut buf, &cfg).with_width(10);
        // 15 visible chars wraps to 2 rows + 1 row for line 2 = 3 screen rows.
        guard
            .draw_frame(&["123456789012345".into(), "short".into()])
            .expect("frame 1");
        // Shrink to a single short line: must rewind 2 rows (3 - 1) and emit ESC[J.
        guard.draw_frame(&["done".into()]).expect("frame 2");
        guard.finish().expect("finish");
    }
    let out = String::from_utf8(buf).expect("valid utf8");
    assert!(
        out.contains("\x1b[2A\r\x1b[J"),
        "expected rewind over 3 wrapped screen rows and clear-to-end, got: {out:?}"
    );
    assert!(out.ends_with("\x1b[0m\x1b[?25h"));
}

#[test]
fn motion_guard_retries_cursor_restore_on_drop_after_writer_failure() {
    use std::io::{self, Write};

    struct FailRestoreOnce<'a> {
        inner: &'a mut Vec<u8>,
        fail_next_restore: bool,
    }

    impl Write for FailRestoreOnce<'_> {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            if self.fail_next_restore && buf == b"\x1b[0m\x1b[?25h" {
                self.fail_next_restore = false;
                return Err(io::Error::new(
                    io::ErrorKind::WouldBlock,
                    "transient write failure",
                ));
            }
            self.inner.extend_from_slice(buf);
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    let mut backing = Vec::new();
    {
        let writer = FailRestoreOnce {
            inner: &mut backing,
            fail_next_restore: true,
        };
        let cfg = StyleConfig::truecolor(Theme::Dark);
        let mut guard = MotionGuard::new(writer, &cfg);
        guard.draw_frame(&["tick".into()]).expect("frame");
        let err = guard
            .finish()
            .expect_err("first restore should fail transiently");
        assert_eq!(err.kind(), io::ErrorKind::WouldBlock);
        // `finish` consumed `guard`, so `Drop` ran right after the error and
        // retried restoration against the recovered writer.
    }

    let out = String::from_utf8(backing).expect("valid utf8");
    assert!(
        out.ends_with("\x1b[0m\x1b[?25h"),
        "Drop must restore cursor after failed finish, got: {out:?}"
    );
}

#[cfg(unix)]
#[test]
fn non_utf8_no_color_and_ci_values_still_force_plain_output() {
    use std::os::unix::ffi::OsStringExt;

    let non_utf8 = std::ffi::OsString::from_vec(vec![0xff, 0xfe]);
    let tty = |env: &EnvSnapshot| StyleConfig::detect_from(env, true);

    let no_color = tty(&EnvSnapshot {
        no_color: Some(non_utf8.clone()),
        term: Some("xterm-256color".into()),
        ..EnvSnapshot::default()
    });
    assert!(
        !no_color.allows_color(),
        "non-UTF-8 NO_COLOR must disable color"
    );
    assert!(
        !no_color.allows_animation(),
        "non-UTF-8 NO_COLOR must disable animation"
    );

    let ci = tty(&EnvSnapshot {
        ci: Some(non_utf8),
        term: Some("xterm-256color".into()),
        ..EnvSnapshot::default()
    });
    assert!(!ci.allows_color(), "non-UTF-8 CI must disable color");
    assert!(
        !ci.allows_animation(),
        "non-UTF-8 CI must disable animation"
    );
}

#[test]
fn motion_guard_counts_wrapped_demo_rows_at_widths_41_40_and_20() {
    let cfg = StyleConfig::truecolor(Theme::Dark);
    let frame0 = build_motion_demo_frame(&cfg, 0, 20);
    let frame1 = build_motion_demo_frame(&cfg, 1, 20);

    // The ASCII demo frames are 26, 40, and 47 columns wide.
    // At 45, 41, and 40 cols the third line wraps to 2 rows (total 4 -> rewind 3).
    // At 20 cols lines wrap to 2 + 2 + 3 = 7 rows (total 7 -> rewind 6).
    for &(cols, expected_rewind) in &[(45usize, 3usize), (41, 3), (40, 3), (20, 6)] {
        let mut buf = Vec::new();
        {
            let mut guard = MotionGuard::new(&mut buf, &cfg).with_width(cols);
            guard.draw_frame(&frame0).expect("frame 0");
            guard.draw_frame(&frame1).expect("frame 1");
            guard.finish().expect("finish");
        }
        let out = String::from_utf8(buf).expect("valid utf8");
        let needle = format!("\x1b[{expected_rewind}A\r\x1b[J");
        assert!(
            out.contains(&needle),
            "cols={cols}: expected rewind sequence {needle:?}, got: {out:?}"
        );
    }
}

#[test]
fn parse_stty_size_cols_handles_valid_and_invalid_inputs() {
    assert_eq!(motion::parse_stty_size_cols("24 80\n"), Some(80));
    assert_eq!(motion::parse_stty_size_cols("120 41\r\n"), Some(41));
    assert_eq!(motion::parse_stty_size_cols("40 20"), Some(20));
    assert_eq!(motion::parse_stty_size_cols("24 0\n"), None);
    assert_eq!(motion::parse_stty_size_cols("0 0"), None);
    assert_eq!(motion::parse_stty_size_cols("24"), None);
    assert_eq!(motion::parse_stty_size_cols(""), None);
    assert_eq!(motion::parse_stty_size_cols("garbage text"), None);
}

#[test]
fn parse_welcome_args_reports_bad_flags_and_sanitizes_control_chars() {
    use std::ffi::OsString;

    let base = StyleConfig::plain_unicode();

    // Happy path
    let (cfg, demo) = entry::parse_welcome_args(
        &[
            OsString::from("--theme"),
            OsString::from("light"),
            OsString::from("--ascii"),
            OsString::from("--demo"),
        ],
        base,
    )
    .expect("valid flags");
    assert_eq!(cfg.theme, Theme::Light);
    assert!(!cfg.unicode);
    assert!(demo);

    // Unknown flag
    let err = entry::parse_welcome_args(&[OsString::from("--bogus")], base).unwrap_err();
    assert_eq!(
        err,
        "error: unknown option '--bogus' for __welcome; supported options: --theme dark|light, --dark, --light, --ascii, --demo"
    );

    // Missing --theme value
    let err = entry::parse_welcome_args(&[OsString::from("--theme")], base).unwrap_err();
    assert_eq!(
        err,
        "error: missing value for --theme; supported options: --theme dark|light, --dark, --light, --ascii, --demo"
    );

    // Unknown --theme value
    let err =
        entry::parse_welcome_args(&[OsString::from("--theme"), OsString::from("sepia")], base)
            .unwrap_err();
    assert_eq!(
        err,
        "error: unknown --theme value 'sepia'; supported options: --theme dark|light, --dark, --light, --ascii, --demo"
    );

    // Adversarial control characters in bad flag stay single-line and ESC-free
    let err =
        entry::parse_welcome_args(&[OsString::from("--bad\x1b[31m\nline")], base).unwrap_err();
    assert!(!err.as_bytes().contains(&0x1b));
    assert!(!err.contains('\n'));
    assert!(err.contains("supported options: --theme dark|light, --dark, --light, --ascii, --demo"));
}

#[test]
fn motion_demo_frames_use_only_single_cell_ascii_glyphs() {
    let cfg = StyleConfig::truecolor(Theme::Dark);
    assert!(
        cfg.unicode,
        "precondition: the dark truecolor config allows Unicode"
    );
    for step in 0..=20 {
        for line in build_motion_demo_frame(&cfg, step, 20) {
            assert!(
                line.is_ascii(),
                "step={step}: animated demo frame must use single-cell ASCII glyphs, got {line:?}"
            );
        }
    }
}

#[test]
fn screen_rows_ignore_locale_for_ambiguous_glyphs() {
    // Block glyphs are East Asian Ambiguous. They count as one cell whatever
    // the shell locale says, so 24 of them occupy two rows at 20 columns.
    let line = "\u{2588}".repeat(24);
    assert_eq!(motion::line_screen_rows(&line, Some(20)), 2);
    // CJK ideographs are wide on every terminal.
    assert_eq!(
        motion::line_screen_rows(&"\u{6F22}".repeat(10), Some(20)),
        1
    );
}

/// Replay the demo stream on a screen of the given width where every character
/// takes one cell. Returns the final rows, the row where the cursor was hidden,
/// and how many cursor-up moves went above that row.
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
                    animation_start.get_or_insert(row);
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
                col = 0;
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
fn japanese_locale_demo_never_rewinds_above_the_animation_on_single_cell_screens() {
    // A Japanese shell locale does not make the terminal draw East Asian
    // Ambiguous glyphs two cells wide. Draw the demo below a stand-in for the
    // welcome card, replay it on a single-cell screen, and check that no
    // redraw moves above the animation or erases the lines before it.
    let cfg = StyleConfig::truecolor(Theme::Dark);
    for cols in [45usize, 41, 40, 31, 20] {
        let mut buf = Vec::new();
        buf.extend_from_slice(b"welcome card row 1\nwelcome card row 2\nWorkspace ready\n\n");
        {
            let mut guard = MotionGuard::new(&mut buf, &cfg).with_width(cols);
            for step in 0..=20 {
                let frame = build_motion_demo_frame(&cfg, step, 20);
                guard.draw_frame(&frame).expect("frame");
            }
            guard.finish().expect("finish");
        }
        let out = String::from_utf8(buf).expect("valid utf8");
        let (screen, animation_start, over_rewinds) = replay_single_cell_screen(&out, cols);
        assert!(
            animation_start >= 4,
            "cols={cols}: animation starts below the card, got {animation_start}"
        );
        assert_eq!(
            over_rewinds, 0,
            "cols={cols}: a redraw moved above the animation:\n{screen:#?}"
        );
        assert_eq!(
            &screen[..animation_start],
            &[
                "welcome card row 1",
                "welcome card row 2",
                "Workspace ready",
                ""
            ],
            "cols={cols}: output above the demo changed:\n{screen:#?}"
        );
    }
}
