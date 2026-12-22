// SPDX-License-Identifier: AGPL-3.0-only
//! Minimal hidden entry point (`cerulion __welcome`) for previewing the welcome
//! card lockup and opt-in TTY motion engine. The verb itself is the hidden
//! `__welcome` family in the binary's command tree.

use std::ffi::OsString;
use std::io::{self, Write};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use super::components::{
    render_diff_hunk, ActionableError, DiffHunkLine, DiffLineKind, Shortcut, ShortcutStrip,
    StepBlock, StepStatus,
};
use super::detect::StyleConfig;
use super::lockup::render_lockup;
use super::motion::run_motion_demo;
use super::tokens::Theme;

/// Hidden subcommand token of the `__welcome` preview family.
pub const INTERNAL_WELCOME_ARG: &str = "__welcome";

/// Render the hidden `cerulion __welcome [options]` preview: the welcome card,
/// plus the optional `--demo` showcase. `args` are the tokens AFTER the
/// `__welcome` verb, which the hidden verb family in the binary's command tree
/// (`families::welcome`) has already parsed out.
///
/// Supported internal flags:
/// - `--theme dark|light` (also `--dark` / `--light`): override theme polarity
/// - `--ascii`: force 7-bit ASCII fallback glyphs
/// - `--demo`: showcase the shared primitives and opt-in TTY motion engine
///
/// Any other token, a missing or unknown `--theme` value, or a non-UTF-8
/// token exits 2 silently. Safety gates (`NO_COLOR`, `CI`, `TERM=dumb`,
/// non-TTY stdout) are ALWAYS enforced and can never be bypassed by these
/// flags.
pub fn run_internal_welcome(args: &[OsString]) -> ExitCode {
    let mut config = StyleConfig::detect_stdout();
    let mut demo = false;
    let mut idx = 0;

    while idx < args.len() {
        let Some(flag) = args[idx].to_str() else {
            return ExitCode::from(2);
        };
        match flag {
            "--dark" => config = config.with_theme(Theme::Dark),
            "--light" => config = config.with_theme(Theme::Light),
            "--theme" => {
                idx += 1;
                let Some(val) = args.get(idx).and_then(|s| s.to_str()) else {
                    return ExitCode::from(2);
                };
                if val.eq_ignore_ascii_case("dark") {
                    config = config.with_theme(Theme::Dark);
                } else if val.eq_ignore_ascii_case("light") {
                    config = config.with_theme(Theme::Light);
                } else {
                    return ExitCode::from(2);
                }
            }
            "--ascii" => config = config.with_ascii(),
            "--demo" => demo = true,
            _ => return ExitCode::from(2),
        }
        idx += 1;
    }

    let running = Arc::new(AtomicBool::new(true));
    if demo && config.allows_animation() {
        let stop = Arc::clone(&running);
        let _ = ctrlc::set_handler(move || {
            stop.store(false, Ordering::Relaxed);
        });
    }

    let mut stdout = io::stdout().lock();
    let result = if demo {
        render_demo(&config, &mut stdout, &running)
    } else {
        stdout
            .write_all(render_lockup(&config).as_bytes())
            .and_then(|()| stdout.flush())
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(_) => ExitCode::FAILURE,
    }
}

fn render_demo<W: Write>(
    config: &StyleConfig,
    out: &mut W,
    running: &AtomicBool,
) -> io::Result<()> {
    out.write_all(render_lockup(config).as_bytes())?;

    let step = StepBlock::new(
        StepStatus::Success,
        "Workspace ready",
        &["2 nodes compiled", "zero-copy SHM transport active"],
    );
    writeln!(out, "{}\n", step.render(config))?;

    run_motion_demo(config, out, running, 20, Duration::from_millis(75))?;
    if !running.load(Ordering::Relaxed) {
        return Ok(());
    }
    writeln!(out)?;

    let hunk = render_diff_hunk(
        config,
        &[
            DiffHunkLine::new(DiffLineKind::Header, "@@ graphs/robot.yaml @@"),
            DiffHunkLine::new(DiffLineKind::Context, "period_ms: 20"),
            DiffHunkLine::new(DiffLineKind::Removed, "backpressure: drop_oldest"),
            DiffHunkLine::new(DiffLineKind::Added, "backpressure: block"),
        ],
    );
    writeln!(out, "{hunk}\n")?;

    let err = ActionableError::new(
        "graph `robot` is not built",
        "node `planner` has no compiled cdylib in target/release",
        "cerulion node build planner",
    );
    writeln!(out, "{}\n", err.render(config))?;

    let shortcuts = [
        Shortcut::new("q", "quit"),
        Shortcut::new("/", "filter"),
        Shortcut::new("r", "record"),
        Shortcut::new("?", "help"),
    ];
    let strip = ShortcutStrip::new(&shortcuts);
    writeln!(out, "{}", strip.render(config))?;
    out.flush()
}
