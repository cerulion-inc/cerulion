// SPDX-License-Identifier: AGPL-3.0-only
//! Opt-in TTY motion engine: sparkle spinner, shimmer verbs, in-place redraw,
//! and RAII cursor restoration.
//!
//! Never animates and never emits ANSI escape sequences when
//! `!config.allows_animation()` (non-TTY, `NO_COLOR`, `CI`, `TERM=dumb`).

use std::io::{self, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use super::components::{push_colored, shimmer_text, ProgressBar, RecBadge, Sparkline};
use super::detect::StyleConfig;

/// Deterministic sparkle spinner + shimmer verb state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpinnerState<'a> {
    /// Action verb displayed beside the spinner (for example `"Building graph"`).
    pub verb: &'a str,
    /// Current animation tick index.
    pub tick: usize,
}

impl<'a> SpinnerState<'a> {
    /// Create a new [`SpinnerState`] at tick 0.
    #[must_use]
    pub const fn new(verb: &'a str) -> Self {
        Self { verb, tick: 0 }
    }

    /// Advance the animation tick by one frame.
    pub fn advance(&mut self) {
        self.tick = self.tick.wrapping_add(1);
    }

    /// Render the current spinner frame and shimmer verb.
    ///
    /// When `!config.allows_color()`, renders the plain glyph and plain verb
    /// with zero ANSI escape sequences.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let glyphs = config.glyphs();
        let palette = config.palette();
        let frame = glyphs.spinner[self.tick % glyphs.spinner.len()];

        let mut out = String::new();
        let frame_color = match self.tick % 4 {
            0 => palette.ember,
            1 => palette.cerulean,
            2 => palette.cyan,
            _ => palette.emerald,
        };
        push_colored(&mut out, config, frame_color, frame);
        out.push(' ');
        out.push_str(&shimmer_text(config, self.verb, self.tick));
        out
    }
}

/// RAII guard for in-place TTY animation.
///
/// When `config.allows_animation()` is `true`:
/// - Hides the cursor on first frame (`ESC[?25l`).
/// - Redraws multi-line frames in place using cursor-up and clear-line sequences.
/// - Restores the cursor (`ESC[?25h`) and resets attributes (`ESC[0m`) on
///   [`MotionGuard::finish`] or [`Drop`].
///
/// When `config.allows_animation()` is `false`:
/// - Emits ZERO ANSI escape sequences on construction, frame update, finish, or drop.
/// - Never moves the cursor or hides/shows it.
pub struct MotionGuard<W: Write> {
    writer: W,
    animate: bool,
    cursor_hidden: bool,
    last_rows: usize,
    max_cols: Option<usize>,
    newline_written: bool,
    finished: bool,
}

impl<W: Write> MotionGuard<W> {
    /// Create a new [`MotionGuard`] bound to `writer` and `config`.
    #[must_use]
    pub fn new(writer: W, config: &StyleConfig) -> Self {
        Self {
            writer,
            animate: config.allows_animation(),
            cursor_hidden: false,
            last_rows: 0,
            max_cols: None,
            newline_written: false,
            finished: false,
        }
    }

    /// Configure the terminal column width so wrapped lines are counted as
    /// multiple screen rows during in-place redraws.
    #[must_use]
    pub fn with_width(mut self, cols: usize) -> Self {
        self.max_cols = (cols > 0).then_some(cols);
        self
    }

    /// Whether this guard is actively animating in place.
    #[must_use]
    pub const fn is_animating(&self) -> bool {
        self.animate
    }

    /// Draw a frame of one or more lines.
    ///
    /// In animated TTY mode, rewinds over the previous frame's screen rows,
    /// clears from the cursor to the end of the screen (`ESC[J`) so shorter or
    /// previously wrapped frames leave no stale output behind, and redraws in
    /// place. In non-animated mode, this is a no-op so intermediate animation
    /// frames never pollute piped logs or CI output; callers should emit one
    /// final plain-text line via [`MotionGuard::write_plain_final`].
    pub fn draw_frame(&mut self, lines: &[String]) -> io::Result<()> {
        if !self.animate || lines.is_empty() {
            return Ok(());
        }

        if !self.cursor_hidden {
            self.writer.write_all(b"\x1b[?25l")?;
            self.cursor_hidden = true;
            self.newline_written = false;
            self.finished = false;
        }

        if self.last_rows > 0 {
            if self.last_rows > 1 {
                write!(self.writer, "\x1b[{}A", self.last_rows - 1)?;
            }
            self.writer.write_all(b"\r\x1b[J")?;
        }

        let mut total_rows = 0usize;
        for (idx, line) in lines.iter().enumerate() {
            self.writer.write_all(b"\x1b[2K")?;
            self.writer.write_all(line.as_bytes())?;
            if idx + 1 < lines.len() {
                self.writer.write_all(b"\n")?;
            }
            total_rows += line_screen_rows(line, self.max_cols);
        }
        self.writer.flush()?;
        self.last_rows = total_rows;
        Ok(())
    }

    /// Write a plain final summary when not animating (or after finalizing an
    /// animated run). Emits zero ANSI escape sequences of its own.
    pub fn write_plain_final(&mut self, lines: &[String]) -> io::Result<()> {
        for line in lines {
            self.writer.write_all(line.as_bytes())?;
            self.writer.write_all(b"\n")?;
        }
        self.writer.flush()
    }

    /// Finalize the animation cleanly: advance past the last frame, reset SGR
    /// attributes, and restore the terminal cursor.
    ///
    /// If writing or flushing fails, cleanup state remains armed so [`Drop`]
    /// retries cursor restoration once the guard leaves scope.
    pub fn finish(mut self) -> io::Result<()> {
        self.restore_inner()
    }

    fn restore_inner(&mut self) -> io::Result<()> {
        if self.finished {
            return Ok(());
        }
        if self.cursor_hidden {
            if self.last_rows > 0 && !self.newline_written {
                self.writer.write_all(b"\n")?;
                self.newline_written = true;
            }
            self.writer.write_all(b"\x1b[0m\x1b[?25h")?;
            self.writer.flush()?;
            self.cursor_hidden = false;
        }
        self.finished = true;
        Ok(())
    }
}

/// Count how many screen rows `line` occupies on a terminal of width `max_cols`,
/// ignoring ANSI CSI escape sequences.
fn line_screen_rows(line: &str, max_cols: Option<usize>) -> usize {
    match max_cols {
        Some(cols) => line
            .split('\n')
            .map(|seg| visible_char_count(seg).max(1).div_ceil(cols))
            .sum(),
        None => line.split('\n').count(),
    }
}

/// Query the current column width of standard output when it is a TTY.
///
/// Returns `None` when stdout is not a terminal or its width cannot be
/// determined. On Unix, queries the stdout file descriptor directly via
/// `stty size` so a separate controlling `/dev/tty` cannot mask stdout's PTY
/// width, falling back to the `COLUMNS` environment variable.
fn detect_stdout_width() -> Option<usize> {
    use std::io::IsTerminal;

    if !io::stdout().is_terminal() {
        return None;
    }
    #[cfg(unix)]
    if let Some(cols) = detect_stdout_width_unix() {
        return Some(cols);
    }
    detect_width_from_env()
}

#[cfg(unix)]
fn detect_stdout_width_unix() -> Option<usize> {
    use std::os::fd::AsFd;
    use std::process::{Command, Stdio};

    let stdout_fd = io::stdout().as_fd().try_clone_to_owned().ok()?;
    let out = Command::new("stty")
        .arg("size")
        .stdin(Stdio::from(stdout_fd))
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let text = std::str::from_utf8(&out.stdout).ok()?;
    parse_stty_size_cols(text)
}

pub(crate) fn parse_stty_size_cols(output: &str) -> Option<usize> {
    let mut parts = output.split_whitespace();
    let _rows: usize = parts.next()?.parse().ok()?;
    let cols: usize = parts.next()?.parse().ok()?;
    (cols > 0).then_some(cols)
}

fn detect_width_from_env() -> Option<usize> {
    std::env::var("COLUMNS")
        .ok()
        .and_then(|v| v.trim().parse::<usize>().ok())
        .filter(|&cols| cols > 0)
}

fn visible_char_count(input: &str) -> usize {
    let mut count = 0usize;
    let mut chars = input.chars().peekable();
    while let Some(ch) = chars.next() {
        if ch == '\x1b' && chars.peek() == Some(&'[') {
            chars.next();
            for c in chars.by_ref() {
                if ('@'..='~').contains(&c) {
                    break;
                }
            }
        } else {
            count += 1;
        }
    }
    count
}

impl<W: Write> Drop for MotionGuard<W> {
    fn drop(&mut self) {
        let _ = self.restore_inner();
    }
}

/// Render a deterministic snapshot of the motion showcase frame at `step` of `total_steps`.
#[must_use]
pub fn build_motion_demo_frame(
    config: &StyleConfig,
    step: usize,
    total_steps: usize,
) -> Vec<String> {
    let total = total_steps.max(1);
    let clamped_step = step.min(total);
    let frac = clamped_step as f32 / total as f32;

    let verb = if clamped_step < total / 3 {
        "Resolving graph topology"
    } else if clamped_step < (2 * total) / 3 {
        "Streaming shared-memory topics"
    } else {
        "Verifying deterministic replay"
    };

    let spinner = SpinnerState {
        verb,
        tick: clamped_step,
    };
    let bar = ProgressBar::new(frac, 24).with_label("pipeline");
    let rec = RecBadge::new(clamped_step.is_multiple_of(2), Some("session.mcap"));

    // Deterministic synthetic Hz telemetry curve for the live demo.
    let base: [f64; 16] = [
        48.2, 49.6, 50.1, 49.8, 50.4, 51.0, 50.2, 49.9, 50.6, 50.3, 49.7, 50.8, 50.5, 50.0, 50.2,
        50.4,
    ];
    let mut rotated = [0.0_f64; 16];
    for (i, slot) in rotated.iter_mut().enumerate() {
        *slot = base[(i + clamped_step) % base.len()];
    }
    let spark = Sparkline::new(&rotated);

    vec![
        spinner.render(config),
        bar.render(config),
        format!("{}   {}", rec.render(config), spark.render(config)),
    ]
}

/// Run the opt-in TTY motion showcase (shimmer, sparkle spinner, gradient
/// progress bar, pulsing `● REC`, and Hz sparkline).
///
/// - When `config.allows_animation()` is `true`, redraws in place over
///   `total_steps` frames spaced by `frame_delay`, stopping early if `running`
///   becomes `false` (for example on Ctrl-C) and always restoring the cursor.
/// - When `config.allows_animation()` is `false` (piped stdout, `NO_COLOR`,
///   `CI`, `TERM=dumb`), writes a single plain-text final summary with zero
///   ANSI escapes and returns immediately without sleeping.
pub fn run_motion_demo<W: Write>(
    config: &StyleConfig,
    writer: &mut W,
    running: &AtomicBool,
    total_steps: usize,
    frame_delay: Duration,
) -> io::Result<()> {
    let steps = total_steps.max(1);
    let mut guard = MotionGuard::new(writer, config);

    if !guard.is_animating() {
        let final_frame = build_motion_demo_frame(config, steps, steps);
        return guard.write_plain_final(&final_frame);
    }

    if let Some(cols) = detect_stdout_width() {
        guard = guard.with_width(cols);
    }

    for step in 0..=steps {
        if !running.load(Ordering::Relaxed) {
            break;
        }
        let frame = build_motion_demo_frame(config, step, steps);
        guard.draw_frame(&frame)?;
        if step < steps && !frame_delay.is_zero() {
            std::thread::sleep(frame_delay);
        }
    }

    guard.restore_inner()
}
