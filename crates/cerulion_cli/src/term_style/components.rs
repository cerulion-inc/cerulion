// SPDX-License-Identifier: AGPL-3.0-only
//! Shared terminal UI primitives.
//!
//! Every primitive honors [`StyleConfig`]:
//! - When `!config.allows_color()`, emits zero ANSI escape bytes (`0x1b`).
//! - When `!config.unicode`, uses pure 7-bit ASCII glyphs.

use std::fmt::Write as _;

use super::detect::StyleConfig;
use super::tokens::Rgb;

/// Wrap `text` in a 24-bit foreground color if `config.allows_color()`,
/// otherwise push `text` verbatim with zero ANSI escapes.
pub fn push_colored(out: &mut String, config: &StyleConfig, color: Rgb, text: &str) {
    if config.allows_color() {
        color.write_fg(out);
        out.push_str(text);
        out.push_str("\x1b[0m");
    } else {
        out.push_str(text);
    }
}

/// Push `text` with bold weight and a 24-bit foreground color when color is enabled.
pub fn push_bold_colored(out: &mut String, config: &StyleConfig, color: Rgb, text: &str) {
    if config.allows_color() {
        let _ = write!(
            out,
            "\x1b[1;38;2;{};{};{}m{}\x1b[0m",
            color.r, color.g, color.b, text
        );
    } else {
        out.push_str(text);
    }
}

/// Render `text` with a travelling highlight wave across its characters.
///
/// Used for shimmer verbs beside the sparkle spinner. When `!config.allows_color()`,
/// returns `text` untouched with zero ANSI escapes.
#[must_use]
pub fn shimmer_text(config: &StyleConfig, text: &str, phase: usize) -> String {
    if !config.allows_color() || text.is_empty() {
        return text.to_owned();
    }

    let palette = config.palette();
    let chars: Vec<char> = text.chars().collect();
    let span = chars.len() + 6;
    let peak = phase % span;
    let mut out = String::with_capacity(text.len() * 18);

    for (idx, ch) in chars.iter().enumerate() {
        let dist = idx.abs_diff(peak);
        let color = match dist {
            0 => palette.cyan,
            1 => palette.cerulean.lerp(palette.cyan, 0.65),
            2 => palette.cerulean,
            3 => palette.ember.lerp(palette.cerulean, 0.5),
            _ => palette.muted.lerp(palette.text, 0.65),
        };
        color.write_fg(&mut out);
        out.push(*ch);
    }
    out.push_str("\x1b[0m");
    out
}

/// Semantic status tone for a [`StepBlock`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepStatus {
    /// Neutral informational step (cerulean).
    Info,
    /// Active in-progress step (ember).
    Running,
    /// Completed step (emerald).
    Success,
    /// Warning step (amber).
    Warning,
    /// Failed step (coral).
    Error,
}

impl StepStatus {
    /// Resolve the accent color for this status in `config`'s active palette.
    #[must_use]
    pub const fn color(self, config: &StyleConfig) -> Rgb {
        let p = config.palette();
        match self {
            Self::Info => p.cerulean,
            Self::Running => p.ember,
            Self::Success => p.emerald,
            Self::Warning => p.amber,
            Self::Error => p.coral,
        }
    }
}

/// A `●` / `⎿` step block showing one action header and optional indented detail lines.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StepBlock<'a> {
    /// Status tone controlling the bullet color.
    pub status: StepStatus,
    /// Primary step headline.
    pub title: &'a str,
    /// Optional detail lines attached with `⎿` (or `|_` in ASCII mode).
    pub details: &'a [&'a str],
}

impl<'a> StepBlock<'a> {
    /// Create a new [`StepBlock`].
    #[must_use]
    pub const fn new(status: StepStatus, title: &'a str, details: &'a [&'a str]) -> Self {
        Self {
            status,
            title,
            details,
        }
    }

    /// Render the step block as a multi-line string without a trailing newline.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let glyphs = config.glyphs();
        let palette = config.palette();
        let mut out = String::new();

        push_colored(
            &mut out,
            config,
            self.status.color(config),
            glyphs.step_bullet,
        );
        out.push(' ');
        push_bold_colored(&mut out, config, palette.text, self.title);

        for detail in self.details {
            out.push('\n');
            out.push_str("  ");
            push_colored(&mut out, config, palette.muted, glyphs.step_branch);
            out.push(' ');
            push_colored(&mut out, config, palette.muted, detail);
        }

        out
    }
}

/// Gradient progress bar (ember -> cerulean -> cyan -> emerald) with percentage.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProgressBar<'a> {
    /// Completion ratio in `0.0..=1.0` (clamped; NaN treated as `0.0`).
    pub fraction: f32,
    /// Number of bar cells.
    pub width: usize,
    /// Optional label rendered before the bar.
    pub label: Option<&'a str>,
}

impl<'a> ProgressBar<'a> {
    /// Create a new [`ProgressBar`].
    #[must_use]
    pub const fn new(fraction: f32, width: usize) -> Self {
        Self {
            fraction,
            width,
            label: None,
        }
    }

    /// Attach a leading label to the progress bar.
    #[must_use]
    pub const fn with_label(mut self, label: &'a str) -> Self {
        self.label = Some(label);
        self
    }

    /// Render the progress bar on a single line.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let clamped = if self.fraction.is_nan() {
            0.0
        } else {
            self.fraction.clamp(0.0, 1.0)
        };
        let width = self.width.max(1);
        let filled = ((clamped * width as f32).round() as usize).min(width);
        let pct = (clamped * 100.0).round() as u8;

        let glyphs = config.glyphs();
        let palette = config.palette();
        let mut out = String::new();

        if let Some(label) = self.label {
            push_colored(&mut out, config, palette.text, label);
            out.push(' ');
        }

        if !config.unicode {
            out.push('[');
        }

        for i in 0..width {
            if i < filled {
                let t = if width <= 1 {
                    1.0
                } else {
                    i as f32 / (width - 1) as f32
                };
                let color = palette.progress_gradient(t);
                push_colored(&mut out, config, color, glyphs.bar_fill);
            } else {
                push_colored(&mut out, config, palette.muted, glyphs.bar_empty);
            }
        }

        if !config.unicode {
            out.push(']');
        }

        let pct_str = format!(" {pct:3}%");
        push_colored(&mut out, config, palette.text, &pct_str);
        out
    }
}

/// Pulsing `● REC` recording indicator badge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecBadge<'a> {
    /// Whether the pulse is currently on the bright phase.
    pub lit: bool,
    /// Optional suffix (for example a bag filename or elapsed duration).
    pub detail: Option<&'a str>,
}

impl<'a> RecBadge<'a> {
    /// Create a new [`RecBadge`].
    #[must_use]
    pub const fn new(lit: bool, detail: Option<&'a str>) -> Self {
        Self { lit, detail }
    }

    /// Render the recording badge.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let glyphs = config.glyphs();
        let palette = config.palette();
        let mut out = String::new();

        if !config.unicode {
            let tag = if self.lit { "[* REC]" } else { "[o REC]" };
            let color = if self.lit {
                palette.coral
            } else {
                palette.muted
            };
            push_bold_colored(&mut out, config, color, tag);
        } else {
            let dot = if self.lit {
                glyphs.rec_on
            } else {
                glyphs.rec_off
            };
            let dot_color = if self.lit {
                palette.coral
            } else {
                palette.coral.lerp(palette.muted, 0.55)
            };
            push_bold_colored(&mut out, config, dot_color, dot);
            out.push(' ');
            push_bold_colored(&mut out, config, palette.coral, "REC");
        }

        if let Some(detail) = self.detail {
            out.push(' ');
            push_colored(&mut out, config, palette.muted, detail);
        }

        out
    }
}

/// Compact Hz / rate sparkline (`▁▂▃▄▅▆▇█` or ASCII `._-:=+*#`).
#[derive(Debug, Clone, Copy)]
pub struct Sparkline<'a> {
    /// Ordered rate samples (for example in Hz).
    pub samples: &'a [f64],
    /// Optional unit label printed after the latest reading (for example `"Hz"`).
    pub unit: Option<&'a str>,
}

impl<'a> Sparkline<'a> {
    /// Create a new [`Sparkline`] from a slice of samples.
    #[must_use]
    pub const fn new(samples: &'a [f64]) -> Self {
        Self {
            samples,
            unit: Some("Hz"),
        }
    }

    /// Override or clear the trailing unit label.
    #[must_use]
    pub const fn with_unit(mut self, unit: Option<&'a str>) -> Self {
        self.unit = unit;
        self
    }

    /// Render the sparkline and latest rate readout.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let glyphs = config.glyphs();
        let palette = config.palette();
        let mut out = String::new();

        let finite: Vec<f64> = self
            .samples
            .iter()
            .copied()
            .map(|v| if v.is_finite() { v.max(0.0) } else { 0.0 })
            .collect();

        if finite.is_empty() {
            push_colored(&mut out, config, palette.muted, "-");
            if let Some(unit) = self.unit {
                let _ = write!(out, " 0.0 {unit}");
            }
            return out;
        }

        let min = finite.iter().copied().fold(f64::INFINITY, f64::min);
        let max = finite.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let span = max - min;

        for &val in &finite {
            let norm = if span <= f64::EPSILON {
                if val > 0.0 {
                    0.5
                } else {
                    0.0
                }
            } else {
                ((val - min) / span).clamp(0.0, 1.0)
            };
            let level = ((norm * 7.0).round() as usize).min(7);
            let ch = glyphs.spark[level];
            let color = palette.cerulean.lerp(palette.cyan, norm as f32);
            if config.allows_color() {
                color.write_fg(&mut out);
                out.push(ch);
            } else {
                out.push(ch);
            }
        }
        if config.allows_color() {
            out.push_str("\x1b[0m");
        }

        if let Some(unit) = self.unit {
            let latest = *finite.last().unwrap_or(&0.0);
            let readout = format!(" {latest:.1} {unit}");
            push_colored(&mut out, config, palette.text, &readout);
        }

        out
    }
}

/// Kind of line in an inline diff hunk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiffLineKind {
    /// Hunk header (`@@ ... @@`).
    Header,
    /// Unchanged context line (`  ...`).
    Context,
    /// Added line (`+ ...`, emerald).
    Added,
    /// Removed line (`- ...`, coral).
    Removed,
}

/// One line in an inline red/green diff hunk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DiffHunkLine<'a> {
    /// Line classification.
    pub kind: DiffLineKind,
    /// Line content without the leading `+` / `-` / ` ` sigil.
    pub text: &'a str,
}

impl<'a> DiffHunkLine<'a> {
    /// Construct a new [`DiffHunkLine`].
    #[must_use]
    pub const fn new(kind: DiffLineKind, text: &'a str) -> Self {
        Self { kind, text }
    }

    /// Render this diff line.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let palette = config.palette();
        let mut out = String::new();
        match self.kind {
            DiffLineKind::Header => {
                push_colored(&mut out, config, palette.violet, self.text);
            }
            DiffLineKind::Context => {
                let line = format!("  {}", self.text);
                push_colored(&mut out, config, palette.muted, &line);
            }
            DiffLineKind::Added => {
                let line = format!("+ {}", self.text);
                push_colored(&mut out, config, palette.emerald, &line);
            }
            DiffLineKind::Removed => {
                let line = format!("- {}", self.text);
                push_colored(&mut out, config, palette.coral, &line);
            }
        }
        out
    }
}

/// Render a slice of [`DiffHunkLine`]s joined by newlines.
#[must_use]
pub fn render_diff_hunk(config: &StyleConfig, lines: &[DiffHunkLine<'_>]) -> String {
    lines
        .iter()
        .map(|line| line.render(config))
        .collect::<Vec<_>>()
        .join("\n")
}

/// A single keybinding entry in a [`ShortcutStrip`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shortcut<'a> {
    /// Keycap text (for example `"q"`, `"Ctrl+C"`, `"/"`).
    pub key: &'a str,
    /// Short action description (for example `"quit"`, `"filter"`).
    pub label: &'a str,
}

impl<'a> Shortcut<'a> {
    /// Create a new [`Shortcut`].
    #[must_use]
    pub const fn new(key: &'a str, label: &'a str) -> Self {
        Self { key, label }
    }
}

/// Horizontal footer strip of keyboard shortcuts.
#[derive(Debug, Clone, Copy)]
pub struct ShortcutStrip<'a> {
    /// Shortcuts to render in order.
    pub items: &'a [Shortcut<'a>],
}

impl<'a> ShortcutStrip<'a> {
    /// Create a new [`ShortcutStrip`].
    #[must_use]
    pub const fn new(items: &'a [Shortcut<'a>]) -> Self {
        Self { items }
    }

    /// Render the shortcut strip on a single line.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let glyphs = config.glyphs();
        let palette = config.palette();
        let mut out = String::new();

        for (idx, item) in self.items.iter().enumerate() {
            if idx > 0 {
                out.push(' ');
                push_colored(&mut out, config, palette.muted, glyphs.dot);
                out.push(' ');
            }
            push_bold_colored(&mut out, config, palette.cerulean, item.key);
            out.push(' ');
            push_colored(&mut out, config, palette.muted, item.label);
        }

        out
    }
}

/// Actionable error grammar: what failed, why, and the exact next command to run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActionableError<'a> {
    /// Concise statement of what failed.
    pub what: &'a str,
    /// Root cause or diagnostic context.
    pub why: &'a str,
    /// Exact next command the user can copy and run.
    pub next_command: &'a str,
}

impl<'a> ActionableError<'a> {
    /// Construct a new [`ActionableError`].
    #[must_use]
    pub const fn new(what: &'a str, why: &'a str, next_command: &'a str) -> Self {
        Self {
            what,
            why,
            next_command,
        }
    }

    /// Render the error block with consistent visual hierarchy and zero ANSI
    /// escapes when color is disabled.
    #[must_use]
    pub fn render(&self, config: &StyleConfig) -> String {
        let glyphs = config.glyphs();
        let palette = config.palette();
        let mut out = String::new();

        push_bold_colored(&mut out, config, palette.coral, "error:");
        out.push(' ');
        push_bold_colored(&mut out, config, palette.text, self.what);

        out.push('\n');
        out.push_str("  ");
        push_colored(&mut out, config, palette.muted, glyphs.step_branch);
        out.push(' ');
        push_colored(&mut out, config, palette.muted, "why: ");
        push_colored(&mut out, config, palette.text, self.why);

        out.push('\n');
        out.push_str("  ");
        push_colored(&mut out, config, palette.muted, glyphs.step_branch);
        out.push(' ');
        push_colored(&mut out, config, palette.muted, "next: ");
        push_bold_colored(&mut out, config, palette.emerald, self.next_command);

        out
    }
}
