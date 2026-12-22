// SPDX-License-Identifier: AGPL-3.0-only
//! Environment and TTY capability detection.
//!
//! Enforces the non-negotiable rule: ZERO ANSI escapes and ZERO animation
//! whenever stdout is not a TTY, `CI` is set, `NO_COLOR` is set to any
//! non-empty value, or `TERM=dumb`.

use std::ffi::OsString;
use std::io::IsTerminal;

use super::tokens::{GlyphSet, Palette, Theme, ASCII_GLYPHS, UNICODE_GLYPHS};

/// Color output capability resolved from the terminal environment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ColorCapability {
    /// Emit zero ANSI escape sequences.
    None,
    /// Emit 24-bit truecolor ANSI escape sequences.
    Truecolor,
}

/// Pure snapshot of the environment variables relevant to terminal styling.
///
/// Constructed from [`std::env::var_os`] in production or populated directly in
/// unit tests without mutating process-global state.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct EnvSnapshot {
    /// Value of `NO_COLOR`, kept as raw OS bytes: presence and emptiness are
    /// what matter, so a non-UTF-8 value must still count as set.
    pub no_color: Option<OsString>,
    /// Value of `CI`, kept as raw OS bytes for the same reason: any existing
    /// value, UTF-8 or not, means CI.
    pub ci: Option<OsString>,
    /// Value of `TERM`.
    pub term: Option<String>,
    /// Value of `COLORTERM`.
    pub colorterm: Option<String>,
    /// Value of `CERULION_THEME` (`dark` or `light`).
    pub cerulion_theme: Option<String>,
    /// Value of `COLORFGBG` (for example `15;0` or `0;15`).
    pub colorfgbg: Option<String>,
    /// Value of `LC_ALL`.
    pub lc_all: Option<String>,
    /// Value of `LC_CTYPE`.
    pub lc_ctype: Option<String>,
    /// Value of `LANG`.
    pub lang: Option<String>,
}

impl EnvSnapshot {
    /// Capture the relevant variables from the current process environment.
    #[must_use]
    pub fn from_process() -> Self {
        let get = |k: &str| std::env::var(k).ok();
        Self {
            // `var_os`, not `var`: `var` reports a non-UTF-8 value as an
            // error, which would make a set `NO_COLOR` or `CI` look absent.
            no_color: std::env::var_os("NO_COLOR"),
            ci: std::env::var_os("CI"),
            term: get("TERM"),
            colorterm: get("COLORTERM"),
            cerulion_theme: get("CERULION_THEME"),
            colorfgbg: get("COLORFGBG"),
            lc_all: get("LC_ALL"),
            lc_ctype: get("LC_CTYPE"),
            lang: get("LANG"),
        }
    }
}

/// Resolved terminal styling configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StyleConfig {
    /// Color capability (`None` or `Truecolor`).
    pub color: ColorCapability,
    /// Whether in-place TTY animation is permitted.
    pub animate: bool,
    /// Whether Unicode box/block/Braille glyphs are permitted.
    pub unicode: bool,
    /// Resolved dark or light terminal theme.
    pub theme: Theme,
}

impl StyleConfig {
    /// Detect styling capabilities for standard output.
    #[must_use]
    pub fn detect_stdout() -> Self {
        let env = EnvSnapshot::from_process();
        let is_tty = std::io::stdout().is_terminal();
        Self::detect_from(&env, is_tty)
    }

    /// Pure capability detection from an [`EnvSnapshot`] and TTY flag.
    #[must_use]
    pub fn detect_from(env: &EnvSnapshot, is_tty: bool) -> Self {
        let theme = detect_theme(env);
        let no_color = env.no_color.as_deref().is_some_and(|v| !v.is_empty());
        let in_ci = env.ci.is_some();
        let term_dumb = env
            .term
            .as_deref()
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("dumb"));

        let allow_ansi = is_tty && !no_color && !in_ci && !term_dumb;
        let unicode = detect_unicode(env, term_dumb);

        Self {
            color: if allow_ansi {
                ColorCapability::Truecolor
            } else {
                ColorCapability::None
            },
            animate: allow_ansi,
            unicode,
            theme,
        }
    }

    /// Construct an explicit truecolor TTY configuration (for tests or preview).
    #[must_use]
    pub const fn truecolor(theme: Theme) -> Self {
        Self {
            color: ColorCapability::Truecolor,
            animate: true,
            unicode: true,
            theme,
        }
    }

    /// Construct a plain Unicode configuration with zero ANSI escapes and no animation.
    #[must_use]
    pub const fn plain_unicode() -> Self {
        Self {
            color: ColorCapability::None,
            animate: false,
            unicode: true,
            theme: Theme::Dark,
        }
    }

    /// Construct a strict 7-bit ASCII configuration with zero ANSI escapes and no animation.
    #[must_use]
    pub const fn plain_ascii() -> Self {
        Self {
            color: ColorCapability::None,
            animate: false,
            unicode: false,
            theme: Theme::Dark,
        }
    }

    /// Return a copy of this configuration with an explicit theme override.
    ///
    /// Preserves all color, animation, and Unicode safety gates.
    #[must_use]
    pub const fn with_theme(mut self, theme: Theme) -> Self {
        self.theme = theme;
        self
    }

    /// Return a copy of this configuration with Unicode glyphs disabled (ASCII fallback).
    #[must_use]
    pub const fn with_ascii(mut self) -> Self {
        self.unicode = false;
        self
    }

    /// Whether ANSI color escape sequences may be emitted.
    #[must_use]
    pub const fn allows_color(&self) -> bool {
        matches!(self.color, ColorCapability::Truecolor)
    }

    /// Whether in-place TTY animation may run.
    #[must_use]
    pub const fn allows_animation(&self) -> bool {
        self.animate && self.allows_color()
    }

    /// Active color palette for the resolved theme.
    #[must_use]
    pub const fn palette(&self) -> &'static Palette {
        self.theme.palette()
    }

    /// Active glyph set (Unicode or ASCII fallback).
    #[must_use]
    pub const fn glyphs(&self) -> &'static GlyphSet {
        if self.unicode {
            &UNICODE_GLYPHS
        } else {
            &ASCII_GLYPHS
        }
    }
}

/// Resolve the dark/light theme from `CERULION_THEME` and `COLORFGBG`, defaulting to dark.
#[must_use]
pub fn detect_theme(env: &EnvSnapshot) -> Theme {
    if let Some(raw) = env.cerulion_theme.as_deref() {
        let trimmed = raw.trim();
        if trimmed.eq_ignore_ascii_case("light") {
            return Theme::Light;
        }
        if trimmed.eq_ignore_ascii_case("dark") {
            return Theme::Dark;
        }
    }

    if let Some(raw) = env.colorfgbg.as_deref() {
        if let Some(theme) = parse_colorfgbg(raw) {
            return theme;
        }
    }

    Theme::Dark
}

/// Parse a `COLORFGBG` string (`fg;bg` or `fg;...;bg`) into a [`Theme`].
///
/// Follows the standard xterm/rxvt/iTerm2 convention: the last semicolon-separated
/// ANSI color index is the background (`0..=6` or `8` => dark; `7` or `9..=15` => light).
#[must_use]
pub fn parse_colorfgbg(raw: &str) -> Option<Theme> {
    let last = raw.rsplit(';').next()?.trim();
    let bg: u8 = last.parse().ok()?;
    match bg {
        0..=6 | 8 => Some(Theme::Dark),
        7 | 9..=15 => Some(Theme::Light),
        _ => None,
    }
}

/// Determine whether UTF-8 glyphs are safe to emit.
fn detect_unicode(env: &EnvSnapshot, term_dumb: bool) -> bool {
    if term_dumb {
        return false;
    }
    let locale = env
        .lc_all
        .as_deref()
        .filter(|v| !v.is_empty())
        .or_else(|| env.lc_ctype.as_deref().filter(|v| !v.is_empty()))
        .or_else(|| env.lang.as_deref().filter(|v| !v.is_empty()));

    match locale {
        Some(loc) => {
            let upper = loc.to_ascii_uppercase();
            if upper == "C" || upper == "POSIX" {
                false
            } else {
                upper.contains("UTF-8") || upper.contains("UTF8")
            }
        }
        // Modern Unix/macOS terminals default to UTF-8 when locale vars are unset.
        None => true,
    }
}
