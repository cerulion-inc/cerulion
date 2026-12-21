// SPDX-License-Identifier: AGPL-3.0-only
//! Shared terminal styling system for `cerulion_cli`.
//!
//! Provides:
//! - Adaptive dark/light design tokens and ASCII fallback glyphs ([`tokens`])
//! - TTY, `NO_COLOR`, `CI`, `TERM=dumb`, and theme detection ([`detect`])
//! - The canonical #16 + #19 truecolor welcome card lockup ([`lockup`])
//! - Shared UI primitives: step blocks, gradient progress bar, pulsing REC
//!   badge, Hz sparkline, inline diff hunks, shortcut strip, shimmer text, and
//!   actionable errors ([`components`])
//! - Opt-in in-place TTY motion engine with RAII cursor restoration ([`motion`])
//! - Minimal hidden preview hook ([`entry`])

pub mod components;
pub mod detect;
pub mod entry;
pub mod lockup;
pub mod motion;
pub mod tokens;

#[cfg(test)]
mod tests;

pub use components::{
    render_diff_hunk, shimmer_text, ActionableError, DiffHunkLine, DiffLineKind, ProgressBar,
    RecBadge, Shortcut, ShortcutStrip, Sparkline, StepBlock, StepStatus,
};
pub use detect::{detect_theme, parse_colorfgbg, ColorCapability, EnvSnapshot, StyleConfig};
pub use entry::{maybe_handle_internal_welcome, INTERNAL_WELCOME_ARG};
pub use lockup::{
    decode_lockup_spec, map_char_to_ascii, render_lockup, render_lockup_with_version,
    DARK_LOCKUP_SPEC, LIGHT_LOCKUP_SPEC, LOCKUP_HEIGHT, LOCKUP_WIDTH,
};
pub use motion::{build_motion_demo_frame, run_motion_demo, MotionGuard, SpinnerState};
pub use tokens::{
    GlyphSet, Palette, Rgb, Theme, ASCII_GLYPHS, DARK_PALETTE, LIGHT_PALETTE, OBSIDIAN,
    UNICODE_GLYPHS,
};
