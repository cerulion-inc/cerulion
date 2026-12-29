// SPDX-License-Identifier: AGPL-3.0-only
//! Design tokens: color palette, adaptive dark/light themes, and glyph sets.

use std::fmt;

/// A 24-bit sRGB color value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Rgb {
    /// Red channel (0..=255).
    pub r: u8,
    /// Green channel (0..=255).
    pub g: u8,
    /// Blue channel (0..=255).
    pub b: u8,
}

impl Rgb {
    /// Construct an [`Rgb`] color from its channels.
    #[must_use]
    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }

    /// Construct an [`Rgb`] color from a packed `0xRRGGBB` literal.
    #[must_use]
    pub const fn from_hex(hex: u32) -> Self {
        Self {
            r: ((hex >> 16) & 0xFF) as u8,
            g: ((hex >> 8) & 0xFF) as u8,
            b: (hex & 0xFF) as u8,
        }
    }

    /// Linearly interpolate between `self` (`t = 0.0`) and `other` (`t = 1.0`).
    #[must_use]
    pub fn lerp(self, other: Self, t: f32) -> Self {
        let clamped = if t.is_nan() { 0.0 } else { t.clamp(0.0, 1.0) };
        let mix = |a: u8, b: u8| -> u8 {
            let v = f32::from(a) + (f32::from(b) - f32::from(a)) * clamped;
            v.round().clamp(0.0, 255.0) as u8
        };
        Self {
            r: mix(self.r, other.r),
            g: mix(self.g, other.g),
            b: mix(self.b, other.b),
        }
    }

    /// Write the ANSI 24-bit foreground escape sequence for this color.
    pub fn write_fg(&self, out: &mut String) {
        use std::fmt::Write as _;
        let _ = write!(out, "\x1b[38;2;{};{};{}m", self.r, self.g, self.b);
    }

    /// Write the ANSI 24-bit background escape sequence for this color.
    pub fn write_bg(&self, out: &mut String) {
        use std::fmt::Write as _;
        let _ = write!(out, "\x1b[48;2;{};{};{}m", self.r, self.g, self.b);
    }
}

impl fmt::Display for Rgb {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "#{:02X}{:02X}{:02X}", self.r, self.g, self.b)
    }
}

/// Terminal background polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Theme {
    /// Dark terminal background (default).
    #[default]
    Dark,
    /// Light terminal background.
    Light,
}

impl Theme {
    /// Return the adaptive [`Palette`] for this theme.
    #[must_use]
    pub const fn palette(self) -> &'static Palette {
        match self {
            Self::Dark => &DARK_PALETTE,
            Self::Light => &LIGHT_PALETTE,
        }
    }
}

/// Base obsidian background token (`#0B0F17`).
pub const OBSIDIAN: Rgb = Rgb::from_hex(0x0B0F17);

/// Semantic color palette for one terminal theme.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Palette {
    /// Base obsidian surface color.
    pub obsidian: Rgb,
    /// Primary foreground text color.
    pub text: Rgb,
    /// Muted/secondary text color.
    pub muted: Rgb,
    /// Ember accent (warm primary brand accent).
    pub ember: Rgb,
    /// Cerulean accent (cool primary brand accent).
    pub cerulean: Rgb,
    /// Cyan accent (streaming / live telemetry).
    pub cyan: Rgb,
    /// Emerald accent (success / added).
    pub emerald: Rgb,
    /// Amber accent (warning / caution).
    pub amber: Rgb,
    /// Coral accent (error / removed / recording).
    pub coral: Rgb,
    /// Violet accent (metadata / secondary highlight).
    pub violet: Rgb,
}

impl Palette {
    /// Sample the four-stop brand progress gradient:
    /// ember -> cerulean -> cyan -> emerald.
    #[must_use]
    pub fn progress_gradient(&self, t: f32) -> Rgb {
        let clamped = if t.is_nan() { 0.0 } else { t.clamp(0.0, 1.0) };
        let stops = [self.ember, self.cerulean, self.cyan, self.emerald];
        let scaled = clamped * (stops.len() - 1) as f32;
        let idx = (scaled.floor() as usize).min(stops.len() - 2);
        let frac = scaled - idx as f32;
        stops[idx].lerp(stops[idx + 1], frac)
    }
}

/// Dark-terminal accent palette.
pub const DARK_PALETTE: Palette = Palette {
    obsidian: OBSIDIAN,
    text: Rgb::from_hex(0xE6EAF1),
    muted: Rgb::from_hex(0x7C879A),
    ember: Rgb::from_hex(0xFF7A1A),
    cerulean: Rgb::from_hex(0x3898FF),
    cyan: Rgb::from_hex(0x22D3EE),
    emerald: Rgb::from_hex(0x34D399),
    amber: Rgb::from_hex(0xFBBF24),
    coral: Rgb::from_hex(0xF87171),
    violet: Rgb::from_hex(0xA78BFA),
};

/// Light-terminal adaptive accent palette.
pub const LIGHT_PALETTE: Palette = Palette {
    obsidian: OBSIDIAN,
    text: Rgb::from_hex(0x1B2433),
    muted: Rgb::from_hex(0x5B6675),
    ember: Rgb::from_hex(0xD9560B),
    cerulean: Rgb::from_hex(0x005ACB),
    cyan: Rgb::from_hex(0x0E7490),
    emerald: Rgb::from_hex(0x0F8A5F),
    amber: Rgb::from_hex(0x9A6700),
    coral: Rgb::from_hex(0xCF222E),
    violet: Rgb::from_hex(0x6D4FD1),
};

/// Glyph table for Unicode or plain ASCII output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GlyphSet {
    /// Leading bullet for a step header (`●` or `*`).
    pub step_bullet: &'static str,
    /// Detail connector under a step header (`⎿` or `|_`).
    pub step_branch: &'static str,
    /// Four-frame sparkle spinner (`✶ ✢ ✽ ✻` or `- \ | /`).
    pub spinner: [&'static str; 4],
    /// Filled progress bar cell (`█` or `#`).
    pub bar_fill: &'static str,
    /// Empty progress bar cell (`░` or `-`).
    pub bar_empty: &'static str,
    /// Recording dot when lit (`●` or `*`).
    pub rec_on: &'static str,
    /// Recording dot when dim (`○` or `o`).
    pub rec_off: &'static str,
    /// Eight-level sparkline glyphs from lowest to highest.
    pub spark: [char; 8],
    /// Inline separator between metadata or shortcut items (`·` or `|`).
    pub dot: &'static str,
    /// Horizontal divider cell (`─` or `-`).
    pub rule: char,
}

/// Rich Unicode glyph set for UTF-8 capable terminals.
pub const UNICODE_GLYPHS: GlyphSet = GlyphSet {
    step_bullet: "●",
    step_branch: "⎿",
    spinner: ["✶", "✢", "✽", "✻"],
    bar_fill: "█",
    bar_empty: "░",
    rec_on: "●",
    rec_off: "○",
    spark: ['▁', '▂', '▃', '▄', '▅', '▆', '▇', '█'],
    dot: "·",
    rule: '─',
};

/// Pure 7-bit ASCII fallback glyph set.
pub const ASCII_GLYPHS: GlyphSet = GlyphSet {
    step_bullet: "*",
    step_branch: "|_",
    spinner: ["-", "\\", "|", "/"],
    bar_fill: "#",
    bar_empty: "-",
    rec_on: "*",
    rec_off: "o",
    spark: ['.', '_', '-', ':', '=', '+', '*', '#'],
    dot: "|",
    rule: '-',
};
