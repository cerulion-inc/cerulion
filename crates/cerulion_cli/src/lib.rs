// SPDX-License-Identifier: AGPL-3.0-only
//! Shared library surface for `cerulion_cli`.
//!
//! Currently exposes [`term_style`], the terminal palette, theme detection,
//! welcome card lockup, UI primitives, and opt-in TTY motion engine.

#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

pub mod term_style;
