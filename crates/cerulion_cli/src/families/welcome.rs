// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion __welcome`: hidden preview of the welcome card lockup and the
//! opt-in TTY motion engine.
//!
//! A verb family (see [`super`]): registered in [`super::FAMILIES`] like every
//! other top-level verb, but hidden from `--help` and from completion. The
//! preview takes no part in logging, telemetry, the network kill switch or the
//! login gate in any way a user can observe: it prints only the card.
//!
//! The tokens after `__welcome` are captured verbatim (hyphenated and
//! non-UTF-8 included) and handed to
//! [`cerulion_cli::term_style::run_internal_welcome`], which owns the preview
//! flags (`--theme dark|light`, `--dark`, `--light`, `--ascii`, `--demo`) and
//! prints one short error line to stderr before exiting 2 on anything else,
//! `--help` included.

use std::ffi::OsString;
use std::process::ExitCode;

use clap::{ArgMatches, Args, Command, FromArgMatches, Subcommand};

use super::VerbFamily;
use crate::cli::VerbLogClass;
use crate::network_switch::{NetworkRefusal, SwitchEnv};

#[derive(Subcommand)]
enum WelcomeCmd {
    /// Hidden preview of the welcome card and TTY motion engine.
    #[command(name = "__welcome", hide = true, disable_help_flag = true)]
    Welcome(WelcomeArgs),
}

#[derive(Args)]
struct WelcomeArgs {
    /// Preview options, parsed by the preview itself.
    #[arg(
        trailing_var_arg = true,
        allow_hyphen_values = true,
        hide = true,
        value_name = "OPTIONS"
    )]
    options: Vec<OsString>,
}

/// The hidden `__welcome` verb family.
pub(crate) struct Welcome;

impl VerbFamily for Welcome {
    fn name(&self) -> &'static str {
        cerulion_cli::term_style::INTERNAL_WELCOME_ARG
    }

    fn listed_after(&self) -> Option<&'static str> {
        None
    }

    fn command(&self) -> Command {
        super::derived_verb::<WelcomeCmd>()
    }

    fn log_class(&self, _matches: &ArgMatches) -> VerbLogClass {
        VerbLogClass::OneShot
    }

    /// A local preview that reaches no robot or daemon.
    fn network_refusal(&self, _matches: &ArgMatches, _env: &SwitchEnv) -> Option<NetworkRefusal> {
        None
    }

    fn needs_identity(&self, _matches: &ArgMatches) -> bool {
        false
    }

    fn run(&self, matches: &ArgMatches) -> ExitCode {
        let args = WelcomeArgs::from_arg_matches(matches).unwrap_or_else(|e| e.exit());
        cerulion_cli::term_style::run_internal_welcome(&args.options)
    }
}
