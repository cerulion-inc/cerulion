// SPDX-License-Identifier: AGPL-3.0-only
//! CLI for offline fleet qualification snapshots.

use std::path::PathBuf;
use std::process::ExitCode;

use cerulion_cli_engine::fleet::check;
use clap::{ArgMatches, Command, FromArgMatches, Subcommand};

use super::VerbFamily;
use crate::cli::VerbLogClass;
use crate::network_switch::{NetworkRefusal, SwitchEnv};

pub(super) const COLLECTOR: &str = include_str!("nested/cerulion_fleet.py");

#[derive(Subcommand)]
enum FleetCmd {
    /// Check fleet qualification snapshots offline (experimental)
    Fleet {
        #[command(subcommand)]
        action: FleetAction,
    },
}

#[derive(Subcommand)]
enum FleetAction {
    /// Print the embedded fleet test collector SHA256 as JSON without running a test.
    CollectorId,
    /// Check one qualification run and build (v1 model-only or v2 per-unit).
    ///
    /// Inventory and evidence must use the same version. Version 2 checks
    /// each unit independently, even when models and firmware match.
    /// Reads local files only. Does not authenticate receipts or authorize motion.
    Check {
        /// Reviewed JSON inventory of required pairs.
        #[arg(long)]
        inventory: PathBuf,
        /// JSON receipts from the qualification runner.
        #[arg(long)]
        evidence: PathBuf,
        /// Fresh run identifier assigned by the runner.
        #[arg(long, allow_hyphen_values = true)]
        run_id: String,
        /// Lowercase SHA256 digest of the tested inputs.
        #[arg(long)]
        build_id: String,
        /// Print the snapshot as a single JSON object.
        #[arg(long)]
        json: bool,
    },
}

pub(crate) struct Fleet;

impl VerbFamily for Fleet {
    fn name(&self) -> &'static str {
        "fleet"
    }

    fn listed_after(&self) -> Option<&'static str> {
        Some("doctor")
    }

    fn command(&self) -> Command {
        super::derived_verb::<FleetCmd>()
    }

    fn log_class(&self, _: &ArgMatches) -> VerbLogClass {
        VerbLogClass::OneShot
    }

    fn network_refusal(&self, _: &ArgMatches, _: &SwitchEnv) -> Option<NetworkRefusal> {
        None
    }

    fn needs_identity(&self, _: &ArgMatches) -> bool {
        false
    }

    fn run(&self, matches: &ArgMatches) -> ExitCode {
        let action = FleetAction::from_arg_matches(matches).unwrap_or_else(|e| e.exit());
        let (report, json) = match action {
            FleetAction::CollectorId => {
                let id = cerulion_cli_engine::fleet::collector_id(COLLECTOR);
                if let Err(error) = write_report(
                    &format_args!("{}\n", serde_json::json!({ "collector": id })),
                    None,
                ) {
                    eprintln!("Cannot write collector identity: {error}");
                    return ExitCode::FAILURE;
                }
                return ExitCode::SUCCESS;
            }
            FleetAction::Check {
                inventory,
                evidence,
                run_id,
                build_id,
                json,
            } => match check(&inventory, &evidence, &run_id, &build_id) {
                Ok(report) => (report, json),
                Err(e) => return super::exit_code_of(Err(e)),
            },
        };
        if let Err(e) = write_report(&report, json.then(|| serde_json::to_string(&report))) {
            eprintln!("Error: cannot write fleet report: {e}");
            return ExitCode::FAILURE;
        }
        if report.ok {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        }
    }
}

fn write_report(
    report: &impl std::fmt::Display,
    json: Option<serde_json::Result<String>>,
) -> std::io::Result<()> {
    use std::io::Write;
    let mut out = std::io::stdout().lock();
    if let Some(line) = json {
        writeln!(out, "{}", line?)?;
    } else {
        write!(out, "{report}")?;
    }
    out.flush()
}
