// SPDX-License-Identifier: AGPL-3.0-only
//! CLI for offline fleet qualification snapshots.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use cerulion_cli_engine::error::{CliError, CliResult};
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
    /// Compare saved local v2 --inputs runs without opening the listed files.
    ///
    /// A passing baseline is required. Differences describe history only.
    /// Exit 0 for a verified candidate (with --recovery: a verified return to
    /// the baseline build), 1 for blocked, 2 for invalid comparisons.
    Diff {
        /// Directory of a passing historical run.
        #[arg(long, value_name = "DIR", value_hint = clap::ValueHint::DirPath)]
        baseline: PathBuf,
        /// Directory of the historical run to diagnose.
        #[arg(long, value_name = "DIR", value_hint = clap::ValueHint::DirPath)]
        candidate: PathBuf,
        /// Check a third run after a rejected candidate. Show receipt claims, not device traces.
        #[arg(long, value_name = "DIR", value_hint = clap::ValueHint::DirPath)]
        recovery: Option<PathBuf>,
        /// Print one JSON comparison.
        #[arg(long)]
        json: bool,
    },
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

#[cfg(unix)]
fn diff(baseline: &Path, candidate: &Path, recovery: Option<&Path>, json: bool) -> ExitCode {
    let report = match cerulion_cli_engine::fleet::diff::compare_runs(baseline, candidate, recovery)
    {
        Ok(report) => report,
        Err(error) => {
            eprintln!("Cannot compare fleet snapshots: {error}");
            return ExitCode::from(2);
        }
    };
    print_verdict(
        &report,
        report.ok(),
        json.then(|| serde_json::to_string(&report)),
    )
}

#[cfg(unix)]
fn print_verdict(
    report: &impl std::fmt::Display,
    ok: bool,
    json: Option<serde_json::Result<String>>,
) -> ExitCode {
    match json {
        Some(Ok(line)) => println!("{line}"),
        Some(Err(error)) => {
            eprintln!("Cannot write fleet verdict: {error}");
            return ExitCode::from(2);
        }
        None => print!("{report}"),
    }
    if ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

#[cfg(not(unix))]
fn diff(_: &Path, _: &Path, _: Option<&Path>, _: bool) -> ExitCode {
    eprintln!("Cannot compare fleet snapshots: fleet diff requires Unix");
    ExitCode::from(2)
}

fn require_committed(path: &Path) -> CliResult<()> {
    let marker = path.with_file_name(".in-progress");
    match marker.symlink_metadata() {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
        Ok(_) => Err(CliError::Validation(format!(
            "Unresolved fleet snapshot: {} exists. Inspect the original job logs.",
            marker.display()
        ))),
    }
}

fn checked_snapshot(
    inventory: &Path,
    evidence: &Path,
    run_id: &str,
    build_id: &str,
) -> CliResult<cerulion_cli_engine::fleet::Report> {
    let committed = || {
        for path in [inventory, evidence] {
            require_committed(path)?;
            if path.is_symlink() {
                require_committed(&path.canonicalize()?)?;
            }
        }
        Ok::<_, CliError>(())
    };
    committed()?;
    let report = cerulion_cli_engine::fleet::check(inventory, evidence, run_id, build_id)?;
    committed()?;
    Ok(report)
}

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
                println!("{}", serde_json::json!({ "collector": id }));
                return ExitCode::SUCCESS;
            }
            FleetAction::Diff {
                baseline,
                candidate,
                recovery,
                json,
            } => return diff(&baseline, &candidate, recovery.as_deref(), json),
            FleetAction::Check {
                inventory,
                evidence,
                run_id,
                build_id,
                json,
            } => match checked_snapshot(&inventory, &evidence, &run_id, &build_id) {
                Ok(report) => (report, json),
                Err(e) => return super::exit_code_of(Err(e)),
            },
        };
        if json {
            if let Err(e) = serde_json::to_writer(std::io::stdout().lock(), &report) {
                eprintln!("Error: cannot write fleet report: {e}");
                return ExitCode::FAILURE;
            }
            println!();
        } else {
            print!("{report}");
        }
        if report.ok {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        }
    }
}
