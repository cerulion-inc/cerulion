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
    /// Match protected launch events to approved cases and prepare one release for project review.
    Prepare {
        /// Independent CI plan with fingerprint.json, expected.json and events/.
        #[arg(long, value_hint = clap::ValueHint::DirPath)]
        plan: PathBuf,
        /// Closed run with inputs/, inventory.json, qualification/ and reports/.
        #[arg(long, value_hint = clap::ValueHint::DirPath)]
        source: PathBuf,
        /// New protected directory for release/ and ci.json, outside both inputs.
        #[arg(long)]
        output: PathBuf,
    },
    /// Produce a new four-stage register from protected CI approvals before transport.
    Seal {
        /// Closed, immutable producer exports (reference, proposal, rollback, restored).
        #[arg(long, value_hint = clap::ValueHint::DirPath)]
        exports: PathBuf,
        /// Separate, protected CI directory with a project-approved record per stage.
        #[arg(long, value_hint = clap::ValueHint::DirPath)]
        approvals: PathBuf,
        /// New file for the independent register, outside both directories.
        #[arg(long)]
        output: PathBuf,
    },
    /// Check a delivery against a trusted CI register without moving any files.
    ///
    /// Exit 0 for a verified selection, 1 for held, 2 for invalid or unresolved evidence.
    Receive {
        /// Received stage directories.
        #[arg(long, value_hint = clap::ValueHint::DirPath)]
        delivery: PathBuf,
        /// Independent CI register for this delivery.
        #[arg(long)]
        register: PathBuf,
        /// Select verified originals for held stages only. The delivery remains held.
        #[arg(long, value_hint = clap::ValueHint::DirPath)]
        vault: Option<PathBuf>,
        /// Check the four-stage maintenance cycle against this staged input tree.
        #[arg(long, requires = "active_inventory", conflicts_with = "vault", value_hint = clap::ValueHint::DirPath)]
        active_inputs: Option<PathBuf>,
        /// Bind the separate staged inventory to the restored release.
        #[arg(long, requires = "active_inputs")]
        active_inventory: Option<PathBuf>,
        /// Print a single JSON handoff.
        #[arg(long)]
        json: bool,
    },
    /// Reconcile one saved v2 --inputs run with independent CI requirements on Unix.
    ///
    /// Read local files only. Exit 0 for verified, 1 for per-case mismatches,
    /// 2 for an invalid archive or requirements.
    Verify {
        /// Curated release folder. Always checks both inventories, declared inputs and reports.
        #[arg(long, conflicts_with_all = ["qualification", "inputs", "inventory", "reports"],
              value_name = "DIR", value_hint = clap::ValueHint::DirPath)]
        release: Option<PathBuf>,
        /// Saved fleet test output directory for separate-file verification.
        #[arg(long, required_unless_present = "release", value_name = "DIR", value_hint = clap::ValueHint::DirPath)]
        qualification: Option<PathBuf>,
        /// Archived list of public files relative to the list itself.
        #[arg(long, required_unless_present = "release", value_name = "FILE")]
        inputs: Option<PathBuf>,
        /// Also bind the separately archived release inventory to the CI digest.
        #[arg(long, value_name = "FILE")]
        inventory: Option<PathBuf>,
        /// Trusted CI pins and expected public report fields.
        #[arg(long, value_name = "FILE")]
        requirements: PathBuf,
        /// Directory containing only <job>.json reports. Defaults to each job directory.
        #[arg(long, value_name = "DIR", value_hint = clap::ValueHint::DirPath)]
        reports: Option<PathBuf>,
        /// Print a single JSON verdict without observed values.
        #[arg(long)]
        json: bool,
    },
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
            FleetAction::Prepare {
                plan,
                source,
                output,
            } => {
                #[cfg(any(target_os = "linux", target_os = "macos"))]
                return match cerulion_cli_engine::fleet::verify::prepare(&plan, &source, &output) {
                    Ok(count) => {
                        println!("Prepared {count} jobs. Keep ci.json private. Project approval is still required.");
                        ExitCode::SUCCESS
                    }
                    Err(error) => {
                        eprintln!("Cannot prepare fleet release: {error}");
                        ExitCode::from(2)
                    }
                };
                #[cfg(not(any(target_os = "linux", target_os = "macos")))]
                {
                    let _ = (plan, source, output);
                    eprintln!("Cannot prepare fleet release: requires Linux or macOS");
                    return ExitCode::from(2);
                }
            }
            FleetAction::Seal {
                exports,
                approvals,
                output,
            } => {
                #[cfg(any(target_os = "linux", target_os = "macos"))]
                {
                    use cerulion_cli_engine::fleet::verify::delivery::seal;
                    return match seal(&exports, &approvals, &output) {
                        Ok(()) => {
                            println!("Created the four-stage CI register. Retain it separately from the exports.");
                            ExitCode::SUCCESS
                        }
                        Err(error) => {
                            eprintln!("Cannot seal fleet exports: {error}");
                            ExitCode::from(2)
                        }
                    };
                }
                #[cfg(not(any(target_os = "linux", target_os = "macos")))]
                {
                    let _ = (exports, approvals, output);
                    eprintln!("Cannot seal fleet exports: requires Linux or macOS");
                    return ExitCode::from(2);
                }
            }
            FleetAction::Receive {
                delivery,
                register,
                vault,
                active_inputs,
                active_inventory,
                json,
            } => {
                #[cfg(unix)]
                {
                    use cerulion_cli_engine::fleet::verify::delivery::receive;
                    let active = active_inputs.as_deref().zip(active_inventory.as_deref());
                    return match receive(&delivery, &register, vault.as_deref(), active) {
                        Ok(report) => print_verdict(
                            &report,
                            report.selection_ok,
                            json.then(|| serde_json::to_string(&report)),
                        ),
                        Err(error) => {
                            eprintln!("Cannot check delivery: {error}");
                            ExitCode::from(2)
                        }
                    };
                }
                #[cfg(not(unix))]
                {
                    let _ = (
                        delivery,
                        register,
                        vault,
                        active_inputs,
                        active_inventory,
                        json,
                    );
                    eprintln!("fleet receive requires Unix");
                    return ExitCode::from(2);
                }
            }
            FleetAction::Verify {
                release,
                qualification,
                inputs,
                requirements,
                inventory,
                reports,
                json,
            } => {
                #[cfg(unix)]
                {
                    use cerulion_cli_engine::fleet::verify;
                    let result = match (release, qualification, inputs) {
                        (Some(dir), None, None) => verify::release(&dir, &requirements),
                        (None, Some(dir), Some(list)) => verify::verify(
                            &dir,
                            &list,
                            &requirements,
                            inventory.as_deref(),
                            reports.as_deref(),
                        ),
                        _ => return ExitCode::from(2),
                    };
                    return match result {
                        Ok(report) => print_verdict(
                            &report,
                            report.ok,
                            json.then(|| serde_json::to_string(&report)),
                        ),
                        Err(error) => {
                            eprintln!("Cannot verify fleet evidence: {error}");
                            ExitCode::from(2)
                        }
                    };
                }
                #[cfg(not(unix))]
                {
                    let _ = (
                        release,
                        qualification,
                        inputs,
                        requirements,
                        inventory,
                        reports,
                        json,
                    );
                    eprintln!("Cannot verify fleet evidence: fleet verify requires Unix");
                    return ExitCode::from(2);
                }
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
