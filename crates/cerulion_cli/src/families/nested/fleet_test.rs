// SPDX-License-Identifier: AGPL-3.0-only
//! Run an explicit CI test command against a version 2 inventory.

use super::NestedVerbs;
use crate::cli::VerbLogClass;
use crate::network_switch::{NetworkRefusal, SwitchEnv};
use clap::{ArgMatches, Command, FromArgMatches, Subcommand};
use std::ffi::OsString;
use std::path::PathBuf;
use std::process::ExitCode;

const PARENT: &str = "fleet";

#[derive(Subcommand)]
enum FleetTestAction {
    /// Print local build ID and input digests as JSON, without launching tests.
    ///
    /// Supply trusted inputs and the same literal argv as fleet test.
    /// This does not validate inventory coverage or verify a release.
    Fingerprint {
        /// JSON array of public source and fixture files relative to this list.
        #[arg(long, value_name = "FILE")]
        inputs: PathBuf,
        /// Nonsecret identity of the pinned test environment.
        #[arg(long)]
        runtime_id: String,
        /// Reviewed inventory.
        #[arg(long, default_value = "fleet.json")]
        inventory: PathBuf,
        /// Test argv to hash, never executed.
        #[arg(last = true, required = true, value_hint = clap::ValueHint::CommandWithArguments)]
        command: Vec<OsString>,
    },
    /// Run a trusted test command for each missing unit case (experimental).
    ///
    /// Requires Unix and Python 3. Only the command supplied after -- runs.
    /// Use an isolated CI fixture. A partial snapshot exits nonzero.
    Test(TestArgs),
}

#[derive(clap::Args)]
struct TestArgs {
    /// Fresh CI run ID. With --inputs, generate one or reuse it on resume.
    #[arg(long, allow_hyphen_values = true, required_unless_present = "inputs")]
    run_id: Option<String>,
    /// Lowercase SHA256 digest supplied by CI instead of --inputs.
    #[arg(long, required_unless_present = "inputs", conflicts_with = "inputs")]
    build_id: Option<String>,
    /// JSON array of public source and fixture files relative to this list.
    #[arg(long, value_name = "FILE", requires = "runtime_id")]
    inputs: Option<PathBuf>,
    /// Nonsecret identity of the pinned test environment, required with --inputs.
    #[arg(long, requires = "inputs")]
    runtime_id: Option<String>,
    /// Reviewed version 2 inventory.
    #[arg(long, default_value = "fleet.json")]
    inventory: PathBuf,
    /// New snapshot directory, or the existing one for --resume.
    #[arg(long, default_value = "qualification")]
    out: PathBuf,
    /// Continue missing cases on the same run, build, inventory and command.
    #[arg(long)]
    resume: bool,
    /// Select one unit (repeatable). Coverage still requires the whole inventory.
    #[arg(long, value_name = "NAME")]
    unit: Vec<String>,
    /// Maximum concurrent units (1 to 32). Use only with independent isolated CI fixtures.
    #[arg(long, default_value_t = 1, value_parser = clap::value_parser!(u8).range(1..=32))]
    jobs: u8,
    /// Per-case deadline in seconds (1 to 86400).
    #[arg(long, default_value_t = 300, value_parser = clap::value_parser!(u64).range(1..=86400))]
    timeout_seconds: u64,
    /// Test executable and literal arguments.
    #[arg(last = true, required = true, value_hint = clap::ValueHint::CommandWithArguments)]
    command: Vec<OsString>,
}

pub(crate) struct FleetTest;

impl NestedVerbs for FleetTest {
    fn parent(&self) -> &'static str {
        PARENT
    }

    fn commands(&self) -> Vec<Command> {
        super::derived_verbs::<FleetTestAction>()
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
        let action = FleetTestAction::from_arg_matches(matches).unwrap_or_else(|e| e.exit());
        super::super::exit_code_of(run(action))
    }
}

#[cfg(unix)]
fn python(mode: &str) -> std::process::Command {
    let mut python = std::process::Command::new("python3");
    python
        .args(["-I", "-S", "-B", "-c", include_str!("fleet_entry.py")])
        .arg(super::super::fleet::COLLECTOR)
        .arg(mode);
    python
}

#[cfg(unix)]
fn run(action: FleetTestAction) -> cerulion_cli_engine::error::CliResult<()> {
    use cerulion_cli_engine::error::CliError;
    use std::os::unix::process::CommandExt;

    let TestArgs {
        run_id,
        build_id,
        inputs,
        runtime_id,
        inventory,
        out,
        resume,
        unit,
        jobs,
        timeout_seconds,
        command,
    } = match action {
        FleetTestAction::Fingerprint {
            inputs,
            runtime_id,
            inventory,
            command,
        } => {
            let error = python("fingerprint")
                .arg(inventory)
                .arg(inputs)
                .arg(runtime_id)
                .args(command)
                .exec();
            return Err(CliError::Validation(format!(
                "Cannot start python3 for fleet fingerprint: {error}"
            )));
        }
        FleetTestAction::Test(args) => args,
    };
    let options = serde_json::json!({
        "run_id": run_id, "build_id": build_id, "runtime_id": runtime_id, "resume": resume,
        "unit": unit, "jobs": jobs, "timeout_seconds": timeout_seconds
    });
    let error = python("test")
        .arg(std::env::current_exe()?)
        .arg(inventory)
        .arg(out)
        .arg(inputs.unwrap_or_default())
        .arg(options.to_string())
        .args(command)
        .exec();
    Err(CliError::Validation(format!(
        "Cannot start python3 for fleet test: {error}"
    )))
}

#[cfg(not(unix))]
fn run(_: FleetTestAction) -> cerulion_cli_engine::error::CliResult<()> {
    Err(cerulion_cli_engine::error::CliError::Validation(
        "fleet test and fingerprint require Unix and Python 3".into(),
    ))
}
