// SPDX-License-Identifier: AGPL-3.0-only
//! Build isolated fleet commands for a host to spawn or exec.

#[cfg(unix)]
use crate::error::{CliError::Validation, CliResult};
#[cfg(unix)]
use std::{ffi::OsString, path::Path, process::Command};

const SOURCE: &str = include_str!("cerulion_fleet.py");

/// SHA256 of the exact collector sent to Python and recorded in command.json.
pub fn id() -> String {
    use sha2::{Digest, Sha256};
    hex::encode(Sha256::digest(SOURCE.as_bytes()))
}

#[cfg(unix)]
fn python(mode: &str) -> Command {
    let mut process = Command::new("python3");
    process
        .args(["-I", "-S", "-B", "-c", include_str!("fleet_entry.py")])
        .arg(SOURCE)
        .arg(mode);
    process
}

/// Hash declared inputs and literal test argv without running the test.
#[cfg(unix)]
pub fn fingerprint(
    inventory: &Path,
    inputs: &Path,
    runtime_id: &str,
    command: &[OsString],
) -> Command {
    let mut process = python("fingerprint");
    process
        .arg(inventory)
        .arg(inputs)
        .arg(runtime_id)
        .args(command);
    process
}

/// Per-run collector settings. Paths and test argv remain native OS strings.
#[cfg(unix)]
#[derive(serde::Serialize)]
pub struct TestOptions {
    pub run_id: Option<String>,
    pub build_id: Option<String>,
    pub runtime_id: Option<String>,
    pub resume: bool,
    pub unit: Vec<String>,
    pub jobs: u8,
    pub timeout_seconds: u64,
}

/// Build a supervised collection using the given Cerulion executable for fleet checks.
#[cfg(unix)]
pub fn test(
    checker: &Path,
    inventory: &Path,
    out: &Path,
    inputs: Option<&Path>,
    options: TestOptions,
    command: &[OsString],
) -> CliResult<Command> {
    if !(1..=32).contains(&options.jobs) || !(1..=86400).contains(&options.timeout_seconds) {
        return Err(Validation("Invalid fleet job count or deadline".into()));
    }
    if inputs.is_some() != options.runtime_id.is_some()
        || inputs.is_some() == options.build_id.is_some()
        || (inputs.is_none() && options.run_id.is_none())
    {
        return Err(Validation(
            "Supply fleet inputs and runtime ID or CI run and build IDs".into(),
        ));
    }
    let settings = serde_json::to_string(&options)
        .map_err(|e| Validation(format!("Cannot encode fleet test options: {e}")))?;
    let mut process = python("test");
    process
        .arg(checker)
        .arg(inventory)
        .arg(out)
        .arg(inputs.unwrap_or_else(|| Path::new("")))
        .arg(settings)
        .args(command);
    Ok(process)
}
