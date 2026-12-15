// SPDX-License-Identifier: AGPL-3.0-only
//! Offline coverage of a reviewed fleet inventory for one run and build.

use crate::error::{CliError::Validation, CliResult};
use indexmap::IndexMap;
use serde::de::{
    value::MapAccessDeserializer, DeserializeOwned, IntoDeserializer, MapAccess, Visitor,
};
use serde::{Deserialize, Deserializer, Serialize};
use std::{fmt, path::Path};

#[cfg(unix)]
pub mod diff;
#[cfg(unix)]
mod snapshot;
#[cfg(unix)]
pub mod verify;

/// Hash the exact UTF-8 source embedded by the invoking CLI, as in command.json.
pub fn collector_id(source: &str) -> String {
    use sha2::{Digest, Sha256};
    hex::encode(Sha256::digest(source.as_bytes()))
}

// Derived structs also accept positional arrays. Require JSON objects without
// first collecting into a map, which would silently overwrite duplicate keys.
#[derive(Serialize)]
struct Object<T>(T);

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Object<T> {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct OnlyMap<T>(std::marker::PhantomData<T>);
        impl<'de, T: Deserialize<'de>> Visitor<'de> for OnlyMap<T> {
            type Value = Object<T>;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a JSON object")
            }

            fn visit_map<M: MapAccess<'de>>(self, map: M) -> Result<Self::Value, M::Error> {
                T::deserialize(MapAccessDeserializer::new(map)).map(Object)
            }
        }
        d.deserialize_map(OnlyMap(std::marker::PhantomData))
    }
}

fn read<T: DeserializeOwned>(path: &Path) -> CliResult<T> {
    let bytes = std::fs::read(path)
        .map_err(|e| Validation(format!("Cannot read {}: {e}", path.display())))?;
    let Object(value) = serde_json::from_slice(&bytes)
        .map_err(|e| Validation(format!("Invalid {}: {e}", path.display())))?;
    Ok(value)
}

fn keyword<'de, D: Deserializer<'de>, T: Deserialize<'de>>(d: D) -> Result<T, D::Error> {
    T::deserialize(String::deserialize(d)?.into_deserializer())
}

// Serde otherwise treats an explicit null like an absent field. Only v1 omits
// unit fields; only an unverified v2 receipt can carry a null observed_unit.
fn present<'de, D: Deserializer<'de>, T: Deserialize<'de>>(d: D) -> Result<Option<T>, D::Error> {
    T::deserialize(d).map(Some)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Inventory {
    version: u8,
    pairs: Vec<Object<Pair>>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Pair {
    #[serde(
        default,
        deserialize_with = "present",
        skip_serializing_if = "Option::is_none"
    )]
    unit: Option<String>,
    model: String,
    firmware: String,
    #[serde(deserialize_with = "keyword")]
    expect: Expect,
    // Do not expose reference labels in check summaries or fixture requests.
    #[serde(default, deserialize_with = "present", skip_serializing)]
    expected_decisions: Option<Vec<String>>,
}

#[derive(Deserialize, Serialize, Clone, Copy)]
#[serde(rename_all = "lowercase", deny_unknown_fields)]
enum Expect {
    Pass,
    Refuse,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Evidence {
    version: u8,
    receipts: Vec<Object<Receipt>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Receipt {
    job: String,
    run_id: String,
    build_id: String,
    #[serde(default, deserialize_with = "present")]
    unit: Option<String>,
    model: String,
    firmware: String,
    #[serde(default, deserialize_with = "present")]
    observed_unit: Option<Option<String>>,
    #[serde(deserialize_with = "Option::deserialize")]
    observed_model: Option<String>,
    #[serde(deserialize_with = "Option::deserialize")]
    observed_firmware: Option<String>,
    #[serde(deserialize_with = "keyword")]
    status: Status,
    #[serde(deserialize_with = "Option::deserialize")]
    commands: Option<u64>,
    #[serde(default, deserialize_with = "present")]
    decisions: Option<Vec<String>>,
}

#[derive(Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(rename_all = "lowercase", deny_unknown_fields)]
enum Status {
    Pass,
    Refuse,
    Fail,
    Unverified,
}

#[derive(Serialize, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "lowercase")]
enum State {
    Missing,
    Verified,
    Unverified,
    Failed,
}

impl State {
    fn name(self) -> &'static str {
        match self {
            Self::Missing => "missing",
            Self::Verified => "verified",
            Self::Unverified => "unverified",
            Self::Failed => "failed",
        }
    }
}

#[derive(Serialize)]
struct Check {
    #[serde(flatten)]
    pair: Pair,
    state: State,
    reason: String,
}

/// Coverage of the supplied run snapshot, in inventory order.
#[derive(Serialize)]
pub struct Report {
    version: u8,
    pub ok: bool,
    run_id: String,
    build_id: String,
    checks: Vec<Check>,
    errors: Vec<String>,
}

fn identifier(field: &str, value: &str) -> CliResult<()> {
    if !(1..=128).contains(&value.len())
        || !value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"_.-".contains(&b))
    {
        return Err(Validation(format!("Invalid {field}: expected 1 to 128 ASCII letters, digits, underscores, dots or hyphens")));
    }
    Ok(())
}

fn build_id(value: &str) -> CliResult<()> {
    if value.len() != 64
        || !value
            .bytes()
            .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
    {
        return Err(Validation(
            "Invalid build ID: expected 64 lowercase SHA256 hex digits".into(),
        ));
    }
    Ok(())
}

fn validate_unit(version: u8, unit: Option<&str>) -> CliResult<()> {
    match (version, unit) {
        (1, None) => Ok(()),
        (2, Some(unit)) => identifier("unit", unit),
        (1, Some(_)) => Err(Validation(
            "Version 1 is model-only. Use version 2 for unit evidence.".into(),
        )),
        _ => Err(Validation(
            "Version 2 requires unit on every inventory entry and receipt.".into(),
        )),
    }
}

fn unit_prefix(unit: Option<&str>) -> String {
    unit.map_or_else(String::new, |id| format!("unit {id}: "))
}

fn validate_labels(labels: &[String], allowed: bool) -> CliResult<()> {
    if !allowed || !(1..=64).contains(&labels.len()) {
        return Err(Validation(
            "Expected 1-64 decisions for a v2 pass case".into(),
        ));
    }
    for label in labels {
        identifier("decision", label)?;
        if label.len() > 64 || label.starts_with(['.', '-']) {
            return Err(Validation("Invalid public decision label".into()));
        }
    }
    Ok(())
}

impl Receipt {
    fn validate(&self, version: u8) -> CliResult<()> {
        identifier("job", &self.job)?;
        identifier("run_id", &self.run_id)?;
        build_id(&self.build_id)?;
        identifier("model", &self.model)?;
        identifier("firmware", &self.firmware)?;
        validate_unit(version, self.unit.as_deref())?;
        if let Some(labels) = &self.decisions {
            validate_labels(labels, version == 2 && self.status == Status::Pass)?;
        }
        if self.commands.is_none() && self.status != Status::Unverified {
            return Err(Validation(
                "Only an unverified job may have an unknown command count".into(),
            ));
        }
        if self.unit.is_some() != self.observed_unit.is_some() {
            return Err(Validation(format!(
                "Job {}: observed_unit is required in version 2 and forbidden in version 1",
                self.job
            )));
        }
        for (field, value) in [
            ("observed_model", &self.observed_model),
            ("observed_firmware", &self.observed_firmware),
        ]
        .into_iter()
        .chain(self.observed_unit.as_ref().map(|id| ("observed_unit", id)))
        {
            match value {
                Some(id) => identifier(field, id)?,
                None if self.status == Status::Unverified => (),
                None => {
                    return Err(Validation(format!(
                        "Job {} for {}{} {}: null {field} requires unverified status",
                        self.job,
                        unit_prefix(self.unit.as_deref()),
                        self.model,
                        self.firmware
                    )))
                }
            }
        }
        Ok(())
    }

    fn verdict(&self, expect: Expect, run: &str, build: &str, duplicate: bool) -> (State, String) {
        let fail = |reason: &str| (State::Failed, format!("Job {}: {reason}", self.job));
        if duplicate {
            return fail("Repeated job");
        }
        if self.run_id != run {
            return fail(&format!("Stale run {}", self.run_id));
        }
        if self.build_id != build {
            return fail(&format!("Stale build {}", self.build_id));
        }
        if let (Some(unit), Some(Some(observed))) = (&self.unit, &self.observed_unit) {
            if unit != observed {
                return fail(&format!("Observed unit {observed}, expected {unit}"));
            }
        }
        let model = self.observed_model.as_deref();
        let firmware = self.observed_firmware.as_deref();
        if model.is_some_and(|m| m != self.model) || firmware.is_some_and(|f| f != self.firmware) {
            return fail(&format!(
                "Observed {} {}",
                model.unwrap_or("?"),
                firmware.unwrap_or("?")
            ));
        }
        match (expect, self.status, self.commands) {
            (_, Status::Fail, _) => fail("Qualification failed"),
            (_, Status::Unverified, _) => (
                State::Unverified,
                format!("Job {}: Unverified. Command count unknown", self.job),
            ),
            (Expect::Pass, Status::Refuse, _) => fail("Refused instead of passing"),
            (Expect::Refuse, Status::Pass, _) => fail("Passed instead of refusing"),
            (_, _, None) => fail("Missing command count"),
            (Expect::Pass, Status::Pass, Some(0)) => fail("Passed without commands"),
            (Expect::Pass, Status::Pass, _) => (State::Verified, "Passed with commands".into()),
            (Expect::Refuse, Status::Refuse, Some(0)) => {
                (State::Verified, "Refused without commands".into())
            }
            (Expect::Refuse, Status::Refuse, Some(n)) => {
                fail(&format!("Refused but issued commands: {n}"))
            }
        }
    }
}

fn require_committed(path: &Path) -> CliResult<()> {
    let marker = path.with_file_name(".in-progress");
    match marker.symlink_metadata() {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
        Ok(_) => Err(Validation(format!(
            "Unresolved fleet snapshot: {} exists. Inspect the original job logs.",
            marker.display()
        ))),
    }
}

/// Check the two named files against independently supplied run and build IDs.
pub fn check(inventory: &Path, evidence: &Path, run: &str, build: &str) -> CliResult<Report> {
    identifier("run ID", run)?;
    build_id(build)?;
    let committed = || {
        for path in [inventory, evidence] {
            require_committed(path)?;
            if path.is_symlink() {
                require_committed(&path.canonicalize()?)?;
            }
        }
        CliResult::Ok(())
    };
    committed()?;
    let report = evaluate(read(inventory)?, &read(evidence)?, run, build)?;
    committed()?;
    Ok(report)
}

fn evaluate(
    inventory: Inventory,
    evidence: &Evidence,
    run: &str,
    build: &str,
) -> CliResult<Report> {
    let version = inventory.version;
    if !matches!(version, 1 | 2) || evidence.version != version {
        return Err(Validation(format!(
            "Inventory v{version} and evidence v{} must use the same version (1 or 2)",
            evidence.version
        )));
    }
    if inventory.pairs.is_empty() {
        return Err(Validation(
            "Inventory must contain at least one pair".into(),
        ));
    }

    let mut rows = IndexMap::new();
    for Object(pair) in inventory.pairs {
        identifier("model", &pair.model)?;
        identifier("firmware", &pair.firmware)?;
        validate_unit(version, pair.unit.as_deref())?;
        if let Some(labels) = &pair.expected_decisions {
            validate_labels(labels, version == 2 && matches!(pair.expect, Expect::Pass))?;
        }
        let key = (pair.unit.clone(), pair.model.clone(), pair.firmware.clone());
        if rows.contains_key(&key) {
            return Err(Validation(format!(
                "Duplicate inventory pair: {}{} {}",
                unit_prefix(pair.unit.as_deref()),
                pair.model,
                pair.firmware
            )));
        }
        rows.insert(
            key,
            Check {
                pair,
                state: State::Missing,
                reason: "No receipt".into(),
            },
        );
    }

    let mut errors = Vec::new();
    let mut jobs = IndexMap::new();
    let mut unresolved = std::collections::HashSet::new();
    for Object(receipt) in &evidence.receipts {
        receipt.validate(version)?;
        if receipt.status == Status::Unverified {
            unresolved.extend(receipt.unit.as_deref());
            unresolved.extend(receipt.observed_unit.as_ref().and_then(Option::as_deref));
        }
        let count = jobs.entry(&receipt.job).or_insert(0usize);
        *count += 1;
        if *count == 2 {
            errors.push(format!("Repeated job: {}", receipt.job));
        }
    }
    for Object(receipt) in &evidence.receipts {
        let key = (
            receipt.unit.clone(),
            receipt.model.clone(),
            receipt.firmware.clone(),
        );
        let Some(row) = rows.get_mut(&key) else {
            errors.push(format!(
                "Job {}: Unknown pair {}{} {}",
                receipt.job,
                unit_prefix(receipt.unit.as_deref()),
                receipt.model,
                receipt.firmware
            ));
            continue;
        };
        let (mut state, mut reason) =
            receipt.verdict(row.pair.expect, run, build, jobs[&receipt.job] > 1);
        if let (State::Verified, Some(reference)) = (state, &row.pair.expected_decisions) {
            let actual = receipt.decisions.as_deref().unwrap_or_default();
            let mismatches: Vec<_> = (0..reference.len().max(actual.len()))
                .filter(|&i| reference.get(i) != actual.get(i))
                .map(|i| (i + 1).to_string())
                .collect();
            if !mismatches.is_empty() {
                state = State::Failed;
                reason = format!(
                    "Job {}: expected {} decisions, recorded {}; mismatched positions: {}",
                    receipt.job,
                    reference.len(),
                    actual.len(),
                    mismatches.join(", ")
                );
            }
        }
        if state > row.state {
            row.state = state;
            row.reason = reason;
        }
    }
    for row in rows.values_mut() {
        if let Some(unit) = &row.pair.unit {
            let action = match row.state {
                State::Verified => continue,
                State::Missing if !unresolved.contains(unit.as_str()) => "Run qualification",
                State::Failed if !unresolved.contains(unit.as_str()) => {
                    "Check the job and rerun qualification"
                }
                _ => "Inspect the job log and reconcile unfinished attempts",
            };
            row.reason.push_str(&format!(
                ". {action} for unit {unit}, {} {}",
                row.pair.model, row.pair.firmware
            ));
        }
    }
    Ok(Report {
        version,
        ok: errors.is_empty() && rows.values().all(|row| row.state == State::Verified),
        run_id: run.into(),
        build_id: build.into(),
        checks: rows.into_values().collect(),
        errors,
    })
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let result = if self.ok { "complete" } else { "incomplete" };
        let scope = if self.version == 1 {
            "v1 model-only"
        } else {
            "v2 per-unit"
        };
        writeln!(
            f,
            "Fleet snapshot ({scope}): run {} build {} ({result})",
            self.run_id, self.build_id
        )?;
        for row in &self.checks {
            let expect = match row.pair.expect {
                Expect::Pass => "pass",
                Expect::Refuse => "refuse",
            };
            let state = row.state.name();
            writeln!(
                f,
                "{}{} {} (expect {expect}): {state}. {}",
                unit_prefix(row.pair.unit.as_deref()),
                row.pair.model,
                row.pair.firmware,
                row.reason
            )?;
        }
        for error in &self.errors {
            writeln!(f, "Error: {error}")?;
        }
        Ok(())
    }
}
