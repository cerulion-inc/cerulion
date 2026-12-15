// SPDX-License-Identifier: AGPL-3.0-only
//! Reconcile immutable local qualification archives with independently retained CI requirements.

use super::snapshot::{committed, directory, file_hashes, member, snapshot, FLAGS};
use super::{build_id, identifier, present, Expect, Object, Pair, Receipt, State};
use crate::error::{CliError::Validation, CliResult};
use rustix::fs::{openat, Dir, Mode, OFlags};
use serde::de::{MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};
use sha2::Digest;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::fs::File;
use std::io::Read;
use std::os::unix::fs::MetadataExt;
use std::path::Path;

pub mod delivery;
#[cfg(any(target_os = "linux", target_os = "macos"))]
mod prepare;
#[cfg(any(target_os = "linux", target_os = "macos"))]
pub use prepare::prepare;

// Preserve types and reject duplicate keys at every level. Do not round a
// decimal or out-of-range integer into a match with an approved measurement.
type Fields = BTreeMap<String, Public>;

#[derive(Deserialize, Serialize, PartialEq)]
#[serde(untagged, deny_unknown_fields)]
enum Public {
    Null,
    Bool(bool),
    Count(u64),
    Negative(i64),
    Text(String),
    List(Vec<Public>),
    Map(#[serde(deserialize_with = "fields")] Fields),
}

fn fields<'de, D: Deserializer<'de>>(d: D) -> Result<Fields, D::Error> {
    struct Unique;
    impl<'de> Visitor<'de> for Unique {
        type Value = Fields;
        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("unique JSON fields")
        }
        fn visit_map<M: MapAccess<'de>>(self, mut map: M) -> Result<Fields, M::Error> {
            let mut values = Fields::new();
            while let Some((key, value)) = map.next_entry()? {
                if values.insert(key, value).is_some() {
                    return Err(serde::de::Error::custom("duplicate field"));
                }
            }
            Ok(values)
        }
    }
    d.deserialize_map(Unique)
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Requirements {
    version: u8,
    run_id: String,
    build_id: String,
    inventory_sha256: String,
    #[serde(deserialize_with = "file_hashes")]
    files: BTreeMap<String, String>,
    session_field: String,
    unit_field: String,
    model_field: String,
    firmware_field: String,
    #[serde(
        default,
        deserialize_with = "present",
        skip_serializing_if = "Option::is_none"
    )]
    decisions_field: Option<String>,
    cases: Vec<Object<Case>>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Case {
    unit: String,
    model: String,
    firmware: String,
    job: String,
    commands: u64,
    #[serde(deserialize_with = "fields")]
    fields: Fields,
}

impl Case {
    fn pinned_decisions(&self, ci: &Requirements) -> CliResult<Option<Vec<String>>> {
        let Some(pin) = ci
            .decisions_field
            .as_ref()
            .and_then(|key| self.fields.get(key))
        else {
            return Ok(None);
        };
        let invalid = || Validation("Expected a CI decision array of public labels".into());
        let Public::List(values) = pin else {
            return Err(invalid());
        };
        let labels = values
            .iter()
            .map(|v| match v {
                Public::Text(label) => Ok(label.clone()),
                _ => Err(invalid()),
            })
            .collect::<CliResult<Vec<_>>>()?;
        super::validate_labels(&labels, true)?;
        Ok(Some(labels))
    }
}

impl Requirements {
    fn validate(&self) -> CliResult<()> {
        identifier("required run ID", &self.run_id)?;
        build_id(&self.build_id)?;
        build_id(&self.inventory_sha256)?;
        for digest in self.files.values() {
            build_id(digest).map_err(|_| Validation("Invalid CI file SHA256 digest".into()))?;
        }
        let public = regex::Regex::new(r"^[A-Za-z_][A-Za-z0-9_.-]{0,63}$").unwrap();
        let mut mapped = BTreeSet::new();
        for name in [
            &self.session_field,
            &self.unit_field,
            &self.model_field,
            &self.firmware_field,
        ]
        .into_iter()
        .chain(&self.decisions_field)
        {
            if !public.is_match(name) || !mapped.insert(name) {
                return Err(Validation(
                    "Supply distinct public report field names".into(),
                ));
            }
        }
        let mut jobs = BTreeSet::new();
        let mut keys = BTreeSet::new();
        if self.version != 1 || self.cases.is_empty() || self.files.is_empty() {
            return Err(Validation(
                "Expected version 1 requirements with cases and files".into(),
            ));
        }
        for Object(c) in &self.cases {
            identifier("required unit", &c.unit)?;
            identifier("required model", &c.model)?;
            identifier("required firmware", &c.firmware)?;
            if c.job.len() != 32
                || !c
                    .job
                    .bytes()
                    .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
                || !jobs.insert(&c.job)
                || !keys.insert((&c.unit, &c.model, &c.firmware))
                || c.fields.is_empty()
                || c.fields.keys().any(|k| {
                    !public.is_match(k)
                        || (mapped.contains(k) && Some(k) != self.decisions_field.as_ref())
                })
            {
                return Err(Validation(
                    "Require unique cases and job IDs, and separate public fields".into(),
                ));
            }
        }
        Ok(())
    }
}

/// A redacted, inventory-ordered verdict. No observations or log contents.
#[derive(Serialize)]
pub struct Verification {
    version: u8,
    pub ok: bool,
    #[serde(flatten)]
    release: Option<ReleaseStamp>,
    checks: Vec<Unit>,
    errors: Vec<String>,
}

#[derive(Serialize)]
struct ReleaseStamp {
    run_id: String,
    build_id: String,
}

#[derive(Serialize)]
struct Unit {
    unit: String,
    model: String,
    firmware: String,
    mismatches: Vec<String>,
    // Keep the existing fleet verify wire format. The delivery handoff uses
    // these locations to point to the affected session without payloads.
    #[serde(skip)]
    locations: BTreeMap<String, String>,
}

impl fmt::Display for Verification {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Fleet evidence: {}",
            if self.ok { "verified" } else { "blocked" }
        )?;
        if let Some(stamp) = &self.release {
            writeln!(f, "Run {} build {}", stamp.run_id, stamp.build_id)?;
        }
        for error in &self.errors {
            writeln!(f, "Check {error}")?;
        }
        for row in &self.checks {
            write!(f, "unit {} {} {}: ", row.unit, row.model, row.firmware)?;
            if row.mismatches.is_empty() {
                writeln!(f, "verified")?;
            } else {
                writeln!(f, "check {}", row.mismatches.join(", "))?;
            }
        }
        Ok(())
    }
}

fn child(dir: &File, name: &str) -> CliResult<File> {
    openat(dir, name, FLAGS | OFlags::DIRECTORY, Mode::empty())
        .map(File::from)
        .map_err(|_| Validation("Expected a directory without links".into()))
}

fn named_file(path: &Path) -> CliResult<(File, Vec<u8>)> {
    let bad = || Validation("Expected a named regular file".into());
    let parent = path.parent().ok_or_else(bad)?;
    let dir = directory(if parent.as_os_str().is_empty() {
        Path::new(".")
    } else {
        parent
    })?;
    let bytes = member(&dir, path.file_name().ok_or_else(bad)?)?;
    Ok((dir, bytes))
}

fn file_digest(mut file: File) -> CliResult<[u8; 32]> {
    let mut digest = sha2::Sha256::default();
    let mut buf = [0; 8192];
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            break;
        }
        digest.update(&buf[..n]);
    }
    Ok(digest.finalize().into())
}

// Only CI-pinned names that already passed the collector's relative name
// checks in snapshot() can reach openat. Never traverse a saved command.
fn check_inputs(
    path: &Path,
    ci: &Requirements,
    release: bool,
    reference: Option<&Requirements>,
) -> CliResult<()> {
    let (root, bytes) = named_file(path)?;
    let list: Vec<String> =
        serde_json::from_slice(&bytes).map_err(|_| Validation("Invalid --inputs list".into()))?;
    if list.len() != ci.files.len()
        || list.iter().collect::<BTreeSet<_>>() != ci.files.keys().collect()
    {
        return Err(Validation("Input list differs from requirements".into()));
    }
    if release {
        check_release_files(&root, ci)?;
    }
    let private = regex::Regex::new(
        r"(?i)(^|/)(credentials?|secrets?|id_rsa|id_ed25519)([./]|$)|\.(key|pem|p12)$",
    )
    .unwrap();
    let mut seen = BTreeSet::new();
    for (name, hash) in &ci.files {
        if private.is_match(name) {
            return Err(Validation("Only public inputs are supported".into()));
        }
        let mut parts = name.split('/');
        let leaf = parts.next_back().expect("nonempty validated path");
        let dir = parts.try_fold(root.try_clone()?, |dir, p| child(&dir, p))?;
        let file = super::snapshot::regular(&dir, leaf)?;
        let meta = file.metadata()?;
        if !seen.insert((meta.dev(), meta.ino())) {
            return Err(Validation(format!("Repeated input: {name}")));
        }
        let actual = hex::encode(file_digest(file)?);
        if actual != *hash {
            if let Some(prior) = reference {
                let origin = if prior.files.get(name) == Some(&actual) {
                    "matches reference and rollback"
                } else {
                    "matches neither reference nor restoration"
                };
                return Err(Validation(format!(
                    "Active input {name} differs from restoration; file content {origin}"
                )));
            }
            return Err(Validation(format!("Repeated or changed input: {name}")));
        }
    }
    Ok(())
}

// Descend only through names already pinned in the independent manifest.
fn check_release_files(root: &File, ci: &Requirements) -> CliResult<()> {
    let mut tree: BTreeMap<&str, BTreeSet<String>> = BTreeMap::new();
    tree.entry("").or_default().insert("inputs.json".into());
    for name in ci.files.keys() {
        if name == "inputs.json" {
            return Err(Validation("Manifest cannot list itself".into()));
        }
        let mut path = name.as_str();
        loop {
            let (parent, leaf) = path.rsplit_once('/').unwrap_or(("", path));
            tree.entry(parent).or_default().insert(leaf.to_owned());
            if parent.is_empty() {
                break;
            }
            path = parent;
        }
    }
    for (parent, expected) in tree {
        let dir = parent
            .split('/')
            .filter(|s| !s.is_empty())
            .try_fold(root.try_clone()?, |dir, p| child(&dir, p))?;
        if names(&dir)? != expected {
            return Err(Validation("Missing or unlisted release inputs".into()));
        }
    }
    Ok(())
}

fn names(dir: &File) -> CliResult<BTreeSet<String>> {
    let bad = || Validation("Cannot enumerate evidence directory".into());
    let mut names = BTreeSet::new();
    for entry in Dir::read_from(dir).map_err(|_| bad())? {
        let entry = entry.map_err(|_| bad())?;
        let name = entry.file_name().to_str().map_err(|_| bad())?;
        if !matches!(name, "." | "..") {
            names.insert(name.to_owned());
        }
    }
    Ok(names)
}

fn read(dir: &File, name: &str) -> Option<Public> {
    serde_json::from_slice(&member(dir, name).ok()?).ok()
}

fn text(s: &str) -> Public {
    Public::Text(s.to_owned())
}

impl Case {
    fn check_report(
        &self,
        dir: &File,
        ci: &Requirements,
        pair: &Pair,
        errors: &mut Vec<String>,
        locations: &mut BTreeMap<String, String>,
    ) {
        let Some(Public::Map(report)) = read(dir, &format!("{}.json", self.job)) else {
            errors.push("missing or invalid vendor report".into());
            return;
        };
        let mut check = |key: &str, value: &Public| {
            if report.get(key) != Some(value) {
                let field = format!("report.{key}");
                let mut location = format!("reports/{}.json", self.job);
                if let (Public::List(expected), Some(Public::List(actual))) =
                    (value, report.get(key))
                {
                    let mut changed = (0..expected.len().max(actual.len()))
                        .filter(|&i| expected.get(i) != actual.get(i));
                    let positions = changed
                        .by_ref()
                        .take(8)
                        .map(|i| (i + 1).to_string())
                        .collect::<Vec<_>>();
                    location.push_str("; positions (1-based): ");
                    location.push_str(&positions.join(", "));
                    if changed.next().is_some() {
                        location.push_str(", ...");
                    }
                }
                locations.insert(field.clone(), location);
                errors.push(field);
            }
        };
        for (key, value) in [
            (&ci.session_field, &self.job),
            (&ci.unit_field, &self.unit),
            (&ci.model_field, &self.model),
            (&ci.firmware_field, &self.firmware),
        ] {
            check(key, &text(value));
        }
        for (key, value) in &self.fields {
            if Some(key) != ci.decisions_field.as_ref() {
                check(key, value);
            }
        }
        match (&ci.decisions_field, &pair.expected_decisions) {
            (Some(key), Some(labels)) => {
                check(key, &Public::List(labels.iter().map(|v| text(v)).collect()))
            }
            (None, Some(_)) => errors.push("missing decisions_field mapping".into()),
            (Some(key), None) if report.contains_key(key) => {
                errors.push(format!("unapproved report.{key}"))
            }
            _ => {}
        }
    }

    // Construct the exact three job documents from trusted values, not from
    // the aggregate: even mutually consistent edits must fail verification.
    fn check_job(&self, dir: &File, ci: &Requirements, pair: &Pair, errors: &mut Vec<String>) {
        let request = Fields::from([
            ("unit".into(), text(&self.unit)),
            ("model".into(), text(&self.model)),
            ("firmware".into(), text(&self.firmware)),
        ]);
        let status = match pair.expect {
            Expect::Pass => "pass",
            Expect::Refuse => "refuse",
        };
        let mut result = Fields::from([
            ("job".into(), text(&self.job)),
            ("observed_unit".into(), text(&self.unit)),
            ("observed_model".into(), text(&self.model)),
            ("observed_firmware".into(), text(&self.firmware)),
            ("commands".into(), Public::Count(self.commands)),
            ("status".into(), text(status)),
        ]);
        if let Some(labels) = &pair.expected_decisions {
            result.insert(
                "decisions".into(),
                Public::List(labels.iter().map(|v| text(v)).collect()),
            );
        }
        if read(dir, "exit.json") != Some(Public::Count(0)) {
            errors.push("exit.json".into());
        }
        for (name, expected) in [("request.json", &request), ("result.json", &result)] {
            if !matches!(read(dir, name), Some(Public::Map(actual)) if actual == *expected) {
                errors.push(name.into());
            }
        }
        let mut receipt = result;
        receipt.extend(request);
        receipt.insert("run_id".into(), text(&ci.run_id));
        receipt.insert("build_id".into(), text(&ci.build_id));
        if read(dir, "receipt.json") != Some(Public::Map(receipt)) {
            errors.push("receipt.json".into());
        }
    }
}

fn release_inventory_error(bytes: &[u8], ci: &Requirements) -> crate::error::CliError {
    let mut message = String::from("Release inventory differs from CI requirements");
    if let Ok(Object(inventory)) = serde_json::from_slice::<Object<super::Inventory>>(bytes) {
        if inventory.version == 2 {
            let supplied: BTreeSet<_> = inventory
                .pairs
                .iter()
                .map(|Object(p)| (p.unit.as_deref(), p.model.as_str(), p.firmware.as_str()))
                .collect();
            let missing: Vec<_> = ci
                .cases
                .iter()
                .filter_map(|Object(c)| {
                    let key = (Some(c.unit.as_str()), c.model.as_str(), c.firmware.as_str());
                    (!supplied.contains(&key))
                        .then(|| format!("{} {} firmware {}", c.unit, c.model, c.firmware))
                })
                .take(8)
                .collect();
            if !missing.is_empty() {
                message.push_str(". Missing approved targets (up to 8): ");
                message.push_str(&missing.join(", "));
            }
        }
    }
    Validation(message)
}

/// Require one pinned job, checkpoint and vendor report per v2 inventory case.
/// Never run an archived executable, evaluate a rule or open a job log.
pub fn verify(
    qualification: &Path,
    inputs: &Path,
    requirements: &Path,
    inventory: Option<&Path>,
    reports: Option<&Path>,
) -> CliResult<Verification> {
    let pins = requirements.canonicalize()?;
    for folder in [Some(qualification), reports].into_iter().flatten() {
        if pins.starts_with(folder.canonicalize()?) {
            return Err(Validation(
                "Select trusted CI requirements outside qualification and report directories"
                    .into(),
            ));
        }
    }
    verify_files(
        qualification,
        inputs,
        &load_requirements(requirements)?,
        inventory,
        reports,
        false,
    )
}

/// Verify a curated release against an external CI record. No optional inputs.
pub fn release(folder: &Path, requirements: &Path) -> CliResult<Verification> {
    if requirements
        .canonicalize()?
        .starts_with(folder.canonicalize()?)
    {
        return Err(Validation(
            "Select trusted CI requirements outside the release".into(),
        ));
    }
    release_with(folder, &load_requirements(requirements)?)
}

fn load_requirements(path: &Path) -> CliResult<Requirements> {
    let Object(ci): Object<Requirements> = serde_json::from_slice(&named_file(path)?.1)
        .map_err(|_| Validation("Invalid CI requirements".into()))?;
    ci.validate()?;
    Ok(ci)
}

fn release_with(folder: &Path, ci: &Requirements) -> CliResult<Verification> {
    let dir = directory(folder)?;
    let members = ["inputs", "inventory.json", "qualification", "reports"].map(String::from);
    if names(&dir)? != BTreeSet::from(members) {
        return Err(Validation(
            "Release must contain only inputs/, inventory.json, qualification/ and reports/".into(),
        ));
    }
    verify_files(
        &folder.join("qualification"),
        &folder.join("inputs/inputs.json"),
        ci,
        Some(&folder.join("inventory.json")),
        Some(&folder.join("reports")),
        true,
    )
}

fn verify_files(
    qualification: &Path,
    inputs: &Path,
    ci: &Requirements,
    inventory: Option<&Path>,
    reports: Option<&Path>,
    strict: bool,
) -> CliResult<Verification> {
    let root = directory(qualification)?;
    committed(&root)?;
    let mut saved = snapshot(&root).map_err(|_| {
        Validation(
            "Invalid local v2 --inputs snapshot. Check run, build, inventory and receipts.".into(),
        )
    })?;
    let release = strict.then(|| ReleaseStamp {
        run_id: saved.report.run_id.clone(),
        build_id: saved.report.build_id.clone(),
    });
    if let Some(path) = inventory {
        let (_, bytes) = named_file(path)?;
        if super::snapshot::sha256(&bytes) != ci.inventory_sha256 {
            let error = release_inventory_error(&bytes, ci);
            if strict {
                return Ok(Verification {
                    version: 1,
                    ok: false,
                    release,
                    checks: Vec::new(),
                    errors: vec![error.to_string()],
                });
            }
            return Err(error);
        }
    }
    if saved.inputs.inventory != ci.inventory_sha256 {
        return Err(Validation("Inventory differs from CI requirements".into()));
    }
    let mut global = Vec::new();
    if saved.report.run_id != ci.run_id {
        global.push("run ID differs from CI".into());
    }
    if saved.report.build_id != ci.build_id {
        global.push("build ID differs from CI".into());
    }
    if saved.inputs.files != ci.files {
        // Do not open files unless the entire manifest is independently pinned.
        global.push("declared input names or digests differ from CI".into());
    } else {
        check_inputs(inputs, ci, strict, None)?;
    }
    let reports = reports.map(directory).transpose()?;
    let mut attempts = names(&root)?;
    for name in [
        ".lock",
        "command.json",
        "fleet.json",
        "fleet-run.json",
        "fleet-results.json",
    ] {
        attempts.remove(name);
    }
    let mut files = reports.as_ref().map(names).transpose()?.unwrap_or_default();
    let mut cases: BTreeMap<_, _> = ci
        .cases
        .iter()
        .map(|Object(c)| ((&c.unit, &c.model, &c.firmware), c))
        .collect();
    let mut receipts: BTreeMap<_, &Receipt> = BTreeMap::new();
    for Object(r) in &saved.evidence.receipts {
        if receipts
            .insert((&r.unit, &r.model, &r.firmware), r)
            .is_some()
        {
            return Err(Validation("Repeated receipt for one inventory case".into()));
        }
    }
    let mut checks = Vec::new();
    for check in &mut saved.report.checks {
        let p = &mut check.pair;
        let unit = p.unit.as_ref().expect("validated v2 inventory");
        let case = cases
            .remove(&(unit, &p.model, &p.firmware))
            .ok_or_else(|| Validation(format!("Missing CI case for unit {unit}")))?;
        // Bind all four documents to the same independent decision sequence.
        // Never derive it from the receipt or an arbitrary list in the report.
        if let Some(labels) = case.pinned_decisions(ci)? {
            if !matches!(p.expect, Expect::Pass)
                || p.expected_decisions
                    .as_ref()
                    .is_some_and(|expected| expected != &labels)
            {
                return Err(Validation(
                    "CI decision labels conflict with inventory".into(),
                ));
            }
            p.expected_decisions = Some(labels);
        }
        let mut errors = Vec::new();
        let mut locations = BTreeMap::new();
        let receipt = receipts.get(&(&p.unit, &p.model, &p.firmware));
        if check.state != State::Verified
            || !receipt.is_some_and(|r| {
                r.job == case.job
                    && r.commands == Some(case.commands)
                    && r.decisions == p.expected_decisions
            })
        {
            errors.push("fleet-results.json".into());
        }
        let report_name = format!("{}.json", case.job);
        files.remove(&report_name);
        if attempts.remove(&case.job) {
            if let Ok(job) = child(&root, &case.job) {
                let mut members = names(&job)?;
                for name in [
                    "request.json",
                    "exit.json",
                    "result.json",
                    "receipt.json",
                    "test.log",
                    "ros-logs",
                ] {
                    members.remove(name);
                }
                if reports.is_none() {
                    members.remove(&report_name);
                }
                if !members.is_empty() {
                    errors.push("unexpected job files".into());
                }
                case.check_job(&job, ci, p, &mut errors);
                case.check_report(
                    reports.as_ref().unwrap_or(&job),
                    ci,
                    p,
                    &mut errors,
                    &mut locations,
                );
            } else {
                errors.push("invalid job directory".into());
            }
        } else {
            errors.push("missing job directory".into());
        }
        checks.push(Unit {
            unit: unit.clone(),
            model: p.model.clone(),
            firmware: p.firmware.clone(),
            mismatches: errors,
            locations,
        });
    }
    committed(&root)?;
    if !attempts.is_empty() || !files.is_empty() || !cases.is_empty() {
        let guidance = if saved.report.run_id != ci.run_id && saved.report.build_id == ci.build_id {
            "Same build, different run ID. Check the delivery stage and CI job assignments."
        } else {
            "Reconcile the archive."
        };
        return Err(Validation(format!(
            "Unexpected attempt, report or CI case. {guidance}"
        )));
    }
    Ok(Verification {
        version: 1,
        ok: global.is_empty() && checks.iter().all(|row| row.mismatches.is_empty()),
        release,
        checks,
        errors: global,
    })
}
