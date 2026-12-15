// SPDX-License-Identifier: AGPL-3.0-only
//! Build a private review packet from immutable CI inputs. Never issue project approval.

use super::{
    child, directory, fields, member, names, present, release_with, Case, Fields, Object, Public,
    Requirements,
};
use crate::error::{CliError::Validation, CliResult};
use crate::fleet::snapshot::{regular, Inputs};
use rustix::fs::{renameat_with, RenameFlags};
use serde::{de::DeserializeOwned, Deserialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::path::Path;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Fingerprint {
    build_id: String,
    manifest: Object<Inputs>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Expected {
    version: u8,
    run_id: String,
    session_field: String,
    unit_field: String,
    model_field: String,
    firmware_field: String,
    #[serde(default, deserialize_with = "present")]
    decisions_field: Option<String>,
    cases: Vec<Object<Target>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Target {
    unit: String,
    model: String,
    firmware: String,
    commands: u64,
    #[serde(deserialize_with = "fields")]
    fields: Fields,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Start {
    run_id: String,
    job: String,
    unit: String,
    model: String,
    firmware: String,
    start: u64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct End {
    run_id: String,
    job: String,
    exit: i32,
    end: u64,
}

fn read<T: DeserializeOwned>(folder: &File, name: &str) -> CliResult<T> {
    serde_json::from_slice::<Object<T>>(&member(folder, name)?)
        .map(|Object(row)| row)
        .map_err(|_| Validation(format!("Invalid protected CI record: {name}")))
}

fn join(plan: &File) -> CliResult<Requirements> {
    let expected: Expected = read(plan, "expected.json")?;
    let pin: Fingerprint = read(plan, "fingerprint.json")?;
    let Object(manifest) = pin.manifest;
    if manifest.digest()? != pin.build_id {
        return Err(Validation(
            "CI fingerprint disagrees with its build ID".into(),
        ));
    }
    let events = child(plan, "events")?;
    let entries = names(&events)?;
    let mut jobs = BTreeMap::new();
    for file in &entries {
        let Some(id) = file.strip_suffix(".start") else {
            continue;
        };
        if id.len() != 32
            || !id
                .bytes()
                .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
        {
            return Err(Validation("Invalid launch event name".into()));
        }
        let start: Start = read(&events, file)?;
        let end_name = format!("{id}.end");
        if !entries.contains(&end_name) {
            return Err(Validation(format!("Missing completion for job {id}")));
        }
        let end: End = read(&events, &end_name)?;
        if start.job != id
            || end.job != id
            || id == expected.run_id
            || start.run_id != expected.run_id
            || end.run_id != expected.run_id
        {
            return Err(Validation(format!("Wrong job or run for event {id}")));
        }
        if start.start >= end.end || end.exit != 0 {
            return Err(Validation(format!(
                "Unsuccessful or unordered completion for job {id}"
            )));
        }
        if jobs
            .insert((start.unit, start.model, start.firmware), start.job)
            .is_some()
        {
            return Err(Validation("Repeated fixture target".into()));
        }
    }
    if entries.len() != 2 * jobs.len() || jobs.len() != expected.cases.len() {
        return Err(Validation(
            "Expected one start and completion per case".into(),
        ));
    }
    let mut cases = Vec::new();
    for Object(target) in expected.cases {
        let key = (target.unit, target.model, target.firmware);
        let job = jobs
            .remove(&key)
            .ok_or_else(|| Validation("Missing or ambiguous target assignment".into()))?;
        cases.push(Object(Case {
            unit: key.0,
            model: key.1,
            firmware: key.2,
            job,
            commands: target.commands,
            fields: target.fields,
        }));
    }
    let ci = Requirements {
        version: expected.version,
        run_id: expected.run_id,
        build_id: pin.build_id,
        inventory_sha256: manifest.inventory,
        files: manifest.files,
        session_field: expected.session_field,
        unit_field: expected.unit_field,
        model_field: expected.model_field,
        firmware_field: expected.firmware_field,
        decisions_field: expected.decisions_field,
        cases,
    };
    ci.validate()?;
    Ok(ci)
}

// Both the reviewed plan and source must be frozen by CI. Only copy explicitly
// verified documents, never job logs, scratch directories or launch events.
fn copy(dir: &File, dest: &Path, name: &str) -> CliResult<()> {
    let mut source = regular(dir, name)?;
    let mut target = File::create_new(dest.join(name))?;
    std::io::copy(&mut source, &mut target)?;
    Ok(())
}

fn export(source: &File, dest: &Path, ci: &Requirements) -> CliResult<()> {
    fs::create_dir(dest)?;
    copy(source, dest, "inventory.json")?;
    let inputs = child(source, "inputs")?;
    let tree = dest.join("inputs");
    fs::create_dir(&tree)?;
    copy(&inputs, &tree, "inputs.json")?;
    for name in ci.files.keys() {
        let mut parts = name.split('/');
        let leaf = parts.next_back().expect("validated name");
        let mut dir = inputs.try_clone()?;
        let mut out = tree.clone();
        for part in parts {
            dir = child(&dir, part)?;
            out.push(part);
            fs::create_dir_all(&out)?;
        }
        copy(&dir, &out, leaf)?;
    }

    let qualification = child(source, "qualification")?;
    let q = dest.join("qualification");
    fs::create_dir(&q)?;
    for name in [
        "fleet.json",
        "command.json",
        "fleet-run.json",
        "fleet-results.json",
    ] {
        copy(&qualification, &q, name)?;
    }
    let reports = child(source, "reports")?;
    let target = dest.join("reports");
    fs::create_dir(&target)?;
    for Object(case) in &ci.cases {
        let job = child(&qualification, &case.job)?;
        let folder = q.join(&case.job);
        fs::create_dir(&folder)?;
        for name in ["request.json", "result.json", "receipt.json", "exit.json"] {
            copy(&job, &folder, name)?;
        }
        let file = format!("{}.json", case.job);
        let bytes = member(&reports, &file)?;
        let Ok(Public::Map(report)) = serde_json::from_slice(&bytes) else {
            return Err(Validation("Invalid public report".into()));
        };
        let allowed: BTreeSet<_> = [
            &ci.session_field,
            &ci.unit_field,
            &ci.model_field,
            &ci.firmware_field,
        ]
        .into_iter()
        .chain(&ci.decisions_field)
        .chain(case.fields.keys())
        .collect();
        if report.keys().any(|name| !allowed.contains(name)) {
            return Err(Validation(format!(
                "Unapproved public fields for job {}",
                case.job
            )));
        }
        fs::write(target.join(file), bytes)?;
    }
    Ok(())
}

fn check(folder: &Path, ci: &Requirements) -> CliResult<()> {
    let result = release_with(folder, ci)?;
    if !result.ok {
        return Err(Validation(result.to_string()));
    }
    Ok(())
}

/// Prepare one stage from independent launch records for application review.
/// CI owns the trusted parent, source freeze and separate approval decision.
pub fn prepare(plan: &Path, source: &Path, output: &Path) -> CliResult<usize> {
    let name = output
        .file_name()
        .ok_or_else(|| Validation("Name a new review directory".into()))?;
    let parent = output
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let dest = directory(parent)?;
    let parent = parent.canonicalize()?;
    let inputs = directory(source)?;
    let trust = directory(plan)?;
    let src = source.canonicalize()?;
    let protected = plan.canonicalize()?;
    if src.starts_with(&protected)
        || protected.starts_with(&src)
        || parent.starts_with(&protected)
        || parent.starts_with(&src)
    {
        return Err(Validation("Keep plan, source and output separate".into()));
    }
    let ci = join(&trust)?;
    check(source, &ci)?;
    let tmp = tempfile::tempdir_in(&parent)?;
    let release = tmp.path().join("release");
    export(&inputs, &release, &ci)?;
    check(&release, &ci)?;
    let record = |ci: &Requirements| {
        serde_json::to_vec(ci).map_err(|_| Validation("Cannot encode CI record".into()))
    };
    let bytes = record(&ci)?;
    if record(&join(&directory(plan)?)?)? != bytes {
        return Err(Validation("CI assignments changed during export".into()));
    }
    fs::write(tmp.path().join("ci.json"), bytes)?;
    renameat_with(
        &dest,
        tmp.path().file_name().expect("temporary directory"),
        &dest,
        name,
        RenameFlags::NOREPLACE,
    )
    .map_err(std::io::Error::from)?;
    let _ = tmp.keep();
    Ok(ci.cases.len())
}
