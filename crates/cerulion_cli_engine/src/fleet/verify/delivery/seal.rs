// SPDX-License-Identifier: AGPL-3.0-only
//! CI producer only. The project approves the entire independent record.

use super::{
    cycle::LAYOUT, directory, named_file, names, release_with, signature, Object, Register,
    Requirements, Stage,
};
use crate::error::{CliError::Validation, CliResult};
use rustix::fs::{openat, renameat_with, unlinkat, AtFlags, Mode, OFlags, RenameFlags};
use serde::Deserialize;
use std::fs::File;
use std::io::Write;
use std::path::Path;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Approval {
    version: u8,
    stage: String,
    ordinal: u64,
    project_passed: bool,
    requirements: Object<Requirements>,
}

fn check_layout(exports: &Path, approvals: &Path) -> CliResult<()> {
    if names(&directory(exports)?)? != LAYOUT.map(|(s, _)| s.to_owned()).into()
        || names(&directory(approvals)?)? != LAYOUT.map(|(s, _)| format!("{s}.json")).into()
    {
        return Err(Validation("Expected exactly four exports and four independent approvals: reference, proposal, rollback, restored".into()));
    }
    Ok(())
}

fn publish(parent: &File, name: &std::ffi::OsStr, bytes: &[u8]) -> CliResult<()> {
    let mut nonce = [0; 16];
    getrandom::fill(&mut nonce).map_err(|_| Validation("Cannot stage register".into()))?;
    let tmp = format!(".register-{}", hex::encode(nonce));
    let out = File::from(
        openat(
            parent,
            tmp.as_str(),
            OFlags::WRONLY | OFlags::CREATE | OFlags::EXCL | OFlags::CLOEXEC,
            Mode::RUSR | Mode::WUSR,
        )
        .map_err(std::io::Error::from)?,
    );
    let write = || -> std::io::Result<()> {
        let mut out = out;
        out.write_all(bytes)?;
        out.sync_all()?;
        drop(out);
        renameat_with(parent, tmp.as_str(), parent, name, RenameFlags::NOREPLACE)?;
        Ok(())
    };
    if let Err(error) = write() {
        let _ = unlinkat(parent, tmp.as_str(), AtFlags::empty());
        return Err(error.into());
    }
    Ok(())
}

/// Verify closed producer exports against trusted, project-approved records.
/// The caller authenticates and freezes both sources before invoking this.
pub fn seal(exports: &Path, approvals: &Path, output: &Path) -> CliResult<()> {
    let name = output
        .file_name()
        .ok_or_else(|| Validation("Name a new register file".into()))?;
    let parent = output
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let dest = directory(parent)?;
    let dir = parent.canonicalize()?;
    let source = exports.canonicalize()?;
    let trusted = approvals.canonicalize()?;
    if source.starts_with(&trusted)
        || trusted.starts_with(&source)
        || dir.starts_with(&source)
        || dir.starts_with(&trusted)
    {
        return Err(Validation(
            "Keep exports, approvals and register separate".into(),
        ));
    }
    check_layout(exports, approvals)?;
    let mut plan = Register {
        version: 1,
        stages: Vec::new(),
    };
    let mut originals = Vec::new();
    for (stage, prior) in LAYOUT {
        let path = approvals.join(format!("{stage}.json"));
        let bytes = named_file(&path)?.1;
        let Object(row): Object<Approval> = serde_json::from_slice(&bytes)
            .map_err(|_| Validation(format!("{stage}: invalid project approval")))?;
        if row.version != 1 || !row.project_passed || row.stage != stage {
            return Err(Validation(format!(
                "{stage}: missing or mismatched project result"
            )));
        }
        originals.push((path, bytes));
        row.requirements.0.validate()?;
        let export = exports.join(stage);
        if !release_with(&export, &row.requirements.0)?.ok {
            return Err(Validation(format!(
                "{stage}: export failed verification against CI"
            )));
        }
        plan.stages.push(Object(Stage {
            name: stage.into(),
            ordinal: row.ordinal,
            same_build_as: prior.map(str::to_owned),
            sha256: signature(&export)?,
            requirements: row.requirements,
        }));
    }
    plan.validate()?;
    // Revalidate against the sealed bytes. Build equality binds the set of
    // input digests, but not the exact contents of the list itself.
    for Object(stage) in &plan.stages {
        if super::inspect(exports, stage, &plan)?.selected.is_none() {
            return Err(Validation(format!(
                "{}: export changed during sealing",
                stage.name
            )));
        }
        if let Some(previous) = &stage.same_build_as {
            let list = |s: &str| {
                named_file(&exports.join(s).join("inputs/inputs.json")).map(|(_, bytes)| bytes)
            };
            if list(previous)? != list(&stage.name)? {
                return Err(Validation(format!(
                    "{}: input list differs from {previous}",
                    stage.name
                )));
            }
        }
    }
    let bytes =
        serde_json::to_vec(&plan).map_err(|_| Validation("Cannot serialize register".into()))?;
    for (path, original) in originals {
        if named_file(&path)?.1 != original {
            return Err(Validation("Approval changed during sealing".into()));
        }
    }
    check_layout(exports, approvals)?;
    publish(&dest, name, &bytes)
}
