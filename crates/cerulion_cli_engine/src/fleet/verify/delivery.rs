// SPDX-License-Identifier: AGPL-3.0-only
//! Immutable delivery review. Select an alternate export only by explicit request.

mod cycle;
#[cfg(any(target_os = "linux", target_os = "macos"))]
mod seal;
#[cfg(any(target_os = "linux", target_os = "macos"))]
pub use seal::seal;

use super::{child, named_file, names, release_with, Requirements};
use crate::error::{CliError::Validation, CliResult};
use crate::fleet::snapshot::{committed, directory, regular, snapshot};
use crate::fleet::{build_id, Object};
use rustix::fs::{statat, AtFlags, FileType};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::fs::File;
use std::path::Path;

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Register {
    version: u8,
    stages: Vec<Object<Stage>>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Stage {
    name: String,
    ordinal: u64,
    sha256: String,
    #[serde(
        default,
        deserialize_with = "super::present",
        skip_serializing_if = "Option::is_none"
    )]
    same_build_as: Option<String>,
    requirements: Object<Requirements>,
}

impl Register {
    fn validate(&self) -> CliResult<BTreeSet<String>> {
        if self.version != 1 || self.stages.is_empty() || self.stages.len() > 128 {
            return Err(Validation(
                "Expected 1 to 128 ordered delivery stages in version 1".into(),
            ));
        }
        let mut builds = BTreeMap::new();
        let mut ids = BTreeSet::new();
        let mut last = None;
        for Object(stage) in &self.stages {
            let ci = &stage.requirements.0;
            ci.validate()?;
            build_id(&stage.sha256)?;
            if stage.name.is_empty()
                || stage.name.len() > 64
                || !stage
                    .name
                    .bytes()
                    .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || b"_-".contains(&c))
                || last.is_some_and(|n| stage.ordinal <= n)
                || !ids.insert(&ci.run_id)
                || ci.cases.iter().any(|Object(c)| !ids.insert(&c.job))
            {
                return Err(Validation(
                    "Invalid stage, execution order or repeated run/job ID".into(),
                ));
            }
            if let Some(previous) = &stage.same_build_as {
                if builds.get(previous) != Some(&ci.build_id) {
                    return Err(Validation(
                        "Build differs from the required earlier stage".into(),
                    ));
                }
            }
            if builds
                .insert(stage.name.clone(), ci.build_id.clone())
                .is_some()
            {
                return Err(Validation("Repeated delivery stage".into()));
            }
            last = Some(stage.ordinal);
        }
        Ok(builds.into_keys().collect())
    }
}

// Tags precede NUL-terminated names so a directory end can never be
// mistaken for part of the next name. Files end in a fixed-size digest.
fn add_tree(dir: &File, hash: &mut Sha256, depth: usize) -> CliResult<()> {
    if depth > 64 {
        return Err(Validation("Export nested too deeply".into()));
    }
    for name in names(dir)? {
        let stat =
            statat(dir, name.as_str(), AtFlags::SYMLINK_NOFOLLOW).map_err(std::io::Error::from)?;
        match FileType::from_raw_mode(stat.st_mode) {
            FileType::Directory => {
                hash.update(b"D");
                hash.update(name.as_bytes());
                hash.update([0]);
                add_tree(&child(dir, &name)?, hash, depth + 1)?;
                hash.update(b"E");
            }
            FileType::RegularFile => {
                let file = regular(dir, &name)?;
                hash.update(b"F");
                hash.update(name.as_bytes());
                hash.update([0]);
                hash.update(super::file_digest(file)?);
            }
            _ => {
                return Err(Validation(
                    "Expected an ordinary export without links".into(),
                ))
            }
        }
    }
    Ok(())
}

fn signature(path: &Path) -> CliResult<String> {
    let mut digest = Sha256::new();
    digest.update(b"cerulion-fleet-tree-v2\0");
    add_tree(&directory(path)?, &mut digest, 0)?;
    Ok(hex::encode(digest.finalize()))
}

#[derive(Serialize)]
pub struct Handoff {
    version: u8,
    pub delivery_ok: bool,
    pub selection_ok: bool,
    stages: Vec<Review>,
    #[serde(skip_serializing_if = "Option::is_none")]
    cycle: Option<cycle::Summary>,
}

#[derive(Serialize)]
struct Review {
    stage: String,
    expected_run: String,
    expected_build: String,
    jobs: usize,
    delivered_run: String,
    delivered_stage: Option<String>,
    issues: Vec<String>,
    selected: Option<&'static str>,
}

impl fmt::Display for Handoff {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Delivery: {}. Selected evidence: {}.",
            if self.delivery_ok { "verified" } else { "held" },
            if self.selection_ok {
                "verified"
            } else {
                "incomplete"
            }
        )?;
        if self.cycle.is_some() {
            writeln!(f, "\n### Verified maintenance cycle\n")?;
        }
        for row in &self.stages {
            writeln!(
                f,
                "{}{}: {} ({} jobs)",
                if self.cycle.is_some() { "- " } else { "" },
                row.stage,
                row.selected.unwrap_or("hold"),
                row.jobs
            )?;
            writeln!(
                f,
                "  Expected run {} build {}",
                row.expected_run, row.expected_build
            )?;
            if row.delivered_run != row.expected_run {
                writeln!(
                    f,
                    "  Received run {} ({})",
                    row.delivered_run,
                    row.delivered_stage.as_deref().unwrap_or("unregistered")
                )?;
            }
            for issue in &row.issues {
                writeln!(f, "  {issue}")?;
            }
        }
        if let Some(summary) = &self.cycle {
            write!(f, "\n{summary}")?;
        }
        writeln!(f, "Saved evidence only. No files moved or tests launched.")
    }
}

fn inspect(folder: &Path, stage: &Stage, register: &Register) -> CliResult<Review> {
    let path = folder.join(&stage.name);
    let root = directory(&path)?;
    let qualification = child(&root, "qualification")?;
    let saved = snapshot(&qualification)?;
    if !saved.report.ok {
        return Err(Validation(format!(
            "{}: incomplete or failed qualification; inspect the original CI run",
            stage.name
        )));
    }
    let expected = &stage.requirements.0;
    let delivered_run = saved.report.run_id;
    let actual = register
        .stages
        .iter()
        .map(|Object(s)| s)
        .find(|s| s.requirements.0.run_id == delivered_run);
    let mut issues = Vec::new();
    if expected.run_id != delivered_run {
        issues.push(if expected.build_id == saved.report.build_id {
            "Same build, different run ID".into()
        } else {
            "Wrong run and build".into()
        });
    }
    let mut delivered_stage = None;
    if let Some(source) = actual {
        let result = release_with(&path, &source.requirements.0)?;
        issues.extend(result.errors);
        for row in result.checks {
            for field in row.mismatches {
                let mut issue = format!(
                    "{} {} firmware {}: {field}",
                    row.unit, row.model, row.firmware
                );
                if let Some(location) = row.locations.get(&field) {
                    issue.push_str(" in ");
                    issue.push_str(location);
                }
                issues.push(issue);
            }
        }
        if result.ok {
            if signature(&path)? != source.sha256 {
                issues.push("Export bytes or members differ from CI".into());
            } else {
                delivered_stage = Some(source.name.clone());
            }
        }
    } else {
        issues.push("No matching run in the approved register".into());
    }
    committed(&qualification)?;
    Ok(Review {
        stage: stage.name.clone(),
        expected_run: expected.run_id.clone(),
        expected_build: expected.build_id.clone(),
        jobs: expected.cases.len(),
        delivered_run,
        delivered_stage,
        selected: issues.is_empty().then_some("delivery"),
        issues,
    })
}

/// Check a complete set of immutable CI exports. An alternate source never
/// changes the verdict on the received delivery.
pub fn receive(
    delivery: &Path,
    register: &Path,
    vault: Option<&Path>,
    active: Option<(&Path, &Path)>,
) -> CliResult<Handoff> {
    let input = delivery.canonicalize()?;
    let record = register.canonicalize()?;
    let other = vault.map(Path::canonicalize).transpose()?;
    if record.starts_with(&input)
        || other
            .as_ref()
            .is_some_and(|v| record.starts_with(v) || input.starts_with(v) || v.starts_with(&input))
    {
        return Err(Validation(
            "Keep the CI register, delivery and vault separate".into(),
        ));
    }
    let bytes = named_file(register)?.1;
    let Object(plan): Object<Register> = serde_json::from_slice(&bytes)
        .map_err(|_| Validation("Invalid delivery register".into()))?;
    let required = plan.validate()?;
    if let Some((inputs, inventory)) = active {
        cycle::validate(&plan, delivery, register, vault, inputs, inventory)?;
    }
    if names(&directory(delivery)?)? != required {
        return Err(Validation("Missing or unexpected delivery stages".into()));
    }
    if let Some(root) = vault {
        directory(root)?;
    }
    let mut stages = Vec::new();
    for Object(stage) in &plan.stages {
        let mut review = inspect(delivery, stage, &plan)?;
        if let Some(root) = vault.filter(|_| review.selected.is_none()) {
            let replacement = inspect(root, stage, &plan)?;
            if replacement.selected.is_some() {
                review.selected = Some("vault");
            } else {
                review
                    .issues
                    .push("Vault does not verify for this stage".into());
            }
        }
        stages.push(review);
    }
    let cycle = match active {
        Some((inputs, inventory)) if stages.iter().all(|s| s.selected.is_some()) => {
            Some(cycle::compare(&plan, delivery, inputs, inventory)?)
        }
        _ => None,
    };
    // Recheck earlier selections after reading later stages. This catches
    // ordinary concurrent edits; callers must still supply immutable exports.
    for (review, Object(stage)) in stages.iter().zip(&plan.stages) {
        let original = delivery.join(&stage.name);
        committed(&directory(&original.join("qualification"))?)?;
        if let Some(source) = review.selected {
            let path = match (source, vault) {
                ("vault", Some(root)) => root.join(&stage.name),
                _ => original,
            };
            if signature(&path)? != stage.sha256 {
                return Err(Validation("Selected export changed during review".into()));
            }
        }
    }
    if named_file(register)?.1 != bytes || names(&directory(delivery)?)? != required {
        return Err(Validation(
            "Register or delivery changed during review".into(),
        ));
    }
    Ok(Handoff {
        version: 1,
        delivery_ok: stages.iter().all(|s| s.issues.is_empty()),
        selection_ok: stages.iter().all(|s| s.selected.is_some()),
        stages,
        cycle,
    })
}
