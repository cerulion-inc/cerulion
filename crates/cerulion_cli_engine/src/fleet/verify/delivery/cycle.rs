// SPDX-License-Identifier: AGPL-3.0-only
//! Complete maintenance cycles only. Never emit reference labels or vendor data.

use super::{named_file, Register};
use crate::error::{CliError::Validation, CliResult};
use crate::fleet::verify::{check_inputs, release_inventory_error, Requirements};
use crate::fleet::{Inventory, Object};
use serde::Serialize;
use std::collections::BTreeMap;
use std::fmt;
use std::path::Path;

pub(super) const LAYOUT: [(&str, Option<&str>); 4] = [
    ("reference", None),
    ("proposal", None),
    ("rollback", Some("reference")),
    ("restored", Some("proposal")),
];

pub(super) fn validate(
    plan: &Register,
    delivery: &Path,
    register: &Path,
    vault: Option<&Path>,
    inputs: &Path,
    inventory: &Path,
) -> CliResult<()> {
    if vault.is_some()
        || !plan
            .stages
            .iter()
            .map(|Object(s)| (s.name.as_str(), s.same_build_as.as_deref()))
            .eq(LAYOUT)
    {
        return Err(Validation("Require reference, proposal, rollback matching reference and restored matching proposal, without a vault".into()));
    }
    let tree = inputs.canonicalize()?;
    let file = inventory.canonicalize()?;
    let root = delivery.canonicalize()?;
    let pins = register.canonicalize()?;
    if tree.starts_with(&root)
        || root.starts_with(&tree)
        || file.starts_with(&root)
        || file.starts_with(&tree)
        || pins.starts_with(&tree)
        || pins == file
    {
        return Err(Validation(
            "Keep active inputs, inventory, register and delivery separate".into(),
        ));
    }
    Ok(())
}

#[derive(Serialize)]
pub(super) struct Summary {
    changed_inputs: Vec<String>,
    added: Vec<String>,
    removed: Vec<String>,
    retained: Vec<String>,
    changed_decisions: BTreeMap<String, Vec<usize>>,
    unscored: Vec<String>,
}

impl fmt::Display for Summary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Active inputs and inventory match restoration. Rollback matches reference."
        )?;
        writeln!(f, "\n### Changed application inputs\n")?;
        if self.changed_inputs.is_empty() {
            writeln!(f, "No declared input file changed.")?;
        }
        for name in &self.changed_inputs {
            // Indented code protects arbitrary public filenames in Markdown.
            writeln!(f, "    {name}")?;
        }
        writeln!(f, "\n### Proposal compared with rollback\n")?;
        writeln!(
            f,
            "| Unit/model/firmware | Coverage | Changed decision positions (1-based) |"
        )?;
        writeln!(f, "| --- | --- | --- |")?;
        for name in &self.added {
            writeln!(f, "| {name} | proposal only | n/a |")?;
        }
        for name in &self.removed {
            writeln!(f, "| {name} | rollback only | n/a |")?;
        }
        for name in &self.retained {
            let positions = if let Some(changes) = self.changed_decisions.get(name) {
                changes
                    .iter()
                    .map(usize::to_string)
                    .collect::<Vec<_>>()
                    .join(", ")
            } else if self.unscored.binary_search(name).is_ok() {
                "not comparable".into()
            } else {
                "unchanged".into()
            };
            writeln!(f, "| {name} | retained | {positions} |")?;
        }
        writeln!(f)?;
        writeln!(
            f,
            "Check application behavior separately. No deployment approval."
        )
    }
}

type Profiles = BTreeMap<String, Option<Vec<String>>>;

fn profiles(stage: &Path, ci: &Requirements) -> CliResult<Profiles> {
    let bytes = named_file(&stage.join("inventory.json"))?.1;
    let Object(inv): Object<Inventory> =
        serde_json::from_slice(&bytes).map_err(|_| Validation("Invalid cycle inventory".into()))?;
    let mut out = Profiles::new();
    let mut pins = BTreeMap::new();
    for Object(case) in &ci.cases {
        if let Some(labels) = case.pinned_decisions(ci)? {
            pins.insert(
                format!("{}/{}/{}", case.unit, case.model, case.firmware),
                labels,
            );
        }
    }
    for Object(p) in inv.pairs {
        let unit = p
            .unit
            .ok_or_else(|| Validation("Expected unit identities".into()))?;
        let name = format!("{unit}/{}/{}", p.model, p.firmware);
        let labels = p.expected_decisions.or_else(|| pins.remove(&name));
        if out.insert(name, labels).is_some() {
            return Err(Validation("Ambiguous profile key".into()));
        }
    }
    Ok(out)
}

// Call only after every export matched its CI record. In particular, never
// resolve a declared input name before checking the collector's manifest.
pub(super) fn compare(
    plan: &Register,
    delivery: &Path,
    inputs: &Path,
    inventory: &Path,
) -> CliResult<Summary> {
    let reference = &plan.stages[0].0.requirements.0;
    let restored = &plan.stages[3].0.requirements.0;
    let manifest = inputs.join("inputs.json");
    check_inputs(&manifest, restored, true, Some(reference))?;
    let bytes = named_file(inventory)?.1;
    let inventory_hash = crate::fleet::snapshot::sha256(&bytes);
    if inventory_hash != restored.inventory_sha256 {
        let error = release_inventory_error(&bytes, restored);
        if inventory_hash == reference.inventory_sha256 {
            return Err(Validation(format!(
                "Active inventory matches reference and rollback, not restoration. {error}"
            )));
        }
        return Err(error);
    }
    for (a, b) in [("reference", "rollback"), ("proposal", "restored")] {
        if named_file(&delivery.join(a).join("inputs/inputs.json"))?.1
            != named_file(&delivery.join(b).join("inputs/inputs.json"))?.1
        {
            return Err(Validation(format!("{b}: input list differs from {a}")));
        }
    }
    if named_file(&manifest)?.1 != named_file(&delivery.join("restored/inputs/inputs.json"))?.1 {
        return Err(Validation(
            "Active input list differs from restoration".into(),
        ));
    }
    // Build equality does not imply that two runs have the same CI-only labels.
    // Use each compared stage's own inventory and approved decisions.
    let proposal = &plan.stages[1].0;
    let rollback = &plan.stages[2].0;
    let prior = profiles(&delivery.join(&rollback.name), &rollback.requirements.0)?;
    let next = profiles(&delivery.join(&proposal.name), &proposal.requirements.0)?;
    let old_files = &rollback.requirements.0.files;
    let new_files = &proposal.requirements.0.files;
    let mut changed_inputs = Vec::new();
    for key in old_files
        .keys()
        .chain(new_files.keys().filter(|k| !old_files.contains_key(*k)))
    {
        if old_files.get(key) != new_files.get(key) {
            changed_inputs.push(key.clone());
        }
    }
    let mut summary = Summary {
        changed_inputs,
        added: Vec::new(),
        removed: Vec::new(),
        retained: Vec::new(),
        changed_decisions: BTreeMap::new(),
        unscored: Vec::new(),
    };
    for (key, old) in &prior {
        let Some(new) = next.get(key) else {
            summary.removed.push(key.clone());
            continue;
        };
        summary.retained.push(key.clone());
        if let (Some(a), Some(b)) = (old, new) {
            let positions: Vec<_> = (0..a.len().max(b.len()))
                .filter(|&i| a.get(i) != b.get(i))
                .map(|i| i + 1)
                .collect();
            if !positions.is_empty() {
                summary.changed_decisions.insert(key.clone(), positions);
            }
        } else {
            summary.unscored.push(key.clone());
        }
    }
    summary
        .added
        .extend(next.into_keys().filter(|k| !prior.contains_key(k)));
    Ok(summary)
}
