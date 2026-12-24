// SPDX-License-Identifier: AGPL-3.0-only
//! Compare saved v2 local input identities and checker verdicts without opening declared inputs.

use super::snapshot::{committed, directory, snapshot, Inputs, Snapshot};
use super::{Check, Expect, Object, Report, State, Status};
use crate::error::{CliError::Validation, CliResult};
use indexmap::IndexMap;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::path::Path;

#[derive(Serialize)]
struct Summary {
    run_id: String,
    build_id: String,
    ok: bool,
}

impl From<Report> for Summary {
    fn from(report: Report) -> Self {
        Self {
            run_id: report.run_id,
            build_id: report.build_id,
            ok: report.ok,
        }
    }
}

#[derive(Serialize)]
struct FileChange {
    path: String,
    change: &'static str,
}

#[derive(Serialize)]
struct CaseChange {
    unit: String,
    model: String,
    firmware: String,
    before: &'static str,
    after: &'static str,
}

#[derive(Serialize)]
struct DecisionChange {
    unit: String,
    model: String,
    firmware: String,
    before: Vec<String>,
    after: Vec<String>,
}

type CaseKey<'a> = (&'a Option<String>, &'a String, &'a String);

fn observations(run: &Snapshot) -> CliResult<IndexMap<CaseKey<'_>, &[String]>> {
    let mut verified: IndexMap<CaseKey<'_>, &[String]> = IndexMap::new();
    for check in &run.report.checks {
        if case_state(check) == "verified" {
            let p = &check.pair;
            verified.insert((&p.unit, &p.model, &p.firmware), &[][..]);
        }
    }
    let mut seen = BTreeSet::new();
    for Object(r) in &run.evidence.receipts {
        let key = (&r.unit, &r.model, &r.firmware);
        if let Some(labels) = verified.get_mut(&key) {
            if !seen.insert(key) && (!labels.is_empty() || r.decisions.is_some()) {
                return Err(Validation(
                    "Multiple receipts for a decision comparison case".into(),
                ));
            }
            *labels = r.decisions.as_deref().unwrap_or_default();
        }
    }
    Ok(verified)
}

// Missing instrumentation on one side is distinct from matching sequences.
// Never present a failed job or an absent station as a decision observation.
fn decision_changes(left: &Snapshot, right: &Snapshot) -> CliResult<Option<Vec<DecisionChange>>> {
    let after = observations(right)?;
    let mut changes = None;
    for (key, before) in observations(left)? {
        let Some(&next) = after.get(&key) else {
            continue;
        };
        if before.is_empty() && next.is_empty() {
            continue;
        }
        let rows = changes.get_or_insert_with(Vec::new);
        if before != next {
            rows.push(DecisionChange {
                unit: key.0.clone().expect("validated v2 case"),
                model: key.1.clone(),
                firmware: key.2.clone(),
                before: before.to_vec(),
                after: next.to_vec(),
            });
        }
    }
    Ok(changes)
}

/// Historical differences only. File names are labels, not paths to open.
#[derive(Serialize)]
pub struct Comparison {
    version: u8,
    baseline: Summary,
    candidate: Summary,
    files: Vec<FileChange>,
    changed: Vec<&'static str>,
    cases: Vec<CaseChange>,
    #[serde(skip_serializing_if = "Option::is_none")]
    decision_changes: Option<Vec<DecisionChange>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    recovery: Option<Recovery>,
}

impl Comparison {
    /// Whether all cases in the saved candidate passed the offline checker.
    pub fn candidate_ok(&self) -> bool {
        self.candidate.ok
    }

    /// In recovery mode, a passing run alone is insufficient: the build must also match.
    pub fn ok(&self) -> bool {
        self.recovery
            .as_ref()
            .map_or(self.candidate_ok(), |r| r.restored)
    }
}

fn case_state(check: &Check) -> &'static str {
    match (check.state, check.pair.expect) {
        (State::Verified, Expect::Refuse) => "verified_refusal",
        (state, _) => state.name(),
    }
}

fn changed_cases(before: &Report, after: &Report) -> Vec<CaseChange> {
    let mut cases = IndexMap::new();
    for (side, report) in [before, after].into_iter().enumerate() {
        for check in &report.checks {
            let pair = &check.pair;
            let key = (
                pair.unit.as_ref().expect("validated v2 case"),
                &pair.model,
                &pair.firmware,
            );
            cases.entry(key).or_insert(["absent"; 2])[side] = case_state(check);
        }
    }
    cases
        .into_iter()
        .filter(|(_, [before, after])| before != after)
        .map(|((unit, model, firmware), [before, after])| CaseChange {
            unit: unit.clone(),
            model: model.clone(),
            firmware: firmware.clone(),
            before,
            after,
        })
        .collect()
}

/// Read two local v2 snapshots and compare them against a verified baseline.
pub fn compare(baseline: &Path, candidate: &Path) -> CliResult<Comparison> {
    compare_runs(baseline, candidate, None)
}

/// Optionally verify a third, independent run after a rejected candidate.
pub fn compare_runs(
    baseline: &Path,
    candidate: &Path,
    recovery: Option<&Path>,
) -> CliResult<Comparison> {
    let left = directory(baseline)?;
    let right = directory(candidate)?;
    let baseline = snapshot(&left).map_err(|e| Validation(format!("Invalid baseline: {e}")))?;
    if !baseline.report.ok {
        return Err(Validation(
            "Baseline must have complete verified coverage".into(),
        ));
    }
    let candidate = snapshot(&right).map_err(|e| Validation(format!("Invalid candidate: {e}")))?;
    if baseline.report.run_id == candidate.report.run_id {
        return Err(Validation(
            "Choose two distinct run IDs. A copy of a run is not a second run.".into(),
        ));
    }
    let third = recovery.map(directory).transpose()?;
    let recovery = if let Some(dir) = &third {
        if candidate.report.ok {
            return Err(Validation("Recovery requires a rejected candidate".into()));
        }
        let saved = snapshot(dir).map_err(|e| Validation(format!("Invalid recovery: {e}")))?;
        Some(handoff(&baseline, &candidate, saved)?)
    } else {
        None
    };
    let (files, changed) = input_changes(&baseline.inputs, &candidate.inputs);
    let cases = changed_cases(&baseline.report, &candidate.report);
    let decision_changes = decision_changes(&baseline, &candidate)?;
    committed(&left)?;
    committed(&right)?;
    if let Some(dir) = &third {
        committed(dir)?;
    }
    Ok(Comparison {
        version: 1,
        baseline: baseline.report.into(),
        candidate: candidate.report.into(),
        files,
        changed,
        cases,
        decision_changes,
        recovery,
    })
}

fn input_changes(baseline: &Inputs, other: &Inputs) -> (Vec<FileChange>, Vec<&'static str>) {
    let old = &baseline.files;
    let new = &other.files;
    let mut files = Vec::new();
    for path in old.keys().chain(new.keys()).collect::<BTreeSet<_>>() {
        let change = match (old.get(path), new.get(path)) {
            (None, Some(_)) => "added",
            (Some(_), None) => "removed",
            (Some(a), Some(b)) if a != b => "modified",
            _ => continue,
        };
        files.push(FileChange {
            path: path.clone(),
            change,
        });
    }
    let changed = baseline
        .components()
        .into_iter()
        .zip(other.components())
        .filter_map(|((name, a), (_, b))| (a != b).then_some(name))
        .collect();
    (files, changed)
}

#[derive(Serialize)]
struct Recovery {
    #[serde(flatten)]
    run: Summary,
    matches_baseline: bool,
    restored: bool,
    files: Vec<FileChange>,
    changed: Vec<&'static str>,
    cases: Vec<CaseHistory>,
    #[serde(skip_serializing_if = "Option::is_none")]
    decision_changes: Option<Vec<DecisionChange>>,
}

#[derive(Serialize)]
struct CaseHistory {
    unit: String,
    model: String,
    firmware: String,
    baseline: Option<CaseResult>,
    candidate: Option<CaseResult>,
    recovery: Option<CaseResult>,
}

#[derive(Serialize)]
struct CaseResult {
    expect: &'static str,
    state: &'static str,
    receipt: Option<Claim>,
}

#[derive(Serialize)]
struct Claim {
    status: &'static str,
    observed_unit: Option<String>,
    observed_model: Option<String>,
    observed_firmware: Option<String>,
    reported_commands: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    decisions: Option<Vec<String>>,
}

fn handoff(baseline: &Snapshot, candidate: &Snapshot, recovery: Snapshot) -> CliResult<Recovery> {
    if recovery.report.run_id == baseline.report.run_id
        || recovery.report.run_id == candidate.report.run_id
    {
        return Err(Validation(
            "Recovery requires three distinct run IDs".into(),
        ));
    }
    let mut jobs = BTreeSet::new();
    let mut rows = IndexMap::new();
    for (index, run) in [baseline, candidate, &recovery].into_iter().enumerate() {
        // Local collection makes one attempt per case. Never pick one of
        // several claims or attribute a reused job to a fresh observation.
        let mut receipts = BTreeMap::new();
        for Object(r) in &run.evidence.receipts {
            let key = (&r.unit, &r.model, &r.firmware);
            if !jobs.insert(&r.job) || receipts.insert(key, r).is_some() {
                return Err(Validation(
                    "Reused job or multiple receipts for a recovery comparison case".into(),
                ));
            }
        }
        for check in &run.report.checks {
            let pair = &check.pair;
            let key = (&pair.unit, &pair.model, &pair.firmware);
            let receipt = receipts.get(&key).map(|r| Claim {
                status: match r.status {
                    Status::Pass => "pass",
                    Status::Refuse => "refuse",
                    Status::Fail => "fail",
                    Status::Unverified => "unverified",
                },
                observed_unit: r.observed_unit.clone().flatten(),
                observed_model: r.observed_model.clone(),
                observed_firmware: r.observed_firmware.clone(),
                // Legacy unverified receipts may contain a placeholder zero.
                reported_commands: r.commands.filter(|_| r.status != Status::Unverified),
                decisions: r.decisions.clone(),
            });
            rows.entry(key).or_insert([None, None, None])[index] = Some(CaseResult {
                expect: match pair.expect {
                    Expect::Pass => "pass",
                    Expect::Refuse => "refuse",
                },
                state: case_state(check),
                receipt,
            });
        }
    }
    let cases = rows
        .into_iter()
        .map(
            |((unit, model, firmware), [baseline, candidate, recovery])| CaseHistory {
                unit: unit.clone().expect("validated v2 case"),
                model: model.clone(),
                firmware: firmware.clone(),
                baseline,
                candidate,
                recovery,
            },
        )
        .collect();
    let (files, changed) = input_changes(&baseline.inputs, &recovery.inputs);
    let matches_baseline = baseline.report.build_id == recovery.report.build_id;
    let decision_changes = decision_changes(baseline, &recovery)?;
    Ok(Recovery {
        matches_baseline,
        restored: matches_baseline
            && recovery.report.ok
            && decision_changes.as_ref().is_none_or(Vec::is_empty),
        decision_changes,
        run: recovery.report.into(),
        files,
        changed,
        cases,
    })
}

fn show_decisions(
    f: &mut fmt::Formatter<'_>,
    rows: Option<&[DecisionChange]>,
    label: &str,
) -> fmt::Result {
    let Some(rows) = rows else { return Ok(()) };
    if rows.is_empty() {
        return writeln!(f, "{label}: no differences in recorded decisions");
    }
    let display = |values: &[String]| {
        if values.is_empty() {
            "not recorded".to_string()
        } else {
            values.join(", ")
        }
    };
    for row in rows {
        writeln!(
            f,
            "{label}: {} {} {} decisions: {} -> {}",
            row.unit,
            row.model,
            row.firmware,
            display(&row.before),
            display(&row.after)
        )?;
    }
    Ok(())
}

impl fmt::Display for Recovery {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Recovery {}: {} (baseline build: {}, checks: {})",
            self.run.run_id,
            if self.restored {
                "restored"
            } else {
                "not restored"
            },
            if self.matches_baseline {
                "exact match"
            } else {
                "different"
            },
            if self.run.ok { "verified" } else { "blocked" }
        )?;
        show_decisions(f, self.decision_changes.as_deref(), "Recovery vs baseline")?;
        for file in &self.files {
            writeln!(f, "Recovery vs baseline: {}: {}", file.change, file.path)?;
        }
        for name in &self.changed {
            writeln!(f, "Recovery vs baseline: changed: {name}")?;
        }
        writeln!(
            f,
            "Receipt claims only. Counts are not device traces or proof of motion."
        )?;
        for case in &self.cases {
            writeln!(
                f,
                "Expected unit/model/firmware: {} {} {}",
                case.unit, case.model, case.firmware
            )?;
            for (label, result) in [
                ("baseline", &case.baseline),
                ("candidate", &case.candidate),
                ("recovery", &case.recovery),
            ] {
                write!(f, "  {label}: ")?;
                let Some(result) = result else {
                    writeln!(f, "absent")?;
                    continue;
                };
                write!(f, "{} (expect {})", result.state, result.expect)?;
                let Some(claim) = &result.receipt else {
                    writeln!(f, "; no receipt")?;
                    continue;
                };
                writeln!(
                    f,
                    "; observed {} {} {}; status {}; reported commands: {}",
                    claim.observed_unit.as_deref().unwrap_or("?"),
                    claim.observed_model.as_deref().unwrap_or("?"),
                    claim.observed_firmware.as_deref().unwrap_or("?"),
                    claim.status,
                    claim
                        .reported_commands
                        .map_or_else(|| "unknown".into(), |n| n.to_string())
                )?;
            }
        }
        writeln!(f, "This comparison does not authorize release.")
    }
}

impl fmt::Display for Comparison {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Saved fleet runs: {} -> {} ({})",
            self.baseline.run_id,
            self.candidate.run_id,
            if self.candidate.ok {
                "verified"
            } else {
                "blocked"
            }
        )?;
        for item in &self.files {
            writeln!(f, "{}: {}", item.change, item.path)?;
        }
        for name in &self.changed {
            writeln!(f, "changed: {name}")?;
        }
        for row in &self.cases {
            writeln!(
                f,
                "{} {} {}: {} -> {}",
                row.unit, row.model, row.firmware, row.before, row.after
            )?;
        }
        show_decisions(f, self.decision_changes.as_deref(), "Candidate vs baseline")?;
        if let Some(recovery) = &self.recovery {
            write!(f, "{recovery}")?;
        }
        writeln!(
            f,
            "Historical differences only. They do not establish a cause or verify current inputs."
        )
    }
}
