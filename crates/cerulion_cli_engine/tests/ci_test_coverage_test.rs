// SPDX-License-Identifier: AGPL-3.0-only
//! Every workspace package that HAS tests must be named in a CI test step.
//!
//! WHY THIS FILE EXISTS. `.github/workflows/ci.yml` runs no blanket
//! `cargo test --workspace` — it deadlocks on iceoryx2's shared-memory
//! singleton — so every test job enumerates its packages with explicit `-p`
//! flags. That makes coverage a HAND LIST, and a hand list goes stale in
//! ways like these, each found one package at a time:
//!
//!   * `cerulion_bag` / `cerulion_bagd` compiled under
//!     `clippy --all-targets` and never RAN ("a pin that cannot fail a PR is
//!     not a gate");
//!   * an extraction moved 13 live tests out of
//!     `cerulion_cli_engine` into `cerulion_discovery`, silently un-running
//!     them;
//!   * `go2_tf`, the viz tree's third package, was executed by no
//!     job at all;
//!   * EIGHT packages and 729 listed tests at once
//!     (`cerulion_pairing`, `cerulion_remoted`, `cerulion_accountd`, `cerud`,
//!     `cerulion_dds`, `cerulion_link`, `cerulion-wire`, `cerulion_mdns`).
//!
//! Every one of those was invisible for the same reason: nothing enumerated
//! the thing being enumerated. So this is a WALK, not a list. It reads the
//! workspace members out of the root `Cargo.toml`, decides from the FILES
//! which of them carry tests, and reads the workflows as text to see whether
//! each one is named. Adding a crate fails this test until it is either
//! covered or classified.
//!
//! TWO-SIDED SET EQUALITY, deliberately. The declared exemption inventory is
//! checked in BOTH directions:
//!   * a package with tests that is neither covered nor exempt FAILS
//!     (the coverage hole);
//!   * an exemption whose package IS covered, or has no tests, or is not a
//!     member at all, ALSO fails (a stale waiver silently pre-authorises the
//!     next hole).
//!
//! PR-BLOCKING ONLY, and this is the difference between a gate and a
//! decoration. Scheduled and dispatch-only lanes re-list the same packages,
//! and two ci.yml jobs sit behind a `push || workflow_dispatch` allowlist
//! (`test-latency`, `cli-e2e-latency`). None of those can fail a pull request,
//! so a naive text match over every workflow would report a package "covered"
//! by a job that gates nothing. MEASURED: deleting the `cerulion_discovery`
//! step from BOTH ci.yml test jobs leaves an all-workflow match GREEN, because
//! a scheduled lane still names it.
//!
//! So a workflow counts only if its `on:` carries an UNFILTERED
//! `pull_request` trigger (a `paths:`- or `branches:`-filtered one runs on
//! some pull requests and not others — `examples-replay.yml` is the `paths:`
//! shape), and within it:
//!
//!   * a JOB counts only if it carries no job-level `if:` AND no job-level
//!     `continue-on-error: true`. The second is not a nicety — `fuzz` and
//!     `miri` both run on every pull request and neither can FAIL one, so a
//!     package covered only there is covered by nothing;
//!   * a STEP counts only if its `if:` cannot stop it running on a pull
//!     request. Absent, `always()` and `success()` obviously cannot; nor can a
//!     `matrix.<key> == <literal>` LEG SELECTOR whose key the job's own matrix
//!     DECLARES and whose literal is one of that key's legs, because every leg
//!     of a PR-blocking job's matrix runs on every pull request, so the step
//!     runs on exactly one of them. A selector naming a key or a leg the matrix
//!     does not carry matches no leg at all: it runs on NO pull request while
//!     reading as an ordinary leg-selected step, so it credits nothing.
//!     Everything else, `github.event_name == 'push'` most of all,
//!     disqualifies the step.
//!
//! Both job rules and the step rule are deliberately blunt in the FAIL-CLOSED
//! direction: a future condition that genuinely still runs on pull requests
//! costs a maintainer one line here rather than costing everyone a silent hole.
//!
//! THE `if:` VALUE IS READ IN EVERY YAML SCALAR FORM the workflow tree uses: a
//! plain scalar on the key's own line, a single- or double-quoted one, a folded
//! or literal block scalar (`>`, `>-`, `|`, `|-`, chomping included), and a
//! plain scalar written on the following more-indented lines. They all mean the
//! same expression. Reading one of them as an EMPTY condition is the whole
//! failure mode: an empty condition cannot stop a step, so a step behind
//! `github.event_name == 'push'` written on the line after its `if:` would
//! credit coverage. A form the reader cannot classify FAILS this test rather
//! than reading as no condition at all.
//!
//! SELECTION CONDITIONS are the one widening of that rule, and there are
//! exactly three, spelled as constants below:
//! `needs.changes.outputs.code == 'true'`,
//! `needs.changes.outputs.docs == 'true'`, and the per-package
//! `contains(fromJSON(needs.changes.outputs.pkgs), '<pkg>')`. A step behind one
//! of them runs on every pull request whose changed paths select it, so it can
//! fail one and it credits the packages it names. Everything else keeps the old
//! answer: `needs.changes.outputs.code == 'false'` and
//! `needs.other.outputs.code == 'true'` are ordinary disqualified conditions,
//! any `||` disqualifies, and a `&&` chain is sanctioned only when every term
//! is.
//!
//! GROUNDED, not merely well spelled. A condition is an expression over a value
//! another job produced, so each of the three counts only where that value
//! exists: the job carrying the step must `needs:` the `changes` job, `changes`
//! must declare the output the condition reads, and that declaration must be
//! EXACTLY `${{ steps.<id>.outputs.<name> }}` naming a step of that job that
//! can SET an output: a `run:` step that appends to `$GITHUB_OUTPUT`, or a
//! `uses:` step, whose action's outputs are not in this file to read. A LITERAL
//! grounds nothing: `code: 'false'` is a value no classifier produced, and a
//! step gated on `== 'true'` behind it runs on no event at all. Neither does an
//! expression carrying another operand: `${{ github.event_name == 'push' &&
//! steps.c.outputs.code }}` names a step that exists and is false on every pull
//! request. Any one of these missing means the condition reads the empty string
//! on every event. The step runs NOWHERE while reading as a selected step, so
//! the walk fails closed and drops it. All of them are asserted on synthetic
//! workflows by
//! `a_selection_condition_credits_nothing_when_its_output_is_not_grounded`.
//!
//! THE GUARD, OWED BY EVERY DEPENDANT OF THE CLASSIFIER. A job that `needs:`
//! the `changes` job is SKIPPED when that job fails, and branch protection
//! counts a skipped required context as SATISFIED, so the pull request merges
//! with that job's contexts never run. Every dependant therefore carries a
//! job-level `if:` that OPENS with `!cancelled()`: `${{ !cancelled() }}` on the
//! four test jobs, and `!cancelled() && ...` where the job keeps a gate of its
//! own. The population is the dependency, never the spelling of one step: a job
//! reading the selection only through `env:`, and a job whose gate is a folded
//! block scalar, owe the guard exactly as much as a job with a one-line `if:`.
//! Whether a guarded job is PR-blocking is a separate question, decided by
//! `job_is_gated` and pinned by
//! `the_not_cancelled_guard_and_always_are_the_only_job_conditions_that_keep_a_job_pr_blocking`.
//!
//! A RUNNER THAT FOLLOWS THE CLASSIFIER. A job whose `runs-on:` reads another
//! job's output spells exactly `${{ needs.changes.outputs.code == 'true' &&
//! 'macos-latest' || 'ubuntu-latest' }}`, reads `code` and `pkgs` from a
//! classifier that produces them, gates EVERY step so that it is false whenever
//! the classifier selected no package (a top-level `&&` term that is the `code`
//! gate or a per-package gate), and keeps at least one selection marker that
//! only prints. When the classifier FAILED the empty output picks Linux, every
//! `code` gate is false, and a leg reds only where some condition reaches
//! `fromJSON('')`. A marker's condition carries no leg selector to
//! short-circuit ahead of it, so with one marker every leg reaches it; without
//! one, a leg whose per-package gates all sit behind another leg's selector
//! skips every step and reports green. `routed_job_complaints` is the rule,
//! pinned on synthetic jobs
//! by `a_routed_job_is_named_for_an_ungated_step_a_missing_marker_or_another_route`.
//!
//! THE BASE, PROBED BEFORE THE DIFF READS IT. The classifier's step resolves a
//! base, then diffs `$BASE...HEAD` for the changed paths. An empty base turns
//! that range into `...HEAD`, which git reads as HEAD against HEAD: no path,
//! `pkgs=[]`, every gated step skipped and nothing red. The step probes
//! `$BASE^{commit}` first and fails the job with the value printed; the walk
//! pins the probe, its refusal and their order ahead of the diff in the script
//! text: `the_selection_job_probes_the_base_before_the_diff_reads_it`.
//!
//! The producing rule reads the script TEXT, so `ci.yml`'s own `changes` job
//! grounds today only because its non-pull-request branch spells
//! `packaging=false` literally, its pull-request branch piping
//! `ci_changed_paths.sh` into the output file without ever naming a class.
//!
//! TOTALITY UNDER SELECTION is the second thing the walk now decides, because
//! being NAMED in a sanctioned step stops being enough once a selector exists:
//! the step also has to RUN on the pull request that touches that package
//! alone. So the walk evaluates the workflows against a hypothetical selected
//! set: a per-package condition is true iff its package is in the set, `code`
//! iff the set is non-empty, `docs` iff the set holds the `docs` marker, and
//! every other surviving condition is independent of the set and holds, and
//! requires every package with tests to stay credited when the set is exactly
//! itself. A workflow that carries no selection condition survives every set,
//! so the arm passes on it and stands as the guard for the first condition
//! added. Its own non-vacuity is pinned on synthetic input by
//! `a_step_gated_on_another_packages_selection_loses_its_own`.
//!
//! SCOPE. This asserts that a package is NAMED in a PR-blocking step,
//! not that its tests pass. Naming is the failure mode that has actually
//! bitten.
//!
//! It also does NOT see DOCTESTS. A package whose only tests are doctests
//! (`/// ```` fenced examples with no `#[test]` and no `tests/*.rs`) is
//! classified as having no tests and is never demanded of. Nothing in the
//! workspace is that shape today; detecting it would mean parsing doc
//! comments, and a wrong answer there is a false demand rather than a missed
//! hole. This is a stated limitation.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

mod ci_test_line;
use ci_test_line::{line_runs_tests_of, logical_lines};

/// Packages that have tests and are deliberately NOT named in a CI test step.
///
/// Each entry is `(package name, reason)`. Empty is the healthy state and is
/// not a bug: it means every package that has tests is run. An entry here is
/// a promise that somebody decided, not that somebody forgot.
const EXEMPT_PACKAGES: &[(&str, &str)] = &[];

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("cerulion_cli_engine has a parent")
        .parent()
        .expect("crates/ has a parent (the repo root)")
        .to_path_buf()
}

// ---------------------------------------------------------------------------
// Workflow text, with YAML comments removed.
// ---------------------------------------------------------------------------

/// Strip YAML comments from one line: a `#` at the start of the line (modulo
/// leading whitespace) or one preceded by whitespace opens a comment.
///
/// It is deliberately the CONSERVATIVE direction: a
/// line it over-strips simply stops matching, which fails CLOSED (a red a
/// maintainer resolves), never open.
///
/// It matters a great deal here. `ci.yml` is more comment than YAML — its
/// rationale blocks quote whole `cargo test -p <package>` invocations while
/// explaining why a package was ADDED or why one is NOT run. Without the
/// strip, a package could be "covered" by the paragraph mourning its absence.
fn strip_yaml_comment(line: &str) -> &str {
    let bytes = line.as_bytes();
    let mut i = 0;
    // Leading whitespace, then a `#`, is a whole-line comment.
    while i < bytes.len() && (bytes[i] == b' ' || bytes[i] == b'\t') {
        i += 1;
    }
    if i < bytes.len() && bytes[i] == b'#' {
        return "";
    }
    // Otherwise a `#` preceded by whitespace opens a trailing comment.
    let mut prev_ws = false;
    for (idx, ch) in line.char_indices() {
        if ch == '#' && prev_ws {
            // Trim the whitespace that separated code from comment, so the
            // stripped line is the code exactly (the same `s/[[:space:]]+$//`
            // the shell twin applies).
            return line[..idx].trim_end();
        }
        prev_ws = ch == ' ' || ch == '\t';
    }
    line
}

/// Does this (comment-stripped) workflow carry an UNFILTERED `pull_request`
/// trigger — i.e. does it run on EVERY pull request?
///
/// A `paths:`- or `branches:`-filtered trigger is deliberately NOT enough: it
/// runs on some pull requests and not others, so a package covered only there
/// is uncovered for most changes. `branches:` is the sharper of the two —
/// `pull_request: branches: [release/**]` runs on essentially nothing a
/// contributor opens, while reading as a perfectly ordinary trigger.
fn runs_on_every_pull_request(text: &str) -> bool {
    let mut in_on = false;
    let mut in_pr = false;
    for line in text.lines() {
        if line.starts_with("on:") {
            in_on = true;
            continue;
        }
        if !in_on {
            continue;
        }
        // A new top-level key ends the `on:` mapping.
        if !line.starts_with(' ') && !line.trim().is_empty() {
            break;
        }
        let trimmed = line.trim();
        if in_pr {
            let indent = line.len() - line.trim_start().len();
            if trimmed.is_empty() {
                continue;
            }
            if indent > 2 {
                // Still inside the `pull_request:` mapping.
                if trimmed.starts_with("paths:")
                    || trimmed.starts_with("paths-ignore:")
                    || trimmed.starts_with("branches:")
                    || trimmed.starts_with("branches-ignore:")
                {
                    return false;
                }
                continue;
            }
            // Dedented back to a sibling key: the trigger carried no filter.
            return true;
        }
        if trimmed.starts_with("pull_request:") {
            in_pr = true;
        }
    }
    in_pr
}

/// Split the `jobs:` mapping into `(name, block)` pairs, in file order.
///
/// Works on a whole workflow AND on the output of [`pr_blocking_jobs`], which
/// is a sequence of job blocks with no `jobs:` header of its own: when no
/// `jobs:` line is present the whole text IS the mapping. Without that, the
/// shard-matrix walk re-split the filtered text, found nothing, and its own
/// anti-vacuity floor was the only thing that noticed.
fn jobs_of(text: &str) -> Vec<(String, String)> {
    let lines: Vec<&str> = text.lines().collect();
    let start = lines
        .iter()
        .position(|l| l.starts_with("jobs:"))
        .map(|i| i + 1)
        .unwrap_or(0);
    let mut out: Vec<(String, Vec<&str>)> = Vec::new();
    for line in &lines[start..] {
        let is_job_key =
            line.starts_with("  ") && !line.starts_with("   ") && line.trim_end().ends_with(':');
        if is_job_key {
            let name = line.trim().trim_end_matches(':').to_string();
            out.push((name, Vec::new()));
        }
        if let Some(last) = out.last_mut() {
            last.1.push(line);
        }
    }
    out.into_iter()
        .map(|(n, lines)| (n, lines.join("\n")))
        .collect()
}

/// One of the two job-level conditions this walk sanctions, spelled whole;
/// [`ALWAYS_CALL`] is the other.
///
/// A job-level `if:` normally disqualifies a job outright: it can stop the job
/// on a pull request, and a package covered only there is covered by nothing.
/// `!cancelled()` is the exception, and `always()` beside it (see
/// [`ALWAYS_CALL`]), and they are the exceptions for the OPPOSITE reason: they
/// exist so the job runs when a job it `needs:` FAILED. GitHub
/// skips a dependant of a failed job, a skipped required context counts as
/// satisfied, and a pull request would then merge with that job's contexts
/// never run. So a job carrying exactly this condition runs on every pull
/// request that is not cancelled, and a cancelled run is not a pass.
///
/// EXACT, not a substring: `!cancelled() && github.event_name != 'pull_request'`
/// is a different condition and stays disqualified, which is why `deb-smoke`
/// (whose `if:` opens with the same call) is still dropped from this view.
const JOB_IF_NOT_CANCELLED: &str = "${{ !cancelled() }}";

/// The indent a job's own keys sit at: two for the job id, two more for the key.
const JOB_KEY_INDENT: &str = "    ";

/// The job-level `if:` value of one job block, read in every scalar form.
///
/// `None` when the job carries none. `Err` for a form the scalar reader cannot
/// classify, which the caller turns into a failure rather than into "no
/// condition": an unread job condition reads as an ungated job, and a job
/// behind `github.event_name == 'push'` would then credit coverage.
fn job_if_of(block: &str) -> Option<Result<String, String>> {
    let lines: Vec<&str> = block.lines().collect();
    let at = lines.iter().position(|l| l.starts_with("    if:"))?;
    let rest = &lines[at]["    if:".len()..];
    Some(read_scalar_value(
        "if",
        rest,
        &lines,
        at,
        JOB_KEY_INDENT.len(),
    ))
}

/// Does this job carry a job-level condition that can stop it on a pull
/// request?
fn job_is_gated(block: &str) -> bool {
    match job_if_of(block) {
        None => false,
        Some(Ok(cond)) => {
            let expr = condition_expression(&cond);
            let expr = without_queue_reuse(block, &expr);
            expr != GUARD_CALL && expr != ALWAYS_CALL
        }
        Some(Err(why)) => panic!(
            "{why}\n\nThe walk cannot say whether this JOB runs on a pull \
             request, so it refuses to guess. Spell the job's `if:` as a \
             NON-EMPTY plain, quoted or block scalar, or teach \
             `read_scalar_form` the form."
        ),
    }
}

/// The member of a selection set that means "the doc classes changed".
///
/// It shares the set with package names, so it only works while no workspace
/// member carries that name. That is ASSERTED where the set is built, in
/// `every_package_with_tests_is_credited_when_it_alone_is_selected`, rather
/// than claimed here.
const SELECTION_DOCS_MARKER: &str = "docs";

/// The job id of the changed-path classifier whose outputs this walk reads.
const SELECTION_JOB: &str = "changes";

/// Changed-path outputs that steps may read.
const SELECTION_CODE_OUTPUT: &str = "code";
const SELECTION_DOCS_OUTPUT: &str = "docs";
const SELECTION_PKGS_OUTPUT: &str = "pkgs";
const SELECTION_TIMER_OUTPUT: &str = "timer";

/// The step conditions a changed-path classifier sets, spelled exactly.
///
/// Exact, not parsed: the value of these constants is that a near miss reads as
/// an ordinary unknown condition and fails closed. `== 'false'` inverts the
/// gate, and a different job id (`needs.other.outputs.code`) is a different
/// classifier whose rules this walk has never seen.
///
/// Spelling them whole AND naming the job and the outputs separately is
/// deliberate: the grounding check needs the parts, and
/// `the_sanctioned_conditions_are_spelled_from_the_job_and_output_names` holds
/// the two spellings to each other.
const SELECTION_CODE_IF: &str = "needs.changes.outputs.code == 'true'";
const SELECTION_DOCS_IF: &str = "needs.changes.outputs.docs == 'true'";

/// The per-package selection condition, as its two literal halves around the
/// package name: `contains(fromJSON(needs.changes.outputs.pkgs), '<pkg>')`.
const SELECTION_PKG_IF_OPEN: &str = "contains(fromJSON(needs.changes.outputs.pkgs), '";
const SELECTION_PKG_IF_CLOSE: &str = "')";

/// The package a per-package selection condition names, or `None` if the term
/// is not exactly that form around a cargo package name (ASCII alphanumeric,
/// `_` and `-`).
///
/// The charset is what keeps the form from swallowing a nested expression: a
/// term such as `contains(fromJSON(needs.changes.outputs.pkgs), 'a') ||
/// github.event_name == 'push'` has already been refused by the `||` rule, and
/// anything else that reaches here with a quote, a space or a dot inside is not
/// a package name and is not sanctioned.
fn selection_condition_package(term: &str) -> Option<&str> {
    let inner = term
        .trim()
        .strip_prefix(SELECTION_PKG_IF_OPEN)?
        .strip_suffix(SELECTION_PKG_IF_CLOSE)?;
    let is_package_name = !inner.is_empty()
        && inner
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-');
    is_package_name.then_some(inner)
}

/// The selection outputs a step's condition may read: the ones the classifier
/// declares AND produces, available to a job that needs the classifier.
type GroundedOutputs = BTreeSet<String>;

/// The legs a job's `strategy: matrix:` declares, `key -> {leg, ...}`.
type MatrixLegs = BTreeMap<String, BTreeSet<String>>;

/// The identifier charset a workflow uses for job ids, step ids, matrix keys
/// and package names.
fn is_name_char(ch: char) -> bool {
    ch.is_ascii_alphanumeric() || ch == '_' || ch == '-'
}

/// The indent of a key in a job's `outputs:` mapping: two for the job, two for
/// the key, two for the mapping under it.
const OUTPUT_KEY_INDENT: &str = "      ";

/// Which of the three selection outputs the classifier job of `jobs` declares
/// AND produces.
///
/// Read from that job's `outputs:` mapping, the keys at six-space indent under
/// it, so an output nobody publishes can ground nothing. A BLANK line does not
/// end the mapping: comments are blanked to empty strings before this walk sees
/// the file, and reading one as the end truncated the map at the first comment
/// between two keys.
///
/// Declaring the key is half of it. The VALUE has to be a value a STEP of that
/// job produced, because an output wired to anything else is the empty string
/// on every event, exactly like an output nobody declared at all: a step id the
/// job does not carry, a step that writes no output, a step that writes some
/// OTHER output's name, a literal.
///
/// The value is READ with [`read_scalar_value`], the same reader the `if:`
/// values go through, so an output written as a BLOCK scalar, `code: >-` with
/// the expression on the line below or `code: |`, is grounded on the EXPRESSION
/// rather than on the `>-` header. On the header alone it grounded
/// as a literal, and an output wired to a step id the classifier does not carry
/// was credited. A value this reader cannot classify FAILS the walk.
fn declared_selection_outputs(jobs: &[(String, String)]) -> GroundedOutputs {
    let mut out = BTreeSet::new();
    let Some((_, block)) = jobs.iter().find(|(name, _)| name == SELECTION_JOB) else {
        return out;
    };
    let producing = output_producing_steps(block);
    let lines: Vec<&str> = block.lines().collect();
    let Some(at) = lines.iter().position(|l| l.trim_end() == "    outputs:") else {
        return out;
    };
    for (offset, line) in lines[at + 1..].iter().enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let Some(rest) = line.strip_prefix(OUTPUT_KEY_INDENT) else {
            break;
        };
        if rest.starts_with(' ') {
            continue;
        }
        let Some((key, head)) = rest.split_once(':') else {
            break;
        };
        let key = key.trim();
        if ![
            SELECTION_CODE_OUTPUT,
            SELECTION_DOCS_OUTPUT,
            SELECTION_PKGS_OUTPUT,
            SELECTION_TIMER_OUTPUT,
        ]
        .contains(&key)
        {
            continue;
        }
        let value = read_scalar_value(key, head, &lines, at + 1 + offset, OUTPUT_KEY_INDENT.len())
            .unwrap_or_else(|why| {
                panic!(
                    "{why}\n\nThe walk cannot say where the `{key}` output's \
                     value comes from, so it refuses to guess. Spell the value \
                     as a NON-EMPTY plain, quoted or block scalar, or teach \
                     `read_scalar_form` the form. Never leave it unread: an \
                     unread value reads as a literal that grounds itself, and \
                     every step gated on \
                     `needs.{SELECTION_JOB}.outputs.{key}` would then credit \
                     coverage from an output nobody produces."
                )
            });
        if output_is_produced(&value, &producing) {
            out.insert(key.to_string());
        }
    }
    out
}

/// The environment file a `run:` step appends to in order to set an output.
///
/// There is no other way for a run step to set one, so a run step whose block
/// never names it produces NOTHING, whatever `id:` it carries.
const GITHUB_OUTPUT: &str = "GITHUB_OUTPUT";

/// Does a declared output's VALUE come from a step that PRODUCES it?
///
/// Four rules, each of them fail-closed, and a declaration has to satisfy all
/// four. The value must be a PURE step-output reference
/// ([`pure_step_output_reference`]); the step it names must be one this job
/// carries; that step must be able to SET an output; and it must set the output
/// of THAT NAME ([`output_producing_steps`]).
///
/// A LITERAL grounds nothing. It reads like a value, `code: 'true'`, and it is
/// not one a classifier produced: nothing about the pull request can change
/// it, and its twin `code: 'false'` makes every step gated on `== 'true'` run
/// on no event at all while reading as a selected step. Crediting either is the
/// silent skip this walk exists to refuse.
///
/// `value` is the FOLDED scalar [`read_scalar_value`] returned, never the raw
/// text after the `:`: a block scalar's header carries no expression at all, so
/// asking this about `>-` asked it about a literal.
fn output_is_produced(value: &str, producing: &BTreeMap<String, StepOutputs>) -> bool {
    let Some((id, name)) = pure_step_output_reference(value) else {
        return false;
    };
    producing.get(&id).is_some_and(|step| step.writes(&name))
}

/// The step id AND the output name a value carries when it is EXACTLY one
/// step-output reference.
///
/// `${{ steps.<id>.outputs.<name> }}` and nothing else. The whitespace inside
/// the braces is YAML's to ignore and the scalar reader has already folded it,
/// but another OPERAND is not whitespace: `${{ github.event_name == 'push' &&
/// steps.c.outputs.code }}` names a step this job carries and is the empty
/// string on every pull request, so an output declared that way grounds a step
/// that never runs. A prefix, a suffix, a `||` default and a second reference
/// are the same shape and answer the same way.
fn pure_step_output_reference(value: &str) -> Option<(String, String)> {
    let inner = value.trim().strip_prefix("${{")?.strip_suffix("}}")?.trim();
    let after_steps = inner.strip_prefix("steps.")?;
    let id: String = after_steps
        .chars()
        .take_while(|c| is_name_char(*c))
        .collect();
    if id.is_empty() {
        return None;
    }
    let name = after_steps[id.len()..].strip_prefix(".outputs.")?;
    let is_output_name = !name.is_empty() && name.chars().all(is_name_char);
    is_output_name.then(|| (id, name.to_string()))
}

/// The lines of each step of one job block, in file order.
///
/// A step starts at a list item at the FIRST item's indent, so a `- ` inside a
/// `run:` script starts nothing, and it runs to the line before the next one.
fn step_blocks(job: &str) -> Vec<Vec<&str>> {
    let lines: Vec<&str> = job.lines().collect();
    let mut out: Vec<Vec<&str>> = Vec::new();
    let Some(steps_at) = lines.iter().position(|l| l.trim() == "steps:") else {
        return out;
    };
    let body = &lines[steps_at + 1..];
    let Some(step_indent) = body
        .iter()
        .find(|l| l.trim_start().starts_with("- "))
        .map(|l| indent_of(l))
    else {
        return out;
    };
    for line in body {
        if indent_of(line) == step_indent && line.trim_start().starts_with("- ") {
            out.push(Vec::new());
        }
        if let Some(step) = out.last_mut() {
            step.push(line);
        }
    }
    out
}

/// Does this step block carry `key` at the step's OWN indent?
///
/// The item line's `- <key>`, or a key two deeper, so a line inside a `run:`
/// script declares nothing.
fn step_carries_key(block: &[&str], key: &str) -> bool {
    let Some(first) = block.first() else {
        return false;
    };
    let step_indent = indent_of(first);
    block.iter().any(|line| {
        let trimmed = line.trim_start();
        match trimmed.strip_prefix("- ") {
            Some(item) if indent_of(line) == step_indent => item.trim_start().starts_with(key),
            _ => indent_of(line) == step_indent + 2 && trimmed.starts_with(key),
        }
    })
}

/// The `id:` one step block declares, or `None`.
///
/// Read at the step's own indent, the item line's `- id:` or a key two deeper,
/// so a line inside a `run:` script cannot invent one.
fn step_id_of(block: &[&str]) -> Option<String> {
    let step_indent = indent_of(block.first()?);
    for line in block {
        let trimmed = line.trim_start();
        let value = if indent_of(line) == step_indent && trimmed.starts_with("- ") {
            trimmed
                .strip_prefix("- ")
                .and_then(|r| r.strip_prefix("id:"))
        } else if indent_of(line) == step_indent + 2 {
            trimmed.strip_prefix("id:")
        } else {
            None
        };
        if let Some(id) = value {
            let id = id.trim().trim_matches(['\'', '"']);
            if !id.is_empty() {
                return Some(id.to_string());
            }
        }
    }
    None
}

/// What one step of a job can set.
///
/// A `uses:` step is credited with ANY output: the action's outputs are not in
/// this file to read, and refusing them would red a workflow that works. A
/// `run:` step is credited with exactly the names its SCRIPT writes.
enum StepOutputs {
    /// A `uses:` step: any name the action declares.
    Any,
    /// A `run:` step's script text, which is asked for each name.
    Written(String),
}

/// The characters a written output name may sit immediately after.
///
/// The start of the script and whitespace are the ordinary ones; either quote
/// covers `"<name>=$value"`, `{` a brace group, `(` a subshell, `;` the end of
/// the command before it, and `&` the second half of an `&&`. Anything else
/// means the name is the TAIL of a longer word.
const OUTPUT_TOKEN_OPENERS: &[char] = &['\'', '"', '{', '(', ';', '&'];

impl StepOutputs {
    /// Does this step write the output called `name`?
    ///
    /// A run script sets one by writing `<name>=<value>` into the output file,
    /// so the literal `<name>=` is what proves it. Asking only whether the
    /// script names the FILE credited every declared output to a classifier
    /// that writes one: the fixture here wrote `code=` alone, declared `code:`
    /// and `pkgs:`, and the step gated on the package list was credited while
    /// `fromJSON('')` would have failed on every pull request.
    ///
    /// A WHOLE token, at an [`OUTPUT_TOKEN_OPENERS`] boundary. As a bare
    /// substring `code=` is inside `barcode=1`, which writes `barcode` and
    /// leaves `code` the empty string, so a step gated on the `code` class
    /// would have been credited by a script that never sets it.
    fn writes(&self, name: &str) -> bool {
        let StepOutputs::Written(script) = self else {
            return true;
        };
        let needle = format!("{name}=");
        let mut from = 0usize;
        while let Some(offset) = script[from..].find(&needle) {
            let at = from + offset;
            from = at + needle.len();
            let opens_a_token = script[..at]
                .chars()
                .next_back()
                .is_none_or(|ch| ch.is_whitespace() || OUTPUT_TOKEN_OPENERS.contains(&ch));
            if opens_a_token {
                return true;
            }
        }
        false
    }
}

/// The text of one step's `run:` script, or `None` when it carries no `run:`.
///
/// The key's own line after the `run:` token, plus every following line
/// indented deeper than that key. NOT the step block whole: a `name:`, an
/// `env:` or an `if:` that merely mentions the output file writes nothing into
/// it, and reading the block whole credited a step on a word in its name.
fn run_script_of(block: &[&str]) -> Option<String> {
    let step_indent = indent_of(block.first()?);
    let key_column = step_indent + 2;
    let mut found = None;
    for (i, line) in block.iter().enumerate() {
        let trimmed = line.trim_start();
        let rest = match trimmed.strip_prefix("- ") {
            Some(item) if indent_of(line) == step_indent => item.trim_start().strip_prefix("run:"),
            _ if indent_of(line) == key_column => trimmed.strip_prefix("run:"),
            _ => None,
        };
        if let Some(rest) = rest {
            found = Some((i, rest));
            break;
        }
    }
    let (at, head) = found?;
    let mut script = String::from(head);
    for line in &block[at + 1..] {
        if line.trim().is_empty() {
            continue;
        }
        if indent_of(line) <= key_column {
            break;
        }
        script.push('\n');
        script.push_str(line.trim());
    }
    Some(script)
}

/// Every step of one job that can SET an output, by `id:`, and what it sets.
///
/// Two shapes, and no others. A `run:` step sets an output by appending to
/// [`GITHUB_OUTPUT`], so a `run:` step whose SCRIPT never names it produces
/// nothing: `- id: c` with `run: true` under it declares an id and writes no
/// output, and an output wired to it is the empty string on every event. A
/// `uses:` step is credited on its declaration alone.
fn output_producing_steps(job: &str) -> BTreeMap<String, StepOutputs> {
    let mut out = BTreeMap::new();
    for block in step_blocks(job) {
        let Some(id) = step_id_of(&block) else {
            continue;
        };
        let produces = if step_carries_key(&block, "uses:") {
            Some(StepOutputs::Any)
        } else {
            run_script_of(&block)
                .filter(|script| script.contains(GITHUB_OUTPUT))
                .map(StepOutputs::Written)
        };
        if let Some(produces) = produces {
            out.insert(id, produces);
        }
    }
    out
}

/// The legs a job's matrix declares, `key -> {leg, ...}`, in both YAML list
/// forms.
///
/// A matrix carrying `include:` or `exclude:` adds or removes legs this reader
/// does not model, so it reports NO legs at all and every `matrix.<key>`
/// condition in that job fails closed.
fn job_matrix_legs(block: &str) -> MatrixLegs {
    let lines: Vec<&str> = block.lines().collect();
    let mut out = MatrixLegs::new();
    let Some(at) = lines.iter().position(|l| l.trim() == "matrix:") else {
        return out;
    };
    let matrix_indent = indent_of(lines[at]);
    let mut i = at + 1;
    while i < lines.len() {
        let line = lines[i];
        if line.trim().is_empty() {
            i += 1;
            continue;
        }
        if indent_of(line) <= matrix_indent {
            break;
        }
        let key_indent = indent_of(line);
        let Some((key, value)) = line.trim().split_once(':') else {
            i += 1;
            continue;
        };
        let key = key.trim().to_string();
        if key == "include" || key == "exclude" {
            return MatrixLegs::new();
        }
        let value = value.trim();
        if let Some(inner) = value.strip_prefix('[').and_then(|v| v.strip_suffix(']')) {
            out.insert(
                key,
                inner
                    .split(',')
                    .map(|t| t.trim().trim_matches(['\'', '"']).to_string())
                    .filter(|t| !t.is_empty())
                    .collect(),
            );
            i += 1;
            continue;
        }
        if !value.is_empty() {
            i += 1;
            continue;
        }
        let mut legs = BTreeSet::new();
        i += 1;
        while i < lines.len() {
            let l = lines[i];
            if l.trim().is_empty() {
                i += 1;
                continue;
            }
            if indent_of(l) <= key_indent {
                break;
            }
            let Some(item) = l.trim().strip_prefix("- ") else {
                break;
            };
            legs.insert(item.trim().trim_matches(['\'', '"']).to_string());
            i += 1;
        }
        out.insert(key, legs);
    }
    out
}

/// Can this step-level `if:` condition stop the step running on a pull
/// request?
///
/// FAIL-CLOSED: anything not recognised as harmless disqualifies the step.
/// Recognised as harmless are `always()`, `success()`, and a
/// `matrix.<key> == <literal>` / `!= <literal>` LEG SELECTOR the job's own
/// matrix can satisfy: every leg of a PR-blocking job's matrix runs on every
/// pull request, so a step selected onto a leg that EXISTS runs on at least one
/// of them and can therefore fail one.
/// `github.event_name == 'push'`, `runner.os == 'Linux'` and anything with a
/// `||` do not qualify.
///
/// `grounded` names the selection outputs this step's job can actually read. A
/// selection condition over anything else is an expression over the empty
/// string: false on every event, so the step runs nowhere and is not
/// sanctioned.
///
/// `matrix` names the legs the step's own job declares. A selector whose key
/// the matrix does not carry, or whose literal is not one of that key's legs,
/// matches no leg at all: the step runs on no pull request while reading as an
/// ordinary leg-selected step, so it credits nothing. `!=` asks the same
/// question the other way round: some leg has to differ from the literal, or
/// the step is excluded from every leg there is.
fn step_if_is_pr_blocking_grounded(
    cond: &str,
    grounded: &GroundedOutputs,
    matrix: &MatrixLegs,
) -> bool {
    let cond = cond.trim();
    if cond.is_empty() {
        return true;
    }
    if cond.contains("||") {
        return false;
    }
    cond.split("&&").all(|term| {
        let t = term.trim();
        if t == "always()" || t == "success()" {
            return true;
        }
        // A sanctioned selection condition runs the step on exactly the pull
        // requests whose changed paths select it, so it can fail one, but
        // only where the value it reads exists.
        if t == SELECTION_CODE_IF {
            return grounded.contains(SELECTION_CODE_OUTPUT);
        }
        if t == SELECTION_DOCS_IF {
            return grounded.contains(SELECTION_DOCS_OUTPUT);
        }
        if selection_condition_package(t).is_some() {
            return grounded.contains(SELECTION_PKGS_OUTPUT);
        }
        let Some(rest) = t.strip_prefix("matrix.") else {
            return false;
        };
        let (key, literal, negated) = if let Some((key, literal)) = rest.split_once("==") {
            (key.trim(), literal.trim(), false)
        } else if let Some((key, literal)) = rest.split_once("!=") {
            (key.trim(), literal.trim(), true)
        } else {
            return false;
        };
        let literal = literal.trim_matches(['\'', '"']);
        let Some(legs) = matrix.get(key) else {
            return false;
        };
        if negated {
            legs.iter().any(|leg| leg != literal)
        } else {
            legs.contains(literal)
        }
    })
}

/// Every selection output, for the arms that ask about a CONDITION rather
/// than about a step in a workflow.
fn every_selection_output() -> GroundedOutputs {
    [
        SELECTION_CODE_OUTPUT,
        SELECTION_DOCS_OUTPUT,
        SELECTION_PKGS_OUTPUT,
    ]
    .into_iter()
    .map(str::to_string)
    .collect()
}

/// Every leg `ci.yml`'s matrix jobs declare, for the arms that ask about a
/// CONDITION rather than about a step in a job. An arm about the RESOLUTION of
/// a selector against a matrix builds its own.
fn every_matrix_leg() -> MatrixLegs {
    [
        ("shard", &["0", "1", "2", "3"][..]),
        ("lane", &["viz", "vizd"][..]),
        ("os", &["ubuntu-latest", "macos-latest"][..]),
    ]
    .into_iter()
    .map(|(key, legs)| {
        (
            key.to_string(),
            legs.iter().map(|leg| (*leg).to_string()).collect(),
        )
    })
    .collect()
}

/// [`step_if_is_pr_blocking_grounded`] with every selection output available
/// and every leg `ci.yml` declares: the question "is this CONDITION one of the
/// sanctioned shapes?", with grounding and leg resolution set aside.
fn step_if_is_pr_blocking(cond: &str) -> bool {
    step_if_is_pr_blocking_grounded(cond, &every_selection_output(), &every_matrix_leg())
}

/// Does this step-level `if:` hold when the classifier selected exactly
/// `selected`?
///
/// Only the three sanctioned selection terms consult the set: the per-package
/// form is true iff its package is in it, `code` iff the set is non-empty,
/// `docs` iff the set holds [`SELECTION_DOCS_MARKER`]. Every other term a
/// PR-blocking step can still carry (absent, `always()`, `success()`, a
/// `matrix.<key>` leg selector) does not depend on the selection and holds.
/// A condition this walk does not sanction never reaches here: its step was
/// already dropped by [`pr_blocking_workflow_texts`].
///
/// `code` follows the set being NON-EMPTY, which is the permissive reading for
/// a set whose only member is the `docs` marker. That shape is pinned by
/// `the_selection_evaluator_reads_the_code_and_docs_markers` and is never the
/// shape the totality arm evaluates, which is always one package name.
fn step_if_holds_under_selection(cond: &str, selected: &BTreeSet<String>) -> bool {
    cond.split("&&").all(|term| {
        let t = term.trim();
        if t == SELECTION_CODE_IF {
            return !selected.is_empty();
        }
        if t == SELECTION_DOCS_IF {
            return selected.contains(SELECTION_DOCS_MARKER);
        }
        match selection_condition_package(t) {
            Some(pkg) => selected.contains(pkg),
            None => true,
        }
    })
}

/// Drop every STEP of one job whose `if:` could stop it on a pull request.
///
/// `grounded` is the set of selection outputs THIS job can read, empty for a
/// job that does not need the classifier, so a selection condition there is not
/// sanctioned and its step goes. `matrix` is the legs THIS job declares, so a
/// leg selector is resolved against the matrix that would have to run it.
fn drop_gated_steps(job: &str, grounded: &GroundedOutputs, matrix: &MatrixLegs) -> String {
    retain_steps(job, |cond| {
        step_if_is_pr_blocking_grounded(cond, grounded, matrix)
    })
}

/// The indentation of one line.
fn indent_of(line: &str) -> usize {
    line.len() - line.trim_start().len()
}

/// One `<key>:` value, in every YAML scalar form the workflow tree uses, with
/// runs of whitespace folded to single spaces, and NEVER the empty string.
///
/// `key` is the key the value belongs to, spelled into the message an
/// unreadable form carries. `rest` is the text after the `key:` token on
/// `lines[at]`, and `key_column` is the column that token starts at: a scalar
/// CONTINUES on the following lines indented deeper than it, and stops at the
/// first non-blank line that is not. A blank line does not stop it: a block
/// scalar may span one, and the PR-blocking callers blank each comment to a
/// blank line before this reader sees it. The container-shell caller
/// ([`all_workflow_texts`]) is the exception and feeds RAW text, where a
/// comment inside a `run:` block is script content and folds in as such.
///
/// The forms: a plain scalar on the key's own line, a single- or double-quoted
/// one, a folded or literal block scalar (`>`, `>-`, `>+`, `|`, `|-`, `|+`),
/// and a plain scalar whose value begins on the following line. All of them
/// mean the same expression, and GitHub ignores the whitespace between its
/// tokens, which is why the value comes back folded.
///
/// FAIL CLOSED, twice. An unreadable form is an `Err` its caller turns into a
/// test failure, never an empty condition: an empty condition cannot stop a
/// step, so reading one is exactly how a gated step gets credited. An EMPTY
/// value is that same hole spelled in valid YAML. GitHub evaluates `if: ''` as
/// false and skips the step on every event, and an empty `outputs:` value is
/// the empty string every job that needs it reads, so it is an `Err` too.
fn read_scalar_value(
    key: &str,
    rest: &str,
    lines: &[&str],
    at: usize,
    key_column: usize,
) -> Result<String, String> {
    let value = read_scalar_form(key, rest, lines, at, key_column)?;
    if value.is_empty() {
        return Err(format!(
            "an empty `{key}:` value: `{key}: ''` and `{key}: \"\"` are valid \
             YAML and mean NOTHING at all"
        ));
    }
    Ok(value)
}

/// The scalar FORM of one `<key>:` value, folded, before the empty-value rule
/// [`read_scalar_value`] holds it to.
fn read_scalar_form(
    key: &str,
    rest: &str,
    lines: &[&str],
    at: usize,
    key_column: usize,
) -> Result<String, String> {
    let head = rest.trim();
    let mut continuation: Vec<&str> = Vec::new();
    for line in &lines[at + 1..] {
        if line.trim().is_empty() {
            continue;
        }
        if indent_of(line) <= key_column {
            break;
        }
        continuation.push(line.trim());
    }
    let folded = |parts: &[&str]| -> String {
        parts
            .join(" ")
            .split_whitespace()
            .collect::<Vec<_>>()
            .join(" ")
    };

    if let Some(indicator) = head.strip_prefix(['>', '|']) {
        if !matches!(indicator, "" | "-" | "+") {
            return Err(format!(
                "a block scalar header this reader cannot classify: `{key}: {head}`"
            ));
        }
        if continuation.is_empty() {
            return Err(format!("a block `{key}:` with no value under it"));
        }
        return Ok(folded(&continuation));
    }
    if head.is_empty() {
        if continuation.is_empty() {
            return Err(format!("an `{key}:` with no value at all"));
        }
        if continuation[0].starts_with("- ") {
            return Err(format!("an `{key}:` whose value is a sequence"));
        }
        return Ok(folded(&continuation));
    }
    if head.starts_with(['\'', '"']) {
        let quote = head.chars().next().expect("the head is not empty");
        if !continuation.is_empty() {
            return Err(format!(
                "a quoted `{key}:` continued on another line: {head}"
            ));
        }
        let inner = head
            .strip_prefix(quote)
            .and_then(|h| h.strip_suffix(quote))
            .ok_or_else(|| format!("an unterminated quoted `{key}:`: {head}"))?;
        if quote == '"' && inner.contains('\\') {
            return Err(format!("an escaped double-quoted `{key}:`: {head}"));
        }
        let inner = if quote == '\'' {
            inner.replace("''", "'")
        } else {
            inner.to_string()
        };
        return Ok(folded(&[inner.as_str()]));
    }
    if head.starts_with(['*', '&', '!']) {
        return Err(format!(
            "an anchor, alias or tag as an `{key}:` value: {head}"
        ));
    }
    let mut parts = vec![head];
    parts.extend(continuation);
    Ok(folded(&parts))
}

/// Keep the steps of one job whose every `if:` satisfies `keep`, and drop the
/// rest.
///
/// Steps are list items under `steps:`; the item indent is read from the first
/// one rather than hard-coded, and a step's own keys sit two spaces deeper. The
/// `if:` VALUE is read in every scalar form by [`read_scalar_value`], and a form
/// it cannot classify PANICS: this walk exists to decide whether a condition
/// can stop a step, so a condition it cannot read is not one it may skip past.
fn retain_steps<F: Fn(&str) -> bool>(job: &str, keep: F) -> String {
    let lines: Vec<&str> = job.lines().collect();
    let Some(steps_at) = lines.iter().position(|l| l.trim() == "steps:") else {
        return job.to_string();
    };
    let mut out: Vec<&str> = lines[..=steps_at].to_vec();
    let body: Vec<&str> = lines[steps_at + 1..].to_vec();

    let Some(step_indent) = body
        .iter()
        .find(|l| l.trim_start().starts_with("- "))
        .map(|l| indent_of(l))
    else {
        out.extend_from_slice(&body);
        return out.join("\n");
    };
    let is_step_start = |l: &str| indent_of(l) == step_indent && l.trim_start().starts_with("- ");

    let mut cur: Vec<&str> = Vec::new();
    let mut gated = false;
    for (i, &line) in body.iter().enumerate() {
        if is_step_start(line) {
            if !gated {
                out.append(&mut cur);
            }
            cur.clear();
            gated = false;
        }
        let trimmed = line.trim_start();
        // A step's `if:` is either its own key (two deeper than the item) or
        // the first key on the `- if: …` item line itself. Either way the value
        // may continue on the lines below it.
        let found = if indent_of(line) == step_indent + 2 {
            trimmed.strip_prefix("if:")
        } else if is_step_start(line) {
            trimmed
                .strip_prefix("- ")
                .and_then(|r| r.strip_prefix("if:"))
        } else {
            None
        };
        if let Some(rest) = found {
            let cond =
                read_scalar_value("if", rest, &body, i, step_indent + 2).unwrap_or_else(|why| {
                    panic!(
                        "{why}\n\nThe walk cannot say whether this step runs on \
                         a pull request, so it refuses to guess. Spell the `if:` \
                         as a NON-EMPTY plain, quoted or block scalar, or teach \
                         `read_scalar_form` the form. Never leave it unread: an \
                         unread condition reads as NO condition, and a step \
                         behind `github.event_name == 'push'` would then credit \
                         coverage."
                    )
                });
            if !keep(&cond) {
                gated = true;
            }
        }
        cur.push(line);
    }
    if !gated {
        out.append(&mut cur);
    }
    out.join("\n")
}

/// Drop every job that carries a job-level `if:` or `continue-on-error: true`
/// (four-space indent, directly under the two-space job key), then drop every
/// gated STEP of the jobs that survive.
///
/// `continue-on-error: true` is the one that reads harmless and is not: `fuzz`
/// and `miri` both run on every pull request and neither can turn one red, so
/// a package named only there is named in nothing that gates anything.
fn pr_blocking_jobs(text: &str) -> String {
    let jobs = jobs_of(text);
    let has_job_if = job_is_gated;
    let is_soft = |block: &str| {
        block.lines().any(|l| {
            l.starts_with("    continue-on-error:")
                && l.split(':').nth(1).is_some_and(|v| v.trim() == "true")
        })
    };

    // A job-level `if:` gates the job it sits on AND every job that `needs:`
    // it, transitively: a skipped dependency skips its dependants (GitHub's
    // implicit `success()`), so a job with no `if:` of its own that needs a
    // gated one runs on exactly the events the gate runs on. No job in ci.yml
    // is that shape today; the rule is pinned on synthetic input by
    // `only_unfiltered_pull_request_workflows_and_ungated_jobs_are_pr_blocking`,
    // so it is in place before the next gate job arrives.
    // `continue-on-error: true` does NOT propagate: a soft job "succeeds" even
    // when it fails, so its dependants still run.
    let mut gated: BTreeSet<String> = jobs
        .iter()
        .filter(|(_, block)| has_job_if(block))
        .map(|(name, _)| name.clone())
        .collect();
    loop {
        let before = gated.len();
        for (name, block) in &jobs {
            if !gated.contains(name) && job_needs_of(block).iter().any(|n| gated.contains(n)) {
                gated.insert(name.clone());
            }
        }
        if gated.len() == before {
            break;
        }
    }

    // The selection outputs the classifier publishes, and which jobs can read
    // them. A job that does not need the classifier reads an empty string from
    // its outputs, so a step gated on one runs on NO event: that is not a
    // selected step, it is an off step, and crediting it would put a package's
    // coverage behind a condition that is never true.
    let declared = declared_selection_outputs(&jobs);
    let no_outputs: GroundedOutputs = BTreeSet::new();

    jobs.iter()
        .filter(|(name, block)| !gated.contains(name) && !is_soft(block))
        .map(|(_, block)| {
            let grounded = if job_needs_of(block).iter().any(|n| n == SELECTION_JOB) {
                &declared
            } else {
                &no_outputs
            };
            drop_gated_steps(block, grounded, &job_matrix_legs(block))
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// The job ids a job-level `needs:` names — inline `[a, b]`, a bare `a`, or
/// the block form (`needs:` followed by `      - a` items).
fn job_needs(block: &str) -> Result<Vec<String>, String> {
    let lines: Vec<&str> = block.lines().collect();
    let Some(i) = lines.iter().position(|l| l.starts_with("    needs:")) else {
        return Ok(Vec::new());
    };
    let value = lines[i]["    needs:".len()..].trim();
    if let Some(inner) = value.strip_prefix('[').and_then(|v| v.strip_suffix(']')) {
        return Ok(inner
            .split(',')
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect());
    }
    if !value.is_empty() {
        return Ok(vec![value.to_string()]);
    }
    // A BLOCK SEQUENCE SITS AT EITHER INDENT. YAML lets a sequence under a
    // mapping key start at the key's own column, so `needs:` followed by
    // `    - lint` is the same dependency as one followed by `      - lint`.
    // Reading only the deeper form returns an empty list, and an empty list is
    // a job that owes no guard, so the form is read at both columns and a
    // `needs:` with no value and no item under it is a refusal.
    let items: Vec<String> = lines[i + 1..]
        .iter()
        .take_while(|l| l.starts_with("      - ") || l.starts_with("    - "))
        .map(|l| l.trim_start().trim_start_matches("- ").trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    if items.is_empty() {
        return Err(format!(
            "a `needs:` this walk cannot read: `{}` carries no inline value and \
             no sequence item under it",
            lines[i]
        ));
    }
    Ok(items)
}

/// [`job_needs`] for a caller that has no file name to name, panicking on a
/// form the reader cannot classify.
fn job_needs_of(block: &str) -> Vec<String> {
    job_needs(block).unwrap_or_else(|why| panic!("{why}"))
}

/// The PR-BLOCKING text of every workflow, comments stripped, keyed by file.
///
/// "PR-blocking" = an unfiltered `pull_request` trigger, minus every job that
/// carries a job-level `if:` (module docs explain why both filters exist and
/// what was measured without them).
fn pr_blocking_workflow_texts() -> BTreeMap<String, String> {
    let dir = repo_root().join(".github/workflows");
    let mut out = BTreeMap::new();
    let entries =
        std::fs::read_dir(&dir).unwrap_or_else(|e| panic!("cannot read {}: {e}", dir.display()));
    let mut seen_any = 0usize;
    for entry in entries.flatten() {
        let path = entry.path();
        let name = entry.file_name().to_string_lossy().into_owned();
        if !(name.ends_with(".yml") || name.ends_with(".yaml")) {
            continue;
        }
        seen_any += 1;
        let raw = std::fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
        let stripped: String = raw
            .lines()
            .map(strip_yaml_comment)
            .collect::<Vec<_>>()
            .join("\n");
        if !runs_on_every_pull_request(&stripped) {
            continue;
        }
        out.insert(name, pr_blocking_jobs(&stripped));
    }
    assert!(
        seen_any >= 5,
        "the workflow walk found only {seen_any} file(s) under {} — it is not \
         reaching the workflows",
        dir.display()
    );
    assert!(
        !out.is_empty(),
        "no workflow was classified as running on every pull request — the \
         trigger classifier is broken, and this gate would then demand the \
         impossible of every package"
    );
    out
}

/// The first PR-blocking workflow whose text names `pkg` in a test command.
fn workflows_name(texts: &BTreeMap<String, String>, pkg: &str) -> Option<String> {
    texts
        .iter()
        .find(|(_, text)| {
            logical_lines(text.lines())
                .iter()
                .any(|l| line_runs_tests_of(l, pkg))
        })
        .map(|(file, _)| file.clone())
}

// ---------------------------------------------------------------------------
// Totality under a hypothetical selection.
// ---------------------------------------------------------------------------

/// One PR-blocking workflow's text, with every step dropped whose sanctioned
/// condition is false when the classifier selected exactly `selected`.
///
/// Pure: it reads text and a set and returns text, so a caller can ask what any
/// selection would run without a workflow run, a network call or a clock.
fn workflow_under_selection(text: &str, selected: &BTreeSet<String>) -> String {
    let keep = |cond: &str| step_if_holds_under_selection(cond, selected);
    let jobs = jobs_of(text);
    if jobs.is_empty() {
        return retain_steps(text, keep);
    }
    jobs.iter()
        .map(|(_, block)| retain_steps(block, keep))
        .collect::<Vec<_>>()
        .join("\n")
}

/// Which of `packages` a PR-blocking step still names once the classifier has
/// selected exactly `selected`.
fn packages_credited_under_selection(
    texts: &BTreeMap<String, String>,
    selected: &BTreeSet<String>,
    packages: &BTreeSet<String>,
) -> BTreeSet<String> {
    let under: BTreeMap<String, String> = texts
        .iter()
        .map(|(file, text)| (file.clone(), workflow_under_selection(text, selected)))
        .collect();
    packages
        .iter()
        .filter(|pkg| workflows_name(&under, pkg).is_some())
        .cloned()
        .collect()
}

/// The packages that stop being credited when the classifier selects exactly
/// that one package, sorted, so the failure names every one of them.
///
/// This is the shape a selection rule breaks silently: the step that runs a
/// package's tests gated on a selection the change to that package does not
/// produce, so the pull request that most needs the test is the one that skips
/// it, and every other pull request keeps it green.
fn packages_lost_to_their_own_selection(
    texts: &BTreeMap<String, String>,
    packages: &BTreeSet<String>,
) -> Vec<String> {
    packages
        .iter()
        .filter(|pkg| {
            let selected: BTreeSet<String> = [(*pkg).clone()].into_iter().collect();
            !packages_credited_under_selection(texts, &selected, &selected).contains(*pkg)
        })
        .cloned()
        .collect()
}

// ---------------------------------------------------------------------------
// Workspace members, and which of them carry tests.
// ---------------------------------------------------------------------------

/// The `members = [ ... ]` array of the root manifest, globs expanded.
///
/// Hand-rolled rather than `cargo metadata` on purpose: a test that shells out
/// to cargo inherits cargo's lock and its multi-second resolve, and the
/// property under test is what the MANIFEST declares, which is exactly what a
/// maintainer reads.
fn workspace_member_dirs() -> Vec<PathBuf> {
    let root = repo_root();
    let manifest = std::fs::read_to_string(root.join("Cargo.toml")).expect("root Cargo.toml");
    let start = manifest
        .find("members = [")
        .expect("root Cargo.toml declares `members = [`");
    let rest = &manifest[start..];
    let end = rest
        .find("\n]")
        .expect("the members array is closed by a `]`");
    let body = &rest[..end];

    let mut out = Vec::new();
    for line in body.lines() {
        let line = line.trim();
        if line.starts_with('#') {
            continue;
        }
        let Some(open) = line.find('"') else { continue };
        let Some(close_rel) = line[open + 1..].find('"') else {
            continue;
        };
        let entry = &line[open + 1..open + 1 + close_rel];
        if let Some(parent) = entry.strip_suffix("/*") {
            let dir = root.join(parent);
            let mut expanded: Vec<PathBuf> = std::fs::read_dir(&dir)
                .unwrap_or_else(|e| panic!("cannot expand glob {entry}: {e}"))
                .flatten()
                .map(|e| e.path())
                .filter(|p| p.join("Cargo.toml").is_file())
                .collect();
            expanded.sort();
            out.extend(expanded);
        } else {
            out.push(root.join(entry));
        }
    }
    assert!(
        out.len() > 20,
        "the members walk found only {} entries — it is not parsing the root \
         manifest",
        out.len()
    );
    out
}

/// The `name = "..."` of a crate manifest.
///
/// Read from the manifest rather than inferred from the directory because
/// they DIVERGE: `cerulion_wire/` publishes as `cerulion-wire`, and a walk
/// that guessed from the path would demand a `-p cerulion_wire` step that
/// cargo would reject.
fn package_name(dir: &Path) -> String {
    let text = std::fs::read_to_string(dir.join("Cargo.toml"))
        .unwrap_or_else(|e| panic!("cannot read {}/Cargo.toml: {e}", dir.display()));
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("name") {
            let rest = rest.trim_start();
            if let Some(rest) = rest.strip_prefix('=') {
                let rest = rest.trim();
                if let Some(inner) = rest.strip_prefix('"') {
                    if let Some(end) = inner.find('"') {
                        return inner[..end].to_string();
                    }
                }
            }
        }
        // Stop at the next table: a `name` under `[[bin]]` is not the package.
        if line.starts_with('[') && !line.starts_with("[package]") {
            break;
        }
    }
    panic!("{}/Cargo.toml declares no package name", dir.display());
}

/// Does this package carry tests a CI step could run?
///
/// Two sources, matching what `cargo test -p <name>` would execute:
///   * an integration-test file — `tests/*.rs` at depth 1 (a `tests/ui/**`
///     trybuild source or a `tests/common/mod.rs` helper is not its own
///     target, which is why the check is depth-1);
///   * a test ATTRIBUTE anywhere under `src/` (the `--lib` unit suite, which
///     for several packages here is the ONLY suite).
///
/// Doctests are deliberately NOT detected — see the module docs for why that
/// is a stated limitation.
fn has_tests(dir: &Path) -> bool {
    let tests_dir = dir.join("tests");
    if let Ok(entries) = std::fs::read_dir(&tests_dir) {
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_file() && p.extension().is_some_and(|e| e == "rs") {
                return true;
            }
        }
    }
    src_has_test_attr(&dir.join("src"))
}

/// Attribute forms that make a function a test target.
///
/// PREFIXES, not exact strings: `#[tokio::test(flavor = "multi_thread")]` is
/// the shape the exact `#[tokio::test]` match missed entirely, so a package
/// whose whole suite is async read as having no tests and was never demanded
/// of. `#[test_case` / `#[rstest` are the same class one crate away.
const TEST_ATTR_PREFIXES: &[&str] = &["#[test]", "#[tokio::test", "#[test_case", "#[rstest"];

fn src_has_test_attr(dir: &Path) -> bool {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return false;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_dir() {
            if src_has_test_attr(&p) {
                return true;
            }
        } else if p.extension().is_some_and(|e| e == "rs") {
            if let Ok(text) = std::fs::read_to_string(&p) {
                if TEST_ATTR_PREFIXES.iter().any(|a| text.contains(a)) {
                    return true;
                }
            }
        }
    }
    false
}

/// `package name -> directory` for every member that carries tests.
fn packages_with_tests() -> BTreeMap<String, PathBuf> {
    let mut out = BTreeMap::new();
    for dir in workspace_member_dirs() {
        if !dir.join("Cargo.toml").is_file() {
            panic!(
                "{} is declared in the root `members` but has no Cargo.toml — \
                 a deleted crate must be removed from the manifest",
                dir.display()
            );
        }
        if has_tests(&dir) {
            out.insert(package_name(&dir), dir);
        }
    }
    assert!(
        out.len() >= 20,
        "only {} member(s) were classified as having tests — the classifier is \
         not reading the tree",
        out.len()
    );
    out
}

// ---------------------------------------------------------------------------
// THE GATE
// ---------------------------------------------------------------------------

#[test]
fn every_package_with_tests_is_named_in_a_ci_test_step() {
    let texts = pr_blocking_workflow_texts();
    let with_tests = packages_with_tests();
    let exempt: BTreeMap<&str, &str> = EXEMPT_PACKAGES.iter().copied().collect();

    let mut covered: BTreeMap<String, String> = BTreeMap::new();
    let mut uncovered: Vec<String> = Vec::new();

    for (pkg, dir) in &with_tests {
        match workflows_name(&texts, pkg) {
            Some(file) => {
                covered.insert(pkg.clone(), file);
            }
            None => {
                if !exempt.contains_key(pkg.as_str()) {
                    uncovered.push(format!(
                        "  {pkg}  ({})",
                        dir.strip_prefix(repo_root()).unwrap_or(dir).display()
                    ));
                }
            }
        }
    }

    assert!(
        uncovered.is_empty(),
        "these workspace packages have tests that run in NO CI job:\n{}\n\n\
         Every test step in .github/workflows/ci.yml names its packages \
         explicitly (there is no blanket `cargo test --workspace` — it \
         deadlocks on iceoryx2's shared-memory singleton), so a package is run \
         only if a step names it.\n\
         FIX: add `run: cargo test -p <package>` to a job in \
         .github/workflows/ (the `crate-tests` job is where the light packages \
         live), or — if it genuinely must not run — add it to EXEMPT_PACKAGES \
         in this file WITH A REASON.\n\
         A mention inside a YAML comment does not count: comments are stripped \
         before the scan, deliberately.",
        uncovered.join("\n")
    );

    // ---- the other direction: no stale or wrong exemption -----------------
    let mut bad_exemptions: Vec<String> = Vec::new();
    for (pkg, reason) in EXEMPT_PACKAGES {
        assert!(
            !reason.trim().is_empty(),
            "the EXEMPT_PACKAGES entry for `{pkg}` carries an empty reason — \
             an exemption without a reason is a hole nobody can review"
        );
        if let Some(file) = covered.get(*pkg) {
            bad_exemptions.push(format!(
                "  {pkg}: exempt, but {file} DOES name it — delete the exemption"
            ));
        } else if !with_tests.contains_key(*pkg) {
            bad_exemptions.push(format!(
                "  {pkg}: exempt, but it is not a workspace member with tests — \
                 delete the exemption (a waiver that describes nothing \
                 pre-authorises the next hole)"
            ));
        }
    }
    assert!(
        bad_exemptions.is_empty(),
        "EXEMPT_PACKAGES is stale:\n{}",
        bad_exemptions.join("\n")
    );

    // ---- anti-tautology ---------------------------------------------------
    // Without this, a stripper that emptied every workflow, or a matcher that
    // never matched, would make the assertions above vacuous in the SAFE
    // direction (nothing covered => nothing to contradict) only if the
    // exemption list also grew — but a matcher that ALWAYS matched would make
    // the coverage half vacuous silently. Require real, specific hits.
    assert!(
        covered.len() >= 20,
        "only {} package(s) were found named in a workflow — the matcher or the \
         comment stripper is broken, and this gate would be vacuous",
        covered.len()
    );
    for anchor in ["cerulion_core", "cerulion_cli_engine", "cerulion_vizd"] {
        assert!(
            covered.contains_key(anchor),
            "`{anchor}` is not detected as covered — it certainly is, so the \
             matcher is broken"
        );
    }
}

/// The name-boundary rule is what keeps `cerulion_viz` and `cerulion_vizd`
/// apart, and it is asserted directly rather than trusted: with a plain
/// `contains`, deleting the `cerulion_viz` step would leave the gate green
/// because the `cerulion_vizd` step's text still contains its name.
#[test]
fn a_longer_package_name_does_not_cover_its_own_prefix() {
    let texts: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "      - run: cargo test -p cerulion_vizd -- --test-threads=1\n".to_string(),
    )]
    .into_iter()
    .collect();

    assert!(
        workflows_name(&texts, "cerulion_vizd").is_some(),
        "the exact name must match"
    );
    assert!(
        workflows_name(&texts, "cerulion_viz").is_none(),
        "`cerulion_viz` must NOT be reported covered by a `cerulion_vizd` step"
    );
    // The sharded form is recognised too, under the same boundary rule.
    let sharded: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "      - run: ./tools/scripts/ci_test_shard.sh cerulion_core 0 4\n".to_string(),
    )]
    .into_iter()
    .collect();
    assert!(workflows_name(&sharded, "cerulion_core").is_some());
    assert!(workflows_name(&sharded, "cerulion_cor").is_none());
}

/// The comment stripper, pinned on both sides — over-stripping fails closed,
/// under-stripping makes a coverage claim satisfiable by prose.
#[test]
fn yaml_comments_are_stripped_and_nothing_else_is() {
    assert_eq!(strip_yaml_comment("  # cargo test -p ghost"), "");
    assert_eq!(strip_yaml_comment("# cargo test -p ghost"), "");
    assert_eq!(
        strip_yaml_comment("        run: cargo test -p real # why"),
        "        run: cargo test -p real"
    );
    // A `#` NOT preceded by whitespace is not a comment opener.
    assert_eq!(
        strip_yaml_comment("        run: echo a#b -p real"),
        "        run: echo a#b -p real"
    );
    assert_eq!(
        strip_yaml_comment("        run: cargo test -p real"),
        "        run: cargo test -p real"
    );

    // And end to end: a package named ONLY in a comment is not covered.
    let texts: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "      # TODO: cargo test -p ghost_pkg\n"
            .lines()
            .map(strip_yaml_comment)
            .collect::<Vec<_>>()
            .join("\n"),
    )]
    .into_iter()
    .collect();
    assert!(
        workflows_name(&texts, "ghost_pkg").is_none(),
        "a package mentioned only in a YAML comment must not read as covered"
    );
}

/// `tools/scripts/ci_test_shard.sh --check` proves the shard partition is TOTAL and
/// DISJOINT — no test file runs twice, and none runs in no shard at all.
///
/// It is driven from here rather than left to CI alone for the same reason the
/// gate above exists: the shard split is the mechanism that decides what runs,
/// so a developer must be able to break it and see it break locally.
#[cfg(unix)]
#[test]
fn the_ci_test_shard_partition_is_total_and_disjoint() {
    let script = repo_root().join("tools/scripts/ci_test_shard.sh");
    assert!(script.is_file(), "{} is missing", script.display());

    let out = std::process::Command::new("bash")
        .arg(&script)
        .arg("--check")
        .current_dir(repo_root())
        .output()
        .expect("running tools/scripts/ci_test_shard.sh --check");

    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success(),
        "tools/scripts/ci_test_shard.sh --check FAILED — the shard split is not a \
         partition, so some test file would run twice or not at all.\n\
         stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        stdout.contains("total and disjoint"),
        "the --check verdict line is missing; got:\n{stdout}"
    );

    // The ONE routing exception must be reported, by name and by shard.
    //
    // `--check` pins `macro_compile_fail_test` to a fixed shard and holds it out
    // of the rotation, so every other file keeps the shard
    // `.github/workflows/ci.yml`'s package map was balanced against; why, in one
    // place, is `PINNED_TEST` in `tools/scripts/ci_test_shard.sh`. The
    // assertions above cannot see any of that: a pin that drifted to another
    // shard, or one whose target file was renamed away so it rejoined the
    // round-robin, both leave the partition perfectly total and disjoint.
    //
    // So this asserts the LINE, which is what makes the pin observable. Without
    // it the pin's own guard can go inert, silently, and every file after the
    // pinned one moves to another shard.
    let expected_pin = "pinned: macro_compile_fail_test -> shard 2";
    assert!(
        stdout.contains(expected_pin),
        "the --check pin line is missing.\n\
         Expected a line containing: {expected_pin}\n\
         Either the pin moved (re-balance the package map in \
         .github/workflows/ci.yml to match), or its target file was renamed \
         or deleted (see PINNED_TEST in tools/scripts/ci_test_shard.sh).\n\
         got:\n{stdout}"
    );
}

/// `--check` finds the pinned file in a listing far longer than a pipe holds.
///
/// The pinned name is the listing's FIRST line and the listing runs to several
/// hundred kilobytes, so a membership test that pipes the listing into `grep -q`
/// has grep exit on line one while the writer still holds most of the listing:
/// the writer takes SIGPIPE, and under `pipefail` the file reads as absent. A
/// tests directory of generated empty files builds that listing on every run,
/// where the real listing of a few kilobytes loses the race only now and then.
#[cfg(unix)]
#[test]
fn the_shard_check_finds_the_pinned_file_in_a_listing_longer_than_a_pipe_holds() {
    let script = repo_root().join("tools/scripts/ci_test_shard.sh");
    let package = tempfile::tempdir().expect("a package directory");
    let tests = package.path().join("tests");
    std::fs::create_dir(&tests).expect("the package's tests directory");
    std::fs::write(tests.join("macro_compile_fail_test.rs"), "").expect("the pinned file");
    // 4000 names of 207 bytes that all sort after the pinned one: about 830 KB.
    let pad = "x".repeat(200);
    for i in 0..4000 {
        std::fs::write(tests.join(format!("z_{pad}_{i:04}.rs")), "").expect("a test file");
    }

    let out = std::process::Command::new("bash")
        .arg(&script)
        .args(["--check", "cerulion_core", "4"])
        .arg(package.path())
        .current_dir(repo_root())
        .output()
        .expect("running tools/scripts/ci_test_shard.sh --check on the generated package");

    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success(),
        "--check refused a package whose pinned file is on disk.\n\
         stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    // The 4000 others round robin to 1000 a shard, and the pinned file joins shard 2.
    for line in [
        "shard 0/4: 1000 test file(s)",
        "shard 1/4: 1000 test file(s)",
        "shard 2/4: 1001 test file(s)",
        "shard 3/4: 1000 test file(s)",
        "pinned: macro_compile_fail_test -> shard 2/4",
    ] {
        assert!(
            stdout.lines().any(|l| l.starts_with(line)),
            "the --check output lacks a line starting {line:?}; got:\n{stdout}"
        );
    }
}

/// The shells a shard-script test runs under: `bash` from `PATH`, and
/// `/bin/bash` whenever that file exists. On macOS that is bash 3.2, the oldest
/// the script's header promises; on Linux it is usually the same bash again.
#[cfg(unix)]
fn shard_script_shells() -> Vec<PathBuf> {
    let mut shells = vec![PathBuf::from("bash")];
    let system = PathBuf::from("/bin/bash");
    if system.is_file() {
        shells.push(system);
    }
    shells
}

/// A synthetic checkout for the shard script's `--with` arms: a copy of the
/// script and a `crates/` tree whose packages each break one rule.
#[cfg(unix)]
fn with_tree() -> tempfile::TempDir {
    let root = tempfile::tempdir().expect("a synthetic checkout");
    let write = |rel: &str, text: &str| {
        let path = root.path().join(rel);
        std::fs::create_dir_all(path.parent().expect("a parent directory"))
            .expect("the file's directory");
        std::fs::write(&path, text).expect("a synthetic file");
    };
    let script = std::fs::read_to_string(repo_root().join("tools/scripts/ci_test_shard.sh"))
        .expect("read tools/scripts/ci_test_shard.sh");
    write("tools/scripts/ci_test_shard.sh", &script);
    let manifest = |name: &str| format!("[package]\nname = \"{name}\"\nversion = \"0.1.0\"\n");
    // The shard's package: three files, so shard 1 of 4 holds `b` and shard 3
    // holds none.
    write("crates/core/Cargo.toml", &manifest("core"));
    for t in ["a", "b", "c"] {
        write(&format!("crates/core/tests/{t}.rs"), "");
    }
    // Two clean extras. `ok` carries a binary with `test = false`, a
    // `#[cfg(test)]` (not a test) and inline code in a doc comment (not a block).
    write(
        "crates/fx/ok/Cargo.toml",
        &format!(
            "{}\n[[bin]]\nname = \"p\"\npath = \"tests/ui/p.rs\"\ntest = false\n",
            manifest("ok")
        ),
    );
    write(
        "crates/fx/ok/src/lib.rs",
        "//! Inline `code` only.\n#[cfg(test)]\nmod t {}\n",
    );
    write("crates/fx/ok/tests/ok_one.rs", "");
    write("crates/fx/ok/tests/ok_two.rs", "");
    write("crates/fx/ok/tests/ui/p.rs", "fn main() {}\n");
    write(
        "crates/fx/ok2/Cargo.toml",
        &format!(
            "{}\n[lib] # the library\npath = './src/lib.rs'\n\n[[bin]]  # a program\nname = \"q\"\npath = \"tests/ui/q.rs\"\ntest = false\n",
            manifest("ok2")
        ),
    );
    write("crates/fx/ok2/tests/ok2_t.rs", "");
    // One package per refusal, each with a test file of its own name so the
    // refusal is the only thing wrong with it.
    let broken: &[(&str, &str, &str)] = &[
        ("ut1", "src/lib.rs", "#[test]\nfn t() {}\n"),
        (
            "ut2",
            "src/lib.rs",
            "#[tokio::test(flavor = \"multi_thread\")]\nasync fn t() {}\n",
        ),
        ("ut3", "src/lib.rs", "#[test_log::test]\nfn t() {}\n"),
        ("ut4", "src/lib.rs", "#[rstest]\nfn t() {}\n"),
        ("dc1", "src/lib.rs", "//! ```\n//! let x = 1;\n//! ```\n"),
        (
            "dc2",
            "src/lib.rs",
            "/// ~~~\n/// let x = 1;\n/// ~~~\npub fn f() {}\n",
        ),
        ("dc3", "src/lib.rs", "#[doc = \"text\"]\npub fn f() {}\n"),
        (
            "dc4",
            "src/lib.rs",
            "#![doc = include_str!(\"../README.md\")]\n",
        ),
        ("dc5", "src/lib.rs", "/** text */\npub fn f() {}\n"),
        (
            "dc6",
            "src/lib.rs",
            "/// Example:\n///\n///     let x = 1;\npub fn f() {}\n",
        ),
        ("nm", "tests/sub/main.rs", ""),
        ("col", "tests/b.rs", ""),
    ];
    for (name, rel, text) in broken {
        write(&format!("crates/fx/{name}/Cargo.toml"), &manifest(name));
        write(&format!("crates/fx/{name}/{rel}"), text);
        if *name != "col" {
            write(&format!("crates/fx/{name}/tests/{name}_t.rs"), "");
        }
    }
    write(
        "crates/fx/tt/Cargo.toml",
        &format!(
            "{}\n[[test]]\nname = \"extra\"\npath = \"t/extra.rs\"\n",
            manifest("tt")
        ),
    );
    write("crates/fx/tt/tests/tt_t.rs", "");
    write(
        "crates/fx/bn/Cargo.toml",
        &format!(
            "{}\n[[bin]] # a program\nname = \"p\"\npath = \"tests/ui/p.rs\"\n",
            manifest("bn")
        ),
    );
    write("crates/fx/bn/tests/bn_t.rs", "");
    for (name, table) in [
        (
            "ex",
            "[[example]]\nname = \"e\"\npath = \"e.rs\"\ntest = true\n",
        ),
        (
            "be",
            "[[bench]]\nname = \"b\"\npath = \"b.rs\"\ntest = true\n",
        ),
        ("lp", "[lib]\npath = \"lib.rs\"\n"),
    ] {
        write(
            &format!("crates/fx/{name}/Cargo.toml"),
            &format!("{}\n{table}", manifest(name)),
        );
        write(&format!("crates/fx/{name}/tests/{name}_t.rs"), "");
    }
    write("crates/fx/nt/Cargo.toml", &manifest("nt"));
    write("crates/fx/et/Cargo.toml", &manifest("et"));
    std::fs::create_dir_all(root.path().join("crates/fx/et/tests")).expect("an empty tests dir");
    // Two manifests that claim one name.
    write("crates/d1/Cargo.toml", &manifest("dup"));
    write("crates/d1/tests/d.rs", "");
    write("crates/d2/Cargo.toml", &manifest("dup"));
    write("crates/d2/tests/d.rs", "");
    // A stub `cargo` that prints the command it was handed, and a
    // `cargo-nextest` for the script's install check.
    write(
        "stub/cargo",
        "#!/bin/sh\nprintf 'cargo'; printf ' %s' \"$@\"; printf '\\n'\n",
    );
    write("stub/cargo-nextest", "#!/bin/sh\nexit 0\n");
    for stub in ["stub/cargo", "stub/cargo-nextest"] {
        let path = root.path().join(stub);
        let mut perms = std::fs::metadata(&path).expect("the stub").permissions();
        std::os::unix::fs::PermissionsExt::set_mode(&mut perms, 0o755);
        std::fs::set_permissions(&path, perms).expect("make the stub executable");
    }
    root
}

/// Run the synthetic checkout's script: `(exit code, stdout, stderr)`.
#[cfg(unix)]
fn run_with_tree(
    shell: &Path,
    root: &Path,
    args: &[&str],
    env: &[(&str, &str)],
) -> (Option<i32>, String, String) {
    let mut cmd = std::process::Command::new(shell);
    cmd.arg(root.join("tools/scripts/ci_test_shard.sh"))
        .args(args)
        .current_dir(root)
        .env_remove("CI_SELECTED_PACKAGES")
        .env_remove("CI_TEST_SHARD_EXTRA")
        .env_remove("CI_TEST_SHARD_ARCHIVE")
        .env_remove("CI_TEST_SHARD_ARCHIVE_RUSTC")
        .env_remove("CI_TEST_SHARD_ARCHIVE_PROFILE_DEBUG")
        .env_remove("CI_TEST_SHARD_EXTRACT_DIR")
        .env_remove("CI_TEST_SHARD_PROFILE")
        .env_remove("CARGO_PROFILE_DEV_DEBUG")
        .env(
            "PATH",
            format!(
                "{}:{}",
                root.join("stub").display(),
                std::env::var("PATH").unwrap_or_default()
            ),
        );
    for (key, value) in env {
        cmd.env(key, value);
    }
    let out = cmd.output().expect("run the synthetic shard script");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `--with`: each package rides the selection on its own, in command-line
/// order, the shard's own `-p` only with a target after it, and the archive
/// filterset joins one clause per riding package. Every vector is written out
/// by hand.
#[cfg(unix)]
#[test]
fn a_with_package_rides_the_selection_on_its_own() {
    let tree = with_tree();
    let root = tree.path();
    let lines = |v: &[&str]| v.iter().map(|l| format!("{l}\n")).collect::<String>();
    let core_b = ["-p", "core", "--test", "b"];
    let ok = ["-p", "ok", "--test", "ok_one", "--test", "ok_two"];
    let both: Vec<&str> = core_b.iter().chain(ok.iter()).copied().collect();
    let skip_core = |sel: &str| format!("selection: skipped core shard 1 (selected: {sel})\n");
    let skip_ok =
        |sel: &str| format!("selection: skipped ok beside core shard 1 (selected: {sel})\n");
    let cases: Vec<(Vec<&str>, Option<&str>, String, String)> = vec![
        (
            vec!["--list", "core", "1", "4", "--with", "ok"],
            None,
            lines(&both),
            String::new(),
        ),
        (
            vec!["--list", "core", "1", "4", "--with", "ok"],
            Some("[\"core\"]"),
            lines(&core_b),
            skip_ok("[\"core\"]"),
        ),
        (
            vec!["--list", "core", "1", "4", "--with", "ok"],
            Some("[\"ok\"]"),
            lines(&ok),
            skip_core("[\"ok\"]"),
        ),
        (
            vec!["--list", "core", "1", "4", "--with", "ok"],
            Some("[]"),
            String::new(),
            format!("{}{}", skip_core("[]"), skip_ok("[]")),
        ),
        (
            vec!["--list", "core", "1", "4", "--with", "ok2", "--with", "ok"],
            Some("[\"ok\", \"ok2\"]"),
            lines(&[
                "-p", "ok2", "--test", "ok2_t", "-p", "ok", "--test", "ok_one", "--test", "ok_two",
            ]),
            skip_core("[\"ok\", \"ok2\"]"),
        ),
        // Shard 3 holds none of core's files: core's `-p` would select every
        // test it has, so only the extra is named.
        (
            vec!["--list", "core", "3", "4", "--with", "ok"],
            None,
            lines(&ok),
            String::new(),
        ),
        // The package directory may come before or after `--with`.
        (
            vec!["--list", "core", "1", "4", "--with", "ok", "crates/core"],
            None,
            lines(&both),
            String::new(),
        ),
    ];
    for shell in shard_script_shells() {
        for (args, sel, stdout, stderr) in &cases {
            let env: Vec<(&str, &str)> = sel
                .map(|s| ("CI_SELECTED_PACKAGES", s))
                .into_iter()
                .collect();
            let got = run_with_tree(&shell, root, args, &env);
            assert_eq!(
                got,
                (Some(0), stdout.clone(), stderr.clone()),
                "{} {args:?} under selection {sel:?}",
                shell.display()
            );
        }
        // The run mode hands that vector to nextest, and says what it runs.
        let (code, stdout, _) =
            run_with_tree(&shell, root, &["core", "3", "4", "--with", "ok"], &[]);
        assert_eq!(code, Some(0), "{}", shell.display());
        assert!(
            stdout.contains("shard 3/4 of core holds none of its files")
                && stdout.contains("shard 3/4 of core, running ok\n")
                && stdout
                    .contains("cargo nextest run --profile ci -p ok --test ok_one --test ok_two\n"),
            "{}: {stdout}",
            shell.display()
        );
        // With no extra riding, an empty shard is still the EMPTY notice.
        let (code, stdout, _) = run_with_tree(
            &shell,
            root,
            &["core", "3", "4", "--with", "ok"],
            &[("CI_SELECTED_PACKAGES", "[\"core\"]")],
        );
        assert_eq!(code, Some(0));
        assert!(
            stdout.contains("is EMPTY") && !stdout.contains("cargo nextest"),
            "{stdout}"
        );
        // The archive mode: one clause per riding package.
        let archive = root.join("a.tar.zst");
        std::fs::write(&archive, "").expect("a stand-in archive");
        let archive = archive.display().to_string();
        let (code, stdout, _) = run_with_tree(
            &shell,
            root,
            &["--list", "core", "1", "4", "--with", "ok"],
            &[("CI_TEST_SHARD_ARCHIVE", archive.as_str())],
        );
        assert_eq!(code, Some(0));
        assert_eq!(
            stdout.lines().last(),
            Some("(package(core) and (binary(=b))) or (package(ok) and (binary(=ok_one) + binary(=ok_two)))"),
            "{stdout}"
        );
        let (_, stdout, _) = run_with_tree(
            &shell,
            root,
            &["--list", "core", "1", "4", "--with", "ok"],
            &[
                ("CI_TEST_SHARD_ARCHIVE", archive.as_str()),
                ("CI_SELECTED_PACKAGES", "[\"ok\"]"),
            ],
        );
        assert_eq!(
            stdout.lines().last(),
            Some("package(ok) and (binary(=ok_one) + binary(=ok_two))"),
            "{stdout}"
        );
    }
}

/// Every refusal of `--with`, each from a package that breaks only that rule,
/// with its exit code and message; and `#[cfg(test)]` plus inline doc code
/// pass (the `ok` package carries both).
#[cfg(unix)]
#[test]
fn every_with_refusal_names_the_package_and_the_rule() {
    let tree = with_tree();
    let root = tree.path();
    let cases: &[(&[&str], &str)] = &[
        (&["--with"], "--with needs a package name"),
        (&["--with", "-x"], "--with needs a package name (got '-x')"),
        (
            &["--with", "core"],
            "--with core names the shard's own package",
        ),
        (
            &["--with", "ok", "--with", "ok"],
            "--with ok is given twice",
        ),
        (
            &["--with", "nosuch"],
            "--with nosuch: 0 manifests under crates/ name that package",
        ),
        (
            &["--with", "dup"],
            "--with dup: 2 manifests under crates/ name that package",
        ),
        (&["--bogus"], "unknown option '--bogus'"),
        (
            &["crates/core", "crates/core"],
            "a second package directory",
        ),
        (
            &["--with", "ut1"],
            "--with ut1: crates/fx/ut1/src/lib.rs holds a unit test",
        ),
        (
            &["--with", "ut2"],
            "--with ut2: crates/fx/ut2/src/lib.rs holds a unit test",
        ),
        (
            &["--with", "ut3"],
            "--with ut3: crates/fx/ut3/src/lib.rs holds a unit test",
        ),
        (
            &["--with", "ut4"],
            "--with ut4: crates/fx/ut4/src/lib.rs holds a unit test",
        ),
        (
            &["--with", "dc1"],
            "--with dc1: crates/fx/dc1/src/lib.rs holds a doc comment code block",
        ),
        (
            &["--with", "dc2"],
            "--with dc2: crates/fx/dc2/src/lib.rs holds a doc comment code block",
        ),
        (
            &["--with", "dc3"],
            "--with dc3: crates/fx/dc3/src/lib.rs holds a doc comment code block",
        ),
        (
            &["--with", "dc4"],
            "--with dc4: crates/fx/dc4/src/lib.rs holds a doc comment code block",
        ),
        (
            &["--with", "dc5"],
            "--with dc5: crates/fx/dc5/src/lib.rs holds a doc comment code block",
        ),
        (
            &["--with", "dc6"],
            "--with dc6: crates/fx/dc6/src/lib.rs holds a doc comment code block",
        ),
        (
            &["--with", "ex"],
            "--with ex: in crates/fx/ex/Cargo.toml, a [[example]] has `test = true`",
        ),
        (
            &["--with", "be"],
            "--with be: in crates/fx/be/Cargo.toml, a [[bench]] has `test = true`",
        ),
        (
            &["--with", "lp"],
            "--with lp: in crates/fx/lp/Cargo.toml, its [lib] path is outside src/",
        ),
        (
            &["--with", "tt"],
            "--with tt: crates/fx/tt/Cargo.toml declares a [[test]] target",
        ),
        (
            &["--with", "nm"],
            "--with nm: crates/fx/nm/tests/sub/main.rs is a test target",
        ),
        (
            &["--with", "bn"],
            "--with bn: in crates/fx/bn/Cargo.toml, a [[bin]] lacks `test = false`",
        ),
        (
            &["--with", "nt"],
            "--with nt: crates/fx/nt/tests does not exist",
        ),
        (
            &["--with", "et"],
            "--with et: crates/fx/et/tests holds no *.rs files",
        ),
        (
            &["--with", "col"],
            "--with col: tests/b.rs shares its name with crates/core/tests/b.rs",
        ),
    ];
    for shell in shard_script_shells() {
        for (extra, message) in cases {
            let args: Vec<&str> = ["--list", "core", "1", "4"]
                .iter()
                .chain(extra.iter())
                .copied()
                .collect();
            let (code, stdout, stderr) = run_with_tree(&shell, root, &args, &[]);
            assert!(
                code == Some(2) && stdout.is_empty() && stderr.contains(message),
                "{} {args:?}: expected exit 2 and {message:?}, got {code:?}\nstdout:\n{stdout}\nstderr:\n{stderr}",
                shell.display()
            );
        }
        // Shard 0 carries `--lib`, which cargo would hand to the extra.
        let (code, _, stderr) = run_with_tree(
            &shell,
            root,
            &["--list", "core", "0", "4", "--with", "ok"],
            &[],
        );
        assert!(
            code == Some(2) && stderr.contains("--with on shard 0"),
            "{}: {code:?} {stderr}",
            shell.display()
        );
    }
}

/// Each workflow `ci_test_shard.sh` run line that carries `--with`, run with
/// `--list` on each leg its step's condition selects, names each `--with`
/// package in order with every one of its `tests/*.rs`, read off the disk, and
/// adds no `--lib`. The packages each job passes are written out here, so a
/// line that drops one fails, and so does a job with a second `--with` line.
#[cfg(unix)]
#[test]
fn every_workflow_with_line_brings_every_test_file_of_its_packages() {
    let members = packages_with_tests();
    let mut seen: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for text in pr_blocking_workflow_texts().values() {
        for (job, block) in jobs_of(text) {
            let Some(legs) = shard_matrices(&block).into_iter().next() else {
                continue;
            };
            for step in step_blocks(&block) {
                let script = run_script_of(&step).unwrap_or_default();
                for line in script.lines() {
                    let Some(at) = line.find("ci_test_shard.sh ") else {
                        continue;
                    };
                    let args = shell_args(&line[at + "ci_test_shard.sh ".len()..]);
                    if args.len() < 3 || args[0].starts_with('-') {
                        continue;
                    }
                    let extras: Vec<String> = args
                        .windows(2)
                        .filter(|pair| pair[0] == "--with")
                        .map(|pair| pair[1].clone())
                        .collect();
                    if extras.is_empty() {
                        continue;
                    }
                    let cond = step_if_of(&step).expect("a readable step condition");
                    let selected = shard_step_legs(cond.as_deref(), &legs).expect("a leg selector");
                    assert!(
                        !selected.is_empty(),
                        "{job}: a `--with` step runs on no leg"
                    );
                    for leg in &selected {
                        let mut list = vec!["--list".to_string(), args[0].clone(), leg.clone()];
                        list.extend(args[2..].iter().cloned());
                        for shell in shard_script_shells() {
                            let out = std::process::Command::new(&shell)
                                .arg(repo_root().join("tools/scripts/ci_test_shard.sh"))
                                .args(&list)
                                .current_dir(repo_root())
                                .env_remove("CI_SELECTED_PACKAGES")
                                .env_remove("CI_TEST_SHARD_ARCHIVE")
                                .output()
                                .expect("run tools/scripts/ci_test_shard.sh --list");
                            let stdout = String::from_utf8_lossy(&out.stdout);
                            assert!(
                                out.status.success(),
                                "{} {list:?}: {}",
                                shell.display(),
                                String::from_utf8_lossy(&out.stderr)
                            );
                            let got: Vec<&str> = stdout.lines().collect();
                            assert!(!got.contains(&"--lib"), "{list:?} carries --lib:\n{stdout}");
                            let mut after = 0usize;
                            for package in &extras {
                                let dir = members
                                    .get(package)
                                    .unwrap_or_else(|| {
                                        panic!("`--with {package}` names no member with tests")
                                    })
                                    .join("tests");
                                let mut files: Vec<String> = std::fs::read_dir(&dir)
                                    .unwrap_or_else(|e| panic!("read {}: {e}", dir.display()))
                                    .map(|entry| entry.expect("a directory entry").path())
                                    .filter(|path| {
                                        path.is_file()
                                            && path.extension().is_some_and(|ext| ext == "rs")
                                    })
                                    .map(|path| {
                                        path.file_stem()
                                            .and_then(|s| s.to_str())
                                            .expect("a stem")
                                            .to_owned()
                                    })
                                    .collect();
                                files.sort();
                                let at = got
                                    .windows(2)
                                    .position(|pair| pair == ["-p", package.as_str()])
                                    .unwrap_or_else(|| {
                                        panic!("no `-p {package}` in {list:?}:\n{stdout}")
                                    });
                                assert!(at >= after, "`-p {package}` is out of order:\n{stdout}");
                                let mut named: Vec<String> = got[at + 2..]
                                    .chunks(2)
                                    .take_while(|pair| pair[0] == "--test")
                                    .map(|pair| pair[1].to_owned())
                                    .collect();
                                after = at + 2 + 2 * named.len();
                                named.sort();
                                assert_eq!(named, files, "{} {list:?} {package}", shell.display());
                            }
                            assert_eq!(
                                after,
                                got.len(),
                                "arguments after the last package:\n{stdout}"
                            );
                        }
                    }
                    assert!(
                        seen.insert(job.clone(), extras).is_none(),
                        "{job}: a second `--with` line; each job passes its extras on one step"
                    );
                }
            }
        }
    }
    let expected: BTreeMap<String, Vec<String>> = BTreeMap::new();
    assert_eq!(
        seen, expected,
        "the `--with` packages each job's shard step passes"
    );
}

/// Every `binary_id(=<package>::<binary>)` in `.config/nextest.toml` names a
/// `tests/<binary>.rs` of a member: a renamed file would leave the override
/// matching nothing, and nextest would say nothing.
#[test]
fn every_nextest_binary_id_names_a_test_file() {
    let config = std::fs::read_to_string(repo_root().join(".config/nextest.toml"))
        .expect("read .config/nextest.toml");
    let members = packages_with_tests();
    let mut checked = 0usize;
    for line in config.lines() {
        let code = line.split('#').next().unwrap_or("");
        let mut rest = code;
        while let Some(at) = rest.find("binary_id(=") {
            rest = &rest[at + "binary_id(=".len()..];
            let end = rest.find(')').expect("a closing parenthesis");
            let id = &rest[..end];
            let (package, binary) = id
                .split_once("::")
                .unwrap_or_else(|| panic!("`{id}` is not <package>::<binary>"));
            let dir = members.get(package).unwrap_or_else(|| {
                panic!("`{id}` names `{package}`, which is no member with tests")
            });
            assert!(
                dir.join("tests").join(format!("{binary}.rs")).is_file(),
                "`{id}` names {}/tests/{binary}.rs, which does not exist",
                dir.display()
            );
            checked += 1;
            rest = &rest[end..];
        }
    }
    assert!(
        checked >= 1,
        "no binary_id(=...) in .config/nextest.toml was read"
    );
}

/// Split a command tail into arguments, treating a whole `${{ ... }}`
/// expression as ONE argument.
///
/// Naive whitespace splitting turns `${{ matrix.shard }}` into three tokens
/// and shifts every argument after it — which is not a cosmetic problem here,
/// because the argument that would then be read as the shard COUNT is the
/// literal `}}`.
fn shell_args(tail: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = tail.trim();
    while !rest.is_empty() {
        if let Some(inner) = rest.strip_prefix("${{") {
            let Some(end) = inner.find("}}") else {
                break;
            };
            out.push(format!("${{{{{}}}}}", &inner[..end]));
            rest = inner[end + 2..].trim_start();
            continue;
        }
        let end = rest.find(char::is_whitespace).unwrap_or(rest.len());
        out.push(rest[..end].to_string());
        rest = rest[end..].trim_start();
    }
    out
}

/// The shard COUNT passed to `tools/scripts/ci_test_shard.sh` must equal the length
/// of the `shard:` matrix that supplies its index, and that matrix must be
/// exactly `0..count-1`.
///
/// Two numbers in two places decide what runs. If the matrix is
/// `[0, 1, 2, 3]` and the count argument says `3`, index 3 is out of range and
/// that leg dies loudly (the script rejects it) — survivable. The other
/// direction is the dangerous one: matrix `[0, 1, 2]` with a count of `4`
/// silently runs three quarters of the suite and reports green, which is the
/// exact "ran 178 of 237 files" shape the split exists not to have.
///
/// Read out of the workflow text rather than asserted against a constant here,
/// because the workflow is the thing that decides.
#[test]
fn the_ci_shard_matrix_agrees_with_the_shard_count_argument() {
    let texts = workflow_texts();

    let mut sharded_jobs: BTreeSet<String> = BTreeSet::new();
    let mut explicit_shards: BTreeMap<(String, String, usize), Vec<usize>> = BTreeMap::new();
    for (file, text) in &texts {
        for (job, block) in jobs_of(text) {
            let matrices = shard_matrices(&block);
            if matrices.is_empty() {
                for (pkg, idx, count) in explicit_shard_invocations(file, &job, &block) {
                    sharded_jobs.insert(job.clone());
                    let prefix = job
                        .rsplit_once('-')
                        .map(|(p, _)| p.to_string())
                        .unwrap_or_else(|| job.clone());
                    explicit_shards
                        .entry((prefix, pkg, count))
                        .or_default()
                        .push(idx);
                }
            } else if check_shard_invocations(file, &job, &block) > 0 {
                sharded_jobs.insert(job);
            }
        }
    }

    for ((prefix, pkg, count), mut indices) in explicit_shards {
        indices.sort_unstable();
        let expected: Vec<usize> = (0..count).collect();
        assert_eq!(
            indices,
            expected,
            "explicit shard jobs `{prefix}-*` for `{pkg}` must cover 0..{} exactly once",
            count - 1
        );
    }

    let expected: BTreeSet<String> = [
        "test-linux-core-0",
        "test-linux-core-1",
        "test-linux-core-2",
        "test-linux-core-3",
        "test-linux-core-4",
        "test-linux-core-5",
        "test-linux-core-6",
        "test-linux-core-7",
        "test-macos-core-0",
        "test-macos-core-1",
        "test-macos-core-2",
        "test-macos-core-3",
        "test-macos-core-4",
        "test-macos-core-5",
        "test-macos-core-6",
        "test-macos-core-7",
        "test-macos-core-8",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    assert_eq!(
        sharded_jobs, expected,
        "the jobs that run `ci_test_shard.sh` are not the expected Linux and macOS core shards"
    );
}

fn explicit_shard_invocations(file: &str, job: &str, block: &str) -> Vec<(String, usize, usize)> {
    let mut out = Vec::new();
    for line in block.lines() {
        let Some(pos) = line.find("ci_test_shard.sh ") else {
            continue;
        };
        let args = shell_args(&line[pos + "ci_test_shard.sh ".len()..]);
        let args: Vec<&str> = args.iter().map(String::as_str).collect();
        if args.first().is_some_and(|a| a.starts_with("--")) {
            continue;
        }
        assert!(
            args.len() >= 3,
            "{file}:{job}: a shard invocation needs `<package> <index> <count>`; got: {line}"
        );
        let idx: usize = args[1].parse().unwrap_or_else(|e| {
            panic!(
                "{file}:{job}: explicit shard index `{}` is not a number ({e}) in: {line}",
                args[1]
            )
        });
        let count: usize = args[2].parse().unwrap_or_else(|e| {
            panic!(
                "{file}:{job}: shard count `{}` is not a number ({e}) in: {line}",
                args[2]
            )
        });
        assert!(
            idx < count,
            "{file}:{job}: shard index {idx} out of range 0..{count}"
        );
        out.push((args[0].to_string(), idx, count));
    }
    out
}

/// The legs of `legs` a step runs on, read from its `if:`: no condition is
/// every leg, `matrix.shard == K` is leg K and `matrix.shard != K` every leg
/// but K, the terms joined by `&&`. The `code` gate ([`SELECTION_CODE_IF`]) is
/// true or false for every leg alike, so it selects no leg and is passed over.
/// Any other term is unreadable here, and so is a literal no leg carries.
fn shard_step_legs(cond: Option<&str>, legs: &[String]) -> Result<BTreeSet<String>, String> {
    let mut out: BTreeSet<String> = legs.iter().cloned().collect();
    let Some(cond) = cond else {
        return Ok(out);
    };
    let cond = cond.trim();
    let cond = cond
        .strip_prefix("${{")
        .and_then(|c| c.strip_suffix("}}"))
        .unwrap_or(cond);
    for term in cond.split("&&") {
        let term = term.trim();
        if term == SELECTION_CODE_IF {
            continue;
        }
        let (literal, keep) = if let Some(rest) = term.strip_prefix("matrix.shard ==") {
            (rest, true)
        } else if let Some(rest) = term.strip_prefix("matrix.shard !=") {
            (rest, false)
        } else {
            return Err(format!("`{term}` is not a `matrix.shard` leg selector"));
        };
        let literal = literal.trim().trim_matches(['\'', '"']);
        if !legs.iter().any(|leg| leg == literal) {
            return Err(format!("`{term}` names no leg of {legs:?}"));
        }
        out.retain(|leg| (leg == literal) == keep);
    }
    Ok(out)
}

/// Every leg of one sharded job runs each package's shard step exactly once,
/// and each `--with` package rides exactly one leg: the steps that run
/// `ci_test_shard.sh <package> ...` are read with the legs their `if:`
/// selects, a leg that runs a package's shard twice or never is named, and so
/// is a `--with` package that rides no leg or more than one. Returns the
/// complaints and how many shard steps were read.
fn shard_leg_complaints(job: &str, block: &str) -> (Vec<String>, usize) {
    let mut complaints = Vec::new();
    let Some(legs) = shard_matrices(block).into_iter().next() else {
        return (complaints, 0);
    };
    let mut runs: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    let mut rides: BTreeMap<String, usize> = BTreeMap::new();
    let mut steps = 0usize;
    for step in step_blocks(block) {
        let script = run_script_of(&step).unwrap_or_default();
        let mut packages: Vec<String> = Vec::new();
        let mut extras: Vec<String> = Vec::new();
        for line in script.lines() {
            let Some(at) = line.find("ci_test_shard.sh ") else {
                continue;
            };
            let args = shell_args(&line[at + "ci_test_shard.sh ".len()..]);
            let Some(package) = args.first().filter(|a| !a.starts_with('-')) else {
                continue;
            };
            packages.push(package.clone());
            extras.extend(
                args.windows(2)
                    .filter(|pair| pair[0] == "--with")
                    .map(|pair| pair[1].clone()),
            );
        }
        if packages.is_empty() {
            continue;
        }
        steps += 1;
        let cond = match step_if_of(&step) {
            Ok(cond) => cond,
            Err(why) => {
                complaints.push(format!("{job}: {why}"));
                continue;
            }
        };
        let selected = match shard_step_legs(cond.as_deref(), &legs) {
            Ok(selected) => selected,
            Err(why) => {
                complaints.push(format!("{job}: a shard step's condition: {why}"));
                continue;
            }
        };
        for package in packages {
            let per_leg = runs.entry(package).or_default();
            for leg in &selected {
                *per_leg.entry(leg.clone()).or_default() += 1;
            }
        }
        for extra in extras {
            *rides.entry(extra).or_default() += selected.len();
        }
    }
    for (package, per_leg) in &runs {
        for leg in &legs {
            let n = per_leg.get(leg).copied().unwrap_or(0);
            if n != 1 {
                complaints.push(format!(
                    "{job}: leg {leg} runs the `{package}` shard {n} time(s), not once"
                ));
            }
        }
    }
    for (extra, n) in &rides {
        if *n != 1 {
            complaints.push(format!("{job}: `--with {extra}` rides {n} leg(s), not one"));
        }
    }
    (complaints, steps)
}

/// On every pull request, each sharded job's legs run the `cerulion_core`
/// shard once each: shard 2 runs it in a step of its own, so the conditions
/// that split the legs between the steps are what decides it.
#[test]
fn every_shard_leg_runs_each_shard_step_once() {
    let mut complaints = Vec::new();
    let mut steps = 0usize;
    for text in pr_blocking_workflow_texts().values() {
        for (job, block) in jobs_of(text) {
            let (mut c, n) = shard_leg_complaints(&job, &block);
            complaints.append(&mut c);
            steps += n;
        }
    }
    assert!(complaints.is_empty(), "{}", complaints.join("\n"));
    let _ = steps;
}

/// The leg rule on synthetic jobs: the shipped split reads clean, a typo that
/// runs one leg twice and another never is named, and so is a deleted step.
#[test]
fn a_shard_leg_run_twice_or_never_is_named() {
    let job = |steps: &str| {
        format!(
            "  t:\n    strategy:\n      matrix:\n        shard: [0, 1, 2, 3]\n    steps:\n{steps}"
        )
    };
    let step = |cond: &str, extra: &str| {
        format!(
            "      - name: s\n{cond}        run: ./tools/scripts/ci_test_shard.sh core ${{{{ matrix.shard }}}} 4{extra}\n"
        )
    };
    let not2 = step("        if: matrix.shard != 2\n", "");
    let is2 = step("        if: matrix.shard == 2\n", " --with x");
    let is3 = step("        if: matrix.shard == 3\n", " --with x");
    let all = step("", "");
    let not23 = step("        if: matrix.shard != 2 && matrix.shard != 3\n", "");
    let is2x = step("        if: ${{ matrix.shard == 2 }}\n", " --with x");
    let is3q = step("        if: matrix.shard == '3'\n", " --with x");
    let not3 = step("        if: matrix.shard != 3\n", "");
    let not2_code = step(
        &format!("        if: matrix.shard != 2 && {SELECTION_CODE_IF}\n"),
        "",
    );
    let is2_code = step(
        &format!("        if: matrix.shard == 2 && {SELECTION_CODE_IF}\n"),
        " --with x",
    );
    let rows: &[(String, &[&str])] = &[
        (job(&format!("{not2}{is2}")), &[]),
        // The `code` gate beside a leg selector, as `test-macos` spells it,
        // selects no leg; any other spelling of it is still unreadable.
        (job(&format!("{not2_code}{is2_code}")), &[]),
        (
            job(&step(
                "        if: matrix.shard != 2 && needs.changes.outputs.code != 'false'\n",
                "",
            )),
            &["t: a shard step's condition: `needs.changes.outputs.code != 'false'` is not a `matrix.shard` leg selector"],
        ),
        (job(&all), &[]),
        (
            job(&format!("{not2}{is3}")),
            &[
                "t: leg 2 runs the `core` shard 0 time(s), not once",
                "t: leg 3 runs the `core` shard 2 time(s), not once",
            ],
        ),
        (
            job(&not2),
            &["t: leg 2 runs the `core` shard 0 time(s), not once"],
        ),
        (
            job(&format!("{all}{is2}")),
            &["t: leg 2 runs the `core` shard 2 time(s), not once"],
        ),
        (
            job(&step("        if: matrix.shard == 7\n", "")),
            &["t: a shard step's condition: `matrix.shard == 7` names no leg of [\"0\", \"1\", \"2\", \"3\"]"],
        ),
        (
            job(&step("        if: always()\n", "")),
            &["t: a shard step's condition: `always()` is not a `matrix.shard` leg selector"],
        ),
        // Two leg selectors joined by `&&`, the `${{ }}` form and a quoted
        // literal read like the bare forms.
        (job(&format!("{not23}{is2x}{is3q}")), &["t: `--with x` rides 2 leg(s), not one"]),
        (job(&format!("{not3}{is3q}")), &[]),
        // A `--with` package on two legs runs its suite twice; on none, never.
        (
            job(&format!("{not2}{is2}{is3}")),
            &[
                "t: leg 3 runs the `core` shard 2 time(s), not once",
                "t: `--with x` rides 2 leg(s), not one",
            ],
        ),
        (
            job(&step("        if: ''\n", "")),
            &["t: an empty `if:` value: `if: ''` and `if: \"\"` are valid YAML and mean NOTHING at all"],
        ),
    ];
    for (text, want) in rows {
        let (got, _) = shard_leg_complaints("t", text);
        assert_eq!(got, *want, "for job:\n{text}");
    }
}

/// Check every `ci_test_shard.sh <package> <index> <count>` invocation in ONE
/// job block against that job's OWN `shard:` matrix; returns how many it
/// checked so a caller can refuse a vacuous walk.
fn check_shard_invocations(file: &str, job: &str, block: &str) -> usize {
    let matrices = shard_matrices(block);
    let mut invocations = 0usize;
    for line in block.lines() {
        let Some(pos) = line.find("ci_test_shard.sh ") else {
            continue;
        };
        let args = shell_args(&line[pos + "ci_test_shard.sh ".len()..]);
        let args: Vec<&str> = args.iter().map(String::as_str).collect();
        if args.first().is_some_and(|a| a.starts_with("--")) {
            continue; // `--check` / `--list`, not a shard run
        }
        assert!(
            args.len() >= 3,
            "{file}:{job}: a shard invocation needs `<package> <index> <count>`; \
             got: {line}"
        );
        let index_expr = args[1];
        let count: usize = args[2].parse().unwrap_or_else(|e| {
            panic!(
                "{file}:{job}: shard count `{}` is not a number ({e}) in: {line}",
                args[2]
            )
        });
        assert_eq!(
            index_expr, "${{ matrix.shard }}",
            "{file}:{job}: the shard INDEX must come from the `shard:` matrix, so \
             the matrix length and the count argument stay checkable against each \
             other; got `{index_expr}` in: {line}"
        );
        assert!(
            !matrices.is_empty(),
            "{file}:{job}: a shard invocation reads `matrix.shard` but this JOB \
             declares no `shard:` matrix — a sibling job's matrix does not supply \
             one, and an unexpanded `matrix.shard` runs nothing"
        );
        for m in &matrices {
            let expected: Vec<String> = (0..count).map(|i| i.to_string()).collect();
            assert_eq!(
                *m,
                expected,
                "{file}:{job}: the `shard:` matrix must be exactly 0..{} to match \
                 the shard count `{count}` passed to ci_test_shard.sh. A matrix \
                 SHORTER than the count runs only part of the suite and still \
                 reports green.",
                count - 1
            );
        }
        invocations += 1;
    }
    invocations
}

/// The dangerous direction of the shard pin, on a synthetic job: a matrix
/// SHORTER than the count is refused (it would run part of the suite and
/// report green). The real-tree arms above are the positive controls.
#[test]
#[should_panic(expected = "must be exactly 0..3")]
fn a_shard_matrix_shorter_than_the_count_is_refused() {
    let block = "  j:\n    strategy:\n      matrix:\n        shard: [0, 1, 2]\n    steps:\n      \
                 - run: ./tools/scripts/ci_test_shard.sh pkg ${{ matrix.shard }} 4\n";
    check_shard_invocations("synthetic.yml", "j", block);
}

/// Every `shard:` matrix declared in one job block, in BOTH YAML list forms.
///
/// The inline `shard: [0, 1, 2, 3]` was the only one parsed, so a maintainer
/// reformatting the matrix into the equally-valid block form
/// (`shard:` / `  - 0` / `  - 1`) made it INVISIBLE — and an invisible matrix
/// is not a red, it is a `matrices.is_empty()` that no longer fires because
/// the assertion it guards was never reached with anything to compare.
fn shard_matrices(job: &str) -> Vec<Vec<String>> {
    let mut out = Vec::new();
    let lines: Vec<&str> = job.lines().collect();

    let mut i = 0usize;
    while i < lines.len() {
        let line = lines[i];
        let trimmed = line.trim();
        let Some(rest) = trimmed.strip_prefix("shard:") else {
            i += 1;
            continue;
        };
        let rest = rest.trim();
        if let Some(inner) = rest.strip_prefix('[').and_then(|r| r.strip_suffix(']')) {
            out.push(
                inner
                    .split(',')
                    .map(|t| t.trim().to_string())
                    .filter(|t| !t.is_empty())
                    .collect(),
            );
            i += 1;
            continue;
        }
        if !rest.is_empty() {
            i += 1;
            continue;
        }
        // Block form: `- <item>` lines indented deeper than the `shard:` key.
        let key_indent = indent_of(line);
        let mut items: Vec<String> = Vec::new();
        i += 1;
        while i < lines.len() {
            let l = lines[i];
            if l.trim().is_empty() {
                i += 1;
                continue;
            }
            if indent_of(l) <= key_indent {
                break;
            }
            let Some(item) = l.trim().strip_prefix("- ") else {
                break;
            };
            items.push(item.trim().trim_matches(['\'', '"']).to_string());
            i += 1;
        }
        out.push(items);
    }
    out
}

/// Fixture crates carry no tests except explicitly covered feature-specific
/// harnesses. A new fixture test needs its own required CI step and a reason
/// here; it must never disappear from the package coverage checks.
#[test]
fn test_fixture_cdylibs_carry_no_tests_of_their_own() {
    let root = repo_root();
    assert!(
        workspace_member_dirs()
            .iter()
            .any(|dir| is_test_fixture(&root, dir)),
        "is_test_fixture matched no workspace member, so an empty set below \
         would prove nothing: the member paths are not below the repository \
         root, or the fixtures left crates/test_fixtures/"
    );
    let with_tests = packages_with_tests();
    let fixtures: BTreeSet<&String> = with_tests
        .iter()
        .filter(|(_, dir)| is_test_fixture(&root, dir))
        .map(|(name, _)| name)
        .collect();
    // The cdylib feature is required to compile the node context migration
    // cases: this fixture's integration test checks the refused shape and runs
    // the binaries built from the accepted ones. node_macro_ui is the
    // #[cerulion_node] diagnostics suite (trybuild plus the compile-pass
    // binaries). Both run in the cerulion_core shard step on shard 2 of the
    // required Linux and macOS jobs (`ci_test_shard.sh --with`).
    let allowed = BTreeSet::from(["test_node_macro_cdylib", "node_macro_ui"]);
    let unexpected: Vec<_> = fixtures
        .iter()
        .filter(|name| !allowed.contains(name.as_str()))
        .collect();
    assert!(
        unexpected.is_empty(),
        "these test_fixtures crates now carry their own tests and so need a CI \
         step (or an exemption): {unexpected:?}"
    );
}

/// Whether the member directory `dir` is a test fixture crate: a component of
/// its path BELOW the repository `root` is `test_fixtures`. The components of
/// `root` never count, so a checkout beneath a directory named
/// `test_fixtures` classifies the same members as any other. A path outside
/// `root` is not a member of this repository.
fn is_test_fixture(root: &Path, dir: &Path) -> bool {
    dir.strip_prefix(root)
        .is_ok_and(|rel| rel.components().any(|c| c.as_os_str() == "test_fixtures"))
}

#[test]
fn a_test_fixture_member_is_judged_below_the_checkout_root() {
    const VECTORS: &[(&str, &str, bool)] = &[
        (
            "/work/cerulion",
            "/work/cerulion/crates/test_fixtures/f",
            true,
        ),
        ("/work/cerulion", "/work/cerulion/crates/x", false),
        (
            "/work/test_fixtures/cerulion",
            "/work/test_fixtures/cerulion/crates/test_fixtures/f",
            true,
        ),
        (
            "/work/test_fixtures/cerulion",
            "/work/test_fixtures/cerulion/crates/x",
            false,
        ),
        // A name that only ends in `test_fixtures` is not the directory.
        (
            "/work/old_test_fixtures/cerulion",
            "/work/old_test_fixtures/cerulion/crates/x",
            false,
        ),
        (
            "/work/cerulion",
            "/work/cerulion/crates/old_test_fixtures/f",
            false,
        ),
        // Outside the root, even with a `test_fixtures` component of its own.
        (
            "/work/cerulion",
            "/work/other/crates/test_fixtures/f",
            false,
        ),
    ];
    for (root, dir, want) in VECTORS {
        assert_eq!(
            is_test_fixture(Path::new(root), Path::new(dir)),
            *want,
            "is_test_fixture(root = {root}, dir = {dir}) should be {want}"
        );
    }
}

/// The two PR-blocking classifiers, pinned on BOTH sides against hand-written
/// documents.
///
/// Without these, either classifier could silently widen — accepting a
/// `schedule`-only workflow, or a job behind the push allowlist — and the gate
/// above would keep reporting green while the packages it claims to cover ran
/// in nothing that can fail a pull request.
#[test]
fn only_unfiltered_pull_request_workflows_and_ungated_jobs_are_pr_blocking() {
    // ---- the trigger classifier ------------------------------------------
    assert!(
        runs_on_every_pull_request("on:\n  pull_request:\n  push:\n    branches: [main]\njobs:\n"),
        "a bare `pull_request:` trigger runs on every PR"
    );
    assert!(
        runs_on_every_pull_request(
            "on:\n  pull_request:\n    types: [opened, synchronize]\njobs:\n"
        ),
        "a `types:`-narrowed trigger still runs on every PR that reaches those types"
    );
    assert!(
        !runs_on_every_pull_request(
            "on:\n  pull_request:\n    paths: ['examples/**']\n  workflow_dispatch:\njobs:\n"
        ),
        "a `paths:`-filtered trigger runs on SOME pull requests — not coverage \
         (the examples-replay.yml shape)"
    );
    assert!(
        !runs_on_every_pull_request(
            "on:\n  schedule:\n    - cron: '0 3 * * *'\n  workflow_dispatch:\njobs:\n"
        ),
        "a nightly lane gates no pull request (the nightly-*.yml shape — the \
         measured false green this rule exists to kill)"
    );
    assert!(
        !runs_on_every_pull_request("on:\n  push:\n    branches: [main]\njobs:\n"),
        "push-to-main is not a pull-request gate"
    );

    // ---- the job classifier ----------------------------------------------
    let doc = "on:\n  pull_request:\njobs:\n  \
               open_job:\n    runs-on: ubuntu-latest\n    steps:\n      \
               - run: cargo test -p open_pkg\n  \
               gated_job:\n    runs-on: ubuntu-latest\n    \
               if: github.event_name == 'push'\n    steps:\n      \
               - run: cargo test -p allowlisted_pkg\n";
    let kept = pr_blocking_jobs(doc);
    assert!(
        kept.contains("open_pkg"),
        "an ungated job must survive; got:\n{kept}"
    );
    assert!(
        !kept.contains("allowlisted_pkg"),
        "a job behind a job-level `if:` gates no pull request and must be \
         dropped; got:\n{kept}"
    );

    // A STEP-level `if:` is deeper than four spaces and must NOT drop its job:
    // `test-linux`'s Linux-only reclaim step is exactly that shape.
    let step_if = "on:\n  pull_request:\njobs:\n  \
                   j:\n    runs-on: ubuntu-latest\n    steps:\n      \
                   - name: reclaim\n        if: runner.os == 'Linux'\n        \
                   run: df -h /\n      - run: cargo test -p step_if_pkg\n";
    assert!(
        pr_blocking_jobs(step_if).contains("step_if_pkg"),
        "a STEP-level `if:` must not disqualify its whole job"
    );

    // ---- a `needs:` on an `if:`-gated job gates TRANSITIVELY ---------------
    // A job with no `if:` of its own that `needs:` a gated one: a skipped
    // dependency skips its dependants, so the job runs on no pull request and
    // must not credit coverage, nor may anything downstream of it, in either
    // `needs:` form.
    let needs_doc = "on:\n  pull_request:\njobs:\n  \
                     gate:\n    runs-on: ubuntu-latest\n    \
                     if: github.event_name != 'pull_request'\n    steps:\n      \
                     - run: true\n  \
                     open_job:\n    runs-on: ubuntu-latest\n    steps:\n      \
                     - run: cargo test -p open_pkg\n  \
                     gated_job:\n    runs-on: ubuntu-latest\n    \
                     needs: [open_job, gate]\n    steps:\n      \
                     - run: cargo test -p needs_gated_pkg\n  \
                     downstream:\n    runs-on: ubuntu-latest\n    needs:\n      \
                     - gated_job\n    steps:\n      \
                     - run: cargo test -p transitively_gated_pkg\n  \
                     sibling:\n    runs-on: ubuntu-latest\n    needs: [open_job]\n    \
                     steps:\n      - run: cargo test -p needs_open_pkg\n";
    let kept = pr_blocking_jobs(needs_doc);
    assert!(
        kept.contains("open_pkg") && kept.contains("needs_open_pkg"),
        "jobs that need only ungated jobs must survive; got:\n{kept}"
    );
    assert!(
        !kept.contains("needs_gated_pkg"),
        "a job whose `needs:` names an `if:`-gated job is skipped whenever the gate \
         is and must be dropped; got:\n{kept}"
    );
    assert!(
        !kept.contains("transitively_gated_pkg"),
        "the gate propagates through `needs:` (block form too); got:\n{kept}"
    );

    // ---- and a `continue-on-error: true` JOB gates nothing ----------------
    // `fuzz` and `miri` are exactly this shape: they run on every pull request
    // and neither can turn one red, so a package named only there is named in
    // nothing that can fail.
    let soft = "on:\n  pull_request:\njobs:\n  \
                soft_job:\n    runs-on: ubuntu-latest\n    \
                continue-on-error: true\n    steps:\n      \
                - run: cargo test -p soft_pkg\n  \
                hard_job:\n    runs-on: ubuntu-latest\n    \
                continue-on-error: false\n    steps:\n      \
                - run: cargo test -p hard_pkg\n";
    let kept = pr_blocking_jobs(soft);
    assert!(
        !kept.contains("soft_pkg"),
        "a `continue-on-error: true` job cannot fail a pull request and must be \
         dropped; got:\n{kept}"
    );
    assert!(
        kept.contains("hard_pkg"),
        "`continue-on-error: false` is not a soft job — it must survive; got:\n{kept}"
    );
}

/// A STEP whose `if:` can stop it running on a pull request must not credit
/// coverage — and a leg selector, which cannot, must still count.
///
/// The blunt rule ("any `if:` disqualifies") was not available: twelve real
/// steps in `test-linux` / `test-macos` carry `if: matrix.shard == N`, and
/// every leg of a PR-blocking job's matrix runs on every pull request, so
/// those steps genuinely can fail one. The line is drawn at what the condition
/// depends on, not at whether one exists.
#[test]
fn a_step_gated_off_pull_requests_does_not_credit_coverage() {
    // ---- the pure predicate, both directions ------------------------------
    for ok in [
        "",
        "always()",
        "success()",
        "matrix.shard == 0",
        "matrix.shard != 0",
        "matrix.lane == 'viz'",
        "always() && matrix.shard == 3",
        // The sanctioned selection conditions, and a `&&` chain of them.
        "needs.changes.outputs.code == 'true'",
        "needs.changes.outputs.docs == 'true'",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'cerulion_core')",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'cerulion-wire')",
        "needs.changes.outputs.code == 'true' && matrix.shard == 0",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'go2_tf') && success()",
    ] {
        assert!(
            step_if_is_pr_blocking(ok),
            "`{ok}` cannot stop a step running on a pull request"
        );
    }
    for bad in [
        "github.event_name == 'push'",
        "github.event_name != 'pull_request'",
        "runner.os == 'Linux'",
        "matrix.shard == 0 || github.event_name == 'push'",
        "failure()",
        "github.ref == 'refs/heads/main' && matrix.shard == 0",
        // Near misses of the sanctioned forms. The inverted comparison gates
        // the step on the classifier NOT selecting; a different job id is a
        // different classifier; a `||` reaches an event test whatever the
        // classifier said; a package name is not an expression.
        "needs.changes.outputs.code == 'false'",
        "needs.changes.outputs.docs == 'false'",
        "needs.other.outputs.code == 'true'",
        "needs.changes.outputs.pkgs == 'true'",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'pkg') || github.event_name == 'push'",
        "contains(fromJSON(github.event.inputs.pkgs), 'cerulion_core')",
        "contains(fromJSON(needs.changes.outputs.pkgs), '')",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'a b')",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'a') && github.event_name == 'push'",
    ] {
        assert!(
            !step_if_is_pr_blocking(bad),
            "`{bad}` can stop a step on a pull request and must disqualify it"
        );
    }

    // ---- and end to end through the classifier ----------------------------
    let doc = "on:\n  pull_request:\njobs:\n  \
               j:\n    runs-on: ubuntu-latest\n    \
               strategy:\n      matrix:\n        shard: [0, 1]\n    steps:\n      \
               - name: push only\n        if: github.event_name == 'push'\n        \
               run: cargo test -p push_only_pkg\n      \
               - name: a leg\n        if: matrix.shard == 0\n        \
               run: cargo test -p leg_pkg\n      \
               - run: cargo test -p plain_pkg\n";
    let kept = pr_blocking_jobs(doc);
    assert!(
        !kept.contains("push_only_pkg"),
        "a step behind the push allowlist runs on NO pull request and must not \
         credit coverage; got:\n{kept}"
    );
    assert!(
        kept.contains("leg_pkg"),
        "a `matrix.<key> == <literal>` leg selector runs on every pull request \
         (on one leg) and must still count; got:\n{kept}"
    );
    assert!(
        kept.contains("plain_pkg"),
        "an unconditional step must survive; got:\n{kept}"
    );

    // ---- and the selection forms, end to end -----------------------------
    // Whole-set equality rather than substring probes: a `contains` arm passes
    // on a package name that survived inside a dropped step's text.
    let selection = "on:\n  pull_request:\njobs:\n  \
                     j:\n    runs-on: ubuntu-latest\n    needs: [changes]\n    steps:\n      \
                     - name: code\n        if: needs.changes.outputs.code == 'true'\n        \
                     run: cargo test -p code_pkg\n      \
                     - name: docs\n        if: needs.changes.outputs.docs == 'true'\n        \
                     run: cargo test -p docs_pkg\n      \
                     - name: one package\n        \
                     if: contains(fromJSON(needs.changes.outputs.pkgs), 'sel_pkg')\n        \
                     run: cargo test -p sel_pkg\n      \
                     - name: wrong classifier\n        \
                     if: needs.other.outputs.code == 'true'\n        \
                     run: cargo test -p other_classifier_pkg\n      \
                     - name: inverted\n        if: needs.changes.outputs.code == 'false'\n        \
                     run: cargo test -p inverted_pkg\n      \
                     - name: or an event test\n        \
                     if: contains(fromJSON(needs.changes.outputs.pkgs), 'x') || \
                     github.event_name == 'push'\n        run: cargo test -p or_push_pkg\n  \
                     changes:\n    runs-on: ubuntu-latest\n    outputs:\n      \
                     code: ${{ steps.classify.outputs.code }}\n      \
                     docs: ${{ steps.classify.outputs.docs }}\n      \
                     pkgs: ${{ steps.classify.outputs.pkgs }}\n    steps:\n      \
                     - id: classify\n        run: |\n          \
                     echo \"code=true\" >> \"$GITHUB_OUTPUT\"\n          \
                     echo \"docs=true\" >> \"$GITHUB_OUTPUT\"\n          \
                     echo \"pkgs=[]\" >> \"$GITHUB_OUTPUT\"\n";
    let candidates: BTreeSet<String> = [
        "code_pkg",
        "docs_pkg",
        "sel_pkg",
        "other_classifier_pkg",
        "inverted_pkg",
        "or_push_pkg",
    ]
    .into_iter()
    .map(str::to_string)
    .collect();
    let sanctioned: BTreeSet<String> = ["code_pkg", "docs_pkg", "sel_pkg"]
        .into_iter()
        .map(str::to_string)
        .collect();
    let texts: BTreeMap<String, String> = [("fake.yml".to_string(), pr_blocking_jobs(selection))]
        .into_iter()
        .collect();
    let everything: BTreeSet<String> = ["sel_pkg", SELECTION_DOCS_MARKER]
        .into_iter()
        .map(str::to_string)
        .collect();
    assert_eq!(
        packages_credited_under_selection(&texts, &everything, &candidates),
        sanctioned,
        "exactly the three sanctioned selection conditions credit their \
         package; every near miss stays disqualified"
    );
}

/// The two spellings of a sanctioned condition agree: the whole string, and the
/// job plus output names the grounding check reads.
///
/// They are separate constants because the check needs the parts, and two
/// spellings of one fact drift. This is the arm that stops them.
#[test]
fn the_sanctioned_conditions_are_spelled_from_the_job_and_output_names() {
    assert_eq!(
        SELECTION_CODE_IF,
        format!("needs.{SELECTION_JOB}.outputs.{SELECTION_CODE_OUTPUT} == 'true'")
    );
    assert_eq!(
        SELECTION_DOCS_IF,
        format!("needs.{SELECTION_JOB}.outputs.{SELECTION_DOCS_OUTPUT} == 'true'")
    );
    assert_eq!(
        SELECTION_PKG_IF_OPEN,
        format!("contains(fromJSON(needs.{SELECTION_JOB}.outputs.{SELECTION_PKGS_OUTPUT}), '")
    );
}

/// A selection condition credits its step only where the value it reads EXISTS:
/// the job needs the classifier, and the classifier declares that output.
///
/// Both are silent failures in the same direction. A step gated on a
/// classifier output in a job that does not need that classifier reads the
/// empty string, so the condition is false on every event and the step runs
/// nowhere, while the coverage walk reads it as a selected step and credits
/// the package it names. An output the classifier never declares does the
/// same. Each half is asserted against the workflow that has it and the
/// workflow that does not.
#[test]
fn a_selection_condition_credits_nothing_when_its_output_is_not_grounded() {
    let body_with_steps = |needs: &str, outputs: &str, steps: &str| {
        format!(
            "on:\n  pull_request:\njobs:\n  \
             j:\n    runs-on: ubuntu-latest\n{needs}    steps:\n      \
             - if: needs.changes.outputs.code == 'true'\n        \
             run: cargo test -p code_pkg\n      \
             - if: contains(fromJSON(needs.changes.outputs.pkgs), 'sel_pkg')\n        \
             run: cargo test -p sel_pkg\n      \
             - run: cargo test -p always_pkg\n  \
             changes:\n    runs-on: ubuntu-latest\n{outputs}    steps:\n{steps}"
        )
    };
    // The classifier step every arm below wires its outputs to: a `run:` step
    // that APPENDS to the output environment file, which is the only way a run
    // step sets an output at all.
    let producing_step = "      - id: c\n        run: |\n          \
                          echo \"code=true\" >> \"$GITHUB_OUTPUT\"\n          \
                          echo \"pkgs=[]\" >> \"$GITHUB_OUTPUT\"\n";
    let body = |needs: &str, outputs: &str| body_with_steps(needs, outputs, producing_step);
    let needs_changes = "    needs: [changes]\n";
    let all_outputs = "    outputs:\n      code: ${{ steps.c.outputs.code }}\n      \
                       pkgs: ${{ steps.c.outputs.pkgs }}\n";
    let other_output = "    outputs:\n      packaging: ${{ steps.c.outputs.packaging }}\n";
    // Declared, and wired to a step this job does not carry: the value is the
    // empty string on every event, exactly like an output nobody declared.
    let unproduced = "    outputs:\n      code: ${{ steps.gone.outputs.code }}\n      \
                      pkgs: ${{ steps.gone.outputs.pkgs }}\n";

    let credited = |text: &str| -> BTreeSet<String> {
        let texts: BTreeMap<String, String> = [("fake.yml".to_string(), pr_blocking_jobs(text))]
            .into_iter()
            .collect();
        ["code_pkg", "sel_pkg", "always_pkg"]
            .into_iter()
            .filter(|pkg| workflows_name(&texts, pkg).is_some())
            .map(str::to_string)
            .collect()
    };
    let set = |names: &[&str]| -> BTreeSet<String> {
        names.iter().copied().map(str::to_string).collect()
    };

    // GROUNDED: the job needs the classifier and the classifier declares both
    // outputs, so both selection steps credit their package.
    assert_eq!(
        credited(&body(needs_changes, all_outputs)),
        set(&["always_pkg", "code_pkg", "sel_pkg"]),
        "a grounded selection condition runs on the pull requests that select \
         it and must credit the package it names"
    );

    // NOT GROUNDED, half one: the job does not need the classifier, so both
    // conditions read an empty string and neither step ever runs.
    assert_eq!(
        credited(&body("", all_outputs)),
        set(&["always_pkg"]),
        "a job that does not need the classifier reads nothing from it, so a \
         step gated on one of its outputs runs on no event and credits nothing"
    );

    // NOT GROUNDED, half two: the classifier is needed but publishes neither
    // output.
    assert_eq!(
        credited(&body(needs_changes, other_output)),
        set(&["always_pkg"]),
        "an output the classifier does not declare grounds nothing"
    );

    // NOT GROUNDED, half three: the outputs are DECLARED, and no step of the
    // classifier produces them. A declaration is a promise about a value; the
    // value still has to come from somewhere.
    assert_eq!(
        credited(&body(needs_changes, unproduced)),
        set(&["always_pkg"]),
        "an output wired to a step id the classifier does not carry is the \
         empty string on every event and grounds nothing"
    );

    // BLOCK SCALARS, both ways. The value of `code: >-` is on the line BELOW
    // the key, so reading the header alone read no expression at all and the
    // output grounded as a literal, which credited a step wired to a step id
    // the classifier does not carry.
    let folded_gone = "    outputs:\n      code: >-\n        ${{ steps.gone.outputs.code }}\n";
    let folded_there = "    outputs:\n      code: >-\n        ${{ steps.c.outputs.code }}\n";
    let literal_there = "    outputs:\n      code: |\n        ${{ steps.c.outputs.code }}\n";
    assert_eq!(
        credited(&body(needs_changes, folded_gone)),
        set(&["always_pkg"]),
        "a block-scalar output wired to a step the classifier does not carry \
         grounds nothing"
    );
    assert_eq!(
        credited(&body(needs_changes, folded_there)),
        set(&["always_pkg", "code_pkg"]),
        "a block-scalar output wired to a step the classifier DOES carry \
         grounds, and the step that reads it credits the package it names"
    );

    // PRODUCED, not merely referenced. A `run:` step that never names the
    // output environment file writes no output, whatever `id:` it carries, so
    // an output wired to it is the empty string on every event. A `uses:` step
    // is the other side: its action's outputs are not in this file to read, so
    // the declaration is credited.
    let silent_step = "      - id: c\n        run: true\n";
    let uses_step = "      - id: c\n        uses: actions/github-script@v7\n";
    assert_eq!(
        credited(&body_with_steps(needs_changes, all_outputs, silent_step)),
        set(&["always_pkg"]),
        "a step that writes no output produces none, so an output wired to it \
         grounds nothing"
    );
    assert_eq!(
        credited(&body_with_steps(needs_changes, all_outputs, uses_step)),
        set(&["always_pkg", "code_pkg", "sel_pkg"]),
        "a `uses:` step may set an output, so an output wired to it grounds"
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body_with_steps(
            needs_changes,
            all_outputs,
            silent_step
        ))),
        BTreeSet::<String>::new()
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body_with_steps(
            needs_changes,
            all_outputs,
            uses_step
        ))),
        set(&["code", "pkgs"])
    );

    // The output NAME, not merely the output FILE. A classifier that writes
    // `code=` and nothing else produces `code` and NOT `pkgs`: at run time
    // `pkgs` is the empty string, `fromJSON('')` fails, and the step gated on
    // the package list runs nowhere while reading as a selected step.
    let writes_code = "      - id: c\n        run: echo \"code=true\" >> \"$GITHUB_OUTPUT\"\n";
    let writes_pkgs = "      - id: c\n        run: echo \"pkgs=[]\" >> \"$GITHUB_OUTPUT\"\n";
    assert_eq!(
        credited(&body_with_steps(needs_changes, all_outputs, writes_code)),
        set(&["always_pkg", "code_pkg"]),
        "a step that writes only `code=` grounds `code` and not `pkgs`"
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body_with_steps(
            needs_changes,
            all_outputs,
            writes_code
        ))),
        set(&["code"])
    );
    assert_eq!(
        credited(&body_with_steps(needs_changes, all_outputs, writes_pkgs)),
        set(&["always_pkg", "sel_pkg"]),
        "a step that writes only `pkgs=` grounds `pkgs` and not `code`"
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body_with_steps(
            needs_changes,
            all_outputs,
            writes_pkgs
        ))),
        set(&["pkgs"])
    );

    // A WHOLE token, not a substring. `barcode=1` writes `barcode`, and
    // grounding `code` on it would credit a step gated on a class the
    // classifier never sets; the same name at a token boundary still grounds,
    // bare and quoted.
    let writes_barcode = "      - id: c\n        run: echo \"barcode=1\" >> \"$GITHUB_OUTPUT\"\n";
    let writes_bare = "      - id: c\n        run: echo code=1 >> \"$GITHUB_OUTPUT\"\n";
    let writes_quoted = "      - id: c\n        run: echo \"code=$value\" >> \"$GITHUB_OUTPUT\"\n";
    assert_eq!(
        credited(&body_with_steps(needs_changes, all_outputs, writes_barcode)),
        set(&["always_pkg"]),
        "`barcode=1` writes `barcode`, so it grounds no `code` output"
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body_with_steps(
            needs_changes,
            all_outputs,
            writes_barcode
        ))),
        BTreeSet::<String>::new()
    );
    for step in [writes_bare, writes_quoted] {
        assert_eq!(
            credited(&body_with_steps(needs_changes, all_outputs, step)),
            set(&["always_pkg", "code_pkg"]),
            "`code=` at a token boundary grounds `code`:\n{step}"
        );
        assert_eq!(
            declared_selection_outputs(&jobs_of(&body_with_steps(
                needs_changes,
                all_outputs,
                step
            ))),
            set(&["code"])
        );
    }

    // The `run:` SCRIPT, not the step block whole. A step whose NAME mentions
    // the output file and whose script never writes into it produces nothing.
    let names_the_file =
        "      - id: c\n        name: append to GITHUB_OUTPUT\n        run: true\n";
    assert_eq!(
        credited(&body_with_steps(needs_changes, all_outputs, names_the_file)),
        set(&["always_pkg"]),
        "naming the output file outside the script writes nothing into it"
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body_with_steps(
            needs_changes,
            all_outputs,
            names_the_file
        ))),
        BTreeSet::<String>::new()
    );

    // A LITERAL grounds NOTHING, either way it is spelled. `code: 'true'` reads
    // like a permanently selected class and `code: 'false'` is its twin, under
    // which every step gated on `== 'true'` runs on no event at all. Neither is
    // a value the classifier produced.
    for literal in ["'true'", "'false'", "true", "false"] {
        let outputs = format!("    outputs:\n      code: {literal}\n");
        assert_eq!(
            credited(&body(needs_changes, &outputs)),
            set(&["always_pkg"]),
            "the literal `code: {literal}` is not a produced value and grounds \
             nothing"
        );
        assert_eq!(
            declared_selection_outputs(&jobs_of(&body(needs_changes, &outputs))),
            BTreeSet::<String>::new()
        );
    }

    // PURE, not merely containing a reference. An expression carrying another
    // operand names a step this job carries AND is the empty string on every
    // pull request the operand rules out.
    for impure in [
        "${{ github.event_name == 'push' && steps.c.outputs.code }}",
        "${{ steps.c.outputs.code || 'true' }}",
        "prefix-${{ steps.c.outputs.code }}",
        "${{ steps.c.outputs.code }}-suffix",
        "${{ steps.c.outputs.code }}${{ steps.c.outputs.pkgs }}",
        "${{ needs.other.outputs.code }}",
    ] {
        let outputs = format!("    outputs:\n      code: {impure}\n");
        assert_eq!(
            credited(&body(needs_changes, &outputs)),
            set(&["always_pkg"]),
            "`code: {impure}` is not one step output and grounds nothing"
        );
        assert_eq!(
            declared_selection_outputs(&jobs_of(&body(needs_changes, &outputs))),
            BTreeSet::<String>::new()
        );
    }
    // And the pure form, with and without the whitespace YAML folds away.
    for pure in ["${{ steps.c.outputs.code }}", "${{steps.c.outputs.code}}"] {
        let outputs = format!("    outputs:\n      code: {pure}\n");
        assert_eq!(
            credited(&body(needs_changes, &outputs)),
            set(&["always_pkg", "code_pkg"]),
            "`code: {pure}` is one produced step output and grounds"
        );
        assert_eq!(
            declared_selection_outputs(&jobs_of(&body(needs_changes, &outputs))),
            set(&["code"])
        );
    }

    // And the declaration reader itself, every way.
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body(needs_changes, all_outputs))),
        set(&["code", "pkgs"])
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body(needs_changes, other_output))),
        BTreeSet::<String>::new()
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body(needs_changes, unproduced))),
        BTreeSet::<String>::new()
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body(needs_changes, folded_gone))),
        BTreeSet::<String>::new()
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body(needs_changes, folded_there))),
        set(&["code"])
    );
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body(needs_changes, literal_there))),
        set(&["code"])
    );
    // A literal value grounds NOTHING: a classifier did not produce it, and
    // the walk cannot tell `'true'` from `'false'` by who wrote it.
    assert_eq!(
        declared_selection_outputs(&jobs_of(&body(
            needs_changes,
            "    outputs:\n      code: 'true'\n"
        ))),
        BTreeSet::<String>::new()
    );
    // A comment between two output keys does not end the mapping. Comments are
    // blanked to empty strings before this walk reads a workflow, so a blank
    // line is what it sees, and reading one as the end truncated the map.
    let commented = body(needs_changes, all_outputs).replace(
        "      pkgs: ",
        "      # the package list the per-package condition reads\n      pkgs: ",
    );
    let stripped: String = commented
        .lines()
        .map(strip_yaml_comment)
        .collect::<Vec<_>>()
        .join("\n");
    assert_eq!(
        declared_selection_outputs(&jobs_of(&stripped)),
        set(&["code", "pkgs"]),
        "a comment between two output keys must not truncate the map"
    );
}

/// Every `if:` [`retain_steps`] read out of one job block, in file order.
fn conditions_read(job: &str) -> Vec<String> {
    let seen = std::cell::RefCell::new(Vec::new());
    retain_steps(job, |cond| {
        seen.borrow_mut().push(cond.to_string());
        true
    });
    seen.into_inner()
}

/// One job with one conditional step, so an arm can vary the `if:` alone.
fn job_with_condition(if_block: &str) -> String {
    format!(
        "  j:\n    runs-on: ubuntu-latest\n    strategy:\n      matrix:\n        \
         shard: [0, 1]\n    steps:\n      \
         - name: conditional\n        {if_block}        run: cargo test -p gated_pkg\n      \
         - run: cargo test -p plain_pkg\n"
    )
}

/// The step condition is read in every YAML scalar form, and every form means
/// the same expression.
///
/// The oracle is the expression itself, typed once: each form below spells
/// `github.event_name == 'push'` in a different YAML shape, and the reader has
/// to return that one string from all of them. Reading a form as the EMPTY
/// condition is what this arm exists for: an empty condition cannot stop a
/// step, so the push-allowlisted step would credit coverage.
#[test]
fn a_step_condition_is_read_in_every_yaml_scalar_form() {
    let gate = "github.event_name == 'push'";
    let forms: [(&str, String); 9] = [
        ("plain, on the key's own line", format!("if: {gate}\n")),
        ("double quoted", format!("if: \"{gate}\"\n")),
        (
            "single quoted, inner quotes doubled",
            String::from("if: 'github.event_name == ''push'''\n"),
        ),
        ("folded, chomped", format!("if: >-\n          {gate}\n")),
        ("folded", format!("if: >\n          {gate}\n")),
        ("literal", format!("if: |\n          {gate}\n")),
        ("literal, chomped", format!("if: |-\n          {gate}\n")),
        (
            "plain, written on the following line",
            format!("if:\n          {gate}\n"),
        ),
        (
            "plain, continued on the following line",
            String::from("if: github.event_name\n          == 'push'\n"),
        ),
    ];

    for (name, if_block) in &forms {
        let job = job_with_condition(if_block);
        assert_eq!(
            conditions_read(&job),
            vec![gate.to_string()],
            "the `{name}` form must read as the expression it spells"
        );
        let kept = pr_blocking_jobs(&format!("on:\n  pull_request:\njobs:\n{job}"));
        assert!(
            !kept.contains("gated_pkg"),
            "the `{name}` form gates the step off pull requests and must not \
             credit coverage; got:\n{kept}"
        );
        assert!(
            kept.contains("plain_pkg"),
            "the step after a `{name}` condition must survive; got:\n{kept}"
        );
    }

    // The other side of each form: a condition that cannot stop the step keeps
    // it, so no form disqualifies a step by its shape alone.
    for (name, if_block) in [
        ("plain", String::from("if: always()\n")),
        ("double quoted", String::from("if: \"always()\"\n")),
        ("single quoted", String::from("if: 'always()'\n")),
        (
            "folded, chomped",
            String::from("if: >-\n          always()\n"),
        ),
        (
            "literal, chomped",
            String::from("if: |-\n          always()\n"),
        ),
        (
            "on the following line",
            String::from("if:\n          always()\n"),
        ),
    ] {
        let job = job_with_condition(&if_block);
        assert_eq!(conditions_read(&job), vec![String::from("always()")]);
        let kept = pr_blocking_jobs(&format!("on:\n  pull_request:\njobs:\n{job}"));
        assert!(
            kept.contains("gated_pkg"),
            "`always()` in the `{name}` form cannot stop the step; got:\n{kept}"
        );
    }

    // A step's own keys END the scalar: the `run:` below sits at the `if:`
    // column, so it is never swallowed as a continuation line.
    assert_eq!(
        conditions_read(&job_with_condition("if: matrix.shard == 0\n")),
        vec![String::from("matrix.shard == 0")]
    );
}

/// A condition form the reader cannot classify FAILS the walk rather than
/// reading as no condition at all.
#[test]
#[should_panic(expected = "an anchor, alias or tag as an `if:`")]
fn an_unreadable_step_condition_fails_the_walk() {
    retain_steps(&job_with_condition("if: *gate\n"), |_| true);
}

/// An output VALUE the reader cannot classify fails the walk too, rather than
/// grounding the output on a form nobody read.
///
/// The other side is every arm of
/// `a_selection_condition_credits_nothing_when_its_output_is_not_grounded`,
/// where a readable value grounds, or does not, on its own merits.
#[test]
#[should_panic(expected = "an anchor, alias or tag as an `code:`")]
fn an_unreadable_selection_output_fails_the_walk() {
    let text = "on:\n  pull_request:\njobs:\n  changes:\n    runs-on: ubuntu-latest\n    \
                outputs:\n      code: *anchor\n    steps:\n      - id: c\n        run: true\n";
    declared_selection_outputs(&jobs_of(text));
}

/// An EMPTY condition is unreadable, and a non-empty quoted one still reads.
///
/// GitHub evaluates an empty `if:` as FALSE and skips the step on every event,
/// so reading `if: ''` as the empty string reads a step that never runs as an
/// unconditional one and credits its package. Both empty forms, and both
/// non-empty ones.
#[test]
fn an_empty_condition_is_unreadable_and_a_non_empty_one_reads() {
    let read = |head: &str| read_scalar_value("if", head, &[head], 0, 8);
    let empty = String::from(
        "an empty `if:` value: `if: ''` and `if: \"\"` are valid YAML and mean \
         NOTHING at all",
    );
    assert_eq!(read("''"), Err(empty.clone()));
    assert_eq!(read("\"\""), Err(empty));
    assert_eq!(read("'always()'"), Ok(String::from("always()")));
    assert_eq!(read("\"always()\""), Ok(String::from("always()")));
}

/// An empty single-quoted condition fails the WALK, not only the reader.
#[test]
#[should_panic(expected = "an empty `if:` value")]
fn an_empty_single_quoted_condition_fails_the_walk() {
    retain_steps(&job_with_condition("if: ''\n"), |_| true);
}

/// And the double-quoted spelling of the same empty condition.
#[test]
#[should_panic(expected = "an empty `if:` value")]
fn an_empty_double_quoted_condition_fails_the_walk() {
    retain_steps(&job_with_condition("if: \"\"\n"), |_| true);
}

/// A leg selector counts only against a leg the step's OWN job declares.
///
/// Both halves: a selector naming a key the matrix does not carry, and one
/// naming a value that is not a leg of that key, select NO leg: the step runs
/// on no pull request at all while reading as an ordinary leg-selected step.
#[test]
fn a_leg_selector_counts_only_against_a_leg_the_job_declares() {
    let legs = |rows: &[(&str, &[&str])]| -> MatrixLegs {
        rows.iter()
            .map(|(key, legs)| {
                (
                    (*key).to_string(),
                    legs.iter().map(|leg| (*leg).to_string()).collect(),
                )
            })
            .collect()
    };
    let shards = legs(&[("shard", &["0", "1", "2", "3"])]);
    let one_shard = legs(&[("shard", &["0"])]);
    let lanes = legs(&[("lane", &["viz", "vizd"])]);
    let grounded = every_selection_output();

    for (cond, matrix) in [
        ("matrix.shard == 0", &shards),
        ("matrix.shard == 3", &shards),
        ("matrix.shard != 0", &shards),
        ("matrix.lane == 'viz'", &lanes),
        ("matrix.lane != 'viz'", &lanes),
    ] {
        assert!(
            step_if_is_pr_blocking_grounded(cond, &grounded, matrix),
            "`{cond}` selects a leg this job declares and must count"
        );
    }
    for (cond, matrix) in [
        // A leg the matrix does not carry: shard 4 of a four-way split.
        ("matrix.shard == 4", &shards),
        // A key the matrix does not declare at all, in both directions.
        ("matrix.lane == 'viz'", &shards),
        ("matrix.shard == 0", &lanes),
        // The only leg there is, excluded: the step runs on nothing.
        ("matrix.shard != 0", &one_shard),
    ] {
        assert!(
            !step_if_is_pr_blocking_grounded(cond, &grounded, matrix),
            "`{cond}` selects no leg of this job's matrix and must credit nothing"
        );
    }

    // The matrix reader itself: both list forms, no matrix at all, and the one
    // shape it refuses to model.
    assert_eq!(
        job_matrix_legs(
            "  j:\n    strategy:\n      matrix:\n        shard: [0, 1]\n        \
             lane: [viz, vizd]\n    steps:\n      - run: true\n"
        ),
        legs(&[("lane", &["viz", "vizd"]), ("shard", &["0", "1"])])
    );
    assert_eq!(
        job_matrix_legs(
            "  j:\n    strategy:\n      matrix:\n        shard:\n          - 0\n          \
             - 1\n    steps:\n      - run: true\n"
        ),
        legs(&[("shard", &["0", "1"])]),
        "a block-style leg list must be seen"
    );
    assert_eq!(
        job_matrix_legs(
            "  j:\n    strategy:\n      matrix:\n        shard: [0, 1]\n        \
             include:\n          - shard: 9\n    steps:\n      - run: true\n"
        ),
        MatrixLegs::new(),
        "`include:` adds legs this reader does not model, so it reports none and \
         every leg selector in that job fails closed"
    );
    assert_eq!(
        job_matrix_legs("  j:\n    steps:\n      - run: true\n"),
        MatrixLegs::new()
    );

    // End to end: the same step, once on a leg the job has and once on a leg it
    // does not.
    let doc = |leg: &str| {
        format!(
            "on:\n  pull_request:\njobs:\n  j:\n    runs-on: ubuntu-latest\n    \
             strategy:\n      matrix:\n        shard: [0, 1]\n    steps:\n      \
             - name: leg\n        if: matrix.shard == {leg}\n        \
             run: cargo test -p leg_pkg\n"
        )
    };
    assert!(
        pr_blocking_jobs(&doc("1")).contains("leg_pkg"),
        "a step selected onto a declared leg runs on every pull request, on that leg"
    );
    assert!(
        !pr_blocking_jobs(&doc("2")).contains("leg_pkg"),
        "a step selected onto a leg the matrix does not carry runs on no pull \
         request and must not credit coverage"
    );
}

/// `cargo test -p a -p b` covers BOTH — the module docs said so and the
/// matcher only ever read the first.
#[test]
fn every_package_named_in_one_step_is_credited() {
    let texts: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "      - run: cargo test -p alpha -p beta --package gamma --package=delta\n".to_string(),
    )]
    .into_iter()
    .collect();

    for pkg in ["alpha", "beta", "gamma", "delta"] {
        assert!(
            workflows_name(&texts, pkg).is_some(),
            "`{pkg}` is named on the step and must be credited"
        );
    }
    assert!(
        workflows_name(&texts, "epsilon").is_none(),
        "a package the step does not name must not be credited"
    );
    // The whole-token rule still holds across the multi-`-p` form.
    assert!(workflows_name(&texts, "alph").is_none());
    assert!(workflows_name(&texts, "alphab").is_none());
    // `cargo build -p x` is not a test step.
    let build_only: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "      - run: cargo build -p buildonly\n".to_string(),
    )]
    .into_iter()
    .collect();
    assert!(workflows_name(&build_only, "buildonly").is_none());
}

/// `cargo nextest run` credits its packages like `cargo test` does, and a
/// command that runs none of a package's unit or integration tests credits
/// nothing: `--doc` runs only doctests, `--no-run` runs no test, and `list` /
/// `archive` are not runs. Each row is `(line, package, credited?)`, written by
/// hand.
#[test]
fn a_nextest_run_credits_its_packages_and_a_doc_or_no_run_step_credits_none() {
    const ROWS: &[(&str, &str, bool)] = &[
        // nextest, in every package spelling the cargo form takes.
        (
            "        run: cargo nextest run --profile ci -p alpha -E 'not kind(lib)'",
            "alpha",
            true,
        ),
        (
            "        run: cargo nextest run -p alpha -p beta --package gamma --package=delta -pepsilon",
            "beta",
            true,
        ),
        (
            "        run: cargo nextest run -p alpha -p beta --package gamma --package=delta -pepsilon",
            "gamma",
            true,
        ),
        (
            "        run: cargo nextest run -p alpha -p beta --package gamma --package=delta -pepsilon",
            "delta",
            true,
        ),
        (
            "        run: cargo nextest run -p alpha -p beta --package gamma --package=delta -pepsilon",
            "epsilon",
            true,
        ),
        // The whole-token rule holds for nextest too.
        ("        run: cargo nextest run -p alphab", "alpha", false),
        // nextest subcommands that run nothing.
        ("        run: cargo nextest list -p alpha", "alpha", false),
        (
            "        run: cargo nextest archive -p alpha --archive-file a.tar.zst",
            "alpha",
            false,
        ),
        // A step's `name:` is a label, not an invocation.
        ("      - name: cargo nextest run -p alpha", "alpha", false),
        ("        name: cargo test -p alpha", "alpha", false),
        // Steps that run none of the package's ordinary tests.
        ("        run: cargo test -p alpha --doc", "alpha", false),
        ("        run: cargo test --doc -p alpha", "alpha", false),
        ("        run: cargo test -p alpha --no-run", "alpha", false),
        ("        run: cargo nextest run -p alpha --no-run", "alpha", false),
        // What follows a bare `--` goes to the test binaries, not to cargo.
        (
            "        run: cargo test -p alpha -- --exact -p beta",
            "beta",
            false,
        ),
        (
            "        run: cargo test -p alpha -- --test-threads=1",
            "alpha",
            true,
        ),
        ("        run: cargo test -p alpha -- --doc", "alpha", true),
        // Each shell command is read on its own: a `--doc` command does not
        // cancel the run beside it, and a `-p` of a build command is not a test.
        (
            "        run: cargo test -p alpha --lib && cargo test -p alpha --doc",
            "alpha",
            true,
        ),
        (
            "        run: cargo test -p alpha --doc && cargo nextest run -p alpha",
            "alpha",
            true,
        ),
        (
            "        run: cargo test -p alpha && cargo build -p beta",
            "beta",
            false,
        ),
        (
            "        run: cd examples/x && cargo test -p alpha --lib -- --test-threads=1",
            "alpha",
            true,
        ),
        (
            "        run: cargo build -p alpha || cargo test -p beta --doc",
            "beta",
            false,
        ),
        (
            "        run: cargo test -p alpha --doc | tee log; cargo test -p beta",
            "beta",
            true,
        ),
        (
            "        run: cargo test -p alpha --doc | tee log; cargo test -p beta",
            "alpha",
            false,
        ),
        // A `;` glued to a word still ends the command.
        (
            "        run: cargo build -p alpha; cargo test -p beta --doc",
            "beta",
            false,
        ),
        (
            "        run: cargo test -p alpha; cargo build -p beta",
            "alpha",
            true,
        ),
        (
            "        run: cargo build -p x && ./tools/scripts/ci_test_shard.sh alpha 0 4",
            "alpha",
            true,
        ),
    ];
    let wrong: Vec<String> = ROWS
        .iter()
        .filter(|(line, pkg, credited)| line_runs_tests_of(line, pkg) != *credited)
        .map(|(line, pkg, credited)| format!("  `{line}` credits `{pkg}`: expected {credited}"))
        .collect();
    assert!(
        wrong.is_empty(),
        "the test-line reader disagrees with the hand oracle:\n{}",
        wrong.join("\n")
    );

    // End to end through the gate's own lookup: a package whose ONLY step is a
    // doctest run is uncovered.
    let doc_only: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "      - run: cargo test -p doconly --doc\n".to_string(),
    )]
    .into_iter()
    .collect();
    assert!(workflows_name(&doc_only, "doconly").is_none());

    // A `\` continuation belongs to the command it continues, so a flag on
    // the next line counts, and so does a package named there.
    let continued: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "        run: |\n          cargo test -p norun \\\n            --no-run\n          \
         cargo nextest run --profile ci \\\n            -p later\n"
            .to_string(),
    )]
    .into_iter()
    .collect();
    assert!(workflows_name(&continued, "norun").is_none());
    assert!(workflows_name(&continued, "later").is_some());

    // A `\` followed by a space escapes the space and continues nothing, and
    // a comment is never continued.
    assert_eq!(
        logical_lines(["cargo test -p a \\ ", "--no-run"]),
        vec!["cargo test -p a \\ ".to_string(), "--no-run".to_string()]
    );
    assert_eq!(
        logical_lines(["# note \\", "cargo test -p a"]),
        vec!["# note \\".to_string(), "cargo test -p a".to_string()]
    );
}

/// A `ci_test_shard.sh` run credits its own package and each `--with` package,
/// by whole token, and a line that runs no shard credits neither. Each row is
/// `(line, package, credited?)`, written by hand.
#[test]
fn a_shard_line_credits_its_package_and_each_with_package() {
    const ROWS: &[(&str, &str, bool)] = &[
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha ${{ matrix.shard }} 4 --with beta",
            "alpha",
            true,
        ),
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha ${{ matrix.shard }} 4 --with beta",
            "beta",
            true,
        ),
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha 2 4 --with beta --with gamma",
            "gamma",
            true,
        ),
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha 2 4 crates/a --with beta",
            "beta",
            true,
        ),
        (
            "            2) python3 -B tools/scripts/ci_built_tests.py phase alpha -- ./tools/scripts/ci_test_shard.sh alpha ${{ matrix.shard }} 4 --with beta ;;",
            "beta",
            true,
        ),
        // Whole tokens: a longer name does not credit its prefix, and the
        // script takes `--with <package>` only, never `--with=<package>`.
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha 2 4 --with betax",
            "beta",
            false,
        ),
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha 2 4 --with=beta",
            "beta",
            false,
        ),
        // The package of the shard is the first argument, not any later one.
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha 2 4 beta",
            "beta",
            false,
        ),
        // A mode that runs nothing credits nothing.
        (
            "        run: args=$(./tools/scripts/ci_test_shard.sh --list alpha 2 4 --with beta)",
            "beta",
            false,
        ),
        (
            "        run: ./tools/scripts/ci_test_shard.sh --selected beta",
            "beta",
            false,
        ),
        // `--with` belongs to the command it is on.
        (
            "        run: ./tools/scripts/ci_test_shard.sh alpha 2 4; echo --with beta",
            "beta",
            false,
        ),
        ("      - name: ci_test_shard.sh alpha 2 4 --with beta", "beta", false),
    ];
    let wrong: Vec<String> = ROWS
        .iter()
        .filter(|(line, pkg, credited)| line_runs_tests_of(line, pkg) != *credited)
        .map(|(line, pkg, credited)| format!("  `{line}` credits `{pkg}`: expected {credited}"))
        .collect();
    assert!(
        wrong.is_empty(),
        "the shard-line reader disagrees with the hand oracle:\n{}",
        wrong.join("\n")
    );
}

/// The `shard:` matrix is read in BOTH YAML list forms, and per JOB.
#[test]
fn the_shard_matrix_is_read_in_both_yaml_forms_and_per_job() {
    let inline = "  j:\n    strategy:\n      matrix:\n        shard: [0, 1, 2, 3]\n";
    assert_eq!(
        shard_matrices(inline),
        vec![vec![
            "0".to_string(),
            "1".to_string(),
            "2".to_string(),
            "3".to_string()
        ]]
    );

    let block = "  j:\n    strategy:\n      matrix:\n        shard:\n          - 0\n          \
                 - 1\n          - 2\n          - 3\n    steps:\n      - run: x\n";
    assert_eq!(
        shard_matrices(block),
        vec![vec![
            "0".to_string(),
            "1".to_string(),
            "2".to_string(),
            "3".to_string()
        ]],
        "a block-style `shard:` list must be seen — an invisible matrix silently \
         disables the count cross-check"
    );

    // Per-job: one job's matrix must not vouch for a sibling that has none.
    let two_jobs = "on:\n  pull_request:\njobs:\n  \
                    a:\n    strategy:\n      matrix:\n        shard: [0, 1]\n    \
                    steps:\n      - run: ./tools/scripts/ci_test_shard.sh pkg ${{ matrix.shard }} 2\n  \
                    b:\n    steps:\n      - run: echo hi\n";
    let jobs = jobs_of(two_jobs);
    assert_eq!(jobs.len(), 2, "both jobs must be split out; got {jobs:?}");
    assert_eq!(jobs[0].0, "a");
    assert_eq!(jobs[1].0, "b");
    assert!(!shard_matrices(&jobs[0].1).is_empty());
    assert!(
        shard_matrices(&jobs[1].1).is_empty(),
        "job `b` declares no matrix and must not inherit job `a`'s"
    );

    // ---- and end to end on the REAL tree ---------------------------------
    // The nightly lanes name these packages; ci.yml's PR-blocking jobs must be
    // where the coverage actually comes from. If this ever reports a nightly
    // file, the trigger classifier has widened.
    let texts = pr_blocking_workflow_texts();
    for f in texts.keys() {
        assert!(
            !f.starts_with("nightly-"),
            "a nightly lane was classified as PR-blocking: {f}"
        );
    }
    assert!(
        texts.contains_key("ci.yml"),
        "ci.yml must be classified as PR-blocking; got {:?}",
        texts.keys().collect::<Vec<_>>()
    );
    // `latency_threshold_test` runs ONLY in `test-latency`, which is behind the
    // push allowlist — so its name must NOT appear in the PR-blocking text.
    // This is the real-tree twin of the `allowlisted_pkg` arm above.
    assert!(
        !texts["ci.yml"].contains("latency_threshold_test"),
        "the push-allowlisted `test-latency` job was not dropped from the \
         PR-blocking view"
    );
}

/// Every package with tests must still be run by a PR-blocking step on the
/// pull request that touches THAT PACKAGE ALONE.
///
/// Naming is the property the gate above asserts; running is this one, and the
/// two come apart the moment a step carries a selection condition. A step that
/// runs `cerulion_bag` gated on `cerulion_core` being selected is named in
/// ci.yml, passes the gate above, and never runs on a bag-only change, which
/// is the only change whose tests it was there to protect.
///
/// On a ci.yml with no selection condition every step survives every selected
/// set, so this passes without asserting anything about gating; that is the
/// point. It is the guard standing before the first condition is added, and
/// its own non-vacuity is proven on synthetic input by
/// `a_step_gated_on_another_packages_selection_loses_its_own`.
#[test]
fn every_package_with_tests_is_credited_when_it_alone_is_selected() {
    let texts = pr_blocking_workflow_texts();
    let exempt: BTreeSet<&str> = EXEMPT_PACKAGES.iter().map(|(pkg, _)| *pkg).collect();
    let demanded: BTreeSet<String> = packages_with_tests()
        .into_keys()
        .filter(|pkg| !exempt.contains(pkg.as_str()))
        .collect();

    // The doc marker shares the set with package names, so a workspace member
    // of that name would make it mean two things at once and quietly credit
    // that package on every doc-only change.
    assert!(
        !demanded.contains(SELECTION_DOCS_MARKER),
        "a workspace package is named `{SELECTION_DOCS_MARKER}`, which is the \
         marker this evaluator puts in the same set as package names. Rename \
         the marker before the two meanings merge."
    );

    let lost = packages_lost_to_their_own_selection(&texts, &demanded);
    assert!(
        lost.is_empty(),
        "these packages are named in a PR-blocking step, but every step that \
         names them is gated on a selection that a pull request touching only \
         that package does NOT produce, so their tests skip on exactly the \
         change that needs them:\n  {}\n\
         FIX: gate the step on \
         `contains(fromJSON(needs.changes.outputs.pkgs), '<package>')` naming \
         the package it runs, on `needs.changes.outputs.code == 'true'`, or \
         leave it ungated.",
        lost.join("\n  ")
    );

    // ---- anti-tautology ---------------------------------------------------
    // An evaluator that dropped every step would report nothing lost only if
    // the matcher stopped matching too, but one that KEPT every step whatever
    // the set says is silently blind, and today's unconditional ci.yml cannot
    // tell the two apart. So require the evaluator to reproduce the ungated
    // coverage set when everything is selected, and require the set to be the
    // real workspace.
    let everything: BTreeSet<String> = demanded
        .iter()
        .cloned()
        .chain([SELECTION_DOCS_MARKER.to_string()])
        .collect();
    assert_eq!(
        packages_credited_under_selection(&texts, &everything, &demanded),
        demanded,
        "with every package selected the evaluator must credit exactly what the \
         ungated walk credits"
    );
    assert!(
        demanded.len() >= 20,
        "only {} package(s) were evaluated under selection: the member walk is \
         not reaching the tree and this arm would be vacuous",
        demanded.len()
    );

    // REAL GATES, not a hypothetical. A workflow that carries no selection
    // condition runs every step under every set, so this arm cannot fail on one
    // whatever the evaluator does. It holds a live population, and a workflow
    // that lost every gate has to say so here rather than go quietly green.
    let gated: usize = texts
        .values()
        .map(|text| {
            text.lines()
                .filter(|l| l.contains(SELECTION_PKG_IF_OPEN))
                .count()
        })
        .sum();
    assert!(
        gated >= 20,
        "only {gated} per-package selection condition(s) survive into the \
         PR-blocking text: either the gates were removed or the step filter is \
         dropping them, and this arm is then evaluating a workflow that runs \
         everything under every selection"
    );
}

/// The totality arm is not vacuous: a package whose only step is gated on a
/// DIFFERENT package's selection is reported lost, by name.
///
/// This is the mutant the arm exists to kill: the reviewer who moves a step
/// under the neighbouring package's condition because the two crates are
/// usually touched together.
#[test]
fn a_step_gated_on_another_packages_selection_loses_its_own() {
    let texts: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "  j:\n    runs-on: ubuntu-latest\n    steps:\n      \
         - name: alpha\n        \
         if: contains(fromJSON(needs.changes.outputs.pkgs), 'alpha')\n        \
         run: cargo test -p alpha\n      \
         - name: beta\n        \
         if: contains(fromJSON(needs.changes.outputs.pkgs), 'alpha')\n        \
         run: cargo test -p beta\n"
            .to_string(),
    )]
    .into_iter()
    .collect();
    let packages: BTreeSet<String> = ["alpha", "beta"].into_iter().map(str::to_string).collect();

    assert_eq!(
        packages_lost_to_their_own_selection(&texts, &packages),
        vec!["beta".to_string()],
        "`beta` runs only when `alpha` is selected, so a pull request touching \
         `beta` alone never runs its tests, and the arm must name it"
    );

    // Both sides of the set: `beta` IS credited when `alpha` rides along, and
    // `alpha` is not credited when it is absent.
    assert_eq!(
        packages_credited_under_selection(&texts, &packages, &packages),
        packages,
        "selecting `alpha` runs both steps"
    );
    let only_beta: BTreeSet<String> = ["beta".to_string()].into_iter().collect();
    assert_eq!(
        packages_credited_under_selection(&texts, &only_beta, &packages),
        BTreeSet::<String>::new(),
        "selecting `beta` alone runs neither step, because both read `alpha`"
    );
}

/// The `code` and `docs` selection markers, both sides, on synthetic input.
///
/// `code` follows the set being NON-EMPTY and `docs` follows the set holding
/// the `docs` marker, so a set that holds nothing but the marker satisfies
/// both. That is the permissive corner of the model and it is asserted here
/// rather than left to a reader to infer.
#[test]
fn the_selection_evaluator_reads_the_code_and_docs_markers() {
    let texts: BTreeMap<String, String> = [(
        "fake.yml".to_string(),
        "  j:\n    runs-on: ubuntu-latest\n    steps:\n      \
         - if: needs.changes.outputs.code == 'true'\n        \
         run: cargo test -p code_pkg\n      \
         - if: needs.changes.outputs.docs == 'true'\n        \
         run: cargo test -p docs_pkg\n      \
         - run: cargo test -p always_pkg\n"
            .to_string(),
    )]
    .into_iter()
    .collect();
    let packages: BTreeSet<String> = ["code_pkg", "docs_pkg", "always_pkg"]
        .into_iter()
        .map(str::to_string)
        .collect();
    let set = |names: &[&str]| -> BTreeSet<String> {
        names.iter().copied().map(str::to_string).collect()
    };

    assert_eq!(
        packages_credited_under_selection(&texts, &set(&[]), &packages),
        set(&["always_pkg"]),
        "an empty selection runs neither the code step nor the doc step"
    );
    assert_eq!(
        packages_credited_under_selection(&texts, &set(&["cerulion_core"]), &packages),
        set(&["always_pkg", "code_pkg"]),
        "a selected package makes the set non-empty, which is `code` and is not \
         `docs`"
    );
    assert_eq!(
        packages_credited_under_selection(&texts, &set(&[SELECTION_DOCS_MARKER]), &packages),
        set(&["always_pkg", "code_pkg", "docs_pkg"]),
        "the `docs` marker is `docs`, and a set holding it is non-empty"
    );
}

/// The per-package condition is read as a whole form around a package name,
/// not by substring, the same boundary rule the package matcher lives by.
#[test]
fn only_the_exact_per_package_selection_form_names_a_package() {
    assert_eq!(
        selection_condition_package(
            "contains(fromJSON(needs.changes.outputs.pkgs), 'cerulion-wire')"
        ),
        Some("cerulion-wire")
    );
    assert_eq!(
        selection_condition_package("  contains(fromJSON(needs.changes.outputs.pkgs), 'go2_tf')  "),
        Some("go2_tf")
    );
    for not_sanctioned in [
        "contains(fromJSON(needs.other.outputs.pkgs), 'a')",
        "contains(fromJSON(needs.changes.outputs.pkgs), \"a\")",
        "contains(fromJSON(needs.changes.outputs.pkgs), '')",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'a.b')",
        "!contains(fromJSON(needs.changes.outputs.pkgs), 'a')",
        "needs.changes.outputs.pkgs",
    ] {
        assert_eq!(
            selection_condition_package(not_sanctioned),
            None,
            "`{not_sanctioned}` is not the sanctioned per-package form"
        );
    }
}

// ---------------------------------------------------------------------------
// THE OFF SWITCH, AND THE SHAPE OF A STEP-LEVEL SELECTION GATE
// ---------------------------------------------------------------------------

/// The repository variable that stops the selection with no pull request.
const SELECTION_SWITCH: &str = "CI_SELECTION";

/// The one line `ci.yml` declares it on, default included.
///
/// Held whole rather than by prefix: the DEFAULT is the half that decides what
/// a repository with no variable does, and a declaration without it reads as an
/// empty switch, which the classifier treats as "not `on`" and answers by
/// selecting everything. That is the safe direction and it is also a silent
/// loss of the whole feature, so the line is pinned.
const SELECTION_SWITCH_DECLARATION: &str = "  CI_SELECTION: ${{ vars.CI_SELECTION || 'on' }}";

/// The job whose script has to READ the switch, and the step that reads it.
const SELECTION_SWITCH_READER_STEP: &str = "classify";

/// The probe the `classify` step runs on the base it resolved, before the diff.
const SELECTION_BASE_PROBE: &str = "git rev-parse --verify -q \"$BASE^{commit}\"";

/// The probe's refusal: a `selection:` marker line carrying the value, then a
/// failing exit.
const SELECTION_BASE_REFUSAL: &str =
    "|| { echo \"selection: base '$BASE' does not name a commit\"; exit 1; }";

/// The diff that lists the changed paths from that base.
const SELECTION_BASE_DIFF: &str = "git diff --name-only --no-renames \"$BASE...HEAD\"";

/// Whether `script` carries the probe, then its refusal VERBATIM, then the
/// diff, in the script TEXT; `Err` names what is missing or out of order.
///
/// An empty base turns `$BASE...HEAD` into `...HEAD`, a range git reads as
/// HEAD against HEAD, so a diff that runs first lists no path and the
/// classifier selects nothing. A probe whose `||` branch does not exit lets the
/// same base through, so the refusal text is pinned with the probe; a reworded
/// refusal re-pins here on purpose.
fn base_probe_guards_diff(script: &str) -> Result<(), String> {
    let probe = script
        .find(SELECTION_BASE_PROBE)
        .ok_or_else(|| format!("no `{SELECTION_BASE_PROBE}`"))?;
    let diff = script
        .find(SELECTION_BASE_DIFF)
        .ok_or_else(|| format!("no `{SELECTION_BASE_DIFF}`"))?;
    if probe >= diff {
        return Err(format!(
            "the probe follows the diff, so an empty base reaches `{SELECTION_BASE_DIFF}` first"
        ));
    }
    if !script[probe..diff].contains(SELECTION_BASE_REFUSAL) {
        return Err(format!(
            "no `{SELECTION_BASE_REFUSAL}` between the probe and the diff; the refusal is \
             pinned verbatim"
        ));
    }
    Ok(())
}

/// The `run:` script of the `classify` step of the `changes` job in ci.yml.
fn selection_classifier_script(texts: &BTreeMap<String, String>) -> String {
    let ci = texts
        .get("ci.yml")
        .unwrap_or_else(|| panic!("ci.yml is not among the workflows"));
    let jobs = jobs_of(ci);
    let (_, block) = jobs
        .iter()
        .find(|(name, _)| name == SELECTION_JOB)
        .unwrap_or_else(|| panic!("ci.yml carries no `{SELECTION_JOB}` job"));
    let reader = step_blocks(block)
        .into_iter()
        .find(|b| step_id_of(b).as_deref() == Some(SELECTION_SWITCH_READER_STEP))
        .unwrap_or_else(|| {
            panic!(
                "the `{SELECTION_JOB}` job carries no step with id `{SELECTION_SWITCH_READER_STEP}`"
            )
        });
    run_script_of(&reader).unwrap_or_else(|| {
        panic!(
            "the `{SELECTION_SWITCH_READER_STEP}` step of the `{SELECTION_JOB}` job carries no \
             `run:` script"
        )
    })
}

/// The prefix every selection skip line carries.
const SELECTION_MARKER_PREFIX: &str = "selection:";

/// The whole opening of the line a gated step's skip branch prints.
const SELECTION_SKIPPED_PREFIX: &str = "selection: skipped ";

/// Why this condition is not a legal step-level selection gate, if it is not.
///
/// The switch feeds the classifier. A step reads a supported output rather
/// than the switch itself. A step that read the
/// variable itself would decide from a value the `changes` job never saw: the
/// classifier could be answering `pkgs` for a narrow selection while the step
/// reads `off` and runs, or the other way round, and the two would drift the
/// first time somebody changed one of them. A step gated on some OTHER output
/// of the classifier job is the same fault spelled differently: the walk has
/// never seen that output's rules, and `step_if_is_pr_blocking_grounded`
/// already refuses to credit it, so it would run on no event at all.
///
/// Returns `None` for a condition that is not a selection gate (a leg selector,
/// `always()`, an ordinary event test): those are the coverage walk's business,
/// not this rule's.
fn selection_gate_violation(cond: &str) -> Option<String> {
    if cond.contains(SELECTION_SWITCH) {
        return Some(format!(
            "reads the `{SELECTION_SWITCH}` switch directly. The switch feeds \
             the `{SELECTION_JOB}` job; a step reads the classifier's output, \
             never the variable"
        ));
    }
    let needle = format!("needs.{SELECTION_JOB}.outputs.");
    let mut from = 0usize;
    while let Some(offset) = cond[from..].find(&needle) {
        let at = from + offset + needle.len();
        from = at;
        let name: String = cond[at..]
            .chars()
            .take_while(|c| is_name_char(*c))
            .collect();
        if ![
            SELECTION_CODE_OUTPUT,
            SELECTION_DOCS_OUTPUT,
            SELECTION_PKGS_OUTPUT,
            SELECTION_TIMER_OUTPUT,
        ]
        .contains(&name.as_str())
        {
            return Some(format!(
                "reads `{needle}{name}`, which is not a supported selection output"
            ));
        }
    }
    None
}

/// Every workflow's text with comments stripped, keyed by file name.
///
/// NOT [`pr_blocking_workflow_texts`]: that one DROPS the gated steps, which is
/// exactly the population the rules below are about.
fn workflow_texts() -> BTreeMap<String, String> {
    let dir = repo_root().join(".github/workflows");
    let mut out = BTreeMap::new();
    let entries =
        std::fs::read_dir(&dir).unwrap_or_else(|e| panic!("cannot read {}: {e}", dir.display()));
    for entry in entries.flatten() {
        let path = entry.path();
        let name = entry.file_name().to_string_lossy().into_owned();
        if !(name.ends_with(".yml") || name.ends_with(".yaml")) {
            continue;
        }
        let raw = std::fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
        out.insert(
            name,
            raw.lines()
                .map(strip_yaml_comment)
                .collect::<Vec<_>>()
                .join("\n"),
        );
    }
    assert!(
        out.len() >= 5,
        "the workflow walk found only {} file(s) under {}: it is not reaching \
         the workflows",
        out.len(),
        dir.display()
    );
    out
}

/// The `if:` value of one step block, read in every scalar form.
///
/// `Err` for a form [`read_scalar_form`] cannot classify, which every caller
/// turns into a failure: a condition this walk cannot read is not one it may
/// skip past.
fn step_if_of(block: &[&str]) -> Result<Option<String>, String> {
    let Some(first) = block.first() else {
        return Ok(None);
    };
    let step_indent = indent_of(first);
    for (i, line) in block.iter().enumerate() {
        let trimmed = line.trim_start();
        let rest = if indent_of(line) == step_indent + 2 {
            trimmed.strip_prefix("if:")
        } else if indent_of(line) == step_indent && trimmed.starts_with("- ") {
            trimmed
                .strip_prefix("- ")
                .and_then(|r| r.strip_prefix("if:"))
        } else {
            None
        };
        if let Some(rest) = rest {
            return read_scalar_value("if", rest, block, i, step_indent + 2).map(Some);
        }
    }
    Ok(None)
}

/// The `name:` of one step block, or `None`.
fn step_name_of(block: &[&str]) -> Option<String> {
    let step_indent = indent_of(block.first()?);
    for line in block {
        let trimmed = line.trim_start();
        let rest = if indent_of(line) == step_indent && trimmed.starts_with("- ") {
            trimmed
                .strip_prefix("- ")
                .and_then(|r| r.strip_prefix("name:"))
        } else if indent_of(line) == step_indent + 2 {
            trimmed.strip_prefix("name:")
        } else {
            None
        };
        if let Some(rest) = rest {
            return Some(rest.trim().to_string());
        }
    }
    None
}

/// The exact condition a gated step's SKIP-BRANCH marker carries: the negation
/// of the per-package gate, wrapped so YAML reads the `!` as an expression
/// rather than as a tag.
fn selection_marker_condition(package: &str) -> String {
    format!("${{{{ !{SELECTION_PKG_IF_OPEN}{package}{SELECTION_PKG_IF_CLOSE} }}}}")
}

/// The one line that marker prints, up to the selection it names.
fn selection_marker_line(package: &str) -> String {
    format!("{SELECTION_SKIPPED_PREFIX}{package} (selected: ")
}

/// Every package a step of this job is gated on, and the packages its marker
/// steps cover.
fn selection_gates_and_markers(job: &str) -> (BTreeSet<String>, BTreeSet<String>, Vec<String>) {
    let mut gated: BTreeSet<String> = BTreeSet::new();
    let mut marked: BTreeSet<String> = BTreeSet::new();
    let mut complaints: Vec<String> = Vec::new();
    for block in step_blocks(job) {
        let cond = match step_if_of(&block) {
            Ok(Some(cond)) => cond,
            Ok(None) => continue,
            Err(why) => {
                complaints.push(format!("  {why}"));
                continue;
            }
        };
        for term in cond.split("&&") {
            if let Some(package) = selection_condition_package(term) {
                gated.insert(package.to_string());
            }
        }
        // A marker step is recognised by its CONDITION, which is the exact
        // negation of one gate, and then held to its print. Recognised by the
        // condition rather than by the name, so a step called "selection
        // marker" that gates on something else covers nothing.
        for package in marked_candidates(&cond) {
            if cond.trim() != selection_marker_condition(&package) {
                continue;
            }
            let script = run_script_of(&block).unwrap_or_default();
            let printed: Vec<&str> = script
                .lines()
                .filter(|l| l.contains(SELECTION_MARKER_PREFIX))
                .collect();
            let name = step_name_of(&block).unwrap_or_default();
            if printed.len() != 1 {
                complaints.push(format!(
                    "  `{name}` is the skip branch of the `{package}` gate and \
                     prints {} line(s) carrying `{SELECTION_MARKER_PREFIX}`; \
                     exactly one is the rule",
                    printed.len()
                ));
                continue;
            }
            if !printed[0].contains(&selection_marker_line(&package)) {
                complaints.push(format!(
                    "  `{name}` prints `{}` rather than a line opening \
                     `{}`",
                    printed[0].trim(),
                    selection_marker_line(&package)
                ));
                continue;
            }
            marked.insert(package);
        }
    }
    (gated, marked, complaints)
}

/// The packages a marker CONDITION could be about: the negated per-package form
/// names exactly one.
fn marked_candidates(cond: &str) -> Vec<String> {
    let cond = cond.trim();
    let Some(inner) = cond.strip_prefix("${{").and_then(|c| c.strip_suffix("}}")) else {
        return Vec::new();
    };
    let Some(term) = inner.trim().strip_prefix('!') else {
        return Vec::new();
    };
    selection_condition_package(term.trim())
        .map(|p| vec![p.to_string()])
        .unwrap_or_default()
}

/// The switch is declared once, at workflow level, WITH its default, and it
/// reaches the classifier.
#[test]
fn the_selection_switch_is_declared_once_and_read_by_the_classifier() {
    let texts = workflow_texts();
    let ci = texts
        .get("ci.yml")
        .unwrap_or_else(|| panic!("ci.yml is not among the workflows"));

    let declarations = ci
        .lines()
        .filter(|l| l.trim_end() == SELECTION_SWITCH_DECLARATION)
        .count();
    assert_eq!(
        declarations, 1,
        "ci.yml declares `{SELECTION_SWITCH}` on {declarations} line(s) reading \
         exactly `{SELECTION_SWITCH_DECLARATION}`; it is declared ONCE, at \
         workflow level, and the default in the expression is what a repository \
         with no variable set gets"
    );

    // The switch reaches the CLASSIFIER, and the classifier alone. A switch
    // nothing reads is a switch that stops nothing.
    let script = selection_classifier_script(&texts);
    assert!(
        script.contains(SELECTION_SWITCH),
        "the `{SELECTION_SWITCH_READER_STEP}` step of the `{SELECTION_JOB}` job \
         never names `{SELECTION_SWITCH}`: the switch would be declared and read \
         by nothing, and turning it off would change no run"
    );
    assert!(
        script.contains(SELECTION_MARKER_PREFIX),
        "the `{SELECTION_SWITCH_READER_STEP}` step never prints a \
         `{SELECTION_MARKER_PREFIX}` line, so a reader of the log cannot see \
         which way the switch was set"
    );
}

/// The `changes` job probes the base it resolved, refuses one that names no
/// commit, and does both before the diff reads it.
#[test]
fn the_selection_job_probes_the_base_before_the_diff_reads_it() {
    let script = selection_classifier_script(&workflow_texts());
    if let Err(why) = base_probe_guards_diff(&script) {
        panic!("the `{SELECTION_SWITCH_READER_STEP}` step of the `{SELECTION_JOB}` job: {why}");
    }
}

/// The probe counts only with its refusal verbatim, both ahead of the diff; a
/// refusal in other words, or one that follows the diff, does not count.
#[test]
fn a_base_probe_counts_only_with_its_refusal_ahead_of_the_diff() {
    let probe = format!("{SELECTION_BASE_PROBE} > /dev/null");
    let diff = format!("{SELECTION_BASE_DIFF} > changed.txt");
    let no_refusal = format!(
        "no `{SELECTION_BASE_REFUSAL}` between the probe and the diff; the refusal is pinned \
         verbatim"
    );
    assert_eq!(
        base_probe_guards_diff(&format!("{probe}\n{SELECTION_BASE_REFUSAL}\n{diff}\n")),
        Ok(())
    );
    assert_eq!(
        base_probe_guards_diff(&format!("{diff}\n{probe}\n{SELECTION_BASE_REFUSAL}\n"))
            .unwrap_err(),
        format!(
            "the probe follows the diff, so an empty base reaches `{SELECTION_BASE_DIFF}` first"
        )
    );
    assert_eq!(
        base_probe_guards_diff(&format!("{probe}\n|| echo refused\n{diff}\n")).unwrap_err(),
        no_refusal,
        "a refusal in other words"
    );
    assert_eq!(
        base_probe_guards_diff(&format!("{probe}\n{diff}\n{SELECTION_BASE_REFUSAL}\n"))
            .unwrap_err(),
        no_refusal,
        "a refusal after the diff"
    );
    assert_eq!(
        base_probe_guards_diff(&diff).unwrap_err(),
        format!("no `{SELECTION_BASE_PROBE}`")
    );
    assert_eq!(
        base_probe_guards_diff(&format!("{probe}\n{SELECTION_BASE_REFUSAL}\n")).unwrap_err(),
        format!("no `{SELECTION_BASE_DIFF}`")
    );
}

/// No step in any workflow is gated on the switch, or on an output the switch
/// does not feed.
#[test]
fn a_step_selection_gate_reads_only_an_output_the_switch_feeds() {
    let mut complaints: Vec<String> = Vec::new();
    let mut steps_read = 0usize;
    for (file, text) in workflow_texts() {
        for (job, block) in jobs_of(&text) {
            for step in step_blocks(&block) {
                steps_read += 1;
                let cond = match step_if_of(&step) {
                    Ok(Some(cond)) => cond,
                    Ok(None) => continue,
                    Err(why) => {
                        complaints.push(format!("  {file} / {job}: {why}"));
                        continue;
                    }
                };
                if let Some(why) = selection_gate_violation(&cond) {
                    let name = step_name_of(&step).unwrap_or_else(|| "<unnamed>".to_string());
                    complaints.push(format!("  {file} / {job} / `{name}`: {why}"));
                }
            }
        }
    }
    assert!(
        steps_read >= 100,
        "the step walk read only {steps_read} step(s): it is not reaching the \
         workflows and this rule would be vacuous"
    );
    assert!(
        complaints.is_empty(),
        "these step conditions are not legal selection gates:\n{}",
        complaints.join("\n")
    );
}

/// The rule itself, both sides, on hand-written conditions.
#[test]
fn the_selection_gate_rule_names_the_switch_and_the_wrong_output() {
    // Legal outputs and conditions that are no selection gate at all.
    for allowed in [
        SELECTION_CODE_IF,
        SELECTION_DOCS_IF,
        "matrix.shard == 0 && needs.changes.outputs.timer == 'true'",
        "contains(fromJSON(needs.changes.outputs.pkgs), 'cerulion_bag')",
        "matrix.shard == 3 && contains(fromJSON(needs.changes.outputs.pkgs), 'go2_tf')",
        "matrix.shard == 0",
        "always()",
        "github.event_name == 'push'",
    ] {
        assert_eq!(
            selection_gate_violation(allowed),
            None,
            "`{allowed}` is a legal step condition"
        );
    }
    // The switch, in every spelling a step could reach it by.
    for refused in [
        "env.CI_SELECTION != 'off'",
        "vars.CI_SELECTION == 'on'",
        "matrix.shard == 3 && env.CI_SELECTION != 'off'",
    ] {
        let why = selection_gate_violation(refused)
            .unwrap_or_else(|| panic!("`{refused}` reads the switch and must be refused"));
        assert!(why.contains(SELECTION_SWITCH), "-> {why}");
    }
    // An output of the classifier job the switch does not feed.
    for refused in [
        "needs.changes.outputs.packaging == 'true'",
        "needs.changes.outputs.selected == 'true'",
        "matrix.shard == 3 && needs.changes.outputs.touched == 'true'",
    ] {
        let why = selection_gate_violation(refused).unwrap_or_else(|| {
            panic!("`{refused}` reads an ungoverned output and must be refused")
        });
        assert!(
            why.contains("is not a supported selection output"),
            "-> {why}"
        );
    }
}

#[test]
fn the_live_timer_step_reads_a_grounded_timer_output() {
    let texts = workflow_texts();
    let jobs = jobs_of(&texts["ci.yml"]);
    let outputs = declared_selection_outputs(&jobs);
    assert!(outputs.contains(SELECTION_TIMER_OUTPUT));
    let (_, examples) = jobs.iter().find(|(job, _)| job == "examples-part").unwrap();
    assert!(job_needs_of(examples)
        .iter()
        .any(|job| job == SELECTION_JOB));
    let step = step_blocks(examples)
        .into_iter()
        .find(|step| step_name_of(step).as_deref() == Some("Verify the local timer journey"))
        .expect("the Examples matrix must run the live timer");
    let timer_term = format!("needs.{SELECTION_JOB}.outputs.{SELECTION_TIMER_OUTPUT} == 'true'");
    assert_eq!(
        step_if_of(&step).unwrap().as_deref(),
        Some(format!("${{{{ matrix.shard == 0 && {timer_term} }}}}").as_str())
    );
    assert!(
        !step_if_is_pr_blocking_grounded(&timer_term, &outputs, &every_matrix_leg(),),
        "the timer condition must not credit required Cargo coverage"
    );
}

#[test]
fn examples_requires_a_valid_timer_selection() {
    let texts = workflow_texts();
    let jobs = jobs_of(&texts["ci.yml"]);
    let (_, examples) = jobs.iter().find(|(job, _)| job == "examples").unwrap();
    let step = step_blocks(examples)
        .into_iter()
        .find(|step| step_name_of(step).as_deref() == Some("Require every part to succeed"))
        .expect("the required Examples job must check its needs");
    let script = step
        .iter()
        .skip_while(|line| line.trim() != "run: |")
        .skip(1)
        .map(|line| line.trim())
        .collect::<Vec<_>>()
        .join("\n");
    assert!(!script.is_empty());
    for (classifier, timer, parts, passes) in [
        ("success", "true", "success", true),
        ("success", "false", "success", true),
        ("failure", "false", "success", false),
        ("skipped", "", "success", false),
        ("success", "", "success", false),
        ("success", "invalid", "success", false),
        ("success", "true", "failure", false),
    ] {
        let result = std::process::Command::new("bash")
            .args(["-c", &script])
            .env("CLASSIFIER_RESULT", classifier)
            .env("TIMER_SELECTED", timer)
            .env("P0", parts)
            .output()
            .expect("run the Examples verdict");
        assert_eq!(
            result.status.success(),
            passes,
            "classifier={classifier}, timer={timer:?}, examples parts={parts}"
        );
    }
    assert!(job_needs_of(examples)
        .iter()
        .any(|job| job == SELECTION_JOB));
    assert!(examples.contains("CLASSIFIER_RESULT: ${{ needs.changes.result }}"));
    assert!(examples.contains("TIMER_SELECTED: ${{ needs.changes.outputs.timer }}"));
}

/// Every gated step's job carries the skip-branch marker for its package.
#[test]
fn every_gated_step_has_a_selection_marker_in_its_job() {
    let mut complaints: Vec<String> = Vec::new();
    let mut gated_total = 0usize;
    for (file, text) in workflow_texts() {
        for (job, block) in jobs_of(&text) {
            let (gated, marked, mut trouble) = selection_gates_and_markers(&block);
            complaints.append(&mut trouble);
            gated_total += gated.len();
            for package in gated.difference(&marked) {
                complaints.push(format!(
                    "  {file} / {job}: a step is gated on `{package}` and the \
                     job carries no marker step for it. Add a step with \
                     `if: {}` whose script prints \
                     `{}<the selection>)`",
                    selection_marker_condition(package),
                    selection_marker_line(package)
                ));
            }
            for package in marked.difference(&gated) {
                complaints.push(format!(
                    "  {file} / {job}: a marker step names `{package}` and no \
                     step of this job is gated on it; a marker that describes \
                     nothing pre-authorises the next hole"
                ));
            }
        }
    }
    assert!(
        complaints.is_empty(),
        "selection markers do not match the gates:\n{}",
        complaints.join("\n")
    );
    // Non-vacuity. A workflow whose steps are all ungated satisfies this arm
    // and the totality arm without either one looking at anything, so the live
    // population is required to be real.
    assert!(
        gated_total >= 20,
        "only {gated_total} step gate(s) were found across the workflows: the \
         gate reader is broken, or the selection was removed, and this arm and \
         the totality arm below would both be vacuous"
    );
}

/// The marker rule, both sides, on synthetic jobs.
#[test]
fn a_gated_step_without_its_marker_is_a_red_walker() {
    let gate = format!(
        "        if: {}\n",
        SELECTION_PKG_IF_OPEN.to_string() + "alpha" + SELECTION_PKG_IF_CLOSE
    );
    let step = format!("      - name: alpha tests\n{gate}        run: cargo test -p alpha\n");
    let marker = format!(
        "      - name: selection marker, alpha\n        if: {}\n        run: |\n          echo \"{}$SELECTED)\"\n",
        selection_marker_condition("alpha"),
        selection_marker_line("alpha")
    );
    let job = |steps: &str| format!("  j:\n    runs-on: ubuntu-latest\n    steps:\n{steps}");

    let (gated, marked, trouble) = selection_gates_and_markers(&job(&format!("{step}{marker}")));
    assert!(trouble.is_empty(), "-> {trouble:?}");
    assert_eq!(gated, marked, "a gated step WITH its marker is covered");
    assert_eq!(gated, ["alpha".to_string()].into_iter().collect());

    let (gated, marked, trouble) = selection_gates_and_markers(&job(&step));
    assert!(trouble.is_empty(), "-> {trouble:?}");
    assert!(
        marked.is_empty() && gated.len() == 1,
        "a gated step with NO marker leaves its package uncovered: gated \
         {gated:?}, marked {marked:?}"
    );

    // An UNGATED step needs no marker, and produces none.
    let plain = "      - name: alpha tests\n        run: cargo test -p alpha\n";
    let (gated, marked, trouble) = selection_gates_and_markers(&job(plain));
    assert!(trouble.is_empty(), "-> {trouble:?}");
    assert!(gated.is_empty() && marked.is_empty());

    // A marker that prints nothing, and one that prints the wrong line, are
    // both complaints rather than silent passes.
    let silent = format!(
        "      - name: selection marker, alpha\n        if: {}\n        run: true\n",
        selection_marker_condition("alpha")
    );
    let (_, marked, trouble) = selection_gates_and_markers(&job(&format!("{step}{silent}")));
    assert!(marked.is_empty(), "a silent marker covers nothing");
    assert_eq!(trouble.len(), 1, "-> {trouble:?}");
    let wrong = format!(
        "      - name: selection marker, alpha\n        if: {}\n        run: |\n          echo \"selection: something else\"\n",
        selection_marker_condition("alpha")
    );
    let (_, marked, trouble) = selection_gates_and_markers(&job(&format!("{step}{wrong}")));
    assert!(
        marked.is_empty(),
        "a marker printing the wrong line covers nothing"
    );
    assert_eq!(trouble.len(), 1, "-> {trouble:?}");
}

/// The call every dependant of the classifier has to open its job condition
/// with, and the separator that follows it when the job keeps a gate of its
/// own.
const GUARD_CALL: &str = "!cancelled()";
const GUARD_CALL_AND: &str = "!cancelled() && ";
/// The condition that runs a job on every outcome of its dependencies and on a
/// cancelled run, so it gates no event either.
const ALWAYS_CALL: &str = "always()";

/// One condition as a single normalised expression: the `${{ }}` wrapper off,
/// runs of whitespace down to one space.
///
/// A job condition means the same thing spelled `${{ expr }}` on one line and
/// spelled `expr` in a folded block scalar, and `ci.yml` uses both.
fn condition_expression(cond: &str) -> String {
    let trimmed = cond.trim();
    let inner = trimmed
        .strip_prefix("${{")
        .and_then(|rest| rest.strip_suffix("}}"))
        .unwrap_or(trimmed);
    inner.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// On a PR or queue run this exact last conjunct is true regardless of the
/// classifier's output. A different event, job key or condition is not a reuse
/// guard and must still be judged by the normal check.
fn without_queue_reuse<'a>(block: &str, expr: &'a str) -> &'a str {
    let Some(id) = block
        .lines()
        .next()
        .and_then(|line| line.trim().strip_suffix(':'))
    else {
        return expr;
    };
    let suffix = format!(
        " && (github.event_name != 'push' || !contains(needs.changes.outputs.queue_reused, '|{id}|'))"
    );
    expr.strip_suffix(&suffix).unwrap_or(expr)
}

const AGGREGATE_REUSE_ENV: &str =
    "QUEUE_REUSED: ${{ github.event_name == 'push' && needs.changes.outputs.queue_reused || '' }}";

/// Does this job condition keep the job running when a job it `needs:` FAILED?
///
/// Exactly `!cancelled()`, or `!cancelled()` as the FIRST term of an `&&`
/// chain, which is `deb-smoke`'s shape, or exactly `always()`, which also runs
/// the job on a cancelled run and is the aggregator `Lint`'s shape. Nothing
/// else: `success() && !cancelled()` carries the call and still skips on a
/// failed dependency, which is the whole fault.
fn condition_survives_a_failed_dependency(cond: &str) -> bool {
    let expr = condition_expression(cond);
    expr == GUARD_CALL || expr == ALWAYS_CALL || expr.starts_with(GUARD_CALL_AND)
}

/// Every dependant of the classifier that does NOT guard itself against the
/// classifier failing.
///
/// WHY THIS IS THE SEVEREST ARM IN THE FILE. GitHub SKIPS a dependant when its
/// dependency fails, and branch protection counts a SKIPPED required context as
/// SATISFIED: a classifier that failed for any reason, a checkout, a resolve, a
/// typo in the script, would skip four jobs carrying eleven of the twenty
/// required contexts and the pull request would merge with none of them run. A
/// condition opening with `!cancelled()` makes the job run anyway; `pkgs` is
/// then the empty string, `fromJSON('')` is an expression error, the step fails
/// and the job reds.
///
/// THE POPULATION IS EVERY DEPENDANT, not every job with a one-line gate. A job
/// that `needs:` the classifier is skipped by a classifier failure however it
/// consumes the outputs, and `ci.yml` already passes the selection as a plain
/// `env:` value on two steps. The step gates are read too, through
/// [`step_if_of`], so a gate spelled as a folded block scalar counts like any
/// other; a form that reader cannot classify counts as a gate as well, so an
/// unreadable condition makes the job owe the guard instead of escaping it.
///
/// The other direction is checked too: a job that neither needs the classifier
/// nor gates on the selection owes no guard, so the rule cannot be satisfied by
/// pasting `!cancelled()` everywhere.
fn jobs_missing_the_not_cancelled_guard(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    for (job, block) in jobs_of(text) {
        let depends = job_needs_of(&block).iter().any(|n| n == SELECTION_JOB);
        let gates = step_blocks(&block)
            .iter()
            .any(|step| match step_if_of(step) {
                Ok(Some(cond)) => cond.contains(SELECTION_PKG_IF_OPEN),
                Ok(None) => false,
                Err(_) => true,
            });
        if !(depends || gates) {
            continue;
        }
        let guarded = matches!(
            job_if_of(&block),
            Some(Ok(cond)) if condition_survives_a_failed_dependency(&cond)
        );
        if !guarded {
            out.push(job);
        }
    }
    out
}

#[test]
fn every_job_that_gates_a_step_on_the_selection_guards_itself() {
    let mut complaints: Vec<String> = Vec::new();
    let mut guarded = 0usize;
    for (file, text) in workflow_texts() {
        for job in jobs_missing_the_not_cancelled_guard(&text) {
            complaints.push(format!("  {file} / {job}"));
        }
        guarded += jobs_of(&text)
            .iter()
            .filter(|(_, block)| {
                matches!(job_if_of(block), Some(Ok(cond)) if
                    without_queue_reuse(block, &condition_expression(&cond)) == GUARD_CALL
                )
            })
            .count();
    }
    assert!(
        complaints.is_empty(),
        "these jobs depend on the `{SELECTION_JOB}` job, or gate a step on the \
         selection, and their job-level `if:` does not open with \
         `{GUARD_CALL}` (or read exactly `{ALWAYS_CALL}`):\n{}\n\nGitHub skips a dependant of a FAILED job and a \
         skipped required context reads as satisfied, so without the guard a \
         classifier failure is a silent green around every context these jobs \
         report. `{JOB_IF_NOT_CANCELLED}` is the shape a job with no gate of its \
         own carries; a job keeping its own gate spells it \
         `{GUARD_CALL_AND}<the rest>`.",
        complaints.join("\n")
    );
    assert!(
        guarded >= 6,
        "only {guarded} job(s) carry exactly `{JOB_IF_NOT_CANCELLED}`: every job \
         that gates steps on the selection opens its condition with the guard, \
         and so does every dependant reporting a required context other than \
         the `{ALWAYS_CALL}` aggregator, so either the reader is broken or a \
         guard is gone"
    );
    // The population is not empty, so an emptied reader is not a pass. Five
    // jobs of `ci.yml` need the classifier today.
    let dependants: usize = workflow_texts()
        .values()
        .map(|text| {
            jobs_of(text)
                .iter()
                .filter(|(_, block)| job_needs_of(block).iter().any(|n| n == SELECTION_JOB))
                .count()
        })
        .sum();
    assert!(
        dependants >= 5,
        "only {dependants} job(s) name `{SELECTION_JOB}` in `needs:`: the rule \
         above is judging a population the reader is no longer finding"
    );
}

/// The guard rule, both sides, on synthetic jobs.
#[test]
fn a_gating_job_without_the_guard_is_named_and_an_ungated_one_is_not() {
    let gate = format!("{SELECTION_PKG_IF_OPEN}alpha{SELECTION_PKG_IF_CLOSE}");
    let body = format!(
        "    needs: [changes]\n{{guard}}    steps:\n      - name: alpha tests\n        \
         if: {gate}\n        run: cargo test -p alpha\n"
    );
    let job = |guard: &str| format!("  j:\n{}", body.replace("{guard}", guard));

    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&job("")),
        vec!["j".to_string()],
        "a job that gates a step and carries no job-level condition is named"
    );
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&job(&format!("    if: {JOB_IF_NOT_CANCELLED}\n"))),
        Vec::<String>::new(),
        "the guard satisfies the rule"
    );
    // A condition that OPENS with the call keeps the job running when the
    // classifier failed, so it satisfies THIS rule; whether such a job is
    // PR-blocking is the separate question `job_is_gated` decides, pinned by
    // `the_not_cancelled_guard_and_always_are_the_only_job_conditions_that_keep_a_job_pr_blocking`.
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&job(
            "    if: ${{ !cancelled() && github.event_name != 'pull_request' }}\n"
        )),
        Vec::<String>::new(),
        "a condition opening with the call still runs on a failed dependency"
    );
    // Carrying the call somewhere else is not opening with it: `success()` is
    // false the moment the classifier fails, so this job skips exactly when the
    // guard is meant to save it.
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&job("    if: ${{ success() && !cancelled() }}\n")),
        vec!["j".to_string()],
        "the call has to OPEN the condition"
    );
    // And a condition with no such call at all is named.
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&job(
            "    if: ${{ github.event_name != 'pull_request' }}\n"
        )),
        vec!["j".to_string()],
        "an ordinary event test is not the guard"
    );
    // The other side: a job that neither needs the classifier nor gates on the
    // selection owes nothing.
    let ungated = "  j:\n    steps:\n      - name: alpha tests\n        run: cargo test -p alpha\n";
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(ungated),
        Vec::<String>::new(),
        "a job that is no dependant and carries no selection gate owes no guard"
    );
    // A gate spelled inside a COMMENT gates nothing, so it demands no guard.
    let commented = format!(
        "  j:\n    steps:\n      - name: alpha tests\n        # if: {gate}\n        \
         run: cargo test -p alpha\n"
    );
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&commented),
        Vec::<String>::new(),
        "a gate inside a comment gates nothing"
    );

    // A DEPENDANT THAT CARRIES NO GATE AT ALL. `ci.yml` already hands the
    // selection to two steps as a plain `env:` value, and the shard runner
    // intersects it script-side, so a job built that way has no `if:` naming
    // the selection and is skipped by a classifier failure just the same.
    let env_only = format!(
        "  j:\n    needs: [{SELECTION_JOB}]\n    env:\n      CI_SELECTED_PACKAGES: ${{{{ \
         needs.{SELECTION_JOB}.outputs.pkgs }}}}\n    steps:\n      - name: alpha tests\n        \
         run: ./tools/scripts/ci_test_shard.sh alpha\n"
    );
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&env_only),
        vec!["j".to_string()],
        "a dependant consuming the selection through `env:` still owes the guard"
    );

    // A GATE SPELLED AS A FOLDED BLOCK SCALAR. The workflows spell compound
    // conditions this way throughout, and the marker rule beside this one
    // already reads every scalar form; a reader that needs both halves on one
    // line drops the job out of the population.
    let folded = format!(
        "  j:\n    steps:\n      - name: alpha tests\n        if: >-\n          {gate}\n        \
         run: cargo test -p alpha\n"
    );
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&folded),
        vec!["j".to_string()],
        "a gate spelled as a folded block scalar is still a gate"
    );

    // THE PACKAGING JOB'S SHAPE, accepted: it needs the classifier, it keeps a
    // gate of its own, and it opens with the call, so a classifier failure
    // leaves it running with an empty `packaging` and it skips on its own
    // terms rather than on GitHub's.
    let packaging = format!(
        "  deb-smoke:\n    needs: [{SELECTION_JOB}]\n    if: >-\n      !cancelled()\n      \
         && ((github.event_name != 'pull_request' && github.event_name != 'merge_group')\n      \
         || (github.event_name == 'pull_request' && needs.{SELECTION_JOB}.outputs.packaging == \
         'true'))\n    steps:\n      - name: smoke\n        run: ./tools/scripts/build_deb.sh\n"
    );
    assert_eq!(
        jobs_missing_the_not_cancelled_guard(&packaging),
        Vec::<String>::new(),
        "a dependant whose own gate follows the call is guarded"
    );
}

/// The one `runs-on:` value that may read the classifier: macOS where `code` is
/// `true`, Linux on every other value.
///
/// Spelled from [`SELECTION_CODE_IF`], so the runner choice and the step gate
/// compare the same output the same way. The empty string a FAILED classifier
/// leaves behind is not `'true'`, so it picks the Linux side, where every
/// `code` gate is false and a marker's `fromJSON('')` reds the leg.
fn routed_runs_on() -> String {
    format!("${{{{ {SELECTION_CODE_IF} && 'macos-latest' || 'ubuntu-latest' }}}}")
}

/// The `runs-on:` value of one job block, read in every scalar form.
fn job_runs_on_of(block: &str) -> Option<Result<String, String>> {
    let lines: Vec<&str> = block.lines().collect();
    let at = lines.iter().position(|l| l.starts_with("    runs-on:"))?;
    let rest = &lines[at]["    runs-on:".len()..];
    Some(read_scalar_value(
        "runs-on",
        rest,
        &lines,
        at,
        JOB_KEY_INDENT.len(),
    ))
}

/// Is this step condition false whenever the classifier selected no package?
///
/// Yes for an `&&` chain with no top-level `||` and one top-level term that is
/// the `code` gate or a per-package gate: the classifier reports `pkgs=[]`
/// whenever it reports `code=false`, so either term is false there and so is
/// the chain. A status call beside it (`always()`, `failure()`) does not change
/// that. A top-level `||` answers no, and so does a parenthesised disjunction
/// holding the gate: either one can run the step on a change that reaches no
/// package.
fn condition_skips_an_empty_selection(cond: &str) -> bool {
    let expr = condition_expression(cond);
    if split_top_level(&expr, "||").len() != 1 {
        return false;
    }
    split_top_level(&expr, "&&").iter().any(|term| {
        let term = strip_outer_parens(term);
        term == SELECTION_CODE_IF || selection_condition_package(term).is_some()
    })
}

/// Is this step condition exactly a selection marker's, the negated
/// per-package gate and nothing else?
fn is_selection_marker_condition(cond: &str) -> bool {
    marked_candidates(cond)
        .iter()
        .any(|package| cond.trim() == selection_marker_condition(package))
}

/// Does this marker step do nothing but print, so that running it on the Linux
/// leg of a code-free change runs nothing written for another runner?
///
/// No `uses:`, and a `run:` script of exactly one `echo` command once a block
/// scalar header is set aside: no command separator, pipe or substitution on
/// that line. The marker rule elsewhere holds the line to its `selection:`
/// text; this holds the step to that one command.
fn marker_step_only_prints(step: &[&str]) -> bool {
    if step_carries_key(step, "uses:") {
        return false;
    }
    let script = run_script_of(step).unwrap_or_default();
    let lines: Vec<&str> = script
        .lines()
        .map(str::trim)
        .filter(|line| !matches!(*line, "" | "|" | "|-" | "|+" | ">" | ">-" | ">+"))
        .collect();
    lines.len() == 1
        && lines[0].starts_with("echo ")
        && !lines[0].contains([';', '&', '|', '`'])
        && !lines[0].contains("$(")
}

/// Every complaint about a job of `text` whose `runs-on:` reads another job's
/// output, and how many such jobs `text` carries.
///
/// Such a job lands on Linux for a change that reaches no package, so a step
/// left ungated there runs a step written for macOS on the wrong runner, or a
/// test against a build that never ran. The first step may check the classifier
/// result using the same shell builtin on either runner. Without that check, a leg
/// is red only where some condition reaches `fromJSON('')`: a marker reaches
/// it on every leg, and without one a leg whose per-package gates all sit
/// behind another leg's selector skips every step and reports green.
fn routed_job_complaints(text: &str) -> (usize, Vec<String>) {
    let jobs = jobs_of(text);
    let declared = declared_selection_outputs(&jobs);
    let mut routed = 0usize;
    let mut out = Vec::new();
    for (job, block) in &jobs {
        let runs_on = match job_runs_on_of(block) {
            None => continue,
            Some(Ok(value)) => value,
            Some(Err(why)) => {
                out.push(format!("{job}: {why}"));
                continue;
            }
        };
        if !runs_on.contains("needs.") {
            continue;
        }
        routed += 1;
        if runs_on.trim() != routed_runs_on() {
            out.push(format!(
                "{job}: `runs-on: {runs_on}` reads another job's output, and the \
                 one form this walk reads is `{}`",
                routed_runs_on()
            ));
        }
        let needs_classifier = job_needs_of(block).iter().any(|n| n == SELECTION_JOB);
        for output in [SELECTION_CODE_OUTPUT, SELECTION_PKGS_OUTPUT] {
            if !(needs_classifier && declared.contains(output)) {
                out.push(format!(
                    "{job}: routes its runner on the classifier and cannot read \
                     `needs.{SELECTION_JOB}.outputs.{output}`: it does not need \
                     `{SELECTION_JOB}`, or that job does not produce it"
                ));
            }
        }
        let mut markers = 0usize;
        for (index, step) in step_blocks(block).into_iter().enumerate() {
            let name = step_name_of(&step)
                .or_else(|| step.first().map(|line| line.trim().to_string()))
                .unwrap_or_default();
            match step_if_of(&step) {
                Ok(None)
                    if index == 0
                        && !step_carries_key(&step, "uses:")
                        && run_script_of(&step).as_deref().map(str::trim)
                            == Some(r#"test "${{ needs.changes.result }}" = success"#) => {}
                Ok(Some(cond)) if is_selection_marker_condition(&cond) => {
                    if marker_step_only_prints(&step) {
                        markers += 1;
                    } else {
                        out.push(format!(
                            "{job} / `{name}`: a selection marker runs on the Linux \
                             leg of a change that reaches no package, so it may do \
                             nothing but print its one `echo` line"
                        ));
                    }
                }
                Ok(Some(cond)) if condition_skips_an_empty_selection(&cond) => {}
                Ok(Some(cond)) => out.push(format!(
                    "{job} / `{name}`: `if: {cond}` can run the step on the Linux \
                     leg of a change that reaches no package; carry \
                     `{SELECTION_CODE_IF}` as a top-level `&&` term"
                )),
                Ok(None) => out.push(format!(
                    "{job} / `{name}`: carries no `if:`, so it runs on the Linux \
                     leg of a change that reaches no package"
                )),
                Err(why) => out.push(format!("{job} / `{name}`: {why}")),
            }
        }
        if markers == 0 {
            out.push(format!(
                "{job}: carries no selection marker, so when the classifier \
                 FAILED a leg whose per-package gates sit behind another leg's \
                 selector reaches no `fromJSON('')` and reports green"
            ));
        }
    }
    (routed, out)
}

/// The live workflows: every job routed on the classifier holds the rule.
#[test]
fn a_job_routed_on_the_code_class_gates_every_step_and_keeps_a_marker() {
    let mut complaints = Vec::new();
    let mut routed = 0usize;
    for (file, text) in workflow_texts() {
        let (jobs, found) = routed_job_complaints(&text);
        routed += jobs;
        complaints.extend(found.into_iter().map(|c| format!("  {file} / {c}")));
    }
    assert!(
        complaints.is_empty(),
        "a job whose runner follows the classifier breaks the routing rule:\n{}",
        complaints.join("\n")
    );
    // The rule is satisfied by finding nothing, so the population is floored:
    // `test-macos` routes on `code`.
    assert!(
        routed >= 1,
        "no job's `runs-on:` reads the classifier, so the routing rule judged \
         nothing; `test-macos` should carry `{}`",
        routed_runs_on()
    );
}

/// The routing rule, both sides, on synthetic workflows.
#[test]
fn a_routed_job_is_named_for_an_ungated_step_a_missing_marker_or_another_route() {
    let route = "${{ needs.changes.outputs.code == 'true' && 'macos-latest' || 'ubuntu-latest' }}";
    let classifier = "on:\n  pull_request:\njobs:\n  changes:\n    runs-on: ubuntu-latest\n    \
                      outputs:\n      code: ${{ steps.c.outputs.code }}\n      \
                      pkgs: ${{ steps.c.outputs.pkgs }}\n    steps:\n      - id: c\n        \
                      run: |\n          echo \"code=true\" >> \"$GITHUB_OUTPUT\"\n          \
                      echo \"pkgs=[]\" >> \"$GITHUB_OUTPUT\"\n";
    let marker = "      - name: selection marker, beta\n        \
                  if: ${{ !contains(fromJSON(needs.changes.outputs.pkgs), 'beta') }}\n        \
                  run: echo \"selection: skipped beta (selected: x)\"\n";
    let clean_steps = "      - uses: actions/checkout@v4\n        \
                       if: needs.changes.outputs.code == 'true'\n      \
                       - name: alpha tests\n        \
                       if: matrix.shard == 0 && needs.changes.outputs.code == 'true'\n        \
                       run: cargo test -p alpha\n      \
                       - name: beta tests\n        \
                       if: contains(fromJSON(needs.changes.outputs.pkgs), 'beta')\n        \
                       run: cargo test -p beta\n      \
                       - name: save\n        if: >-\n          matrix.shard == 0\n          \
                       && (env.A == 'all' || contains(env.A, 'x'))\n          \
                       && needs.changes.outputs.code == 'true'\n        run: true\n      \
                       - name: upload\n        \
                       if: always() && needs.changes.outputs.code == 'true'\n        run: true\n";
    let workflow = |needs: &str, runs_on: &str, steps: &str| {
        format!(
            "{classifier}  j:\n{needs}    if: ${{{{ !cancelled() }}}}\n    runs-on: {runs_on}\n    \
             strategy:\n      matrix:\n        shard: [0, 1]\n    steps:\n{steps}"
        )
    };
    let needs = "    needs: [changes]\n";
    let with_step = |extra: &str| workflow(needs, route, &format!("{clean_steps}{extra}{marker}"));

    let guard = "      - name: Require changed-path classification\n        \
                 run: test \"${{ needs.changes.result }}\" = success\n";
    let (routed, found) = routed_job_complaints(&workflow(
        needs,
        route,
        &format!("{guard}{clean_steps}{marker}"),
    ));
    assert_eq!(routed, 1, "the routed job is judged");
    assert_eq!(
        found,
        Vec::<String>::new(),
        "a fully gated routed job passes"
    );

    // A job that does not route is not judged, whatever its steps carry.
    let stray = "      - name: stray\n        run: true\n";
    let (routed, found) = routed_job_complaints(&workflow(
        needs,
        "macos-latest",
        &format!("{clean_steps}{stray}"),
    ));
    assert_eq!(
        (routed, found.len()),
        (0, 0),
        "a fixed runner owes nothing: {found:?}"
    );

    // Every step shape that can run on the Linux leg of a code-free change.
    for (label, extra) in [
        ("no condition", stray.to_string()),
        ("a late classifier check", guard.replace("Require changed-path classification", "stray")),
        ("a status call alone", "      - name: stray\n        if: ${{ always() }}\n        run: true\n".to_string()),
        (
            "the gate behind a top-level `||`",
            "      - name: stray\n        \
             if: matrix.shard == 0 || needs.changes.outputs.code == 'true'\n        run: true\n"
                .to_string(),
        ),
        (
            "a near miss of the gate",
            "      - name: stray\n        if: needs.changes.outputs.code != 'false'\n        run: true\n"
                .to_string(),
        ),
        (
            "the gate inside a parenthesised disjunction",
            "      - name: stray\n        \
             if: (needs.changes.outputs.code == 'true' || github.event_name == 'push')\n        \
             run: true\n"
                .to_string(),
        ),
        (
            "a leg selector alone",
            "      - name: stray\n        if: matrix.shard == 1\n        run: true\n".to_string(),
        ),
        (
            "the gate ahead of a top-level `||`",
            "      - name: stray\n        \
             if: needs.changes.outputs.code == 'true' && matrix.shard == 0 || github.event_name == 'push'\n        \
             run: true\n"
                .to_string(),
        ),
        (
            "a marker that also builds",
            "      - name: stray\n        \
             if: ${{ !contains(fromJSON(needs.changes.outputs.pkgs), 'gamma') }}\n        \
             run: |\n          echo \"selection: skipped gamma (selected: x)\"\n          \
             cargo build --workspace\n"
                .to_string(),
        ),
        (
            "a marker that is an action",
            "      - name: stray\n        \
             if: ${{ !contains(fromJSON(needs.changes.outputs.pkgs), 'gamma') }}\n        \
             uses: actions/checkout@v4\n"
                .to_string(),
        ),
        (
            "a marker whose one line chains another command",
            "      - name: stray\n        \
             if: ${{ !contains(fromJSON(needs.changes.outputs.pkgs), 'gamma') }}\n        \
             run: echo \"selection: skipped gamma (selected: x)\"; cargo build --workspace\n"
                .to_string(),
        ),
        (
            "an unreadable condition",
            "      - name: stray\n        if: ''\n        run: true\n".to_string(),
        ),
    ] {
        let (routed, found) = routed_job_complaints(&with_step(&extra));
        assert_eq!(routed, 1, "{label}: the routed job is judged");
        assert_eq!(found.len(), 1, "{label}: exactly the stray step is named: {found:?}");
        assert!(found[0].contains("`stray`"), "{label}: the complaint names the step: {found:?}");
    }

    // No marker. This fixture's own `beta` gate carries no leg selector, so it
    // would still red every leg; the rule asks for a marker regardless, because
    // the next gate added behind a leg selector would leave the other legs
    // with no `fromJSON('')` to reach.
    let (_, found) = routed_job_complaints(&workflow(needs, route, clean_steps));
    assert_eq!(
        found.len(),
        1,
        "a routed job without a marker is named: {found:?}"
    );
    assert!(found[0].contains("no selection marker"), "{found:?}");

    // Another spelling over the same output. This one routes every value the
    // same way, and it is still refused: the walk reads one spelling, so a
    // route it has not been taught fails here rather than passing unread.
    let inverted =
        "${{ needs.changes.outputs.code != 'true' && 'ubuntu-latest' || 'macos-latest' }}";
    let (routed, found) = routed_job_complaints(&workflow(
        needs,
        inverted,
        &format!("{clean_steps}{marker}"),
    ));
    assert_eq!(routed, 1, "an inverted route is still a route");
    assert_eq!(found.len(), 1, "the inverted route is named: {found:?}");
    assert!(found[0].contains("the one form"), "{found:?}");

    // A route on outputs the job cannot read: no `needs:` on the classifier.
    let (_, found) = routed_job_complaints(&workflow("", route, &format!("{clean_steps}{marker}")));
    assert_eq!(
        found.len(),
        2,
        "both unreadable outputs are named: {found:?}"
    );
    assert!(found.iter().all(|c| c.contains("cannot read")), "{found:?}");

    // A `runs-on:` the scalar reader cannot read is named, never skipped as a
    // job that does not route.
    let (routed, found) =
        routed_job_complaints(&workflow(needs, "''", &format!("{clean_steps}{marker}")));
    assert_eq!(routed, 0, "an unread runner is not counted as a route");
    assert_eq!(found.len(), 1, "the unreadable runner is named: {found:?}");
    assert!(found[0].contains("runs-on"), "{found:?}");
}

/// The classifier reports `pkgs=[]` beside `code=false`, which is what lets a
/// per-package gate stand in for the `code` gate in a routed job.
///
/// Run on the code-free changes the routing exists for, written out by hand: a
/// root markdown file no doc-pin marker names, a guide under `.github/`, and
/// the empty change. Each one stays below the selector, so no cargo resolve is
/// involved.
#[test]
fn a_code_free_change_selects_no_package() {
    let script = repo_root().join("tools/scripts/ci_changed_paths.sh");
    for paths in ["AGENTS.md\n", ".github/CONTRIBUTING.md\n", ""] {
        let mut child = std::process::Command::new(&script)
            .current_dir(repo_root())
            .env("GITHUB_EVENT_NAME", "pull_request")
            .env("CI_SELECTION", "on")
            .stdin(std::process::Stdio::piped())
            .stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::piped())
            .spawn()
            .expect("running tools/scripts/ci_changed_paths.sh");
        {
            use std::io::Write;
            child
                .stdin
                .take()
                .expect("the classifier's stdin is piped")
                .write_all(paths.as_bytes())
                .expect("writing the changed paths");
        }
        let out = child.wait_with_output().expect("the classifier exits");
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            out.status.success(),
            "the classifier failed on {paths:?}:\n{stdout}\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let lines: Vec<&str> = stdout.lines().collect();
        assert!(
            lines.contains(&"code=false") && lines.contains(&"pkgs=[]"),
            "{paths:?} reaches no package, so the classifier must report `code=false` \
             beside `pkgs=[]`; it reported:\n{stdout}"
        );
    }
}

/// A job carrying exactly `!cancelled()` or `always()` still credits its
/// packages, and so does a job that needs it; one carrying any other job-level
/// condition still does not.
#[test]
fn the_not_cancelled_guard_and_always_are_the_only_job_conditions_that_keep_a_job_pr_blocking() {
    let body = "    steps:\n      - name: alpha tests\n        run: cargo test -p alpha\n";
    let with = format!("  j:\n    if: {JOB_IF_NOT_CANCELLED}\n{body}");
    let without = format!("  j:\n{body}");
    let always = format!("  j:\n    if: ${{{{ {ALWAYS_CALL} }}}}\n{body}");
    let after_always = format!(
        "  agg:\n    if: ${{{{ {ALWAYS_CALL} }}}}\n    steps:\n      - run: true\n  \
         j:\n    needs: [agg]\n{body}"
    );
    let other = format!("  j:\n    if: github.event_name == 'push'\n{body}");

    for (name, text) in [
        ("guarded", &with),
        ("ungated", &without),
        ("always", &always),
        ("needs-an-always", &after_always),
    ] {
        assert!(
            pr_blocking_jobs(text).contains("cargo test -p alpha"),
            "the {name} job must stay in the PR-blocking view"
        );
    }
    assert!(
        !pr_blocking_jobs(&other).contains("cargo test -p alpha"),
        "a job behind an ordinary event test is still dropped"
    );
}

/// The name of the Lint step that must run the shard check, and the invocation
/// it must carry.
///
/// Spelled whole, because a renamed step is a step nobody can find in a log and
/// a step with a different argument is a different check: `--check` with no
/// argument is the SHIPPED configuration (the script's own defaults), and
/// `--check cerulion_core 3` proves a partition the workflow does not run.
const SHARD_CHECK_STEP: &str = "Shard partition and selection check";
const SHARD_CHECK_RUN: &str = "./tools/scripts/ci_test_shard.sh --check";

/// The workflow and the job the step belongs to.
///
/// A step of the right name running the right script proves nothing about WHEN
/// it runs. Five jobs of `ci.yml` sit behind `github.event_name != 'pull_request'
/// && github.event_name != 'merge_group'` under a cost policy, and the other
/// workflows run on their own events, so the same step moved into one of those
/// keeps its name and its script and stops running on a pull request, which is
/// the one property the step exists for.
const SHARD_CHECK_WORKFLOW: &str = "ci.yml";
const SHARD_CHECK_JOB: &str = "lint-gates";

/// Is this run script the shipped invocation, WHOLE?
///
/// Equality, never `contains`. `./tools/scripts/ci_test_shard.sh --check
/// cerulion_core 2` and `./tools/scripts/ci_test_shard.sh --check || true` both
/// carry the bare form as a prefix: the first proves a two-shard partition the
/// workflow does not run, and the second reports success whatever the check
/// says. The reader's own both-sides test compares for equality already.
fn is_the_shard_check_run(script: &str) -> bool {
    script.trim() == SHARD_CHECK_RUN
}

/// Where a workflow runs the shard check, and what it runs there.
struct ShardCheckStep {
    /// The id of the job holding the step.
    job: String,
    /// The step's `run:` script, joined.
    script: String,
    /// The step's own `if:`, read in every scalar form. `Ok(None)` is a step
    /// with no condition of its own, which is the only shape the rule accepts:
    /// a step gated on an event runs nowhere else while its job still reports.
    condition: Result<Option<String>, String>,
}

/// Does any step of this workflow run the shard check under its own name?
fn shard_check_step_of(text: &str) -> Option<ShardCheckStep> {
    for (job, block) in jobs_of(text) {
        for step in step_blocks(&block) {
            if step_name_of(&step).as_deref() != Some(SHARD_CHECK_STEP) {
                continue;
            }
            return Some(ShardCheckStep {
                job,
                script: run_script_of(&step).unwrap_or_default(),
                condition: step_if_of(&step),
            });
        }
    }
    None
}

/// Everything wrong with the way one workflow runs the shard check, as the
/// lines a failure prints. EMPTY is the shipped shape.
///
/// The rule is a function so the synthetic rows below judge the same thing the
/// real workflow is judged on.
fn shard_check_complaints(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let Some(found) = shard_check_step_of(text) else {
        out.push(format!("no job carries a step named `{SHARD_CHECK_STEP}`"));
        return out;
    };
    if found.job != SHARD_CHECK_JOB {
        out.push(format!(
            "the step sits in the `{}` job, and the rule names `{SHARD_CHECK_JOB}`",
            found.job
        ));
    }
    if !is_the_shard_check_run(&found.script) {
        out.push(format!(
            "the step runs `{}`, and the rule names `{SHARD_CHECK_RUN}`",
            found.script.trim()
        ));
    }
    match &found.condition {
        Ok(None) => {}
        Ok(Some(cond)) => out.push(format!(
            "the step carries its own condition `{cond}`, so it runs on fewer \
             events than the job that holds it"
        )),
        Err(why) => out.push(format!(
            "the step carries a condition this walk cannot read: {why}"
        )),
    }
    if !jobs_of(&pr_blocking_jobs(text))
        .iter()
        .any(|(job, _)| *job == found.job)
    {
        out.push(format!(
            "the `{}` job is not pull-request blocking, so the check does not \
             run on a pull request",
            found.job
        ));
    }
    out
}

/// The same rule over a WHOLE workflow tree, keyed by file name.
///
/// THE CHOICE OF FILE IS PART OF THE RULE, so it lives here and not in a test
/// body. Reading every workflow and taking the first hit passes on the shipped
/// tree for an accident: `ci.yml` is the only file carrying the step today, so
/// a walk over all of them lands on the same text and nothing reds. This reads
/// `{SHARD_CHECK_WORKFLOW}` and no other file, and a tree without it is itself
/// a complaint rather than a silent pass.
fn shard_check_complaints_in(texts: &BTreeMap<String, String>) -> Vec<String> {
    let Some(text) = texts.get(SHARD_CHECK_WORKFLOW) else {
        return vec![format!(
            "the workflow walk found no `{SHARD_CHECK_WORKFLOW}`, which is the \
             one file this rule reads"
        )];
    };
    shard_check_complaints(text)
        .into_iter()
        .map(|why| format!("`{SHARD_CHECK_WORKFLOW}`: {why}"))
        .collect()
}

/// The shard check runs on every pull request, in the `lint-gates` job of
/// `ci.yml` (a part of the required `Lint`), under a named step, with the
/// invocation the script documents.
///
/// WHY A TEST HOLDS A WORKFLOW STEP. `ci_test_shard.sh --check` carries the
/// proof that the partition is total and disjoint AND the hand table its
/// selection reader is held to. Nothing in the workflow ran it: the only
/// caller was `the_ci_test_shard_partition_is_total_and_disjoint` in this
/// file, which runs under `cargo test -p cerulion_cli_engine`. That is a gate
/// whose CI invocation is one selection away from disappearing, and a gate
/// nothing invokes is inert.
///
/// WHY THE PLACE IS PART OF THE RULE. The name and the script say what runs,
/// never when. [`shard_check_complaints_in`] reads `ci.yml` and no other file,
/// the job id is pinned, the job has to survive the pull-request view, and the
/// step may carry no condition of its own: each of those is a way the step
/// keeps its name and stops running where it matters.
#[test]
fn the_shard_check_runs_in_a_named_lint_step() {
    let complaints = shard_check_complaints_in(&workflow_texts());
    assert!(
        complaints.is_empty(),
        "the workflow tree does not run `{SHARD_CHECK_RUN}` the way the rule \
         names: {}. That invocation proves the shard partition is total and \
         disjoint and holds the selection reader to its hand table, and it has \
         to run on a pull request that never runs `cerulion_cli_engine`.",
        complaints.join("; ")
    );
}

/// The rule reads `ci.yml`, both sides, on synthetic workflow trees.
#[test]
fn the_shard_check_rule_reads_the_main_workflow_and_no_other() {
    let carrying = format!(
        "jobs:\n  {SHARD_CHECK_JOB}:\n    steps:\n      - name: {SHARD_CHECK_STEP}\n        \
         run: {SHARD_CHECK_RUN}\n"
    );
    let bare = "jobs:\n  build:\n    steps:\n      - name: build\n        run: cargo build\n";
    let tree = |ci: Option<&str>, release: &str| {
        let mut out = BTreeMap::new();
        if let Some(ci) = ci {
            out.insert(SHARD_CHECK_WORKFLOW.to_string(), ci.to_string());
        }
        out.insert("release.yml".to_string(), release.to_string());
        out
    };

    // (a) THE STEP IN ANOTHER WORKFLOW COVERS NOTHING. `release.yml` carries
    //     it in a job named like the shard-check job, with the shipped shape, so a rule that
    //     searched every file would read it and pass; the file this rule reads
    //     carries no such step, and that is what is said.
    let elsewhere = tree(Some(bare), &carrying);
    let complaints = shard_check_complaints_in(&elsewhere);
    assert!(
        complaints
            .iter()
            .any(|why| why.contains(SHARD_CHECK_WORKFLOW) && why.contains("no job carries a step")),
        "the step living only in another workflow is named against \
         `{SHARD_CHECK_WORKFLOW}`: {complaints:?}"
    );

    // (b) The same step in the same shape under `ci.yml` is clean, so the row
    //     above is not satisfied by a rule that complains about everything.
    assert!(
        shard_check_complaints_in(&tree(Some(&carrying), bare)).is_empty(),
        "the shipped shape under `{SHARD_CHECK_WORKFLOW}` draws no complaint: {:?}",
        shard_check_complaints_in(&tree(Some(&carrying), bare))
    );

    // (c) And a tree with no `ci.yml` at all is a complaint, never an empty
    //     verdict: a walk that stopped finding the file would otherwise report
    //     a pass.
    let missing = tree(None, &carrying);
    assert!(
        !shard_check_complaints_in(&missing).is_empty(),
        "a tree carrying no `{SHARD_CHECK_WORKFLOW}` is a complaint"
    );
}

/// The reader, both sides, on synthetic workflows.
#[test]
fn a_renamed_or_rewritten_shard_check_step_is_not_found() {
    let job = |name: &str, run: &str| {
        format!("  lint:\n    steps:\n      - name: {name}\n        run: {run}\n")
    };
    assert_eq!(
        shard_check_step_of(&job(SHARD_CHECK_STEP, SHARD_CHECK_RUN))
            .map(|found| found.script.trim().to_string())
            .as_deref(),
        Some(SHARD_CHECK_RUN),
        "the named step running the documented invocation is found"
    );
    assert!(
        shard_check_step_of(&job("Shard check", SHARD_CHECK_RUN)).is_none(),
        "a renamed step is not found"
    );
    let wrong = job(
        SHARD_CHECK_STEP,
        "./tools/scripts/ci_test_shard.sh --list cerulion_core 0 4",
    );
    assert!(
        !shard_check_step_of(&wrong)
            .expect("the step is named")
            .script
            .contains(SHARD_CHECK_RUN),
        "a step of the right name running something else does not satisfy the rule"
    );
    // THE SAME PREDICATE THE ARM ABOVE USES, on the two shapes its message
    // names. Both carry the bare invocation as a prefix, so a `contains`
    // reading accepts them: the first runs a two-shard partition the workflow
    // does not run, and the second passes the step whatever the check reports.
    for run in [
        "./tools/scripts/ci_test_shard.sh --check cerulion_core 2",
        "./tools/scripts/ci_test_shard.sh --check || true",
    ] {
        let script = shard_check_step_of(&job(SHARD_CHECK_STEP, run))
            .expect("the step is named")
            .script;
        assert!(
            script.contains(SHARD_CHECK_RUN),
            "`{run}` carries the bare invocation, so this row says something about \
             the predicate and not about the reader; it read back `{}`",
            script.trim()
        );
        assert!(
            !is_the_shard_check_run(&script),
            "`{run}` is not the shipped invocation, and the rule rejects it"
        );
    }
    let bare = shard_check_step_of(&job(SHARD_CHECK_STEP, SHARD_CHECK_RUN))
        .expect("the step is named")
        .script;
    assert!(
        is_the_shard_check_run(&bare),
        "the bare invocation IS the shipped one, so the rule is not satisfied by \
         rejecting everything"
    );
}

/// WHERE the shard check runs, both sides, on synthetic workflows.
#[test]
fn a_shard_check_step_outside_a_blocking_lint_job_is_named() {
    let shipped = format!(
        "jobs:\n  {SHARD_CHECK_JOB}:\n    steps:\n      - name: {SHARD_CHECK_STEP}\n        \
         run: {SHARD_CHECK_RUN}\n"
    );
    assert!(
        shard_check_complaints(&shipped).is_empty(),
        "the shipped shape draws no complaint: {:?}",
        shard_check_complaints(&shipped)
    );

    // The cost-policy move: the same step, same name, same invocation, in a
    // job that skips on a pull request. It is the wrong job AND the job is not
    // pull-request blocking, and both are said.
    let moved = format!(
        "jobs:\n  miri:\n    if: github.event_name != 'pull_request'\n    steps:\n      \
         - name: {SHARD_CHECK_STEP}\n        run: {SHARD_CHECK_RUN}\n"
    );
    let complaints = shard_check_complaints(&moved);
    assert!(
        complaints.iter().any(|c| c.contains("`miri` job")),
        "a step in another job is named by its job: {complaints:?}"
    );
    assert!(
        complaints
            .iter()
            .any(|c| c.contains("pull-request blocking")),
        "a step in a job that skips on a pull request is named for that: \
         {complaints:?}"
    );

    // The job id alone is not the rule: the shard-check job behind an event test is still a
    // job the check does not run in on a pull request.
    let gated = format!(
        "jobs:\n  {SHARD_CHECK_JOB}:\n    if: github.event_name != 'pull_request'\n    \
         steps:\n      - name: {SHARD_CHECK_STEP}\n        run: {SHARD_CHECK_RUN}\n"
    );
    let complaints = shard_check_complaints(&gated);
    assert!(
        complaints
            .iter()
            .any(|c| c.contains("pull-request blocking")),
        "the right job behind an event test is still named: {complaints:?}"
    );
    assert!(
        !complaints
            .iter()
            .any(|c| c.contains("job, and the rule names")),
        "and it is not named for sitting in the wrong job: {complaints:?}"
    );

    // A step-level condition is the third way the step keeps its name and
    // stops running: the job reports, the step does not.
    let conditioned = format!(
        "jobs:\n  {SHARD_CHECK_JOB}:\n    steps:\n      - name: {SHARD_CHECK_STEP}\n        \
         if: github.event_name == 'push'\n        run: {SHARD_CHECK_RUN}\n"
    );
    let complaints = shard_check_complaints(&conditioned);
    assert!(
        complaints.iter().any(|c| c.contains("its own condition")),
        "a step with a condition of its own is named: {complaints:?}"
    );
}

// ---------------------------------------------------------------------------
// A REQUIRED CONTEXT NEVER SKIPS: NOT ON A TRIGGERED EVENT, NOT AT STEP LEVEL,
// NOT ON A FAILED DEPENDENCY
// ---------------------------------------------------------------------------

/// The committed export of the contexts `main` requires, one name per line.
///
/// WHY A REQUIRED NAME IS DIFFERENT FROM EVERY OTHER JOB NAME. GitHub counts a
/// SKIPPED required context as satisfied. A job whose `if:` is false on an
/// event its workflow triggers on still creates a check run under its name on
/// that event, with conclusion skipped, and that run is the NEWEST one for the
/// name on the head: the context then reads as satisfied by a run that scanned
/// nothing. A comment event on a pull request is the cheapest way to produce
/// one, a dependency that went red is the other, and a job that runs while
/// every scanning step inside it skips is the third.
///
/// The file mirrors the merge queue ruleset on `main`, and its own header
/// carries the command that regenerates it. Comparing this file against the
/// ruleset on GitHub happens outside this test, before a pull request enters
/// the merge queue; this walk reads the file and holds the workflows to it.
const REQUIRED_CONTEXTS_FILE: &str = "tools/ci/required_contexts.txt";

/// How many names that export carries.
const REQUIRED_CONTEXT_COUNT: usize = 23;

/// The events a workflow that produces a required check name may trigger on.
///
/// Every run of such a workflow writes a check run under that name, and branch
/// protection reads the newest one, so an event whose run scans less than the
/// pull request run does would report green over less. These four are the
/// events whose runs are held to the same strength.
const ALLOWED_REQUIRED_TRIGGERS: &[&str] =
    &["merge_group", "pull_request", "push", "workflow_dispatch"];

/// The two events every workflow producing a required name has to trigger on:
/// the pull request that proposes a change and the queue batch that lands it.
const MANDATORY_REQUIRED_TRIGGERS: &[&str] = &["merge_group", "pull_request"];

/// The expression that reads the event a workflow run was started by.
const EVENT_NAME_READ: &str = "github.event_name";

/// The names in [`REQUIRED_CONTEXTS_FILE`], blank and `#` rows skipped.
///
/// A row that is not a bare name PANICS: a row with surrounding whitespace is a
/// name no job can ever match, and a name nothing matches judges no job.
fn required_contexts() -> Vec<String> {
    let path = repo_root().join(REQUIRED_CONTEXTS_FILE);
    let raw = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
    required_contexts_of(&path.display().to_string(), &raw)
}

/// The rows of one export text, refusing a row that is not a bare name and a
/// name that appears twice.
///
/// A duplicate keeps the row count the exact-count gate reads while standing for
/// one context only, so one required name judges no job.
fn required_contexts_of(where_from: &str, raw: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut seen: BTreeSet<&str> = BTreeSet::new();
    for (n, line) in raw.lines().enumerate() {
        if line.trim().is_empty() || line.starts_with('#') {
            continue;
        }
        assert_eq!(
            line,
            line.trim(),
            "{where_from}:{}: a row that is not a bare context name",
            n + 1
        );
        assert!(
            seen.insert(line),
            "{where_from} names `{line}` twice, at row {}",
            n + 1
        );
        out.push(line.to_string());
    }
    out
}

/// The `name:` of one job block, read in every scalar form.
///
/// The same shape as [`job_if_of`], and for the same reason: a name this walk
/// cannot read is a name it cannot pair with a required context, so the form is
/// an `Err` the caller turns into a failure rather than into no name at all.
fn job_name_of(block: &str) -> Option<Result<String, String>> {
    let lines: Vec<&str> = block.lines().collect();
    let at = lines.iter().position(|l| l.starts_with("    name:"))?;
    let rest = &lines[at]["    name:".len()..];
    Some(read_scalar_value(
        "name",
        rest,
        &lines,
        at,
        JOB_KEY_INDENT.len(),
    ))
}

/// The name GitHub reports a job under: its `name:`, or its key when it has
/// none.
fn job_reported_name(job: &str, block: &str) -> String {
    match job_name_of(block) {
        None => job.to_string(),
        Some(Ok(name)) => name,
        Some(Err(why)) => panic!(
            "{job}: {why}\n\nA job NAME is the context branch protection \
             requires, so a name this walk cannot read is not one it may skip \
             past."
        ),
    }
}

/// Every event name in a workflow's `on:` block.
///
/// The mapping form is what the tree spells, and the sequence and inline forms
/// are read too so a rewrite into one of them is not a silently empty trigger
/// set. An `on:` this reader cannot classify PANICS, and so does an empty
/// result: the trigger set decides which jobs may carry a condition, so a
/// reader that stopped reading must not read as a workflow that runs on
/// nothing.
fn workflow_trigger_events(file: &str, text: &str) -> BTreeSet<String> {
    let mut events: BTreeSet<String> = BTreeSet::new();
    let mut in_on = false;
    for line in text.lines() {
        if !in_on {
            let Some(rest) = line.strip_prefix("on:") else {
                continue;
            };
            in_on = true;
            // `on: push` and `on: [push, pull_request]` both sit on this line.
            let head = rest.trim().trim_start_matches('[').trim_end_matches(']');
            for name in head.split(',') {
                let name = name.trim().trim_matches('\'').trim_matches('"');
                if !name.is_empty() {
                    events.insert(name.to_string());
                }
            }
            continue;
        }
        if line.trim().is_empty() {
            continue;
        }
        // A new top-level key ends the `on:` block.
        if !line.starts_with(' ') {
            break;
        }
        // The event names sit one level in; `types:` and the rest sit deeper.
        if indent_of(line) != 2 {
            continue;
        }
        let trimmed = line.trim_start();
        let item = trimmed.strip_prefix("- ").unwrap_or(trimmed);
        let name = item.split(':').next().unwrap_or("").trim();
        assert!(
            is_event_name(name),
            "{file}: `{trimmed}` is not an event name this walk can read, and the \
             trigger set decides which jobs may skip, so it refuses to guess"
        );
        events.insert(name.to_string());
    }
    assert!(
        !events.is_empty(),
        "{file}: no trigger was read out of its `on:` block, and every workflow \
         runs on something: the reader is not reaching the triggers"
    );
    events
}

/// The shape of every GitHub event name, and the one shape a condition may
/// compare `github.event_name` against.
fn is_event_name(name: &str) -> bool {
    !name.is_empty() && name.chars().all(|c| c.is_ascii_lowercase() || c == '_')
}

/// One piece of a job `name:`: literal text, or the expression inside a
/// `${{ }}` placeholder.
enum NamePart<'a> {
    Literal(&'a str),
    Hole(&'a str),
}

/// Split a job `name:` into its literal pieces and its placeholders.
///
/// `None` when a `${{` never closes; the caller decides what such a name pairs
/// with.
fn name_parts(name: &str) -> Option<Vec<NamePart<'_>>> {
    let mut parts: Vec<NamePart<'_>> = Vec::new();
    let mut rest = name;
    loop {
        let Some(at) = rest.find("${{") else {
            if !rest.is_empty() {
                parts.push(NamePart::Literal(rest));
            }
            return Some(parts);
        };
        if at > 0 {
            parts.push(NamePart::Literal(&rest[..at]));
        }
        let tail = &rest[at + 3..];
        let close = tail.find("}}")?;
        parts.push(NamePart::Hole(tail[..close].trim()));
        rest = &tail[close + 2..];
    }
}

/// Every name the job's own matrix can expand this `name:` into, or an `Err`
/// naming the placeholder when it reads something outside `matrix.`, a key these
/// legs do not carry (a matrix with `include:` or `exclude:` carries none), a key
/// whose legs are empty, or more than 256 names.
///
/// A matrix job reports one context PER LEG, so the leg values are what the
/// placeholders stand for. Reading a placeholder as "any text at all" would let
/// `Test (Linux) shard ${{ matrix.shard }}` claim a shard the matrix does not
/// run, and a required context nothing reports is a context nothing can red.
fn names_the_matrix_expands(
    parts: &[NamePart<'_>],
    legs: &MatrixLegs,
) -> Result<Vec<String>, String> {
    let mut out: Vec<String> = vec![String::new()];
    for part in parts {
        match part {
            NamePart::Literal(text) => {
                for name in out.iter_mut() {
                    name.push_str(text);
                }
            }
            NamePart::Hole(expr) => {
                let unread = || format!("${{{{ {expr} }}}}");
                let key = expr.strip_prefix("matrix.").ok_or_else(unread)?;
                let values = legs.get(key).ok_or_else(unread)?;
                if values.is_empty() || out.len() * values.len() > 256 {
                    return Err(unread());
                }
                out = out
                    .iter()
                    .flat_map(|head| values.iter().map(move |v| format!("{head}{v}")))
                    .collect();
            }
        }
    }
    Ok(out)
}

/// Does this job `name:` produce `context`?
///
/// EVERY MATCH IS EXACT. A name with no placeholder is compared whole. A name
/// with placeholders is EXPANDED over the legs the job's matrix declares, one
/// name per leg, and each is compared whole, because a matrix job reports one
/// context per leg and nothing else.
///
/// AND AN EXPANSION THIS WALK CANNOT MAKE IS AN `Err`, never a looser match. A
/// placeholder reading a key the matrix does not declare, a matrix carrying
/// `include:` or `exclude:`, which [`job_matrix_legs`] does not model and
/// reports as no legs at all, and a placeholder reading anything but
/// `matrix.<key>` all land here. Matching the literal pieces instead would
/// credit a context this job may never report: a shard an `exclude:` removed
/// reads as reported, the export's own floor reads satisfied, and the required
/// context waits for a run nothing creates. The `Err` names the placeholder and
/// the name, the caller names the file and the job, and the walk fails there.
///
/// A name whose literal text cannot reach the context at all is `Ok(false)`
/// whatever its placeholders hold: it is some other job's name, so an expansion
/// this walk cannot make is no concern of the required list.
fn name_produces_context(name: &str, context: &str, legs: &MatrixLegs) -> Result<bool, String> {
    let Some(parts) = name_parts(name) else {
        // A placeholder that never closes: the name is unreadable, so it can
        // only be judged where its literal text could reach this context.
        return if literal_shape_reaches(name, context) {
            Err(format!("a `${{{{` that never closes in `{name}`"))
        } else {
            Ok(false)
        };
    };
    if parts.iter().all(|p| matches!(p, NamePart::Literal(_))) {
        return Ok(name == context);
    }
    match names_the_matrix_expands(&parts, legs) {
        Ok(expanded) => Ok(expanded.iter().any(|n| n == context)),
        Err(hole) => {
            if literal_shape_reaches(name, context) {
                Err(format!("this walk cannot expand `{hole}` in `{name}`"))
            } else {
                Ok(false)
            }
        }
    }
}

/// Could this name's literal text reach `context` with SOMETHING in place of its
/// placeholders?
///
/// Only a question about relevance. A name whose literals cannot reach the
/// context reports some other job's name whatever its placeholders hold, so an
/// expansion this walk cannot make is no concern of the required list; one whose
/// literals do reach it is a name that may or may not report the context, and
/// the caller refuses rather than guessing.
fn literal_shape_reaches(name: &str, context: &str) -> bool {
    let Some(parts) = name_parts(name) else {
        // Everything up to the unterminated placeholder is what is readable.
        let head = name.split("${{").next().unwrap_or("");
        return context.starts_with(head);
    };
    let literals: Vec<&str> = parts
        .iter()
        .filter_map(|p| match p {
            NamePart::Literal(text) => Some(*text),
            NamePart::Hole(_) => None,
        })
        .collect();
    if literals.is_empty() {
        return true;
    }
    let opens_open = matches!(parts.first(), Some(NamePart::Hole(_)));
    let ends_open = matches!(parts.last(), Some(NamePart::Hole(_)));
    let mut cursor = context;
    for (i, piece) in literals.iter().enumerate() {
        let at = if i == 0 && !opens_open {
            if !cursor.starts_with(piece) {
                return false;
            }
            0
        } else {
            match cursor.find(piece) {
                Some(at) => at,
                None => return false,
            }
        };
        cursor = &cursor[at + piece.len()..];
    }
    ends_open || cursor.is_empty()
}

/// Split an expression on `op` at paren depth zero, outside single quotes.
///
/// `a == 'x' && (b == 'y' || c == 'z')` splits on `&&` into two terms and the
/// second splits on `||` into two of its own. GitHub binds `&&` tighter than
/// `||`, and splitting `&&` first therefore mis-groups a mixed expression; for
/// the event equalities read here the mis-grouping only ever SHRINKS the
/// admitted set, so it fails closed. Non-ASCII bytes are stepped over rather
/// than sliced at, so a name in a condition cannot panic the reader.
fn split_top_level<'a>(expr: &'a str, op: &str) -> Vec<&'a str> {
    let bytes = expr.as_bytes();
    let mut parts: Vec<&str> = Vec::new();
    let mut depth = 0i32;
    let mut quoted = false;
    let mut start = 0usize;
    let mut i = 0usize;
    while i < bytes.len() {
        let ch = bytes[i];
        if ch >= 0x80 {
            i += 1;
            continue;
        }
        if quoted {
            if ch == b'\'' {
                quoted = false;
            }
            i += 1;
            continue;
        }
        match ch {
            b'\'' => quoted = true,
            b'(' => depth += 1,
            b')' => depth -= 1,
            _ => {}
        }
        if depth == 0 && !quoted && expr[i..].starts_with(op) {
            parts.push(&expr[start..i]);
            i += op.len();
            start = i;
            continue;
        }
        i += 1;
    }
    parts.push(&expr[start..]);
    parts
}

/// Peel the parentheses that wrap a whole term, and only those.
fn strip_outer_parens(term: &str) -> &str {
    let mut cur = term.trim();
    while cur.starts_with('(') && cur.ends_with(')') {
        let inner = &cur[1..cur.len() - 1];
        let mut depth = 0i32;
        let mut whole = true;
        for ch in inner.chars() {
            match ch {
                '(' => depth += 1,
                ')' => depth -= 1,
                _ => {}
            }
            if depth < 0 {
                whole = false;
                break;
            }
        }
        if !whole || depth != 0 {
            break;
        }
        cur = inner.trim();
    }
    cur
}

/// The event one `github.event_name == '<event>'` term admits.
///
/// `Err` for every other term, and for an event equality whose literal is not
/// an event name: `github.event_name == 'Push'` matches no event GitHub sends,
/// so reading it as an admitted event would sanction a condition that is false
/// on every run.
fn event_name_equality(term: &str) -> Result<String, String> {
    let term = strip_outer_parens(term);
    let unread = || format!("`{term}` is no `{EVENT_NAME_READ} == '<event>'` test");
    let rest = term.strip_prefix(EVENT_NAME_READ).ok_or_else(unread)?;
    let rest = rest
        .trim_start()
        .strip_prefix("==")
        .ok_or_else(unread)?
        .trim();
    let quote = rest.chars().next().ok_or_else(unread)?;
    if quote != '\'' && quote != '"' {
        return Err(unread());
    }
    let inner = rest
        .strip_prefix(quote)
        .and_then(|r| r.strip_suffix(quote))
        .ok_or_else(unread)?;
    if !is_event_name(inner) {
        return Err(format!(
            "`{inner}` is no event name, so `{term}` is false on every run"
        ));
    }
    Ok(inner.to_string())
}

/// Every event a condition PROVES the run reaches, or the reason the walk
/// cannot say.
///
/// The one shape read is a test on the event name: a disjunction of
/// `github.event_name == '<event>'` admits those events, and an `&&` chain of
/// such disjunctions admits their intersection. EVERYTHING ELSE is an `Err` and
/// the caller treats it as admitting no event, which is the fail-closed
/// direction: nothing in `github.actor != 'nobody'` tells this walk that the
/// job runs on a given event, so it proves none of them. A condition this
/// reader has not been taught costs a
/// maintainer one line here rather than costing a required context its meaning,
/// and the complaint says which of the two it is.
fn events_a_condition_allows(expr: &str) -> Result<BTreeSet<String>, String> {
    let mut allowed: Option<BTreeSet<String>> = None;
    for term in split_top_level(expr, "&&") {
        let mut here: BTreeSet<String> = BTreeSet::new();
        for alt in split_top_level(strip_outer_parens(term), "||") {
            here.insert(event_name_equality(alt)?);
        }
        allowed = Some(match allowed {
            None => here,
            Some(prev) => prev.intersection(&here).cloned().collect(),
        });
    }
    allowed.ok_or_else(|| "an empty condition".to_string())
}

/// One trigger event a job does not run on, and the reason when the walk could
/// not read the condition that stops it.
type Skip = (String, Option<String>);

/// The trigger events a job's own `if:` does not prove it runs on.
///
/// No condition, and the sanctioned `!cancelled()` guard, admit every event:
/// the guard exists so a job runs when a job it `needs:` FAILED, which is the
/// same skipped-context hole seen from the other side. A condition that OPENS
/// with the guard is read on past it, so the tail of one is measured like any
/// other condition and `!cancelled() && github.event_name == 'push'` still
/// names every other trigger.
fn events_a_job_skips(block: &str, triggers: &BTreeSet<String>, ci: bool) -> Vec<Skip> {
    let cond = match job_if_of(block) {
        None => return Vec::new(),
        Some(Ok(cond)) => cond,
        Some(Err(why)) => panic!(
            "{why}\n\nThe walk cannot say which events this JOB runs on, so it \
             refuses to guess. Spell the job's `if:` as a NON-EMPTY plain, \
             quoted or block scalar, or teach `read_scalar_form` the form."
        ),
    };
    let expr = condition_expression(&cond);
    let expr = if ci {
        without_queue_reuse(block, &expr)
    } else {
        &expr
    };
    let tail = if expr == GUARD_CALL || expr == ALWAYS_CALL {
        String::new()
    } else if let Some(tail) = expr.strip_prefix(GUARD_CALL_AND) {
        tail.to_string()
    } else {
        expr.to_string()
    };
    if tail.is_empty() {
        return Vec::new();
    }
    match events_a_condition_allows(&tail) {
        Ok(allowed) => triggers
            .iter()
            .filter(|event| !allowed.contains(event.as_str()))
            .map(|event| (event.clone(), None))
            .collect(),
        Err(why) => triggers
            .iter()
            .map(|event| (event.clone(), Some(why.clone())))
            .collect(),
    }
}

/// The payload read that marks work as a pull request's own.
const PULL_REQUEST_PAYLOAD_READ: &str = "github.event.pull_request.";

/// The payload reads of the other events this walk knows.
///
/// A step that reads one of these carries work for that event too, so it is one
/// side of a split however its condition is spelled.
const OTHER_PAYLOAD_READS: &[&str] = &[
    "github.event.merge_group.",
    "github.event.issue",
    "github.event.comment",
    "github.event.before",
    "github.event.after",
    "github.event.head_commit",
    "github.event.inputs",
];

/// The part of a step block a payload read counts in: everything but its
/// `name:`.
///
/// A step NAMED after a field reads nothing, so counting its name would exclude
/// a step over text that does no work. The `if:` needs no such care: the caller
/// reaches this only for a condition [`events_a_condition_allows`] read, and
/// that grammar is tests on `github.event_name` alone, which carry no payload
/// read.
fn step_payload_text(block: &[&str]) -> String {
    let Some(first) = block.first() else {
        return String::new();
    };
    let step_indent = indent_of(first);
    let key_column = step_indent + 2;
    let mut out: Vec<&str> = Vec::new();
    let mut skip_under: Option<usize> = None;
    for line in block {
        if let Some(col) = skip_under {
            if line.trim().is_empty() || indent_of(line) > col {
                continue;
            }
            skip_under = None;
        }
        let trimmed = line.trim_start();
        let key = if indent_of(line) == step_indent && trimmed.starts_with("- ") {
            trimmed.trim_start_matches("- ")
        } else if indent_of(line) == key_column {
            trimmed
        } else {
            out.push(line);
            continue;
        };
        if key.starts_with("name:") {
            skip_under = Some(key_column);
            continue;
        }
        out.push(line);
    }
    out.join("\n")
}

/// What the step walk found in one job.
#[derive(Default)]
struct StepCoverage {
    /// The trigger events no side of the split admits.
    uncovered: Vec<String>,
    /// How many steps of the job are a SIDE of the split: a step whose event
    /// condition this walk reads and that the exclusion below does not reach.
    members: usize,
    /// How many steps of the job are pull-request-only by construction.
    pull_request_only: usize,
    /// Whether every step of the job is pull-request-only by construction.
    all_pull_request_only: bool,
}

/// The trigger events the steps that SPLIT this job's work by event do not
/// admit between them.
///
/// A job splits its work across steps by event, and a required name reports
/// success for the whole job however few of those steps ran, so the split
/// reaches every event the workflow triggers on.
///
/// WHAT SPLITS THE WORK. A step whose `if:` this walk reads as a test on
/// `github.event_name` admits the events that test names, and it is one side of
/// the split. A step with no `if:` runs on every event, and a step whose
/// condition is no event test at all, a cache-hit or an output comparison, says
/// nothing about events: neither is a side, so neither covers an event nor
/// withholds one. And a step whose condition admits `pull_request` ALONE, whose
/// `env:`, `with:` or script reads `github.event.pull_request.`, and which
/// reads none of the other payloads this walk lists, is pull-request-only by
/// construction: it reads the pull request payload and none of the others, so
/// it is work with no counterpart on another event rather than one side of a
/// split.
/// A step reading TWO payloads carries work for both, so it is a side. An
/// excluded step is neither a side nor a gap, and where the job has sides its
/// events are credited to them: a job with one leg per event whose pull request
/// leg reads the payload is still total.
///
/// A job with no side and at least one step that runs on every event owes
/// nothing here, and neither does a job whose steps all hang on conditions this
/// walk cannot read: no arm judges that shape.
///
/// THE ONE SHAPE WITH NO SIDE THAT STILL OWES. A job whose every step is
/// pull-request-only, with nothing unconditioned and nothing unreadable beside
/// them, does nothing at all on the other events its workflow triggers on and
/// reports success under its required name on each of them, so those events are
/// named.
fn events_no_conditioned_step_admits(block: &str, triggers: &BTreeSet<String>) -> StepCoverage {
    let mut out = StepCoverage::default();
    let mut admitted: BTreeSet<String> = BTreeSet::new();
    let mut excluded: BTreeSet<String> = BTreeSet::new();
    let mut unconditioned = 0usize;
    let mut unreadable = 0usize;
    for step in step_blocks(block) {
        let cond = match step_if_of(&step) {
            Ok(None) => {
                unconditioned += 1;
                continue;
            }
            Ok(Some(cond)) => cond,
            Err(_) => {
                unreadable += 1;
                continue;
            }
        };
        let Ok(set) = events_a_condition_allows(&condition_expression(&cond)) else {
            unreadable += 1;
            continue;
        };
        let payload = step_payload_text(&step);
        let pull_request_alone = set.len() == 1 && set.contains("pull_request");
        let reads_pull_request = payload.contains(PULL_REQUEST_PAYLOAD_READ);
        let reads_another = OTHER_PAYLOAD_READS
            .iter()
            .any(|read| payload.contains(read));
        if pull_request_alone && reads_pull_request && !reads_another {
            out.pull_request_only += 1;
            excluded.extend(set);
            continue;
        }
        out.members += 1;
        admitted.extend(set);
    }
    if out.members == 0 {
        if out.pull_request_only > 0 && unconditioned == 0 && unreadable == 0 {
            out.all_pull_request_only = true;
            out.uncovered = triggers
                .iter()
                .filter(|event| event.as_str() != "pull_request")
                .cloned()
                .collect();
        }
        return out;
    }
    admitted.extend(excluded);
    out.uncovered = triggers
        .iter()
        .filter(|event| !admitted.contains(event.as_str()))
        .cloned()
        .collect();
    out
}

/// What one workflow contributes to the required-context rules.
#[derive(Default)]
struct RequiredJobWalk {
    /// One line per job and event the job itself can skip on.
    skips: Vec<String>,
    /// One line per job and event no step of it admits.
    uncovered: Vec<String>,
    /// One line per job a FAILED dependency would skip.
    unguarded: Vec<String>,
    /// One line per trigger a workflow producing a required name may not carry.
    triggers: Vec<String>,
    /// How many jobs carry a name that produces a required context.
    judged: usize,
    /// How many of those carry steps, so the step rule judged them.
    step_judged: usize,
    /// How many of those carry a step that splits the work by event.
    step_conditioned: usize,
    /// How many steps across them are pull-request-only by construction.
    pull_request_only_steps: usize,
    /// How many of them carry nothing but pull-request-only steps.
    all_pull_request_only_jobs: usize,
    /// How many of those list a `needs:` set.
    dependants: usize,
    /// Which required contexts a job of this workflow reports by name.
    produced: BTreeSet<String>,
    /// How many jobs are judged because a required job needs them.
    needed: usize,
}

/// The ids of the jobs a required context depends on: every job that `needs:`
/// reaches, transitively, from a job in `required`. A required aggregator such
/// as `Lint` reports its parts' results under its own name, so a part is held
/// to the same rules as the job that reports it.
fn jobs_required_jobs_need(
    jobs: &[(String, String)],
    required: &BTreeSet<String>,
) -> BTreeSet<String> {
    let mut reached: BTreeSet<String> = BTreeSet::new();
    let mut frontier: Vec<String> = required.iter().cloned().collect();
    while let Some(id) = frontier.pop() {
        let Some((_, block)) = jobs.iter().find(|(name, _)| *name == id) else {
            continue;
        };
        for need in job_needs_of(block) {
            let exists = jobs.iter().any(|(name, _)| *name == need);
            if exists && !required.contains(&need) && reached.insert(need.clone()) {
                frontier.push(need);
            }
        }
    }
    reached
}

/// Walk one workflow: pair every job name against the required contexts, then
/// measure the job's own condition, its steps' conditions and its `needs:` set
/// against the workflow's triggers. A job a required job `needs:` (see
/// [`jobs_required_jobs_need`]) is measured the same way.
fn walk_required_context_jobs(file: &str, text: &str, contexts: &[String]) -> RequiredJobWalk {
    let triggers = workflow_trigger_events(file, text);
    let mut walk = RequiredJobWalk::default();
    let all_jobs = jobs_of(text);
    let mut required_ids: BTreeSet<String> = BTreeSet::new();
    for (job, block) in &all_jobs {
        let name = job_reported_name(job, block);
        let legs = job_matrix_legs(block);
        if contexts
            .iter()
            .any(|context| name_produces_context(&name, context, &legs).unwrap_or(true))
        {
            required_ids.insert(job.clone());
        }
    }
    let needed = jobs_required_jobs_need(&all_jobs, &required_ids);
    walk.needed = needed.len();
    for (job, block) in all_jobs {
        let name = job_reported_name(&job, &block);
        let legs = job_matrix_legs(&block);
        let mut paired = needed.contains(&job);
        let mut reports_required = false;
        for context in contexts {
            let produces = name_produces_context(&name, context, &legs).unwrap_or_else(|why| {
                panic!(
                    "{file} / {job} (\"{name}\"): {why}\n\nThis name could \
                     report the required context `{context}`, and the walk will \
                     not guess whether it does: a credited context nothing \
                     reports blocks every pull request. Declare the matrix key, \
                     or teach `job_matrix_legs` the matrix form."
                )
            });
            if !produces {
                continue;
            }
            paired = true;
            reports_required = true;
            walk.produced.insert(context.clone());
        }
        if !paired {
            continue;
        }
        walk.judged += 1;
        if !step_blocks(&block).is_empty() {
            walk.step_judged += 1;
        }
        let is_merge_queue_macos_part = !reports_required
            && (job.starts_with("test-macos-") || job.starts_with("crate-macos-"))
            && matches!(
                job_if_of(&block),
                Some(Ok(cond)) if without_queue_reuse(&block, &condition_expression(&cond))
                    == "!cancelled() && github.event_name != 'pull_request'"
            );
        for (event, unreadable) in if is_merge_queue_macos_part {
            Vec::new()
        } else {
            events_a_job_skips(&block, &triggers, file == "ci.yml")
        } {
            walk.skips.push(match unreadable {
                None => format!(
                    "  {file} / {job} (\"{name}\") skips on `{event}`, which it \
                     triggers on"
                ),
                Some(why) => format!(
                    "  {file} / {job} (\"{name}\") carries a condition this walk \
                     cannot read ({why}), treated as skipping on `{event}`"
                ),
            });
        }
        let steps = events_no_conditioned_step_admits(&block, &triggers);
        if steps.members > 0 {
            walk.step_conditioned += 1;
        }
        walk.pull_request_only_steps += steps.pull_request_only;
        if steps.all_pull_request_only {
            walk.all_pull_request_only_jobs += 1;
        }
        for event in steps.uncovered {
            walk.uncovered.push(if steps.all_pull_request_only {
                format!(
                    "  {file} / {job} (\"{name}\") runs on `{event}` and every \
                     step of it is pull-request-only, so it does nothing there"
                )
            } else {
                format!(
                    "  {file} / {job} (\"{name}\") runs on `{event}` and no step \
                     of it that splits the work by event admits that event"
                )
            });
        }
        // A DEPENDANT OWES THE GUARD. GitHub skips a job whose dependency
        // failed, and the skip lands under this job's required name, so a red
        // `lint` or a red classifier would wave the change through with this
        // context never run. Nothing else satisfies the rule: a job with no
        // condition at all is skipped by a failed dependency exactly like a job
        // behind an event test.
        let needs = job_needs(&block).unwrap_or_else(|why| panic!("{file} / {job}: {why}"));
        if !needs.is_empty() {
            walk.dependants += 1;
            let guarded = matches!(
                job_if_of(&block),
                Some(Ok(cond)) if condition_survives_a_failed_dependency(&cond)
            );
            if !guarded {
                walk.unguarded.push(format!(
                    "  {file} / {job} (\"{name}\") needs {needs:?} and its \
                     job-level `if:` does not open with `{GUARD_CALL}` or read \
                     exactly `{ALWAYS_CALL}`"
                ));
            }
        }
    }
    if walk.judged > 0 {
        for event in &triggers {
            if !ALLOWED_REQUIRED_TRIGGERS.contains(&event.as_str()) {
                walk.triggers.push(format!(
                    "  {file} triggers on `{event}` and produces a required \
                     check name"
                ));
            }
        }
        for event in MANDATORY_REQUIRED_TRIGGERS {
            if !triggers.contains(*event) {
                walk.triggers.push(format!(
                    "  {file} produces a required check name and does not \
                     trigger on `{event}`"
                ));
            }
        }
    }
    walk
}

/// The transitive walk over `needs:`, on a hand-written job list: every job a
/// required job reaches is returned once, through chains and around a cycle,
/// a required job is never returned as needed, and a need naming no job adds
/// nothing.
#[test]
fn the_jobs_a_required_job_needs_are_found_through_every_chain() {
    let text = "jobs:\n  r:\n    needs: [a, r2]\n    steps: []\n  \
                r2:\n    needs: [b, ghost]\n    steps: []\n  \
                a:\n    needs: [c]\n    steps: []\n  \
                b:\n    steps: []\n  \
                c:\n    needs: [a]\n    steps: []\n  \
                lone:\n    needs: [r]\n    steps: []\n";
    let jobs = jobs_of(text);
    assert_eq!(jobs.len(), 6, "the fixture parses into six jobs: {jobs:?}");
    let required: BTreeSet<String> = ["r", "r2"].iter().map(|s| s.to_string()).collect();
    let needed = jobs_required_jobs_need(&jobs, &required);
    let want: BTreeSet<String> = ["a", "b", "c"].iter().map(|s| s.to_string()).collect();
    assert_eq!(
        needed, want,
        "`a` and `b` directly, `c` through `a`, the cycle back to `a` once, \
         `r2` not at all (it is required), `ghost` not at all (no such job), \
         `lone` not at all (it needs a required job, no required job needs it)"
    );
    let none: BTreeSet<String> = BTreeSet::new();
    assert!(
        jobs_required_jobs_need(&jobs, &none).is_empty(),
        "with no required job nothing is needed"
    );
}

/// The jobs `Lint` reports: its four parts.
const LINT_PARTS: &[&str] = &["lint-clippy", "lint-clippy-extra", "lint-fmt", "lint-gates"];

/// `Lint` is an aggregator: it needs every part, runs when one failed, and its
/// one step fails unless every part SUCCEEDED. The step hands each part's
/// result to its script as one environment variable, and the script is run
/// here with bash alone over each result a part can carry, so a check that
/// read `skipped` or `cancelled` as passing, ignored a part, or passed a part
/// missing from `needs` (an empty result) is a red.
#[cfg(unix)]
#[test]
fn the_lint_aggregator_fails_unless_every_part_succeeded() {
    let texts = workflow_texts();
    let text = texts.get("ci.yml").expect("ci.yml is readable");
    let jobs = jobs_of(text);
    let (_, block) = jobs
        .iter()
        .find(|(id, _)| id == "lint")
        .expect("ci.yml has a `lint` job");
    assert_eq!(
        job_reported_name("lint", block),
        "Lint",
        "the aggregator must report the required context `Lint`"
    );
    let mut needs = job_needs_of(block);
    needs.sort();
    assert_eq!(needs, LINT_PARTS, "`Lint` must need exactly its parts");
    assert!(
        matches!(job_if_of(block), Some(Ok(cond)) if condition_expression(&cond) == ALWAYS_CALL),
        "`Lint` must carry `${{{{ {ALWAYS_CALL} }}}}` so a failed part and a cancelled run \
         still run it"
    );
    for part in LINT_PARTS {
        let (_, part_block) = jobs
            .iter()
            .find(|(id, _)| id == part)
            .unwrap_or_else(|| panic!("ci.yml has no `{part}` job"));
        assert!(
            job_if_of(part_block).is_none() && job_needs_of(part_block).is_empty(),
            "`{part}` must carry no job condition and no needs, so it runs on every event"
        );
    }
    let steps = step_blocks(block);
    assert_eq!(steps.len(), 1, "`Lint` runs one step, the check");
    // Each part's result reaches the script as `VAR: ${{ needs.<part>.result }}`
    // in the step's `env:`, one variable per part and every part once.
    let mut result_vars: Vec<(String, String)> = Vec::new();
    for line in &steps[0] {
        if !line.contains("needs.") || line.trim_start().starts_with('#') {
            continue;
        }
        let (var, value) = line
            .trim()
            .split_once(": ")
            .unwrap_or_else(|| panic!("`Lint` reads `needs` outside its `env:`: {line:?}"));
        let part = value
            .strip_prefix("${{ needs.")
            .and_then(|rest| rest.strip_suffix(".result }}"))
            .unwrap_or_else(|| {
                panic!("`Lint` must hand a part's result alone to an env var: {line:?}")
            });
        result_vars.push((part.to_string(), var.to_string()));
    }
    result_vars.sort();
    let parts_read: Vec<&str> = result_vars.iter().map(|(part, _)| part.as_str()).collect();
    assert_eq!(
        parts_read, LINT_PARTS,
        "`Lint` must read the result of every part, once each"
    );
    let script = run_script_of(&steps[0]).expect("the check has a `run:` script");
    // `run_script_of` keeps the text after `run:` on its first line, which for a
    // literal block is the `|` indicator, not a command.
    let script = match script.split_once('\n') {
        Some((head, body)) if head.trim() == "|" => body.to_string(),
        _ => script,
    };

    // Runs the script with every part succeeded except the one `failing` names,
    // whose variable carries the given result, or is left unset for `None`.
    let run = |failing: Option<(&str, Option<&str>)>| -> bool {
        let mut command = std::process::Command::new("bash");
        command.arg("-c").arg(&script);
        for (part, var) in &result_vars {
            match failing {
                Some((bad_part, bad)) if bad_part == part.as_str() => match bad {
                    Some(result) => command.env(var, result),
                    None => command.env_remove(var),
                },
                _ => command.env(var, "success"),
            };
        }
        command
            .output()
            .expect("bash runs the aggregator's check")
            .status
            .success()
    };
    assert!(run(None), "three successes pass");
    // An empty result is what GitHub hands over for a part missing from `needs`.
    for bad in ["failure", "cancelled", "skipped", ""] {
        for part in LINT_PARTS {
            assert!(
                !run(Some((*part, Some(bad)))),
                "`{part}` ending `{bad}` must red `Lint`"
            );
        }
    }
    for part in LINT_PARTS {
        assert!(
            !run(Some((*part, None))),
            "`{part}` with no result variable set must red `Lint`"
        );
    }
}

/// The parts list the merge-queue watchdog reads beside
/// [`REQUIRED_CONTEXTS_FILE`]: `<part job name>|<required context>` per row.
const REQUIRED_PARTS_FILE: &str = "tools/ci/required_parts.txt";

/// The rows of one parts text as `(part, context)`, empty and `#` rows
/// skipped, as the watchdog skips them; or the first row that is not
/// `<name>|<name>` with bare names, a row carrying a carriage return, or a part
/// listed twice.
///
/// The watchdog matches each name exactly against a job's name, so a name with
/// a blank at an end, a `\r` a CRLF file leaves, or a second `|` is a row no job
/// can match, and the watchdog refuses each of them.
fn required_parts_of(where_from: &str, raw: &str) -> Result<Vec<(String, String)>, String> {
    let mut out: Vec<(String, String)> = Vec::new();
    for (n, line) in raw.split('\n').enumerate() {
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let row = n + 1;
        if line.contains('\r') {
            return Err(format!(
                "{where_from}:{row}: `{line:?}` carries a carriage return"
            ));
        }
        let (part, context) = line
            .split_once('|')
            .ok_or_else(|| format!("{where_from}:{row}: `{line}` carries no `|`"))?;
        if context.contains('|') {
            return Err(format!("{where_from}:{row}: `{line}` carries a second `|`"));
        }
        for name in [part, context] {
            if name.is_empty() || name != name.trim() {
                return Err(format!(
                    "{where_from}:{row}: `{line}` has an empty name or a name with a blank at an end"
                ));
            }
        }
        if out.iter().any(|(seen, _)| seen == part) {
            return Err(format!(
                "{where_from}:{row}: the part `{part}` is listed twice"
            ));
        }
        out.push((part.to_string(), context.to_string()));
    }
    Ok(out)
}

/// The parts reader takes the committed shape and refuses every row the
/// watchdog refuses for its form.
#[test]
fn a_required_parts_row_is_read_strictly() {
    assert_eq!(
        required_parts_of("t", "# a comment\n\nA (x)|A\nA (y)|A\n"),
        Ok(vec![
            ("A (x)".to_string(), "A".to_string()),
            ("A (y)".to_string(), "A".to_string())
        ])
    );
    for (bad, why) in [
        ("A (x)", "carries no `|`"),
        ("A (x)|A|A", "carries a second `|`"),
        ("|A", "an empty name"),
        ("A (x)|", "an empty name"),
        ("A (x) |A", "a blank at an end"),
        ("A (x)| A", "a blank at an end"),
        ("A (x)|A\nA (x)|B", "is listed twice"),
        ("   ", "carries no `|`"),
        ("A (x)|A\r\n", "carries a carriage return"),
    ] {
        match required_parts_of("t", bad) {
            Err(message) => assert!(
                message.contains(why),
                "{bad:?} must be refused for {why:?}, not: {message}"
            ),
            Ok(rows) => panic!("the parts reader must refuse {bad:?}, read {rows:?}"),
        }
    }
}

/// The parts list is exactly the jobs every required aggregate needs, both
/// ways.
///
/// A `ci.yml` job that reports a required context under a job-level `always()`
/// is an aggregate, and its check fails unless every job it needs succeeded
/// (`the_lint_aggregator_fails_unless_every_part_succeeded` runs `Lint`'s over
/// every shape). The merge-queue watchdog cancels a batch on a failed part
/// minutes before the aggregate reports, so a part added to `needs` without a
/// row is a part whose failure waits for the aggregate, and a row naming no
/// part cancels a batch on a job its context never reads. Only `ci.yml` is
/// read: the watchdog reads that workflow's run alone.
#[test]
fn the_required_parts_list_is_every_need_of_a_required_aggregate() {
    let texts = workflow_texts();
    let text = texts.get("ci.yml").expect("ci.yml is readable");
    let required: BTreeSet<String> = required_contexts().into_iter().collect();
    let jobs = jobs_of(text);
    let mut want: BTreeSet<(String, String)> = BTreeSet::new();
    let mut aggregates = 0usize;
    for (id, block) in &jobs {
        let context = job_reported_name(id, block);
        let aggregate = required.contains(&context)
            && matches!(job_if_of(block), Some(Ok(cond)) if condition_expression(&cond) == ALWAYS_CALL);
        if !aggregate {
            continue;
        }
        aggregates += 1;
        for need in job_needs_of(block) {
            // Queue reuse is a data dependency on a push. No queue part reads
            // a verdict from `changes`; it still owns only its test jobs.
            if need == SELECTION_JOB && block.lines().any(|line| line.trim() == AGGREGATE_REUSE_ENV)
            {
                continue;
            }
            let (_, need_block) = jobs
                .iter()
                .find(|(job, _)| *job == need)
                .unwrap_or_else(|| panic!("`{id}` needs `{need}`, which ci.yml does not define"));
            let part_template = job_reported_name(&need, need_block);
            let is_matrix = need_block.lines().any(|l| l.starts_with("    strategy:"));
            let expanded_parts: Vec<String> = if part_template.contains("${{") || is_matrix {
                let parts = name_parts(&part_template).unwrap_or_else(|| {
                    panic!("`{need}` has an unclosed placeholder in name `{part_template}`")
                });
                let legs = job_matrix_legs(need_block);
                let expanded = names_the_matrix_expands(&parts, &legs).unwrap_or_else(|hole| {
                    panic!(
                        "`{need}` reports `{part_template}` with unexpandable placeholder {hole}"
                    )
                });
                assert!(
                    !is_matrix || expanded.len() > 1 || legs.values().all(|v| v.len() == 1),
                    "`{need}` is a matrix job whose name `{part_template}` does not expand per leg"
                );
                expanded
            } else {
                vec![part_template]
            };
            // A part that can skip reds its aggregate (the check reads `skipped`
            // as a failure), while the watchdog reads a skipped part as no
            // failure, so its cancel waits for the aggregate to report. Parts
            // must either carry no condition and no `needs:`, or carry exactly
            // `if: ${{ !cancelled() }}` with `needs: [changes]`, which also
            // never skips unless the run itself is cancelled.
            let unconditioned =
                job_if_of(need_block).is_none() && job_needs_of(need_block).is_empty();
            let changes_guarded = matches!(
                job_if_of(need_block),
                Some(Ok(cond)) if without_queue_reuse(need_block, &condition_expression(&cond))
                    == "!cancelled()"
            ) && job_needs_of(need_block) == vec![SELECTION_JOB.to_string()];
            let merge_queue_macos = (need.starts_with("test-macos-")
                || need.starts_with("crate-macos-"))
                && matches!(
                    job_if_of(need_block),
                    Some(Ok(cond)) if without_queue_reuse(need_block, &condition_expression(&cond))
                        == "!cancelled() && github.event_name != 'pull_request'"
                )
                && job_needs_of(need_block) == vec![SELECTION_JOB.to_string()];
            assert!(
                unconditioned || changes_guarded || merge_queue_macos,
                "`{need}`, a part of `{context}`, carries a job condition or `needs:` \
                 that can skip and red `{context}` with no part failure, so the cancel \
                 waits for `{context}` to report"
            );
            for part in expanded_parts {
                want.insert((part, context.clone()));
            }
        }
    }
    assert!(
        aggregates >= 1,
        "no job of ci.yml reports a required context under a job-level `{ALWAYS_CALL}`: \
         `Lint` does, so the walk is no longer finding it"
    );
    let path = repo_root().join(REQUIRED_PARTS_FILE);
    let raw = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
    let got: BTreeSet<(String, String)> = required_parts_of(&path.display().to_string(), &raw)
        .unwrap_or_else(|why| panic!("{why}"))
        .into_iter()
        .collect();
    let missing: Vec<_> = want.difference(&got).collect();
    let extra: Vec<_> = got.difference(&want).collect();
    assert!(
        missing.is_empty() && extra.is_empty(),
        "{REQUIRED_PARTS_FILE} must list exactly the jobs each required aggregate \
         needs, as `<part job name>|<required context>`: missing {missing:?}, \
         naming no part {extra:?}"
    );
}

/// The longest `timeout-minutes` a job-level `always()` job may carry.
const ALWAYS_JOB_MAX_MINUTES: u32 = 5;

/// The jobs whose job-level condition is exactly `always()` and that check out
/// the tree, run cargo, or carry no `timeout-minutes` of at most
/// [`ALWAYS_JOB_MAX_MINUTES`]. The time limit bounds the runner time however
/// the work is spelled; the checkout and cargo markers name the usual cause.
fn always_jobs_that_do_work(text: &str) -> Vec<String> {
    jobs_of(text)
        .into_iter()
        .filter(|(_, block)| {
            matches!(job_if_of(block), Some(Ok(cond)) if condition_expression(&cond) == ALWAYS_CALL)
        })
        .filter(|(_, block)| {
            let short = block.lines().any(|line| {
                line.strip_prefix("    timeout-minutes:")
                    .and_then(|v| v.trim().parse::<u32>().ok())
                    .is_some_and(|minutes| minutes <= ALWAYS_JOB_MAX_MINUTES)
            });
            !short
                || block.contains("actions/checkout@")
                || step_blocks(block)
                    .iter()
                    .any(|step| run_script_of(step).is_some_and(|run| run.contains("cargo ")))
        })
        .map(|(job, _)| job)
        .collect()
}

/// A job-level `always()` sits only on a short job that checks out and builds
/// nothing. The guard rules accept `always()`, and GitHub does not cancel a
/// running job whose condition is `always()`, so a test shard behind it would
/// keep its runner through every superseded push and every cancel.
#[test]
fn a_job_level_always_sits_only_on_a_short_job_that_builds_nothing() {
    let mut carriers = 0usize;
    let mut complaints: Vec<String> = Vec::new();
    for (file, text) in workflow_texts() {
        carriers += jobs_of(&text)
            .iter()
            .filter(|(_, block)| {
                matches!(job_if_of(block), Some(Ok(cond)) if condition_expression(&cond) == ALWAYS_CALL)
            })
            .count();
        for job in always_jobs_that_do_work(&text) {
            complaints.push(format!("  {file} / {job}"));
        }
    }
    assert!(
        complaints.is_empty(),
        "these jobs carry `{ALWAYS_CALL}` and check out the tree, run cargo or \
         carry no `timeout-minutes` of at most {ALWAYS_JOB_MAX_MINUTES}:\n{}\n\nA \
         running `{ALWAYS_CALL}` job is not cancelled with its run, so it holds its \
         runner after every superseded push. Use `{JOB_IF_NOT_CANCELLED}`, which \
         also runs the job when a dependency failed.",
        complaints.join("\n")
    );
    assert!(
        carriers >= 1,
        "no job carries `{ALWAYS_CALL}`: the `Lint` aggregator does, so the reader \
         is no longer finding it"
    );
    let job = |steps: &str| {
        format!(
            "jobs:\n  j:\n    if: ${{{{ {ALWAYS_CALL} }}}}\n    timeout-minutes: 5\n    \
             steps:\n{steps}"
        )
    };
    assert_eq!(
        always_jobs_that_do_work(&job(
            "      - uses: actions/checkout@v4\n      - run: echo ok\n"
        )),
        vec!["j".to_string()],
        "a checkout is work"
    );
    assert_eq!(
        always_jobs_that_do_work(&job("      - run: cargo test -p alpha\n")),
        vec!["j".to_string()],
        "a cargo step is work"
    );
    assert!(
        always_jobs_that_do_work(&job("      - run: echo ok\n")).is_empty(),
        "a step that reads results is not"
    );
    let unbounded = job("      - run: echo ok\n").replace("    timeout-minutes: 5\n", "");
    assert_eq!(
        always_jobs_that_do_work(&unbounded),
        vec!["j".to_string()],
        "a job with no time limit is held to the default six hours"
    );
    let long = job("      - run: echo ok\n").replace("timeout-minutes: 5", "timeout-minutes: 6");
    assert_eq!(
        always_jobs_that_do_work(&long),
        vec!["j".to_string()],
        "a limit above {ALWAYS_JOB_MAX_MINUTES} minutes is refused"
    );
}

/// No job reporting a required context can skip: not on an event its own
/// workflow triggers on, not with every step inside it skipping, and not on a
/// dependency of its own that failed.
///
/// The rules are one hole from four sides. GitHub creates a check run under the
/// job's name and concludes it SKIPPED, branch protection reads that conclusion
/// as satisfied, and the change merges with the context never run. One side is
/// an `if:` the event makes false; one is a `needs:` entry that went red; one is
/// a job that runs while the steps SPLITTING its work by event leave that event
/// to none of them, a step that is pull-request-only by construction being
/// neither a split nor a gap; and one is an event the workflow triggers on at
/// all, since the run it starts writes under the same name.
#[test]
fn a_required_context_job_never_skips_on_an_event_its_workflow_triggers_on() {
    let contexts = required_contexts();
    assert_eq!(
        contexts.len(),
        REQUIRED_CONTEXT_COUNT,
        "{REQUIRED_CONTEXTS_FILE} carries {} name(s): the export and the \
         protection lists it mirrors have parted, and a name missing here \
         judges no job",
        contexts.len()
    );
    let mut skips: Vec<String> = Vec::new();
    let mut uncovered: Vec<String> = Vec::new();
    let mut unguarded: Vec<String> = Vec::new();
    let mut triggers: Vec<String> = Vec::new();
    let mut judged = 0usize;
    let mut step_judged = 0usize;
    let mut step_conditioned = 0usize;
    let mut pull_request_only_steps = 0usize;
    let mut all_pull_request_only_jobs = 0usize;
    let mut dependants = 0usize;
    let mut needed = 0usize;
    let mut produced: BTreeSet<String> = BTreeSet::new();
    for (file, text) in workflow_texts() {
        let walk = walk_required_context_jobs(&file, &text, &contexts);
        skips.extend(walk.skips);
        uncovered.extend(walk.uncovered);
        unguarded.extend(walk.unguarded);
        triggers.extend(walk.triggers);
        judged += walk.judged;
        step_judged += walk.step_judged;
        step_conditioned += walk.step_conditioned;
        pull_request_only_steps += walk.pull_request_only_steps;
        all_pull_request_only_jobs += walk.all_pull_request_only_jobs;
        dependants += walk.dependants;
        needed += walk.needed;
        produced.extend(walk.produced);
    }
    assert!(
        skips.is_empty(),
        "these jobs report a REQUIRED context and carry a condition that is \
         false on an event their workflow triggers on:\n{}\n\nGitHub creates a \
         check run under the job's name on that event and concludes it skipped, \
         a skipped required context counts as satisfied, and that run is the \
         newest one for the name on the head. Either drop the event from the \
         workflow's `on:` block, so no run is created for it, or widen the \
         condition to every event the workflow triggers on.",
        skips.join("\n")
    );
    assert!(
        uncovered.is_empty(),
        "these jobs report a REQUIRED context, split their work across steps by \
         event, and leave the event named to no step:\n{}\n\nThe job then \
         reports success having done nothing on that event. Give the event a \
         step, or take the event out of the workflow's triggers.",
        uncovered.join("\n")
    );
    assert!(
        unguarded.is_empty(),
        "these jobs report a REQUIRED context and a FAILED dependency would \
         skip them:\n{}\n\nGitHub skips a dependant of a failed job, the skip \
         lands under the job's required name, and a skipped required context \
         counts as satisfied. A job-level `if:` opening with `{GUARD_CALL}` \
         runs the job anyway, so it reports a result of its own.",
        unguarded.join("\n")
    );
    assert!(
        triggers.is_empty(),
        "these workflows produce a REQUIRED check name on a trigger set this \
         rule does not allow:\n{}\n\nEvery run writes a check run under that \
         name and branch protection reads the newest one, so the trigger set is \
         {ALLOWED_REQUIRED_TRIGGERS:?} and it always carries \
         {MANDATORY_REQUIRED_TRIGGERS:?}.",
        triggers.join("\n")
    );
    // The populations are not empty, so a reader that pairs nothing is not a
    // pass: eleven jobs of ci.yml and three of leak-guard.yml carry these
    // names, all fourteen carry steps, and six of them list a `needs:` set.
    assert!(
        judged >= 18,
        "only {judged} job(s) carry a name that produces a required context \
         or are needed by one: the rules above are judging a population the \
         reader is no longer finding"
    );
    assert!(
        step_judged >= 18,
        "only {step_judged} judged job(s) carry steps: the step rule is judging \
         a population the reader is no longer finding"
    );
    assert!(
        step_conditioned >= 2,
        "only {step_conditioned} judged job(s) carry a step that splits the work \
         by event: the two leak guard jobs that partition their scans across a \
         changed-files step and a whole-tree step each carry one, so the step \
         rule is judging a population the reader is no longer finding"
    );
    assert!(
        pull_request_only_steps >= 2,
        "only {pull_request_only_steps} step(s) read as pull-request-only by \
         construction, and {all_pull_request_only_jobs} judged job(s) carry \
         nothing but such steps: the added-line dash gate and the pull request \
         title gate each admit `pull_request` alone and each read a pull request \
         payload field, so the exclusion is no longer finding them"
    );
    assert!(
        dependants >= 6,
        "only {dependants} judged job(s) list a `needs:` set: the guard rule is \
         judging a population the reader is no longer finding"
    );
    // `Lint` reports its three parts' results, and `period-park`, both test
    // shard jobs, `crate-tests` and `viz-tests` need the path classifier
    // `changes`, so those four jobs are judged too: the `judged` and
    // `step_judged` floors above count them beside the fourteen jobs that
    // carry a required name.
    assert!(
        needed >= 4,
        "only {needed} job(s) are judged because a required job needs them: \
         the three parts of `Lint` and `changes` are, so the transitive walk \
         is no longer finding them"
    );
    // And the export is not stale in the other direction: a context no job
    // reports by name is a context nothing can ever red.
    let missing: Vec<&String> = contexts.iter().filter(|c| !produced.contains(*c)).collect();
    assert!(
        missing.is_empty(),
        "no job in any workflow reports these required contexts by name: \
         {missing:?}\n\nA required context nothing reports blocks every pull \
         request until somebody takes it off the protection lists. Every pairing \
         here is an exact name, a matrix name expanded over the legs its own \
         matrix declares, so a leg that stopped running shows up in this list."
    );
}

/// The two leak guard workflows' triggers, whole, and the conversation half's
/// job names.
///
/// The rules above judge a workflow against its own `on:` block, so a trigger
/// REMOVED there is invisible to them: deleting `push` would end the whole-tree
/// scan on `main` with every arm still green. These sets are spelled out.
#[test]
fn the_two_leak_guard_workflows_carry_exactly_the_triggers_their_scans_need() {
    let texts = workflow_texts();
    let set =
        |names: &[&str]| -> BTreeSet<String> { names.iter().map(|n| (*n).to_string()).collect() };
    let read = |file: &str| -> BTreeSet<String> {
        let text = texts
            .get(file)
            .unwrap_or_else(|| panic!("{file} is not under .github/workflows"));
        workflow_trigger_events(file, text)
    };
    assert_eq!(
        read("leak-guard.yml"),
        set(&["merge_group", "pull_request", "push"]),
        "the code scans run on the pull request, the queue batch and the push \
         to main, and on nothing else: every other run writes under the same \
         three required names"
    );
    assert_eq!(
        read("leak-guard-conversation.yml"),
        set(&["issue_comment", "issues", "pull_request_review_comment"]),
        "the body scan runs on the three surfaces a body is written on"
    );
    // And the conversation half reports no required context, which is what lets
    // it trigger on events the rule above forbids elsewhere.
    let contexts = required_contexts();
    let walk = walk_required_context_jobs(
        "leak-guard-conversation.yml",
        texts["leak-guard-conversation.yml"].as_str(),
        &contexts,
    );
    assert_eq!(
        walk.judged, 0,
        "no job of the conversation workflow reports a required context"
    );
}

/// The message scan's pull request range keeps both spellings and the test that
/// picks between them.
#[test]
fn the_message_scan_reads_the_merge_ref_parents_and_falls_back_to_the_event_pair() {
    let texts = workflow_texts();
    let text = &texts["leak-guard.yml"];
    let (_, block) = jobs_of(text)
        .into_iter()
        .find(|(job, _)| job == "messages")
        .expect("leak-guard.yml carries a `messages` job");
    let script = step_blocks(&block)
        .iter()
        .filter_map(|step| run_script_of(step))
        .find(|script| script.contains("leak_scan.py messages"))
        .expect("the messages job runs the message scan");
    for needle in [
        "HEAD^1..HEAD^2",
        "$BASE_SHA...$HEAD_SHA",
        "\"$h2\" = \"$HEAD_SHA\"",
        "--is-ancestor",
    ] {
        assert!(
            script.contains(needle),
            "the message scan's pull request arm no longer carries `{needle}`: \
             the fast path reads the merge ref's own parents only while the \
             second parent IS the head the event names, and the fallback reads \
             the pair the event carries"
        );
    }
}

/// The required-context rules, both sides, on synthetic workflows.
#[test]
fn a_required_job_that_can_skip_is_named_and_one_matched_to_its_triggers_is_not() {
    let contexts: Vec<String> = vec![
        "Crate tests (ubuntu-latest)".to_string(),
        "Test (Linux) shard 0".to_string(),
        "Test (Linux) shard 1".to_string(),
    ];
    let required = contexts[0].as_str();
    let code = "  pull_request:\n  merge_group:\n  push:";
    let with_dispatch = "  pull_request:\n  merge_group:\n  push:\n  workflow_dispatch:";
    let workflow = |triggers: &str, name: &str, body: &str| {
        format!(
            "name: synthetic\non:\n{triggers}\n\njobs:\n  j:\n    name: {name}\n{body}    \
             runs-on: ubuntu-latest\n    steps:\n      - run: true\n"
        )
    };
    let walk = |text: &str| walk_required_context_jobs("w.yml", text, &contexts);
    let pr_only = "    if: github.event_name == 'pull_request'\n";
    let guard = "    if: ${{ !cancelled() }}\n";

    // A required name, an event-keyed condition, and a workflow that triggers
    // on events the condition refuses.
    let got = walk(&workflow(code, required, pr_only));
    assert_eq!(got.judged, 1, "the job is in the population");
    assert_eq!(got.skips.len(), 2, "-> {:?}", got.skips);
    assert!(
        got.skips.iter().any(|c| c.contains("`merge_group`"))
            && got.skips.iter().any(|c| c.contains("`push`")),
        "every event the job skips on is named: {:?}",
        got.skips
    );

    // The same job under a workflow that triggers on exactly what its condition
    // admits.
    let got = walk(&workflow(
        "  pull_request:\n  merge_group:",
        required,
        pr_only,
    ));
    assert_eq!(
        got.skips.len(),
        1,
        "merge_group is still named: {:?}",
        got.skips
    );
    let both =
        "    if: github.event_name == 'pull_request' || github.event_name == 'merge_group'\n";
    let got = walk(&workflow("  pull_request:\n  merge_group:", required, both));
    assert!(
        got.skips.is_empty() && got.judged == 1,
        "a condition equal to the trigger list stops nothing: {:?}",
        got.skips
    );

    // THE DISPATCH CASE. A workflow that also triggers on `workflow_dispatch`
    // owes that event the same condition.
    let got = walk(&workflow(with_dispatch, required, both));
    assert!(
        got.skips.iter().any(|c| c.contains("`workflow_dispatch`")),
        "a dispatch run writes under the same name: {:?}",
        got.skips
    );

    // A name no protection list requires carries any condition it likes.
    let got = walk(&workflow(code, "Ordinary job", pr_only));
    assert_eq!(got.judged, 0, "the job is out of the population");
    assert!(got.skips.is_empty(), "{:?}", got.skips);

    // No condition at all, and the sanctioned guard, both admit every event.
    for body in ["", guard] {
        let got = walk(&workflow(code, required, body));
        assert!(got.skips.is_empty(), "`{body}` stops the job on no event");
    }

    // The guard's TAIL is measured like any other condition.
    let got = walk(&workflow(
        code,
        required,
        "    if: ${{ !cancelled() && github.event_name == 'pull_request' }}\n",
    ));
    assert_eq!(
        got.skips.len(),
        2,
        "a guard with a tail still skips: {:?}",
        got.skips
    );
    // And the call has to OPEN the condition to be the guard at all.
    let got = walk(&workflow(
        code,
        required,
        "    needs: [lint]\n    if: ${{ github.event_name == 'push' && !cancelled() }}\n",
    ));
    assert_eq!(
        got.unguarded.len(),
        1,
        "a reversed guard is no guard: {:?}",
        got.unguarded
    );

    // TWO COMPLAINT SHAPES. A condition that admits nothing is a skip; one the
    // walk cannot read says so and is treated as a skip.
    let got = walk(&workflow(
        "  pull_request:",
        required,
        "    if: github.event_name == 'push' && github.event_name == 'pull_request'\n",
    ));
    assert_eq!(got.skips.len(), 1, "{:?}", got.skips);
    assert!(
        got.skips[0].contains("skips on `pull_request`") && !got.skips[0].contains("cannot read"),
        "a contradiction is an ordinary skip: {:?}",
        got.skips
    );
    let got = walk(&workflow(
        "  pull_request:",
        required,
        "    if: github.actor != 'me'\n",
    ));
    assert_eq!(got.skips.len(), 1, "{:?}", got.skips);
    assert!(
        got.skips[0].contains("cannot read"),
        "a condition this walk cannot read says so: {:?}",
        got.skips
    );
    // An event literal that is no event name is refused by name.
    let got = walk(&workflow(
        "  pull_request:",
        required,
        "    if: github.event_name == 'Push'\n",
    ));
    assert!(
        got.skips[0].contains("`Push` is no event name"),
        "a literal outside the event shape is named: {:?}",
        got.skips
    );

    // THE STEP RULE, over the shapes a required job takes. `steps` builds a job
    // out of one step per entry: `None` is an unconditioned step, and a pair is
    // a condition and the block body under it.
    let steps = |triggers: &str, entries: &[(Option<&str>, &str)]| {
        let mut body = String::from("    runs-on: ubuntu-latest\n    steps:\n");
        for (cond, tail) in entries {
            body.push_str("      - name: step\n");
            if let Some(cond) = cond {
                body.push_str(&format!("        if: {cond}\n"));
            }
            body.push_str(tail);
        }
        format!("name: synthetic\non:\n{triggers}\n\njobs:\n  j:\n    name: {required}\n{body}")
    };
    let run = "        run: true\n";
    let pr_payload =
        "        env:\n          B: ${{ github.event.pull_request.base.sha }}\n        run: true\n";
    let title_payload =
        "        env:\n          T: ${{ github.event.pull_request.title }}\n        run: true\n";
    let pr_mg = "github.event_name == 'pull_request' || github.event_name == 'merge_group'";
    let dispatch = "  pull_request:\n  merge_group:\n  push:\n  workflow_dispatch:";
    let pr_mg_only = "  pull_request:\n  merge_group:";

    // (a) THE LINT SHAPE: unconditioned work plus two pull-request-only gates.
    let got = walk(&steps(
        dispatch,
        &[
            (None, run),
            (None, run),
            (Some("github.event_name == 'pull_request'"), pr_payload),
            (Some("github.event_name == 'pull_request'"), title_payload),
        ],
    ));
    assert!(
        got.uncovered.is_empty(),
        "a step that reads a pull request field is no side of a split: {:?}",
        got.uncovered
    );
    assert_eq!(got.pull_request_only_steps, 2, "both gates are excluded");
    assert_eq!(
        got.step_conditioned, 0,
        "and no step of the job splits the work by event"
    );

    // (b) THE EXCLUSION NEEDS BOTH HALVES: a pull-request-gated step that reads
    // no pull request field is an ordinary member and owes the other triggers.
    let got = walk(&steps(
        pr_mg_only,
        &[(Some("github.event_name == 'pull_request'"), run)],
    ));
    assert_eq!(got.uncovered.len(), 1, "-> {:?}", got.uncovered);
    assert!(
        got.uncovered[0].contains("`merge_group`") && got.pull_request_only_steps == 0,
        "the event it leaves to no step is named: {:?}",
        got.uncovered
    );

    // (c) THE LEAK GUARD PARTITION, which reads both payloads on its first leg.
    let both_env = "        env:\n          B: ${{ github.event.pull_request.base.sha";
    let both_tail = " || github.event.merge_group.base_sha }}\n        run: true\n";
    let both_owned = String::from(both_env) + both_tail;
    let both_payloads = both_owned.as_str();
    let partition = |triggers: &str, push_cond: Option<&str>| {
        let mut entries: Vec<(Option<&str>, &str)> =
            vec![(None, run), (Some(pr_mg), both_payloads)];
        if let Some(cond) = push_cond {
            entries.push((Some(cond), run));
        }
        steps(triggers, &entries)
    };
    let got = walk(&partition(code, Some("github.event_name == 'push'")));
    assert!(
        got.uncovered.is_empty() && got.step_conditioned == 1,
        "steps that partition the triggers cover them: {:?}",
        got.uncovered
    );

    // (d) THE PUSH LEG NARROWED to an event the other leg already admits.
    let got = walk(&partition(code, Some("github.event_name == 'merge_group'")));
    assert_eq!(got.uncovered.len(), 1, "-> {:?}", got.uncovered);
    assert!(
        got.uncovered[0].contains("`push`"),
        "the event no member admits is named: {:?}",
        got.uncovered
    );

    // (e) THE PUSH LEG DELETED.
    let got = walk(&partition(code, None));
    assert_eq!(got.uncovered.len(), 1, "-> {:?}", got.uncovered);
    assert!(
        got.uncovered[0].contains("`push`"),
        "a deleted leg leaves its event to nothing: {:?}",
        got.uncovered
    );

    // (f) ONLY UNCONDITIONED STEPS: every step runs on every event.
    let got = walk(&steps(dispatch, &[(None, run), (None, run)]));
    assert!(
        got.uncovered.is_empty() && got.step_conditioned == 0,
        "a job with no step that splits the work owes nothing: {:?}",
        got.uncovered
    );

    // (g) THE DISPATCH CASE: a partition that covers three of four triggers.
    let got = walk(&partition(dispatch, Some("github.event_name == 'push'")));
    assert_eq!(got.uncovered.len(), 1, "-> {:?}", got.uncovered);
    assert!(
        got.uncovered[0].contains("`workflow_dispatch`"),
        "a dispatch run with no leg of its own scans nothing: {:?}",
        got.uncovered
    );

    // (i) A STEP THAT READS TWO PAYLOADS carries work for both events, so the
    // exclusion does not reach it however its condition is spelled. This is the
    // shape the leak guard's scanning steps have.
    let got = walk(&steps(
        code,
        &[
            (None, run),
            (Some("github.event_name == 'pull_request'"), both_payloads),
        ],
    ));
    assert_eq!(
        got.pull_request_only_steps, 0,
        "two payloads is no exclusion"
    );
    assert_eq!(got.uncovered.len(), 2, "-> {:?}", got.uncovered);
    assert!(
        got.uncovered.iter().any(|c| c.contains("`merge_group`"))
            && got.uncovered.iter().any(|c| c.contains("`push`")),
        "the events its one side leaves out are named: {:?}",
        got.uncovered
    );

    // (j) A TOTAL PARTITION, one leg per event, whose pull request leg reads the
    // pull request payload: the excluded leg is no gap, and the event it admits
    // is credited to the sides beside it.
    let got = walk(&steps(
        code,
        &[
            (None, run),
            (Some("github.event_name == 'pull_request'"), pr_payload),
            (Some("github.event_name == 'merge_group'"), run),
            (Some("github.event_name == 'push'"), run),
        ],
    ));
    assert_eq!(
        got.pull_request_only_steps, 1,
        "the pull request leg is excluded"
    );
    assert_eq!(got.step_conditioned, 1, "and the job still has sides");
    assert!(
        got.uncovered.is_empty(),
        "a total partition is total: {:?}",
        got.uncovered
    );

    // (k) A `name:` THAT MENTIONS a payload field is no read of it, so this
    // step is a side of the split and owes the other triggers.
    let named_step = String::from("      - name: read github.event.pull_request.title\n")
        + "        if: github.event_name == 'pull_request'\n"
        + "        run: true\n";
    let head = format!("name: synthetic\non:\n{pr_mg_only}\n\njobs:\n  j:\n    name: {required}\n");
    let mentions = head + "    runs-on: ubuntu-latest\n    steps:\n" + &named_step;
    let got = walk(&mentions);
    assert_eq!(got.pull_request_only_steps, 0, "a `name:` reads nothing");
    assert_eq!(got.uncovered.len(), 1, "-> {:?}", got.uncovered);
    assert!(
        got.uncovered[0].contains("`merge_group`"),
        "the event it leaves out is named: {:?}",
        got.uncovered
    );

    // (l) A JOB OF UNREADABLE CONDITIONS beside a pull-request-only step is
    // judged by no arm: nothing here says when those steps run.
    let got = walk(&steps(
        pr_mg_only,
        &[
            (Some("steps.probe.outputs.hit == 'true'"), run),
            (Some("github.event_name == 'pull_request'"), pr_payload),
        ],
    ));
    assert!(
        got.uncovered.is_empty() && got.all_pull_request_only_jobs == 0,
        "an unreadable condition is not a step that does nothing: {:?}",
        got.uncovered
    );

    // (h) EVERY STEP PULL-REQUEST-ONLY, with nothing unconditioned: the job
    // does nothing at all on its other triggers.
    let got = walk(&steps(
        pr_mg_only,
        &[
            (Some("github.event_name == 'pull_request'"), title_payload),
            (Some("github.event_name == 'pull_request'"), pr_payload),
        ],
    ));
    assert_eq!(got.all_pull_request_only_jobs, 1, "the shape is counted");
    assert_eq!(got.uncovered.len(), 1, "-> {:?}", got.uncovered);
    assert!(
        got.uncovered[0].contains("`merge_group`")
            && got.uncovered[0].contains("does nothing there"),
        "the event and the reading are named: {:?}",
        got.uncovered
    );

    // THE DEPENDENCY SHAPE, in both YAML sequence forms.
    for needs in [
        "    needs: [lint]\n",
        "    needs:\n      - lint\n",
        "    needs:\n    - lint\n",
    ] {
        let got = walk(&workflow(code, required, needs));
        assert_eq!(got.dependants, 1, "`{needs}` is a dependency");
        assert_eq!(got.unguarded.len(), 1, "-> {:?}", got.unguarded);
        assert!(got.unguarded[0].contains("lint"), "{:?}", got.unguarded);
        let got = walk(&workflow(code, required, &format!("{needs}{guard}")));
        assert!(got.unguarded.is_empty(), "the guard satisfies the rule");
    }
    let got = walk(&workflow(code, "Ordinary job", "    needs: [lint]\n"));
    assert!(got.unguarded.is_empty(), "an unrequired name owes no guard");
    let got = walk(&workflow(code, required, ""));
    assert_eq!(got.dependants, 0, "a job with no dependency owes no guard");

    // THE TRIGGER RULE. A workflow producing a required name triggers on the
    // allowed events and on nothing else, and always on the two mandatory ones.
    let got = walk(&workflow(code, required, ""));
    assert!(got.triggers.is_empty(), "{:?}", got.triggers);
    let got = walk(&workflow(with_dispatch, required, ""));
    assert!(got.triggers.is_empty(), "a dispatch trigger is allowed");
    let got = walk(&workflow(
        "  pull_request:\n  merge_group:\n  push:\n  issue_comment:",
        required,
        "",
    ));
    assert_eq!(got.triggers.len(), 1, "{:?}", got.triggers);
    assert!(
        got.triggers[0].contains("`issue_comment`") && got.triggers[0].contains("w.yml"),
        "the event and the file are named: {:?}",
        got.triggers
    );
    let got = walk(&workflow("  push:", required, ""));
    assert_eq!(
        got.triggers.len(),
        2,
        "both mandatory events: {:?}",
        got.triggers
    );
    let got = walk(&workflow("  schedule:", "Ordinary job", ""));
    assert!(
        got.triggers.is_empty(),
        "a workflow producing no required name triggers on anything"
    );

    // A JOB WITH NO `name:` reports under its key.
    let keyed = format!(
        "name: synthetic\non:\n{code}\n\njobs:\n  Lint:\n    runs-on: ubuntu-latest\n    \
         steps:\n      - run: true\n"
    );
    let got = walk_required_context_jobs("w.yml", &keyed, &["Lint".to_string()]);
    assert_eq!(
        got.judged, 1,
        "a job with no `name:` is judged under its key"
    );
}

/// The name matcher: literal pieces, matrix legs, and the names that credit
/// nothing.
#[test]
fn a_job_name_produces_only_the_contexts_its_matrix_can_report() {
    let no_legs = MatrixLegs::new();
    let mut legs = MatrixLegs::new();
    legs.insert(
        "shard".to_string(),
        ["0", "1"].iter().map(|s| (*s).to_string()).collect(),
    );
    let sharded = "Test (Linux) shard ${{ matrix.shard }}";

    // A PLAIN NAME is compared whole.
    assert_eq!(name_produces_context("Lint", "Lint", &no_legs), Ok(true));
    assert_eq!(
        name_produces_context("Lint", "Lint job", &no_legs),
        Ok(false)
    );

    // A MATRIX NAME produces the legs the matrix declares and no others.
    assert_eq!(
        name_produces_context(sharded, "Test (Linux) shard 1", &legs),
        Ok(true)
    );
    assert_eq!(
        name_produces_context(sharded, "Test (Linux) shard 3", &legs),
        Ok(false),
        "a leg the matrix does not run reports nothing"
    );
    assert_eq!(
        name_produces_context(sharded, "Test (macOS) shard 0", &legs),
        Ok(false),
        "and another job's name reports none of its contexts"
    );

    // A KEY THE MATRIX DOES NOT DECLARE is a refusal naming the placeholder,
    // never a match on the literal pieces around it.
    let why = name_produces_context(sharded, "Test (Linux) shard 3", &no_legs)
        .expect_err("an undeclared key is refused");
    assert!(
        why.contains("${{ matrix.shard }}") && why.contains(sharded),
        "the placeholder and the name are named: {why}"
    );
    let other_key = name_produces_context(
        "Test (Linux) shard ${{ matrix.missing }}",
        "Test (Linux) shard 0",
        &legs,
    )
    .expect_err("a key outside the matrix is refused");
    assert!(
        other_key.contains("${{ matrix.missing }}"),
        "the key it could not read is named: {other_key}"
    );
    // A placeholder that reads something other than a matrix key is refused the
    // same way.
    let not_matrix = name_produces_context(
        "Test (Linux) shard ${{ github.run_id }}",
        "Test (Linux) shard 0",
        &legs,
    )
    .expect_err("a placeholder outside the matrix is refused");
    assert!(
        not_matrix.contains("${{ github.run_id }}"),
        "the expression is named: {not_matrix}"
    );
    // And so is a placeholder that never closes.
    assert!(
        name_produces_context(
            "Test (Linux) shard ${{ matrix.shard",
            "Test (Linux) shard 0",
            &legs
        )
        .is_err(),
        "an unterminated placeholder is refused"
    );

    // A MATRIX CARRYING `exclude:` reports no legs at all to this reader, so a
    // name over it is refused rather than credited for a leg that may be gone.
    let excluded = String::from("  j:\n    name: Test (Linux) shard ${{ matrix.shard }}\n")
        + "    strategy:\n      matrix:\n        shard: [0, 1, 2, 3]\n"
        + "        exclude:\n          - shard: 3\n";
    let excluded_legs = job_matrix_legs(&excluded);
    assert!(
        excluded_legs.is_empty(),
        "a matrix with `exclude:` is not one this reader models"
    );
    assert!(
        name_produces_context(sharded, "Test (Linux) shard 3", &excluded_legs).is_err(),
        "so the name over it is refused"
    );

    // A NAME WHOSE LITERALS CANNOT REACH THE CONTEXT is no concern of the
    // required list, however little of it this walk can expand: this is what
    // keeps the release lanes, whose matrices carry `include:`, out of the way.
    assert_eq!(
        name_produces_context("Build ${{ matrix.target }}", "Lint", &no_legs),
        Ok(false)
    );
    assert_eq!(
        name_produces_context("${{ matrix.job }}", "Lint", &legs),
        Err("this walk cannot expand `${{ matrix.job }}` in `${{ matrix.job }}`".to_string()),
        "a name that is all placeholder could be any context, so it is refused"
    );
}

/// Twenty distinct rows read as twenty, past a comment row and a blank row.
#[test]
fn the_required_context_export_reads_twenty_distinct_rows() {
    let twenty: Vec<String> = (0..20).map(|n| format!("Check {n}")).collect();
    let text = format!("# a header\n\n{}\n", twenty.join("\n"));
    assert_eq!(
        required_contexts_of("export", &text).len(),
        20,
        "twenty distinct rows read as twenty"
    );
}

/// A doubled name is refused, and the refusal says which name.
#[test]
#[should_panic(expected = "names `Check 7` twice")]
fn a_duplicated_export_row_is_refused_by_name() {
    let twenty: Vec<String> = (0..20).map(|n| format!("Check {n}")).collect();
    let text = format!("# a header\n\n{}\n", twenty.join("\n")).replace("Check 19", "Check 7");
    let _ = required_contexts_of("export", &text);
}

/// A name whose matrix this walk cannot read fails the live walk by name.
#[test]
#[should_panic(expected = "cannot expand `${{ matrix.shard }}`")]
fn a_matrix_name_the_walk_cannot_expand_fails_it() {
    let text = String::from("name: synthetic\non:\n  pull_request:\n  merge_group:\n")
        + "\njobs:\n  j:\n    name: Test (Linux) shard ${{ matrix.shard }}\n"
        + "    runs-on: ubuntu-latest\n    steps:\n      - run: true\n";
    let _ = walk_required_context_jobs("w.yml", &text, &["Test (Linux) shard 0".to_string()]);
}

/// The trigger reader and the condition reader, on the forms they have to
/// carry.
#[test]
fn the_trigger_block_and_the_event_condition_are_read_in_the_forms_the_tree_uses() {
    let mapping = "on:\n  pull_request:\n    types: [opened]\n  merge_group:\n  push:\n    \
                   branches: [main]\n  workflow_dispatch:\n  pull_request_review_comment:\n    \
                   types: [created]\n\njobs:\n";
    assert_eq!(
        workflow_trigger_events("w.yml", mapping),
        [
            "merge_group",
            "pull_request",
            "pull_request_review_comment",
            "push",
            "workflow_dispatch"
        ]
        .iter()
        .map(|e| (*e).to_string())
        .collect::<BTreeSet<_>>(),
        "the mapping form is the one the tree spells"
    );
    assert_eq!(
        workflow_trigger_events("w.yml", "on: [push, pull_request]\njobs:\n"),
        ["pull_request", "push"]
            .iter()
            .map(|e| (*e).to_string())
            .collect::<BTreeSet<_>>(),
        "an inline sequence is read too"
    );
    assert_eq!(
        workflow_trigger_events("w.yml", "on:\n  - push\n  - issues\njobs:\n"),
        ["issues", "push"]
            .iter()
            .map(|e| (*e).to_string())
            .collect::<BTreeSet<_>>(),
        "a block sequence is read too"
    );

    let admits = |expr: &str| events_a_condition_allows(expr).map(|s| s.into_iter().collect());
    assert_eq!(
        admits("github.event_name == 'push'"),
        Ok(vec!["push".to_string()]),
        "one equality admits one event"
    );
    assert_eq!(
        admits("github.event_name == 'push' || github.event_name == 'merge_group'"),
        Ok(vec!["merge_group".to_string(), "push".to_string()]),
        "a disjunction admits both"
    );
    assert_eq!(
        admits(
            "(github.event_name == 'push' || github.event_name == 'issues') && \
             github.event_name == 'push'"
        ),
        Ok(vec!["push".to_string()]),
        "a chain admits the intersection"
    );
    assert!(
        admits("github.event_name != 'push'").is_err(),
        "a negated test is not a shape this reader claims to know"
    );
    assert!(
        admits("contains('push issues', github.event_name)").is_err(),
        "nor is a containment test"
    );
}

/// The trigger reader refuses what it cannot classify, rather than reading an
/// empty trigger set.
#[test]
#[should_panic(expected = "is not an event name this walk can read")]
fn a_trigger_block_row_that_is_no_event_name_fails_the_walk() {
    workflow_trigger_events("w.yml", "on:\n  Push:\n\njobs:\n");
}

/// And a workflow whose `on:` block yields nothing is a reader that stopped
/// reading, not a workflow that runs on nothing.
#[test]
#[should_panic(expected = "no trigger was read out of its `on:` block")]
fn an_empty_trigger_block_fails_the_walk() {
    workflow_trigger_events("w.yml", "jobs:\n  j:\n    runs-on: ubuntu-latest\n");
}

// Container-job shell discipline.
//
// WHY THIS EXISTS. A `run:` step with no `shell:` uses the runner's default
// shell. On a hosted runner that default is bash; inside a `container:` it is
// the image's `/bin/sh`, which is dash on the `ros:<distro>-ros-base` images.
// dash rejects `set -o pipefail` (a bash extension) and the `[[ ... ]]`
// conditional, so a container step written in bash but not DECLARING bash dies
// at its first such line with `set: Illegal option -o pipefail`. That is what
// took every `rmw distro lanes` job on the older images red on each push to
// main from 2026-09-28 on: the cache-prune-tools step ran `set -euo pipefail`
// under the container default sh. The lyrical image alone happened to answer
// with a pipefail-capable sh, which is exactly why a per-image default is not
// something to rely on.
//
// SCOPE. Only jobs that declare `container:` are judged. A host job's default
// shell is bash, so its `set -euo pipefail` works with no `shell:` line, and
// the workspace has many such steps; flagging them would be a false demand.
// A container job that genuinely wants sh can still write `shell: sh`, and then
// a bash-only construct in it is a real defect this walk reports.
//
// The oracle is the branch order of `run:` text against the declared shell,
// derived here from string tokens, never from the workflow it checks; the
// synthetic case in `the_container_bash_shell_walk_discriminates` reddens and
// greens it on input that is not the real tree.

/// Substring markers for constructs a container step's default shell (dash on
/// the ROS base images) may not accept. `pipefail` is a bash extension dash
/// refuses (as in `set -euo pipefail`); the `set -o` marker is deliberately
/// conservative, matching the POSIX options dash DOES run (`errexit` and the
/// like) too, since flagging one of those only asks the step to name
/// `shell: bash`, which is always safe. The bash `[[ ... ]]` conditional is a
/// third construct dash refuses; it is matched by [`run_uses_bash_test_bracket`],
/// not a substring, because a bare `[[` can also begin a POSIX class (`[[:`).
const BASH_ONLY_MARKERS: &[&str] = &["pipefail", "set -o"];

/// Does the run script use the bash `[[ ... ]]` conditional? A plain `[[`
/// substring will not do: a POSIX bracket expression such as `[[:space:]]` (a
/// character class dash runs) also contains `[[`. The bash conditional writes
/// `[[` before whitespace or the start of its expression; a POSIX class writes
/// `[[:`. So a `[[` counts unless the byte right after it is `:`.
fn run_uses_bash_test_bracket(run: &str) -> bool {
    let bytes = run.as_bytes();
    let mut i = 0;
    while i + 1 < bytes.len() {
        if bytes[i] == b'[' && bytes[i + 1] == b'[' && bytes.get(i + 2) != Some(&b':') {
            return true;
        }
        i += 1;
    }
    false
}

/// Does a step's `run:` script use a construct only bash accepts? The `pipefail`
/// and `set -o` markers are matched as substrings, so one inside a shell comment
/// or a string in the script still counts (the fail-safe direction: the only
/// consequence is asking the step to name `shell: bash`, which is always safe);
/// the bash `[[ ... ]]` conditional is matched by [`run_uses_bash_test_bracket`],
/// which does not mistake a POSIX class for it.
fn run_needs_bash(run: &str) -> bool {
    BASH_ONLY_MARKERS.iter().any(|marker| run.contains(marker)) || run_uses_bash_test_bracket(run)
}

/// Does a `shell:` value name a bash-family shell? Its first word is `bash`
/// (`shell: bash`, `shell: bash -e {0}`), so a build's own bash invocation is
/// honoured while `shell: sh`, `shell: dash` and `shell: pwsh` are not.
fn shell_is_bash(shell: Option<&str>) -> bool {
    shell.is_some_and(|value| value.split_whitespace().next() == Some("bash"))
}

/// Does this job block declare a `container:` at its own key indent?
///
/// Read at four-space indent (the job id sits at two, its keys at four), so a
/// `container:` word inside a `run:` script or a comment declares nothing.
fn job_has_container(block: &str) -> bool {
    block.lines().any(|line| {
        indent_of(line) == JOB_KEY_INDENT.len() && line.trim_start().starts_with("container:")
    })
}

/// The `<key>:` scalar of one step block, folded, or `None` when the step has
/// no such key. `Err` for a scalar form [`read_scalar_value`] cannot classify,
/// which the caller turns into a failure rather than into "no value".
fn step_scalar_of(block: &[&str], key: &str) -> Result<Option<String>, String> {
    let Some(first) = block.first() else {
        return Ok(None);
    };
    let step_indent = indent_of(first);
    let token = format!("{key}:");
    for (i, line) in block.iter().enumerate() {
        let trimmed = line.trim_start();
        let rest = if indent_of(line) == step_indent + 2 {
            trimmed.strip_prefix(token.as_str())
        } else if indent_of(line) == step_indent && trimmed.starts_with("- ") {
            trimmed
                .strip_prefix("- ")
                .and_then(|r| r.strip_prefix(token.as_str()))
        } else {
            None
        };
        if let Some(rest) = rest {
            return read_scalar_value(key, rest, block, i, step_indent + 2).map(Some);
        }
    }
    Ok(None)
}

/// The container run steps judged, and every step whose script needs bash but
/// does not declare it, for one workflow's text. `Err` for a `run:` or `shell:`
/// scalar the reader cannot classify (fails the caller, never a silent pass).
fn container_shell_findings(name: &str, text: &str) -> Result<(usize, Vec<String>), String> {
    let mut judged = 0usize;
    let mut violations = Vec::new();
    for (job, block) in jobs_of(text) {
        if !job_has_container(&block) {
            continue;
        }
        for step in step_blocks(&block) {
            let Some(run) = step_scalar_of(&step, "run")? else {
                continue; // a `uses:` step runs no shell of ours.
            };
            judged += 1;
            if !run_needs_bash(&run) {
                continue;
            }
            if shell_is_bash(step_scalar_of(&step, "shell")?.as_deref()) {
                continue;
            }
            let step_name = step_name_of(&step).unwrap_or_else(|| "<unnamed>".to_string());
            violations.push(format!(
                "  {name} / job `{job}` / step \"{step_name}\": the run script uses a \
                 bash-only construct (pipefail, `set -o`, or `[[`) but the step sets \
                 no `shell: bash`, so it runs under the container image's default \
                 shell (dash on the ROS base images), which refuses it"
            ));
        }
    }
    Ok((judged, violations))
}

/// Every container `run:` step that uses bash-only syntax names `shell: bash`.
///
/// The failure this pins shipped: the rmw distro jobs were red on every push to
/// main for days because a container step ran `set -euo pipefail` under the
/// image's default sh. It was invisible on ordinary pull requests because the
/// step runs only on the main branch (or an opt-in same-repo pull request) and
/// never in the merge queue, and the per-distro jobs are not required checks, so
/// a red job blocked nothing.
#[test]
fn every_container_run_step_with_bash_syntax_declares_bash_shell() {
    let texts = all_workflow_texts();
    let mut judged = 0usize;
    let mut container_workflows = 0usize;
    let mut violations = Vec::new();
    for (name, text) in &texts {
        let (step_count, found) =
            container_shell_findings(name, text).unwrap_or_else(|why| panic!("{name}: {why}"));
        if jobs_of(text)
            .iter()
            .any(|(_, block)| job_has_container(block))
        {
            container_workflows += 1;
        }
        judged += step_count;
        violations.extend(found);
    }

    // Rule 37: report what was judged, and treat judging nothing as a finding.
    // A zero here is not a clean tree: it is a container workflow that lost its
    // run steps to a parser change, or the last container workflow removed. Both
    // want a human, so the walk fails rather than passing vacuously.
    eprintln!(
        "container-shell walk: judged {judged} container run step(s) across \
         {container_workflows} container workflow(s) of {} total",
        texts.len()
    );
    assert!(
        judged > 0,
        "the container-shell walk judged ZERO run steps: either the step parser \
         found nothing in the container jobs (a broken walk) or no workflow \
         declares `container:` any more (update this floor deliberately). Total \
         workflows read: {}",
        texts.len()
    );
    assert!(
        violations.is_empty(),
        "{} container run step(s) use bash-only syntax without `shell: bash`, so \
         they run under the image default shell (dash on the ROS base images) and \
         die on the first such line:\n{}\n\n(judged {judged} container run steps)",
        violations.len(),
        violations.join("\n"),
    );
}

/// The walk reddens on a bad step and greens on a good one, on SYNTHETIC input
/// so its own correctness does not depend on the tree it guards.
#[test]
fn the_container_bash_shell_walk_discriminates() {
    // A container step with a bash-only construct and no shell is a violation.
    let bad = "jobs:\n  probe:\n    container: ros:jazzy-ros-base\n    steps:\n      \
               - name: install tools\n        run: |\n          set -euo pipefail\n          \
               echo hi\n";
    let (judged, found) = container_shell_findings("bad.yml", bad).expect("classifies");
    assert_eq!(judged, 1, "the container run step is judged");
    assert_eq!(
        found.len(),
        1,
        "a pipefail step under a container default shell is a violation: {found:?}"
    );

    // The same script naming `shell: bash` is fine.
    let good = "jobs:\n  probe:\n    container: ros:jazzy-ros-base\n    steps:\n      \
                - name: install tools\n        shell: bash\n        run: |\n          \
                set -euo pipefail\n          echo hi\n";
    let (_judged, found) = container_shell_findings("good.yml", good).expect("classifies");
    assert!(
        found.is_empty(),
        "the same script under `shell: bash` is fine: {found:?}"
    );

    // An explicit non-bash shell with a bash-only construct is still a violation
    // (it is exactly the shape that broke: the image default is such a shell).
    let explicit_sh = "jobs:\n  probe:\n    container: ros:jazzy-ros-base\n    steps:\n      \
                       - name: install tools\n        shell: sh\n        run: |\n          \
                       set -euo pipefail\n          echo hi\n";
    let (_judged, found) = container_shell_findings("sh.yml", explicit_sh).expect("classifies");
    assert_eq!(
        found.len(),
        1,
        "a bash-only construct under an explicit non-bash shell is a violation: {found:?}"
    );

    // A container step with no bash-only construct needs no shell.
    let plain = "jobs:\n  probe:\n    container: ros:jazzy-ros-base\n    steps:\n      \
                 - name: run a script\n        run: bash tools/x.sh\n";
    let (judged, found) = container_shell_findings("plain.yml", plain).expect("classifies");
    assert_eq!(judged, 1, "the plain run step is judged");
    assert!(
        found.is_empty(),
        "a run with no bash-only construct needs no shell: {found:?}"
    );

    // A HOST job (no container) with the same bash-only construct is NOT judged:
    // its default shell is bash. This pins the container scope.
    let host = "jobs:\n  probe:\n    runs-on: ubuntu-latest\n    steps:\n      \
                - name: classify\n        run: |\n          set -euo pipefail\n          \
                echo hi\n";
    let (judged, found) = container_shell_findings("host.yml", host).expect("classifies");
    assert_eq!(
        judged, 0,
        "a host job is outside the scope, so nothing is judged"
    );
    assert!(
        found.is_empty(),
        "and nothing is reported for it: {found:?}"
    );

    // A POSIX character class (`[[:space:]]`) contains `[[` but is not the bash
    // `[[ ... ]]` conditional; dash runs it, so a container step using one is
    // not flagged.
    let posix_class = "jobs:\n  probe:\n    container: ros:jazzy-ros-base\n    steps:\n      \
                       - name: grep\n        run: grep -E '[[:space:]]' file\n";
    let (judged, found) = container_shell_findings("posix.yml", posix_class).expect("classifies");
    assert_eq!(judged, 1, "the container run step is judged");
    assert!(
        found.is_empty(),
        "a POSIX character class is not the bash conditional and must not be flagged: {found:?}"
    );

    // The bash `[[ ... ]]` conditional under a container default shell IS flagged.
    let bash_test = "jobs:\n  probe:\n    container: ros:jazzy-ros-base\n    steps:\n      \
                     - name: test\n        run: |\n          [[ -n \"$X\" ]] && echo ok\n";
    let (_judged, found) = container_shell_findings("bashtest.yml", bash_test).expect("classifies");
    assert_eq!(
        found.len(),
        1,
        "the bash [[ ... ]] conditional with no shell: bash is a violation: {found:?}"
    );
}

/// Every `.yml`/`.yaml` under `.github/workflows`, by file name, unmodified.
///
/// Unlike [`pr_blocking_workflow_texts`] this keeps comments and every trigger:
/// the container-shell rule reads `run:` scripts, where a `#` is shell, not a
/// YAML comment, and applies to workflows (like `rmw-distros.yml`) that run on
/// push rather than on every pull request.
fn all_workflow_texts() -> BTreeMap<String, String> {
    let dir = repo_root().join(".github/workflows");
    let entries =
        std::fs::read_dir(&dir).unwrap_or_else(|e| panic!("cannot read {}: {e}", dir.display()));
    let mut out = BTreeMap::new();
    for entry in entries {
        let path = entry
            .unwrap_or_else(|e| panic!("reading {}: {e}", dir.display()))
            .path();
        let is_yaml = path
            .extension()
            .is_some_and(|ext| ext == "yml" || ext == "yaml");
        if !is_yaml {
            continue;
        }
        let name = path
            .file_name()
            .expect("a dir entry has a file name")
            .to_string_lossy()
            .into_owned();
        let text = std::fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
        out.insert(name, text);
    }
    assert!(!out.is_empty(), "no workflow files under {}", dir.display());
    out
}

// ---------------------------------------------------------------------------
// The harness path rule, per path and per event, and the harness job.
// ---------------------------------------------------------------------------

/// The job id of the job that checks the `harness/` folder.
const HARNESS_JOB: &str = "harness";

/// What one classifier run printed: the `selection: reason=` token and every
/// `<class>=<value>` line, by class name.
#[cfg(unix)]
struct ClassifierAnswer {
    reason: String,
    classes: BTreeMap<String, String>,
}

/// `tools/scripts/ci_changed_paths.sh` on `paths`, with the event and the
/// switch set explicitly, so the job environment of a CI run reaches neither.
#[cfg(unix)]
fn run_classifier(event: &str, switch: &str, paths: &[&str]) -> ClassifierAnswer {
    use std::io::Write;
    use std::process::{Command, Stdio};

    let script = repo_root().join("tools/scripts/ci_changed_paths.sh");
    let mut child = Command::new("bash")
        .arg(&script)
        .env("GITHUB_EVENT_NAME", event)
        .env("CI_SELECTION", switch)
        .current_dir(repo_root())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap_or_else(|e| panic!("running {}: {e}", script.display()));
    let input: String = paths.iter().map(|p| format!("{p}\n")).collect();
    child
        .stdin
        .take()
        .expect("the classifier's stdin is piped")
        .write_all(input.as_bytes())
        .unwrap_or_else(|e| panic!("writing the changed paths to the classifier: {e}"));
    let out = child
        .wait_with_output()
        .unwrap_or_else(|e| panic!("waiting for the classifier: {e}"));
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "[{event} {switch}] {paths:?}: the classifier failed\nstdout:\n{stdout}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let mut reason = None;
    let mut classes = BTreeMap::new();
    for line in stdout.lines() {
        if let Some(token) = line.strip_prefix("selection: reason=") {
            reason = Some(token.to_string());
        } else if let Some((class, value)) = line.split_once('=') {
            classes.insert(class.to_string(), value.to_string());
        }
    }
    ClassifierAnswer {
        reason: reason.unwrap_or_else(|| {
            panic!("[{event} {switch}] {paths:?}: no `selection: reason=` line in\n{stdout}")
        }),
        classes,
    }
}

/// The harness path rule, evaluated per path and per event against
/// hand-written answers.
///
/// A harness-only change selects no package on a pull request AND on a merge
/// group; a harness path beside any other path selects every package; a
/// `push` or a dispatch selects every package whatever it touched; and the
/// switch stops the rule on both events it applies to.
///
/// Each row is `<event>|<switch>|<paths>|<code>|<pkgs>|<reason>`,
/// `,` separating paths. `<pkgs>` is `[]`, `every` for the array a `push` run
/// prints, or a package name: neither of those, and holding that package.
#[cfg(unix)]
#[test]
fn the_harness_path_rule_is_evaluated_per_path_and_per_event() {
    const ROWS: &[&str] = &[
        "pull_request|on|harness/install.sh|false|[]|harness",
        "pull_request|on|harness/install.sh,harness/tests/test_pins.py|false|[]|harness",
        "pull_request|on|harness/README.md|false|[]|docs:md,harness",
        "pull_request|on|harness/install.sh,crates/cerulion_viz/bin/cerulion_vizd/src/main.rs\
         |true|every|harness-mixed",
        "pull_request|on|harness/install.sh,README.md|true|every|harness-mixed",
        "pull_request|on|harness/Cargo.toml|true|every|workspace-input:Cargo.toml",
        "pull_request|on|harnessx/install.sh|true|every|unknown-path",
        "pull_request|on|crates/cerulion_viz/bin/cerulion_vizd/src/harness/mod.rs\
         |true|cerulion_vizd|crates:cerulion_vizd",
        "pull_request|on||false|[]|none",
        "pull_request|off|harness/install.sh|true|every|switch:off",
        "merge_group|on|harness/install.sh|false|[]|harness",
        "merge_group|on|harness/install.sh,crates/cerulion_viz/bin/cerulion_vizd/src/main.rs\
         |true|every|event:merge_group",
        "merge_group|on|crates/cerulion_viz/bin/cerulion_vizd/src/main.rs\
         |true|every|event:merge_group",
        "merge_group|on||true|every|event:merge_group",
        "merge_group|off|harness/install.sh|true|every|switch:off",
        "push|on|harness/install.sh|true|every|event:push",
        "workflow_dispatch|on|harness/install.sh|true|every|event:workflow_dispatch",
    ];

    // The whole-workspace array, read once off a run every rule answers with
    // everything, and floored so an empty listing cannot stand in for it.
    let every = run_classifier("push", "on", &["Cargo.lock"])
        .classes
        .get("pkgs")
        .cloned()
        .expect("a push run prints `pkgs=`");
    assert!(
        every.starts_with('[')
            && every.matches('"').count() >= 40
            && every.contains("\"cerulion_core\""),
        "the every-member array reads `{every}`: the listing is not reaching the workspace"
    );

    let mut complaints = Vec::new();
    for row in ROWS {
        let fields: Vec<&str> = row.split('|').collect();
        let [event, switch, paths, code, pkgs, reason] = fields[..] else {
            panic!("the row `{row}` does not carry six fields");
        };
        let paths: Vec<&str> = paths.split(',').filter(|p| !p.is_empty()).collect();
        let got = run_classifier(event, switch, &paths);
        let class = |name: &str| got.classes.get(name).cloned().unwrap_or_default();
        let got_pkgs = class("pkgs");
        let pkgs_ok = match pkgs {
            "[]" => got_pkgs == "[]",
            "every" => got_pkgs == every,
            package => {
                got_pkgs != "[]"
                    && got_pkgs != every
                    && got_pkgs.contains(&format!("\"{package}\""))
            }
        };
        if class("code") != code || !pkgs_ok || got.reason != reason {
            complaints.push(format!(
                "  [{event} {switch}] {paths:?}: code={} reason={} pkgs={got_pkgs}; \
                 wanted code={code} reason={reason} pkgs {pkgs}",
                class("code"),
                got.reason
            ));
        }
    }
    assert!(
        complaints.is_empty(),
        "the classifier disagrees with the hand-written rows:\n{}",
        complaints.join("\n")
    );
}

/// Harness checks have no path or matrix gate. Only a proven queue result
/// for this exact job can replace its check on a push.
#[test]
fn the_harness_job_runs_its_checks_without_queue_proof() {
    let texts = workflow_texts();
    let ci = texts
        .get("ci.yml")
        .unwrap_or_else(|| panic!("ci.yml is not among the workflows"));
    let job = jobs_of(ci)
        .into_iter()
        .find(|(name, _)| name == HARNESS_JOB)
        .map(|(_, block)| block)
        .unwrap_or_else(|| panic!("ci.yml carries no `{HARNESS_JOB}` job"));

    assert!(
        matches!(job_if_of(&job), Some(Ok(cond)) if {
            let expr = condition_expression(&cond);
            expr != GUARD_CALL && without_queue_reuse(&job, &expr) == GUARD_CALL
        }),
        "the `{HARNESS_JOB}` job must use only the push reuse guard"
    );
    assert_eq!(
        job_needs_of(&job),
        vec![SELECTION_JOB],
        "the `{HARNESS_JOB}` job needs only the reuse decision"
    );
    assert!(
        !job.lines().any(|l| l.trim() == "strategy:"),
        "the `{HARNESS_JOB}` job carries a matrix: a matrix job reports per-leg names"
    );
    let steps = step_blocks(&job);
    assert!(
        steps.len() >= 2,
        "the `{HARNESS_JOB}` job has no check after its checkout"
    );
    for step in &steps {
        assert_eq!(
            step_if_of(step),
            Ok(None),
            "`{}` carries a step condition, which can skip a check",
            step_name_of(step).unwrap_or_else(|| "<unnamed>".to_string())
        );
    }
}
