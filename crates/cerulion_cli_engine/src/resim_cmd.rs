// SPDX-License-Identifier: AGPL-3.0-only
//! The `cerulion bag play --resim` **surface** over the replay
//! engine.
//!
//! # What this module is, and what it is not
//!
//! It is a **verb layer**. Every byte of re-execution, injection, capture and
//! byte-comparison still happens in [`crate::replay_cmd::run_replay`] and
//! [`crate::replay_engine`], which this surface does not touch. What moves here is
//! the *surface*: which flags are legal together, what the exit code means, and
//! what the operator is told when no verdict was asked for.
//!
//! # The two modes
//!
//! `--resim all` alone is **NEUTRAL**: it re-executes the bagged graph against
//! the CURRENT workspace build and reports what happened, but it makes **no
//! claim about whether the result matches the recording**. Divergence is the
//! product, not a failure — the agent-iteration loop (edit → build → resim →
//! score) consumes exactly this — so a completed re-execution is always exit 0.
//!
//! `--verify` turns it into the verifier: the byte-comparison verdict
//! renders and the stable 0/1/2/3/4/5/6 exit taxonomy applies unchanged.
//!
//! **Neutral is not silent, and it is not forgiving of failure.** "No verdict"
//! scopes exactly the two *comparison* outcomes — data violations (exit 1) and
//! the structural trace divergence (exit 6). Everything that means the
//! re-execution could not be performed keeps its loud exit: an unreadable or
//! not-replay-grade bag (2), a cdylib that would not load (3), a candidate node
//! that PANICKED mid-run (3), an internal error (5). A neutral resim that
//! swallowed those would report "exit 0" for a run that never happened, which
//! is the silent-failure class this repo has a rule against.
//!
//! # `--record-out`, and what stays reserved
//!
//! `--record-out PATH` writes the re-executed run's own output (the frames of
//! every graph-produced topic) to a fresh bag, and the `--report` JSON names it
//! as `record_out`. It shapes what the run PRODUCES, not the comparison, so it
//! is legal in BOTH modes, like `--duration` and `--strict-state`.
//!
//! `--score-topic TOPIC[:FIELD]` (a scalar trajectory over a re-executed
//! topic) is a RESERVED fork-mode flag: no name, short flag or value shape for
//! it is taken by anything here. `--resim <node,...>` (a partial cut) is
//! likewise reserved and refused by name today; see [`ResimSelection::parse`].
//!
//! # Platform gating — deliberately NOT inherited from the callee
//!
//! Almost everything here is platform-independent: parsing a selection, judging
//! a flag combination, classifying an exit code, rendering a summary. Only
//! [`run_resim`] and [`run_play_resim`] reach [`crate::replay_cmd`], which is
//! `#[cfg(unix)]` because the bag reader is — so ONLY those two carry the cfg.
//!
//! Inheriting `#[cfg(unix)]` wholesale from the callee
//! would break the non-Unix build outright (E0433): `main` names
//! [`resolve_play_mode`], [`PlayFlags`] and [`EXIT_USAGE`] UNCONDITIONALLY, to
//! refuse a malformed `--resim` invocation above the login gate, and nothing
//! about judging a flag combination is Unix-only. Hence [`ResimOptions`], a
//! platform-independent mirror of `replay_cmd::ReplayOptions` converted only
//! inside the gated half, and the exit-code constants re-declared here with a
//! `#[cfg(unix)]` compile-time equality assertion against `replay_cmd`'s so
//! they cannot drift.
//!
//! (The pre-auth usage refusal is the ungated reference that carries the
//! invariant. The pin does not care which
//! item does — it compares the two sides' `cfg`s, whatever they name.)
//!
//! `crates/cerulion_cli/src/cfg_symmetry_tests.rs` pins the split structurally: an
//! item that grows a `#[cfg(unix)]` here without `main` gaining a matching gate
//! fails a test, because a Unix host never compiles the non-Unix target.

use std::path::{Path, PathBuf};

#[cfg(unix)]
use crate::replay_cmd;
#[cfg(unix)]
use crate::replay_engine::ReplayOutcome;

/// Exit code 0 — the re-execution completed (and, under `--verify`, matched).
pub const EXIT_PASS: u8 = 0;
/// Exit code 1 — a data violation. `--verify` only.
pub const EXIT_VIOLATION: u8 = 1;
/// Exit code 3 — a node failed: cdylib load, or a PANIC-class execution
/// failure. Reported in BOTH modes.
pub const EXIT_NODE_FAILURE: u8 = 3;
/// Exit code 6 — the re-executed fire schedule diverged. `--verify` only.
pub const EXIT_TRACE_DIVERGENCE: u8 = 6;

// The codes above are re-declared rather than re-exported because this module
// is platform-independent while `replay_cmd` is `#[cfg(unix)]` (see the module
// docs). Re-declaring risks drift, so on the platform where BOTH exist the
// compiler proves they agree — a const assertion, evaluated at compile time,
// with no runtime cost and no way to silence it.
#[cfg(unix)]
const _: () = {
    assert!(EXIT_PASS == replay_cmd::EXIT_PASS);
    assert!(EXIT_VIOLATION == replay_cmd::EXIT_VIOLATION);
    assert!(EXIT_NODE_FAILURE == replay_cmd::EXIT_NODE_FAILURE);
    assert!(EXIT_TRACE_DIVERGENCE == replay_cmd::EXIT_TRACE_DIVERGENCE);
};

/// The knobs a resim threads into the engine — a platform-independent mirror of
/// `replay_cmd::ReplayOptions`, converted into it inside [`run_resim`] (the one
/// `#[cfg(unix)]` seam). Without the mirror the whole flag resolver would
/// inherit the bag reader's cfg, and with it the removal notice.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct ResimOptions {
    /// `--duration D` in NANOSECONDS of bag time — stop re-executing once a
    /// recorded boundary's clock target passes the run's bag-time ORIGIN plus
    /// this. The origin is the MINIMUM first-boundary target across the ranks,
    /// so one bound names one wall interval for all of them rather than each
    /// rank's own first D seconds.
    pub duration_bound_ns: Option<u64>,
    /// `--report PATH` (requires `--verify`).
    pub report_path: Option<PathBuf>,
    /// `--tolerance PATH` (requires `--verify`).
    pub tolerance_path: Option<PathBuf>,
    /// `--tolerance-profile <strict|cross-arch>` (requires `--verify`; mutually
    /// exclusive with `--tolerance`).
    pub tolerance_profile: Option<crate::tolerance::ToleranceProfile>,
    /// `--strict-state` — refuse the re-execution unless every executed node's
    /// state restored (carried across from `cerulion replay`).
    pub strict_state: bool,
    /// `--allow-param-change`: on a resume, run on the param values in force
    /// where they differ from the recorded ones instead of refusing.
    pub allow_param_change: bool,
    /// `--record-out PATH` (legal in both modes).
    pub record_out_path: Option<PathBuf>,
    /// `--feed-index-budget BYTES` (requires `--verify`).
    pub feed_index_budget: Option<u64>,
    /// `--verifier-record-budget COUNT` (legal in both resim modes).
    pub verifier_record_budget: Option<u64>,
}

/// Which nodes re-execute.
///
/// Only [`ResimSelection::All`] is buildable today. A partial cut is not
/// supported (it needs the three-bucket topic partition and the soundness
/// preflight), so a subset spelling is REFUSED by name rather than silently
/// widened to `all` — a resim that quietly re-executed the whole graph when you
/// asked for one node would report a verdict about code you did not select.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ResimSelection {
    /// Every node in the bagged graph re-executes — the whole-graph
    /// re-execution, reached through the new spelling.
    All,
}

impl ResimSelection {
    /// Parse the `--resim` value. `all` (exactly, lowercase) is the only
    /// accepted spelling; anything else is a loud refusal naming the gap and
    /// the value that IS accepted.
    pub fn parse(raw: &str) -> Result<Self, String> {
        if raw == "all" {
            return Ok(Self::All);
        }
        Err(format!(
            "`--resim {raw}` selects a SUBSET of the graph's nodes, which is not built \
             yet: only the whole-graph re-execution ships today. Use `--resim all` to \
             re-execute every node in the bag's graph."
        ))
    }
}

/// The raw `bag play` flag surface, as clap parsed it, before any legality
/// check. Presence — not value — is what the refusals key on, which is why
/// `rate` is an `Option` rather than a defaulted `f64`: clap's `default_value_t`
/// erases the difference between "the user asked for 1.0" and "the user asked
/// for nothing".
#[derive(Debug, Clone, Default)]
pub struct PlayFlags {
    /// `--resim <NODES|all>`.
    pub resim: Option<String>,
    /// `--verify`.
    pub verify: bool,
    /// `--rate N` — playback only.
    pub rate: Option<f64>,
    /// `--loop` — playback only.
    pub repeat: bool,
    /// `--topics TOPIC` — playback only.
    pub topics: Vec<String>,
    /// `--duration D` (SECONDS of bag time) — legal in BOTH halves: it bounds
    /// what EXECUTES / what is republished, never a verdict.
    pub duration: Option<f64>,
    /// `--start-offset S` (SECONDS of bag time) — playback only.
    pub start_offset: Option<f64>,
    /// `--report PATH` — resim + `--verify` only.
    pub report: Option<PathBuf>,
    /// `--tolerance PATH` — resim + `--verify` only.
    pub tolerance: Option<PathBuf>,
    /// `--tolerance-profile <strict|cross-arch>`: resim + `--verify` only.
    pub tolerance_profile: Option<crate::tolerance::ToleranceProfile>,
    /// `--strict-state` — resim only, in EITHER mode.
    pub strict_state: bool,
    /// `--allow-param-change`: resim only, in EITHER mode.
    pub allow_param_change: bool,
    /// `--record-out PATH`: resim only, in EITHER mode.
    pub record_out: Option<PathBuf>,
    /// `--feed-index-budget BYTES`: resim + `--verify` only.
    pub feed_index_budget: Option<u64>,
    /// `--verifier-record-budget COUNT`: resim only, in EITHER mode.
    pub verifier_record_budget: Option<u64>,
}

/// What a legal `bag play` invocation resolved to.
#[derive(Debug, Clone, PartialEq)]
pub enum PlayMode {
    /// Verbatim frame playback: the existing `bag play` verb, unchanged.
    Playback {
        /// The pace multiplier, defaulted here rather than by clap so presence
        /// stays observable at the refusal seam.
        rate: f64,
        /// `--loop`.
        repeat: bool,
        /// `--topics`.
        topics: Vec<String>,
        /// `--duration D` in NANOSECONDS of BAG TIME. Playback
        /// stops republishing once a channel has advanced that far through its
        /// OWN recorded timeline. `None` plays the whole bag.
        duration_bound_ns: Option<u64>,
        /// `--start-offset S` in NANOSECONDS of BAG TIME — skip
        /// the leading frames of each channel's own timeline. `None` starts at
        /// the beginning.
        start_offset_ns: Option<u64>,
    },
    /// Re-execution of the bagged graph.
    Resim {
        /// Which nodes re-execute.
        selection: ResimSelection,
        /// `--verify` — byte-compare and apply the exit taxonomy.
        verify: bool,
        /// Knobs threaded into the engine.
        options: ResimOptions,
    },
}

/// The playback-only flags, with the reason each is meaningless under a resim.
/// Named once so the refusal text and the docs cannot drift apart.
const PLAYBACK_ONLY: &[(&str, &str)] = &[
    (
        "--rate",
        "a resim runs on the recording's own gating clock (that is what makes it \
         reproducible), so there is no wall pace to multiply",
    ),
    (
        "--loop",
        "a resim is ONE deterministic re-execution of the bag; running it twice in one \
         process would not re-execute the same starting state",
    ),
    (
        "--topics",
        "a resim's topic set is decided by which nodes re-execute, not by a filter — \
         narrowing by node is `--resim <nodes>`, which is not built yet",
    ),
    (
        "--start-offset",
        "re-executing from the MIDDLE of a recording needs a per-rank resume ANCHOR \
         (the graph state each worker held at that instant), and a free-run recording \
         carries none — which is the same reason a mid-run free-run bag is refused at \
         the replay entry. Per-rank anchors are not supported yet; until \
         they land, a resim starts where the recording does",
    ),
];

/// The resim-only flags, with the reason each is meaningless under playback.
const RESIM_ONLY: &[(&str, &str)] = &[
    (
        "--verify",
        "there is nothing to verify: `bag play` without `--resim` re-publishes the \
         recorded frames verbatim, so they match the recording by construction",
    ),
    (
        "--report",
        "the report is a re-execution verdict; plain playback produces none",
    ),
    (
        "--tolerance",
        "a tolerance RELAXES a byte-comparison, and plain playback performs none",
    ),
    (
        "--tolerance-profile",
        "a tolerance profile governs byte-comparison verification, and plain playback performs none",
    ),
    (
        "--strict-state",
        "there is no node state to restore: playback re-publishes recorded frames \
         and executes nothing",
    ),
    (
        "--allow-param-change",
        "there is no anchor to resume from: playback re-publishes recorded frames \
         and executes nothing",
    ),
    (
        "--record-out",
        "plain playback republishes the recorded frames and re-executes nothing, so \
         there is no re-executed output to write",
    ),
    (
        "--feed-index-budget",
        "plain playback feeds no reads, so it builds no feed index to budget",
    ),
    (
        "--verifier-record-budget",
        "plain playback builds no verifier read log, frame index or schedule to budget",
    ),
];

/// Resolve a `bag play` invocation, refusing every illegal flag combination
/// LOUDLY and by name.
///
/// The refusals are grouped by the question they answer, and each names the
/// remedy rather than only the conflict:
///
/// 1. a playback-only flag under `--resim`,
/// 2. a resim-only flag with no `--resim`,
/// 3. a verify-only flag under a NEUTRAL resim.
///
/// Group 3 is the one worth arguing. `--tolerance` and `--report` both describe
/// a *verdict*: a tolerance widens the byte-comparison's accept band, and the
/// report's own `passed` / `violations` fields ARE the taxonomy neutral mode
/// declines to claim. Writing that JSON from a neutral run would hand the caller
/// the verdict through a field name while the exit code said no verdict was
/// made. `--duration` is different and is allowed in BOTH modes: it bounds how
/// much of the bag executes (or is republished), which is a question about the
/// run, not about the comparison. `--start-offset` is NOT: a resim would need a
/// per-rank resume ANCHOR to start in the middle, and no recording carries one
/// (the same reason a mid-run free-run bag is refused at the replay entry).
pub fn resolve_play_mode(flags: PlayFlags) -> Result<PlayMode, String> {
    let PlayFlags {
        resim,
        verify,
        rate,
        repeat,
        topics,
        duration,
        start_offset,
        report,
        tolerance,
        tolerance_profile,
        strict_state,
        allow_param_change,
        record_out,
        feed_index_budget,
        verifier_record_budget,
    } = flags;
    // Both bounds are BAG-TIME SECONDS, so both are validated the same way and
    // before anything else: a bound nobody can act on is a usage error, not a
    // silently-ignored flag.
    let duration_bound_ns = parse_bag_seconds("--duration", duration)?;
    let start_offset_ns = parse_bag_seconds("--start-offset", start_offset)?;

    let Some(raw) = resim else {
        // Playback. Refuse every resim-only flag, in declaration order.
        let present: [bool; 9] = [
            verify,
            report.is_some(),
            tolerance.is_some(),
            tolerance_profile.is_some(),
            strict_state,
            allow_param_change,
            record_out.is_some(),
            feed_index_budget.is_some(),
            verifier_record_budget.is_some(),
        ];
        if let Some((flag, why)) = RESIM_ONLY
            .iter()
            .zip(present)
            .find_map(|(entry, given)| given.then_some(*entry))
        {
            return Err(format!(
                "`{flag}` needs `--resim` — {why}. To RE-EXECUTE the bag's graph against your \
                 current build, run `cerulion bag play <bag> --resim all` (add `--verify` to \
                 byte-compare it against the recording)."
            ));
        }
        return Ok(PlayMode::Playback {
            rate: rate.unwrap_or(DEFAULT_RATE),
            repeat,
            topics,
            duration_bound_ns,
            start_offset_ns,
        });
    };

    let selection = ResimSelection::parse(&raw)?;

    // Playback-only flags under a resim.
    let present: [bool; 4] = [
        rate.is_some(),
        repeat,
        !topics.is_empty(),
        start_offset.is_some(),
    ];
    if let Some((flag, why)) = PLAYBACK_ONLY
        .iter()
        .zip(present)
        .find_map(|(entry, given)| given.then_some(*entry))
    {
        return Err(format!(
            "`{flag}` is a PLAYBACK flag and cannot be combined with `--resim` — {why}. Drop \
             `{flag}` to re-execute the graph, or drop `--resim` to play the recorded frames \
             back verbatim."
        ));
    }

    // Verify-only flags under a NEUTRAL resim.
    if !verify {
        for (flag, given) in [
            ("--report", report.is_some()),
            ("--tolerance", tolerance.is_some()),
            ("--tolerance-profile", tolerance_profile.is_some()),
        ] {
            if given {
                return Err(format!(
                    "`{flag}` needs `--verify` — a bare `--resim all` re-executes the graph and \
                     makes NO claim about whether the result matches the recording, so there is \
                     no verdict for `{flag}` to shape or persist. Add `--verify` to byte-compare \
                     against the recording."
                ));
            }
        }
    }

    if tolerance.is_some() && tolerance_profile.is_some() {
        return Err(
            "`--tolerance` and `--tolerance-profile` cannot be combined: pass either a tolerance \
             YAML file (`--tolerance <PATH>`) or a built-in profile (`--tolerance-profile \
             strict|cross-arch`), not both."
                .to_string(),
        );
    }

    if !verify && feed_index_budget.is_some() {
        return Err(
            "`--feed-index-budget` needs `--verify`: only a verifying resim feeds reads by \
             recorded identity, so a bare `--resim all` builds no feed index to budget. Add \
             `--verify` or drop the flag."
                .to_string(),
        );
    }

    if verifier_record_budget == Some(0) {
        return Err(
            "`--verifier-record-budget 0` leaves no room for any read, frame or schedule record: \
             pass a positive record count, or omit the flag to use the default."
                .to_string(),
        );
    }

    // `--record-out` shapes what the run PRODUCES, so it is legal in both modes.
    // One file cannot be both the verdict and the bag: refuse the collision by
    // name rather than let the second writer clobber the first.
    if let (Some(out), Some(rep)) = (&record_out, &report) {
        if same_destination(out, rep) {
            return Err(format!(
                "`--record-out` and `--report` name the same file ({}). The report is a JSON \
                 verdict and the output is a bag; give each its own path.",
                out.display()
            ));
        }
    }

    Ok(PlayMode::Resim {
        selection,
        verify,
        options: ResimOptions {
            duration_bound_ns,
            report_path: report,
            tolerance_path: tolerance,
            tolerance_profile,
            strict_state,
            allow_param_change,
            record_out_path: record_out,
            feed_index_budget,
            verifier_record_budget,
        },
    })
}

/// `bag play`'s pace default, applied in [`resolve_play_mode`] rather than by
/// clap so the flag's PRESENCE survives to the refusal seam.
pub const DEFAULT_RATE: f64 = 1.0;

/// Parse a BAG-TIME bound given in SECONDS into nanoseconds.
///
/// Seconds because that is the unit a bag's own duration is quoted in
/// everywhere else an operator meets it (`bag info`, the play summary), and
/// FRACTIONAL because sub-second bounds are the useful ones on a 1 kHz graph.
///
/// A value that cannot be a duration is a USAGE error and is refused by name
/// rather than clamped: silently reading `--duration -1` as "the whole bag"
/// would make the flag lie about what it did.
fn parse_bag_seconds(flag: &str, secs: Option<f64>) -> Result<Option<u64>, String> {
    let Some(v) = secs else { return Ok(None) };
    if !v.is_finite() || v < 0.0 {
        return Err(format!(
            "`{flag} {v}` is not a duration — it must be a finite, non-negative number of \
             SECONDS of bag time (fractional accepted, e.g. `{flag} 12.5`). Omit it to cover \
             the whole recording."
        ));
    }
    // `f64` holds every nanosecond value a real bag can carry exactly enough
    // for a bound (a 2^53 ns bag is ~104 days), and the saturating cast keeps
    // an absurd ask from wrapping into a tiny one.
    Ok(Some((v * 1e9) as u64))
}

/// The projection of a [`ReplayOutcome`] the resim surface reads.
///
/// A thin struct rather than the outcome itself, for one reason: the exit
/// classifier and the neutral renderer are the two places this surface actually
/// decides anything, and they must be oracle-testable against hand-written
/// inputs. Building a whole `ReplayOutcome` in a test would couple this
/// module's oracles to the engine's field list — the engine that this surface
/// deliberately does not touch.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResimReport {
    /// Every candidate node that suffered a PANIC-CLASS failure, as
    /// `(node_id, reason)` — exit 3 in BOTH modes, and rendered in both, since
    /// a crash is the one thing a neutral resim must never report silently.
    pub node_failures: Vec<(String, String)>,
    /// The re-executed fire schedule diverged from the recording.
    pub trace_diverged: bool,
    /// The recorded EDGE READS did not reproduce: the redundant per-edge
    /// verifier retained a divergence, or the read gate reported a recorded read
    /// the re-execution never produced. Exit 6 beside
    /// [`Self::trace_diverged`], and a FIELD of its own rather than a widening
    /// of that one, because the two name different evidence and a reader keying
    /// on the fire comparator must not be told a fire schedule diverged when the
    /// finding is an edge read.
    pub read_log_diverged: bool,
    /// Every data violation the engine recorded, as `(topic, detail)`.
    ///
    /// Carried because the topic TALLY cannot express all of them, and the
    /// neutral renderer must never make a claim wider than its evidence. The
    /// shipping instance is the engine's rule 5e: when a bag's `record_health.json`
    /// is lossy but no PER-TOPIC violation attributed the loss, the engine adds
    /// one global `RecordSideTapLoss` violation under the sentinel topic
    /// `(recording)` — and it does so ONLY on the branch where `violations`,
    /// `trace_divergence` and `node_failures` are all empty
    /// (the global catch-all in `replay_engine.rs`). That
    /// precondition is exactly `topics_passed == topics_checked`, so the
    /// violation can never move `topics_checked - topics_passed`: reading the
    /// tally alone, a lossy recording is INDISTINGUISHABLE from a perfect
    /// match, and the summary claimed the latter every single time the
    /// catch-all fired.
    pub violations: Vec<(String, String)>,
    /// The engine's own pass flag (no violations, no divergence, no failure).
    pub passed: bool,
    /// Recorded steps actually re-executed.
    pub ticks_replayed: usize,
    /// Graph-produced topics the diff considered.
    pub topics_checked: usize,
    /// How many of those matched byte-for-byte.
    pub topics_passed: usize,
    /// The range a Flashback capture DECLARED its resume covers, as
    /// `(through_ns, frames beyond it)`.
    ///
    /// `None` for every `--record` bag. Carried into the neutral projection
    /// because a bare `re-executed N step(s)` line cannot say that the bag held
    /// frames the re-execution deliberately did not reach — and a neutral resim
    /// makes no verdict, so an unreported exclusion would leave the operator with
    /// no signal at all that the range stopped short of the window.
    ///
    /// A TOTAL rather than the per-topic map: the neutral summary's job is to
    /// say that a bounded remainder exists and where the bound is, and the
    /// per-topic breakdown is in the `--report` JSON for a reader who wants it.
    pub covered_range: Option<(u64, usize)>,
    /// The COORDINATION caveat line, already rendered, or `None` when the
    /// contract applied needs no word on the terminal.
    ///
    /// A recording stamped `free_run` or `lockstep` re-executes under exactly
    /// that contract, which a reader cannot act on, so it is `None`; the
    /// INFERRED lockstep of a bag with no stamp is an assumption the replay
    /// made, so it is carried and printed. The verify-mode verdict
    /// (`replay_engine::render_verdict`) applies the same rule.
    ///
    /// Carried as the RENDERED line rather than as the two fields: the text and
    /// the rule live in exactly one function
    /// (`replay_engine::render_coordination_line`), which is Unix-only, while
    /// everything that consumes a `ResimReport` is not.
    pub coordination: Option<String>,
    /// The environment block, already rendered: a `WARNING:` line for each
    /// environment variable that can change the re-execution and differs from
    /// the recording, then at most one `NOTE:` counting the other differing
    /// variables. Empty when the environment matches, and for a bag that
    /// carries no `env.json`.
    ///
    /// Carried as rendered lines for the reason [`Self::coordination`] is: the
    /// text and the rule that picks the variables worth a warning live in one
    /// Unix-only function in `replay_engine`, which the verify verdict prints
    /// from too, while everything that consumes a `ResimReport` is
    /// platform-independent. Printed on both arms of [`render_resim_summary`],
    /// the crash arm included, because nothing else prints these lines there.
    pub env_lines: Vec<String>,
    /// Every bag-fed injection ANOMALY, as
    /// `(rank, topic, detail)`.
    ///
    /// Carried into the neutral projection for the reason the covered range is:
    /// a neutral resim makes no verdict, so the ONE thing it can still do wrong
    /// is let the operator believe the re-execution saw what the recording saw.
    /// An anomaly says it did not — the harness and the recording disagree about
    /// a topic's frame stream — and reporting it only under `--verify` would
    /// leave a bare `--resim` reporting a difference count with no way to know
    /// the inputs differed first.
    ///
    /// The `detail` sentence carries the kind's own wording, so the projection
    /// does not also have to carry the kind.
    pub injection_anomalies: Vec<(u32, String, String)>,
    /// Every node the harness UNDER-FED, as
    /// `(rank, node_id, empty refills)`.
    ///
    /// The sibling of [`Self::injection_anomalies`] one layer down: the frames
    /// reached the topic but not the node's burst, so the node fired on its held
    /// head. Same reason for carrying it into the neutral mode — it is the cause
    /// an observed difference would otherwise be silently attributed to the
    /// candidate.
    pub input_shortfalls: Vec<(u32, String, u64)>,
    /// The external (driver) `NOTE:` lines, already rendered by
    /// `replay_engine::render_driver_input_lines`, the text the verify verdict
    /// prints: the topics drivers write, which the comparison and
    /// [`Self::topics_checked`] leave out wholly or in part, and the driver
    /// topics not fed or not read. Empty for a graph with no driver. Carried as
    /// rendered lines for the reason [`Self::coordination`] is.
    pub driver_lines: Vec<String>,
    /// The comparison left a driver's frames out
    /// (`DriverInputsReport::leaves_driver_frames_out`), so a match covers
    /// less than every frame the re-executed graph published.
    pub driver_frames_uncompared: bool,
}

impl ResimReport {
    /// Project an engine outcome onto the fields the surface reads.
    ///
    /// `#[cfg(unix)]` with its argument type — `ReplayOutcome` lives in the
    /// Unix-only engine. Everything that CONSUMES a `ResimReport` stays
    /// platform-independent, which is why the projection is a separate step.
    #[cfg(unix)]
    pub fn from_outcome(o: &ReplayOutcome) -> Self {
        Self {
            node_failures: o
                .node_failures
                .iter()
                .map(|f| (f.node_id.clone(), f.reason.clone()))
                .collect(),
            trace_diverged: o.trace_divergence.is_some(),
            read_log_diverged: o.read_log_verdict.is_some(),
            violations: o
                .violations
                .iter()
                .map(|v| (v.topic.clone(), v.detail.clone()))
                .collect(),
            passed: o.passed,
            ticks_replayed: o.ticks_replayed,
            topics_checked: o.topics_checked,
            topics_passed: o.topics_passed,
            covered_range: o
                .covered_range
                .as_ref()
                .map(|c| (c.through_ns, c.trailing_frames.values().sum())),
            coordination: crate::replay_engine::render_coordination_line(&o.coordination),
            env_lines: crate::replay_engine::render_env_divergence_lines(&o.env_divergence),
            injection_anomalies: o
                .injection_anomalies
                .iter()
                .map(|a| (a.rank, a.topic.clone(), a.detail.clone()))
                .collect(),
            input_shortfalls: o
                .replay_input_shortfalls
                .iter()
                .map(|s| (s.rank, s.node_id.clone(), s.count))
                .collect(),
            driver_lines: o.driver_inputs.as_ref().map_or_else(Vec::new, |d| {
                crate::replay_engine::render_driver_input_lines(d, o.topics_checked)
            }),
            driver_frames_uncompared: o
                .driver_inputs
                .as_ref()
                .is_some_and(crate::replay_engine::DriverInputsReport::leaves_driver_frames_out),
        }
    }
}

/// Whether two output paths name the same file, however each is spelled.
///
/// Neither need exist yet, so an existing path is resolved whole (following any
/// symlink) and a new one by its parent directory plus its file name. `out.mcap`
/// and `./out.mcap` compare equal; so do a path and a symlink to it.
pub fn same_destination(a: &Path, b: &Path) -> bool {
    fn resolve(p: &Path) -> PathBuf {
        // Follow a symlink chain by hand: a DANGLING link cannot be
        // canonicalized, yet a writer opening it creates its target. There is
        // no hop cutoff, so no chain is too long to be seen through; a link
        // already visited is a cycle, which no writer can open, and ends it.
        let mut cur = p.to_path_buf();
        let mut seen = std::collections::HashSet::new();
        while seen.insert(cur.clone()) {
            let is_link = cur
                .symlink_metadata()
                .map(|m| m.file_type().is_symlink())
                .unwrap_or(false);
            let Some(target) = is_link.then(|| std::fs::read_link(&cur).ok()).flatten() else {
                break;
            };
            cur = if target.is_absolute() {
                target
            } else {
                cur.parent().unwrap_or_else(|| Path::new("")).join(target)
            };
        }
        if let Ok(full) = cur.canonicalize() {
            return full;
        }
        let parent = cur
            .parent()
            .filter(|d| !d.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        match (parent.canonicalize(), cur.file_name()) {
            (Ok(dir), Some(name)) => dir.join(name),
            _ => std::path::absolute(&cur).unwrap_or(cur),
        }
    }
    resolve(a) == resolve(b)
}

/// The final exit code once a `--record-out` bag may have failed to finish.
///
/// A requested bag that could not be finished must not vanish under exit 0, so a
/// passing run becomes an internal error. Any other code (a crash, a violation, a
/// divergence) is a verdict of its own and stands.
#[cfg(unix)]
fn artifact_exit(code: u8, record_out_failed: bool) -> u8 {
    if code == EXIT_PASS && record_out_failed {
        replay_cmd::ReplayError::Internal {
            reason: String::new(),
        }
        .exit_code()
    } else {
        code
    }
}

/// Pick the exit code for a completed re-execution.
///
/// A NEUTRAL resim declines exactly the two COMPARISON outcomes: byte
/// violations (exit 1) and a SCHEDULE divergence (exit 6), which is either the
/// fire comparator's or the read log's. Both are
/// answers to "does this match the recording", a question a bare `--resim` did
/// not ask. Everything else keeps its code in both modes — see the module docs.
pub fn resim_exit_code(report: &ResimReport, verify: bool) -> u8 {
    // A panic-class node failure is NOT a comparison result: the candidate
    // crashed, so the re-execution the neutral mode promised did not happen.
    // It preempts everything in both modes, exactly as `cerulion replay` does.
    if !report.node_failures.is_empty() {
        return EXIT_NODE_FAILURE;
    }
    if !verify {
        return EXIT_PASS;
    }
    // Either SCHEDULE divergence takes exit 6: the fire comparator's, and the
    // read log's. Exit 1 is untouched, so a data divergence can never be
    // reported as a schedule one.
    if report.trace_diverged || report.read_log_diverged {
        return EXIT_TRACE_DIVERGENCE;
    }
    if report.passed {
        EXIT_PASS
    } else {
        EXIT_VIOLATION
    }
}

/// Push the COORDINATION PROVENANCE line, if the report carries one.
///
/// A helper rather than an inline block because it is emitted on EVERY path of
/// [`render_resim_summary`] — the crash path included. The verify verdict
/// (`replay_engine::render_verdict`) prints it FIRST, "above everything else, on
/// the pass path and the fail path alike"; the neutral renderer's crash arm
/// returns EARLY, so before this helper existed the one path that exits NON-ZERO
/// was also the only one that never said which contract it re-executed under.
///
/// It sits directly under the header on both paths, so the two arms read the
/// same way; the line's TEXT is `replay_engine::render_coordination_line`'s, so
/// the neutral summary and the verify verdict speak ONE vocabulary.
///
/// An ABSENT provenance renders NOTHING — never a default. `None` is reachable
/// only from a hand-built [`ResimReport`] ([`ResimReport::from_outcome`] always
/// fills it), and inventing a contract for a report that carries none would be
/// exactly the positive claim the `Option` exists to prevent.
fn push_coordination(s: &mut String, report: &ResimReport) {
    if let Some(line) = &report.coordination {
        s.push_str(&format!("  {line}\n"));
    }
}

/// Push the environment block ([`ResimReport::env_lines`]), directly under the
/// coordination line and indented like it, on EVERY path of
/// [`render_resim_summary`], for the reason [`push_coordination`] is: the
/// crash arm returns early, so without this call there a crashed re-execution
/// would print no environment line at all.
fn push_env_lines(s: &mut String, report: &ResimReport) {
    for line in &report.env_lines {
        s.push_str(&format!("  {line}\n"));
    }
}

/// Render what a NEUTRAL resim did, WITHOUT a pass/fail verdict.
///
/// The verify-mode renderer (`replay_engine::render_verdict`) opens with a
/// `PASS` / `FAIL` line and enumerates violations; printing that under an exit 0
/// would be worse than printing nothing. This one reports the facts a neutral
/// re-execution actually established — how much of the bag ran, how many
/// produced topics it recomputed, and whether the recomputed bytes happened to
/// differ from the recording — and then says plainly that no verdict was made
/// and how to ask for one.
///
/// The difference count is reported as an OBSERVATION, never as a failure: it is
/// the neutral mode's product. It is also the right thing to show, because the
/// engine computed it either way and hiding it would leave the operator with no
/// signal at all from a re-execution they asked for.
pub fn render_resim_summary(report: &ResimReport, bag: &Path) -> String {
    let mut s = String::new();

    // A crashed candidate is NOT an observation, so it does not get the
    // no-verdict framing: the re-execution this mode promised did not happen,
    // the exit code is 3 in both modes, and the operator needs to be told WHY.
    // Reporting a node failure only under `--verify` would leave a neutral run
    // exiting non-zero with nothing on stderr explaining it — which is exactly
    // the silent failure the neutral mode is otherwise careful to avoid.
    if !report.node_failures.is_empty() {
        s.push_str(&format!("resim FAILED: {}\n", bag.display()));
        push_coordination(&mut s, report);
        push_env_lines(&mut s, report);
        for (node_id, reason) in &report.node_failures {
            s.push_str(&format!("  NODE FAILURE: '{node_id}' — {reason}\n"));
        }
        s.push_str(
            "  the re-execution did not complete, so nothing about the recording was \
             observed. Fix the crash and re-run.\n",
        );
        return s;
    }

    s.push_str(&format!("resim (no verdict): {}\n", bag.display()));
    push_coordination(&mut s, report);
    push_env_lines(&mut s, report);
    s.push_str(&format!(
        "  re-executed {} step(s), {} produced topic(s)\n",
        report.ticks_replayed, report.topics_checked
    ));
    // The driver lines qualify the count above them: a topic a driver writes
    // is a recorded input, left out of it.
    for line in &report.driver_lines {
        s.push_str(&format!("  {line}\n"));
    }

    // A Flashback capture's COVERED RANGE, when the bag holds frames
    // beyond it.
    //
    // The line is the neutral mode's half of that rule: the bag keeps
    // every frame, the claim names the covered prefix, and a resume of such a bag
    // completes CLEANLY and SAYS SO, rather than exiting 2 and calling the
    // recording corrupt. Reported as a fact about the bag, never as a shortfall:
    // the frames are present and readable, and the reason the range stops is a
    // property of how a capture is closed, not of anything that went wrong.
    //
    // Gated on a non-empty remainder, so a capture that covered everything it
    // holds prints nothing extra.
    if let Some((through_ns, beyond)) = report.covered_range {
        if beyond > 0 {
            s.push_str(&format!(
                "  resim covered this recording through {through_ns} ns; {beyond} recorded \
                 frame(s) published after that instant were outside the covered range (they are \
                 IN the bag and readable — a capture's frame window and its scheduler-trace \
                 window are closed independently)\n"
            ));
        }
    }

    // The two HARNESS-side reports, ABOVE the observation they
    // qualify. A neutral resim makes no verdict, so the one thing it can still
    // get wrong is letting the operator read its difference count as a fact
    // about the candidate when the replay's own INPUT stream differed from the
    // recording's first. Both reached the `--report` JSON and nothing else.
    for (rank, topic, detail) in &report.injection_anomalies {
        s.push_str(&format!(
            "  injection anomaly: rank {rank} topic {topic}: {detail}\n"
        ));
    }
    for (rank, node_id, count) in &report.input_shortfalls {
        s.push_str(&format!(
            "  under-fed node: rank {rank} '{node_id}' asked its refill hook for the next \
             recorded frame and got nothing {count} time(s), so it fired on its held head\n"
        ));
    }

    let differing = report.topics_checked.saturating_sub(report.topics_passed);

    // The byte-for-byte claim is the ONE positive statement this renderer
    // makes, so it carries the strictest precondition: every checked topic
    // matched, the schedule matched, the engine recorded NO violation at all,
    // and at least one topic was actually compared.
    //
    // The two extra conjuncts are each load-bearing:
    //
    // * `violations.is_empty()` — a violation the topic tally cannot express is
    //   not a hypothetical. The engine's rule 5e adds a global `(recording)`
    //   violation for a lossy recording precisely when nothing else diverged,
    //   which is precisely when `differing == 0`, so a two-conjunct guard
    //   would announce a byte-for-byte match on EVERY lossy bag — while the very
    //   violation it ignores says byte-exact verification was IMPOSSIBLE
    //   because the RECORDING lost frames. Neutral mode is allowed to make no
    //   verdict; it is not allowed to make a false observation.
    //
    // * `topics_checked > 0` — with nothing compared, "the frames match" is
    //   vacuously true and reads as a positive result (`--duration 0`, or a
    //   run where no produced topic carried a frame).
    //
    // * `!report.read_log_diverged`: the read log's own exit-6 verdict says a
    //   recorded EDGE READ did not reproduce. The frames can still match
    //   byte-for-byte when it fires (the divergence is in WHEN a read happened,
    //   not in what was published), so without this conjunct a bare `--resim`
    //   printed "the re-executed frames match the recording byte-for-byte" over
    //   a run the verb exits 6 on: a false observation beside a real verdict.
    let matched_everything = differing == 0
        && !report.trace_diverged
        && !report.read_log_diverged
        && report.violations.is_empty()
        && report.topics_checked > 0;

    if matched_everything && report.driver_frames_uncompared {
        s.push_str(
            "  observation: the re-executed frames match the recording byte-for-byte, except \
             the external (driver) frames the NOTE lines above leave out, which were not \
             compared\n",
        );
    } else if matched_everything {
        s.push_str("  observation: the re-executed frames match the recording byte-for-byte\n");
    } else {
        if differing > 0 {
            s.push_str(&format!(
                "  observation: {differing} of {} topic(s) differ from the recording\n",
                report.topics_checked
            ));
        }
        // Violations NOT accounted for by the tally above. Rendered only when
        // `differing == 0`, because a differing topic's own violation is
        // already reported by the count — printing both would double-report one
        // divergence. What survives that filter is the unattributed kind, whose
        // `detail` names the real cause (the rule-5e text names the dropped
        // frame counts and the topics they came from).
        if differing == 0 {
            for (topic, detail) in &report.violations {
                s.push_str(&format!("  observation: [{topic}] {detail}\n"));
            }
        }
        if report.trace_diverged {
            s.push_str("  observation: the re-executed fire schedule differs from the recording\n");
        }
        // The read log's own half of exit 6, OBSERVED here for the same reason
        // the fire schedule's is: a bare `--resim` makes no verdict, and a
        // divergence it never mentions is one an operator reading this summary
        // does not know about. The frames can match byte for byte while it fires
        // (the divergence is in WHEN a read happened), so no other line here can
        // stand in for it.
        if report.read_log_diverged {
            s.push_str(
                "  observation: a recorded edge READ did not reproduce (the read schedule \
                 differs from the recording)\n",
            );
        }
        if differing == 0
            && report.violations.is_empty()
            && !report.trace_diverged
            && !report.read_log_diverged
            && !report.driver_frames_uncompared
        {
            // Reached only via `topics_checked == 0`, which the four conjuncts
            // above make true: without the read-log one this line printed
            // "NOTHING was compared" over a run whose read log DID compare and
            // diverged, under a header that counts the produced topics. Where
            // drivers wrote the frames, the driver NOTE lines already say that
            // no topic was compared and why.
            s.push_str(
                "  observation: no produced topic carried a frame, so NOTHING was compared \
                 against the recording\n",
            );
        }
    }

    s.push_str(
        "  no verdict was made — divergence is the OUTPUT of a bare `--resim`, not a failure. \
         Add `--verify` to byte-compare against the recording and get the pass/fail exit \
         contract.\n",
    );
    s
}

/// Run a resolved resim and return its exit code, rendering the mode's own
/// report to `stderr` (the verdict under `--verify`, the neutral summary
/// otherwise) — the same stream `cerulion replay` used, so a CI caller's stdout
/// redirection is unaffected.
///
/// `#[cfg(unix)]`: this is one of the two seams that reach the Unix-only bag
/// reader. Everything else in this module is platform-independent by design —
/// see the module docs.
#[cfg(unix)]
// Logging-rule exception: this is a CLI verb's rendered VERDICT, written to stderr so a
// piped stdout stays clean. It is the command's answer to the user, not a log
// line, and must not be suppressible by RUST_LOG.
#[allow(clippy::print_stderr)]
pub fn run_resim(
    bag: &Path,
    selection: &ResimSelection,
    verify: bool,
    options: ResimOptions,
) -> u8 {
    let ResimSelection::All = selection;
    // An existing file is never overwritten, and least of all the input bag. A
    // path that is already there is a usage error, refused before any work.
    if let Some(out) = &options.record_out_path {
        // `symlink_metadata`, not `exists`: a dangling symlink is a name the
        // writer cannot take either, and `exists` would call it free.
        if out.symlink_metadata().is_ok() {
            eprintln!(
                "Error: `--record-out {}` already exists. Give it a path that does not, so a \
                 recording is never overwritten.",
                out.display()
            );
            return EXIT_USAGE;
        }
    }
    match replay_cmd::run_replay(bag, engine_options(options, verify)) {
        Ok(outcome) => {
            let report = ResimReport::from_outcome(&outcome);
            if verify {
                eprint!("{}", replay_cmd::render_verdict(&outcome, bag));
            } else {
                eprint!("{}", render_resim_summary(&report, bag));
            }
            if let Some(out) = &outcome.record_out {
                eprintln!("re-executed frames written to {out}");
            }
            let code = resim_exit_code(&report, verify);
            if let (EXIT_PASS, Some(why)) = (code, &outcome.record_out_error) {
                eprintln!("Error: {why}");
            }
            artifact_exit(code, outcome.record_out_error.is_some())
        }
        // The typed-error half of the contract is identical in both modes:
        // every `ReplayError` means the re-execution could not be performed (or
        // the bag could not be trusted), which no mode reports as success.
        Err(e) => {
            eprintln!("Error: {e}");
            e.exit_code()
        }
    }
}

/// Convert the surface's platform-independent knobs into the engine's.
///
/// Its own function, and unit-tested field by field, because it is the ONE seam
/// where a knob can be silently dropped on the way to the engine and NOTHING
/// downstream would notice: `--strict-state` in particular is inert on a
/// from-start bag, so an e2e over any bag this repo's CLI tests can build would
/// pass with it discarded.
#[cfg(unix)]
fn engine_options(o: ResimOptions, verify: bool) -> replay_cmd::ReplayOptions {
    let ResimOptions {
        duration_bound_ns,
        report_path,
        tolerance_path,
        tolerance_profile,
        strict_state,
        allow_param_change,
        record_out_path,
        feed_index_budget,
        verifier_record_budget,
    } = o;
    replay_cmd::ReplayOptions {
        duration_bound_ns,
        feed_index_budget,
        verifier_record_budget,
        report_path,
        tolerance_path,
        tolerance_profile,
        strict_state,
        allow_param_change,
        record_out_path,
        // `--verify` feeds reads by recorded identity; a neutral resim keeps
        // the queue re-creation, so the candidate's frames reach its in-rank
        // consumers.
        purpose: if verify {
            crate::replay_engine::ReplayPurpose::Verify
        } else {
            crate::replay_engine::ReplayPurpose::Resim
        },
    }
}

/// The whole `cerulion bag play --resim` exit policy, in ONE place.
///
/// Resolve the flags, refuse an illegal combination with [`EXIT_USAGE`], and
/// otherwise run the resim and return its code. The CLI's only job is to
/// destructure clap's parse into [`PlayFlags`] and hand it here — so the codes
/// a misuse, a refusal and a verdict produce cannot drift apart across crates.
///
/// `#[cfg(unix)]` with [`run_resim`], its only callee that touches the engine.
#[cfg(unix)]
// Logging-rule exception: same as `run_resim` — a CLI verb's user-facing error line,
// paired with the exit code it returns.
#[allow(clippy::print_stderr)]
pub fn run_play_resim(bag: &Path, flags: PlayFlags) -> u8 {
    match resolve_play_mode(flags) {
        Ok(PlayMode::Resim {
            selection,
            verify,
            options,
        }) => run_resim(bag, &selection, verify, options),
        // Unreachable from the CLI caller, which routes here only when a
        // resim-family flag is present — and `resolve_play_mode` refuses every
        // one of those without `--resim`. Answered rather than
        // `unreachable!`d, so a future refactor of either side degrades to a
        // true message instead of a panic.
        Ok(PlayMode::Playback { .. }) => {
            eprintln!("Error: no `--resim` given — `cerulion bag play <bag>` plays the recorded frames back verbatim; add `--resim all` to re-execute the bag's graph instead.");
            EXIT_USAGE
        }
        Err(e) => {
            eprintln!("Error: {e}");
            EXIT_USAGE
        }
    }
}

/// Exit code for a MISUSE of the resim surface — an illegal flag combination
/// ([`resolve_play_mode`]) or an unbuildable selection ([`ResimSelection::parse`]).
///
/// 2 because that is what clap already returns for every other usage error in
/// this binary (an unknown flag, a missing argument), and a flag-legality
/// refusal is exactly that class. What matters more is the code it must NOT be:
/// **1**, which under `--resim --verify` means "your code diverged from the
/// recording". A malformed invocation reported as a data violation would make a
/// CI job announce a regression that does not exist — the worst reading
/// available. 2 is at least never a claim about the candidate's bytes.
pub const EXIT_USAGE: u8 = 2;

#[cfg(test)]
mod tests {
    use super::*;

    fn resim(raw: &str) -> PlayFlags {
        PlayFlags {
            resim: Some(raw.to_string()),
            ..Default::default()
        }
    }

    #[test]
    fn resim_all_is_the_one_accepted_selection() {
        assert_eq!(ResimSelection::parse("all"), Ok(ResimSelection::All));
    }

    #[test]
    fn a_node_subset_is_refused_by_name_and_names_the_gap() {
        // Hand oracle: the message must carry the offending value, the fact
        // that the narrowing is unbuilt, and the spelling that DOES work — a bare
        // "unsupported" would leave the operator guessing all three.
        let err = ResimSelection::parse("planner,controller").unwrap_err();
        assert!(err.contains("planner,controller"), "{err}");
        assert!(err.contains("not built yet"), "{err}");
        assert!(err.contains("--resim all"), "{err}");
    }

    #[test]
    fn selection_matching_is_exact_never_widened_to_all() {
        // Every near-miss is a refusal, not a silent whole-graph re-execution:
        // "ALL" is not "all", and an empty value is not "everything".
        for raw in ["ALL", "All", " all", "all ", "", "*"] {
            assert!(
                ResimSelection::parse(raw).is_err(),
                "`--resim {raw}` must be refused, not read as `all`"
            );
        }
    }

    #[test]
    fn plain_playback_keeps_its_flags_and_defaults_the_rate() {
        let mode = resolve_play_mode(PlayFlags {
            repeat: true,
            topics: vec!["/a".into()],
            ..Default::default()
        })
        .unwrap();
        assert_eq!(
            mode,
            PlayMode::Playback {
                rate: DEFAULT_RATE,
                repeat: true,
                topics: vec!["/a".into()],
                duration_bound_ns: None,
                start_offset_ns: None,
            }
        );
    }

    /// The two BAG-TIME bounds parse from SECONDS into
    /// nanoseconds and reach BOTH halves — `--duration` reaches each, and
    /// `--start-offset` reaches playback (a resim refuses it, which is
    /// `every_playback_flag_is_refused_under_resim_with_its_own_reason`).
    ///
    /// The values are chosen so a unit slip is visible rather than plausible:
    /// `12.5` is FRACTIONAL (a seconds→ns conversion that truncated to whole
    /// seconds gives 12e9, and one that forgot to scale gives 12), and the two
    /// flags carry DIFFERENT values so a mapping that crossed them fails.
    #[test]
    fn the_bag_time_bounds_parse_from_seconds_and_reach_both_halves() {
        let PlayMode::Playback {
            duration_bound_ns,
            start_offset_ns,
            ..
        } = resolve_play_mode(PlayFlags {
            duration: Some(12.5),
            start_offset: Some(0.25),
            ..Default::default()
        })
        .unwrap()
        else {
            panic!("expected playback");
        };
        assert_eq!(duration_bound_ns, Some(12_500_000_000));
        assert_eq!(start_offset_ns, Some(250_000_000));

        let PlayMode::Resim { options, .. } = resolve_play_mode(PlayFlags {
            duration: Some(12.5),
            ..resim("all")
        })
        .unwrap() else {
            panic!("expected a resim");
        };
        assert_eq!(options.duration_bound_ns, Some(12_500_000_000));

        // The negative: a bound nobody gave is not invented.
        let PlayMode::Playback {
            duration_bound_ns,
            start_offset_ns,
            ..
        } = resolve_play_mode(PlayFlags::default()).unwrap()
        else {
            panic!("expected playback");
        };
        assert_eq!(duration_bound_ns, None);
        assert_eq!(start_offset_ns, None);
    }

    /// A value that cannot be a duration is a USAGE error named by FLAG, never
    /// clamped — silently reading `--duration -1` as "the whole bag" would make
    /// the flag lie about what it did.
    #[test]
    fn a_bound_that_is_not_a_duration_is_refused_by_name() {
        for (flag, flags) in [
            (
                "--duration",
                PlayFlags {
                    duration: Some(-1.0),
                    ..Default::default()
                },
            ),
            (
                "--duration",
                PlayFlags {
                    duration: Some(f64::NAN),
                    ..Default::default()
                },
            ),
            (
                "--start-offset",
                PlayFlags {
                    start_offset: Some(f64::INFINITY),
                    ..Default::default()
                },
            ),
        ] {
            let err = resolve_play_mode(flags).unwrap_err();
            assert!(err.contains(flag), "the refusal names {flag}: {err}");
            assert!(
                err.contains("SECONDS of bag time"),
                "…and says what the unit is: {err}"
            );
        }
        // ANTI-TAUTOLOGY: zero is a LEGAL ask (the half-open window covers
        // nothing), so the guard must not refuse everything it is handed.
        let PlayMode::Playback {
            duration_bound_ns, ..
        } = resolve_play_mode(PlayFlags {
            duration: Some(0.0),
            ..Default::default()
        })
        .unwrap()
        else {
            panic!("expected playback");
        };
        assert_eq!(duration_bound_ns, Some(0));
    }

    /// The two NUMERIC edges of `parse_bag_seconds` —
    /// negative zero, and the saturating cast its own comment promises.
    ///
    /// Both are reachable from a command line: `--duration=-0` parses as
    /// `-0.0_f64`, and `--duration=1e30` is a number a user can type.
    #[test]
    fn the_bag_time_parser_answers_its_numeric_edges() {
        let bound = |v: f64| {
            resolve_play_mode(PlayFlags {
                duration: Some(v),
                ..Default::default()
            })
        };

        // NEGATIVE ZERO is a legal, finite, non-negative zero — `-0.0 < 0.0` is
        // FALSE in IEEE-754, so the guard admits it and it must mean the same
        // thing `0.0` does (a window covering nothing), never a refusal and
        // never a wrapped enormous bound.
        let PlayMode::Playback {
            duration_bound_ns, ..
        } = bound(-0.0).expect("negative zero is a legal zero")
        else {
            panic!("expected playback");
        };
        assert_eq!(
            duration_bound_ns,
            Some(0),
            "`-0.0` is zero, and `(-0.0 * 1e9) as u64` must be 0"
        );

        // The SATURATING cast. `1e30` seconds is ~1e39 ns, far past `u64::MAX`;
        // Rust's `as` saturates rather than wrapping, so an absurd ask becomes
        // an effectively unbounded one instead of a tiny one. The hand oracle
        // is `u64::MAX` — a WRAPPING cast would give a small number here and a
        // bound of a few nanoseconds would silently replay almost nothing.
        let PlayMode::Playback {
            duration_bound_ns, ..
        } = bound(1e30).expect("an enormous but finite ask is legal")
        else {
            panic!("expected playback");
        };
        assert_eq!(
            duration_bound_ns,
            Some(u64::MAX),
            "an over-range ask saturates, so it covers everything"
        );

        // And the boundary just BELOW the cast's ceiling still lands exactly:
        // one nanosecond is representable and must not be rounded to zero.
        let PlayMode::Playback {
            duration_bound_ns, ..
        } = bound(1e-9).expect("one nanosecond is legal")
        else {
            panic!("expected playback");
        };
        assert_eq!(duration_bound_ns, Some(1));
    }

    #[test]
    fn an_explicit_rate_survives_to_playback() {
        let mode = resolve_play_mode(PlayFlags {
            rate: Some(2.5),
            ..Default::default()
        })
        .unwrap();
        assert_eq!(
            mode,
            PlayMode::Playback {
                rate: 2.5,
                repeat: false,
                topics: vec![],
                duration_bound_ns: None,
                start_offset_ns: None,
            }
        );
    }

    #[test]
    fn bare_resim_all_is_neutral_and_carries_no_verify() {
        let mode = resolve_play_mode(resim("all")).unwrap();
        assert_eq!(
            mode,
            PlayMode::Resim {
                selection: ResimSelection::All,
                verify: false,
                options: ResimOptions::default(),
            }
        );
    }

    #[test]
    fn verify_threads_the_diff_knobs_through() {
        let mode = resolve_play_mode(PlayFlags {
            resim: Some("all".into()),
            verify: true,
            duration: Some(12.0),
            report: Some(PathBuf::from("/tmp/r.json")),
            tolerance: Some(PathBuf::from("/tmp/t.yaml")),
            strict_state: true,
            allow_param_change: true,
            ..Default::default()
        })
        .unwrap();
        assert_eq!(
            mode,
            PlayMode::Resim {
                selection: ResimSelection::All,
                verify: true,
                options: ResimOptions {
                    duration_bound_ns: Some(12_000_000_000),
                    report_path: Some(PathBuf::from("/tmp/r.json")),
                    tolerance_path: Some(PathBuf::from("/tmp/t.yaml")),
                    tolerance_profile: None,
                    strict_state: true,
                    allow_param_change: true,
                    record_out_path: None,
                    feed_index_budget: None,
                    verifier_record_budget: None,
                },
            }
        );
    }

    #[test]
    fn run_shaping_flags_are_legal_in_both_resim_modes() {
        // The line between the two flag classes: `--duration` and
        // `--strict-state` shape what EXECUTES, so neutral mode keeps them;
        // `--report` and `--tolerance` shape the VERDICT, so they need
        // `--verify` (the arm below).
        //
        // `--strict-state` is the one worth arguing, and the restore path's own
        // code decides it: `enforce_strict_state` is a PRECONDITION evaluated
        // before the first step, and its failure is a `ReplayError::StateRestore`
        // on the exit-2 arm — the typed-error path neutral mode already keeps
        // loud. Gating it behind `--verify` would let a neutral resim silently
        // run nodes from their constructors after the operator asked for full
        // restoration.
        for verify in [false, true] {
            let mode = resolve_play_mode(PlayFlags {
                resim: Some("all".into()),
                verify,
                duration: Some(3.0),
                strict_state: true,
                ..Default::default()
            })
            .unwrap();
            let PlayMode::Resim { options, .. } = mode else {
                panic!("expected a resim");
            };
            assert_eq!(options.duration_bound_ns, Some(3_000_000_000));
            assert!(
                options.strict_state,
                "`--strict-state` must reach the engine in {} mode",
                if verify { "verify" } else { "neutral" }
            );
        }
    }

    /// `--allow-param-change` decides what a resume runs ON, not the
    /// comparison, so it is legal in BOTH modes and reaches the options.
    #[test]
    fn allow_param_change_is_legal_in_both_resim_modes_and_reaches_the_options() {
        for verify in [false, true] {
            let PlayMode::Resim { options, .. } = resolve_play_mode(PlayFlags {
                verify,
                allow_param_change: true,
                ..resim("all")
            })
            .unwrap() else {
                panic!("expected a resim");
            };
            assert!(options.allow_param_change, "verify={verify}");
        }
    }

    /// `--record-out` shapes what the run PRODUCES, not the comparison, so it
    /// is legal in BOTH modes and reaches the engine's options in each.
    #[test]
    fn record_out_is_legal_in_both_resim_modes_and_reaches_the_options() {
        for verify in [false, true] {
            let PlayMode::Resim { options, .. } = resolve_play_mode(PlayFlags {
                verify,
                record_out: Some(PathBuf::from("/tmp/o.mcap")),
                ..resim("all")
            })
            .unwrap() else {
                panic!("expected a resim");
            };
            assert_eq!(
                options.record_out_path,
                Some(PathBuf::from("/tmp/o.mcap")),
                "`--record-out` must survive the resolver (verify={verify})"
            );
        }
        // The negative: nobody asked, so nothing is invented.
        let PlayMode::Resim { options, .. } = resolve_play_mode(resim("all")).unwrap() else {
            panic!("expected a resim");
        };
        assert_eq!(options.record_out_path, None);
    }

    /// One path cannot be both the JSON verdict and the bag.
    #[test]
    fn record_out_and_report_may_not_name_the_same_file() {
        let err = resolve_play_mode(PlayFlags {
            verify: true,
            report: Some(PathBuf::from("/tmp/same")),
            record_out: Some(PathBuf::from("/tmp/same")),
            ..resim("all")
        })
        .unwrap_err();
        assert!(
            err.contains("--record-out") && err.contains("--report") && err.contains("/tmp/same"),
            "{err}"
        );
        // ANTI-TAUTOLOGY: two different paths are fine.
        assert!(resolve_play_mode(PlayFlags {
            verify: true,
            report: Some(PathBuf::from("/tmp/r.json")),
            record_out: Some(PathBuf::from("/tmp/o.mcap")),
            ..resim("all")
        })
        .is_ok());
    }

    /// Two spellings of one path are one file: the collision check must see
    /// through `./`, `..` and a symlink, neither file needing to exist.
    #[cfg(unix)]
    #[test]
    fn same_destination_sees_through_spellings_and_symlinks() {
        let dir = tempfile::tempdir().unwrap();
        let d = dir.path();
        let plain = d.join("out.mcap");
        assert!(same_destination(&plain, &d.join(".").join("out.mcap")));
        std::fs::create_dir(d.join("sub")).unwrap();
        assert!(same_destination(
            &plain,
            &d.join("sub").join("..").join("out.mcap")
        ));
        std::fs::write(&plain, b"x").unwrap();
        std::os::unix::fs::symlink(&plain, d.join("link")).unwrap();
        assert!(same_destination(&plain, &d.join("link")));
        // A DANGLING symlink still names its target: a writer opening it creates
        // that file.
        let target = d.join("future.mcap");
        std::os::unix::fs::symlink(&target, d.join("dangling_report")).unwrap();
        assert!(!target.exists());
        assert!(same_destination(&d.join("dangling_report"), &target));
        // A chain longer than any fixed hop count still resolves to its end.
        let mut prev = d.join("future.mcap");
        for i in 0..64 {
            let link = d.join(format!("hop{i}"));
            std::os::unix::fs::symlink(&prev, &link).unwrap();
            prev = link;
        }
        assert!(same_destination(&prev, &target));
        // A cycle terminates and names neither end of anything else.
        std::os::unix::fs::symlink(d.join("cyc_b"), d.join("cyc_a")).unwrap();
        std::os::unix::fs::symlink(d.join("cyc_a"), d.join("cyc_b")).unwrap();
        assert!(!same_destination(&d.join("cyc_a"), &plain));
        // ANTI-TAUTOLOGY: different files are different.
        assert!(!same_destination(&plain, &d.join("other.mcap")));
        // The resolver refuses the aliased pair by name.
        let err = resolve_play_mode(PlayFlags {
            verify: true,
            report: Some(d.join(".").join("out.mcap")),
            record_out: Some(plain),
            ..resim("all")
        })
        .unwrap_err();
        assert!(
            err.contains("--record-out") && err.contains("--report"),
            "{err}"
        );
    }

    /// A dangling symlink is a name that is taken: refused with exit 2, and the
    /// link is left alone.
    #[cfg(unix)]
    #[test]
    fn a_dangling_symlink_record_out_is_refused_as_existing() {
        let dir = tempfile::tempdir().unwrap();
        let link = dir.path().join("dangling.mcap");
        std::os::unix::fs::symlink(dir.path().join("nowhere"), &link).unwrap();
        let code = run_resim(
            &dir.path().join("no_such_input.mcap"),
            &ResimSelection::All,
            false,
            ResimOptions {
                record_out_path: Some(link.clone()),
                ..Default::default()
            },
        );
        assert_eq!(code, EXIT_USAGE);
        assert!(link.symlink_metadata().is_ok());
    }

    /// A bag that could not be finished turns a passing run into exit 5 in BOTH
    /// modes, and never replaces a verdict that already failed.
    #[cfg(unix)]
    #[test]
    fn an_unfinished_record_out_fails_a_passing_run_only() {
        assert_eq!(artifact_exit(EXIT_PASS, true), 5);
        assert_eq!(artifact_exit(EXIT_PASS, false), EXIT_PASS);
        assert_eq!(artifact_exit(EXIT_NODE_FAILURE, true), EXIT_NODE_FAILURE);
        assert_eq!(artifact_exit(EXIT_VIOLATION, true), EXIT_VIOLATION);
    }

    /// An output path that already exists is a usage error (exit 2), refused
    /// before the bag is even opened, and the file is left exactly as it was.
    #[cfg(unix)]
    #[test]
    fn an_existing_record_out_is_refused_and_left_untouched() {
        let dir = tempfile::tempdir().unwrap();
        let existing = dir.path().join("keep.mcap");
        std::fs::write(&existing, b"precious").unwrap();
        let code = run_resim(
            &dir.path().join("no_such_input.mcap"),
            &ResimSelection::All,
            false,
            ResimOptions {
                record_out_path: Some(existing.clone()),
                ..Default::default()
            },
        );
        assert_eq!(code, EXIT_USAGE);
        assert_eq!(std::fs::read(&existing).unwrap(), b"precious");
    }

    #[test]
    fn every_playback_flag_is_refused_under_resim_with_its_own_reason() {
        let cases: [(&str, PlayFlags); 4] = [
            (
                "--rate",
                PlayFlags {
                    rate: Some(2.0),
                    ..resim("all")
                },
            ),
            (
                "--loop",
                PlayFlags {
                    repeat: true,
                    ..resim("all")
                },
            ),
            (
                "--topics",
                PlayFlags {
                    topics: vec!["/a".into()],
                    ..resim("all")
                },
            ),
            // `--start-offset` is playback-only because
            // re-executing from the middle needs a per-rank resume ANCHOR, and
            // no recording carries one. Its sibling `--duration` is legal in
            // both halves and is therefore deliberately NOT in this table —
            // `run_shaping_flags_are_legal_in_both_resim_modes` is its arm.
            (
                "--start-offset",
                PlayFlags {
                    start_offset: Some(1.0),
                    ..resim("all")
                },
            ),
        ];
        for (flag, flags) in cases {
            let err = resolve_play_mode(flags).unwrap_err();
            assert!(err.contains(flag), "refusal must name {flag}: {err}");
            assert!(
                err.contains("PLAYBACK flag"),
                "refusal must say WHICH half {flag} belongs to: {err}"
            );
            // Anti-tautology: a refusal that only names the conflict leaves the
            // operator with two commands and no idea which to drop.
            assert!(
                err.contains("Drop") && err.contains("--resim"),
                "refusal must name both remedies: {err}"
            );
        }
    }

    #[test]
    fn every_resim_flag_is_refused_without_resim_with_its_own_reason() {
        let cases: [(&str, PlayFlags); 8] = [
            (
                "--record-out",
                PlayFlags {
                    record_out: Some(PathBuf::from("/tmp/o.mcap")),
                    ..Default::default()
                },
            ),
            (
                "--verify",
                PlayFlags {
                    verify: true,
                    ..Default::default()
                },
            ),
            (
                "--strict-state",
                PlayFlags {
                    strict_state: true,
                    ..Default::default()
                },
            ),
            (
                "--allow-param-change",
                PlayFlags {
                    allow_param_change: true,
                    ..Default::default()
                },
            ),
            (
                "--report",
                PlayFlags {
                    report: Some(PathBuf::from("/tmp/r.json")),
                    ..Default::default()
                },
            ),
            (
                "--tolerance",
                PlayFlags {
                    tolerance: Some(PathBuf::from("/tmp/t.yaml")),
                    ..Default::default()
                },
            ),
            (
                "--feed-index-budget",
                PlayFlags {
                    feed_index_budget: Some(1),
                    ..Default::default()
                },
            ),
            (
                "--verifier-record-budget",
                PlayFlags {
                    verifier_record_budget: Some(1),
                    ..Default::default()
                },
            ),
        ];
        for (flag, flags) in cases {
            let err = resolve_play_mode(flags).unwrap_err();
            assert!(err.contains(flag), "refusal must name {flag}: {err}");
            assert!(
                err.contains("--resim all"),
                "refusal must name the spelling that works: {err}"
            );
        }
    }

    #[test]
    fn report_and_tolerance_need_verify_not_merely_resim() {
        for (flag, flags) in [
            (
                "--report",
                PlayFlags {
                    report: Some(PathBuf::from("/tmp/r.json")),
                    ..resim("all")
                },
            ),
            (
                "--tolerance",
                PlayFlags {
                    tolerance: Some(PathBuf::from("/tmp/t.yaml")),
                    ..resim("all")
                },
            ),
        ] {
            let err = resolve_play_mode(flags).unwrap_err();
            assert!(err.contains(flag), "{err}");
            assert!(err.contains("--verify"), "must name the remedy: {err}");
            assert!(
                err.contains("NO claim"),
                "must say WHY a neutral resim has no verdict to shape: {err}"
            );
        }
    }

    /// `--feed-index-budget` under a resim without `--verify` is refused by
    /// name, naming `--verify` as the remedy: a neutral resim builds no feed
    /// index. CONTROL: with `--verify` the same budget resolves and reaches
    /// the engine's options.
    #[test]
    fn the_feed_index_budget_needs_verify_not_merely_resim() {
        let err = resolve_play_mode(PlayFlags {
            feed_index_budget: Some(4096),
            ..resim("all")
        })
        .unwrap_err();
        assert!(err.contains("`--feed-index-budget`"), "{err}");
        assert!(err.contains("`--verify`"), "must name the remedy: {err}");
        assert!(
            err.contains("builds no feed index"),
            "must say why a neutral resim has nothing to budget: {err}"
        );
        let mode = resolve_play_mode(PlayFlags {
            feed_index_budget: Some(4096),
            verify: true,
            ..resim("all")
        })
        .expect("a verifying resim takes the budget");
        let PlayMode::Resim {
            verify: true,
            options,
            ..
        } = mode
        else {
            panic!("a verifying resim: {mode:?}");
        };
        assert_eq!(options.feed_index_budget, Some(4096));
    }

    /// `--verifier-record-budget 0` and `--verifier-record-budget` without
    /// `--resim` are refused with exact usage-error messages; positive counts
    /// (including `u64::MAX`) are legal in both neutral and verifying resim
    /// modes and reach `ResimOptions`.
    #[test]
    fn resim_verifier_budget_zero_and_non_resim_refused() {
        let non_resim = resolve_play_mode(PlayFlags {
            verifier_record_budget: Some(500_000),
            ..Default::default()
        })
        .unwrap_err();
        assert_eq!(
            non_resim,
            "`--verifier-record-budget` needs `--resim` \u{2014} plain playback builds no \
             verifier read log, frame index or schedule to budget. To RE-EXECUTE the bag's graph \
             against your current build, run `cerulion bag play <bag> --resim all` (add \
             `--verify` to byte-compare it against the recording)."
        );

        for verify in [false, true] {
            let zero = resolve_play_mode(PlayFlags {
                verifier_record_budget: Some(0),
                verify,
                ..resim("all")
            })
            .unwrap_err();
            assert_eq!(
                zero,
                "`--verifier-record-budget 0` leaves no room for any read, frame or schedule \
                 record: pass a positive record count, or omit the flag to use the default."
            );

            for count in [1, 3_000_000, u64::MAX] {
                let mode = resolve_play_mode(PlayFlags {
                    verifier_record_budget: Some(count),
                    verify,
                    ..resim("all")
                })
                .expect("positive verifier record budget resolves in both resim modes");
                let PlayMode::Resim {
                    verify: got_verify,
                    options,
                    ..
                } = mode
                else {
                    panic!("expected resim mode: {mode:?}");
                };
                assert_eq!(got_verify, verify);
                assert_eq!(options.verifier_record_budget, Some(count));
            }
        }
    }

    #[test]
    fn a_subset_selection_is_refused_before_any_flag_legality_check() {
        // Order matters: an operator who typed both a bad selection and a bad
        // flag should be told the selection is not built, not sent chasing a
        // flag conflict that will still be there afterwards.
        let err = resolve_play_mode(PlayFlags {
            rate: Some(2.0),
            ..resim("planner")
        })
        .unwrap_err();
        assert!(err.contains("not built yet"), "{err}");
        assert!(!err.contains("PLAYBACK flag"), "{err}");
    }

    /// A report in the shape the exit classifier and renderer read. `3` topics
    /// checked, `violations` of them differing.
    fn report(passed: bool, violations: usize, diverged: bool) -> ResimReport {
        ResimReport {
            node_failures: vec![],
            trace_diverged: diverged,
            // The OTHER exit-6 half, stated at every oracle rather than
            // defaulted: a new verdict field needs a value here, and a default
            // would let it be silently absent.
            read_log_diverged: false,
            // One per DIFFERING topic, so the tally and the violation list
            // agree the way a real outcome's do.
            violations: (0..violations)
                .map(|i| (format!("/t{i}"), format!("frame 0 differs on /t{i}")))
                .collect(),
            passed,
            ticks_replayed: 10,
            topics_checked: 3,
            topics_passed: 3 - violations,
            // The ORDINARY shape — a `--record` bag declares no range — so the
            // arms that are not about the covered range keep rendering what they always
            // did, and the covered-range line stays absent unless an arm asks
            // for it.
            covered_range: None,
            // The ordinary shape: a bag carrying an explicit coordination
            // stamp, which `replay_engine::render_coordination_line` renders as
            // no line at all.
            coordination: None,
            // The ordinary shape: an environment that matches the recording
            // (or a bag with no `env.json`) renders no line at all.
            env_lines: vec![],
            // The two harness-side reports are additive and the
            // arms that are not about them keep rendering what they always did.
            injection_anomalies: vec![],
            input_shortfalls: vec![],
            // The ordinary shape: a graph with no external (driver) node
            // renders no driver line and leaves no frame out.
            driver_lines: vec![],
            driver_frames_uncompared: false,
        }
    }

    /// The neutral summary prints the coordination caveat the projection
    /// carries, and nothing when it carries none.
    ///
    /// The line (and the rule that only an INFERRED contract has one) is
    /// rendered upstream by `replay_engine::render_coordination_line` and
    /// printed verbatim here, so the neutral summary and the verify verdict
    /// speak ONE vocabulary.
    #[test]
    fn the_neutral_summary_states_the_coordination_provenance() {
        let bag = Path::new("/tmp/x.mcap");

        // The INFERRED suffix is what separates "the recorder said lockstep"
        // from "nothing said, so lockstep was assumed": the distinction the whole
        // `Option<CoordinationMode>` stamp exists to preserve.
        let mut inferred = report(true, 0, false);
        inferred.coordination =
            Some("coordination: lockstep (inferred: no coordination stamp)".to_string());
        let out = render_resim_summary(&inferred, bag);
        assert!(
            out.contains("(inferred: no coordination stamp)"),
            "an inferred contract must be rendered as inferred: {out}"
        );

        // A stamped contract carries no line, and none is invented.
        let mut stamped = report(true, 0, false);
        stamped.coordination = None;
        let out = render_resim_summary(&stamped, bag);
        assert!(
            !out.contains("coordination:"),
            "a stamped contract renders NOTHING, never a default: {out}"
        );
    }

    /// **The byte-for-byte OBSERVATION is withheld over a read-log divergence.**
    ///
    /// A bare `--resim` makes no verdict, but it does make one OBSERVATION, and
    /// that observation must not contradict the verb's own exit code. The read
    /// log's exit-6 verdict says a recorded EDGE READ did not reproduce, which
    /// leaves the published frames free to match byte for byte: the divergence is
    /// in WHEN a read happened. So the guard reads BOTH exit-6 halves, and this
    /// arm pins the one that was missing (reverting the `!read_log_diverged`
    /// conjunct prints the success sentence over a run the verb exits 6 on).
    #[test]
    fn the_byte_for_byte_observation_is_withheld_over_a_read_log_divergence() {
        let bag = Path::new("/tmp/x.mcap");
        const MATCH: &str = "the re-executed frames match the recording byte-for-byte";

        // Both halves clear: the observation IS made, which is what keeps the
        // assertion below a withholding and not a sentence that never renders.
        let clean = report(true, 0, false);
        let out = render_resim_summary(&clean, bag);
        assert!(
            out.contains(MATCH),
            "a clean re-execution states the match: {out}"
        );

        // The READ-LOG half set, every other field identical.
        let mut diverged = report(false, 0, false);
        diverged.read_log_diverged = true;
        let out = render_resim_summary(&diverged, bag);
        assert!(
            !out.contains(MATCH),
            "a read-log divergence is an exit-6 verdict: the neutral summary must \
             not observe a byte-for-byte match over it: {out}"
        );

        // And the fire-schedule half, which already held, so the two are pinned
        // together rather than one standing in for the other.
        let mut trace = report(false, 0, true);
        trace.read_log_diverged = false;
        let out = render_resim_summary(&trace, bag);
        assert!(
            !out.contains(MATCH),
            "the trace half still withholds it: {out}"
        );

        // THE NOTHING-COMPARED FALLBACK, the other way this summary can speak
        // falsely: with no topic compared it says so, and that sentence is only
        // true while no OTHER gate found something. A read-log divergence IS
        // something found, so the fallback must give way to the read log's own
        // observation rather than print "NOTHING was compared" beside a
        // divergence the verb exits 6 on.
        const NOTHING: &str = "no produced topic carried a frame, so NOTHING was compared";
        const READ_LOG: &str = "a recorded edge READ did not reproduce";
        let mut nothing = report(true, 0, false);
        nothing.topics_checked = 0;
        nothing.topics_passed = 0;
        let out = render_resim_summary(&nothing, bag);
        assert!(
            out.contains(NOTHING) && !out.contains(READ_LOG),
            "with nothing compared and nothing found, the fallback is the whole truth: {out}"
        );

        let mut nothing_diverged = report(false, 0, false);
        nothing_diverged.topics_checked = 0;
        nothing_diverged.topics_passed = 0;
        nothing_diverged.read_log_diverged = true;
        let out = render_resim_summary(&nothing_diverged, bag);
        assert!(
            !out.contains(NOTHING),
            "a read-log divergence is a finding: the nothing-compared fallback must give \
             way to it: {out}"
        );
        assert!(
            out.contains(READ_LOG),
            "and the read log's own observation must be MADE, not merely withheld: {out}"
        );
        assert!(!out.contains(MATCH), "{out}");
    }

    /// A resim of a Flashback capture SAYS how far it covered, and
    /// says nothing when the range covered everything.
    ///
    /// A neutral resim makes no verdict, so an unreported exclusion leaves the
    /// operator with no signal at all that the re-execution stopped short of the
    /// window — which, for a bag whose whole purpose is an incident, is the
    /// silent half of the very confident-false the range fixes.
    ///
    /// Three shapes in one body, because what matters is which of them SPEAK:
    ///
    /// * a range with frames beyond it — the tail-race capture — names both the
    ///   instant and the count, AND says the frames are still in the bag (a line
    ///   that only said "N frames were not compared" reads as data loss);
    /// * a range with NOTHING beyond it — the two windows closed together — is
    ///   SILENT, or an operator learns to ignore the line on the runs where it
    ///   means something;
    /// * no range at all — every `--record` bag — renders byte-identically to
    ///   the output without the line, which is the anti-regression half.
    #[test]
    fn a_neutral_resim_reports_the_range_it_covered_only_when_something_fell_outside() {
        let bag = Path::new("/tmp/capture.mcap");

        let mut with_tail = report(true, 0, false);
        with_tail.covered_range = Some((16_102_963_042, 7));
        let text = render_resim_summary(&with_tail, bag);
        assert!(
            text.contains("through 16102963042 ns"),
            "the covered range's end is named: {text}"
        );
        assert!(
            text.contains("7 recorded frame(s)"),
            "…and how much fell outside it: {text}"
        );
        assert!(
            text.contains("IN the bag and readable"),
            "…and that those frames are PRESENT — the bag keeps every frame, so a line \
             reporting only the exclusion would read as loss: {text}"
        );

        let mut covered_everything = report(true, 0, false);
        covered_everything.covered_range = Some((16_102_963_042, 0));
        let quiet = render_resim_summary(&covered_everything, bag);
        assert!(
            !quiet.contains("outside the covered range"),
            "a capture that covered everything it holds announces no limitation: {quiet}"
        );

        // …and a `--record` bag is byte-identical to a capture that covered
        // everything, which is the strongest form of "nothing changed for it".
        assert_eq!(render_resim_summary(&report(true, 0, false), bag), quiet);
    }

    #[test]
    fn neutral_mode_reports_exit_zero_on_the_exact_outcome_verify_calls_a_violation() {
        // THE headline discriminator, at the classifier: one outcome, two
        // modes, two answers. Byte divergence and schedule divergence are the
        // only two things `--verify` adds.
        let diverged = report(false, 2, false);
        assert_eq!(resim_exit_code(&diverged, false), EXIT_PASS);
        assert_eq!(resim_exit_code(&diverged, true), EXIT_VIOLATION);

        let schedule = report(false, 0, true);
        assert_eq!(resim_exit_code(&schedule, false), EXIT_PASS);
        assert_eq!(resim_exit_code(&schedule, true), EXIT_TRACE_DIVERGENCE);
    }

    #[test]
    fn a_clean_re_execution_is_exit_zero_in_both_modes() {
        // Anti-tautology for the arm above: if neutral mode returned 0
        // unconditionally the discriminator would still pass, so the clean
        // case must agree with verify mode rather than differ from it.
        let clean = report(true, 0, false);
        assert_eq!(resim_exit_code(&clean, false), EXIT_PASS);
        assert_eq!(resim_exit_code(&clean, true), EXIT_PASS);
    }

    #[test]
    fn a_panicking_node_fails_loudly_in_neutral_mode_too() {
        // "Neutral" scopes the two COMPARISON outcomes and nothing else: a
        // candidate that crashed did not re-execute, so exit 0 would be a lie.
        let mut crashed = report(false, 0, false);
        crashed.node_failures = vec![("planner".into(), "tick PANICKED".into())];
        assert_eq!(resim_exit_code(&crashed, false), EXIT_NODE_FAILURE);
        assert_eq!(resim_exit_code(&crashed, true), EXIT_NODE_FAILURE);
    }

    #[test]
    fn a_node_failure_preempts_a_divergence_in_verify_mode() {
        // Root cause over symptoms — the precedence 3 > 6 > 1, kept
        // byte-for-byte by the new surface.
        let mut both = report(false, 2, true);
        both.node_failures = vec![("planner".into(), "tick PANICKED".into())];
        assert_eq!(resim_exit_code(&both, true), EXIT_NODE_FAILURE);
    }

    #[test]
    fn the_neutral_summary_reports_divergence_without_claiming_a_verdict() {
        let s = render_resim_summary(&report(false, 2, false), Path::new("/tmp/run.mcap"));
        assert!(s.contains("no verdict"), "{s}");
        assert!(s.contains("2 of 3 topic(s) differ"), "{s}");
        assert!(s.contains("--verify"), "must name how to ask for one: {s}");
        // The verify renderer's vocabulary must NOT leak into a mode that made
        // no claim — a "FAIL" line above an exit 0 is worse than silence.
        assert!(!s.contains("FAIL"), "{s}");
        assert!(!s.contains("PASS"), "{s}");
    }

    #[test]
    fn the_neutral_summary_says_so_when_nothing_diverged() {
        let s = render_resim_summary(&report(true, 0, false), Path::new("/tmp/run.mcap"));
        assert!(s.contains("match the recording byte-for-byte"), "{s}");
        assert!(s.contains("no verdict"), "{s}");
    }

    /// A lossy recording must never be reported
    /// as a byte-for-byte match.
    ///
    /// This is the exact shape the engine's rule 5e produces, and it is not a corner
    /// case — the catch-all is added ONLY when `violations`, `trace_divergence`
    /// and `node_failures` are all empty, i.e. only when every checked topic
    /// passed. So `topics_passed == topics_checked` is its PRECONDITION, and a
    /// renderer keying on the tally alone announces a perfect match on EVERY
    /// lossy bag — the strongest possible form of the defect, not the weakest.
    ///
    /// The exit code stays 0 and the "no verdict" framing stays: a neutral
    /// resim genuinely made no verdict. What it may not do is state an
    /// observation its evidence contradicts.
    #[test]
    fn a_lossy_recording_is_never_reported_as_a_byte_for_byte_match() {
        let mut lossy = report(false, 0, false);
        lossy.violations = vec![(
            "(recording)".into(),
            "the RECORDING lost frames: 12 frame(s) dropped before the writer".into(),
        )];

        let s = render_resim_summary(&lossy, Path::new("/tmp/run.mcap"));

        // THE pin: the false claim must be gone...
        assert!(
            !s.contains("match the recording byte-for-byte"),
            "a lossy recording was reported as a byte-for-byte match:\n{s}"
        );
        // ...and replaced by the real cause, not merely omitted. Silence would
        // leave the operator with a clean-looking summary for a lossy bag.
        assert!(s.contains("(recording)"), "{s}");
        assert!(s.contains("the RECORDING lost frames"), "{s}");
        assert!(s.contains("12 frame(s) dropped"), "{s}");
        // The mode's own framing is unchanged — still no verdict, still no
        // verify-mode vocabulary.
        assert!(s.contains("no verdict"), "{s}");
        assert!(!s.contains("FAIL"), "{s}");
        assert!(!s.contains("PASS"), "{s}");
        // And a lossy recording is still exit 0 in neutral mode: the fix is
        // vocabulary, not the exit contract.
        assert_eq!(resim_exit_code(&lossy, false), EXIT_PASS);
        assert_eq!(resim_exit_code(&lossy, true), EXIT_VIOLATION);
    }

    /// With NOTHING compared, "the frames match" is vacuously true and reads as
    /// a positive result. Reachable via `--duration 0`, or a run in which no
    /// produced topic carried a frame.
    #[test]
    fn a_run_that_compared_no_topic_does_not_claim_a_match() {
        let mut nothing = report(true, 0, false);
        nothing.topics_checked = 0;
        nothing.topics_passed = 0;

        let s = render_resim_summary(&nothing, Path::new("/tmp/run.mcap"));
        assert!(
            !s.contains("match the recording byte-for-byte"),
            "claimed a match having compared nothing:\n{s}"
        );
        assert!(s.contains("NOTHING was compared"), "{s}");
        assert!(s.contains("no verdict"), "{s}");
    }

    /// ANTI-TAUTOLOGY for the two arms above: a genuinely clean re-execution
    /// MUST still make the positive claim. Without this, deleting the claim
    /// outright would satisfy both of them.
    #[test]
    fn a_genuinely_clean_re_execution_still_claims_the_match() {
        let clean = report(true, 0, false);
        assert!(clean.violations.is_empty(), "helper precondition");
        let s = render_resim_summary(&clean, Path::new("/tmp/run.mcap"));
        assert!(s.contains("match the recording byte-for-byte"), "{s}");
        assert!(!s.contains("NOTHING was compared"), "{s}");
    }

    /// The neutral summary prints the external (driver) lines under the count
    /// they qualify, and its match observation names the driver frames left
    /// out. With nothing compared, the driver lines say so and the summary
    /// prints no line of its own claiming no topic carried a frame. A driver
    /// whose frames were all compared keeps the plain observation.
    #[test]
    fn the_neutral_summary_names_the_driver_frames_it_left_out() {
        let bag = Path::new("/tmp/run.mcap");
        let input = "NOTE: 1 topic(s) only external (driver) nodes write are recorded inputs \
                     and were NOT compared (driver nodes, as the replayed build declares them: \
                     cam): /rig/cam/image";
        let nothing = "NOTE: no topic was compared against the recording: no node other than \
                       an external (driver) node recorded or replayed a frame";
        let mut compared = report(true, 0, false);
        compared.topics_checked = 1;
        compared.topics_passed = 1;
        compared.driver_lines = vec![input.to_string()];
        compared.driver_frames_uncompared = true;
        let s = render_resim_summary(&compared, bag);
        let head = format!(
            "resim (no verdict): /tmp/run.mcap\n  re-executed 10 step(s), 1 produced \
             topic(s)\n  {input}\n  observation: the re-executed frames match the recording \
             byte-for-byte, except the external (driver) frames the NOTE lines above leave \
             out, which were not compared\n  no verdict was made"
        );
        assert!(s.starts_with(&head), "{s}");
        assert_eq!(s.matches("observation:").count(), 1, "{s}");

        let mut capture_only = report(true, 0, false);
        capture_only.topics_checked = 0;
        capture_only.topics_passed = 0;
        capture_only.driver_lines = vec![input.to_string(), nothing.to_string()];
        capture_only.driver_frames_uncompared = true;
        let s = render_resim_summary(&capture_only, bag);
        assert!(s.contains(&format!("  {input}\n  {nothing}\n")), "{s}");
        assert!(!s.contains("NOTHING was compared"), "{s}");
        assert!(!s.contains("byte-for-byte"), "{s}");

        let mut all_compared = report(true, 0, false);
        all_compared.driver_lines = vec!["NOTE: a shared topic compared over every frame".into()];
        let s = render_resim_summary(&all_compared, bag);
        assert!(
            s.contains("  observation: the re-executed frames match the recording byte-for-byte\n"),
            "{s}"
        );
        assert!(!s.contains("except the external (driver) frames"), "{s}");

        let mut crashed = compared.clone();
        crashed.node_failures = vec![("cam".into(), "tick PANICKED".into())];
        assert!(
            !render_resim_summary(&crashed, bag).contains(input),
            "a crashed run observed nothing, so it names no driver frames"
        );
    }

    /// A DIFFERING topic's violation is reported by the count, not twice. This
    /// pins that the unattributed-violation arm did not turn every ordinary
    /// divergence into a second, duplicated line.
    #[test]
    fn a_differing_topic_is_reported_once_not_twice() {
        let s = render_resim_summary(&report(false, 2, false), Path::new("/tmp/run.mcap"));
        assert!(s.contains("2 of 3 topic(s) differ"), "{s}");
        assert_eq!(
            s.matches("observation:").count(),
            1,
            "one divergence, one observation line:\n{s}"
        );
    }

    #[test]
    fn the_neutral_summary_names_a_schedule_divergence_separately() {
        let s = render_resim_summary(&report(false, 0, true), Path::new("/tmp/run.mcap"));
        assert!(s.contains("fire schedule differs"), "{s}");
        assert!(!s.contains("topic(s) differ"), "{s}");
    }

    #[test]
    fn the_neutral_summary_reports_a_crash_instead_of_a_no_verdict_observation() {
        // The hole a real-binary run found: neutral mode exited 3 on a
        // panicking candidate while printing only its ordinary summary, so the
        // operator saw a non-zero exit with nothing explaining it. A crash is
        // not an observation — it REPLACES the no-verdict framing.
        let mut crashed = report(false, 0, false);
        crashed.node_failures = vec![("planner".into(), "tick PANICKED".into())];
        let s = render_resim_summary(&crashed, Path::new("/tmp/run.mcap"));
        assert!(s.contains("NODE FAILURE"), "{s}");
        assert!(s.contains("planner"), "must name the node: {s}");
        assert!(s.contains("tick PANICKED"), "must name the reason: {s}");
        assert!(
            !s.contains("no verdict"),
            "a crash is not a no-verdict observation: {s}"
        );
        assert!(
            !s.contains("observation:"),
            "nothing was observed — the run did not complete: {s}"
        );
    }

    /// The provenance line rides EVERY path of the
    /// neutral renderer, the CRASH path included.
    ///
    /// The verify verdict prints it FIRST — `replay_engine::render_verdict`'s
    /// own comment says "above everything else, on the pass path and the fail
    /// path alike", and its `NODE FAILURE` block renders BELOW it — while the
    /// neutral renderer's crash arm returns EARLY, so without the helper the one
    /// path that exits NON-ZERO is also the only one that never says which
    /// contract it re-executed under. That is the reading an operator debugging
    /// a panicking candidate most needs: without the line a free-run bag, an
    /// older unstamped bag and an explicitly-stamped one produce the same crash
    /// report.
    ///
    /// Three claims, each catching its own broken variant: the line is PRESENT
    /// on this path; it sits under the header and ABOVE the failure block (the
    /// shape both arms share); and an ABSENT provenance renders NOTHING rather
    /// than a fabricated default.
    #[test]
    fn a_crashed_re_execution_still_states_its_coordination_provenance() {
        let bag = Path::new("/tmp/crash.mcap");

        let mut crashed = report(false, 0, false);
        crashed.node_failures = vec![("planner".into(), "tick PANICKED".into())];
        // The INFERRED suffix deliberately, not the bare lockstep line: it is
        // the distinction the whole `Option<CoordinationMode>` stamp exists to
        // preserve, and a renderer that hardcoded "coordination: lockstep"
        // would satisfy a bare `contains("coordination:")`.
        crashed.coordination =
            Some("coordination: lockstep (inferred: no coordination stamp)".to_string());
        let out = render_resim_summary(&crashed, bag);

        assert!(
            out.contains("NODE FAILURE"),
            "precondition: this really is the crash path: {out}"
        );
        assert!(
            out.contains("(inferred: no coordination stamp)"),
            "a crashed re-execution must still state the contract it ran under: {out}"
        );
        let header = out.find("resim FAILED").expect("the crash header");
        let coord = out.find("coordination:").expect("the provenance line");
        let failure = out.find("NODE FAILURE").expect("the failure block");
        assert!(
            header < coord && coord < failure,
            "the provenance sits under the header and above the failure block, exactly as \
             it does on the no-verdict path: {out}"
        );

        // ANTI-TAUTOLOGY: an absent provenance renders NOTHING on this path
        // either. Without it, a renderer that unconditionally printed a
        // lockstep line would pass every assertion above.
        let mut none = crashed.clone();
        none.coordination = None;
        let out = render_resim_summary(&none, bag);
        assert!(out.contains("NODE FAILURE"), "still the crash path: {out}");
        assert!(
            !out.contains("coordination:"),
            "an absent provenance must render NOTHING, never a default: {out}"
        );
    }

    /// The two environment lines a hand-built report carries in the arms below.
    fn env_lines() -> Vec<String> {
        vec![
            "WARNING: environment variable LD_PRELOAD is set now and was not set in the \
             recording. The dynamic linker reads it to choose the libraries each node loads, so \
             it can change the re-execution."
                .to_string(),
            "NOTE: 1 other environment variable differs from the recording. Cerulion does not \
             read it to decide what the re-execution runs, so it matters only if code in one of \
             your nodes reads it. Run with -v to list it."
                .to_string(),
        ]
    }

    /// The neutral summary's closing line, which every no-verdict arm ends on.
    const NO_VERDICT_FOOTER: &str = "  no verdict was made \u{2014} divergence is the OUTPUT \
                                     of a bare `--resim`, not a failure. Add `--verify` to \
                                     byte-compare against the recording and get the \
                                     pass/fail exit contract.\n";

    /// The environment block sits directly under the coordination line on the
    /// no-verdict arm, indented like it, and an empty block leaves the summary
    /// exactly as it renders without one. Hand-written expected output.
    #[test]
    fn the_environment_block_sits_under_the_coordination_line_in_the_summary() {
        let bag = Path::new("/tmp/x.mcap");
        let mut with_env = report(true, 0, false);
        with_env.coordination =
            Some("coordination: lockstep (inferred: no coordination stamp)".to_string());
        with_env.env_lines = env_lines();
        assert_eq!(
            render_resim_summary(&with_env, bag),
            format!(
                "resim (no verdict): /tmp/x.mcap\n\
                 \x20 coordination: lockstep (inferred: no coordination stamp)\n\
                 \x20 WARNING: environment variable LD_PRELOAD is set now and was not set in the \
                 recording. The dynamic linker reads it to choose the libraries each node loads, \
                 so it can change the re-execution.\n\
                 \x20 NOTE: 1 other environment variable differs from the recording. Cerulion \
                 does not read it to decide what the re-execution runs, so it matters only if \
                 code in one of your nodes reads it. Run with -v to list it.\n\
                 \x20 re-executed 10 step(s), 3 produced topic(s)\n\
                 \x20 observation: the re-executed frames match the recording byte-for-byte\n\
                 {NO_VERDICT_FOOTER}"
            )
        );

        let mut without_env = with_env.clone();
        without_env.env_lines = vec![];
        assert_eq!(
            render_resim_summary(&without_env, bag),
            format!(
                "resim (no verdict): /tmp/x.mcap\n\
                 \x20 coordination: lockstep (inferred: no coordination stamp)\n\
                 \x20 re-executed 10 step(s), 3 produced topic(s)\n\
                 \x20 observation: the re-executed frames match the recording byte-for-byte\n\
                 {NO_VERDICT_FOOTER}"
            )
        );
    }

    /// The crash arm prints the environment block too, under the coordination
    /// line and above the failure block; nothing else prints it on that path.
    #[test]
    fn a_crashed_re_execution_still_states_its_environment_block() {
        let bag = Path::new("/tmp/crash.mcap");
        let mut crashed = report(false, 0, false);
        crashed.node_failures = vec![("planner".into(), "tick PANICKED".into())];
        crashed.coordination =
            Some("coordination: lockstep (inferred: no coordination stamp)".to_string());
        crashed.env_lines = env_lines();
        let crash_footer = "  the re-execution did not complete, so nothing about the recording \
                            was observed. Fix the crash and re-run.\n";
        assert_eq!(
            render_resim_summary(&crashed, bag),
            format!(
                "resim FAILED: /tmp/crash.mcap\n\
                 \x20 coordination: lockstep (inferred: no coordination stamp)\n\
                 \x20 WARNING: environment variable LD_PRELOAD is set now and was not set in the \
                 recording. The dynamic linker reads it to choose the libraries each node loads, \
                 so it can change the re-execution.\n\
                 \x20 NOTE: 1 other environment variable differs from the recording. Cerulion \
                 does not read it to decide what the re-execution runs, so it matters only if \
                 code in one of your nodes reads it. Run with -v to list it.\n\
                 \x20 NODE FAILURE: 'planner' \u{2014} tick PANICKED\n\
                 {crash_footer}"
            )
        );

        let mut without_env = crashed.clone();
        without_env.env_lines = vec![];
        assert_eq!(
            render_resim_summary(&without_env, bag),
            format!(
                "resim FAILED: /tmp/crash.mcap\n\
                 \x20 coordination: lockstep (inferred: no coordination stamp)\n\
                 \x20 NODE FAILURE: 'planner' \u{2014} tick PANICKED\n\
                 {crash_footer}"
            )
        );
    }

    #[cfg(unix)]
    #[test]
    fn every_knob_survives_the_conversion_into_the_engines_options() {
        // The drop-a-knob guard. Asserted field by field rather than by struct
        // equality because `ReplayOptions` deliberately derives no `PartialEq`.
        let got = engine_options(
            ResimOptions {
                duration_bound_ns: Some(7_000_000_000),
                report_path: Some(PathBuf::from("/tmp/r.json")),
                tolerance_path: Some(PathBuf::from("/tmp/t.yaml")),
                tolerance_profile: Some(crate::tolerance::ToleranceProfile::CrossArch),
                strict_state: true,
                allow_param_change: true,
                record_out_path: Some(PathBuf::from("/tmp/o.mcap")),
                feed_index_budget: Some(4096),
                verifier_record_budget: Some(500_000),
            },
            true,
        );
        assert_eq!(got.feed_index_budget, Some(4096));
        assert_eq!(got.verifier_record_budget, Some(500_000));
        assert_eq!(
            got.purpose,
            crate::replay_engine::ReplayPurpose::Verify,
            "`--verify` must reach the engine as the identity-fed purpose"
        );
        assert_eq!(got.duration_bound_ns, Some(7_000_000_000));
        assert_eq!(
            got.record_out_path.as_deref(),
            Some(Path::new("/tmp/o.mcap")),
            "`--record-out` must reach the engine"
        );
        assert_eq!(got.report_path.as_deref(), Some(Path::new("/tmp/r.json")));
        assert_eq!(
            got.tolerance_path.as_deref(),
            Some(Path::new("/tmp/t.yaml"))
        );
        assert_eq!(
            got.tolerance_profile,
            Some(crate::tolerance::ToleranceProfile::CrossArch),
            "`--tolerance-profile` must reach the engine"
        );
        assert!(
            got.strict_state,
            "`--strict-state` must reach the engine — it is INERT on a \
             from-start bag, so no e2e this repo can cheaply build would catch \
             it being dropped here"
        );
        assert!(
            got.allow_param_change,
            "`--allow-param-change` must reach the engine: it is inert on a from-start bag"
        );

        // And the negative: a knob nobody set must not be invented.
        let none = engine_options(ResimOptions::default(), false);
        assert_eq!(
            none.purpose,
            crate::replay_engine::ReplayPurpose::Resim,
            "a neutral resim keeps the queue re-creation"
        );
        assert_eq!(none.duration_bound_ns, None);
        assert!(none.report_path.is_none());
        assert!(none.tolerance_path.is_none());
        assert!(none.tolerance_profile.is_none());
        assert!(!none.strict_state);
        assert!(!none.allow_param_change);
        assert!(none.record_out_path.is_none());
        assert!(none.feed_index_budget.is_none());
        assert!(none.verifier_record_budget.is_none());
    }

    #[test]
    fn a_misuse_never_exits_as_a_data_violation() {
        // THE constraint on this code, and the reason it is named rather than
        // spelled `ExitCode::FAILURE` at the call site: under `--verify`, 1
        // means "your code diverged". A malformed invocation reported as 1
        // makes CI announce a regression that does not exist.
        assert_ne!(EXIT_USAGE, EXIT_PASS);
        assert_ne!(EXIT_USAGE, EXIT_VIOLATION);
    }

    #[test]
    fn tolerance_profile_requires_resim_verify_and_conflicts_with_tolerance_file() {
        // Without --resim: refused as resim-only.
        let err = resolve_play_mode(PlayFlags {
            tolerance_profile: Some(crate::tolerance::ToleranceProfile::CrossArch),
            ..PlayFlags::default()
        })
        .unwrap_err();
        assert!(err.contains("--tolerance-profile"), "got: {err}");
        assert!(err.contains("--resim"), "got: {err}");

        // With --resim all but without --verify: refused as verify-only.
        let err = resolve_play_mode(PlayFlags {
            resim: Some("all".into()),
            tolerance_profile: Some(crate::tolerance::ToleranceProfile::CrossArch),
            ..PlayFlags::default()
        })
        .unwrap_err();
        assert!(err.contains("--tolerance-profile"), "got: {err}");
        assert!(err.contains("--verify"), "got: {err}");

        // Combined with --tolerance: mutually exclusive.
        let err = resolve_play_mode(PlayFlags {
            resim: Some("all".into()),
            verify: true,
            tolerance: Some(PathBuf::from("/tmp/t.yaml")),
            tolerance_profile: Some(crate::tolerance::ToleranceProfile::CrossArch),
            ..PlayFlags::default()
        })
        .unwrap_err();
        assert!(err.contains("--tolerance"), "got: {err}");
        assert!(err.contains("--tolerance-profile"), "got: {err}");

        // Legal with --resim all --verify.
        for profile in [
            crate::tolerance::ToleranceProfile::Strict,
            crate::tolerance::ToleranceProfile::CrossArch,
        ] {
            let mode = resolve_play_mode(PlayFlags {
                resim: Some("all".into()),
                verify: true,
                tolerance_profile: Some(profile),
                ..PlayFlags::default()
            })
            .expect("legal resim --verify --tolerance-profile");
            let PlayMode::Resim { options, .. } = mode else {
                panic!("expected resim mode");
            };
            assert_eq!(options.tolerance_profile, Some(profile));
        }
    }
}
