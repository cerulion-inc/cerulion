//! Reading a recording's node-state ANCHORS.
//!
//! The recorder puts anchors in the bag (`__cerulion/state`, plus the
//! `__cerulion/state_coverage.json` manifest that relates a record's
//! `node_idx` to a node id). The pure decision layer is
//! [`cerulion_core::state_restore`]. This module is the READER between them:
//! it turns a mapped bag into the [`AnchorFact`]s `plan_restore` judges and the
//! framed blobs `GraphRuntime::restore_node_states` applies.
//!
//! # Absent means FROM START, and that is the whole back-compat story
//!
//! Every pre-anchor bag carries no state channel, no state records and no
//! coverage manifest. [`read_bag_anchors`] returns [`BagAnchors::default`] for
//! all three, `plan_restore` sees a recording that begins at step 0, and the
//! answer is [`RestorePlan::FromStart`](cerulion_core::state_restore::RestorePlan::FromStart)
//! — byte-for-byte the replay a bag without anchors has always had.
//!
//! # What is REFUSED rather than guessed
//!
//! Two shapes cannot be read and are named instead of worked around:
//!
//! - **Ambiguous rank mapping.** Multi-ring inspection needs a unique rank
//!   per ring. Each rank has an independent assembler and node index table.
//!   The execution planner still accepts only single-ring checkpoints.
//! - **Several runs' anchors at the resume step.** A machine-wide recording
//!   legitimately carries more than one run, and picking one is picking which
//!   execution the verdict is about. `plan_restore` takes the run as an INPUT
//!   for exactly this reason, so the ambiguity is resolved here — by refusing.
//!
//! # The assembler's mode is READ, never assumed
//!
//! [`StateAssembler::armed`] discards records until the first `part == 0`,
//! which is correct for a recorder that attached MID-RUN (its ring cursor
//! landed inside somebody's blob) and WRONG for one that read from the start
//! (it would silently eat a whole anchor's head and report the rest as torn).
//! The manifest states which happened (`attached_mid_run`), so the mode is
//! chosen from that bit and never inferred from the record stream.

use std::collections::{BTreeMap, BTreeSet};

use cerulion_bag::{BagReader, STATE_TOPIC};
use cerulion_bagd::{StateCoverage, STATE_COVERAGE_ATTACHMENT};
use cerulion_core::state_restore::{AnchorFact, AnchorOutcome};
use cerulion_core::state_ring::{StateAnchorEvent, StateAssembler};

/// Everything a bag says about the node-state anchors it carries.
///
/// `Default` is the pre-anchor reading (no manifest, no records, no facts)
/// and is what every existing bag produces.
#[derive(Debug, Default)]
pub struct BagAnchors {
    /// Worker that owns each indexed node in the coverage manifest.
    pub node_ranks: BTreeMap<String, u32>,
    /// One fact per (run, step, node) the bag's state records describe.
    pub facts: Vec<AnchorFact>,
    /// The reassembled anchor payloads, keyed `(run_id, step)` then node id.
    ///
    /// Only COMPLETE anchors appear: a torn or skipped one has a
    /// [`AnchorFact`] (so `plan_restore` can name it) and no bytes (so nothing
    /// can apply it by accident).
    pub blobs: BTreeMap<(u64, u64), BTreeMap<String, Vec<u8>>>,
    /// Whether the bag carried a `__cerulion/state_coverage.json` at all.
    ///
    /// Distinguishes "this recorder was not configured for checkpoints" from
    /// "it was, and found nothing" — the two need different remedies and only
    /// the manifest's presence separates them.
    pub coverage_present: bool,
    /// Leading records the reader discarded as a mid-run attach's partial head.
    pub head_records_discarded: u64,
    /// Records the reader could not key at all.
    pub malformed_records: u64,
    /// Records whose `node_idx` no manifest entry names.
    ///
    /// Reported rather than dropped: an anchor that cannot be attributed is
    /// exactly how a node's state goes missing without anyone being told, and
    /// `plan_restore` will refuse the node as `Missing` with no idea why.
    pub unattributable_records: u64,
}

impl BagAnchors {
    /// The framed blobs for `(run_id, step)`, or an empty map.
    pub fn blobs_at(&self, run_id: u64, step: u64) -> BTreeMap<String, Vec<u8>> {
        self.blobs.get(&(run_id, step)).cloned().unwrap_or_default()
    }

    /// The distinct run ids whose anchors describe `step`, ascending.
    ///
    /// The resume step is fixed by the trace (`first_recorded_step - 1`), so
    /// the only remaining freedom is WHICH run's anchor at that step to apply
    /// — and more than one is an ambiguity the caller must refuse.
    pub fn runs_at_step(&self, step: u64) -> Vec<u64> {
        self.facts
            .iter()
            .filter(|f| f.step == step)
            .map(|f| f.run_id)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect()
    }
}

// The clause naming the ranks that published no state ring, taken from
// `cerulion_core::flashback::resim` rather than written again here.
//
// The SAME hole is described twice on one operator journey: `bag info` prints
// it as the stored `resimmable_reason` a capture carries, and a resim of that
// capture prints it as the refusal below. Two renderers would let those two
// sentences drift, and a reader who met a rank in one and not the other would
// learn that the tool had changed its mind about the recording.
//
// One renderer is not one ROSTER, which is the correction this import once
// overstated. The stored reason is built from the recorder's live rank sweep;
// this side reads the bag's `state_coverage.json`, which carries an empty
// `ranks_missing` for a capture because a capture walks no rank space. So
// `render_rank_hole` is what is called here rather than the bare clause: it
// takes WHERE the roster came from, and makes a capture's refusal say that it
// could not look and name the stored sentence as the authority.
//
// `bag_noun` comes from the same module for the same reason. This refusal
// opened "this recording" whatever it had read, so on a capture one sentence
// called one bag a recording and a CAPTURE at once.
use cerulion_core::flashback::resim::{bag_noun, render_rank_hole, RankRoster};

/// Where a roster read off a BAG came from: a capture's manifest or a
/// recording's.
///
/// Named here rather than written inline in the `#[error]` attribute, which is
/// the one place in this module a reader cannot see a `match`.
const fn manifest_roster(from_a_capture: bool) -> RankRoster {
    if from_a_capture {
        RankRoster::CaptureManifest
    } else {
        RankRoster::RecordingManifest
    }
}

/// Why a bag's anchors cannot be read.
///
/// Deliberately a small closed set: everything else about an anchor is a
/// DECISION and belongs to [`cerulion_core::state_restore`], which already owns
/// the vocabulary for it.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum AnchorReadRefusal {
    /// The ring join is ambiguous or the caller requires a single checkpoint stream.
    ///
    /// The rank clause is a property of the FORMAT, and the version in it is a
    /// literal 1 rather than `STATE_RECORD_FORMAT_VERSION`: rank arrived on the
    /// record at version 1 and stays arrived whatever this build reads, so
    /// templating the number would make the sentence claim the property began
    /// wherever the constant happens to sit.
    ///
    /// The claim about the BAG AT HAND is the second clause, and it branches on
    /// what the manifest proves. A manifest naming no state record format is a
    /// recording from before the key existed, and telling its operator that its
    /// records carry a rank is the same false sentence one bag population over.
    ///
    /// COMPATIBILITY: this variant GAINED the `state_record_format`,
    /// `ranks_missing` and `from_a_capture` fields. [`AnchorReadRefusal`] is
    /// public and is not `non_exhaustive`, so a struct pattern on this variant
    /// written outside this crate must account for the new fields: a brace
    /// pattern ending in `..` is unaffected, and a pattern naming only `rings`
    /// stops compiling. A struct variant has no path only pattern form, so
    /// there is no third shape to exempt here, and an identifier pattern that
    /// binds the refusal without destructuring it never reads a field at all.
    #[error(
        "this {} drained {rings} state rings{}. From state record format version 1 a state \
         record carries its producer's rank and the coverage manifest carries the ring to rank \
         join, so a bag of that format does say which ring each record came from; {}. \
         Inspection needs a unique rank for each ring and a unique node for each rank and \
         index. Replay cannot resume several checkpoint streams. {}",
        bag_noun(*from_a_capture),
        render_rank_hole(ranks_missing, manifest_roster(*from_a_capture)),
        match state_record_format {
            Some(v) => format!(
                "this {}'s manifest names state record format version {v}",
                bag_noun(*from_a_capture)
            ),
            None => format!(
                "this {}'s manifest names no state record format at all, so it makes no such \
                 claim about its own records",
                bag_noun(*from_a_capture)
            ),
        },
        if *from_a_capture {
            cerulion_core::flashback::resim::MULTI_RING_ADVICE
        } else {
            "Fix: replay a recording of a single rank (`cerulion graph run --record \
             --single-process`)"
        }
    )]
    MultiRingAmbiguous {
        /// How many rings the manifest declares.
        rings: usize,
        /// The state record format the manifest names, or `None` when it names
        /// none, which is every recording from before the key existed.
        state_record_format: Option<u32>,
        /// Ranks the manifest stamps as having published no state ring at all.
        ///
        /// Carried so the refusal answers the WARN that sent the operator to
        /// it. On a run of three or more ranks a rank hole and a multi-ring
        /// recording are ONE event: the gap publishes nothing and the ranks
        /// above it each publish a ring, so the operator is warned about a RANK
        /// and then met by a refusal about RINGS, with nothing joining the two.
        /// EMPTY on a multi-ring recording with no hole, where the clause
        /// renders nothing and the sentence is the one it always was, AND empty
        /// on every capture, which is what the flag below exists to separate.
        ranks_missing: Vec<u32>,
        /// Whether the bag this roster was read off is a flashback CAPTURE.
        ///
        /// `ranks_missing` is empty in two unrelated cases and no reader can
        /// tell them apart from the roster alone: a recording whose sweep ran
        /// and found no hole, and a capture, whose manifest
        /// (`StateCoverage::for_capture`) stamps the field empty by design
        /// because a capture walks no rank space. Without this flag the second
        /// rendered as the first, so a capture of a holed run carried a stored
        /// `resimmable_reason` naming the rank while a resim of that same bag
        /// named none, with neither sentence saying which had looked.
        ///
        /// Read from the presence of the capture's own
        /// `__cerulion/flashback.json`, which is the discriminator this module
        /// already uses for the same distinction: a `--record` bag carries
        /// none. It is also where the authoritative sentence lives, so the
        /// clause can send an operator to a file this very bag holds.
        from_a_capture: bool,
    },

    /// The trace cannot corroborate the state manifest's ownership claims.
    #[error("cannot verify checkpoint ownership: {detail}. Use a bag with consistent state and trace manifests")]
    TraceOwnership {
        /// The unreadable manifest or conflicting worker and node.
        detail: String,
    },

    /// The anchors at the resume step belong to more than one run.
    #[error(
        "this recording carries anchors from {} runs at step {step} ({}), so which execution the \
         replay resumes is ambiguous — and choosing one silently decides which run the verdict is \
         about. Fix: replay a recording of a single run, or record with `cerulion bag record \
         --run=<RUN>` so the bag is bound to one",
        runs.len(),
        runs.iter().map(|r| format!("{r:#018x}")).collect::<Vec<_>>().join(", ")
    )]
    AmbiguousRun {
        /// The resume step (`first_recorded_step - 1`).
        step: u64,
        /// Every run id whose anchor describes that step.
        runs: Vec<u64>,
    },

    /// The bag's records predate the state record format this build reads.
    #[error(
        "this recording's state records were written under {} and this build reads state record \
         format version {known}. The layouts differ: the header is a different width, so every \
         payload would be taken from the wrong offset, and a state record carries no checksum and \
         no version of its own for a reader to catch that on. Applying those bytes would restore a \
         node from data that is not its state and report a confident divergence about an execution \
         that never happened. Fix: recorded before state record format {known}; re-record",
        match carried {
            Some(v) => format!("state record format version {v}"),
            None => "a state record format this bag does not name".to_string(),
        }
    )]
    StateRecordFormatTooOld {
        /// The version the bag's manifest carries, or `None` when it names none.
        carried: Option<u32>,
        /// The version this build reads.
        known: u32,
    },

    /// The bag's records were written under a LATER state record format than
    /// this build reads.
    ///
    /// Its own arm rather than a reuse of
    /// [`StateRecordFormatTooOld`](Self::StateRecordFormatTooOld), because the
    /// REMEDY is the opposite one: a bag from an earlier format has to be
    /// re-recorded, and a bag from a later format has to be read by a later
    /// build. An operator handed the wrong one of those two sentences throws
    /// away a recording that was never damaged.
    #[error(
        "this recording's state records were written under state record format version {carried} \
         and this build reads state record format version {known}. A later format is free to lay \
         the record out differently, and a state record carries no checksum for a reader to catch \
         a decode from the wrong offset on, so assembling these bytes could restore a node from \
         data that is not its state and report a confident divergence about an execution that \
         never happened. The recording is not damaged and does not need re-recording. Fix: read \
         it with a build that reads state record format version {carried}"
    )]
    StateRecordFormatTooNew {
        /// The version the bag's manifest carries, above this build's.
        carried: u32,
        /// The version this build reads.
        known: u32,
    },

    /// The restore points in this bag were selected by more than one capture.
    #[error(
        "this capture's restore points name {} different capture events ({}), so the ranks were \
         cut at two unrelated instants and a resume from them would start the graph from two \
         different moments at once: every cross-rank edge between them would be replayed against \
         state that never coexisted, and the divergence report would be about an execution that \
         never happened. Fix: resume from a bag whose ranks were all selected by one capture, or \
         re-record",
        captures.len(),
        captures
            .iter()
            .map(|(seq, ranks)| format!(
                "capture {seq} carries rank(s) {}",
                ranks.iter().map(u32::to_string).collect::<Vec<_>>().join(", ")
            ))
            .collect::<Vec<_>>()
            .join("; ")
    )]
    MixedCaptureIdentity {
        /// Every capture number the restore points name, each with the ranks
        /// that carry it, in capture order.
        ///
        /// BOTH halves are quoted in the message. The numbers alone say the set
        /// is mixed; the ranks are what tells an operator which half of their
        /// graph came from where, which is the difference between a message they
        /// can act on and one they can only believe.
        captures: Vec<(u64, Vec<u32>)>,
    },
}

/// Read the OPTIONAL `__cerulion/state_coverage.json` manifest.
///
/// The three arms mirror [`crate::replay_engine`]'s `record_coverage` reader,
/// and for the same reason — but the CONSEQUENCE of the failure arms is
/// different and worth naming, because here it is not benign. An unreadable
/// state manifest means the `node_idx → node id` table is gone, so every state
/// record becomes unattributable; the reader reports that count and the
/// restore then refuses per node with `Missing`. That is loud in the right
/// place (the operator learns their run's nodes have no anchor) and the `warn!`
/// is what connects it to the manifest rather than to the recorder.
///
/// # A manifest from a NEWER bagd is READ, not refused
///
/// `version` is compared and NAMED, never used as a gate. That is the same
/// rule `replay_engine`'s `record_coverage` reader follows
/// (pinned by
/// `replay_engine_test::a_coverage_manifest_from_a_newer_bagd_is_read_and_the_skew_is_named`):
/// reading it is the right call, because refusing a readable bag on a version
/// bump turns every additive field into a compatibility break — and additive is
/// exactly what the manifest fields `mirrors_established`, `prefix_lost` and
/// `run_binding` are (each carries NO
/// version bump, so old readers keep working).
///
/// The reason that is SAFE here — and it is a property of this reader, not an
/// assumption — is that every field a newer manifest could change the meaning
/// of lands on a REFUSAL rather than a confident restore:
///
/// - Every indexed ring must resolve to a unique producer for multi-ring inspection.
///   The resume planner still rejects more than one state ring.
/// - `attached_mid_run` selects the assembler mode, and BOTH readings of it
///   refuse: armed-on-a-from-start eats the head and reports the node uncovered,
///   passthrough-on-a-mid-run reports the headless tail `Torn`. The discriminator
///   is WHICH refusal, which is exactly what the two arms
///   `a_mid_run_attach_discards_the_partial_head_it_landed_inside_and_serves_the_next_anchor`
///   and `a_from_start_recording_missing_an_anchors_head_is_reported_torn_not_discarded`
///   pin.
/// - `nodes[*].node_idx` is written by the SAME recorder that wrote the records
///   it keys, so an ADDITIVE field cannot desynchronise the two halves.
///
/// **The one change that would oblige a gate** is therefore a v2 that redefines
/// what `node_idx` MEANS while keeping its name and shape — because a
/// mis-attribution is the only outcome here that is a confident WRONG claim
/// rather than a refusal, and this module's own `MultiRingAmbiguous` text says
/// what that costs: applying one node's recorded state to another "would
/// produce a confident divergence report about an execution that never
/// happened". A field like that must ship the full treatment (bump the
/// version and gate the READER on it) rather than relying on this warn.
fn read_state_coverage(reader: &BagReader) -> Option<StateCoverage> {
    read_state_coverage_reporting(reader, true)
}

/// [`read_state_coverage`] with its DIAGNOSTICS switchable.
///
/// # Why a second consumer must read QUIETLY
///
/// This attachment has a SECOND reader: [`read_state_arm`],
/// which the replay engine calls to reconstruct the catch-up clamp. Both read
/// the SAME bytes off the SAME `BagReader`, so with both announcing, a mid-run
/// resume printed every skew/malformed line TWICE: one condition, one bag, two
/// identical lines an operator cannot act on differently.
///
/// The announcement belongs to the ANCHORS path and stays there. Every line
/// here is about a restore ("this recording's anchors are unusable", "if the
/// restore reports missing anchors"), and the arm read performs no restore — it
/// takes one `Option` field and installs a clamp. So the quiet read is not a
/// suppressed warning, it is a reader that has nothing of its own to say.
///
/// It also RESTORES the earlier reading on the from-start path exactly: a
/// from-start replay returns at `first.step == 0` before `read_bag_anchors` is
/// ever called, so that path announced nothing before this arm existed and
/// announces nothing now.
fn read_state_coverage_reporting(reader: &BagReader, report: bool) -> Option<StateCoverage> {
    let att = match reader.attachment(STATE_COVERAGE_ATTACHMENT) {
        Ok(Some(att)) => att,
        Ok(None) => return None,
        Err(e) => {
            if report {
                tracing::warn!(
                    attachment = STATE_COVERAGE_ATTACHMENT,
                    error = %e,
                    "replay: could not read the checkpoint coverage manifest — the node index \
                     every state record carries cannot be resolved to a node id, so this \
                     recording's anchors are unusable and a mid-run replay will refuse"
                );
            }
            return None;
        }
    };
    match serde_json::from_slice::<StateCoverage>(&att.data) {
        Ok(coverage) => {
            // FORWARD only, and WARN only, which is the right treatment for the
            // direction it owns: a newer manifest's extra keys are ignorable by
            // construction (the type carries no `deny_unknown_fields`), so the
            // bag is readable and refusing it would turn every additive field
            // into a compatibility break. The BACKWARD direction is a different
            // gate and cannot be this one: it lives in `read_bag_anchors`, it
            // REFUSES rather than warns, and it reads
            // `state_record_format_version` rather than this constant, because
            // an older bag's RECORDS are laid out differently and reading them
            // is the silent wrong restore this warn would wave through.
            if report && coverage.version > cerulion_bagd::STATE_COVERAGE_VERSION {
                tracing::warn!(
                    attachment = STATE_COVERAGE_ATTACHMENT,
                    bag_version = coverage.version,
                    supported_version = cerulion_bagd::STATE_COVERAGE_VERSION,
                    "replay: this bag's checkpoint manifest was recorded by a NEWER bagd \
                     (manifest version {} vs the {} this build understands) — it is being read as \
                     the version this build knows. If the restore reports missing anchors, \
                     suspect this skew before suspecting the recording",
                    coverage.version,
                    cerulion_bagd::STATE_COVERAGE_VERSION
                );
            }
            Some(coverage)
        }
        Err(e) => {
            if report {
                tracing::warn!(
                    attachment = STATE_COVERAGE_ATTACHMENT,
                    error = %e,
                    "replay: malformed state_coverage.json attachment — the node index every \
                     state record carries cannot be resolved to a node id, so this recording's \
                     anchors are unusable and a mid-run replay will refuse"
                );
            }
            None
        }
    }
}

/// The CAPTURE PLANE this recording's anchors were taken
/// under, or `None` when the bag names none.
///
/// # Why this is read APART from the resume plan
///
/// The catch-up clamp applies to the whole replayed run, and a replay
/// has TWO entry shapes: a mid-run RESUME, and a FROM-START replay of a
/// `--record` bag (`resolve_resume` answers `Ok(None)` at step 0 — the
/// constructor's state IS the state). Only the first builds a `ResumePlan`, so
/// a clamp carried on the plan is installed on exactly the shape that is NOT
/// the ordinary `graph run --record` bag — while the plane is always-on, so
/// that bag's live steps WERE clamped and its replay would run the full
/// catch-up burst.
///
/// So the arm is read from the BAG, once, on both paths.
///
/// It reads the coverage attachment ONLY — no state records are walked — which
/// is what makes it affordable on the from-start path, where nothing else needs
/// them.
///
/// QUIET by construction: on a mid-run resume `read_bag_anchors` has already
/// read and announced this same attachment, and a second identical line is
/// noise.
///
/// (`read_state_coverage_reporting`, which carries the full adjudication, is
/// deliberately PROSE in backticks rather than an intra-doc link: it is private
/// and this item is `pub`, so a link fails CI's Documentation job under
/// `RUSTDOCFLAGS=-D warnings` — the same class `graph/runtime.rs` states for
/// `attach_state_arm`.)
pub fn read_state_arm(reader: &BagReader) -> Option<cerulion_bagd::StateArmCoverage> {
    let coverage = read_state_coverage_reporting(reader, false);
    if coverage.is_none()
        && reader
            .attachment(STATE_COVERAGE_ATTACHMENT)
            .ok()
            .flatten()
            .is_some()
    {
        // The attachment IS there and could not be read. That is the one arm
        // this reader must not swallow: it silently costs the replay its clamp,
        // and on a from-start bag NOTHING else reads this attachment, so without
        // this line the loss is invisible at every level.
        //
        // Its OWN sentence, not the anchors path's. That path reports a
        // RESTORE that will refuse; this one reports a `Period` catch-up burst
        // the recording did not run, which shows up as a divergence the
        // candidate did not cause — different consequence, different remedy,
        // so a reader on the mid-run path gets two lines that say different
        // things rather than the duplicate this reader was made quiet for.
        tracing::warn!(
            attachment = STATE_COVERAGE_ATTACHMENT,
            "replay: this recording's checkpoint manifest is present but unreadable, so the \
             catch-up clamp its live steps ran under cannot be reconstructed — this replay runs \
             UNCLAMPED, and a `Period` node may fire a catch-up burst the recording never did. \
             Re-record to fix; the divergence that follows is not the candidate's"
        );
    }
    coverage.and_then(|c| c.armed)
}

fn index_table(coverage: &StateCoverage) -> Option<BTreeMap<(u32, u32), String>> {
    let ranks = &coverage.ring_ranks;
    // A capture with an armed state plane but no retained checkpoint has
    // no contributing rings, even when several were declared.
    if ranks.is_empty() && coverage.records == 0 && coverage.nodes.is_empty() {
        return Some(BTreeMap::new());
    }
    let legacy = ranks.is_empty() && coverage.rings_declared <= 1;
    // The declared count excludes discovered rings. Check the join itself.
    if ranks.values().collect::<BTreeSet<_>>().len() != ranks.len() {
        return None;
    }
    let mut table = BTreeMap::new();
    for (node_id, node) in &coverage.nodes {
        if let Some(idx) = node.node_idx {
            let rank = if legacy { 0 } else { *ranks.get(&node.ring)? };
            if table.insert((rank, idx), node_id.clone()).is_some() {
                return None;
            }
        }
    }
    Some(table)
}

/// Trace manifests can contradict the state join, never supply a missing one.
/// With an explicit ring mapping the worker shares one ordered list between
/// both rings. A legacy single ring has its own state indices.
fn check_trace_owners(
    reader: &BagReader,
    table: &BTreeMap<(u32, u32), String>,
    mapped: bool,
) -> Result<(), AnchorReadRefusal> {
    use crate::replay_cmd::{
        TraceManifest, DEPARTURE_RING_RANK, TRACE_MANIFEST_PREFIX, TRACE_MANIFEST_SUFFIX,
    };
    let refusal = |detail| AnchorReadRefusal::TraceOwnership { detail };
    let mut trace_lengths = BTreeMap::new();
    let mut owners = BTreeMap::new();
    for a in reader.attachments().map_err(|e| refusal(e.to_string()))? {
        let Some(id) = a
            .name
            .strip_prefix(TRACE_MANIFEST_PREFIX)
            .and_then(|name| name.strip_suffix(TRACE_MANIFEST_SUFFIX))
        else {
            continue;
        };
        let rank = id
            .parse::<u32>()
            .map_err(|_| refusal(format!("invalid worker rank in {}", a.name)))?;
        if rank == DEPARTURE_RING_RANK {
            continue;
        }
        let trace: TraceManifest = serde_json::from_slice(&a.data)
            .map_err(|e| refusal(format!("invalid trace manifest for rank {rank}: {e}")))?;
        if trace_lengths.insert(rank, trace.node_ids.len()).is_some() {
            return Err(refusal(format!("duplicate trace manifest for rank {rank}")));
        }
        for (index, node) in trace.node_ids.into_iter().enumerate() {
            if owners.insert(node, (rank, index)).is_some() {
                return Err(refusal(format!(
                    "duplicate trace node at rank {rank} index {index}"
                )));
            }
        }
    }
    for (&(rank, index), node) in table {
        let index = index as usize;
        let conflict = match owners.get(node) {
            Some(&(worker, slot)) => worker != rank || (mapped && slot != index),
            // An extra checkpoint (for example, a stopped node absent from
            // the graph) is unused unless the trace assigns its slot elsewhere.
            None => mapped && trace_lengths.get(&rank).is_some_and(|&len| index < len),
        };
        if conflict {
            return Err(refusal(format!(
                "the trace disagrees with state node `{node}` at rank {rank} index {index}"
            )));
        }
    }
    Ok(())
}

/// The `__cerulion/flashback.json` attachment a Flashback CAPTURE carries.
///
/// A `--record` bag has none, and that absence is the gate on the identity
/// refusal below: nothing about an ordinary recording's resume changes.
const FLASHBACK_MANIFEST_ATTACHMENT: &str = "__cerulion/flashback.json";

/// Is this bag a flashback CAPTURE rather than an ordinary recording?
///
/// The attachment's mere PRESENCE is the answer, which is the same rule
/// [`mixed_capture_identities`] below is gated on and the reason
/// [`FLASHBACK_MANIFEST_ATTACHMENT`] documents it: a `--record` bag carries
/// none.
///
/// Presence only, and deliberately nothing about the content: a capture whose
/// manifest is truncated or unparseable is still a capture, and the one thing
/// this answer is used for is whether an empty rank roster means "no hole" or
/// "this manifest could not look". Reading it tolerantly and then treating a
/// damaged manifest as a recording would put the confident answer back.
///
/// # Only `Ok(None)` is a recording
///
/// That is the promise above read as code. An arm accepting `Ok(Some(_))`
/// alone answers a READ ERROR as "this is a recording", which is the one
/// answer a damaged bag must never get. `BagReader::attachment` walks the
/// summary's whole attachment index, so a damaged summary, a truncated
/// attachment, or an UNRELATED attachment that will not read all reach it.
///
/// LATENT rather than live, stated so nobody reads this paragraph as a bug
/// report: the one caller cannot reach the error today, because
/// [`read_state_coverage`] reads the coverage manifest off the same index a
/// step earlier, answers `None` for the same fault, and `read_bag_anchors`
/// then returns no anchors rather than building this refusal at all. What is
/// fixed here is the ANSWER, which the doc states as a contract and the next
/// caller would inherit.
///
/// The bias is deliberate and it is the safe one. A recording misread as a
/// capture gains a clause saying its roster could not witness a hole, which is
/// true of a bag whose attachments cannot be read; a capture misread as a
/// recording renders the confident "no rank published nothing". `bag_cmd`'s
/// reader already answers this way for the same reason: its
/// `FlashbackReading::IndexUnreadable` is documented as "NOT evidence that
/// none exists".
pub(crate) fn is_flashback_capture(reader: &BagReader) -> bool {
    !matches!(reader.attachment(FLASHBACK_MANIFEST_ATTACHMENT), Ok(None))
}

/// The capture numbers this bag's restore points name, when there is more than
/// one of them. `None` when the set is whole.
///
/// # Read tolerantly, and every degradation means "not mixed"
///
/// The same rule `replay_engine`'s `capture_anchor_target_ns` is read under, and
/// for the same reason: this attachment describes what a capture was ABOUT, and
/// a resume that refused because a prose field would not parse would be refusing
/// over metadata it does not otherwise read. So a bag with no attachment, an
/// attachment that is not JSON, a manifest with no `anchor.per_rank` block, an
/// entry with no `capture_seq`, and a set whose entries agree all reach the same
/// answer: `None`, not mixed, carry on. That covers every bag written before the
/// per-rank block existed and every ordinary capture written after it.
///
/// The refusal therefore fires on exactly one shape: a manifest that DOES carry
/// per-rank restore points and whose points name two or more DIFFERENT captures.
/// A bag cannot reach that shape by being old or by being damaged; it reaches it
/// by having been assembled from two captures.
///
/// # Why the manifest and not the records
///
/// The identity is stamped at SELECTION, and a state record is written at
/// harvest, long before any capture exists. There is nowhere on the record for
/// it to be, which is the same reason the recorder puts it on the manifest.
fn mixed_capture_identities(reader: &BagReader) -> Option<Vec<(u64, Vec<u32>)>> {
    let attachment = reader.attachment(FLASHBACK_MANIFEST_ATTACHMENT).ok()??;
    let parsed: serde_json::Value = serde_json::from_slice(&attachment.data).ok()?;
    let per_rank = parsed.get("anchor")?.get("per_rank")?.as_object()?;
    // Keyed by capture, valued by the ranks that name it, so the message can
    // state which half of the graph came from where. `BTreeMap` for both, so two
    // reads of one bag render the same sentence.
    let mut by_capture: BTreeMap<u64, Vec<u32>> = BTreeMap::new();
    for (rank, entry) in per_rank {
        let Some(seq) = entry.get("capture_seq").and_then(serde_json::Value::as_u64) else {
            continue;
        };
        // A rank key that is not a number is a manifest this reader does not
        // understand, and the tolerant rule says carry on rather than refuse.
        let Ok(rank) = rank.parse::<u32>() else {
            continue;
        };
        by_capture.entry(seq).or_default().push(rank);
    }
    if by_capture.len() < 2 {
        return None;
    }
    for ranks in by_capture.values_mut() {
        ranks.sort_unstable();
    }
    Some(by_capture.into_iter().collect())
}

/// Read every attributable anchor without authorizing a resume.
pub fn read_bag_anchors(reader: &BagReader) -> Result<BagAnchors, AnchorReadRefusal> {
    read_anchors(reader, AnchorUse::Inspect)
}

pub(crate) fn read_resume_anchors(reader: &BagReader) -> Result<BagAnchors, AnchorReadRefusal> {
    read_anchors(reader, AnchorUse::Resume)
}

#[derive(Clone, Copy)]
enum AnchorUse {
    Inspect,
    Resume,
}

fn read_anchors(reader: &BagReader, purpose: AnchorUse) -> Result<BagAnchors, AnchorReadRefusal> {
    let Some(coverage) = read_state_coverage(reader) else {
        // No manifest: either a pre-anchor bag (the overwhelming majority) or
        // one whose manifest could not be read (already warned above). Either
        // way there is no index table, so no record could be attributed — and
        // reading them only to report every one unattributable would turn every
        // ordinary bag into a noisy no-op.
        return Ok(BagAnchors::default());
    };
    let streams = coverage.rings_declared.max(coverage.ring_ranks.len());
    let ambiguous = || AnchorReadRefusal::MultiRingAmbiguous {
        rings: streams,
        state_record_format: coverage.state_record_format_version,
        ranks_missing: coverage.ranks_missing.clone(),
        from_a_capture: is_flashback_capture(reader),
    };
    if matches!(purpose, AnchorUse::Resume) && streams > 1 {
        return Err(ambiguous());
    }
    let table = index_table(&coverage).ok_or_else(ambiguous)?;
    // The version gate, BOTH WAYS, and it lives HERE rather than in the parse.
    //
    // A state record carries no version of its own before format version 1 and
    // no checksum at any version, so nothing at the RECORD level can catch a bag
    // written under a different layout: `StateRecordHeader::from_bytes` takes a
    // fixed-width array and would simply read a different field out of each
    // offset. The only discriminator is the BAG's, which is why the manifest
    // carries the writer's record format and why an absent key is refused rather
    // than read as "version 0": a manifest that predates the key and a manifest
    // whose writer forgot it are the same bytes, and the safe reading of both is
    // a refusal.
    //
    // EXACT EQUALITY, and the too-new half is the half worth arguing for. This
    // gate read `v >= known`, which admitted a manifest naming format 2 or later
    // into a version 1 assembler. Every record then failed `validate` and landed
    // as `Malformed`, which is counted into `malformed_records` and logged at
    // `debug`, so the reader answered "this bag records no anchor" and sent the
    // operator to re-record a bag that is perfectly good and simply newer than
    // this build. That is the same misdiagnosis the too-old arm exists to
    // prevent, arriving from the other side, so it gets the same treatment: a
    // refusal that NAMES both versions and says which build to reach for. It
    // fires before the assembler exists, so
    // no record of a future format is ever assembled or counted.
    //
    // It is in `read_bag_anchors` and NOT in `read_state_coverage`, which
    // `read_state_arm` shares: a refusal at the parse would take the catch-up
    // clamp away from every bag whose records this build cannot read, on the
    // from-start path, which this gate has no business touching.
    let known = cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION;
    match coverage.state_record_format_version {
        Some(v) if v == known => {}
        Some(v) if v > known => {
            return Err(AnchorReadRefusal::StateRecordFormatTooNew { carried: v, known })
        }
        carried => return Err(AnchorReadRefusal::StateRecordFormatTooOld { carried, known }),
    }
    // Check capture identity before ownership so the two refusals above keep
    // their precedence exactly. A bag that is multi-ring ambiguous or written
    // under an older record format is still refused for THAT, which is the
    // stronger fact: those two say the records cannot be read at all, while this
    // one says they can be read and must not be combined.
    if let Some(captures) = mixed_capture_identities(reader) {
        return Err(AnchorReadRefusal::MixedCaptureIdentity { captures });
    }

    if !table.is_empty() {
        check_trace_owners(reader, &table, !coverage.ring_ranks.is_empty())?;
    }

    let mut out = BagAnchors {
        node_ranks: table
            .iter()
            .map(|(&(rank, _), id)| (id.clone(), rank))
            .collect(),
        coverage_present: true,
        ..BagAnchors::default()
    };
    let new_assembler = || {
        if coverage.attached_mid_run {
            StateAssembler::armed()
        } else {
            StateAssembler::passthrough()
        }
    };
    let mut assemblers = BTreeMap::new();
    for &rank in coverage.ring_ranks.values() {
        assemblers.insert(rank, new_assembler());
    }
    if assemblers.is_empty() {
        assemblers.insert(0, new_assembler());
    }

    // STREAMED, and filtered to the state channel INSIDE the reader — never
    // `recover_messages`, which collects every message in the bag into a
    // `Vec<BagMessage>` whose payloads are owned copies. A recording is
    // routinely gigabytes of camera frames and the anchors are a few hundred
    // kilobytes on ONE reserved channel, so collecting first would make every
    // mid-run replay's peak memory the size of the bag before a single frame of
    // it was needed. `recover_messages_on_topic` tests the topic against the
    // borrowed message and copies only what matches.
    //
    // A read failure here is NOT a refusal: the bag's mandatory artifacts were
    // already read to get this far, and an unreadable OPTIONAL channel must not
    // out-rank them. It leaves `facts` empty, which reads downstream as "no
    // anchor for this node" — the same answer as a bag that has none.
    let messages = match reader.recover_messages_on_topic(STATE_TOPIC) {
        Ok(messages) => messages,
        Err(e) => {
            tracing::warn!(
                error = %e,
                "replay: could not walk this bag's messages to collect its checkpoint anchors — \
                 a mid-run replay will refuse for want of state it cannot read"
            );
            return Ok(out);
        }
    };

    let resolve = |rank, node_idx: u32, out: &mut BagAnchors| -> Option<String> {
        match table.get(&(rank, node_idx)) {
            Some(id) => Some(id.clone()),
            None => {
                out.unattributable_records += 1;
                None
            }
        }
    };

    for message in messages {
        // A mid-stream read error ENDS the walk with whatever was assembled,
        // which is exactly what `recover_messages` did: it returned the
        // messages before the tear paired with `TornTail`, and this reader
        // ignored the verdict. A torn state channel is not silent — it leaves
        // the affected anchors incomplete, so `plan_restore` refuses the nodes
        // they belong to by name.
        let message = match message {
            Ok(m) => m,
            Err(e) => {
                tracing::warn!(
                    error = %e,
                    "replay: this bag's message stream is torn — the checkpoint anchors after the \
                     tear are unreadable, so a mid-run replay will refuse for the nodes they \
                     describe"
                );
                break;
            }
        };
        use cerulion_core::state_ring::{StateRecordHeader, STATE_RECORD_HEADER_SIZE};
        let Some(header) = message.data.first_chunk::<STATE_RECORD_HEADER_SIZE>() else {
            out.malformed_records += 1;
            continue;
        };
        let rank = StateRecordHeader::from_bytes(header).rank;
        let Some(assembler) = assemblers.get_mut(&rank) else {
            out.unattributable_records += 1;
            continue;
        };
        let Some(event) = assembler.feed(&message.data) else {
            continue;
        };
        match event {
            StateAnchorEvent::Complete {
                run_id,
                step,
                node_idx,
                bytes,
                ..
            } => {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    continue;
                };
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node: node.clone(),
                    outcome: AnchorOutcome::Complete,
                });
                out.blobs
                    .entry((run_id, step))
                    .or_default()
                    .insert(node, bytes);
            }
            StateAnchorEvent::Torn {
                run_id,
                step,
                node_idx,
                ..
            } => {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    continue;
                };
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node,
                    outcome: AnchorOutcome::Torn,
                });
            }
            // Precedence: a SKIP for an anchor this stream already COMPLETED is
            // a DIAGNOSTIC, not an outcome. Recording it as one would put a Complete
            // and a Skipped fact on the same `(run, step, node)` and let a restore
            // apply state the very next fact contradicts — which is the whole reason
            // the rule exists. The anchor already produced its fact and its blob; this
            // says a capture child was killed between publishing that record and
            // bumping its accounting word, which is worth an operator's attention and
            // nothing else.
            StateAnchorEvent::SkipAfterComplete {
                run_id,
                step,
                node_idx,
                cause,
                ..
            } => {
                let node = resolve(rank, node_idx, &mut out).unwrap_or_default();
                tracing::warn!(
                    run_id,
                    step,
                    node = %node,
                    cause = ?cause,
                    "replay: this bag carries BOTH a complete anchor and a skip for one node at \
                     one step — a capture child was killed between publishing its final record \
                     and recording that it had. The COMPLETE anchor is authoritative and is \
                     being used; the skip is the parent's post-mortem guess about accounting it \
                     could not see"
                );
            }
            StateAnchorEvent::Skipped {
                run_id,
                step,
                node_idx,
                cause,
                ..
            } => {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    continue;
                };
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node,
                    outcome: AnchorOutcome::Skipped(cause),
                });
            }
            StateAnchorEvent::Malformed { reason } => {
                out.malformed_records += 1;
                tracing::debug!(
                    reason = %reason,
                    "replay: a state record could not be keyed; it contributes to no anchor"
                );
            }
        }
    }
    // Anything still open when the stream ends is TORN, not short — the same
    // rule the recorder's own ledger applies at finish.
    for (rank, mut assembler) in assemblers {
        for event in assembler.finish() {
            if let StateAnchorEvent::Torn {
                run_id,
                step,
                node_idx,
                ..
            } = event
            {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    continue;
                };
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node,
                    outcome: AnchorOutcome::Torn,
                });
            }
        }
        out.head_records_discarded += assembler.discarded();
    }

    if out.unattributable_records > 0 {
        tracing::warn!(
            records = out.unattributable_records,
            "replay: this recording carries state records whose node index no manifest entry \
             names, so they belong to no node here — the nodes they describe will read as having \
             no anchor. Suspect a recorder older than the manifest's node_idx field, or a bag \
             whose coverage manifest was written by a different run"
        );
    }
    Ok(out)
}

/// Maximum number of per-frame or per-record items `bag info --json` retains
/// in any single bounded list during mid-run inspection (tie-band sequences per
/// topic, pre-anchor external sequences per topic, open anchors at the target
/// resume step, or anchor facts at the target resume step). Bags exceeding this
/// bound report mid-run resume as `unknown` rather than growing memory with bag
/// length or silently truncating.
pub(crate) const INSPECT_ITEM_BOUND: usize = 65_536;

/// Upper bound on total retained target-step checkpoint payload bytes during
/// `bag info --json` inspection: the sum of every open target-step payload
/// buffer across all rank assemblers plus every completed blob retained in
/// `BagAnchors::blobs`.
///
/// One full state-record part carries 472 payload bytes, so 256 MiB holds
/// roughly 570,000 full parts (far above ordinary node checkpoints) while
/// staying well below the 2 GiB legacy arena materialization cap.
pub(crate) const INSPECT_PAYLOAD_BYTE_BOUND: usize = 256 * 1024 * 1024;

/// Bounds enforced by the inspection-only resume anchor reader.
#[derive(Debug, Clone, Copy)]
pub(crate) struct InspectAnchorBounds {
    pub(crate) item_bound: usize,
    pub(crate) payload_byte_bound: usize,
}

impl InspectAnchorBounds {
    pub(crate) const PRODUCTION: Self = Self {
        item_bound: INSPECT_ITEM_BOUND,
        payload_byte_bound: INSPECT_PAYLOAD_BYTE_BOUND,
    };
}

/// Shared accounting across all rank assemblers during one inspection pass so
/// rank count cannot multiply any bound.
///
/// `open_live`, `later_steps_live`, and `retained_payload_bytes` track live
/// retained entries and payload bytes across all rank assemblers;
/// `completed_inserted` tracks distinct `(run_id, node_idx)` keys in
/// `completed` (which never removes entries).
#[derive(Debug)]
struct InspectAnchorBudget {
    bounds: InspectAnchorBounds,
    open_live: usize,
    later_steps_live: usize,
    completed_inserted: usize,
    retained_payload_bytes: usize,
}

impl InspectAnchorBudget {
    fn new(bounds: InspectAnchorBounds) -> Self {
        Self {
            bounds,
            open_live: 0,
            later_steps_live: 0,
            completed_inserted: 0,
            retained_payload_bytes: 0,
        }
    }

    fn try_insert_open(&mut self, target_step: u64) -> Result<(), String> {
        if self.open_live >= self.bounds.item_bound {
            return Err(format!(
                "Open checkpoint anchors at resume step {target_step} exceed the inspection bound of {} items; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                self.bounds.item_bound
            ));
        }
        self.open_live += 1;
        Ok(())
    }

    fn release_open(&mut self, payload_bytes: usize) {
        self.open_live = self.open_live.saturating_sub(1);
        self.retained_payload_bytes = self.retained_payload_bytes.saturating_sub(payload_bytes);
    }

    fn try_insert_later_step(&mut self, target_step: u64) -> Result<(), String> {
        if self.later_steps_live >= self.bounds.item_bound {
            return Err(format!(
                "Checkpoint `later_steps` entries above resume step {target_step} exceed the inspection bound of {} items; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                self.bounds.item_bound
            ));
        }
        self.later_steps_live += 1;
        Ok(())
    }

    fn release_later_step(&mut self) {
        self.later_steps_live = self.later_steps_live.saturating_sub(1);
    }

    fn try_insert_completed(&mut self, target_step: u64) -> Result<(), String> {
        if self.completed_inserted >= self.bounds.item_bound {
            return Err(format!(
                "Checkpoint `completed` anchor entries while inspecting resume step {target_step} exceed the inspection bound of {} items; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                self.bounds.item_bound
            ));
        }
        self.completed_inserted += 1;
        Ok(())
    }

    fn try_reserve_payload(&mut self, target_step: u64, extra_bytes: usize) -> Result<(), String> {
        let next = self.retained_payload_bytes.saturating_add(extra_bytes);
        if next > self.bounds.payload_byte_bound {
            return Err(format!(
                "Retained checkpoint payload bytes at resume step {target_step} exceed the inspection bound of {} bytes; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                self.bounds.payload_byte_bound
            ));
        }
        self.retained_payload_bytes = next;
        Ok(())
    }

    fn release_payload(&mut self, bytes: usize) {
        self.retained_payload_bytes = self.retained_payload_bytes.saturating_sub(bytes);
    }
}

/// Error returned by the inspection-only resume anchor read.
#[derive(Debug)]
pub(crate) enum InspectAnchorError {
    /// Same authorization refusal `read_resume_anchors` returns.
    Refused(AnchorReadRefusal),
    /// Bag exceeded an inspection bound ([`INSPECT_ITEM_BOUND`] or
    /// [`INSPECT_PAYLOAD_BYTE_BOUND`]) while inspecting anchors; callers
    /// report mid-run resume as `unknown`.
    BoundExceeded(String),
}

impl From<AnchorReadRefusal> for InspectAnchorError {
    fn from(r: AnchorReadRefusal) -> Self {
        Self::Refused(r)
    }
}

/// Inspection-only resume anchor read: enforces every resume authorization
/// check of [`read_resume_anchors`] while deciding from each record's header
/// whether it belongs to `target_step` (`first_recorded_step - 1`) before
/// copying or buffering any payload, and bounding every retained collection
/// (`open`, `later_steps`, `completed`, `facts`, and total retained payload
/// bytes) across all rank assemblers by [`INSPECT_ITEM_BOUND`] and
/// [`INSPECT_PAYLOAD_BYTE_BOUND`].
pub(crate) fn read_resume_anchors_for_step(
    reader: &BagReader,
    target_step: u64,
) -> Result<BagAnchors, InspectAnchorError> {
    read_resume_anchors_for_step_with_bounds(reader, target_step, InspectAnchorBounds::PRODUCTION)
        .map(|(anchors, _)| anchors)
}

#[cfg(test)]
fn read_resume_anchors_for_step_with_stats(
    reader: &BagReader,
    target_step: u64,
) -> Result<(BagAnchors, usize), InspectAnchorError> {
    read_resume_anchors_for_step_with_bounds(reader, target_step, InspectAnchorBounds::PRODUCTION)
}

fn read_resume_anchors_for_step_with_bounds(
    reader: &BagReader,
    target_step: u64,
    bounds: InspectAnchorBounds,
) -> Result<(BagAnchors, usize), InspectAnchorError> {
    let Some(coverage) = read_state_coverage(reader) else {
        return Ok((BagAnchors::default(), 0));
    };
    let streams = coverage.rings_declared.max(coverage.ring_ranks.len());
    let ambiguous = || AnchorReadRefusal::MultiRingAmbiguous {
        rings: streams,
        state_record_format: coverage.state_record_format_version,
        ranks_missing: coverage.ranks_missing.clone(),
        from_a_capture: is_flashback_capture(reader),
    };
    if streams > 1 {
        return Err(ambiguous().into());
    }
    let table = index_table(&coverage).ok_or_else(ambiguous)?;
    let known = cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION;
    match coverage.state_record_format_version {
        Some(v) if v == known => {}
        Some(v) if v > known => {
            return Err(AnchorReadRefusal::StateRecordFormatTooNew { carried: v, known }.into());
        }
        carried => {
            return Err(AnchorReadRefusal::StateRecordFormatTooOld { carried, known }.into());
        }
    }
    if let Some(captures) = mixed_capture_identities(reader) {
        return Err(AnchorReadRefusal::MixedCaptureIdentity { captures }.into());
    }
    if !table.is_empty() {
        check_trace_owners(reader, &table, !coverage.ring_ranks.is_empty())?;
    }

    let mut out = BagAnchors {
        node_ranks: table
            .iter()
            .map(|(&(rank, _), id)| (id.clone(), rank))
            .collect(),
        coverage_present: true,
        ..BagAnchors::default()
    };
    let mut assemblers = BTreeMap::new();
    for &rank in coverage.ring_ranks.values() {
        assemblers.insert(
            rank,
            TargetStepAssembler::new(target_step, coverage.attached_mid_run),
        );
    }
    if assemblers.is_empty() {
        assemblers.insert(
            0,
            TargetStepAssembler::new(target_step, coverage.attached_mid_run),
        );
    }

    let messages = match reader.recover_messages_on_topic(STATE_TOPIC) {
        Ok(messages) => messages,
        Err(e) => {
            tracing::warn!(
                error = %e,
                "replay: could not walk this bag's messages to collect its checkpoint anchors"
            );
            return Ok((out, 0));
        }
    };

    let resolve = |rank, node_idx: u32, out: &mut BagAnchors| -> Option<String> {
        match table.get(&(rank, node_idx)) {
            Some(id) => Some(id.clone()),
            None => {
                out.unattributable_records += 1;
                None
            }
        }
    };

    let mut peak_open = 0usize;
    let mut budget = InspectAnchorBudget::new(bounds);
    for message in messages {
        let message = match message {
            Ok(m) => m,
            Err(e) => {
                tracing::warn!(
                    error = %e,
                    "replay: this bag's message stream is torn while reading checkpoint anchors"
                );
                break;
            }
        };
        use cerulion_core::state_ring::{StateRecordHeader, STATE_RECORD_HEADER_SIZE};
        let Some(header_bytes) = message.data.first_chunk::<STATE_RECORD_HEADER_SIZE>() else {
            out.malformed_records += 1;
            continue;
        };
        let header = StateRecordHeader::from_bytes(header_bytes);
        let rank = header.rank;
        let Some(assembler) = assemblers.get_mut(&rank) else {
            out.unattributable_records += 1;
            continue;
        };
        let attributable = table.contains_key(&(rank, header.node_idx));
        let event = match assembler.feed(&message.data, attributable, &mut budget) {
            Ok(ev) => ev,
            Err(msg) => return Err(InspectAnchorError::BoundExceeded(msg)),
        };
        let open_now = budget.open_live;
        if open_now > peak_open {
            peak_open = open_now;
        }
        let Some(event) = event else {
            continue;
        };
        match event {
            StateAnchorEvent::Complete {
                run_id,
                step,
                node_idx,
                bytes,
                ..
            } => {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    budget.release_payload(bytes.len());
                    continue;
                };
                if out.facts.len() >= bounds.item_bound {
                    return Err(InspectAnchorError::BoundExceeded(format!(
                        "Checkpoint anchor records at resume step {target_step} exceed the inspection bound of {} items; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                        bounds.item_bound
                    )));
                }
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node: node.clone(),
                    outcome: AnchorOutcome::Complete,
                });
                if let Some(old) = out
                    .blobs
                    .entry((run_id, step))
                    .or_default()
                    .insert(node, bytes)
                {
                    budget.release_payload(old.len());
                }
            }
            StateAnchorEvent::Torn {
                run_id,
                step,
                node_idx,
                ..
            } => {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    continue;
                };
                if out.facts.len() >= bounds.item_bound {
                    return Err(InspectAnchorError::BoundExceeded(format!(
                        "Checkpoint anchor records at resume step {target_step} exceed the inspection bound of {} items; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                        bounds.item_bound
                    )));
                }
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node,
                    outcome: AnchorOutcome::Torn,
                });
            }
            StateAnchorEvent::SkipAfterComplete {
                run_id,
                step,
                node_idx,
                cause,
                ..
            } => {
                let node = resolve(rank, node_idx, &mut out).unwrap_or_default();
                tracing::warn!(
                    run_id,
                    step,
                    node = %node,
                    cause = ?cause,
                    "replay: complete anchor and post-mortem skip both present at target step"
                );
            }
            StateAnchorEvent::Skipped {
                run_id,
                step,
                node_idx,
                cause,
                ..
            } => {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    continue;
                };
                if out.facts.len() >= bounds.item_bound {
                    return Err(InspectAnchorError::BoundExceeded(format!(
                        "Checkpoint anchor records at resume step {target_step} exceed the inspection bound of {} items; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                        bounds.item_bound
                    )));
                }
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node,
                    outcome: AnchorOutcome::Skipped(cause),
                });
            }
            StateAnchorEvent::Malformed { reason } => {
                out.malformed_records += 1;
                tracing::debug!(
                    reason = %reason,
                    "replay: a state record could not be keyed; it contributes to no anchor"
                );
            }
        }
    }

    for (rank, mut assembler) in assemblers {
        for event in assembler.finish() {
            if let StateAnchorEvent::Torn {
                run_id,
                step,
                node_idx,
                ..
            } = event
            {
                let Some(node) = resolve(rank, node_idx, &mut out) else {
                    continue;
                };
                if out.facts.len() >= bounds.item_bound {
                    return Err(InspectAnchorError::BoundExceeded(format!(
                        "Checkpoint anchor records at resume step {target_step} exceed the inspection bound of {} items; run `cerulion bag play --resim all` to evaluate mid-run resume.",
                        bounds.item_bound
                    )));
                }
                out.facts.push(AnchorFact {
                    run_id,
                    step,
                    node,
                    outcome: AnchorOutcome::Torn,
                });
            }
        }
        out.head_records_discarded += assembler.discarded();
    }

    Ok((out, peak_open))
}

#[derive(Debug)]
enum LaterStepState {
    Open { next_part: u32 },
    Voided,
}

enum TargetAnchorState {
    Open { next_part: u32, buf: Vec<u8> },
    Voided,
}

impl TargetAnchorState {
    fn payload_len(&self) -> usize {
        match self {
            Self::Open { buf, .. } => buf.len(),
            Self::Voided => 0,
        }
    }
}

/// Target-step state assembler for inspection: enforces the exact head gate
/// (`armed`) and completion precedence (`SkipAfterComplete`) of
/// [`StateAssembler`] without copying or buffering payloads for non-target
/// steps or unattributable nodes, and bounds open anchors at `target_step` by
/// [`INSPECT_ITEM_BOUND`].
struct TargetStepAssembler {
    target_step: u64,
    armed: bool,
    discarded: u64,
    open: BTreeMap<(u64, u32), TargetAnchorState>,
    completed: BTreeMap<(u64, u32), u64>,
    /// Part sequence of each anchor above `target_step`, keyed like
    /// `StateAssembler::open` by `(run_id, step, node_idx)`. No payloads.
    later_steps: BTreeMap<(u64, u64, u32), LaterStepState>,
}

impl TargetStepAssembler {
    fn new(target_step: u64, armed: bool) -> Self {
        Self {
            target_step,
            armed,
            discarded: 0,
            open: BTreeMap::new(),
            completed: BTreeMap::new(),
            later_steps: BTreeMap::new(),
        }
    }

    fn discarded(&self) -> u64 {
        self.discarded
    }

    fn note_completed(
        &mut self,
        run_id: u64,
        step: u64,
        node_idx: u32,
        budget: &mut InspectAnchorBudget,
    ) -> Result<(), String> {
        if let Some(slot) = self.completed.get_mut(&(run_id, node_idx)) {
            *slot = (*slot).max(step);
            return Ok(());
        }
        budget.try_insert_completed(self.target_step)?;
        self.completed.insert((run_id, node_idx), step);
        Ok(())
    }

    /// Mirror `StateAssembler::feed` for a record above `target_step`, keeping
    /// only its part sequence, and note the anchor when it completes.
    fn track_later_step(
        &mut self,
        header: &cerulion_core::state_ring::StateRecordHeader,
        node_key: (u64, u32),
        budget: &mut InspectAnchorBudget,
    ) -> Result<(), String> {
        use cerulion_core::state_ring::{
            RECORD_KIND_FINAL_V2, RECORD_KIND_SKIP_V2, STATE_RECORD_PAYLOAD,
        };
        let key = (header.run_id, header.step, header.node_idx);
        if header.kind == RECORD_KIND_SKIP_V2 {
            if self.later_steps.remove(&key).is_some() {
                budget.release_later_step();
            }
            return Ok(());
        }
        let is_final = header.kind == RECORD_KIND_FINAL_V2;
        let full_chunk = header.len as usize == STATE_RECORD_PAYLOAD;
        match self.later_steps.get(&key) {
            None => {
                if header.part != 0 || (!is_final && !full_chunk) {
                    if !is_final {
                        budget.try_insert_later_step(self.target_step)?;
                        self.later_steps.insert(key, LaterStepState::Voided);
                    }
                } else if is_final {
                    self.note_completed(header.run_id, header.step, node_key.1, budget)?;
                } else {
                    budget.try_insert_later_step(self.target_step)?;
                    self.later_steps
                        .insert(key, LaterStepState::Open { next_part: 1 });
                }
            }
            Some(LaterStepState::Voided) => {
                if is_final && self.later_steps.remove(&key).is_some() {
                    budget.release_later_step();
                }
            }
            Some(&LaterStepState::Open { next_part }) => {
                if header.part != next_part {
                    if is_final {
                        if self.later_steps.remove(&key).is_some() {
                            budget.release_later_step();
                        }
                    } else {
                        self.later_steps.insert(key, LaterStepState::Voided);
                    }
                } else if !is_final && !full_chunk {
                    self.later_steps.insert(key, LaterStepState::Voided);
                } else if is_final {
                    if self.later_steps.remove(&key).is_some() {
                        budget.release_later_step();
                    }
                    self.note_completed(header.run_id, header.step, node_key.1, budget)?;
                } else {
                    self.later_steps.insert(
                        key,
                        LaterStepState::Open {
                            next_part: next_part + 1,
                        },
                    );
                }
            }
        }
        Ok(())
    }

    fn feed(
        &mut self,
        record: &[u8],
        attributable: bool,
        budget: &mut InspectAnchorBudget,
    ) -> Result<Option<StateAnchorEvent>, String> {
        use cerulion_core::state_ring::{
            StateRecordHeader, TornCause, RECORD_KIND_FINAL_V2, RECORD_KIND_SKIP_V2,
            STATE_RECORD_HEADER_SIZE, STATE_RECORD_PAYLOAD, STATE_RECORD_SIZE,
        };
        if record.len() < STATE_RECORD_SIZE as usize {
            return Ok(Some(StateAnchorEvent::Malformed {
                reason: format!(
                    "record is {} bytes, short of the {STATE_RECORD_SIZE}-byte record size",
                    record.len()
                ),
            }));
        }
        let mut hb = [0u8; STATE_RECORD_HEADER_SIZE];
        hb.copy_from_slice(&record[..STATE_RECORD_HEADER_SIZE]);
        let header = StateRecordHeader::from_bytes(&hb);
        if let Err(reason) = header.validate() {
            return Ok(Some(StateAnchorEvent::Malformed { reason }));
        }
        // Head gate: identical to `StateAssembler` across all steps.
        if self.armed {
            if header.part != 0 {
                self.discarded += 1;
                return Ok(None);
            }
            self.armed = false;
        }
        let payload =
            &record[STATE_RECORD_HEADER_SIZE..STATE_RECORD_HEADER_SIZE + header.len as usize];
        let key = (header.run_id, header.node_idx);

        // Non-target steps: never copy or buffer payloads and never grow `open`.
        // Their records still drive completion precedence exactly as in
        // `StateAssembler`: only a step above `target_step` can make the newest
        // completed step differ from `target_step`, so track each such anchor's
        // part sequence (without its payload) and note it when it completes.
        if header.step != self.target_step {
            if header.step > self.target_step {
                self.track_later_step(&header, key, budget)?;
            }
            return Ok(None);
        }

        if header.kind == RECORD_KIND_SKIP_V2 {
            if let Some(prev) = self.open.remove(&key) {
                budget.release_open(prev.payload_len());
            }
            let (cause, detail) = if payload.len() < 4 {
                (
                    cerulion_core::state_ring::SkipCause::Unrecognized(0),
                    String::new(),
                )
            } else {
                let raw = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                (
                    cerulion_core::state_ring::SkipCause::from_wire(raw),
                    String::from_utf8_lossy(&payload[4..]).into_owned(),
                )
            };
            if self.completed.get(&key) == Some(&header.step) {
                return Ok(Some(StateAnchorEvent::SkipAfterComplete {
                    run_id: header.run_id,
                    step: header.step,
                    node_idx: header.node_idx,
                    cause,
                    detail,
                }));
            }
            return Ok(Some(StateAnchorEvent::Skipped {
                run_id: header.run_id,
                step: header.step,
                node_idx: header.node_idx,
                cause,
                detail,
            }));
        }

        let is_final = header.kind == RECORD_KIND_FINAL_V2;
        match self.open.get_mut(&key) {
            None => {
                if header.part != 0 {
                    if !is_final && attributable {
                        budget.try_insert_open(self.target_step)?;
                        self.open.insert(key, TargetAnchorState::Voided);
                    }
                    return Ok(Some(StateAnchorEvent::Torn {
                        run_id: header.run_id,
                        step: header.step,
                        node_idx: header.node_idx,
                        cause: TornCause::PartOutOfOrder {
                            expected: 0,
                            got: header.part,
                        },
                    }));
                }
                if !is_final && header.len as usize != STATE_RECORD_PAYLOAD {
                    if attributable {
                        budget.try_insert_open(self.target_step)?;
                        self.open.insert(key, TargetAnchorState::Voided);
                    }
                    return Ok(Some(StateAnchorEvent::Torn {
                        run_id: header.run_id,
                        step: header.step,
                        node_idx: header.node_idx,
                        cause: TornCause::ShortChunk {
                            part: header.part,
                            len: header.len,
                        },
                    }));
                }
                if is_final {
                    if attributable {
                        budget.try_reserve_payload(self.target_step, payload.len())?;
                    }
                    self.note_completed(header.run_id, header.step, header.node_idx, budget)?;
                    return Ok(Some(StateAnchorEvent::Complete {
                        run_id: header.run_id,
                        step: header.step,
                        node_idx: header.node_idx,
                        parts: 1,
                        bytes: if attributable {
                            payload.to_vec()
                        } else {
                            Vec::new()
                        },
                    }));
                }
                budget.try_insert_open(self.target_step)?;
                if attributable {
                    budget.try_reserve_payload(self.target_step, payload.len())?;
                }
                self.open.insert(
                    key,
                    TargetAnchorState::Open {
                        next_part: 1,
                        buf: if attributable {
                            payload.to_vec()
                        } else {
                            Vec::new()
                        },
                    },
                );
                Ok(None)
            }
            Some(TargetAnchorState::Voided) => {
                if is_final {
                    if let Some(prev) = self.open.remove(&key) {
                        budget.release_open(prev.payload_len());
                    }
                }
                Ok(None)
            }
            Some(TargetAnchorState::Open { next_part, buf }) => {
                if header.part != *next_part {
                    let cause = TornCause::PartOutOfOrder {
                        expected: *next_part,
                        got: header.part,
                    };
                    if is_final {
                        if let Some(prev) = self.open.remove(&key) {
                            budget.release_open(prev.payload_len());
                        }
                    } else {
                        let old_len = buf.len();
                        budget.release_payload(old_len);
                        self.open.insert(key, TargetAnchorState::Voided);
                    }
                    return Ok(Some(StateAnchorEvent::Torn {
                        run_id: header.run_id,
                        step: header.step,
                        node_idx: header.node_idx,
                        cause,
                    }));
                }
                if !is_final && header.len as usize != STATE_RECORD_PAYLOAD {
                    let cause = TornCause::ShortChunk {
                        part: header.part,
                        len: header.len,
                    };
                    let old_len = buf.len();
                    budget.release_payload(old_len);
                    self.open.insert(key, TargetAnchorState::Voided);
                    return Ok(Some(StateAnchorEvent::Torn {
                        run_id: header.run_id,
                        step: header.step,
                        node_idx: header.node_idx,
                        cause,
                    }));
                }
                if attributable {
                    budget.try_reserve_payload(self.target_step, payload.len())?;
                    buf.extend_from_slice(payload);
                }
                if is_final {
                    let parts = *next_part + 1;
                    self.note_completed(header.run_id, header.step, header.node_idx, budget)?;
                    let bytes = match self.open.remove(&key) {
                        Some(TargetAnchorState::Open { buf, .. }) => buf,
                        _ => Vec::new(),
                    };
                    budget.open_live = budget.open_live.saturating_sub(1);
                    return Ok(Some(StateAnchorEvent::Complete {
                        run_id: header.run_id,
                        step: header.step,
                        node_idx: header.node_idx,
                        parts,
                        bytes,
                    }));
                }
                *next_part += 1;
                Ok(None)
            }
        }
    }

    fn finish(&mut self) -> Vec<StateAnchorEvent> {
        let mut out = Vec::new();
        for ((run_id, node_idx), state) in std::mem::take(&mut self.open) {
            if let TargetAnchorState::Open { next_part, .. } = state {
                out.push(StateAnchorEvent::Torn {
                    run_id,
                    step: self.target_step,
                    node_idx,
                    cause: cerulion_core::state_ring::TornCause::Truncated {
                        parts_seen: next_part,
                    },
                });
            }
        }
        out
    }
}

/// Pick the one run whose anchor at `step` a resume may use.
///
/// Zero runs is NOT an error here: it means the bag has no anchor at that step
/// at all, and `plan_restore` says so per node (naming which are missing) —
/// which is a far better message than one this function could write.
pub fn resolve_run_at(anchors: &BagAnchors, step: u64) -> Result<Option<u64>, AnchorReadRefusal> {
    let runs = anchors.runs_at_step(step);
    match runs.len() {
        0 => Ok(None),
        1 => Ok(Some(runs[0])),
        _ => Err(AnchorReadRefusal::AmbiguousRun { step, runs }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerulion_bagd::{StateCoverage, StateNodeCoverage};

    fn node_cov(ring: &str, idx: Option<u32>) -> StateNodeCoverage {
        StateNodeCoverage {
            ring: ring.to_string(),
            node_idx: idx,
            anchors_complete: 1,
            ..StateNodeCoverage::default()
        }
    }

    fn coverage(nodes: &[(&str, Option<u32>)], rings: usize) -> StateCoverage {
        StateCoverage {
            version: cerulion_bagd::STATE_COVERAGE_VERSION,
            attached_mid_run: false,
            armed: None,
            rings_declared: rings,
            ring_ranks: Default::default(),
            state_record_format_version: Some(
                cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION,
            ),
            ranks_discovered: Vec::new(),
            ranks_missing: Vec::new(),
            rings_unavailable: Default::default(),
            records: 0,
            head_records_discarded: 0,
            malformed_records: 0,
            foreign_run_records: 0,
            nodes: nodes
                .iter()
                .map(|(id, idx)| (id.to_string(), node_cov("r0", *idx)))
                .collect(),
            unattributed_indices: Default::default(),
        }
    }

    #[test]
    fn the_index_table_carries_only_nodes_whose_index_the_manifest_states() {
        // A writer that predates the field left `node_idx` absent. That node is NOT
        // given index 0 by default — a fabricated index would attribute some
        // other node's anchor to it, which is the one outcome worse than
        // reporting no anchor at all.
        let cov = coverage(&[("alpha", Some(0)), ("beta", None), ("gamma", Some(2))], 1);
        let table = index_table(&cov).unwrap();
        assert_eq!(table.get(&(0, 0)).map(String::as_str), Some("alpha"));
        assert_eq!(table.get(&(0, 2)).map(String::as_str), Some("gamma"));
        assert_eq!(
            table.len(),
            2,
            "beta has no index, so it has no entry: {table:?}"
        );
    }

    #[test]
    fn a_multi_ring_manifest_needs_a_rank_join_only_for_indexed_state() {
        let empty = serde_json::to_string(&coverage(&[], 2)).unwrap();
        let inspected = craft_and_read(&empty, &[]).unwrap();
        assert!(inspected.coverage_present && inspected.facts.is_empty());

        let manifest = serde_json::to_string(&coverage(&[("alpha", Some(0))], 2)).unwrap();
        let refusal = craft_and_read(&manifest, &[this_format_record(0)])
            .expect_err("there is no ring to rank mapping");
        let text = refusal.to_string();
        assert!(text.contains("2 state rings"), "{text}");
        assert!(text.contains("--single-process"), "names the fix: {text}");

        // And the sentence says what is ACTUALLY true, which is the half that
        // went stale under this stack. The rank clause is a property of the
        // FORMAT and is stated as one, so it holds for every bag that reads
        // this sentence: from state record format version 1 the records carry
        // their producer's rank and the manifest carries the ring to rank
        // join. The remedy the sentence used to name, re-record once the
        // records carry their rank, is a LOOP: the operator re-records, the
        // records carry their rank exactly as they already did, and the same
        // refusal fires.
        assert!(
            text.contains(
                "From state record format version 1 a state record carries its producer's rank"
            ),
            "the clause is about the FORMAT, not about this bag: {text}"
        );
        assert!(
            text.contains("the coverage manifest carries the ring to rank join"),
            "and it names the other half of the format's own claim: {text}"
        );
        assert!(
            !text.contains("no rank"),
            "and never claims the opposite of it: {text}"
        );
        assert!(
            !text.contains("re-record"),
            "and never sends an operator round a loop that ends at this same \
             refusal: {text}"
        );
        assert!(
            text.contains("replay a recording of a single rank"),
            "the remedy is the one that actually clears the refusal: {text}"
        );

        // THE BRANCH, which is the half a format-level clause alone does not
        // buy. The ring gate is asked BEFORE the format gate, so a two-ring bag
        // whose manifest names no state record format reads this same
        // sentence, and that bag is a recording from before rank existed. It
        // gets the property of the format, which is true whoever reads it, and
        // NO claim that its own records carry a rank.
        let pre_rank = AnchorReadRefusal::MultiRingAmbiguous {
            rings: 2,
            state_record_format: None,
            ranks_missing: Vec::new(),
            from_a_capture: false,
        }
        .to_string();
        assert!(
            pre_rank.contains(
                "From state record format version 1 a state record carries its producer's rank"
            ),
            "the format's property holds for every bag: {pre_rank}"
        );
        assert!(
            pre_rank.contains("names no state record format at all"),
            "and the bag clause says what THIS bag proves: {pre_rank}"
        );
        assert!(
            !pre_rank.contains("manifest names state record format version"),
            "a pre-rank recording is never told its manifest names a format it \
             does not name: {pre_rank}"
        );

        // And the bag that DOES name one is told which, so the branch is a
        // branch rather than one arm wearing two.
        let named = AnchorReadRefusal::MultiRingAmbiguous {
            rings: 2,
            state_record_format: Some(1),
            ranks_missing: Vec::new(),
            from_a_capture: false,
        }
        .to_string();
        assert!(
            named.contains("manifest names state record format version 1"),
            "the bag clause names the version the manifest carries: {named}"
        );
        assert!(
            !named.contains("names no state record format at all"),
            "and not the other arm: {named}"
        );
    }

    /// The refusal answers the WARN that sent the operator to it.
    ///
    /// A rank hole on a run of three or more ranks IS a multi-ring recording:
    /// the gap publishes nothing and every rank above it publishes a ring. The
    /// operator was told a RANK published none and then met a refusal about
    /// RINGS, and with no clause joining the two those read as separate faults.
    ///
    /// Two legs, because the clause is worth nothing without the shape it must
    /// stay silent on: a hole names its rank, and a multi-ring recording with
    /// no hole renders the sentence it always did.
    #[test]
    fn the_ambiguity_refusal_names_the_rank_that_published_no_ring() {
        let mut holed = coverage(&[("alpha", Some(0))], 2);
        holed.ranks_discovered = vec![0, 2];
        holed.ranks_missing = vec![1];
        let named = AnchorReadRefusal::MultiRingAmbiguous {
            rings: holed.rings_declared,
            state_record_format: holed.state_record_format_version,
            ranks_missing: holed.ranks_missing.clone(),
            from_a_capture: false,
        }
        .to_string();
        assert!(named.contains("2 state rings"), "{named}");
        assert!(
            named.contains("rank 1 published none"),
            "the rank the operator was warned about is in the refusal: {named}"
        );
        assert!(!named.contains("ranks 1"), "one rank is singular: {named}");

        // THE CONTROL: two rings and no hole. The clause renders nothing, so
        // this arm fails on a change that made the rank text unconditional.
        let plain = AnchorReadRefusal::MultiRingAmbiguous {
            rings: 2,
            state_record_format: Some(1),
            ranks_missing: Vec::new(),
            // A RECORDING: this is the no hole control, and it only controls
            // anything if the manifest under it really could have named one.
            from_a_capture: false,
        }
        .to_string();
        assert!(
            !plain.contains("published none"),
            "no hole, no clause: {plain}"
        );
        assert!(
            plain.contains(
                "drained 2 state rings. From state record format version 1 a state record"
            ),
            "with no hole the ring count runs straight into the format clause, with no \
             empty parenthesis between them: {plain}"
        );

        // TWO holes read as a list, and plural.
        let two = AnchorReadRefusal::MultiRingAmbiguous {
            rings: 2,
            state_record_format: Some(1),
            ranks_missing: vec![1, 3],
            from_a_capture: false,
        }
        .to_string();
        assert!(two.contains("ranks 1, 3 published none"), "{two}");
    }

    /// A CAPTURE's manifest walked no rank space, so the refusal says so
    /// rather than rendering the silence that reads as "no hole".
    ///
    /// This is the half the rank clause was missing. `bag info` on a capture of
    /// a holed run prints a stored `resimmable_reason` naming the rank, because
    /// that sentence is built from the recorder's own sweep. A resim of the
    /// same bag reads `state_coverage.json`, which
    /// `StateCoverage::for_capture` writes with an EMPTY `ranks_missing` by
    /// design, so it has no rank to name. Two sentences about one recording
    /// then disagreed about whether a rank published nothing, with neither
    /// saying which of them had looked.
    #[test]
    fn a_manifest_that_walked_no_rank_space_says_so_and_names_the_authority() {
        // A capture's manifest, built through the production constructor
        // rather than by hand, so the empty roster under test is the one a
        // capture really carries.
        let capture = StateCoverage::for_capture(
            None,
            2,
            Default::default(),
            0,
            Default::default(),
            Default::default(),
        );
        assert!(
            capture.ranks_missing.is_empty() && capture.ranks_discovered.is_empty(),
            "PRECONDITION: a capture witnesses no rank space, which is the whole case: \
             {capture:?}"
        );
        let text = AnchorReadRefusal::MultiRingAmbiguous {
            rings: capture.rings_declared,
            state_record_format: capture.state_record_format_version,
            ranks_missing: capture.ranks_missing.clone(),
            from_a_capture: true,
        }
        .to_string();
        assert!(text.contains("2 state rings"), "{text}");
        assert!(
            text.contains("walks no rank space"),
            "the refusal states that it could not look: {text}"
        );
        assert!(
            text.contains("resimmable_reason"),
            "and names the sentence that is the authority for a capture: {text}"
        );
        assert!(
            !text.contains("published none, which is the hole"),
            "it must not invent a hole it never witnessed: {text}"
        );

        // THE CONTROL, and the arm fails without it: a RECORDING keeps the
        // sentence it always had, with no note about a rank space its own
        // manifest really could have spoken for.
        let recording = AnchorReadRefusal::MultiRingAmbiguous {
            rings: 2,
            state_record_format: Some(1),
            ranks_missing: Vec::new(),
            from_a_capture: false,
        }
        .to_string();
        assert!(
            !recording.contains("walks no rank space"),
            "a manifest that could have named a hole says nothing about not \
             having looked: {recording}"
        );
    }

    /// The clause names an authority a reader can actually reach, and NOT a
    /// command that does not print it.
    ///
    /// The sentence shipped one round ago ended "which `cerulion bag info`
    /// prints". It does not. `bag info`'s flashback block is
    /// `render_flashback_section` over `FlashbackManifest`, which decodes the
    /// capture's seq, pin, spans, frames and topic counts, and carries neither
    /// `resimmable` nor `resimmable_reason` at all, so an operator who followed
    /// the refusal met a block the sentence is not in. A refusal that sends a
    /// reader to a dead end is the same class of untrue operator text this
    /// clause was written to retire.
    ///
    /// So the clause names the FIELD IN THE FILE, in the words this tool
    /// already uses for it: `flashback_cmd`'s own not-resimmable line prints
    /// "see `anchor.resimmable_reason` in its __cerulion/flashback.json", and
    /// two pointers to one field must not say two different things.
    #[test]
    fn the_capture_clause_names_an_authority_that_is_really_there() {
        let clause = cerulion_core::flashback::resim::CAPTURE_RANK_ROSTER_CLAUSE;
        assert!(
            clause.contains("anchor.resimmable_reason"),
            "the field, by the name the manifest gives it: {clause}"
        );
        assert!(
            clause.contains(FLASHBACK_MANIFEST_ATTACHMENT),
            "and the file, by the name THIS module opens it under, so the pointer cannot \
             drift from the attachment it means: {clause}"
        );

        // THE ANTI-CLAIM, with its own precondition: `bag info` must not be
        // named, and the reason is that its flashback block does not carry the
        // sentence. Both halves are asserted, because the first alone would
        // pass against a clause that named some other command that does not
        // print it either.
        let block =
            crate::bag_cmd::render_flashback_section(&crate::bag_cmd::FlashbackReading::Present(
                Box::new(cerulion_bagd::FlashbackManifest {
                    seq: Some(7),
                    frames: Some(12),
                    span_ms: Some(4_000),
                    achieved_span_ms: Some(1_000),
                    ..Default::default()
                }),
            ));
        assert!(
            block.contains("flashback capture #7"),
            "PRECONDITION: the block really did render, or the absence below is the \
             absence of a report rather than of a field: {block}"
        );
        assert!(
            !block.contains("resimmable"),
            "the `bag info` flashback block prints no resim verdict and no reason: {block}"
        );
        assert!(
            !clause.contains("bag info"),
            "so the clause must not send an operator there: {clause}"
        );
    }

    /// A CAPTURE's refusal calls the bag it read a capture.
    ///
    /// The sentence opened "this recording drained N state rings" whatever it
    /// had read, and the capture clause is interpolated immediately after the
    /// ring count, so a capture's refusal called one bag a recording and a
    /// CAPTURE inside a single sentence. The commit that added the clause was
    /// about two sentences disagreeing over one recording, and it produced one
    /// sentence disagreeing with itself about what kind of bag it had read.
    ///
    /// The stored sentence is the other half of the pair and it opens "this
    /// capture", so the two openings are asserted EQUAL here rather than each
    /// against its own literal: what an operator meets is both, about one bag.
    #[test]
    fn a_captures_refusal_calls_the_bag_it_read_a_capture() {
        let refusal = AnchorReadRefusal::MultiRingAmbiguous {
            rings: 2,
            state_record_format: Some(1),
            ranks_missing: Vec::new(),
            from_a_capture: true,
        }
        .to_string();
        assert!(
            refusal.starts_with("this capture drained 2 state rings"),
            "a capture is called a capture: {refusal}"
        );
        assert!(
            !refusal.contains("this recording"),
            "and never a recording in the same breath: {refusal}"
        );
        // And the REMEDY is the capture's own. The absence assertion above
        // passes on a sentence that calls the bag a capture twice and then
        // prescribes a recording, because "replay a recording of a single rank"
        // never contains the words "this recording", so the remedy is pinned
        // positively here and the recording's remedy is pinned in the control.
        assert!(
            refusal.contains(cerulion_core::flashback::resim::MULTI_RING_ADVICE),
            "a capture is told what actually works: {refusal}"
        );
        assert!(
            refusal.contains("record it from its first step with `cerulion graph run --record`"),
            "advice that re-executes the run from its first step: {refusal}"
        );
        assert!(
            !refusal.contains("to get a resimmable bag"),
            "and never the old advice to capture a single-process run, which yields a capture \
             with no scheduler trace: {refusal}"
        );
        assert!(
            !refusal.contains("replay a recording of a single rank"),
            "and never the recording remedy: {refusal}"
        );
        // And the CLAUSE in the middle says "a bag", not "a recording": it is
        // one sentence about one bag, and the noun that is right for both shapes
        // is the general one. Pinned for the capture here and for the recording
        // in the control, so a re-noun of either slot cannot quietly take this
        // clause with it.
        assert!(
            refusal.contains("so a bag of that format does say which ring each record came from"),
            "the format's own clause names a bag, not a recording: {refusal}"
        );

        // THE PARITY, which is the point: the stored reason for the same bag
        // opens with the same words, so the operator journey carries one noun,
        // and after the refusal's remedy was nouned they carry one remedy too.
        let stored = cerulion_core::flashback::resim::ResimGap::MultiRing {
            rings: 2,
            ranks_missing: Vec::new(),
            rank_space_walked: true,
        }
        .reason();
        let opening = "this capture drained 2 state rings";
        assert!(stored.starts_with(opening), "{stored}");
        assert!(
            stored.contains(cerulion_core::flashback::resim::MULTI_RING_ADVICE),
            "and the same remedy, so the journey carries one: {stored}"
        );

        // THE CONTROL: a RECORDING keeps its own noun and its own remedy, so
        // this is not a rename of one word everywhere.
        let recording = AnchorReadRefusal::MultiRingAmbiguous {
            rings: 2,
            state_record_format: Some(1),
            ranks_missing: Vec::new(),
            from_a_capture: false,
        }
        .to_string();
        assert!(
            recording.starts_with("this recording drained 2 state rings"),
            "{recording}"
        );
        assert!(
            recording.contains("replay a recording of a single rank"),
            "a recording keeps the remedy it always had: {recording}"
        );
        assert!(
            !recording.contains("to get a resimmable bag"),
            "and is not sent to make a capture: {recording}"
        );
        assert!(
            recording.contains("so a bag of that format does say which ring each record came from"),
            "and the clause reads the same for a recording: {recording}"
        );
    }

    /// A flashback manifest that will not READ still means a capture.
    ///
    /// The doc on `is_flashback_capture` promises presence only, so that a
    /// capture whose manifest is truncated is still a capture, and warns that
    /// treating a damaged one as a recording would put the confident answer
    /// back. The code accepted `Ok(Some(_))` alone, so an Err answered "this is
    /// a recording", which is the one answer that doc forbids.
    ///
    /// LATENT, and the arm says so rather than claiming a live refusal it
    /// cannot drive: the same read error makes `read_state_coverage` answer
    /// `None` one step earlier, so `read_bag_anchors` returns no anchors and
    /// never builds the refusal. This drives the function itself, which is
    /// where the promise is written.
    #[test]
    fn a_flashback_manifest_that_will_not_read_is_still_a_capture() {
        let dir = tempfile::tempdir().expect("tempdir");
        let good = dir.path().join("capture.mcap");
        write_bag_with_attachments(&good, true);
        let reader = BagReader::open(&good).expect("open the crafted capture");
        assert!(
            is_flashback_capture(&reader),
            "PRECONDITION: an intact capture reads as one"
        );

        // …and an ordinary recording does not, which is the answer the Err must
        // not be given.
        let recording = dir.path().join("recording.mcap");
        write_bag_with_attachments(&recording, false);
        let reader = BagReader::open(&recording).expect("open the crafted recording");
        assert!(
            !is_flashback_capture(&reader),
            "PRECONDITION: a bag with no manifest is a recording"
        );

        // THE DAMAGED BAG: the capture above with the OPCODE of its flashback
        // attachment record overwritten, so the summary still indexes the
        // attachment and reading it fails. That is the shape the doc describes
        // (a manifest that is there and cannot be read), and it is reached the
        // same way by a damaged summary or by any OTHER attachment that will
        // not read, because one walk reads them all.
        let damaged = dir.path().join("damaged.mcap");
        std::fs::write(&damaged, damage_attachment_record(&good)).expect("write the damaged bag");
        let reader = BagReader::open(&damaged).expect("a damaged attachment still opens");
        assert!(
            reader.attachment(FLASHBACK_MANIFEST_ATTACHMENT).is_err(),
            "PRECONDITION: the manifest really will not read, or this arm is the intact \
             one again"
        );
        assert!(
            is_flashback_capture(&reader),
            "a capture whose manifest cannot be read is still a capture"
        );
    }

    /// A bag carrying a coverage manifest, and the flashback one when asked.
    fn write_bag_with_attachments(path: &std::path::Path, with_flashback: bool) {
        let mut w =
            cerulion_bag::BagWriter::create(path, cerulion_bag::BagWriterConfig::default(), &[])
                .expect("create bag");
        w.write_attachment(
            STATE_COVERAGE_ATTACHMENT,
            "application/json",
            0,
            0,
            manifest_json(Some("1"), 2).as_bytes(),
        )
        .expect("write the manifest");
        if with_flashback {
            w.write_attachment(
                FLASHBACK_MANIFEST_ATTACHMENT,
                "application/json",
                0,
                0,
                flashback_json(&[(0, 7)]).as_bytes(),
            )
            .expect("write the flashback manifest");
        }
        w.finalize().expect("finalize");
    }

    /// The bag's bytes with the flashback attachment RECORD damaged, while the
    /// summary that INDEXES it is left intact.
    ///
    /// That pairing is the case the doc describes: the manifest is there, the
    /// index still names it, and reading it fails. An mcap record is
    /// `opcode(1) | length(8) | content`, and an attachment's content opens
    /// `log_time(8) | create_time(8) | name_len(4) | name`, so the opcode sits
    /// 29 bytes before the name and the name's own length is the 4 bytes
    /// immediately before it. Both are overwritten, so the record fails to be
    /// an attachment (wrong opcode) AND fails to parse as one (a name longer
    /// than the file), rather than resting on which of the two a reader checks
    /// first.
    ///
    /// The name's FIRST occurrence in the file is the record itself, because
    /// attachments are written before the summary that indexes them. The
    /// opcode is asserted rather than trusted, so a layout change reports
    /// itself here instead of quietly damaging some other byte.
    fn damage_attachment_record(path: &std::path::Path) -> Vec<u8> {
        let mut bytes = std::fs::read(path).expect("read the crafted bag");
        let needle = FLASHBACK_MANIFEST_ATTACHMENT.as_bytes();
        let at = bytes
            .windows(needle.len())
            .position(|w| w == needle)
            .expect("the attachment name is in the file");
        let opcode = at - 29;
        assert_eq!(
            bytes[opcode], 0x09,
            "PRECONDITION: the byte 29 before the name is the ATTACHMENT opcode, so this \
             damages the record rather than some unrelated byte"
        );
        assert_eq!(
            u32::from_le_bytes(bytes[at - 4..at].try_into().expect("four bytes")) as usize,
            needle.len(),
            "PRECONDITION: and the four before the name are its LENGTH"
        );
        bytes[opcode] = 0x0f;
        bytes[at - 4..at].copy_from_slice(&u32::MAX.to_le_bytes());
        bytes
    }

    #[test]
    fn one_run_at_the_step_resolves_and_two_refuse_naming_both() {
        let mut anchors = BagAnchors::default();
        anchors.facts.push(AnchorFact {
            run_id: 7,
            step: 41,
            node: "alpha".into(),
            outcome: AnchorOutcome::Complete,
        });
        assert_eq!(resolve_run_at(&anchors, 41), Ok(Some(7)));
        // A step the bag says nothing about is NOT an error here — the per-node
        // refusal `plan_restore` writes is the better message.
        assert_eq!(resolve_run_at(&anchors, 40), Ok(None));

        anchors.facts.push(AnchorFact {
            run_id: 9,
            step: 41,
            node: "alpha".into(),
            outcome: AnchorOutcome::Complete,
        });
        let err = resolve_run_at(&anchors, 41).expect_err("two runs at one step is ambiguous");
        let text = err.to_string();
        assert!(text.contains("anchors from 2 runs"), "{text}");
        // BOTH ids, so an operator can tell which recording is which.
        assert!(text.contains("0x0000000000000007"), "{text}");
        assert!(text.contains("0x0000000000000009"), "{text}");
    }

    #[test]
    fn runs_at_step_is_sorted_and_deduplicated() {
        // Sorted so a refusal names the same runs in the same order every run,
        // and deduplicated so one run with forty nodes is not "40 runs".
        let mut anchors = BagAnchors::default();
        for (run, node) in [(9u64, "a"), (7, "b"), (9, "c"), (7, "d")] {
            anchors.facts.push(AnchorFact {
                run_id: run,
                step: 3,
                node: node.into(),
                outcome: AnchorOutcome::Complete,
            });
        }
        assert_eq!(anchors.runs_at_step(3), vec![7, 9]);
    }

    #[test]
    fn blobs_at_serves_only_the_requested_run_and_step() {
        let mut anchors = BagAnchors::default();
        anchors
            .blobs
            .entry((7, 41))
            .or_default()
            .insert("alpha".into(), vec![1, 2, 3]);
        anchors
            .blobs
            .entry((7, 42))
            .or_default()
            .insert("alpha".into(), vec![9]);
        assert_eq!(
            anchors.blobs_at(7, 41).get("alpha").map(Vec::as_slice),
            Some(&[1u8, 2, 3][..])
        );
        assert!(anchors.blobs_at(8, 41).is_empty(), "a different run's step");
        assert!(anchors.blobs_at(7, 40).is_empty(), "a step with no anchor");
    }

    // =======================================================================
    // The BACKWARD gate: a bag recorded before this record format
    // =======================================================================

    /// Write a bag carrying `manifest` as its state-coverage attachment and
    /// `records` on the reserved state channel, and read it back.
    ///
    /// The records are written VERBATIM, which is what lets an arm hand this a
    /// stream in the PREVIOUS record layout: the writer's only rule for this
    /// channel is the 512-byte record size, which did not move.
    fn craft_and_read(
        manifest: &str,
        records: &[Vec<u8>],
    ) -> Result<BagAnchors, AnchorReadRefusal> {
        craft_with_workers(manifest, records, &[])
    }

    fn craft_with_workers(
        manifest: &str,
        records: &[Vec<u8>],
        workers: &[(u32, &[&str])],
    ) -> Result<BagAnchors, AnchorReadRefusal> {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("crafted.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                manifest.as_bytes(),
            )
            .expect("write the manifest");
            for (rank, nodes) in workers {
                let trace = serde_json::json!({"rank": rank, "node_ids": nodes});
                w.write_attachment(
                    &format!("__cerulion/trace_manifest_rank{rank}.json"),
                    "application/json",
                    0,
                    0,
                    &serde_json::to_vec(&trace).unwrap(),
                )
                .unwrap();
            }
            let state_id = w.state_channel_id();
            w.write_chunk(|c| {
                for (i, r) in records.iter().enumerate() {
                    c.write_message(state_id, i as u32, 1_000, 1_000, &[r])?;
                }
                Ok(())
            })
            .expect("write the records");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open the crafted bag");
        read_bag_anchors(&reader)
    }

    #[test]
    fn interleaved_workers_keep_their_own_node_zero() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_CHUNK_V2, RECORD_KIND_FINAL_V2,
            STATE_RECORD_FORMAT_VERSION,
        };
        let mut cov = coverage(&[("alpha", Some(0)), ("beta", Some(0))], 2);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0), ("r1".into(), 1)]);
        cov.nodes.get_mut("beta").unwrap().ring = "r1".into();
        let part = |rank, part, kind, byte| {
            let len = if part == 0 {
                cerulion_core::state_ring::STATE_RECORD_PAYLOAD
            } else {
                1
            };
            encode_record(
                &StateRecordHeader {
                    run_id: 7,
                    step: 4,
                    node_idx: 0,
                    part,
                    kind,
                    len: len as u32,
                    rank,
                    format_version: STATE_RECORD_FORMAT_VERSION,
                },
                &vec![byte; len],
            )
            .to_vec()
        };
        let records = [
            part(0, 0, RECORD_KIND_CHUNK_V2, 10),
            part(1, 0, RECORD_KIND_CHUNK_V2, 20),
            part(1, 1, RECORD_KIND_FINAL_V2, 21),
            part(0, 1, RECORD_KIND_FINAL_V2, 11),
        ];
        let read = |cov: &StateCoverage| {
            craft_with_workers(
                &serde_json::to_string(cov).unwrap(),
                &records,
                &[(0, &["alpha"]), (1, &["beta"])],
            )
        };
        let anchors = read(&cov).unwrap();
        assert_eq!(
            anchors.node_ranks,
            BTreeMap::from([("alpha".into(), 0), ("beta".into(), 1)])
        );
        assert_eq!(
            anchors.blobs_at(7, 4),
            BTreeMap::from([
                (
                    "alpha".into(),
                    [
                        vec![10; cerulion_core::state_ring::STATE_RECORD_PAYLOAD],
                        vec![11]
                    ]
                    .concat()
                ),
                (
                    "beta".into(),
                    [
                        vec![20; cerulion_core::state_ring::STATE_RECORD_PAYLOAD],
                        vec![21]
                    ]
                    .concat()
                )
            ])
        );
        let manifest = serde_json::to_string(&cov).unwrap();
        let torn = craft_and_read(
            &manifest,
            &[records[0].clone(), records[1].clone(), records[3].clone()],
        )
        .unwrap();
        assert_eq!(torn.facts.len(), 2);
        assert!(torn
            .facts
            .iter()
            .any(|f| f.node == "beta" && f.outcome == AnchorOutcome::Torn));
        assert!(!torn.blobs_at(7, 4).contains_key("beta"));
        let foreign = craft_and_read(&manifest, &[part(2, 1, RECORD_KIND_FINAL_V2, 99)]).unwrap();
        assert_eq!(foreign.unattributable_records, 1);
        assert!(foreign.facts.is_empty());
        assert!(matches!(
            craft_with_flashback(
                &manifest,
                Some(&flashback_json(&[(0, 7), (1, 9)])),
                &records
            ),
            Err(AnchorReadRefusal::MixedCaptureIdentity { .. })
        ));
        let mut swapped = cov.clone();
        swapped.ring_ranks = BTreeMap::from([("r0".into(), 1), ("r1".into(), 0)]);
        assert!(matches!(
            read(&swapped),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
        let swapped = serde_json::to_string(&swapped).unwrap();
        assert!(matches!(
            craft_with_workers(&swapped, &records, &[(0, &["alpha"])]),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
        assert!(matches!(
            craft_with_workers(&manifest, &records, &[(0, &["other", "alpha"])]),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
        cov.ring_ranks.clear();
        assert!(matches!(
            read(&cov),
            Err(AnchorReadRefusal::MultiRingAmbiguous { .. })
        ));
        cov.ring_ranks.insert("r0".into(), 0);
        cov.ring_ranks.insert("r1".into(), 0);
        assert!(matches!(
            read(&cov),
            Err(AnchorReadRefusal::MultiRingAmbiguous { .. })
        ));
    }

    #[test]
    fn a_legacy_single_ring_accepts_only_consistent_trace_owners() {
        let manifest = serde_json::to_string(&coverage(&[("alpha", Some(0))], 1)).unwrap();
        let read = |workers: &[(u32, &[&str])]| {
            craft_with_workers(&manifest, &[this_format_record(0)], workers)
        };
        let alpha: &[&str] = &["alpha"];
        let expected = [1, 2, 3, 4];
        assert_eq!(read(&[]).unwrap().blobs_at(7, 41)["alpha"], expected);
        let with_supervisor = read(&[(0, alpha), (u32::MAX, &[])]).unwrap();
        assert_eq!(with_supervisor.blobs_at(7, 41)["alpha"], expected);
        let reordered = read(&[(0, &["other", "alpha"])]).unwrap();
        assert_eq!(reordered.blobs_at(7, 41)["alpha"], expected);
        assert!(matches!(
            read(&[(1, alpha)]),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
        assert!(matches!(
            read(&[(0, alpha), (0, &["other"])]),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
        assert!(matches!(
            read(&[(0, alpha), (1, alpha)]),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
    }

    #[test]
    fn a_mapped_state_slot_may_be_absent_but_not_claimed_by_another_node() {
        let mut cov = coverage(&[("extra", Some(1))], 1);
        cov.ring_ranks.insert("r0".into(), 0);
        let manifest = serde_json::to_string(&cov).unwrap();
        let read =
            |nodes: &[&str]| craft_with_workers(&manifest, &[this_format_record(1)], &[(0, nodes)]);
        let anchors = read(&["alpha"]).unwrap();
        assert_eq!(anchors.blobs_at(7, 41)["extra"], [1, 2, 3, 4]);
        assert!(matches!(
            read(&["alpha", "beta"]),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
        assert!(matches!(
            read(&["extra"]),
            Err(AnchorReadRefusal::TraceOwnership { .. })
        ));
    }

    /// One record in the layout this build MINTS, for the control arm.
    fn this_format_record(node_idx: u32) -> Vec<u8> {
        cerulion_core::state_ring::encode_record(
            &cerulion_core::state_ring::StateRecordHeader {
                run_id: 7,
                step: 41,
                node_idx,
                part: 0,
                kind: cerulion_core::state_ring::RECORD_KIND_FINAL_V2,
                len: 4,
                rank: 0,
                format_version: cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION,
            },
            &[1, 2, 3, 4],
        )
        .to_vec()
    }

    /// One record in the layout that PRECEDED this one: a narrower header whose
    /// kind word sits at bytes 24 to 28 and whose payload begins at byte 32.
    fn previous_format_record(node_idx: u32) -> Vec<u8> {
        let mut r = vec![0u8; cerulion_core::state_ring::STATE_RECORD_SIZE as usize];
        r[0..8].copy_from_slice(&7u64.to_le_bytes());
        r[8..16].copy_from_slice(&41u64.to_le_bytes());
        r[16..20].copy_from_slice(&node_idx.to_le_bytes());
        r[24..28].copy_from_slice(&2u32.to_le_bytes()); // the previous FINAL kind
        r[28..32].copy_from_slice(&4u32.to_le_bytes());
        r[32..36].copy_from_slice(&[0xAA, 0xBB, 0xCC, 0xDD]);
        r
    }

    /// One record this build CANNOT read, whatever version admits it.
    ///
    /// The kind word carries a value no format has minted, so
    /// [`StateRecordHeader::validate`] refuses it on its own terms rather than
    /// on a version disagreement: it is the record shape that lets a test tell
    /// "the gate fired first" apart from "the reader could not read these
    /// anyway", because at this build's version the same bytes are WALKED and
    /// counted as malformed instead of refused.
    fn unreadable_record() -> Vec<u8> {
        let mut r = vec![0u8; cerulion_core::state_ring::STATE_RECORD_SIZE as usize];
        r[0..8].copy_from_slice(&7u64.to_le_bytes());
        r[8..16].copy_from_slice(&41u64.to_le_bytes());
        r[24..28].copy_from_slice(&99u32.to_le_bytes()); // a kind no format mints
        r[36..40]
            .copy_from_slice(&cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION.to_le_bytes());
        r
    }

    // =======================================================================
    // ORACLE 14: the MIXED CAPTURE IDENTITY refusal
    // =======================================================================

    /// A flashback capture manifest whose per-rank block names `entries` as
    /// `(rank, capture_seq)` pairs.
    ///
    /// Only the keys the identity reader looks at are written out: the reader
    /// must work on a manifest it does not otherwise understand, and a fixture
    /// carrying the whole block would hide a reader that had quietly started
    /// depending on a neighbour field.
    fn flashback_json(entries: &[(u32, u64)]) -> String {
        let per_rank: Vec<String> = entries
            .iter()
            .map(|(rank, seq)| format!(r#""{rank}": {{ "capture_seq": {seq}, "step": 41 }}"#))
            .collect();
        format!(
            r#"{{ "version": 1, "seq": 7, "anchor": {{ "embedded": true,
                 "per_rank": {{ {} }} }} }}"#,
            per_rank.join(", ")
        )
    }

    /// [`craft_and_read`] with a flashback capture manifest attached too.
    fn craft_with_flashback(
        manifest: &str,
        flashback: Option<&str>,
        records: &[Vec<u8>],
    ) -> Result<BagAnchors, AnchorReadRefusal> {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("crafted.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                manifest.as_bytes(),
            )
            .expect("write the manifest");
            if let Some(fb) = flashback {
                w.write_attachment(
                    FLASHBACK_MANIFEST_ATTACHMENT,
                    "application/json",
                    0,
                    0,
                    fb.as_bytes(),
                )
                .expect("write the flashback manifest");
            }
            let state_id = w.state_channel_id();
            w.write_chunk(|c| {
                for (i, r) in records.iter().enumerate() {
                    c.write_message(state_id, i as u32, 1_000 + i as u64, 1_000 + i as u64, &[r])?;
                }
                Ok(())
            })
            .expect("write the records");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open the crafted bag");
        read_bag_anchors(&reader)
    }

    /// ORACLE 14, arm (a): a bag whose restore points name two captures refuses
    /// the RESUME, and the sentence names both numbers, both ranks and a remedy.
    ///
    /// Asserted as literal substrings rather than against a second call of the
    /// formatter: a message tested against its own `format!` passes for any
    /// wording, including one that never states the second capture.
    #[test]
    fn restore_points_naming_two_captures_refuse_the_resume_by_name() {
        let err = craft_with_flashback(
            &manifest_json(Some("1"), 1),
            Some(&flashback_json(&[(0, 7), (1, 9)])),
            &[this_format_record(0)],
        )
        .expect_err("a mixed set must refuse");

        assert_eq!(
            err,
            AnchorReadRefusal::MixedCaptureIdentity {
                captures: vec![(7, vec![0]), (9, vec![1])],
            }
        );
        let text = err.to_string();
        for needle in [
            "name 2 different capture events",
            "capture 7 carries rank(s) 0",
            "capture 9 carries rank(s) 1",
            "Fix: resume from a bag whose ranks were all selected by one capture",
        ] {
            assert!(text.contains(needle), "missing {needle:?} in: {text}");
        }
    }

    /// ORACLE 14, arm (b): the refusal is RESUME SCOPED. A bag whose restore
    /// points name two captures still RENDERS under `bag info` and still PLAYS
    /// its frames; only the resume refuses.
    ///
    /// The commit's own claim, and the one the arm above cannot make: a reader
    /// that refused such a bag outright would take an operator's evidence away
    /// at exactly the moment they need it, so the refusal belongs to
    /// [`read_bag_anchors`] and to nothing else. This drives the three paths
    /// apart on ONE bag.
    ///
    /// The frame is written with a hand-built wire header and read back BYTE FOR
    /// BYTE, because "plays" is a claim about the bytes rather than about a count.
    #[test]
    fn a_bag_whose_restore_points_name_two_captures_still_renders_and_still_plays() {
        use cerulion_bag::{BagWriterConfig, TopicSchema};

        const TOPIC: &str = "/imu";
        const HASH: u64 = 0x1417_1417_1417_1417;
        let payload = [7u8; 24];
        let mut frame = vec![0u8; cerulion_core::WireHeader::SIZE + payload.len()];
        cerulion_core::WireHeader {
            schema_hash: HASH,
            total_size: (cerulion_core::WireHeader::SIZE + payload.len()) as u32,
            offset_table_offset: 0,
            offset_table_count: 0,
            sequence: 0,
            timestamp_ns: 1_000_000_000,
            step_tag: cerulion_core::StepTag::UNTAGGED,
        }
        .write_to_buf(&mut frame[..cerulion_core::WireHeader::SIZE]);
        frame[cerulion_core::WireHeader::SIZE..].copy_from_slice(&payload);

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("mixed.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                BagWriterConfig::default(),
                &[TopicSchema {
                    topic: TOPIC.to_string(),
                    schema_name: "geometry_msgs/Vector3".to_string(),
                    schema_hash: HASH,
                    wire_fixed_size: 24,
                }],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                manifest_json(Some("1"), 1).as_bytes(),
            )
            .expect("write the manifest");
            // The MIXED set: rank 0 selected by capture 7, rank 1 by capture 9.
            w.write_attachment(
                FLASHBACK_MANIFEST_ATTACHMENT,
                "application/json",
                0,
                0,
                flashback_json(&[(0, 7), (1, 9)]).as_bytes(),
            )
            .expect("write the flashback manifest");
            let state_id = w.state_channel_id();
            let record = this_format_record(0);
            w.write_chunk(|c| {
                c.write_message(state_id, 0, 1_000, 1_000, &[&record[..]])?;
                c.write_message(TOPIC, 0, 1_000_000_000, 1_000_000_000, &[&frame[..]])
            })
            .expect("write the records and the frame");
            w.finalize().expect("finalize");
        }

        // (1) THE RESUME refuses, by name. The precondition for the other two
        // halves meaning anything: a bag that was not refused would render and
        // play for uninteresting reasons.
        let reader = BagReader::open(&path).expect("open");
        assert_eq!(
            read_bag_anchors(&reader).expect_err("a mixed set must refuse the resume"),
            AnchorReadRefusal::MixedCaptureIdentity {
                captures: vec![(7, vec![0]), (9, vec![1])],
            }
        );

        // (2) `bag info` RENDERS it, and names the topic it holds.
        let info = crate::bag_cmd::bag_info(&path, None).expect("bag info must still render");
        assert!(
            info.contains(TOPIC),
            "bag info must still name the bag's topic: {info}"
        );

        // (3) THE FRAMES still play, byte for byte.
        let index = reader.user_message_index().expect("the user message index");
        let spans = index.get(TOPIC).expect("the topic's frames");
        assert_eq!(spans.len(), 1, "one frame was written and one is readable");
        assert_eq!(
            reader.frame(&spans[0]),
            &frame[..],
            "the carried frame must come back byte for byte"
        );
    }

    /// ORACLE 14, arm (c), ANTI-VACUITY: the SAME bag with both entries at one
    /// capture passes the gate.
    ///
    /// One character apart from the arm above, so what the refusal reads is the
    /// disagreement and not the presence of the block.
    #[test]
    fn restore_points_naming_one_capture_pass_the_gate() {
        let read = craft_with_flashback(
            &manifest_json(Some("1"), 1),
            Some(&flashback_json(&[(0, 7), (1, 7)])),
            &[this_format_record(0)],
        )
        .expect("one capture, one answer");
        assert!(read.coverage_present);
    }

    /// Every bag in existence today: no flashback manifest at all, so nothing
    /// about its resume changes.
    ///
    /// The degradation arms are folded in beside it, because they must all reach
    /// the SAME answer and asserting them apart would let one drift into a
    /// refusal unnoticed: an attachment that is not JSON, a manifest with no
    /// `anchor` block, one whose `per_rank` entries carry no `capture_seq`, and
    /// one with a single entry.
    #[test]
    fn a_bag_without_per_rank_capture_identities_is_never_refused_for_them() {
        for (label, flashback) in [
            ("no attachment at all", None),
            ("not JSON", Some("this is not a manifest".to_string())),
            (
                "no anchor block",
                Some(r#"{ "version": 1, "seq": 7 }"#.to_string()),
            ),
            (
                "per_rank entries carrying no capture number",
                Some(
                    r#"{ "anchor": { "per_rank": { "0": { "step": 41 },
                         "1": { "step": 44 } } } }"#
                        .to_string(),
                ),
            ),
            ("one rank", Some(flashback_json(&[(0, 7)]))),
        ] {
            let read = craft_with_flashback(
                &manifest_json(Some("1"), 1),
                flashback.as_deref(),
                &[this_format_record(0)],
            )
            .unwrap_or_else(|e| panic!("{label} must not be refused: {e}"));
            assert!(read.coverage_present, "{label}");
        }
    }

    /// The PRECEDENCE: a bag that is refused for a stronger reason keeps that
    /// reason even when its restore points are also mixed.
    ///
    /// The two refusals above say the records cannot be read AT ALL; this one
    /// says they can be read and must not be combined. Reporting the weaker one
    /// would send an operator after the wrong problem, and the ordering in
    /// `read_bag_anchors` is the only thing that decides it.
    #[test]
    fn a_stronger_refusal_outranks_the_mixed_identity_one() {
        let multi_ring = craft_with_flashback(
            &manifest_json(Some("1"), 2),
            Some(&flashback_json(&[(0, 7), (1, 9)])),
            &[this_format_record(0)],
        )
        .expect_err("two rings without a rank mapping");
        // The refusal carries the manifest's own state record format key, which
        // this fixture names as version 1, so the expected value names it too.
        assert_eq!(
            multi_ring,
            AnchorReadRefusal::MultiRingAmbiguous {
                rings: 2,
                state_record_format: Some(1),
                ranks_missing: Vec::new(),
                // This bag DOES carry a flashback manifest (the crafter
                // above attaches one), so it is a capture and the refusal
                // must say that its roster could not witness a hole.
                from_a_capture: true,
            }
        );

        let too_old = craft_with_flashback(
            &manifest_json(None, 1),
            Some(&flashback_json(&[(0, 7), (1, 9)])),
            &[previous_format_record(0)],
        )
        .expect_err("an unreadable record layout is still unreadable");
        assert!(matches!(
            too_old,
            AnchorReadRefusal::StateRecordFormatTooOld { carried: None, .. }
        ));
    }

    /// A manifest with the two keys this build writes, or without them.
    fn manifest_json(format_version: Option<&str>, rings: usize) -> String {
        let key = match format_version {
            Some(v) => format!(r#""state_record_format_version": {v},"#),
            None => String::new(),
        };
        format!(
            r#"{{ "version": 1, {key} "rings_declared": {rings}, "records": 1,
                 "nodes": {{ "alpha": {{ "ring": "r0", "node_idx": 0,
                                         "anchors_complete": 1 }} }} }}"#
        )
    }

    /// A bag recorded before this state record format is REFUSED BY NAME, and the
    /// refusal carries the remedy an operator can act on.
    ///
    /// The refusal cannot come from the record: a state record written under the
    /// previous layout carries no version and there is no checksum anywhere on
    /// one, so a reader handed those bytes would take each payload from the wrong
    /// offset and could not know. The bag is the only thing that can say, which is
    /// what the manifest key is for.
    #[test]
    fn a_bag_recorded_before_this_state_record_format_is_refused_by_name() {
        let records = vec![previous_format_record(0)];
        let refusal = craft_and_read(&manifest_json(None, 1), &records)
            .expect_err("a manifest naming no record format must be refused");
        assert!(
            matches!(
                refusal,
                AnchorReadRefusal::StateRecordFormatTooOld { carried: None, .. }
            ),
            "refused by name: {refusal:?}"
        );
        let text = refusal.to_string();
        assert!(
            text.contains("recorded before state record format 1; re-record"),
            "the remedy, literally: {text}"
        );
        assert!(
            text.contains("a state record format this bag does not name"),
            "and what the bag said: {text}"
        );

        // The DISCRIMINATOR is the VALUE, not the key's presence: the same bag
        // carrying the key at a version BELOW this build's is refused too, and
        // the sentence names the version it carried.
        let below = craft_and_read(&manifest_json(Some("0"), 1), &records)
            .expect_err("a version below this build's must be refused");
        assert!(matches!(
            below,
            AnchorReadRefusal::StateRecordFormatTooOld {
                carried: Some(0),
                known: 1
            }
        ));
        assert!(
            below.to_string().contains("state record format version 0"),
            "{below}"
        );
    }

    /// The gate is LIVE on exactly the path an accepted bag walks, and the
    /// accepted bag really does reach the decode the refused one never got to.
    ///
    /// This is the anti-vacuity half. The refusal above proves nothing on its own:
    /// a reader that refused every bag would pass it. Here the SAME shape with the
    /// key at this build's value is accepted AND its records are walked, which is
    /// the work the early return skipped.
    #[test]
    fn a_bag_at_this_record_format_is_accepted_and_its_records_are_walked() {
        let anchors = craft_and_read(&manifest_json(Some("1"), 1), &[this_format_record(0)])
            .expect("a bag at this build's record format is not refused");
        assert!(anchors.coverage_present, "the manifest was read");
        assert_eq!(
            anchors.facts.len(),
            1,
            "and the record was DECODED, which the refused bag's never was: {:?}",
            anchors.facts
        );
        assert_eq!(anchors.facts[0].node, "alpha");
        assert_eq!(anchors.facts[0].step, 41);

        // The unattributable counter is the other proof the walk happened: a
        // record whose index the manifest does not name is COUNTED, and a walk
        // that never ran could not count it.
        let anchors = craft_and_read(&manifest_json(Some("1"), 1), &[this_format_record(9)])
            .expect("not refused");
        assert_eq!(anchors.unattributable_records, 1);
    }

    /// A bag recorded under a LATER state record format is refused BY NAME, with
    /// both versions in the sentence, and nothing in it is ever assembled.
    ///
    /// The gate this pins read `v >= known`, which let a manifest naming format 2
    /// into a version 1 assembler. The records then failed `validate` one by one
    /// and were counted as malformed behind a `debug` line, so the reader's answer
    /// was "this bag records no anchor" and the operator was sent to re-record a
    /// recording that was not damaged at all. Naming BOTH versions is what turns
    /// that into the one diagnosis an operator can act on, and the remedy has to
    /// be the opposite of the too-old arm's: reach for a newer build, do not
    /// re-record.
    ///
    /// Every expected value below is TYPED OUT rather than computed from the
    /// constant. A test that writes `STATE_RECORD_FORMAT_VERSION + 1` into the
    /// manifest and then asserts the message mentions `STATE_RECORD_FORMAT_VERSION
    /// + 1` passes whatever the gate does with the two numbers.
    #[test]
    fn a_bag_recorded_after_this_state_record_format_is_refused_by_name() {
        // The records are VALID at this build's format, so the only thing wrong
        // with this bag is the version its manifest names. That is what makes the
        // absence assertion below mean something: these records would assemble.
        let records = vec![this_format_record(0)];
        let refusal = craft_and_read(&manifest_json(Some("2"), 1), &records)
            .expect_err("a manifest naming a later record format must be refused");
        assert_eq!(
            refusal,
            AnchorReadRefusal::StateRecordFormatTooNew {
                carried: 2,
                known: 1
            },
            "refused by name, not swallowed: {refusal:?}"
        );
        let text = refusal.to_string();
        assert!(
            text.contains("state record format version 2"),
            "the BAG's version, literally: {text}"
        );
        assert!(
            text.contains("state record format version 1"),
            "and THIS BUILD's version, literally: {text}"
        );
        assert!(
            text.contains("read it with a build that reads state record format version 2"),
            "the remedy names the build to reach for: {text}"
        );
        // And it names that version EXACTLY. The remedy used to read "version 2
        // or later", which the gate below it does not honour: it admits only
        // `v == known`, so a build at version 3 hands this same bag the TOO OLD
        // sentence and tells the operator to re-record a recording the sentence
        // two clauses above just called undamaged. That is the misdiagnosis this
        // arm exists to prevent, arriving from the third side, so the clause is
        // pinned literally and the widening words are pinned ABSENT.
        assert!(
            !text.contains("or later"),
            "the remedy must not widen past the one version the gate admits: {text}"
        );
        assert!(
            text.ends_with("read it with a build that reads state record format version 2"),
            "and the remedy is the LAST clause, ending at that version: {text}"
        );
        assert!(
            text.contains("does not need re-recording"),
            "and says the recording is not the thing at fault: {text}"
        );

        // THE DERIVATION, and it is asserted at a seam that can SEE it. This
        // read the same call again and asked `is_err()`, three lines under an
        // `assert_eq!` on the whole error value: it could not fail while the
        // assertion above it passed, and it would pass unchanged if the early
        // return were deleted and the assembler let loose on these records.
        //
        // What THIS assertion pins, and the whole of it: the version decision
        // is taken from the MANIFEST and not from the records. Hand the same
        // version 2 manifest a stream of records this build rejects one by one
        // and the answer is still the version refusal, so a reader that read
        // the decision off the record stream is caught. The control under it is
        // what makes that mean anything: at this build's version those very
        // same records are walked and counted.
        //
        // What it does NOT pin is the PLACEMENT. A gate that keeps the manifest
        // decision and simply asks it AFTER the walk returns this identical
        // error value, because no count rides the `Err` path for a caller to
        // see. That is pinned by
        // `the_record_format_gate_fires_before_any_record_is_opened_for_keying`
        // below, which reads what the walk leaves behind rather than what it
        // returns.
        let malformed = vec![unreadable_record(), unreadable_record()];
        assert_eq!(
            craft_and_read(&manifest_json(Some("2"), 1), &malformed)
                .expect_err("the version decision is taken before the records are"),
            AnchorReadRefusal::StateRecordFormatTooNew {
                carried: 2,
                known: 1
            },
            "the version is decided before a single record is validated, so a bag \
             of unreadable records under a later format still refuses by version"
        );
        let read_them = craft_and_read(&manifest_json(Some("1"), 1), &malformed)
            .expect("the same records at this build's version are READ, not refused");
        assert_eq!(
            read_them.malformed_records, 2,
            "the control: when the gate admits the bag the reader really does walk \
             these records and count them, so the refusal above is the gate firing \
             first and not a reader that cannot read them either way"
        );
        assert!(
            read_them.facts.is_empty(),
            "and none of them assembled into an anchor: {:?}",
            read_them.facts
        );

        // THE CONTROL, and it is the point of pairing it with these exact
        // records: the SAME records under a manifest at this build's version
        // assemble into one anchor with nothing malformed. So the refusal above
        // withheld a readable anchor on the strength of the version alone, which
        // is the behaviour, and it is not a reader that refuses everything.
        let ok = craft_and_read(&manifest_json(Some("1"), 1), &records)
            .expect("the same records at this build's version are read");
        assert_eq!(ok.facts.len(), 1, "one anchor: {:?}", ok.facts);
        assert_eq!(ok.facts[0].node, "alpha");
        assert_eq!(ok.malformed_records, 0, "and nothing malformed about them");
    }

    /// The record format gate fires BEFORE any record is opened for keying,
    /// and the witness is the line the walk writes over the first record it
    /// does open. The name says `for keying` because that is the seam the
    /// witness sits on: the line is written where a record is resolved
    /// against the index table or refused by the assembler, and a placement
    /// earlier than that seam is the one case below says it cannot rule out.
    ///
    /// The assertion above it pins the DERIVATION: the version decision is
    /// taken from the manifest, so a reader that derived it from the record
    /// stream fails there. It cannot pin the PLACEMENT, and that is a gap
    /// rather than a quibble. A gate moved past the walk, asking the manifest
    /// only once every record has been opened, returns the IDENTICAL error
    /// value: no count and no marker rides the `Err` path, so the two
    /// placements cannot be told apart by what the reader RETURNS.
    ///
    /// They are told apart by what the walk WRITES. The FIRST record this arm
    /// hands the reader is one no format has minted, so the assembler
    /// classifies it as malformed and the reader logs it BY RECORD, inside the
    /// loop, on the first pass through it. A reader that refused first cannot
    /// have written that line, and a reader that opened one record cannot have
    /// withheld it, so no deferral past the first record survives it.
    ///
    /// The unattributable report is asserted beside it and is the WEAKER of the
    /// two, which is said here rather than left to be found: that report is
    /// written ONCE at the end of the walk out of a counter, so a gate deferred
    /// to just above it withholds it exactly as the committed placement does
    /// and would pass on that assertion alone.
    ///
    /// WHAT THIS DOES NOT DISTINGUISH, and the one deferral it does not: any
    /// placement between the ambiguity refusal and the first record being
    /// opened. A gate sitting under the index table, or immediately above the
    /// walk, opens no record either and passes every assertion here. The
    /// reader's own comment at the gate claims more than that, since it says
    /// the gate fires before the index table is built and before the assembler
    /// exists, and this test pins neither of those two halves.
    ///
    /// A bag with NO records, or one whose message stream is unreadable, does
    /// not separate the placements at all: the reader's unreadable-stream arm
    /// is the only early exit under the gate, and it is not reachable from a
    /// bag a test can craft, because building the message stream cannot fail
    /// and a bad stream reports itself on its FIRST ITEM, which ends the walk
    /// at the same final answer. What the walk writes is the seam that does
    /// separate them.
    ///
    /// The control runs SECOND on purpose: an absence proves nothing until the
    /// same records under an admitted manifest do write the lines looked for.
    #[test]
    #[tracing_test::traced_test]
    fn the_record_format_gate_fires_before_any_record_is_opened_for_keying() {
        // FIRST a record this build cannot key at any version, so a walk that
        // opens it must say so on the spot; THEN two records this build reads
        // perfectly well, keyed to indices the manifest names nowhere, which
        // under an admitted manifest are resolved, missed and counted.
        let mixed = vec![
            unreadable_record(),
            this_format_record(9),
            this_format_record(11),
        ];
        let refusal = craft_and_read(&manifest_json(Some("2"), 1), &mixed)
            .expect_err("a later format is refused whatever its records hold");
        assert_eq!(
            refusal,
            AnchorReadRefusal::StateRecordFormatTooNew {
                carried: 2,
                known: 1
            },
            "refused by name: {refusal:?}"
        );
        let text = refusal.to_string();
        assert!(
            text.contains("state record format version 2")
                && text.contains("state record format version 1"),
            "and the sentence names BOTH versions: {text}"
        );
        // THE PLACEMENT ASSERTION, and it is the PER RECORD line: a reader that
        // opened even its first record wrote this one, whatever it returned
        // afterwards, so every deferral past that point is caught here.
        assert!(
            !logs_contain("could not be keyed"),
            "the gate returned before the walk opened a single record, so the \
             per record line for the unkeyable one cannot have been written"
        );
        // The weaker companion, and it is kept for the walk it describes rather
        // than for the placement: a gate deferred to just above this report
        // would withhold it too, so it does not stand on its own.
        assert!(
            !logs_contain("no manifest entry names"),
            "and no end of walk report either"
        );

        // THE CONTROL: the same records under a manifest this build admits.
        let read_them = craft_and_read(&manifest_json(Some("1"), 1), &mixed)
            .expect("the same records at this build's version are read");
        assert_eq!(
            read_them.malformed_records, 1,
            "the walk really does open the unkeyable record: {read_them:?}"
        );
        assert_eq!(
            read_them.unattributable_records, 2,
            "and really does resolve the other two and miss: {read_them:?}"
        );
        assert!(
            logs_contain("could not be keyed"),
            "so the per record absence above is this reader not walking, rather \
             than this test not looking"
        );
        assert!(
            logs_contain("no manifest entry names"),
            "and the same for the end of walk report"
        );
    }

    /// The AMBIGUITY refusal still comes FIRST, so a k>1 bag reads the sentence
    /// its own capture manifest predicted rather than a version complaint.
    ///
    /// Order matters here and is not cosmetic: a two-ring bag written by THIS
    /// build carries the format key, so only the order decides which of the two
    /// refusals an operator sees, and the capture judge's `resimmable_reason`
    /// names the ambiguity.
    #[test]
    fn the_ambiguity_refusal_still_precedes_the_record_format_gate() {
        let two_rings = craft_and_read(&manifest_json(Some("1"), 2), &[])
            .expect_err("two rings is still refused");
        assert_eq!(
            two_rings,
            AnchorReadRefusal::MultiRingAmbiguous {
                rings: 2,
                state_record_format: Some(1),
                ranks_missing: Vec::new(),
                from_a_capture: false
            },
            "{two_rings:?}"
        );
        // And a two-ring bag that ALSO predates the format reads the ambiguity
        // sentence, because that gate is asked first.
        let both = craft_and_read(&manifest_json(None, 2), &[]).expect_err("still refused");
        assert_eq!(
            both,
            AnchorReadRefusal::MultiRingAmbiguous {
                rings: 2,
                state_record_format: None,
                ranks_missing: Vec::new(),
                from_a_capture: false
            },
            "the manifest property is asked before the format: {both:?}"
        );
        // And the arm this fix ADDED, which is the one whose placement was newly
        // decided and the one nothing pinned. A k>1 bag written by a LATER build
        // is two unreadable things at once, and the ambiguity is the one its own
        // capture judge wrote down, so that is the sentence an operator must
        // meet. Hoisting the too-new arm above the ring check answers a version
        // complaint instead, and a build the operator then goes and fetches
        // refuses the bag all over again for the reason nobody mentioned.
        let newer_and_ambiguous =
            craft_and_read(&manifest_json(Some("2"), 2), &[]).expect_err("still refused");
        assert_eq!(
            newer_and_ambiguous,
            AnchorReadRefusal::MultiRingAmbiguous {
                rings: 2,
                state_record_format: Some(2),
                ranks_missing: Vec::new(),
                from_a_capture: false
            },
            "the ring count is asked before the record format, so the capture's \
             own reason is the one served: {newer_and_ambiguous:?}"
        );
    }

    /// A bag with NO manifest at all keeps its old answer: no anchors, no
    /// refusal.
    ///
    /// It declares nothing, so there is nothing to mis-attribute, and turning
    /// every ordinary pre-checkpoint bag into a refusal would be the
    /// over-refusal this gate must not become.
    #[test]
    fn a_bag_with_no_state_manifest_is_not_refused_by_the_record_format_gate() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("plain.mcap");
        {
            let w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");
        let anchors = read_bag_anchors(&reader).expect("no manifest is no refusal");
        assert!(!anchors.coverage_present);
        assert!(anchors.facts.is_empty());
    }

    /// The catch-up clamp still answers on a bag recorded before the two new
    /// keys, and says nothing about it.
    ///
    /// This is the arm that catches a version of the gate that would break a path
    /// it does not claim to touch. `read_state_arm` shares the parse with
    /// `read_bag_anchors`; declared without a serde default the new keys would be
    /// REQUIRED, the parse would fail on every older bag, and a from-start replay
    /// would start warning that it runs UNCLAMPED, on a path with no other reader
    /// of this attachment at all.
    #[test]
    fn the_catch_up_clamp_still_reads_a_bag_recorded_before_the_two_new_keys() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("armed.mcap");
        let previous = r#"{ "version": 1, "rings_declared": 1, "records": 0,
            "armed": { "tag": "run-1", "cadence_steps": 30000, "first_anchor_step": 7 },
            "nodes": {} }"#;
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                previous.as_bytes(),
            )
            .expect("write the manifest");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");
        let arm = read_state_arm(&reader).expect("the clamp must still be readable");
        assert_eq!(arm.tag, "run-1");
        assert_eq!(arm.cadence_steps, 30_000);
        assert_eq!(arm.first_anchor_step, 7);
    }

    #[test]
    fn r6_read_resume_anchors_for_step_retains_only_target_step() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_FINAL_V2, STATE_RECORD_FORMAT_VERSION,
        };
        let mut cov = coverage(&[("alpha", Some(0))], 1);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
        let records: Vec<Vec<u8>> = (0u64..10)
            .map(|step| {
                let payload = vec![step as u8; 64];
                encode_record(
                    &StateRecordHeader {
                        run_id: 7,
                        step,
                        node_idx: 0,
                        part: 0,
                        kind: RECORD_KIND_FINAL_V2,
                        len: payload.len() as u32,
                        rank: 0,
                        format_version: STATE_RECORD_FORMAT_VERSION,
                    },
                    &payload,
                )
                .to_vec()
            })
            .collect();
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r6_many_checkpoints.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov)
                    .expect("serialize coverage")
                    .as_bytes(),
            )
            .expect("write coverage");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            w.write_chunk(|c| {
                for (i, r) in records.iter().enumerate() {
                    c.write_message(state_id, i as u32, 1_000, 1_000, &[r])?;
                }
                Ok(())
            })
            .expect("write records");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");

        let full = read_resume_anchors(&reader).expect("full resume read");
        assert_eq!(full.blobs.len(), 10, "replay path keeps all 10 steps");
        assert_eq!(full.facts.len(), 10);

        let bounded = read_resume_anchors_for_step(&reader, 9).expect("step-filtered inspect read");
        assert_eq!(
            bounded.blobs.len(),
            1,
            "inspection path must retain only the target resume step"
        );
        assert_eq!(bounded.facts.len(), 1);
        assert_eq!(bounded.blobs_at(7, 9).get("alpha"), Some(&vec![9u8; 64]));
        assert!(bounded.blobs_at(7, 0).is_empty());
    }

    #[test]
    fn r7_incomplete_non_target_anchors_are_not_kept_open_during_inspect() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_CHUNK_V2, RECORD_KIND_FINAL_V2,
            STATE_RECORD_FORMAT_VERSION, STATE_RECORD_PAYLOAD,
        };
        let mut cov = coverage(&[("alpha", Some(0))], 1);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r7_incomplete_non_target.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov)
                    .expect("serialize coverage")
                    .as_bytes(),
            )
            .expect("write coverage");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            let full_chunk = vec![0xABu8; STATE_RECORD_PAYLOAD];
            let target_payload = vec![0x42u8; 32];
            w.write_chunk(|c| {
                for step in 1u64..=2_000 {
                    let rec = encode_record(
                        &StateRecordHeader {
                            run_id: 7,
                            step,
                            node_idx: 0,
                            part: 0,
                            kind: RECORD_KIND_CHUNK_V2,
                            len: full_chunk.len() as u32,
                            rank: 0,
                            format_version: STATE_RECORD_FORMAT_VERSION,
                        },
                        &full_chunk,
                    );
                    c.write_message(state_id, step as u32, 1_000, 1_000, &[&rec])?;
                }
                let target_rec = encode_record(
                    &StateRecordHeader {
                        run_id: 7,
                        step: 2_001,
                        node_idx: 0,
                        part: 0,
                        kind: RECORD_KIND_FINAL_V2,
                        len: target_payload.len() as u32,
                        rank: 0,
                        format_version: STATE_RECORD_FORMAT_VERSION,
                    },
                    &target_payload,
                );
                c.write_message(state_id, 2_001, 2_000, 2_000, &[&target_rec])?;
                Ok(())
            })
            .expect("write records");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");
        let (anchors, peak_open) =
            read_resume_anchors_for_step_with_stats(&reader, 2_001).expect("inspect read");
        assert_eq!(
            peak_open, 0,
            "incomplete non-target anchors must never be kept open during inspection"
        );
        assert_eq!(anchors.facts.len(), 1);
        assert_eq!(
            anchors.blobs_at(7, 2_001).get("alpha"),
            Some(&vec![0x42u8; 32])
        );
    }

    #[test]
    fn r7_repeated_target_step_anchors_above_bound_return_bound_exceeded() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_FINAL_V2, STATE_RECORD_FORMAT_VERSION,
        };
        let mut cov = coverage(&[("alpha", Some(0))], 1);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r7_repeated_target_anchors.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov)
                    .expect("serialize coverage")
                    .as_bytes(),
            )
            .expect("write coverage");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            let rec = encode_record(
                &StateRecordHeader {
                    run_id: 7,
                    step: 750,
                    node_idx: 0,
                    part: 0,
                    kind: RECORD_KIND_FINAL_V2,
                    len: 4,
                    rank: 0,
                    format_version: STATE_RECORD_FORMAT_VERSION,
                },
                &[1, 2, 3, 4],
            );
            let total = INSPECT_ITEM_BOUND + 1;
            let chunk_size = 4_096;
            let mut seq = 0u32;
            while (seq as usize) < total {
                let end = ((seq as usize) + chunk_size).min(total);
                w.write_chunk(|c| {
                    while (seq as usize) < end {
                        c.write_message(state_id, seq, 1_000, 1_000, &[&rec])?;
                        seq += 1;
                    }
                    Ok(())
                })
                .expect("write chunk");
            }
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");
        let err = read_resume_anchors_for_step(&reader, 750).expect_err(
            "repeated target-step anchors above INSPECT_ITEM_BOUND must return BoundExceeded",
        );
        match err {
            InspectAnchorError::BoundExceeded(msg) => {
                assert!(
                    msg.contains(&INSPECT_ITEM_BOUND.to_string()),
                    "BoundExceeded message must name the bound: {msg}"
                );
            }
            InspectAnchorError::Refused(r) => {
                panic!("expected BoundExceeded, got Refused({r})");
            }
        }
    }
    #[test]
    fn r8_inspect_anchor_facts_match_replay_for_reordered_checkpoints() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_CHUNK_V2, RECORD_KIND_FINAL_V2,
            RECORD_KIND_SKIP_V2, STATE_RECORD_FORMAT_VERSION, STATE_RECORD_PAYLOAD,
        };
        // (step, part, kind, payload len)
        type Rec = (u64, u32, u32, usize);
        let chunk = RECORD_KIND_CHUNK_V2;
        let fin = RECORD_KIND_FINAL_V2;
        let skip = RECORD_KIND_SKIP_V2;
        let full = STATE_RECORD_PAYLOAD;
        let cases: Vec<(&str, Vec<Rec>)> = vec![
            (
                "later,target,skip",
                vec![(751, 0, fin, 8), (750, 0, fin, 8), (750, 0, skip, 4)],
            ),
            (
                "target,later,skip",
                vec![(750, 0, fin, 8), (751, 0, fin, 8), (750, 0, skip, 4)],
            ),
            ("target,skip", vec![(750, 0, fin, 8), (750, 0, skip, 4)]),
            ("later,skip", vec![(751, 0, fin, 8), (750, 0, skip, 4)]),
            (
                "skip,target,later",
                vec![(750, 0, skip, 4), (750, 0, fin, 8), (751, 0, fin, 8)],
            ),
            (
                "later multipart started before target,target,skip",
                vec![
                    (751, 0, chunk, full),
                    (750, 0, fin, 8),
                    (751, 1, fin, 8),
                    (750, 0, skip, 4),
                ],
            ),
            (
                "two later steps interleaved before target,target,skip",
                vec![
                    (751, 0, chunk, full),
                    (752, 0, chunk, full),
                    (750, 0, fin, 8),
                    (752, 1, fin, 8),
                    (751, 1, fin, 8),
                    (750, 0, skip, 4),
                ],
            ),
            (
                "later torn before target,target,skip",
                vec![
                    (751, 0, chunk, full),
                    (751, 5, chunk, full),
                    (750, 0, fin, 8),
                    (751, 6, fin, 8),
                    (750, 0, skip, 4),
                ],
            ),
            (
                "later skipped before target,target,skip",
                vec![
                    (751, 0, chunk, full),
                    (751, 0, skip, 4),
                    (750, 0, fin, 8),
                    (751, 1, fin, 8),
                    (750, 0, skip, 4),
                ],
            ),
            (
                "earlier,later,target,skip",
                vec![
                    (749, 0, fin, 8),
                    (751, 0, fin, 8),
                    (750, 0, fin, 8),
                    (750, 0, skip, 4),
                ],
            ),
        ];
        let mut mismatches = Vec::new();
        for (name, records) in cases {
            let mut cov = coverage(&[("alpha", Some(0))], 1);
            cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
            let dir = tempfile::tempdir().expect("tempdir");
            let path = dir.path().join("r8_reorder.mcap");
            {
                let mut w = cerulion_bag::BagWriter::create(
                    &path,
                    cerulion_bag::BagWriterConfig::default(),
                    &[],
                )
                .expect("create bag");
                w.write_attachment(
                    STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    0,
                    0,
                    serde_json::to_string(&cov)
                        .expect("serialize coverage")
                        .as_bytes(),
                )
                .expect("write coverage");
                w.write_attachment(
                    "__cerulion/trace_manifest_rank0.json",
                    "application/json",
                    0,
                    0,
                    &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha"]}))
                        .expect("serialize rank0"),
                )
                .expect("write rank0");
                let state_id = w.state_channel_id();
                w.write_chunk(|c| {
                    for (i, &(step, part, kind, len)) in records.iter().enumerate() {
                        let payload: Vec<u8> = if kind == skip {
                            vec![1, 0, 0, 0]
                        } else {
                            vec![step as u8; len]
                        };
                        let rec = encode_record(
                            &StateRecordHeader {
                                run_id: 7,
                                step,
                                node_idx: 0,
                                part,
                                kind,
                                len: payload.len() as u32,
                                rank: 0,
                                format_version: STATE_RECORD_FORMAT_VERSION,
                            },
                            &payload,
                        );
                        c.write_message(state_id, i as u32, 1_000, 1_000, &[&rec])?;
                    }
                    Ok(())
                })
                .expect("write records");
                w.finalize().expect("finalize");
            }
            let reader = BagReader::open(&path).expect("open");
            let replay = read_resume_anchors(&reader).expect("replay read");
            let replay_facts: Vec<String> = replay
                .facts
                .iter()
                .filter(|f| f.step == 750)
                .map(|f| format!("{:?}", f.outcome))
                .collect();
            let inspect = read_resume_anchors_for_step(&reader, 750).expect("inspect read");
            let inspect_facts: Vec<String> = inspect
                .facts
                .iter()
                .map(|f| format!("{:?}", f.outcome))
                .collect();
            println!("R8 {name}: replay {replay_facts:?} inspect {inspect_facts:?}");
            if replay_facts != inspect_facts
                || inspect.facts.iter().any(|f| f.step != 750)
                || replay.blobs_at(7, 750) != inspect.blobs_at(7, 750)
            {
                mismatches.push(format!(
                    "{name}: replay {replay_facts:?} inspect {inspect_facts:?}"
                ));
            }
        }
        assert!(
            mismatches.is_empty(),
            "inspection facts must match replay facts at the target step: {mismatches:#?}"
        );
    }

    #[test]
    fn r8_later_steps_above_bound_returns_bound_exceeded() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_CHUNK_V2, STATE_RECORD_FORMAT_VERSION,
            STATE_RECORD_PAYLOAD,
        };
        let mut cov = coverage(&[("alpha", Some(0))], 1);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r8_later_steps.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov).expect("ser cov").as_bytes(),
            )
            .expect("write cov");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            let payload = vec![0xAAu8; STATE_RECORD_PAYLOAD];
            let count = INSPECT_ITEM_BOUND + 2;
            w.write_chunk(|c| {
                for i in 0..count {
                    let rec = encode_record(
                        &StateRecordHeader {
                            run_id: 7,
                            step: 751 + i as u64,
                            node_idx: 0,
                            part: 0,
                            kind: RECORD_KIND_CHUNK_V2,
                            len: payload.len() as u32,
                            rank: 0,
                            format_version: STATE_RECORD_FORMAT_VERSION,
                        },
                        &payload,
                    );
                    c.write_message(state_id, i as u32, 1_000, 1_000, &[&rec])?;
                }
                Ok(())
            })
            .expect("write records");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");
        let err = read_resume_anchors_for_step(&reader, 750)
            .expect_err("later_steps above bound must return BoundExceeded");
        match err {
            InspectAnchorError::BoundExceeded(msg) => {
                assert!(
                    msg.contains("later_steps"),
                    "error message must name later_steps: {msg}"
                );
            }
            other => panic!("expected BoundExceeded, got {other:?}"),
        }
    }

    #[test]
    fn r8_completed_above_bound_returns_bound_exceeded() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_FINAL_V2, STATE_RECORD_FORMAT_VERSION,
        };
        let mut cov = coverage(&[("alpha", Some(0))], 1);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r8_completed.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov).expect("ser cov").as_bytes(),
            )
            .expect("write cov");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            let payload = [0x11u8; 8];
            let count = INSPECT_ITEM_BOUND + 2;
            w.write_chunk(|c| {
                for i in 0..count {
                    // Use unattributable node_idx values at step > target_step so
                    // `completed` grows without adding `out.facts`.
                    let rec = encode_record(
                        &StateRecordHeader {
                            run_id: 7,
                            step: 751,
                            node_idx: 10 + i as u32,
                            part: 0,
                            kind: RECORD_KIND_FINAL_V2,
                            len: payload.len() as u32,
                            rank: 0,
                            format_version: STATE_RECORD_FORMAT_VERSION,
                        },
                        &payload,
                    );
                    c.write_message(state_id, i as u32, 1_000, 1_000, &[&rec])?;
                }
                Ok(())
            })
            .expect("write records");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");
        let err = read_resume_anchors_for_step(&reader, 750)
            .expect_err("completed above bound must return BoundExceeded");
        match err {
            InspectAnchorError::BoundExceeded(msg) => {
                assert!(
                    msg.contains("completed"),
                    "error message must name completed: {msg}"
                );
            }
            other => panic!("expected BoundExceeded, got {other:?}"),
        }
    }

    #[test]
    fn r8_payload_bytes_above_bound_returns_bound_exceeded() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_CHUNK_V2, RECORD_KIND_FINAL_V2,
            STATE_RECORD_FORMAT_VERSION, STATE_RECORD_PAYLOAD,
        };
        let mut cov = coverage(&[("alpha", Some(0)), ("beta", Some(1))], 1);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
        let dir = tempfile::tempdir().expect("tempdir");

        // Case 1: open multi-part buffer exceeds payload_byte_bound.
        let open_path = dir.path().join("r8_open_payload.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &open_path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov).expect("ser cov").as_bytes(),
            )
            .expect("write cov");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha", "beta"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            let payload = vec![0xBBu8; STATE_RECORD_PAYLOAD];
            w.write_chunk(|c| {
                for part in 0..3u32 {
                    let rec = encode_record(
                        &StateRecordHeader {
                            run_id: 7,
                            step: 750,
                            node_idx: 0,
                            part,
                            kind: RECORD_KIND_CHUNK_V2,
                            len: payload.len() as u32,
                            rank: 0,
                            format_version: STATE_RECORD_FORMAT_VERSION,
                        },
                        &payload,
                    );
                    c.write_message(state_id, part, 1_000, 1_000, &[&rec])?;
                }
                Ok(())
            })
            .expect("write records");
            w.finalize().expect("finalize");
        }
        let open_reader = BagReader::open(&open_path).expect("open");
        let tight = InspectAnchorBounds {
            item_bound: INSPECT_ITEM_BOUND,
            payload_byte_bound: STATE_RECORD_PAYLOAD * 2,
        };
        let err = read_resume_anchors_for_step_with_bounds(&open_reader, 750, tight)
            .expect_err("open payload above byte bound must return BoundExceeded");
        match err {
            InspectAnchorError::BoundExceeded(msg) => {
                assert!(
                    msg.contains("payload bytes"),
                    "error must name payload bytes: {msg}"
                );
            }
            other => panic!("expected BoundExceeded, got {other:?}"),
        }

        // Case 2: completed blobs in `out.blobs` exceed payload_byte_bound,
        // while repeated replacement of one node's blob releases old bytes and
        // stays under the bound.
        let blobs_path = dir.path().join("r8_blobs_payload.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &blobs_path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov).expect("ser cov").as_bytes(),
            )
            .expect("write cov");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha", "beta"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            let payload = vec![0xCCu8; 100];
            w.write_chunk(|c| {
                // 5 replacements of node 0 (each 100 bytes; peak simultaneous
                // during replacement is 200 bytes) then 100 bytes for node 1
                // (total retained 200 bytes).
                for i in 0..5u32 {
                    let rec = encode_record(
                        &StateRecordHeader {
                            run_id: 7,
                            step: 750,
                            node_idx: 0,
                            part: 0,
                            kind: RECORD_KIND_FINAL_V2,
                            len: payload.len() as u32,
                            rank: 0,
                            format_version: STATE_RECORD_FORMAT_VERSION,
                        },
                        &payload,
                    );
                    c.write_message(state_id, i, 1_000, 1_000, &[&rec])?;
                }
                let rec = encode_record(
                    &StateRecordHeader {
                        run_id: 7,
                        step: 750,
                        node_idx: 1,
                        part: 0,
                        kind: RECORD_KIND_FINAL_V2,
                        len: payload.len() as u32,
                        rank: 0,
                        format_version: STATE_RECORD_FORMAT_VERSION,
                    },
                    &payload,
                );
                c.write_message(state_id, 5, 1_000, 1_000, &[&rec])?;
                Ok(())
            })
            .expect("write records");
            w.finalize().expect("finalize");
        }
        let blobs_reader = BagReader::open(&blobs_path).expect("open");
        // Under a 250-byte bound, 5 replacements of 100 bytes + node 1's 100
        // bytes succeed because each replacement releases the prior 100 bytes.
        let ok_bounds = InspectAnchorBounds {
            item_bound: INSPECT_ITEM_BOUND,
            payload_byte_bound: 250,
        };
        let (anchors, _) = read_resume_anchors_for_step_with_bounds(&blobs_reader, 750, ok_bounds)
            .expect("replacements releasing old bytes must stay under 250-byte bound");
        assert_eq!(anchors.blobs_at(7, 750).len(), 2);

        // Under a 150-byte bound, retaining both blobs (or replacing a 100-byte
        // blob with a second 100-byte blob) exceeds the bound.
        let too_tight = InspectAnchorBounds {
            item_bound: INSPECT_ITEM_BOUND,
            payload_byte_bound: 150,
        };
        let err = read_resume_anchors_for_step_with_bounds(&blobs_reader, 750, too_tight)
            .expect_err("completed blobs above byte bound must return BoundExceeded");
        match err {
            InspectAnchorError::BoundExceeded(msg) => {
                assert!(
                    msg.contains("payload bytes"),
                    "error must name payload bytes: {msg}"
                );
            }
            other => panic!("expected BoundExceeded, got {other:?}"),
        }
    }

    #[test]
    fn r8_completed_multipart_later_steps_do_not_trigger_bound_exceeded() {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_CHUNK_V2, RECORD_KIND_FINAL_V2,
            STATE_RECORD_FORMAT_VERSION, STATE_RECORD_PAYLOAD,
        };
        let mut cov = coverage(&[("alpha", Some(0))], 1);
        cov.ring_ranks = BTreeMap::from([("r0".into(), 0)]);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r8_completed_multipart_later.mcap");
        {
            let mut w = cerulion_bag::BagWriter::create(
                &path,
                cerulion_bag::BagWriterConfig::default(),
                &[],
            )
            .expect("create bag");
            w.write_attachment(
                STATE_COVERAGE_ATTACHMENT,
                "application/json",
                0,
                0,
                serde_json::to_string(&cov).expect("ser cov").as_bytes(),
            )
            .expect("write cov");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                &serde_json::to_vec(&serde_json::json!({"rank": 0, "node_ids": ["alpha"]}))
                    .expect("serialize rank0"),
            )
            .expect("write rank0");
            let state_id = w.state_channel_id();
            let full_chunk = vec![0xAAu8; STATE_RECORD_PAYLOAD];
            let tail = vec![0xBBu8; 32];
            w.write_chunk(|c| {
                // Target step 750 completes cleanly.
                let target_rec = encode_record(
                    &StateRecordHeader {
                        run_id: 7,
                        step: 750,
                        node_idx: 0,
                        part: 0,
                        kind: RECORD_KIND_FINAL_V2,
                        len: tail.len() as u32,
                        rank: 0,
                        format_version: STATE_RECORD_FORMAT_VERSION,
                    },
                    &tail,
                );
                c.write_message(state_id, 0, 1_000, 1_000, &[&target_rec])?;
                // 20 completed 2-part checkpoints after target_step, well above
                // the injected item_bound of 4, while live later_steps never exceeds 1.
                for i in 0..20u64 {
                    let p0 = encode_record(
                        &StateRecordHeader {
                            run_id: 7,
                            step: 751 + i,
                            node_idx: 0,
                            part: 0,
                            kind: RECORD_KIND_CHUNK_V2,
                            len: full_chunk.len() as u32,
                            rank: 0,
                            format_version: STATE_RECORD_FORMAT_VERSION,
                        },
                        &full_chunk,
                    );
                    let p1 = encode_record(
                        &StateRecordHeader {
                            run_id: 7,
                            step: 751 + i,
                            node_idx: 0,
                            part: 1,
                            kind: RECORD_KIND_FINAL_V2,
                            len: tail.len() as u32,
                            rank: 0,
                            format_version: STATE_RECORD_FORMAT_VERSION,
                        },
                        &tail,
                    );
                    c.write_message(state_id, (1 + i * 2) as u32, 1_000, 1_000, &[&p0])?;
                    c.write_message(state_id, (2 + i * 2) as u32, 1_000, 1_000, &[&p1])?;
                }
                Ok(())
            })
            .expect("write records");
            w.finalize().expect("finalize");
        }
        let reader = BagReader::open(&path).expect("open");
        let tight = InspectAnchorBounds {
            item_bound: 4,
            payload_byte_bound: INSPECT_PAYLOAD_BYTE_BOUND,
        };
        let (anchors, _) = read_resume_anchors_for_step_with_bounds(&reader, 750, tight)
            .expect("completed multi-part later steps must release live budget and succeed");
        assert_eq!(anchors.facts.len(), 1);
        assert_eq!(anchors.facts[0].outcome, AnchorOutcome::Complete);
    }
}
