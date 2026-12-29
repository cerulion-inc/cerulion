// SPDX-License-Identifier: AGPL-3.0-only
//! Machine-readable JSON report for `cerulion bag info <BAG> --json`.
//!
//! Reports what a recording or Flashback capture contains, why and when it was
//! saved (when known), the file-level evidence behind each conclusion, whether
//! playing recorded messages, rerunning from the start, and resuming a saved
//! window are supported, the primary limiting reason (if any), one supported
//! next step, and an explicit list of unknowns that cannot be established from
//! the file alone.

use std::collections::BTreeMap;
use std::path::Path;

use cerulion_bag::{BagCompleteness, BagReader};
use cerulion_core::flashback::resim::{RecordedCoordination, UnreadableCoordination};
use cerulion_core::trace_ring::{RECORD_TYPE_STEP_BOUNDARY, TRACE_DISCARD_BIT};
use serde::{Deserialize, Serialize};

use crate::bag_cmd::{self, BagScan, CoverageReading, StateCoverageReading, StateRingsReading};
use crate::error::CliResult;

/// Version of the `cerulion bag info --json` output schema.
///
/// Bumped only when a field is removed or changes meaning; additive fields keep
/// the same version.
pub const REPORT_VERSION: u32 = 1;

/// Top-level JSON report printed by `cerulion bag info <BAG> --json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BagInfoReport {
    /// Schema version of this JSON report ([`REPORT_VERSION`]).
    pub report_version: u32,
    /// Cerulion version that produced this report.
    pub cerulion_version: String,
    /// Path to the inspected bag, as passed to the command.
    pub bag: String,
    /// High-level classification of the file.
    pub kind: BagKind,
    /// Whether the bag carries a readable MCAP summary footer.
    pub finalized: bool,
    /// File completeness classification.
    pub completeness: CompletenessReport,
    /// Basic frame, channel, and time-span summary.
    pub summary: BagSummaryReport,
    /// Why and when the window was captured (when known).
    pub trigger: TriggerReport,
    /// Concrete facts observed directly in the bag file, with their sources.
    pub evidence: Vec<EvidenceItem>,
    /// Distinct replayability assessments for playback, from-start rerun, and
    /// mid-run window resume.
    pub replayability: ReplayabilityReport,
    /// Primary reason limiting re-execution or playback, or `null` when the
    /// bag's applicable re-execution mode has no file-level blocker.
    pub limiting_reason: Option<LimitingReason>,
    /// One supported next step an operator or tool can take with this bag.
    pub next_step: NextStep,
    /// Facts that cannot be established from the bag file alone.
    pub unknowns: Vec<String>,
}

/// High-level bag classification.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum BagKind {
    /// A Flashback rolling-window capture carrying `__cerulion/flashback.json`.
    FlashbackCapture,
    /// A finalized recording without a Flashback capture manifest.
    Recording,
    /// Could not be classified (for example, an unfinalized bag with no
    /// readable attachment index).
    Unknown,
}

/// Machine-readable completeness status.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum CompletenessStatus {
    /// Finalized with a readable summary footer.
    Finalized,
    /// Unfinalized, truncated cleanly at a chunk boundary.
    TruncatedAtChunkBoundary,
    /// Unfinalized, with a torn tail.
    TornTail,
    /// Unfinalized and stream unreadable.
    Unreadable,
    /// Unfinalized (other completeness classification).
    NotFinalized,
}

/// File completeness report.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CompletenessReport {
    /// Machine-readable completeness status.
    pub status: CompletenessStatus,
    /// Human-readable completeness detail.
    pub detail: String,
}

/// Frame and channel summary.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BagSummaryReport {
    /// Total user frames counted across non-reserved channels, or `null` when
    /// the bag had no readable summary footer and frames were not scanned.
    pub total_frames: Option<u64>,
    /// Number of user topics declared in the bag, or `null` when unscanned.
    pub topic_count: Option<usize>,
    /// Longest single-channel wire-timestamp span in nanoseconds, if any.
    pub span_ns: Option<u64>,
    /// Count of per-channel backwards wire-timestamp steps, or `null` when unscanned.
    pub backwards_log_times: Option<u64>,
    /// Count of user frames whose wire header did not parse, or `null` when unscanned.
    pub headerless_frames: Option<u64>,
    /// Per-topic channel summaries in canonical topic order, or `null` when unscanned.
    pub channels: Option<Vec<ChannelSummaryReport>>,
}

/// Per-topic channel summary.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChannelSummaryReport {
    /// Topic name.
    pub topic: String,
    /// Declared or resolved schema name.
    pub schema_name: String,
    /// Recorded wire schema hash as `0x`-prefixed lowercase hex, if present.
    pub schema_hash: Option<String>,
    /// Recorded frames on this topic.
    pub frames: u64,
    /// Maximum served frame length in bytes.
    pub max_frame_len: usize,
    /// First wire timestamp seen on this channel in nanoseconds, if any.
    pub first_log_time_ns: Option<u64>,
    /// Last wire timestamp seen on this channel in nanoseconds, if any.
    pub last_log_time_ns: Option<u64>,
}

/// Whether a capture trigger is known, not applicable, or unknown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum TriggerStatus {
    /// At least one trigger cause was read from `__cerulion/flashback.json`.
    Known,
    /// Ordinary recording (not a triggered Flashback capture).
    NotApplicable,
    /// Trigger could not be established from the file.
    Unknown,
}

/// Clock domain of `trigger.timestamp_ns`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum TimestampClock {
    /// Recorder-local clock as stamped in `__cerulion/flashback.json`.
    RecorderClock,
    /// Timestamp is absent or clock domain cannot be established.
    Unknown,
}

/// One trigger cause from `__cerulion/flashback.json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TriggerCauseReport {
    /// Wire trigger kind (`manual`, `process_fault`, `monitor_verdict`,
    /// `panic_disable`, `run_vanished`, `estop`, `declared`, or unknown string).
    pub kind: String,
    /// Subject of the trigger (operator, node/rank, topic condition, etc.).
    pub subject: String,
    /// Trigger detail or operator note.
    pub detail: String,
}

/// Capture window bounds and coverage metrics from `__cerulion/flashback.json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaptureWindowReport {
    /// Capture sequence number within its recorder, if present.
    pub seq: Option<u64>,
    /// Whether the capture is pinned against retention eviction.
    pub pinned: Option<bool>,
    /// Claimed window floor timestamp (recorder clock, ns).
    pub floor_ns: Option<u64>,
    /// Earliest frame timestamp carried (recorder clock, ns), or `null` if empty.
    pub achieved_from_ns: Option<u64>,
    /// Capture closing timestamp (recorder clock, ns).
    pub ended_ns: Option<u64>,
    /// Claimed span in milliseconds.
    pub span_ms: Option<u64>,
    /// Achieved span in milliseconds.
    pub achieved_span_ms: Option<u64>,
    /// Coverage shortfall (`span_ms - achieved_span_ms`) in milliseconds.
    pub coverage_shortfall_ms: Option<u64>,
    /// Standing window span configured on the recorder, in milliseconds.
    pub window_span_ms: Option<u64>,
    /// Window byte ceiling in force, in bytes.
    pub window_cap_bytes: Option<u64>,
    /// Frames evicted by the byte ceiling during this capture.
    pub truncated_frames: Option<u64>,
    /// Tapped topics contributing zero frames to this capture.
    pub topics_with_no_frames: Option<u64>,
}

/// Trigger and capture-time report.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TriggerReport {
    /// Whether trigger information is known, not applicable, or unknown.
    pub status: TriggerStatus,
    /// Recorded trigger causes (empty when unknown or not applicable).
    pub causes: Vec<TriggerCauseReport>,
    /// Count of coalesced causes dropped due to cause-list cap, if stated.
    pub causes_dropped: Option<u64>,
    /// Whether `causes_dropped` is exact, if stated.
    pub causes_dropped_exact: Option<bool>,
    /// Trigger instant in nanoseconds when recorded (`null` when the manifest
    /// does not store a trigger instant; capture closing time is in `window.ended_ns`).
    pub timestamp_ns: Option<u64>,
    /// Clock domain of `timestamp_ns`.
    pub timestamp_clock: TimestampClock,
    /// Flashback window metrics when `__cerulion/flashback.json` decoded.
    pub window: Option<CaptureWindowReport>,
}

/// One piece of file-level evidence with its source.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EvidenceItem {
    /// Artifact or section where this fact was observed (for example
    /// `mcap_footer`, `graph.yaml`, `__cerulion/flashback.json`).
    pub source: String,
    /// Short machine-readable fact identifier.
    pub fact: String,
    /// Concise human-readable explanation of the observed fact.
    pub detail: String,
}

/// Three-valued capability assessment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum CapabilityStatus {
    /// File-level prerequisites for this mode are present.
    Supported,
    /// File-level evidence rules this mode out.
    Unsupported,
    /// File does not provide enough readable evidence to decide.
    Unknown,
}

/// Assessment of one replay mode.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModeAssessment {
    /// Whether this mode is supported, unsupported, or unknown.
    pub status: CapabilityStatus,
    /// Plain-language reason tied to the file's evidence.
    pub reason: String,
}

/// Distinct assessments for the three ways a recording can be used.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReplayabilityReport {
    /// Republishing recorded messages verbatim onto local shared memory
    /// (`cerulion bag play <BAG>`).
    pub play_recorded_messages: ModeAssessment,
    /// Re-executing the recorded graph from step 0
    /// (`cerulion bag play <BAG> --resim all`).
    pub rerun_from_start: ModeAssessment,
    /// Re-executing a mid-run saved window from an embedded checkpoint
    /// (`cerulion bag play <BAG> --resim all`).
    pub resume_saved_window: ModeAssessment,
}

/// Primary file-level blocker limiting replayability.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LimitingReason {
    /// Stable machine-readable reason code.
    pub code: String,
    /// Plain-language explanation of the limiting condition.
    pub message: String,
}

/// Recommended next action category.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum NextStepAction {
    /// Re-execute and verify the recorded graph against workspace builds.
    ResimVerify,
    /// Re-execute the recorded graph without `--verify` (e.g. when `--verify`
    /// is refused on a single unproven boundary-only step).
    Resim,
    /// Play recorded frames onto local shared memory.
    PlayRecordedMessages,
    /// Use a compatible Cerulion build or migrate/split the bag to fit this
    /// reader's limits (the file is intact; do not discard or re-record it).
    UpgradeOrMigrate,
    /// Capture a new finalized recording.
    ReRecord,
}

/// One concrete, supported next step for this bag.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NextStep {
    /// Machine-readable action kind.
    pub action: NextStepAction,
    /// Ready-to-run CLI command, or `null` when no command applies to this file.
    pub command: Option<String>,
    /// Short explanation of what the next step does.
    pub summary: String,
}

// ---------------------------------------------------------------------------
// Internal reading shapes (pure inputs to `evaluate_bag_info`)
// ---------------------------------------------------------------------------

/// Full read shape of `__cerulion/flashback.json` for JSON inspection.
///
/// Every field is optional with `#[serde(default)]` so older manifests without
/// newer fields and newer manifests with extra fields both decode cleanly.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
pub struct FlashbackManifestFull {
    #[serde(default)]
    pub version: Option<u32>,
    #[serde(default)]
    pub seq: Option<u64>,
    #[serde(default)]
    pub pinned: Option<bool>,
    #[serde(default)]
    pub recorder: Option<String>,
    #[serde(default)]
    pub frames: Option<u64>,
    #[serde(default)]
    pub span_ms: Option<u64>,
    #[serde(default)]
    pub achieved_span_ms: Option<u64>,
    #[serde(default)]
    pub coverage_shortfall_ms: Option<u64>,
    #[serde(default)]
    pub floor_ns: Option<u64>,
    #[serde(default)]
    pub achieved_from_ns: Option<u64>,
    #[serde(default)]
    pub ended_ns: Option<u64>,
    #[serde(default)]
    pub topics_with_no_frames: Option<u64>,
    #[serde(default)]
    pub window_span_ms: Option<u64>,
    #[serde(default)]
    pub window_cap_bytes: Option<u64>,
    #[serde(default)]
    pub truncated_frames: Option<u64>,
    #[serde(default)]
    pub headerless_frames: Option<u64>,
    #[serde(default)]
    pub causes: Vec<FlashbackCauseRaw>,
    #[serde(default)]
    pub causes_dropped: Option<u64>,
    #[serde(default)]
    pub causes_dropped_exact: Option<bool>,
    #[serde(default)]
    pub anchor: Option<FlashbackAnchorRaw>,
    #[serde(default)]
    pub handoff: Option<FlashbackHandoffRaw>,
}

/// One element of `causes[]` in `__cerulion/flashback.json`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
pub struct FlashbackCauseRaw {
    #[serde(default)]
    pub kind: String,
    #[serde(default)]
    pub subject: String,
    #[serde(default)]
    pub detail: String,
}

/// The `anchor` object inside `__cerulion/flashback.json`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
pub struct FlashbackAnchorRaw {
    #[serde(default)]
    pub embedded: Option<bool>,
    #[serde(default)]
    pub step: Option<u64>,
    #[serde(default)]
    pub nodes: Option<u64>,
    /// Number of complete node anchors embedded (the writer emits a count, not a boolean).
    #[serde(default)]
    pub complete: Option<u64>,
    #[serde(default)]
    pub records: Option<u64>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub resimmable: Option<bool>,
    #[serde(default)]
    pub resim_covered_through_ns: Option<u64>,
    #[serde(default)]
    pub resimmable_reason: Option<String>,
}

impl FlashbackAnchorRaw {
    /// Whether the embedded anchor covers every node it declares (`complete >= nodes`).
    /// Returns `None` when the manifest does not supply enough counts to judge.
    #[must_use]
    pub fn is_complete(&self) -> Option<bool> {
        match (self.complete, self.nodes) {
            (Some(complete), Some(nodes)) => Some(complete >= nodes),
            (Some(0), None) => Some(false),
            _ => None,
        }
    }
}

/// The `handoff` object inside `__cerulion/flashback.json`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
pub struct FlashbackHandoffRaw {
    #[serde(default)]
    pub graph: Option<String>,
    #[serde(default)]
    pub trace: Option<String>,
    #[serde(default)]
    pub state_plane: Option<String>,
}

/// Decoded state of `__cerulion/flashback.json`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FlashbackFullReading {
    /// Finalized bag with no `__cerulion/flashback.json` attachment.
    Absent,
    /// Attachment index could not be read (unfinalized bag).
    IndexUnreadable,
    /// Attachment present but invalid JSON.
    Malformed(String),
    /// Attachment decoded.
    Present(Box<FlashbackManifestFull>),
}

/// Decoded state of `graph.yaml`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GraphAttachmentReading {
    /// Finalized bag with no `graph.yaml` attachment.
    Absent,
    /// Attachment index could not be read (unfinalized bag).
    IndexUnreadable,
    /// Present, UTF-8, and parses cleanly as a Cerulion graph.
    Valid {
        /// Number of ROS 2 entries embedded in the graph.
        ros2_entries: usize,
    },
    /// Present, but non-UTF-8 or failed graph parsing.
    Invalid(String),
}

/// Summary of the `__cerulion/scheduler_trace` channel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TraceReading {
    /// Bag is not finalized so the trace could not be walked.
    IndexUnreadable,
    /// Trace walk succeeded.
    Present {
        /// Total trace records carried.
        records: u64,
        /// Departure (fault) boundary records in the trace.
        departure_records: u64,
        /// First step-boundary step per worker rank.
        rank_first_steps: BTreeMap<u32, u64>,
        /// Last step-boundary target timestamp (ns) per worker rank.
        rank_last_boundary_target_ns: BTreeMap<u32, u64>,
    },
    /// Trace contains a record rejected by replay's rank or record-type rules.
    Invalid(String),
    /// Trace walk returned a read error.
    Unreadable(String),
}

/// Summary of worker trace manifests (`__cerulion/trace_manifest_rank<N>.json`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TraceManifestsReading {
    /// Bag is not finalized so attachments could not be read.
    IndexUnreadable,
    /// No worker trace manifest attachment is present (excluding the `u32::MAX`
    /// departure sentinel).
    Missing,
    /// One or more trace manifest attachments are invalid (non-integer rank,
    /// duplicate rank, or invalid JSON).
    Invalid(String),
    /// Worker ranks are not contiguous `0..=max`.
    Gap {
        /// First missing rank in `0..=max`.
        missing_rank: u32,
        /// Present worker ranks, ascending.
        present: Vec<u32>,
    },
    /// Contiguous, valid worker trace manifests `0..=k-1`.
    Valid {
        /// Contiguous worker ranks, ascending.
        worker_ranks: Vec<u32>,
    },
}

/// Per-frame playback validation summary for descriptor-bearing channels.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FrameValiditySummary {
    /// Whether frames were inspected on disk (false in pure unit tests that
    /// construct `BagInfoInputs` directly).
    pub checked: bool,
    /// Number of descriptor-bearing user frames that pass `bag play` ingress
    /// validation (wire header, declared size, and channel schema hash).
    pub valid_frames: u64,
    /// Number of descriptor-bearing user frames rejected by `bag play` ingress
    /// validation.
    pub rejected_frames: u64,
    /// Number of descriptor-bearing channels with at least one valid frame.
    pub valid_channels: usize,
}

/// Result of verifying mid-run checkpoint records via replay's anchor reader
/// and restore planner (`replay_state::read_resume_anchors` + `plan_restore`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum AnchorCheckReading {
    /// Anchor records were not checked (for example, bag starts at step 0, is
    /// not finalized, or inputs were constructed directly in a unit test).
    #[default]
    Unchecked,
    /// Replay's anchor reader and restore planner confirmed complete anchors
    /// at `anchor_step` for every executed node in the retained trace.
    Verified {
        /// Verified checkpoint step (`first_step - 1`).
        anchor_step: u64,
        /// Number of executed nodes restored from the anchor.
        restored_nodes: usize,
    },
    /// Replay's anchor reader or restore planner refused the checkpoint.
    Refused(String),
    /// Checkpoint / mid-run resume eligibility cannot be established from
    /// inspection alone (for example, `node_external` is absent from
    /// `__cerulion/recorder.json` and a recorded topic has loss, or a
    /// mid-run list exceeds `INSPECT_ITEM_BOUND`).
    Unknown {
        /// Machine-readable limiting reason code (`driver_stamp_missing` or
        /// `inspection_bound_exceeded`).
        code: String,
        /// Human-readable explanation.
        reason: String,
    },
}

/// Unproven boundary-only final step on a single-worker capture (no non-boundary
/// work recorded on `step` and no recorded successor cut).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnprovenFinalStep {
    /// The unproven final boundary step.
    pub step: u64,
    /// The previous proven boundary step, if any (`None` means 0 proven steps,
    /// which replay refuses with `CaptureNoProvenSteps`).
    pub previous_step: Option<u64>,
}

/// All facts extracted from a bag, fed into [`evaluate_bag_info`].
#[derive(Debug, Clone)]
pub struct BagInfoInputs {
    /// Path string as supplied by the caller.
    pub bag_path: String,
    /// Whether the caller-supplied path is valid UTF-8 (non-UTF-8 paths cannot
    /// be represented faithfully in a shell command without lossy substitution).
    pub bag_path_utf8: bool,
    /// Pre-scan summary.
    pub scan: BagScan,
    /// Whether copied capture metadata attachments describe this file or a
    /// source capture (sliced/migrated bag).
    pub capture_scope: bag_cmd::CaptureMetadataScope,
    /// Per-frame playback validity summary for descriptor-bearing channels.
    pub frame_validity: FrameValiditySummary,
    /// Machine-readable completeness status.
    pub completeness_status: CompletenessStatus,
    /// Full Flashback manifest reading.
    pub flashback: FlashbackFullReading,
    /// Record coverage manifest reading.
    pub coverage: CoverageReading,
    /// State coverage manifest reading.
    pub state_coverage: StateCoverageReading,
    /// State rings decision reading from `__cerulion/run.json`.
    pub state_rings: StateRingsReading,
    /// Embedded `graph.yaml` reading.
    pub graph: GraphAttachmentReading,
    /// Recorded coordination contract from `__cerulion/recorder.json`.
    pub coordination: Option<RecordedCoordination>,
    /// Recorder contract refusal from `replay_cmd::read_recorder_info` /
    /// `newer_recording_refusal` (e.g. `trace_format` too new or invalid).
    pub recorder_refusal: Option<String>,
    /// Scheduler trace channel reading.
    pub trace: TraceReading,
    /// Worker trace manifest attachments reading.
    pub trace_manifests: TraceManifestsReading,
    /// Mid-run checkpoint verification result via replay's anchor reader and
    /// restore planner.
    pub anchor_check: AnchorCheckReading,
    /// Single-worker capture unproven boundary-only final step, if any.
    pub unproven_final_step: Option<UnprovenFinalStep>,
    /// Bytes of non-v1 user frames on topics in `scan.earlier_hash_topics` that
    /// `RecordedMessages::from_reader` must materialize in memory during resim
    /// (against `LEGACY_UPGRADE_CAP_BYTES`).
    pub earlier_hash_remap_bytes: u64,
    /// Refusal from replay's bag-only pre-execution validation gates
    /// (`validate_env_attachment`, `classify_topics`, `build_rank_plans`,
    /// `validate_recording_consistency`, `validate_stop_records`, free-run
    /// neutral prepare budgets, etc.).
    pub resim_precheck_refusal: Option<String>,
    /// Workspace-dependent uncertainty for neutral replay (for example,
    /// `node_external` is absent in `recorder.json` and a free-run neutral
    /// prepare refusal depends on which nodes the workspace marks external):
    /// `(limiting_reason_code, message)`.
    pub resim_neutral_unknown: Option<(String, String)>,
    /// Refusal that applies only to `--resim all --verify` (while neutral
    /// `--resim all` succeeds), e.g. `CaptureNoProvenSteps`.
    pub verify_only_refusal: Option<String>,
    /// Set when `--resim all --verify` depends on workspace node metadata
    /// (free-run read-identity feed admission), so `--verify` is not
    /// recommended while neutral `--resim all` is unaffected.
    pub verify_only_unknown: Option<String>,
    /// Whether `__cerulion/recorder.json` omitted `node_external` (driver
    /// classification then depends on the workspace build being replayed).
    pub driver_stamp_absent: bool,
}

fn is_reader_limit_bag_error(err: &cerulion_bag::BagError) -> bool {
    matches!(
        err,
        cerulion_bag::BagError::UnsupportedWireHeader { .. }
            | cerulion_bag::BagError::LegacyUpgrade { .. }
            | cerulion_bag::BagError::Compression {
                kind: cerulion_bag::CompressionErrorKind::LimitExceeded
                    | cerulion_bag::CompressionErrorKind::Unsupported,
                ..
            }
    )
}

fn unfinalized_scan(completeness: String) -> BagScan {
    BagScan {
        channels: Vec::new(),
        total_frames: 0,
        backwards_log_times: 0,
        headerless_frames: 0,
        legacy_wire_header_topics: Vec::new(),
        legacy_passthrough_frames: 0,
        legacy_upgrade_bytes: 0,
        earlier_hash_topics: Vec::new(),
        earlier_hash_unmatched: Vec::new(),
        span_ns: None,
        completeness,
        finalized: false,
    }
}

/// Inspect a bag on disk and build a structured [`BagInfoReport`].
pub fn bag_info_report(path: &Path, schemas_dir: Option<&Path>) -> CliResult<BagInfoReport> {
    let reader = std::sync::Arc::new(bag_cmd::open_bag(path)?);
    // Run `reader.completeness()` BEFORE `scan_bag`: a bag with a readable
    // footer and a corrupted compressed/uncompressed chunk would otherwise fail
    // inside `scan_bag` with exit 1 instead of producing a torn-tail JSON report.
    // Typed reader limits (`UnsupportedWireHeader`, `LegacyUpgrade`,
    // compression `LimitExceeded` / `Unsupported`) propagate out with the exact
    // same error text and exit code as human `bag info`, rather than returning
    // a partial JSON report.
    let (mut scan, completeness_status) = match reader.completeness() {
        Ok(BagCompleteness::Finalized) if reader.has_readable_footer() => {
            match bag_cmd::scan_bag(&reader, path) {
                Ok(s) if s.finalized => (s, CompletenessStatus::Finalized),
                Ok(mut s) => {
                    s.finalized = false;
                    (s, CompletenessStatus::NotFinalized)
                }
                Err(e) => return Err(e),
            }
        }
        Ok(BagCompleteness::Finalized) => (
            unfinalized_scan("NOT FINALIZED - no readable summary footer".to_string()),
            CompletenessStatus::NotFinalized,
        ),
        Ok(BagCompleteness::TruncatedAtChunkBoundary) => (
            unfinalized_scan(
                "TRUNCATED at a chunk boundary - the recorder never finalized it".to_string(),
            ),
            CompletenessStatus::TruncatedAtChunkBoundary,
        ),
        // A reader limit only fails `bag info` when the bag has a readable
        // footer, because only then does `scan_bag` walk the frames. Without a
        // footer, human `bag info` reports the completeness state and exits 0,
        // so the JSON report does the same instead of failing.
        Ok(BagCompleteness::TornTail(e)) if is_reader_limit_bag_error(&e) => {
            if reader.has_readable_footer() {
                bag_cmd::scan_bag(&reader, path)?;
                return Err(bag_cmd::bag_err(path, "cannot walk the frames of bag", e));
            }
            (
                unfinalized_scan(format!("TORN TAIL ({e})")),
                CompletenessStatus::TornTail,
            )
        }
        Err(e) if is_reader_limit_bag_error(&e) => {
            if reader.has_readable_footer() {
                bag_cmd::scan_bag(&reader, path)?;
                return Err(bag_cmd::bag_err(path, "cannot walk the frames of bag", e));
            }
            (
                unfinalized_scan(format!("UNREADABLE ({e})")),
                CompletenessStatus::Unreadable,
            )
        }
        Ok(BagCompleteness::TornTail(e)) => (
            unfinalized_scan(format!("TORN TAIL ({e})")),
            CompletenessStatus::TornTail,
        ),
        Ok(other) => (
            unfinalized_scan(format!("{other:?}")),
            CompletenessStatus::NotFinalized,
        ),
        Err(e) => (
            unfinalized_scan(format!("UNREADABLE ({e})")),
            CompletenessStatus::Unreadable,
        ),
    };

    let capture_scope = bag_cmd::CaptureMetadataScope::read(&reader);
    let catalog = reader.schema_catalog();
    if scan.finalized {
        bag_cmd::apply_earlier_hashes(&mut scan, &reader, catalog.as_ref(), schemas_dir);
        let walker = crate::topic_cmd::local_walker_from_workspace(schemas_dir);
        for channel in &mut scan.channels {
            if channel.schema_name == bag_cmd::ATTACH_SCHEMA_NAME {
                let reading = bag_cmd::resolve_schema(&walker, catalog.as_ref(), channel);
                if let Some(resolved) = reading.name() {
                    channel.schema_name = resolved.to_string();
                }
            }
        }
    }

    let flashback = read_flashback_full(&reader, scan.finalized);
    let coverage = bag_cmd::read_record_coverage(&reader, scan.finalized);
    let state_coverage = bag_cmd::read_state_coverage(&reader, scan.finalized);
    let state_rings = bag_cmd::read_state_rings(&reader, scan.finalized);
    let (graph, mut parsed_graph) = read_graph_attachment(&reader, scan.finalized);
    if let Some(cfg) = parsed_graph.as_mut() {
        // Match `replay_cmd.rs` step 4: lift `ros2:` entries out before
        // `DriverStamp::admit`, `classify_topics`, and `precheck_bag_for_resim`.
        let _ = cfg.take_ros2_nodes();
    }
    let (coordination, mut recorder_refusal, trace_format, mut recorder_info, driver_stamp) =
        read_recorder_contract(&reader, path, scan.finalized);
    let driver_stamp_absent = scan.finalized
        && matches!(
            driver_stamp,
            crate::replay_engine::RecordedDriverStamp::Absent
        );
    // Match `replay_cmd.rs` step 6b: admit `node_external` against the parsed
    // embedded graph (below the trace_format / unknown_coordination version gate).
    if recorder_refusal.is_none() {
        if let Some(ref cfg) = parsed_graph {
            match crate::replay_engine::DriverStamp::admit(driver_stamp, cfg) {
                Ok(admitted) => {
                    if let Some(info) = recorder_info.as_mut() {
                        info.driver_stamp = admitted;
                    }
                }
                Err(e) => {
                    recorder_refusal = Some(e.to_string());
                }
            }
        }
    }
    let (trace_manifests, rank_node_ids) = read_trace_manifests(&reader, scan.finalized);
    let (trace, _executed_nodes, unproven_final_step) = read_trace_summary(
        &reader,
        scan.finalized,
        rank_node_ids.as_deref(),
        coordination.as_ref(),
        trace_format,
    );

    let (frame_validity, earlier_hash_remap_bytes) = if scan.finalized {
        read_frame_validity(&reader, &scan)
    } else {
        (FrameValiditySummary::default(), 0)
    };
    let legacy_materializes = scan.legacy_upgrade_bytes > 0 || earlier_hash_remap_bytes > 0;

    let mut resim_precheck_refusal = None;
    let mut resim_neutral_unknown = None;
    let mut verify_only_refusal = None;
    let mut verify_only_unknown = None;
    let mut anchor_check = AnchorCheckReading::Unchecked;

    if scan.finalized {
        // Match `replay_cmd.rs` step 6: `__cerulion/env.json`, if present, must
        // be a JSON object.
        if let Err(e) = crate::replay_cmd::validate_env_attachment(&reader, path) {
            resim_precheck_refusal = Some(e.to_string());
        }
    }

    // Run replay's bag-only precheck even when legacy materialization is
    // required (`legacy_materializes`): passing `legacy_materializes` as
    // `skip_frame_materialization` avoids calling `reader.user_frames()` /
    // `RecordedMessages::from_reader_for_inspect` while still surfacing every
    // independent non-materializing refusal (record health, missing checkpoints,
    // invalid step boundaries, bad stop records, multi-worker free-run resume,
    // and free-run neutral read-log budgets) as `unsupported`.
    if scan.finalized && recorder_refusal.is_none() && resim_precheck_refusal.is_none() {
        if let (Some(cfg), Some(rank_tables)) = (parsed_graph.as_ref(), rank_node_ids.as_deref()) {
            if let Some(rank0_ids) = rank_tables.first() {
                if matches!(trace, TraceReading::Present { .. }) {
                    let record_health = match crate::replay_cmd::read_record_health(&reader, path) {
                        Ok(h) => h,
                        Err(e) => {
                            resim_precheck_refusal = Some(e.to_string());
                            crate::replay_engine::RecordHealthReport::Absent
                        }
                    };
                    if resim_precheck_refusal.is_none() {
                        let cov_ref = match &coverage {
                            CoverageReading::Present(c) => Some(c),
                            _ => None,
                        };
                        let precheck = crate::replay_engine::precheck_bag_for_resim(
                            &reader,
                            cfg,
                            rank0_ids,
                            recorder_info.as_ref(),
                            &record_health,
                            cov_ref,
                            legacy_materializes,
                        );
                        if let Some((code, reason)) = precheck.resume_unknown {
                            anchor_check = AnchorCheckReading::Unknown { code, reason };
                        } else if let Some((anchor_step, restored_nodes)) = precheck.anchor_verified
                        {
                            anchor_check = AnchorCheckReading::Verified {
                                anchor_step,
                                restored_nodes,
                            };
                        } else if let Some(why) = precheck.resume_refusal {
                            anchor_check = AnchorCheckReading::Refused(why);
                        }
                        resim_precheck_refusal = precheck.refusal;
                        resim_neutral_unknown = precheck.neutral_unknown;
                        verify_only_refusal = precheck.verify_only_refusal;
                        verify_only_unknown = precheck.verify_only_unknown;
                    }
                }
            }
        }
    }

    Ok(evaluate_bag_info(BagInfoInputs {
        bag_path: path.display().to_string(),
        bag_path_utf8: path.to_str().is_some(),
        scan,
        capture_scope,
        frame_validity,
        completeness_status,
        flashback,
        coverage,
        state_coverage,
        state_rings,
        graph,
        coordination,
        recorder_refusal,
        trace,
        trace_manifests,
        anchor_check,
        unproven_final_step,
        earlier_hash_remap_bytes,
        resim_precheck_refusal,
        resim_neutral_unknown,
        verify_only_refusal,
        verify_only_unknown,
        driver_stamp_absent,
    }))
}

/// Inspect a bag on disk and render its pretty-printed JSON report (with a
/// trailing newline).
pub fn bag_info_json(path: &Path, schemas_dir: Option<&Path>) -> CliResult<String> {
    let report = bag_info_report(path, schemas_dir)?;
    let mut text = serde_json::to_string_pretty(&report).map_err(|e| {
        crate::error::CliError::Validation(format!("failed to serialize bag info JSON: {e}"))
    })?;
    text.push('\n');
    Ok(text)
}

fn read_flashback_full(reader: &BagReader, finalized: bool) -> FlashbackFullReading {
    if !finalized {
        return FlashbackFullReading::IndexUnreadable;
    }
    match reader.attachment(cerulion_bagd::FLASHBACK_ATTACHMENT) {
        Ok(Some(att)) => match serde_json::from_slice::<FlashbackManifestFull>(&att.data) {
            Ok(m) => FlashbackFullReading::Present(Box::new(m)),
            Err(e) => FlashbackFullReading::Malformed(e.to_string()),
        },
        Ok(None) => FlashbackFullReading::Absent,
        Err(e) => {
            tracing::debug!(
                attachment = cerulion_bagd::FLASHBACK_ATTACHMENT,
                error = %e,
                "bag info --json: could not read attachment index for flashback manifest"
            );
            FlashbackFullReading::IndexUnreadable
        }
    }
}

fn read_graph_attachment(
    reader: &BagReader,
    finalized: bool,
) -> (
    GraphAttachmentReading,
    Option<cerulion_core::graph::GraphConfig>,
) {
    if !finalized {
        return (GraphAttachmentReading::IndexUnreadable, None);
    }
    match reader.attachment(cerulion_bagd::GRAPH_YAML_ATTACHMENT) {
        Ok(Some(att)) => match std::str::from_utf8(&att.data) {
            Ok(yaml) => match cerulion_core::graph::parse_recorded_graph(
                yaml,
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
            ) {
                Ok(config) => match cerulion_core::graph::validate_graph(&config) {
                    Ok(()) => {
                        let ros2_entries = config.ros2_nodes().count();
                        (GraphAttachmentReading::Valid { ros2_entries }, Some(config))
                    }
                    Err(e) => (
                        GraphAttachmentReading::Invalid(format!("graph failed validation: {e}")),
                        None,
                    ),
                },
                Err(e) => (GraphAttachmentReading::Invalid(e.to_string()), None),
            },
            Err(e) => (
                GraphAttachmentReading::Invalid(format!("graph.yaml is not valid UTF-8: {e}")),
                None,
            ),
        },
        Ok(None) => (GraphAttachmentReading::Absent, None),
        Err(e) => {
            tracing::debug!(
                attachment = cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                error = %e,
                "bag info --json: could not read attachment index for graph.yaml"
            );
            (GraphAttachmentReading::IndexUnreadable, None)
        }
    }
}

fn read_recorder_contract(
    reader: &BagReader,
    bag_path: &Path,
    finalized: bool,
) -> (
    Option<RecordedCoordination>,
    Option<String>,
    u32,
    Option<crate::replay_engine::RecorderInfo>,
    crate::replay_engine::RecordedDriverStamp,
) {
    use cerulion_core::trace_ring::SUPPORTED_TRACE_FORMAT;

    if !finalized {
        return (
            None,
            None,
            1,
            None,
            crate::replay_engine::RecordedDriverStamp::Absent,
        );
    }
    match crate::replay_cmd::read_recorder_info(reader, bag_path) {
        Err(e) => (
            None,
            Some(e.to_string()),
            1,
            None,
            crate::replay_engine::RecordedDriverStamp::Absent,
        ),
        Ok(rec) => {
            let trace_format = rec.info.as_ref().map_or(1, |i| i.trace_format);
            let cerulion_version = rec
                .info
                .as_ref()
                .and_then(|i| i.cerulion_version.as_deref());
            let coord = if let Some(ref unknown) = rec.unknown_coordination {
                Some(RecordedCoordination::Unreadable(
                    UnreadableCoordination::UnknownStamp(unknown.clone()),
                ))
            } else {
                match rec.info.as_ref().and_then(|i| i.coordination) {
                    Some(crate::replay_engine::CoordinationMode::FreeRun) => {
                        Some(RecordedCoordination::FreeRun)
                    }
                    Some(crate::replay_engine::CoordinationMode::Lockstep) => {
                        Some(RecordedCoordination::Lockstep { stamped: true })
                    }
                    None => Some(RecordedCoordination::Lockstep { stamped: false }),
                }
            };
            let refusal = crate::replay_cmd::newer_recording_refusal(
                trace_format,
                SUPPORTED_TRACE_FORMAT,
                rec.unknown_coordination.as_deref(),
                cerulion_version,
            )
            .map(|e| e.to_string());
            (coord, refusal, trace_format, rec.info, rec.driver_stamp)
        }
    }
}

fn read_trace_summary(
    reader: &std::sync::Arc<BagReader>,
    finalized: bool,
    rank_node_ids: Option<&[Vec<String>]>,
    coordination: Option<&RecordedCoordination>,
    trace_format: u32,
) -> (TraceReading, Vec<String>, Option<UnprovenFinalStep>) {
    use cerulion_core::trace_ring::{
        classify_trace_record, RECORD_TYPE_FIRE, RECORD_TYPE_NODE_STOP, RECORD_TYPE_READ_OUTCOME,
        SUPPORTED_TRACE_FORMAT,
    };

    if !finalized {
        return (TraceReading::IndexUnreadable, Vec::new(), None);
    }
    let iter = match reader.trace_records() {
        Ok(it) => it,
        Err(e) => return (TraceReading::Unreadable(e.to_string()), Vec::new(), None),
    };
    let rank_node_counts: Option<Vec<usize>> =
        rank_node_ids.map(|tables| tables.iter().map(Vec::len).collect());
    let mut records = 0u64;
    let mut departure_records = 0u64;
    let mut rank_first_steps: BTreeMap<u32, u64> = BTreeMap::new();
    let mut rank_last_boundary_target_ns: BTreeMap<u32, u64> = BTreeMap::new();
    let mut executed_nodes: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    for item in iter {
        let rec = match item {
            Ok(r) => r,
            Err(e) => return (TraceReading::Unreadable(e.to_string()), Vec::new(), None),
        };
        records += 1;
        if rec.is_departure_boundary() {
            departure_records += 1;
            continue;
        }
        if let Some(counts) = rank_node_counts.as_deref() {
            if let Some(fault) = classify_trace_record(&rec, counts) {
                return (
                    TraceReading::Invalid(fault.detail(SUPPORTED_TRACE_FORMAT)),
                    Vec::new(),
                    None,
                );
            }
        } else {
            match rec.record_type {
                RECORD_TYPE_FIRE
                | RECORD_TYPE_STEP_BOUNDARY
                | RECORD_TYPE_READ_OUTCOME
                | RECORD_TYPE_NODE_STOP => {}
                0 => {
                    return (
                        TraceReading::Invalid(
                            "scheduler trace contains a zeroed record (record_type 0)".to_string(),
                        ),
                        Vec::new(),
                        None,
                    );
                }
                other => {
                    return (
                        TraceReading::Invalid(format!(
                            "scheduler trace contains unsupported record_type {other}"
                        )),
                        Vec::new(),
                        None,
                    );
                }
            }
        }
        let rank = rec.reserved & !TRACE_DISCARD_BIT;
        if rec.record_type == RECORD_TYPE_FIRE {
            if let Some(node_id) = rank_node_ids
                .and_then(|tables| tables.get(rank as usize))
                .and_then(|ids| ids.get(rec.node_idx as usize))
            {
                executed_nodes.insert(node_id.clone());
            }
        }
        if rec.record_type == RECORD_TYPE_STEP_BOUNDARY && rank_node_ids.is_some() {
            rank_first_steps.entry(rank).or_insert(rec.step);
            rank_last_boundary_target_ns.insert(rank, rec.fire_time_ns);
        }
    }

    let mut unproven_final_step = None;
    if !rank_first_steps.is_empty() {
        // Only derive `rank_count` from validated contiguous trace manifests.
        // Never size per-rank vectors or lockstep loops from an unvalidated
        // trace record's `reserved` rank field: when manifests are missing or
        // invalid, the manifest gate already blocks resim.
        if let Some(tables) = rank_node_ids {
            let rank_count = tables.len().max(1);
            let coord_mode = match coordination {
                Some(RecordedCoordination::FreeRun) => {
                    crate::replay_engine::CoordinationMode::FreeRun
                }
                _ => crate::replay_engine::CoordinationMode::Lockstep,
            };
            let window_heads_format = (trace_format
                >= crate::replay_engine::WINDOW_HEADS_MIN_TRACE_FORMAT)
                .then_some(trace_format);
            let recorded_trace =
                crate::replay_engine::RecordedTrace::new(std::sync::Arc::clone(reader));
            match crate::replay_engine::validate_step_boundaries(
                &recorded_trace,
                rank_count,
                coord_mode,
                window_heads_format,
            ) {
                Ok(walk) => {
                    if let Some((_, had_successor)) =
                        crate::replay_engine::capture_coverage_claim(reader)
                    {
                        if !had_successor {
                            if let Some(tail) = walk.boundary_only_final_step {
                                unproven_final_step = Some(UnprovenFinalStep {
                                    step: tail.step,
                                    previous_step: tail.previous.map(|b| b.step),
                                });
                            }
                        }
                    }
                }
                Err(e) => {
                    return (TraceReading::Invalid(e.to_string()), Vec::new(), None);
                }
            }
        }
    }

    (
        TraceReading::Present {
            records,
            departure_records,
            rank_first_steps,
            rank_last_boundary_target_ns,
        },
        executed_nodes.into_iter().collect(),
        unproven_final_step,
    )
}

/// Validate descriptor-bearing user frames against the same wire-header,
/// declared-size, and schema-hash rules `cerulion bag play` enforces on ingress.
fn read_frame_validity(reader: &BagReader, scan: &BagScan) -> (FrameValiditySummary, u64) {
    use cerulion_core::wire::{WireHeader, V1_HEADER_SIZE};
    use std::collections::BTreeSet;

    if !scan.finalized {
        return (FrameValiditySummary::default(), 0);
    }
    let expected_hashes: BTreeMap<&str, (u64, bool)> = scan
        .channels
        .iter()
        .filter_map(|c| {
            c.schema_hash.map(|h| {
                (
                    c.topic.as_str(),
                    (h, bag_cmd::is_refused_rcp_command_channel(c)),
                )
            })
        })
        .collect();
    if expected_hashes.is_empty() {
        return (
            FrameValiditySummary {
                checked: true,
                ..Default::default()
            },
            0,
        );
    }
    let legacy_topics: BTreeSet<&str> = scan
        .legacy_wire_header_topics
        .iter()
        .map(String::as_str)
        .collect();
    let earlier_hash_topics: BTreeSet<&str> = scan
        .earlier_hash_topics
        .iter()
        .map(String::as_str)
        .collect();

    let Ok(mut walk) = reader.user_frames_as_recorded() else {
        return (FrameValiditySummary::default(), 0);
    };

    let mut channel_hash: BTreeMap<u16, Option<(u64, bool, bool, bool)>> = BTreeMap::new();
    let mut valid_channels: BTreeSet<u16> = BTreeSet::new();
    let mut valid_frames = 0u64;
    let mut rejected_frames = 0u64;
    let mut earlier_hash_remap_bytes = 0u64;

    while let Ok(Some((channel_id, span))) = walk.next_user_frame() {
        let info = *channel_hash.entry(channel_id).or_insert_with(|| {
            let topic = walk.topic(channel_id);
            expected_hashes.get(topic).map(|&(hash, is_rcp_refused)| {
                let is_v1 = legacy_topics.contains(topic);
                let is_earlier_remap = !is_v1 && earlier_hash_topics.contains(topic);
                (hash, is_v1, is_earlier_remap, is_rcp_refused)
            })
        });
        let Some((expected_hash, is_v1, is_earlier_remap, is_rcp_refused)) = info else {
            continue;
        };
        if is_earlier_remap {
            earlier_hash_remap_bytes = earlier_hash_remap_bytes.saturating_add(span.len as u64);
        }
        if is_rcp_refused {
            continue;
        }
        let frame = reader.frame(&span);
        let is_valid = if is_v1 && frame.len() >= V1_HEADER_SIZE {
            let declared = u32::from_le_bytes(frame[8..12].try_into().expect("4 bytes")) as usize;
            let grow = WireHeader::SIZE - V1_HEADER_SIZE;
            if declared >= V1_HEADER_SIZE
                && declared <= frame.len()
                && u32::try_from(frame.len().saturating_add(grow)).is_ok()
            {
                let hash = u64::from_le_bytes(frame[0..8].try_into().expect("8 bytes"));
                declared == frame.len() && hash == expected_hash
            } else {
                WireHeader::read_from_buf(frame).is_some_and(|h| {
                    h.total_size as usize == frame.len() && h.schema_hash == expected_hash
                })
            }
        } else {
            WireHeader::read_from_buf(frame).is_some_and(|h| {
                h.total_size as usize == frame.len() && h.schema_hash == expected_hash
            })
        };

        if is_valid {
            valid_frames += 1;
            valid_channels.insert(channel_id);
        } else {
            rejected_frames += 1;
        }
    }

    (
        FrameValiditySummary {
            checked: true,
            valid_frames,
            rejected_frames,
            valid_channels: valid_channels.len(),
        },
        earlier_hash_remap_bytes,
    )
}

/// Mirror `replay_cmd::load_trace_manifests`'s file-level contract:
/// non-empty worker ranks (excluding `DEPARTURE_RING_RANK`), valid integer rank
/// suffixes, no duplicate ranks, contiguous `0..=max`, and valid `TraceManifest`
/// JSON for every worker rank.
fn read_trace_manifests(
    reader: &BagReader,
    finalized: bool,
) -> (TraceManifestsReading, Option<Vec<Vec<String>>>) {
    use crate::replay_cmd::{
        TraceManifest, DEPARTURE_RING_RANK, TRACE_MANIFEST_PREFIX, TRACE_MANIFEST_SUFFIX,
    };

    if !finalized {
        return (TraceManifestsReading::IndexUnreadable, None);
    }
    let attachments = match reader.attachments() {
        Ok(a) => a,
        Err(_) => return (TraceManifestsReading::IndexUnreadable, None),
    };
    let manifests: Vec<_> = attachments
        .iter()
        .filter(|a| {
            a.name.starts_with(TRACE_MANIFEST_PREFIX) && a.name.ends_with(TRACE_MANIFEST_SUFFIX)
        })
        .collect();
    if manifests.is_empty() {
        return (TraceManifestsReading::Missing, None);
    }

    let mut ranked: Vec<(u32, &cerulion_bag::BagAttachment)> = Vec::with_capacity(manifests.len());
    for m in &manifests {
        let rank_segment =
            &m.name[TRACE_MANIFEST_PREFIX.len()..m.name.len() - TRACE_MANIFEST_SUFFIX.len()];
        let Ok(rank) = rank_segment.parse::<u32>() else {
            return (
                TraceManifestsReading::Invalid(format!(
                    "attachment `{}` has non-integer rank `{rank_segment}`",
                    m.name
                )),
                None,
            );
        };
        ranked.push((rank, m));
    }
    ranked.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.name.cmp(&b.1.name)));

    if let Some(pair) = ranked.windows(2).find(|w| w[0].0 == w[1].0) {
        return (
            TraceManifestsReading::Invalid(format!(
                "duplicate trace manifest for rank {} (`{}` and `{}`)",
                pair[0].0, pair[0].1.name, pair[1].1.name
            )),
            None,
        );
    }

    let worker_ranks: Vec<u32> = ranked
        .iter()
        .map(|(r, _)| *r)
        .filter(|r| *r != DEPARTURE_RING_RANK)
        .collect();
    if worker_ranks.is_empty() {
        return (TraceManifestsReading::Missing, None);
    }
    if let Some(missing_rank) = cerulion_core::trace_ring::first_rank_manifest_gap(&worker_ranks) {
        return (
            TraceManifestsReading::Gap {
                missing_rank,
                present: worker_ranks,
            },
            None,
        );
    }

    let mut rank_node_ids = Vec::with_capacity(worker_ranks.len());
    for (rank, m) in &ranked {
        if *rank == DEPARTURE_RING_RANK {
            continue;
        }
        match serde_json::from_slice::<TraceManifest>(&m.data) {
            Ok(parsed) => rank_node_ids.push(parsed.node_ids),
            Err(e) => {
                return (
                    TraceManifestsReading::Invalid(format!(
                        "attachment `{}` failed to parse as trace manifest JSON: {e}",
                        m.name
                    )),
                    None,
                );
            }
        }
    }

    (
        TraceManifestsReading::Valid { worker_ranks },
        Some(rank_node_ids),
    )
}

/// PURE: evaluate extracted bag facts into the stable [`BagInfoReport`].
#[must_use]
pub fn evaluate_bag_info(inputs: BagInfoInputs) -> BagInfoReport {
    let BagInfoInputs {
        bag_path,
        bag_path_utf8,
        scan,
        capture_scope,
        frame_validity,
        completeness_status,
        flashback,
        coverage,
        state_coverage,
        state_rings,
        graph,
        coordination,
        recorder_refusal,
        trace,
        trace_manifests,
        anchor_check,
        unproven_final_step,
        earlier_hash_remap_bytes,
        resim_precheck_refusal,
        resim_neutral_unknown,
        verify_only_refusal,
        verify_only_unknown,
        driver_stamp_absent,
    } = inputs;

    let capture_coverage = matches!(&coverage, CoverageReading::Present(c) if c.window_capture);
    let kind = if !scan.finalized {
        BagKind::Unknown
    } else {
        match &flashback {
            FlashbackFullReading::Present(_) | FlashbackFullReading::Malformed(_) => {
                BagKind::FlashbackCapture
            }
            FlashbackFullReading::Absent if capture_coverage => BagKind::FlashbackCapture,
            FlashbackFullReading::Absent => BagKind::Recording,
            FlashbackFullReading::IndexUnreadable => BagKind::Unknown,
        }
    };

    let summary = if scan.finalized {
        let channels: Vec<ChannelSummaryReport> = scan
            .channels
            .iter()
            .map(|c| ChannelSummaryReport {
                topic: c.topic.clone(),
                schema_name: c.schema_name.clone(),
                schema_hash: c.schema_hash.map(|h| format!("0x{h:016x}")),
                frames: c.frames,
                max_frame_len: c.max_frame_len,
                first_log_time_ns: c.first_log_time,
                last_log_time_ns: c.last_log_time,
            })
            .collect();
        BagSummaryReport {
            total_frames: Some(scan.total_frames),
            topic_count: Some(channels.len()),
            span_ns: scan.span_ns,
            backwards_log_times: Some(scan.backwards_log_times),
            headerless_frames: Some(scan.headerless_frames),
            channels: Some(channels),
        }
    } else {
        BagSummaryReport {
            total_frames: None,
            topic_count: None,
            span_ns: None,
            backwards_log_times: None,
            headerless_frames: None,
            channels: None,
        }
    };

    let completeness = CompletenessReport {
        status: completeness_status,
        detail: scan.completeness.clone(),
    };

    let trigger = build_trigger(&flashback, capture_coverage, scan.finalized);
    let evidence = build_evidence(
        &scan,
        capture_scope,
        &flashback,
        &coverage,
        &state_coverage,
        &state_rings,
        &graph,
        coordination.as_ref(),
        recorder_refusal.as_deref(),
        &trace,
        &trace_manifests,
        unproven_final_step,
    );
    let (replayability, limiting_reason) = evaluate_replayability(
        &scan,
        capture_scope,
        &frame_validity,
        &flashback,
        &coverage,
        &state_coverage,
        &graph,
        coordination.as_ref(),
        recorder_refusal.as_deref(),
        &trace,
        &trace_manifests,
        &anchor_check,
        unproven_final_step,
        earlier_hash_remap_bytes,
        resim_precheck_refusal.as_deref(),
        resim_neutral_unknown
            .as_ref()
            .map(|(c, r)| (c.as_str(), r.as_str())),
    );
    let verify_blocked = verify_only_refusal.is_some()
        || unproven_final_step.is_some_and(|t| t.previous_step.is_none());
    let legacy_upgrade_exceeded =
        scan.legacy_upgrade_bytes > cerulion_bag::LEGACY_UPGRADE_CAP_BYTES as u64;
    let rcp_command_contributed_to_unplayable = scan.finalized
        && replayability.play_recorded_messages.status == CapabilityStatus::Unsupported
        && scan
            .channels
            .iter()
            .any(|c| c.frames > 0 && bag_cmd::is_refused_rcp_command_channel(c));
    let next_step = choose_next_step(
        &bag_path,
        bag_path_utf8,
        &replayability,
        verify_blocked,
        verify_only_unknown.as_deref(),
        legacy_upgrade_exceeded,
        rcp_command_contributed_to_unplayable,
    );
    let mut unknowns = build_unknowns(
        &scan,
        capture_scope,
        capture_coverage,
        &trigger,
        &flashback,
        &coverage,
        &state_coverage,
        &state_rings,
        &trace,
        &anchor_check,
        &replayability,
        unproven_final_step,
        verify_only_refusal.as_deref(),
        verify_only_unknown.as_deref(),
        earlier_hash_remap_bytes,
        driver_stamp_absent,
    );
    if !bag_path_utf8
        && !matches!(
            next_step.action,
            NextStepAction::ReRecord | NextStepAction::UpgradeOrMigrate
        )
    {
        unknowns.push(
            "Bag path contains non-UTF-8 bytes; omitted `next_step.command` to avoid emitting a lossy path."
                .to_string(),
        );
    }

    BagInfoReport {
        report_version: REPORT_VERSION,
        cerulion_version: env!("CARGO_PKG_VERSION").to_string(),
        bag: bag_path,
        kind,
        finalized: scan.finalized,
        completeness,
        summary,
        trigger,
        evidence,
        replayability,
        limiting_reason,
        next_step,
        unknowns,
    }
}

fn build_trigger(
    flashback: &FlashbackFullReading,
    capture_coverage: bool,
    finalized: bool,
) -> TriggerReport {
    if !finalized {
        return TriggerReport {
            status: TriggerStatus::Unknown,
            causes: Vec::new(),
            causes_dropped: None,
            causes_dropped_exact: None,
            timestamp_ns: None,
            timestamp_clock: TimestampClock::Unknown,
            window: None,
        };
    }
    match flashback {
        FlashbackFullReading::Absent if capture_coverage => TriggerReport {
            status: TriggerStatus::Unknown,
            causes: Vec::new(),
            causes_dropped: None,
            causes_dropped_exact: None,
            timestamp_ns: None,
            timestamp_clock: TimestampClock::Unknown,
            window: None,
        },
        FlashbackFullReading::Absent => TriggerReport {
            status: TriggerStatus::NotApplicable,
            causes: Vec::new(),
            causes_dropped: None,
            causes_dropped_exact: None,
            timestamp_ns: None,
            timestamp_clock: TimestampClock::Unknown,
            window: None,
        },
        FlashbackFullReading::IndexUnreadable | FlashbackFullReading::Malformed(_) => {
            TriggerReport {
                status: TriggerStatus::Unknown,
                causes: Vec::new(),
                causes_dropped: None,
                causes_dropped_exact: None,
                timestamp_ns: None,
                timestamp_clock: TimestampClock::Unknown,
                window: None,
            }
        }
        FlashbackFullReading::Present(m) => {
            let causes: Vec<TriggerCauseReport> = m
                .causes
                .iter()
                .map(|c| TriggerCauseReport {
                    kind: c.kind.clone(),
                    subject: c.subject.clone(),
                    detail: c.detail.clone(),
                })
                .collect();
            let status = if causes.is_empty() {
                TriggerStatus::Unknown
            } else {
                TriggerStatus::Known
            };
            // `__cerulion/flashback.json` records `ended_ns` (capture close, after
            // post-trigger recording and any coalesced extensions), not the
            // trigger instant. Keep `ended_ns` in `window` and report the
            // trigger instant as unknown.
            let timestamp_ns = None;
            let timestamp_clock = TimestampClock::Unknown;
            let window = Some(CaptureWindowReport {
                seq: m.seq,
                pinned: m.pinned,
                floor_ns: m.floor_ns,
                achieved_from_ns: m.achieved_from_ns,
                ended_ns: m.ended_ns,
                span_ms: m.span_ms,
                achieved_span_ms: m.achieved_span_ms,
                coverage_shortfall_ms: m.coverage_shortfall_ms,
                window_span_ms: m.window_span_ms,
                window_cap_bytes: m.window_cap_bytes,
                truncated_frames: m.truncated_frames,
                topics_with_no_frames: m.topics_with_no_frames,
            });
            TriggerReport {
                status,
                causes,
                causes_dropped: m.causes_dropped,
                causes_dropped_exact: m.causes_dropped_exact,
                timestamp_ns,
                timestamp_clock,
                window,
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_evidence(
    scan: &BagScan,
    capture_scope: bag_cmd::CaptureMetadataScope,
    flashback: &FlashbackFullReading,
    coverage: &CoverageReading,
    state_coverage: &StateCoverageReading,
    state_rings: &StateRingsReading,
    graph: &GraphAttachmentReading,
    coordination: Option<&RecordedCoordination>,
    recorder_refusal: Option<&str>,
    trace: &TraceReading,
    trace_manifests: &TraceManifestsReading,
    unproven_final_step: Option<UnprovenFinalStep>,
) -> Vec<EvidenceItem> {
    let mut items = Vec::new();
    let scope_prefix = match capture_scope {
        bag_cmd::CaptureMetadataScope::ThisFile => "",
        bag_cmd::CaptureMetadataScope::SourceCapture => {
            "Copied from source capture (does not describe this sliced/migrated file directly): "
        }
        bag_cmd::CaptureMetadataScope::Unknown => {
            "Capture scope unknown (MCAP header library unreadable): "
        }
    };

    if scan.finalized {
        items.push(EvidenceItem {
            source: "mcap_footer".to_string(),
            fact: "finalized".to_string(),
            detail: "MCAP summary footer is readable.".to_string(),
        });
        items.push(EvidenceItem {
            source: "mcap_channels".to_string(),
            fact: "user_frames".to_string(),
            detail: format!(
                "{} user frame(s) across {} topic(s).",
                scan.total_frames,
                scan.channels.len()
            ),
        });
    } else {
        items.push(EvidenceItem {
            source: "mcap_footer".to_string(),
            fact: "not_finalized".to_string(),
            detail: scan.completeness.clone(),
        });
        items.push(EvidenceItem {
            source: "mcap_channels".to_string(),
            fact: "unscanned".to_string(),
            detail: "User frames and channels were not scanned because the bag is not finalized."
                .to_string(),
        });
    }

    if let Some(refusal) = recorder_refusal {
        items.push(EvidenceItem {
            source: cerulion_bagd::RECORDER_JSON_ATTACHMENT.to_string(),
            fact: "unsupported_contract".to_string(),
            detail: refusal.to_string(),
        });
    }

    if let Some(tail) = unproven_final_step {
        let detail = match tail.previous_step {
            Some(prev) => format!(
                "Single-worker capture ends on boundary-only step {} with no recorded work or successor; `--verify` verifies through step {prev} and excludes step {}.",
                tail.step, tail.step
            ),
            None => format!(
                "Single-worker capture contains only unproven boundary-only step {} with no recorded work or successor; `--verify` refuses it (no proven steps).",
                tail.step
            ),
        };
        items.push(EvidenceItem {
            source: cerulion_bag::SCHEDULER_TRACE_TOPIC.to_string(),
            fact: "unproven_final_step".to_string(),
            detail,
        });
    }

    match flashback {
        FlashbackFullReading::Present(m) => {
            items.push(EvidenceItem {
                source: cerulion_bagd::FLASHBACK_ATTACHMENT.to_string(),
                fact: if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture {
                    "source_capture".to_string()
                } else {
                    "present".to_string()
                },
                detail: format!(
                    "{scope_prefix}Flashback capture manifest decoded with {} trigger cause(s).",
                    m.causes.len()
                ),
            });
            if let Some(anchor) = &m.anchor {
                let embedded = anchor.embedded.unwrap_or(false);
                let body = match (embedded, anchor.resimmable, &anchor.resimmable_reason) {
                    (true, Some(resim), Some(reason)) => format!(
                        "Checkpoint embedded (complete={:?}/{:?}, resimmable={resim}): {reason}",
                        anchor.complete, anchor.nodes
                    ),
                    (false, Some(resim), Some(reason)) => {
                        format!("No checkpoint embedded (resimmable={resim}): {reason}")
                    }
                    (true, _, _) => "Checkpoint embedded in capture.".to_string(),
                    (false, _, _) => match &anchor.reason {
                        Some(r) => format!("No checkpoint embedded ({r})."),
                        None => "No checkpoint embedded.".to_string(),
                    },
                };
                let base_fact = if embedded {
                    "anchor_embedded"
                } else {
                    "anchor_absent"
                };
                let fact = if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture {
                    format!("source_capture_{base_fact}")
                } else {
                    base_fact.to_string()
                };
                items.push(EvidenceItem {
                    source: cerulion_bagd::FLASHBACK_ATTACHMENT.to_string(),
                    fact,
                    detail: format!("{scope_prefix}{body}"),
                });
            }
            if let (Some(claimed), Some(achieved)) = (m.span_ms, m.achieved_span_ms) {
                let shortfall = m
                    .coverage_shortfall_ms
                    .unwrap_or_else(|| claimed.saturating_sub(achieved));
                if shortfall > 0 {
                    let fact = if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture {
                        "source_capture_window_shortfall".to_string()
                    } else {
                        "window_shortfall".to_string()
                    };
                    items.push(EvidenceItem {
                        source: cerulion_bagd::FLASHBACK_ATTACHMENT.to_string(),
                        fact,
                        detail: format!(
                            "{scope_prefix}Achieved {achieved} ms of {claimed} ms claimed (short by {shortfall} ms, recorder clock)."
                        ),
                    });
                }
            }
        }
        FlashbackFullReading::Malformed(err) => {
            items.push(EvidenceItem {
                source: cerulion_bagd::FLASHBACK_ATTACHMENT.to_string(),
                fact: "malformed".to_string(),
                detail: format!("Present but failed to parse: {err}"),
            });
        }
        FlashbackFullReading::Absent => {}
        FlashbackFullReading::IndexUnreadable => {
            items.push(EvidenceItem {
                source: cerulion_bagd::FLASHBACK_ATTACHMENT.to_string(),
                fact: "index_unreadable".to_string(),
                detail: "Attachment index is unreadable because the bag is not finalized."
                    .to_string(),
            });
        }
    }

    match graph {
        GraphAttachmentReading::Valid { ros2_entries } => {
            let detail = if *ros2_entries > 0 {
                format!(
                    "Embedded graph parsed cleanly ({ros2_entries} ros2 entry/entries; resim never respawns ros2 entries)."
                )
            } else {
                "Embedded graph parsed cleanly.".to_string()
            };
            items.push(EvidenceItem {
                source: cerulion_bagd::GRAPH_YAML_ATTACHMENT.to_string(),
                fact: "valid".to_string(),
                detail,
            });
        }
        GraphAttachmentReading::Invalid(err) => {
            items.push(EvidenceItem {
                source: cerulion_bagd::GRAPH_YAML_ATTACHMENT.to_string(),
                fact: "invalid".to_string(),
                detail: format!("Embedded graph failed to parse: {err}"),
            });
        }
        GraphAttachmentReading::Absent => {
            items.push(EvidenceItem {
                source: cerulion_bagd::GRAPH_YAML_ATTACHMENT.to_string(),
                fact: "absent".to_string(),
                detail: "No graph.yaml attachment is present.".to_string(),
            });
        }
        GraphAttachmentReading::IndexUnreadable => {}
    }

    if let Some(coord) = coordination {
        match coord {
            RecordedCoordination::Lockstep { stamped: true } => items.push(EvidenceItem {
                source: cerulion_bagd::RECORDER_JSON_ATTACHMENT.to_string(),
                fact: "coordination_lockstep".to_string(),
                detail: "Coordination contract stamped as lockstep.".to_string(),
            }),
            RecordedCoordination::Lockstep { stamped: false } => {}
            RecordedCoordination::FreeRun => items.push(EvidenceItem {
                source: cerulion_bagd::RECORDER_JSON_ATTACHMENT.to_string(),
                fact: "coordination_free_run".to_string(),
                detail: "Coordination contract stamped as free_run.".to_string(),
            }),
            RecordedCoordination::Unreadable(why) => items.push(EvidenceItem {
                source: cerulion_bagd::RECORDER_JSON_ATTACHMENT.to_string(),
                fact: "coordination_unreadable".to_string(),
                detail: format!("Coordination stamp is unreadable: {why}."),
            }),
        }
    }

    match trace {
        TraceReading::Present { records: 0, .. } => {
            items.push(EvidenceItem {
                source: cerulion_bag::SCHEDULER_TRACE_TOPIC.to_string(),
                fact: "empty".to_string(),
                detail: "No scheduler-trace records are present.".to_string(),
            });
        }
        TraceReading::Present {
            records,
            departure_records,
            rank_first_steps,
            ..
        } => {
            let steps_desc = if rank_first_steps.is_empty() {
                if matches!(trace_manifests, TraceManifestsReading::Valid { .. }) {
                    "no step boundaries".to_string()
                } else {
                    "per-rank boundaries not aggregated without valid trace manifests".to_string()
                }
            } else {
                let parts: Vec<String> = rank_first_steps
                    .iter()
                    .map(|(r, s)| format!("rank {r} starts at step {s}"))
                    .collect();
                parts.join(", ")
            };
            items.push(EvidenceItem {
                source: cerulion_bag::SCHEDULER_TRACE_TOPIC.to_string(),
                fact: "present".to_string(),
                detail: format!(
                    "{records} scheduler-trace record(s) ({steps_desc}; {departure_records} departure record(s))."
                ),
            });
        }
        TraceReading::Invalid(err) => {
            items.push(EvidenceItem {
                source: cerulion_bag::SCHEDULER_TRACE_TOPIC.to_string(),
                fact: "invalid".to_string(),
                detail: format!("Scheduler trace record validation failed: {err}."),
            });
        }
        TraceReading::Unreadable(err) => {
            items.push(EvidenceItem {
                source: cerulion_bag::SCHEDULER_TRACE_TOPIC.to_string(),
                fact: "unreadable".to_string(),
                detail: format!("Scheduler trace could not be decoded: {err}"),
            });
        }
        TraceReading::IndexUnreadable => {}
    }

    match trace_manifests {
        TraceManifestsReading::Valid { worker_ranks } => {
            items.push(EvidenceItem {
                source: "__cerulion/trace_manifest_rank*.json".to_string(),
                fact: "valid".to_string(),
                detail: format!(
                    "{} worker trace manifest(s) present (contiguous ranks 0..={}).",
                    worker_ranks.len(),
                    worker_ranks.last().copied().unwrap_or(0)
                ),
            });
        }
        TraceManifestsReading::Missing => {
            items.push(EvidenceItem {
                source: "__cerulion/trace_manifest_rank*.json".to_string(),
                fact: "missing".to_string(),
                detail: "No worker trace manifest attachment is present.".to_string(),
            });
        }
        TraceManifestsReading::Invalid(why) => {
            items.push(EvidenceItem {
                source: "__cerulion/trace_manifest_rank*.json".to_string(),
                fact: "invalid".to_string(),
                detail: why.clone(),
            });
        }
        TraceManifestsReading::Gap {
            missing_rank,
            present,
        } => {
            items.push(EvidenceItem {
                source: "__cerulion/trace_manifest_rank*.json".to_string(),
                fact: "rank_gap".to_string(),
                detail: format!(
                    "Worker trace manifests are missing rank {missing_rank} (present: {present:?})."
                ),
            });
        }
        TraceManifestsReading::IndexUnreadable => {}
    }

    match state_coverage {
        StateCoverageReading::Present(sc) => {
            let complete_nodes = sc.nodes.values().filter(|n| n.anchors_complete > 0).count();
            let base_fact = if sc.is_incomplete() {
                "incomplete"
            } else {
                "complete"
            };
            let fact = if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture {
                format!("source_capture_{base_fact}")
            } else {
                base_fact.to_string()
            };
            items.push(EvidenceItem {
                source: cerulion_bagd::STATE_COVERAGE_ATTACHMENT.to_string(),
                fact,
                detail: format!(
                    "{scope_prefix}{} state record(s) across {} node(s) ({complete_nodes} with complete anchor(s); incomplete={}).",
                    sc.records,
                    sc.nodes.len(),
                    sc.is_incomplete()
                ),
            });
        }
        StateCoverageReading::Malformed(err) => {
            items.push(EvidenceItem {
                source: cerulion_bagd::STATE_COVERAGE_ATTACHMENT.to_string(),
                fact: "malformed".to_string(),
                detail: format!("State coverage manifest failed to parse: {err}"),
            });
        }
        StateCoverageReading::Absent | StateCoverageReading::IndexUnreadable => {}
    }

    match coverage {
        CoverageReading::Present(cov) => {
            let incomplete = cov.is_incomplete();
            let gap_count = cov.gap_count();
            let prefix_lost_topics = cov.prefix_lost_topics();
            let pre_close_incomplete = cov.pre_close_drain_incomplete == Some(true);
            let base_fact = if incomplete {
                "incomplete"
            } else if cov.enumerated {
                "complete"
            } else {
                "present"
            };
            let fact = if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture {
                format!("source_capture_{base_fact}")
            } else {
                base_fact.to_string()
            };
            let mut detail = format!(
                "{scope_prefix}{} tapped topic(s), {gap_count} coverage gap(s), enumerated={}",
                cov.tapped.len(),
                cov.enumerated
            );
            if prefix_lost_topics > 0 {
                detail.push_str(&format!(", {prefix_lost_topics} topic(s) with lost prefix"));
            }
            if pre_close_incomplete {
                detail.push_str(", pre-close drain incomplete");
            }
            if cov.enumeration_failures > 0 {
                detail.push_str(&format!(
                    ", {} failed enumeration scan(s)",
                    cov.enumeration_failures
                ));
            }
            detail.push('.');
            items.push(EvidenceItem {
                source: cerulion_bagd::RECORD_COVERAGE_ATTACHMENT.to_string(),
                fact: fact.to_string(),
                detail,
            });
        }
        CoverageReading::Malformed(err) => {
            items.push(EvidenceItem {
                source: cerulion_bagd::RECORD_COVERAGE_ATTACHMENT.to_string(),
                fact: "malformed".to_string(),
                detail: format!("Record coverage manifest failed to parse: {err}"),
            });
        }
        CoverageReading::AbsentPre942 | CoverageReading::IndexUnreadable => {}
    }

    if let StateRingsReading::Present {
        verdict: Some(text),
    } = state_rings
    {
        if !text.trim().is_empty() {
            let fact = if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture {
                "source_capture_state_rings_decision".to_string()
            } else {
                "state_rings_decision".to_string()
            };
            items.push(EvidenceItem {
                source: "__cerulion/run.json".to_string(),
                fact,
                detail: format!("{scope_prefix}{}", text.trim()),
            });
        }
    }

    items
}

#[allow(clippy::too_many_arguments)]
fn evaluate_replayability(
    scan: &BagScan,
    capture_scope: bag_cmd::CaptureMetadataScope,
    frame_validity: &FrameValiditySummary,
    flashback: &FlashbackFullReading,
    coverage: &CoverageReading,
    state_coverage: &StateCoverageReading,
    graph: &GraphAttachmentReading,
    coordination: Option<&RecordedCoordination>,
    recorder_refusal: Option<&str>,
    trace: &TraceReading,
    trace_manifests: &TraceManifestsReading,
    anchor_check: &AnchorCheckReading,
    _unproven_final_step: Option<UnprovenFinalStep>,
    earlier_hash_remap_bytes: u64,
    resim_precheck_refusal: Option<&str>,
    resim_neutral_unknown: Option<(&str, &str)>,
) -> (ReplayabilityReport, Option<LimitingReason>) {
    if !scan.finalized {
        let report = ReplayabilityReport {
            play_recorded_messages: ModeAssessment {
                status: CapabilityStatus::Unsupported,
                reason: "Bag is not finalized (no readable summary footer); `cerulion bag play` refuses unfinalized bags.".to_string(),
            },
            rerun_from_start: ModeAssessment {
                status: CapabilityStatus::Unsupported,
                reason: "Bag is not finalized; embedded graph and scheduler trace cannot be read."
                    .to_string(),
            },
            resume_saved_window: ModeAssessment {
                status: CapabilityStatus::Unsupported,
                reason:
                    "Bag is not finalized; embedded graph, scheduler trace, and checkpoints cannot be read."
                        .to_string(),
            },
        };
        return (
            report,
            Some(LimitingReason {
                code: "bag_not_finalized".to_string(),
                message: format!(
                    "Bag is not finalized ({}), so it cannot be played or re-executed.",
                    scan.completeness
                ),
            }),
        );
    }

    let populated_channels = scan.channels.iter().filter(|c| c.frames > 0).count();
    let rcp_refused_channels = scan
        .channels
        .iter()
        .filter(|c| c.frames > 0 && bag_cmd::is_refused_rcp_command_channel(c))
        .count();
    let descriptorless_channels = scan
        .channels
        .iter()
        .filter(|c| c.frames > 0 && c.schema_hash.is_none())
        .count();
    let playable_channels = scan
        .channels
        .iter()
        .filter(|c| {
            c.frames > 0 && c.schema_hash.is_some() && !bag_cmd::is_refused_rcp_command_channel(c)
        })
        .count();
    let playable_frames: u64 = scan
        .channels
        .iter()
        .filter(|c| {
            c.frames > 0 && c.schema_hash.is_some() && !bag_cmd::is_refused_rcp_command_channel(c)
        })
        .map(|c| c.frames)
        .sum();
    let legacy_upgrade_cap = cerulion_bag::LEGACY_UPGRADE_CAP_BYTES as u64;
    let play_recorded_messages = if populated_channels == 0 {
        ModeAssessment {
            status: CapabilityStatus::Unsupported,
            reason: "Bag carries 0 user frames to play.".to_string(),
        }
    } else if scan.legacy_upgrade_bytes > legacy_upgrade_cap {
        ModeAssessment {
            status: CapabilityStatus::Unsupported,
            reason: format!(
                "Legacy 32-byte wire headers require {} bytes to upgrade in memory, exceeding the {} byte playback cap; run `cerulion bag migrate` before playing.",
                scan.legacy_upgrade_bytes, legacy_upgrade_cap
            ),
        }
    } else if playable_channels == 0 {
        let reason = if rcp_refused_channels > 0 && descriptorless_channels == 0 {
            format!(
                "All {rcp_refused_channels} populated topic(s) carry recorded RCP command frames and are refused by plain `cerulion bag play`."
            )
        } else if rcp_refused_channels > 0 {
            format!(
                "None of the {populated_channels} populated topic(s) can be played by plain `cerulion bag play`: {rcp_refused_channels} topic(s) carry recorded RCP command frames and are refused, and {descriptorless_channels} topic(s) carry no Cerulion schema descriptor hash."
            )
        } else {
            format!(
                "None of the {populated_channels} populated topic(s) carry a Cerulion schema descriptor hash; `cerulion bag play` refuses channels without one."
            )
        };
        ModeAssessment {
            status: CapabilityStatus::Unsupported,
            reason,
        }
    } else if frame_validity.checked
        && frame_validity.valid_frames == 0
        && frame_validity.rejected_frames > 0
    {
        let reason = if rcp_refused_channels > 0 {
            format!(
                "All {} frame(s) across the {playable_channels} non-command descriptor-bearing topic(s) failed wire-frame validation (malformed header, size mismatch, or schema-hash mismatch), and {rcp_refused_channels} topic(s) carry recorded RCP command frames and are refused by plain `cerulion bag play`.",
                frame_validity.rejected_frames
            )
        } else {
            format!(
                "All {} frame(s) across the {playable_channels} descriptor-bearing topic(s) failed wire-frame validation (malformed header, size mismatch, or schema-hash mismatch) and will be rejected by `cerulion bag play`.",
                frame_validity.rejected_frames
            )
        };
        ModeAssessment {
            status: CapabilityStatus::Unsupported,
            reason,
        }
    } else if frame_validity.checked && frame_validity.rejected_frames > 0 {
        let reason = if rcp_refused_channels > 0 && descriptorless_channels > 0 {
            format!(
                "Partial playback: {} of {} playable descriptor-bearing frame(s) across {} topic(s) pass wire-frame validation; {} frame(s) will be rejected, {rcp_refused_channels} topic(s) carrying recorded RCP command frames will be refused, and {descriptorless_channels} topic(s) without a descriptor hash will be skipped by `cerulion bag play`.",
                frame_validity.valid_frames,
                frame_validity.valid_frames + frame_validity.rejected_frames,
                frame_validity.valid_channels,
                frame_validity.rejected_frames
            )
        } else if rcp_refused_channels > 0 {
            format!(
                "Partial playback: {} of {} playable descriptor-bearing frame(s) across {} topic(s) pass wire-frame validation; {} frame(s) will be rejected and {rcp_refused_channels} topic(s) carrying recorded RCP command frames will be refused by `cerulion bag play`.",
                frame_validity.valid_frames,
                frame_validity.valid_frames + frame_validity.rejected_frames,
                frame_validity.valid_channels,
                frame_validity.rejected_frames
            )
        } else {
            format!(
                "Partial playback: {} of {} descriptor-bearing frame(s) across {} topic(s) pass wire-frame validation; {} frame(s) will be rejected by `cerulion bag play`.",
                frame_validity.valid_frames,
                frame_validity.valid_frames + frame_validity.rejected_frames,
                frame_validity.valid_channels,
                frame_validity.rejected_frames
            )
        };
        ModeAssessment {
            status: CapabilityStatus::Supported,
            reason,
        }
    } else if playable_channels < populated_channels {
        let reason = if rcp_refused_channels > 0 && descriptorless_channels == 0 {
            format!(
                "Partial playback: {playable_channels} of {populated_channels} populated topic(s) ({playable_frames} frame(s)) can be played onto local shared memory; {rcp_refused_channels} topic(s) carrying recorded RCP command frames will be refused by plain `cerulion bag play`."
            )
        } else if rcp_refused_channels > 0 {
            format!(
                "Partial playback: {playable_channels} of {populated_channels} populated topic(s) ({playable_frames} frame(s)) can be played onto local shared memory; {rcp_refused_channels} topic(s) carrying recorded RCP command frames will be refused and {descriptorless_channels} topic(s) without a descriptor hash will be skipped by plain `cerulion bag play`."
            )
        } else {
            let skipped = populated_channels - playable_channels;
            format!(
                "Partial playback: {playable_channels} of {populated_channels} populated topic(s) ({playable_frames} frame(s)) carry a Cerulion schema descriptor hash and can be played; {skipped} topic(s) without a descriptor hash will be skipped by `cerulion bag play`."
            )
        };
        ModeAssessment {
            status: CapabilityStatus::Supported,
            reason,
        }
    } else {
        ModeAssessment {
            status: CapabilityStatus::Supported,
            reason: format!(
                "Finalized bag carries {playable_frames} user frame(s) across {playable_channels} topic(s) that can be played onto local shared memory."
            ),
        }
    };

    // Gate 0: the 2 GiB upgraded-frame arena cap applies to resimulation
    // (`RecordedMessages::from_reader` materializes both v1 32-byte wire header
    // upgrades and non-v1 earlier-schema-hash remapped channels into one arena).
    let resim_materialize_bytes = scan
        .legacy_upgrade_bytes
        .saturating_add(earlier_hash_remap_bytes);
    if resim_materialize_bytes > legacy_upgrade_cap {
        let msg = if scan.legacy_upgrade_bytes > 0 {
            format!(
                "Legacy wire upgrades/remaps require {resim_materialize_bytes} bytes in memory, exceeding the {legacy_upgrade_cap} byte playback/resim cap; run `cerulion bag migrate` before playing or re-executing."
            )
        } else {
            format!(
                "Earlier schema hash remapping requires {resim_materialize_bytes} bytes in memory for resimulation, exceeding the {legacy_upgrade_cap} byte cap; run `cerulion bag migrate` before re-executing (plain `cerulion bag play` without `--resim` streams without materializing)."
            )
        };
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
                resume_saved_window: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
            },
            Some(LimitingReason {
                code: "legacy_upgrade_cap_exceeded".to_string(),
                message: msg,
            }),
        );
    }

    // Gate 1: recorder contract in recorder.json (trace_format + coordination)
    if let Some(why) = recorder_refusal {
        let msg = format!(
            "Recorder contract in `__cerulion/recorder.json` is not supported ({why}); `cerulion bag play --resim` refuses it."
        );
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
                resume_saved_window: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
            },
            Some(LimitingReason {
                code: "unsupported_recorder_contract".to_string(),
                message: msg,
            }),
        );
    }

    if let Some(RecordedCoordination::Unreadable(why)) = coordination {
        let msg = format!(
            "Coordination contract in `__cerulion/recorder.json` is unreadable ({why}); `cerulion bag play --resim` refuses it."
        );
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
                resume_saved_window: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
            },
            Some(LimitingReason {
                code: "unreadable_coordination".to_string(),
                message: msg,
            }),
        );
    }

    // Gate 2: valid graph.yaml attachment
    match graph {
        GraphAttachmentReading::Absent | GraphAttachmentReading::IndexUnreadable => {
            let msg = "Bag carries no `graph.yaml` attachment; without the recorded graph, nodes cannot be re-executed.".to_string();
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "missing_graph_yaml".to_string(),
                    message: msg,
                }),
            );
        }
        GraphAttachmentReading::Invalid(err) => {
            let msg = format!(
                "Embedded `graph.yaml` failed to parse ({err}); re-execution is blocked until the graph is valid or migrated."
            );
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "invalid_graph_yaml".to_string(),
                    message: msg,
                }),
            );
        }
        GraphAttachmentReading::Valid { .. } => {}
    }

    // Gate 2b: worker trace manifests (`__cerulion/trace_manifest_rank<N>.json`),
    // matching `replay_cmd::load_trace_manifests` (runs after graph.yaml and
    // before the trace walk).
    let worker_ranks: &[u32] = match trace_manifests {
        TraceManifestsReading::Valid { worker_ranks } => worker_ranks.as_slice(),
        TraceManifestsReading::Missing | TraceManifestsReading::IndexUnreadable => {
            let msg = "Bag carries no worker trace manifest (`__cerulion/trace_manifest_rank0.json`); `cerulion bag play --resim` requires node-index mappings to re-execute.".to_string();
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "missing_trace_manifest".to_string(),
                    message: msg,
                }),
            );
        }
        TraceManifestsReading::Invalid(why) => {
            let msg = format!(
                "Worker trace manifest is invalid ({why}); `cerulion bag play --resim` refuses invalid trace manifests."
            );
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "invalid_trace_manifest".to_string(),
                    message: msg,
                }),
            );
        }
        TraceManifestsReading::Gap {
            missing_rank,
            present,
        } => {
            let msg = format!(
                "Worker trace manifests are non-contiguous: missing rank {missing_rank} (present: {present:?}); `cerulion bag play --resim` refuses rank gaps."
            );
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "trace_manifest_gap".to_string(),
                    message: msg,
                }),
            );
        }
    };

    // Gate 3b: replay's own bag-only pre-execution validation gates
    // (env.json, classify_topics, build_rank_plans, mixed_start, neutral
    // resolve_covered_range, validate_recording_consistency, validate_stop_records).
    if let Some(why) = resim_precheck_refusal {
        let msg = format!(
            "Pre-execution replay validation failed ({why}); `cerulion bag play --resim` refuses it."
        );
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
                resume_saved_window: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
            },
            Some(LimitingReason {
                code: "replay_precheck_refused".to_string(),
                message: msg,
            }),
        );
    }

    // Gate 3: scheduler trace channel
    let (departure_records, rank_first_steps, rank_last_boundary_target_ns) = match trace {
        TraceReading::Invalid(err) => {
            let msg = format!(
                "Scheduler trace carries an invalid record ({err}); `cerulion bag play --resim` refuses it."
            );
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "invalid_scheduler_trace".to_string(),
                    message: msg,
                }),
            );
        }
        TraceReading::Unreadable(err) => {
            let msg = format!(
                "Scheduler trace could not be decoded ({err}); `cerulion bag play --resim` refuses bags with unreadable scheduler traces."
            );
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "unreadable_scheduler_trace".to_string(),
                    message: msg,
                }),
            );
        }
        TraceReading::IndexUnreadable | TraceReading::Present { records: 0, .. } => {
            let msg = "Bag carries no `__cerulion/scheduler_trace` records; re-execution requires a scheduler trace.".to_string();
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "no_scheduler_trace".to_string(),
                    message: msg,
                }),
            );
        }
        TraceReading::Present {
            departure_records,
            rank_first_steps,
            rank_last_boundary_target_ns,
            ..
        } => (
            *departure_records,
            rank_first_steps,
            rank_last_boundary_target_ns,
        ),
    };

    if departure_records > 0 {
        let msg = format!(
            "Scheduler trace contains {departure_records} departure (fault) boundary record(s); `cerulion bag play --resim` refuses fault-departure traces."
        );
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
                resume_saved_window: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
            },
            Some(LimitingReason {
                code: "departure_in_trace".to_string(),
                message: msg,
            }),
        );
    }

    if rank_first_steps.is_empty() {
        let msg =
            "Scheduler trace carries no step-boundary records; cannot establish a start or resume step."
                .to_string();
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
                resume_saved_window: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: msg.clone(),
                },
            },
            Some(LimitingReason {
                code: "no_step_boundary".to_string(),
                message: msg,
            }),
        );
    }

    let worker_rank_count = worker_ranks.len();
    let is_free_run = matches!(coordination, Some(RecordedCoordination::FreeRun));
    if is_free_run {
        if let Some(&missing_rank) = worker_ranks
            .iter()
            .find(|r| !rank_first_steps.contains_key(r))
        {
            let msg = format!(
                "Free-run worker rank {missing_rank} has a trace manifest but no step-boundary records in the scheduler trace; `cerulion bag play --resim` refuses worker ranks without a boundary stream."
            );
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "missing_worker_step_boundary".to_string(),
                    message: msg,
                }),
            );
        }
    }

    if is_free_run && worker_rank_count > 1 {
        if let Some(start) = cerulion_core::flashback::resim::mixed_start(rank_first_steps) {
            let is_window_or_flashback = matches!(coverage, CoverageReading::Present(c) if c.window_capture)
                || matches!(flashback, FlashbackFullReading::Present(_));
            if is_window_or_flashback {
                let msg = start.sentence();
                return (
                    ReplayabilityReport {
                        play_recorded_messages,
                        rerun_from_start: ModeAssessment {
                            status: CapabilityStatus::Unsupported,
                            reason: msg.clone(),
                        },
                        resume_saved_window: ModeAssessment {
                            status: CapabilityStatus::Unsupported,
                            reason: msg.clone(),
                        },
                    },
                    Some(LimitingReason {
                        code: "mixed_free_run_start".to_string(),
                        message: msg,
                    }),
                );
            }
        }
    }

    let starts_at_step_0 = rank_first_steps.get(&0).copied() == Some(0);
    let min_first_step = rank_first_steps.values().copied().min().unwrap_or(0);

    // Gate 3.5: when the bag carries legacy 32-byte wire headers or earlier
    // schema-hash remapped frames, inspection skips materializing the upgraded
    // frame arena (`RecordedMessages::from_reader` / `reader.user_frames()`), so
    // replay's frame-level precheck did not run and re-execution support is
    // unknown rather than claimed supported.
    if resim_materialize_bytes > 0 {
        if !starts_at_step_0 {
            if let AnchorCheckReading::Refused(why) = anchor_check {
                let msg = format!(
                    "Mid-run checkpoint verification failed for step {}: {why}",
                    min_first_step.saturating_sub(1)
                );
                return (
                    ReplayabilityReport {
                        play_recorded_messages,
                        rerun_from_start: ModeAssessment {
                            status: CapabilityStatus::Unsupported,
                            reason: format!(
                                "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                            ),
                        },
                        resume_saved_window: ModeAssessment {
                            status: CapabilityStatus::Unsupported,
                            reason: msg.clone(),
                        },
                    },
                    Some(LimitingReason {
                        code: "missing_or_invalid_checkpoint_records".to_string(),
                        message: msg,
                    }),
                );
            }
            if is_free_run && worker_rank_count > 1 {
                return free_run_multi_worker_resume_refusal(
                    play_recorded_messages,
                    min_first_step,
                    worker_rank_count,
                );
            }
        }
        let msg = format!(
            "Bag requires materializing {resim_materialize_bytes} byte(s) of legacy wire-header upgrades or earlier-hash remaps; inspection skipped building the upgraded frame arena, so re-execution support is unknown without running replay."
        );
        let (rerun_from_start, resume_saved_window) = if starts_at_step_0 {
            (
                ModeAssessment {
                    status: CapabilityStatus::Unknown,
                    reason: msg.clone(),
                },
                ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: "Recorded trace begins at step 0; mid-run resume does not apply."
                        .to_string(),
                },
            )
        } else {
            (
                ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: format!(
                        "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                    ),
                },
                ModeAssessment {
                    status: CapabilityStatus::Unknown,
                    reason: msg.clone(),
                },
            )
        };
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start,
                resume_saved_window,
            },
            Some(LimitingReason {
                code: "legacy_materialization_skipped".to_string(),
                message: msg,
            }),
        );
    }

    // Gate 4: Flashback capture manifest verdict (when present) vs ordinary recording
    let (mut rep, mut lim) = match flashback {
        FlashbackFullReading::Malformed(err) => {
            if !starts_at_step_0 {
                if let AnchorCheckReading::Refused(why) = anchor_check {
                    let msg = format!(
                        "Flashback manifest `__cerulion/flashback.json` is malformed ({err}), and verifying mid-run checkpoint records failed: {why}"
                    );
                    return (
                        ReplayabilityReport {
                            play_recorded_messages,
                            rerun_from_start: ModeAssessment {
                                status: CapabilityStatus::Unsupported,
                                reason: format!(
                                    "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                                ),
                            },
                            resume_saved_window: ModeAssessment {
                                status: CapabilityStatus::Unsupported,
                                reason: msg.clone(),
                            },
                        },
                        Some(LimitingReason {
                            code: "missing_or_invalid_checkpoint_records".to_string(),
                            message: msg,
                        }),
                    );
                }
                if is_free_run && worker_rank_count > 1 {
                    return free_run_multi_worker_resume_refusal(
                        play_recorded_messages,
                        min_first_step,
                        worker_rank_count,
                    );
                }
            }
            let msg = format!(
                "Flashback manifest `__cerulion/flashback.json` is malformed ({err}); capture replayability cannot be confirmed."
            );
            let (rerun_from_start, resume_saved_window) = if starts_at_step_0 {
                (
                    ModeAssessment {
                        status: CapabilityStatus::Unknown,
                        reason: msg.clone(),
                    },
                    ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: "Recorded trace begins at step 0; mid-run resume does not apply."
                            .to_string(),
                    },
                )
            } else {
                (
                    ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: format!(
                            "Recorded scheduler trace begins at step {min_first_step}, not step 0."
                        ),
                    },
                    ModeAssessment {
                        status: CapabilityStatus::Unknown,
                        reason: msg.clone(),
                    },
                )
            };
            (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start,
                    resume_saved_window,
                },
                Some(LimitingReason {
                    code: "malformed_flashback_manifest".to_string(),
                    message: msg,
                }),
            )
        }
        FlashbackFullReading::Present(m) => {
            let anchor = m.anchor.as_ref();
            let resimmable = anchor.and_then(|a| a.resimmable);
            let embedded = anchor.and_then(|a| a.embedded).unwrap_or(false);
            let declared_through_ns = anchor.and_then(|a| a.resim_covered_through_ns);
            let earliest_last_target_ns = rank_last_boundary_target_ns.values().copied().min();
            let manifest_reason = anchor
                .and_then(|a| a.resimmable_reason.as_deref())
                .map(str::trim)
                .filter(|s| !s.is_empty());

            // Match `replay_engine::resolve_covered_range`: if the manifest declares
            // `resim_covered_through_ns` past the earliest rank's last kept step boundary
            // (e.g., after `cerulion bag slice` keeps attachments verbatim while trimming
            // the trace), replay refuses the bag.
            if let (Some(declared), Some(earliest)) = (declared_through_ns, earliest_last_target_ns)
            {
                if declared > earliest {
                    let msg = format!(
                        "Flashback manifest declares resim_covered_through_ns={declared} ns, which exceeds the retained scheduler trace endpoint ({earliest} ns); `cerulion bag play --resim` refuses over-declared ranges."
                    );
                    return (
                        ReplayabilityReport {
                            play_recorded_messages,
                            rerun_from_start: ModeAssessment {
                                status: CapabilityStatus::Unsupported,
                                reason: msg.clone(),
                            },
                            resume_saved_window: ModeAssessment {
                                status: CapabilityStatus::Unsupported,
                                reason: msg.clone(),
                            },
                        },
                        Some(LimitingReason {
                            code: "trace_shorter_than_declared_range".to_string(),
                            message: msg,
                        }),
                    );
                }
            }

            // `anchor.resimmable` is advisory recorder evidence; replay never
            // gates on it. For both own and copied (`bag slice` / `bag migrate`)
            // manifests, first preserve every refusal established from the bag
            // itself. If no bag check refuses, report the applicable neutral
            // mode as `unknown` rather than `unsupported` or `supported`, and
            // never branch on `resimmable_reason` prose.
            match resimmable {
                Some(false) => {
                    let (mut rep, lim) = evaluate_without_flashback_verdict(
                        play_recorded_messages,
                        starts_at_step_0,
                        min_first_step,
                        is_free_run,
                        worker_rank_count,
                        state_coverage,
                        anchor_check,
                    );
                    let applicable = if starts_at_step_0 {
                        &mut rep.rerun_from_start
                    } else {
                        &mut rep.resume_saved_window
                    };
                    if applicable.status != CapabilityStatus::Supported {
                        return (rep, lim);
                    }
                    let quoted = manifest_reason
                        .map(|r| format!(" Recorded reason: \"{r}\"."))
                        .unwrap_or_default();
                    let scope_prefix =
                        if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture {
                            "Copied capture manifest records `resimmable: false`"
                        } else {
                            "Capture manifest records `resimmable: false`"
                        };
                    let reason = format!(
                        "{scope_prefix}; replay does not gate on this verdict, and whether neutral re-execution runs cannot be established from the bag alone because the verdict may reflect a frame missing only for `--verify`, recorder-only evidence, or a refusal replay repeats.{quoted}"
                    );
                    *applicable = ModeAssessment {
                        status: CapabilityStatus::Unknown,
                        reason: reason.clone(),
                    };
                    (
                        rep,
                        Some(LimitingReason {
                            code: "flashback_resimmable_false".to_string(),
                            message: reason,
                        }),
                    )
                }
                Some(true) => {
                    if starts_at_step_0 {
                        // Short run or capture reaching step 0: can rerun from start even with no checkpoint.
                        let resume_reason = if embedded {
                            "Capture reaches step 0; rerunning from the start is preferred over mid-run resume.".to_string()
                        } else {
                            "No checkpoint is embedded; this capture reaches step 0, so rerun from the start instead of mid-run resume.".to_string()
                        };
                        (
                            ReplayabilityReport {
                                play_recorded_messages,
                                rerun_from_start: ModeAssessment {
                                    status: CapabilityStatus::Supported,
                                    reason: "Recorded graph and scheduler trace starting at step 0 are present; no checkpoint is required to rerun from the start.".to_string(),
                                },
                                resume_saved_window: ModeAssessment {
                                    status: CapabilityStatus::Unsupported,
                                    reason: resume_reason,
                                },
                            },
                            None,
                        )
                    } else {
                        // Replay derives the resume checkpoint step directly from
                        // `first_recorded_boundary(trace) - 1` and reads
                        // `__cerulion/state` without gating on `flashback.json`'s
                        // `anchor.step` or `anchor.embedded`. Use `anchor_check`
                        // as the authoritative gate and surface stale/omitted
                        // manifest fields as source evidence only.
                        let required_anchor_step = min_first_step.saturating_sub(1);
                        let manifest_step = anchor.and_then(|a| a.step);
                        match anchor_check {
                            AnchorCheckReading::Verified { anchor_step, .. } => {
                                let stale_note = if !embedded {
                                    format!(
                                        " (manifest `anchor.embedded` is false, but `__cerulion/state` verified at step {anchor_step})"
                                    )
                                } else if manifest_step != Some(*anchor_step) {
                                    match manifest_step {
                                        Some(ms) => format!(
                                            " (manifest `anchor.step` is {ms}, but `__cerulion/state` verified at step {anchor_step})"
                                        ),
                                        None => format!(
                                            " (manifest omits `anchor.step`, and `__cerulion/state` verified at step {anchor_step})"
                                        ),
                                    }
                                } else {
                                    String::new()
                                };
                                (
                                    ReplayabilityReport {
                                        play_recorded_messages,
                                        rerun_from_start: ModeAssessment {
                                            status: CapabilityStatus::Unsupported,
                                            reason: format!(
                                                "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                                            ),
                                        },
                                        resume_saved_window: ModeAssessment {
                                            status: CapabilityStatus::Supported,
                                            reason: format!(
                                                "Recorded graph, mid-run scheduler trace, and verified embedded checkpoint covering the executed nodes are present to resume the saved window{stale_note}."
                                            ),
                                        },
                                    },
                                    None,
                                )
                            }
                            AnchorCheckReading::Refused(why) => {
                                let msg = format!(
                                    "Mid-run checkpoint verification failed for step {required_anchor_step}: {why}"
                                );
                                (
                                    ReplayabilityReport {
                                        play_recorded_messages,
                                        rerun_from_start: ModeAssessment {
                                            status: CapabilityStatus::Unsupported,
                                            reason: format!(
                                                "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                                            ),
                                        },
                                        resume_saved_window: ModeAssessment {
                                            status: CapabilityStatus::Unsupported,
                                            reason: msg.clone(),
                                        },
                                    },
                                    Some(LimitingReason {
                                        code: "missing_or_invalid_checkpoint_records".to_string(),
                                        message: msg,
                                    }),
                                )
                            }
                            AnchorCheckReading::Unknown { code, reason } => (
                                ReplayabilityReport {
                                    play_recorded_messages,
                                    rerun_from_start: ModeAssessment {
                                        status: CapabilityStatus::Unsupported,
                                        reason: format!(
                                            "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                                        ),
                                    },
                                    resume_saved_window: ModeAssessment {
                                        status: CapabilityStatus::Unknown,
                                        reason: reason.clone(),
                                    },
                                },
                                Some(LimitingReason {
                                    code: code.clone(),
                                    message: reason.clone(),
                                }),
                            ),
                            AnchorCheckReading::Unchecked => {
                                if is_free_run && worker_rank_count > 1 {
                                    return free_run_multi_worker_resume_refusal(
                                        play_recorded_messages,
                                        min_first_step,
                                        worker_rank_count,
                                    );
                                }
                                let manifest_note = if !embedded {
                                    "manifest `anchor.embedded` is false".to_string()
                                } else if let Some(ms) = manifest_step {
                                    format!("manifest `anchor.step` is {ms}")
                                } else {
                                    "manifest omits `anchor.step`".to_string()
                                };
                                let msg = format!(
                                    "Flashback manifest claims `resimmable: true` ({manifest_note}), but `__cerulion/state` checkpoint records at required step {required_anchor_step} were not verified."
                                );
                                (
                                    ReplayabilityReport {
                                        play_recorded_messages,
                                        rerun_from_start: ModeAssessment {
                                            status: CapabilityStatus::Unsupported,
                                            reason: format!(
                                                "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                                            ),
                                        },
                                        resume_saved_window: ModeAssessment {
                                            status: CapabilityStatus::Unknown,
                                            reason: msg.clone(),
                                        },
                                    },
                                    Some(LimitingReason {
                                        code: "checkpoint_records_unverified".to_string(),
                                        message: msg,
                                    }),
                                )
                            }
                        }
                    }
                }
                None => {
                    // Older flashback manifest without an `anchor.resimmable` verdict.
                    evaluate_without_flashback_verdict(
                        play_recorded_messages,
                        starts_at_step_0,
                        min_first_step,
                        is_free_run,
                        worker_rank_count,
                        state_coverage,
                        anchor_check,
                    )
                }
            }
        }
        FlashbackFullReading::Absent | FlashbackFullReading::IndexUnreadable => {
            evaluate_without_flashback_verdict(
                play_recorded_messages,
                starts_at_step_0,
                min_first_step,
                is_free_run,
                worker_rank_count,
                state_coverage,
                anchor_check,
            )
        }
    };

    if let Some((code, reason)) = resim_neutral_unknown {
        let applicable = if starts_at_step_0 {
            &mut rep.rerun_from_start
        } else {
            &mut rep.resume_saved_window
        };
        if applicable.status == CapabilityStatus::Supported {
            *applicable = ModeAssessment {
                status: CapabilityStatus::Unknown,
                reason: reason.to_string(),
            };
            lim = Some(LimitingReason {
                code: code.to_string(),
                message: reason.to_string(),
            });
        }
    }

    (rep, lim)
}

fn free_run_multi_worker_resume_refusal(
    play_recorded_messages: ModeAssessment,
    min_first_step: u64,
    worker_rank_count: usize,
) -> (ReplayabilityReport, Option<LimitingReason>) {
    let msg = format!(
        "Mid-run resume of multi-worker free-run recordings ({worker_rank_count} worker ranks) is not supported."
    );
    (
        ReplayabilityReport {
            play_recorded_messages,
            rerun_from_start: ModeAssessment {
                status: CapabilityStatus::Unsupported,
                reason: format!(
                    "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
                ),
            },
            resume_saved_window: ModeAssessment {
                status: CapabilityStatus::Unsupported,
                reason: msg.clone(),
            },
        },
        Some(LimitingReason {
            code: "free_run_resume_unsupported".to_string(),
            message: msg,
        }),
    )
}

fn evaluate_without_flashback_verdict(
    play_recorded_messages: ModeAssessment,
    starts_at_step_0: bool,
    min_first_step: u64,
    is_free_run: bool,
    worker_rank_count: usize,
    state_coverage: &StateCoverageReading,
    anchor_check: &AnchorCheckReading,
) -> (ReplayabilityReport, Option<LimitingReason>) {
    if starts_at_step_0 {
        return (
            ReplayabilityReport {
                play_recorded_messages,
                rerun_from_start: ModeAssessment {
                    status: CapabilityStatus::Supported,
                    reason: "Recorded graph and scheduler trace starting at step 0 are present; no checkpoint is required to rerun from the start.".to_string(),
                },
                resume_saved_window: ModeAssessment {
                    status: CapabilityStatus::Unsupported,
                    reason: "Recording begins at step 0; rerun from the start instead of mid-run resume.".to_string(),
                },
            },
            None,
        );
    }

    let rerun_from_start = ModeAssessment {
        status: CapabilityStatus::Unsupported,
        reason: format!(
            "Recorded scheduler trace begins mid-run at step {min_first_step}, not step 0."
        ),
    };

    if is_free_run && worker_rank_count > 1 {
        return free_run_multi_worker_resume_refusal(
            play_recorded_messages,
            min_first_step,
            worker_rank_count,
        );
    }

    match anchor_check {
        AnchorCheckReading::Verified {
            anchor_step,
            restored_nodes,
        } => {
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start,
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Supported,
                        reason: format!(
                            "Verified complete `__cerulion/state` checkpoint records at step {anchor_step} covering {restored_nodes} executed node(s)."
                        ),
                    },
                },
                None,
            );
        }
        AnchorCheckReading::Refused(why) => {
            let msg = format!(
                "Mid-run checkpoint verification failed for step {}: {why}",
                min_first_step.saturating_sub(1)
            );
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start,
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "checkpoint_restore_refused".to_string(),
                    message: msg,
                }),
            );
        }
        AnchorCheckReading::Unknown { code, reason } => {
            return (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start,
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unknown,
                        reason: reason.clone(),
                    },
                },
                Some(LimitingReason {
                    code: code.clone(),
                    message: reason.clone(),
                }),
            );
        }
        AnchorCheckReading::Unchecked => {}
    }

    match state_coverage {
        StateCoverageReading::Present(sc) => {
            let anchor_step = min_first_step.saturating_sub(1);
            let msg = if sc.is_incomplete() {
                format!(
                    "Aggregate `__cerulion/state_coverage.json` reports incomplete coverage over the whole recording, which does not prove whether the required checkpoint at step {anchor_step} for the executed suffix nodes is missing; run `cerulion bag play --resim` to verify the state records."
                )
            } else {
                format!(
                    "Aggregate node-state checkpoints are present in `__cerulion/state_coverage.json`, but per-node checkpoint coverage at step {anchor_step} for the executed suffix nodes is not established without checking the state records during `cerulion bag play --resim`."
                )
            };
            (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start,
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unknown,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "checkpoint_step_unverified".to_string(),
                    message: msg,
                }),
            )
        }
        StateCoverageReading::Malformed(err) => {
            let msg = format!(
                "Node-state manifest `__cerulion/state_coverage.json` is malformed ({err}); checkpoint coverage cannot be confirmed."
            );
            (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start,
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unknown,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "malformed_state_coverage".to_string(),
                    message: msg,
                }),
            )
        }
        StateCoverageReading::Absent | StateCoverageReading::IndexUnreadable => {
            let msg = "No node-state checkpoint manifest is present; mid-run resume requires a checkpoint.".to_string();
            (
                ReplayabilityReport {
                    play_recorded_messages,
                    rerun_from_start,
                    resume_saved_window: ModeAssessment {
                        status: CapabilityStatus::Unsupported,
                        reason: msg.clone(),
                    },
                },
                Some(LimitingReason {
                    code: "no_checkpoint".to_string(),
                    message: msg,
                }),
            )
        }
    }
}

fn choose_next_step(
    bag_path: &str,
    bag_path_utf8: bool,
    replayability: &ReplayabilityReport,
    verify_blocked: bool,
    verify_only_unknown: Option<&str>,
    legacy_upgrade_exceeded: bool,
    rcp_command_contributed_to_unplayable: bool,
) -> NextStep {
    let quoted = format_cli_path_arg(bag_path);
    if replayability.rerun_from_start.status == CapabilityStatus::Supported
        || replayability.resume_saved_window.status == CapabilityStatus::Supported
    {
        if verify_blocked {
            NextStep {
                action: NextStepAction::Resim,
                command: bag_path_utf8.then(|| format!("cerulion bag play {quoted} --resim all")),
                summary: "Re-execute the recorded graph without `--verify` (verification is unavailable for this bag).".to_string(),
            }
        } else if verify_only_unknown.is_some() {
            NextStep {
                action: NextStepAction::Resim,
                command: bag_path_utf8.then(|| format!("cerulion bag play {quoted} --resim all")),
                summary: "Re-execute the recorded graph without `--verify` (`--verify` admission depends on workspace node metadata and cannot be established from the bag alone).".to_string(),
            }
        } else {
            NextStep {
                action: NextStepAction::ResimVerify,
                command: bag_path_utf8
                    .then(|| format!("cerulion bag play {quoted} --resim all --verify")),
                summary: "Re-execute the recorded graph against your workspace builds and verify outputs against the bag.".to_string(),
            }
        }
    } else if replayability.rerun_from_start.status == CapabilityStatus::Unknown
        || replayability.resume_saved_window.status == CapabilityStatus::Unknown
    {
        // Re-execution could not be ruled out from the bag, so do not say it
        // is unavailable. Offer `--resim all` without `--verify` and say the
        // outcome is not established from the bag alone.
        NextStep {
            action: NextStepAction::Resim,
            command: bag_path_utf8.then(|| format!("cerulion bag play {quoted} --resim all")),
            summary: "Try re-executing the recorded graph with `--resim all` without `--verify`; whether graph re-execution runs cannot be established from the bag alone and depends on the workspace build and its replay checks.".to_string(),
        }
    } else if replayability.play_recorded_messages.status == CapabilityStatus::Supported {
        NextStep {
            action: NextStepAction::PlayRecordedMessages,
            command: bag_path_utf8.then(|| format!("cerulion bag play {quoted}")),
            summary: "Play recorded messages onto local shared memory (graph re-execution is unavailable for this bag).".to_string(),
        }
    } else if legacy_upgrade_exceeded {
        NextStep {
            action: NextStepAction::UpgradeOrMigrate,
            command: None,
            summary: "Write a migrated copy into a new bag with `cerulion bag migrate` to fit within this build's in-memory upgrade cap (migration may refuse unupgradable frames, unmatched schema hashes, or damaged graph YAML; if migration refuses this bag, open it with a recording-era Cerulion build)."
                .to_string(),
        }
    } else if rcp_command_contributed_to_unplayable {
        NextStep {
            action: NextStepAction::ReRecord,
            command: None,
            summary: "Plain `cerulion bag play` refuses recorded RCP command channels and `--resim all` is unavailable for this bag (see `replayability`); to re-execute these commands, capture a new recording with `cerulion graph run --record`."
                .to_string(),
        }
    } else {
        NextStep {
            action: NextStepAction::ReRecord,
            command: None,
            summary:
                "Capture a new finalized recording; this file cannot be played or re-executed."
                    .to_string(),
        }
    }
}

fn format_cli_path_arg(s: &str) -> String {
    if s.starts_with('-') {
        shell_quote_arg(&format!("./{s}"))
    } else {
        shell_quote_arg(s)
    }
}

fn shell_quote_arg(s: &str) -> String {
    if !s.is_empty()
        && s.bytes().all(|b| {
            b.is_ascii_alphanumeric() || matches!(b, b'/' | b'.' | b'_' | b'-' | b'+' | b':')
        })
    {
        s.to_string()
    } else {
        format!("'{}'", s.replace('\'', "'\\''"))
    }
}

#[allow(clippy::too_many_arguments)]
fn build_unknowns(
    scan: &BagScan,
    capture_scope: bag_cmd::CaptureMetadataScope,
    capture_coverage: bool,
    trigger: &TriggerReport,
    flashback: &FlashbackFullReading,
    coverage: &CoverageReading,
    state_coverage: &StateCoverageReading,
    state_rings: &StateRingsReading,
    trace: &TraceReading,
    anchor_check: &AnchorCheckReading,
    replayability: &ReplayabilityReport,
    unproven_final_step: Option<UnprovenFinalStep>,
    verify_only_refusal: Option<&str>,
    verify_only_unknown: Option<&str>,
    earlier_hash_remap_bytes: u64,
    driver_stamp_absent: bool,
) -> Vec<String> {
    let mut unknowns = Vec::new();

    if !scan.finalized {
        unknowns.push(
            "User frame counts, topic list, and time span were not scanned because the bag is not finalized or has unreadable data."
                .to_string(),
        );
        unknowns.push(
            "Attachment manifests (flashback.json, graph.yaml, record_coverage.json, state_coverage.json) could not be read because the bag has no readable summary footer.".to_string(),
        );
        return unknowns;
    }

    if capture_scope == bag_cmd::CaptureMetadataScope::SourceCapture
        && (matches!(flashback, FlashbackFullReading::Present(_))
            || matches!(coverage, CoverageReading::Present(_))
            || matches!(state_coverage, StateCoverageReading::Present(_)))
    {
        unknowns.push(
            "Copied capture metadata attachments (`flashback.json`, `record_coverage.json`, `state_coverage.json`) describe the source capture, not this sliced/migrated file."
                .to_string(),
        );
    }

    if matches!(flashback, FlashbackFullReading::Absent) && capture_coverage {
        unknowns.push(
            "Window capture marker (`window_capture: true`) is set in `__cerulion/record_coverage.json`, but `__cerulion/flashback.json` is missing; capture trigger causes and recorded replay eligibility are unknown."
                .to_string(),
        );
    }

    if let (
        FlashbackFullReading::Present(m),
        AnchorCheckReading::Verified { anchor_step, .. },
        TraceReading::Present {
            rank_first_steps, ..
        },
    ) = (flashback, anchor_check, trace)
    {
        let min_first_step = rank_first_steps.values().copied().min().unwrap_or(0);
        if min_first_step > 0 {
            if let Some(a) = m.anchor.as_ref() {
                let embedded = a.embedded.unwrap_or(false);
                if !embedded {
                    unknowns.push(format!(
                        "`__cerulion/flashback.json` records `anchor.embedded: false`, but `__cerulion/state` holds a verified checkpoint at step {anchor_step}; replay derives the resume step from the scheduler trace and does not gate on manifest anchor metadata."
                    ));
                } else if a.step != Some(*anchor_step) {
                    match a.step {
                        Some(ms) => unknowns.push(format!(
                            "`__cerulion/flashback.json` records `anchor.step: {ms}`, which disagrees with the verified `__cerulion/state` checkpoint at step {anchor_step}; replay derives the resume step from the scheduler trace and does not gate on `anchor.step`."
                        )),
                        None => unknowns.push(format!(
                            "`__cerulion/flashback.json` omits `anchor.step`, while `__cerulion/state` holds a verified checkpoint at step {anchor_step}; replay derives the resume step from the scheduler trace."
                        )),
                    }
                }
            }
        }
    }

    if let Some(why) = verify_only_refusal {
        unknowns.push(format!(
            "`cerulion bag play --resim all --verify` refuses this bag ({why}); neutral `--resim all` without `--verify` is unaffected."
        ));
    } else if let Some(why) = verify_only_unknown {
        unknowns.push(why.to_string());
    } else if let Some(tail) = unproven_final_step {
        match tail.previous_step {
            Some(prev) => unknowns.push(format!(
                "Final boundary-only step {} has no recorded work or successor; `cerulion bag play --resim --verify` excludes it and verifies through step {prev}.",
                tail.step
            )),
            None => unknowns.push(format!(
                "Single-worker capture contains only unproven boundary-only step {} with no recorded work or successor; `cerulion bag play --resim all --verify` refuses it (no proven steps), while neutral `--resim all` is unaffected.",
                tail.step
            )),
        }
    }

    let legacy_materialize_bytes = scan
        .legacy_upgrade_bytes
        .saturating_add(earlier_hash_remap_bytes);
    if legacy_materialize_bytes > 0
        && legacy_materialize_bytes <= cerulion_bag::LEGACY_UPGRADE_CAP_BYTES as u64
    {
        unknowns.push(format!(
            "Inspection skipped materializing {legacy_materialize_bytes} byte(s) of legacy wire-header upgrades or earlier-hash remaps; replay's frame-level precheck did not run."
        ));
    }

    if driver_stamp_absent
        && (matches!(
            replayability.rerun_from_start.status,
            CapabilityStatus::Supported | CapabilityStatus::Unknown
        ) || matches!(
            replayability.resume_saved_window.status,
            CapabilityStatus::Supported | CapabilityStatus::Unknown
        ))
    {
        unknowns.push(
            "This recording does not carry a `node_external` driver stamp in `__cerulion/recorder.json`; external (driver) node classification depends on the workspace build being replayed."
                .to_string(),
        );
    }

    if replayability.rerun_from_start.status == CapabilityStatus::Supported
        || replayability.resume_saved_window.status == CapabilityStatus::Supported
    {
        unknowns.push(
            "Whether matching workspace node builds, runtime parameters, and host environment are available cannot be established from the bag file alone.".to_string(),
        );
        unknowns.push(
            "This file alone does not prove that a replay has been run or succeeded.".to_string(),
        );
    }

    if trigger.status == TriggerStatus::Unknown {
        unknowns.push(
            "Why this window was captured and when it was triggered cannot be established from the file.".to_string(),
        );
    } else if matches!(flashback, FlashbackFullReading::Present(_))
        && trigger.timestamp_ns.is_none()
    {
        unknowns.push(
            "The exact trigger instant is not stored in `__cerulion/flashback.json`; window timestamps (`window.floor_ns`, `window.achieved_from_ns`, `window.ended_ns`) are on the recorder clock.".to_string(),
        );
    }

    if matches!(flashback, FlashbackFullReading::Malformed(_)) {
        unknowns.push(
            "Capture metadata in `__cerulion/flashback.json` could not be decoded.".to_string(),
        );
    }

    match coverage {
        CoverageReading::AbsentPre942 | CoverageReading::IndexUnreadable => {
            unknowns.push(
                "Whether other live topics existed on the machine during recording cannot be established (no record coverage manifest).".to_string(),
            );
        }
        CoverageReading::Malformed(_) => {
            unknowns.push(
                "Record coverage manifest `__cerulion/record_coverage.json` could not be decoded, so live-topic coverage is unknown.".to_string(),
            );
        }
        CoverageReading::Present(cov) if !cov.enumerated => {
            unknowns.push(
                "Live-service enumeration did not run during recording, so unrecorded live topics on the machine are unknown.".to_string(),
            );
        }
        CoverageReading::Present(cov) if cov.enumeration_failures > 0 => {
            unknowns.push(format!(
                "{} live-topic enumeration scan(s) failed during recording, so the list of unrecorded live topics may be incomplete.",
                cov.enumeration_failures
            ));
        }
        CoverageReading::Present(_) => {}
    }

    if matches!(
        state_rings,
        StateRingsReading::Present { verdict: None } | StateRingsReading::UnreadableValue { .. }
    ) {
        unknowns.push(
            "Whether this mid-run attach swept or declined the run's node-state rings could not be established from `__cerulion/run.json`.".to_string(),
        );
    }

    if replayability.resume_saved_window.status == CapabilityStatus::Unknown
        && matches!(flashback, FlashbackFullReading::Absent)
    {
        unknowns.push(
            "Per-node checkpoint coverage at the exact resume step was not verified from aggregate `__cerulion/state_coverage.json` alone.".to_string(),
        );
    }

    unknowns
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bag_cmd::ChannelScan;
    use cerulion_bagd::{RecordCoverage, StateCoverage, StateNodeCoverage};
    use std::collections::BTreeSet;

    fn sample_scan(finalized: bool, frames: u64) -> BagScan {
        BagScan {
            channels: if frames > 0 {
                vec![ChannelScan {
                    topic: "/imu".to_string(),
                    schema_name: "sensor_msgs/msg/Imu".to_string(),
                    schema_hash: Some(0x1122_3344_5566_7788),
                    hash_recipe: Some(2),
                    current_hash: None,
                    frames,
                    max_frame_len: 128,
                    first_log_time: Some(1_000),
                    last_log_time: Some(2_000),
                    has_rcp_command: false,
                }]
            } else {
                Vec::new()
            },
            total_frames: frames,
            backwards_log_times: 0,
            headerless_frames: 0,
            legacy_wire_header_topics: Vec::new(),
            legacy_passthrough_frames: 0,
            legacy_upgrade_bytes: 0,
            earlier_hash_topics: Vec::new(),
            earlier_hash_unmatched: Vec::new(),
            span_ns: (frames > 1).then_some(1_000),
            completeness: if finalized {
                "finalized".to_string()
            } else {
                "NOT FINALIZED - no readable summary footer".to_string()
            },
            finalized,
        }
    }

    fn base_inputs() -> BagInfoInputs {
        BagInfoInputs {
            bag_path: "test.mcap".to_string(),
            bag_path_utf8: true,
            scan: sample_scan(true, 10),
            capture_scope: bag_cmd::CaptureMetadataScope::ThisFile,
            frame_validity: FrameValiditySummary::default(),
            completeness_status: CompletenessStatus::Finalized,
            flashback: FlashbackFullReading::Absent,
            coverage: CoverageReading::AbsentPre942,
            state_coverage: StateCoverageReading::Absent,
            state_rings: StateRingsReading::NotAnAttach,
            graph: GraphAttachmentReading::Valid { ros2_entries: 0 },
            coordination: Some(RecordedCoordination::Lockstep { stamped: true }),
            recorder_refusal: None,
            trace: TraceReading::Present {
                records: 20,
                departure_records: 0,
                rank_first_steps: BTreeMap::from([(0, 0)]),
                rank_last_boundary_target_ns: BTreeMap::from([(0, 10_000_000_000)]),
            },
            trace_manifests: TraceManifestsReading::Valid {
                worker_ranks: vec![0],
            },
            anchor_check: AnchorCheckReading::Unchecked,
            unproven_final_step: None,
            earlier_hash_remap_bytes: 0,
            resim_precheck_refusal: None,
            resim_neutral_unknown: None,
            verify_only_refusal: None,
            verify_only_unknown: None,
            driver_stamp_absent: false,
        }
    }

    #[test]
    fn ordinary_recording_from_step_0_supports_play_and_rerun_not_resume() {
        let report = evaluate_bag_info(base_inputs());
        assert_eq!(report.report_version, REPORT_VERSION);
        assert_eq!(report.kind, BagKind::Recording);
        assert_eq!(report.trigger.status, TriggerStatus::NotApplicable);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Supported
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Supported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert!(report.limiting_reason.is_none());
        assert_eq!(report.next_step.action, NextStepAction::ResimVerify);
        assert_eq!(
            report.next_step.command.as_deref(),
            Some("cerulion bag play test.mcap --resim all --verify")
        );
        assert!(report
            .unknowns
            .iter()
            .any(|u| u.contains("does not prove that a replay has been run or succeeded")));
    }

    #[test]
    fn short_flashback_capture_without_checkpoint_can_still_rerun_from_start() {
        let mut inputs = base_inputs();
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            version: Some(1),
            seq: Some(3),
            pinned: Some(false),
            frames: Some(10),
            span_ms: Some(4_000),
            achieved_span_ms: Some(4_000),
            coverage_shortfall_ms: Some(0),
            floor_ns: Some(0),
            achieved_from_ns: Some(0),
            ended_ns: Some(4_000_000_000),
            window_span_ms: Some(30_000),
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "early trigger".to_string(),
            }],
            causes_dropped: Some(0),
            causes_dropped_exact: Some(true),
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(false),
                reason: Some("no_checkpoint_yet".to_string()),
                resimmable: Some(true),
                resimmable_reason: Some("Trace starts at step 0.".to_string()),
                ..Default::default()
            }),
            ..Default::default()
        }));

        let report = evaluate_bag_info(inputs);
        assert_eq!(report.kind, BagKind::FlashbackCapture);
        assert_eq!(report.trigger.status, TriggerStatus::Known);
        assert_eq!(report.trigger.causes.len(), 1);
        assert_eq!(report.trigger.causes[0].kind, "manual");
        assert_eq!(report.trigger.timestamp_ns, None);
        assert_eq!(report.trigger.timestamp_clock, TimestampClock::Unknown);
        assert_eq!(
            report.trigger.window.as_ref().and_then(|w| w.ended_ns),
            Some(4_000_000_000)
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Supported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert!(
            report.limiting_reason.is_none(),
            "short run starting at step 0 must not be marked unusable"
        );
        assert_eq!(report.next_step.action, NextStepAction::ResimVerify);
    }

    #[test]
    fn mid_run_flashback_with_embedded_complete_numeric_anchor_supports_resume() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 50,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 120)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 90_000_000_000)]),
        };
        let raw_json = r#"{
            "version": 1,
            "seq": 7,
            "ended_ns": 90000000000,
            "causes": [{"kind": "monitor_verdict", "subject": "stalled:local:/cmd_vel", "detail": "topic stalled for 500ms"}],
            "anchor": {
                "embedded": true,
                "run_id": 1,
                "step": 119,
                "nodes": 2,
                "complete": 2,
                "records": 2,
                "resimmable": true,
                "resim_covered_through_ns": 90000000000,
                "resimmable_reason": "Capture carries a complete anchor."
            }
        }"#;
        let parsed: FlashbackManifestFull =
            serde_json::from_str(raw_json).expect("numeric complete count must deserialize");
        inputs.flashback = FlashbackFullReading::Present(Box::new(parsed));
        inputs.anchor_check = AnchorCheckReading::Verified {
            anchor_step: 119,
            restored_nodes: 2,
        };

        let report = evaluate_bag_info(inputs);
        assert_eq!(report.trigger.status, TriggerStatus::Known);
        assert_eq!(report.trigger.causes[0].kind, "monitor_verdict");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Supported
        );
        assert!(report.limiting_reason.is_none());
        assert_eq!(report.next_step.action, NextStepAction::ResimVerify);
    }

    #[test]
    fn mid_run_flashback_with_idle_node_partial_count_and_resimmable_true_supports_resume() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 50,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 120)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 90_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            seq: Some(7),
            ended_ns: Some(90_000_000_000),
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "idle node skipped anchor".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: Some(119),
                nodes: Some(2),
                complete: Some(1),
                resimmable: Some(true),
                resim_covered_through_ns: Some(90_000_000_000),
                ..Default::default()
            }),
            ..Default::default()
        }));
        inputs.anchor_check = AnchorCheckReading::Verified {
            anchor_step: 119,
            restored_nodes: 1,
        };

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Supported
        );
        assert!(report.limiting_reason.is_none());
        assert_eq!(report.next_step.action, NextStepAction::ResimVerify);
    }

    #[test]
    fn sliced_flashback_whose_trace_ends_before_declared_covered_range_is_rejected() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 20,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 120)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 50_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            seq: Some(9),
            ended_ns: Some(90_000_000_000),
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "sliced".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: Some(119),
                nodes: Some(1),
                complete: Some(1),
                resimmable: Some(true),
                resim_covered_through_ns: Some(90_000_000_000),
                ..Default::default()
            }),
            ..Default::default()
        }));

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("trace_shorter_than_declared_range")
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::PlayRecordedMessages
        );
    }

    #[test]
    fn mid_run_flashback_without_checkpoint_never_claims_resume() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 50,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 120)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 90_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            seq: Some(8),
            ended_ns: Some(90_000_000_000),
            causes: vec![FlashbackCauseRaw {
                kind: "estop".to_string(),
                subject: "safety".to_string(),
                detail: "estop pressed".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(false),
                reason: Some("evicted".to_string()),
                resimmable: Some(false),
                resimmable_reason: Some("No checkpoint covers step 120.".to_string()),
                ..Default::default()
            }),
            ..Default::default()
        }));

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Supported
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("no_checkpoint")
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::PlayRecordedMessages
        );
    }

    #[test]
    fn mid_run_attach_recording_with_only_aggregate_state_coverage_reports_resume_unknown() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 30,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 40)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 50_000_000_000)]),
        };
        let mut sc = StateCoverage {
            version: 1,
            attached_mid_run: true,
            armed: None,
            rings_declared: 1,
            ring_ranks: BTreeMap::new(),
            state_record_format_version: Some(1),
            ranks_discovered: vec![0],
            ranks_missing: Vec::new(),
            rings_unavailable: BTreeMap::new(),
            records: 2,
            head_records_discarded: 0,
            malformed_records: 0,
            foreign_run_records: 0,
            nodes: BTreeMap::new(),
            unattributed_indices: BTreeMap::new(),
        };
        sc.nodes.insert(
            "controller".to_string(),
            StateNodeCoverage {
                ring: "r0".to_string(),
                node_idx: Some(0),
                anchors_complete: 2,
                anchors_torn: 0,
                anchors_skipped: 0,
                anchors_skipped_after_complete: 0,
                skip_causes: BTreeMap::new(),
                last_complete_step: Some(39),
                bytes: 64,
            },
        );
        inputs.state_coverage = StateCoverageReading::Present(Box::new(sc));

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unknown
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("checkpoint_step_unverified")
        );
        // Resume is unknown here, so the next step must not say re-execution
        // is unavailable; it offers neutral `--resim all` instead.
        assert_eq!(report.next_step.action, NextStepAction::Resim);
        assert!(!report
            .next_step
            .summary
            .contains("re-execution is unavailable"));
    }

    #[test]
    fn foreign_mcap_without_schema_descriptors_is_not_recommended_for_play() {
        let mut inputs = base_inputs();
        inputs.graph = GraphAttachmentReading::Absent;
        inputs.trace = TraceReading::Present {
            records: 0,
            departure_records: 0,
            rank_first_steps: BTreeMap::new(),
            rank_last_boundary_target_ns: BTreeMap::new(),
        };
        inputs.scan.channels[0].schema_hash = None;

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(report.next_step.action, NextStepAction::ReRecord);
    }

    #[test]
    fn mixed_schema_descriptor_channels_report_partial_playback() {
        let mut inputs = base_inputs();
        inputs.scan.channels.push(ChannelScan {
            topic: "/foreign".to_string(),
            schema_name: "unknown".to_string(),
            schema_hash: None,
            hash_recipe: None,
            current_hash: None,
            frames: 5,
            max_frame_len: 32,
            first_log_time: Some(1_000),
            last_log_time: Some(2_000),
            has_rcp_command: false,
        });
        inputs.scan.total_frames += 5;

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Supported
        );
        assert!(
            report
                .replayability
                .play_recorded_messages
                .reason
                .contains("Partial playback"),
            "expected partial playback wording, got: {}",
            report.replayability.play_recorded_messages.reason
        );
    }

    #[test]
    fn record_coverage_evidence_honors_lost_prefix_and_incomplete_pre_close_drain() {
        let cov_prefix: RecordCoverage = serde_json::from_value(serde_json::json!({
            "version": 1,
            "enumerated": true,
            "tapped": {
                "/imu": {
                    "source": "declared",
                    "frames_recorded": 10,
                    "attached_late": false,
                    "prefix_lost": 3
                }
            },
            "untapped": {}
        }))
        .expect("deserialize RecordCoverage with prefix_lost");
        let mut inputs = base_inputs();
        inputs.coverage = CoverageReading::Present(cov_prefix);
        let report_prefix = evaluate_bag_info(inputs);
        let cov_ev = report_prefix
            .evidence
            .iter()
            .find(|e| e.source == cerulion_bagd::RECORD_COVERAGE_ATTACHMENT)
            .expect("record coverage evidence");
        assert_eq!(cov_ev.fact, "incomplete");
        assert!(cov_ev.detail.contains("lost prefix"));

        let cov_drain = RecordCoverage {
            version: 1,
            enumerated: true,
            pre_close_drain_incomplete: Some(true),
            ..Default::default()
        };
        let mut inputs2 = base_inputs();
        inputs2.coverage = CoverageReading::Present(cov_drain);
        let report_drain = evaluate_bag_info(inputs2);
        let drain_ev = report_drain
            .evidence
            .iter()
            .find(|e| e.source == cerulion_bagd::RECORD_COVERAGE_ATTACHMENT)
            .expect("record coverage evidence");
        assert_eq!(drain_ev.fact, "incomplete");
        assert!(drain_ev.detail.contains("pre-close drain incomplete"));
    }

    #[test]
    fn bare_topic_recording_without_graph_or_trace_supports_play_only() {
        let mut inputs = base_inputs();
        inputs.graph = GraphAttachmentReading::Absent;
        inputs.trace = TraceReading::Present {
            records: 0,
            departure_records: 0,
            rank_first_steps: BTreeMap::new(),
            rank_last_boundary_target_ns: BTreeMap::new(),
        };

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Supported
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("missing_graph_yaml")
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::PlayRecordedMessages
        );
    }

    #[test]
    fn unfinalized_bag_reports_unknown_trigger_and_no_supported_replay() {
        let mut inputs = base_inputs();
        inputs.scan = sample_scan(false, 0);
        inputs.completeness_status = CompletenessStatus::TruncatedAtChunkBoundary;
        inputs.flashback = FlashbackFullReading::IndexUnreadable;
        inputs.graph = GraphAttachmentReading::IndexUnreadable;
        inputs.trace = TraceReading::IndexUnreadable;
        inputs.coordination = None;

        let report = evaluate_bag_info(inputs);
        assert_eq!(report.kind, BagKind::Unknown);
        assert!(!report.finalized);
        assert_eq!(report.trigger.status, TriggerStatus::Unknown);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("bag_not_finalized")
        );
        assert_eq!(report.next_step.action, NextStepAction::ReRecord);
        assert!(report.next_step.command.is_none());
    }

    #[test]
    fn malformed_flashback_manifest_keeps_trigger_and_replayability_unknown() {
        let mut inputs = base_inputs();
        inputs.flashback = FlashbackFullReading::Malformed("expected value at line 1".to_string());

        let report = evaluate_bag_info(inputs);
        assert_eq!(report.kind, BagKind::FlashbackCapture);
        assert_eq!(report.trigger.status, TriggerStatus::Unknown);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unknown
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("malformed_flashback_manifest")
        );
    }

    #[test]
    fn departure_records_in_trace_block_reexecution() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 15,
            departure_records: 1,
            rank_first_steps: BTreeMap::from([(0, 0)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 10_000_000_000)]),
        };

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("departure_in_trace")
        );
    }

    #[test]
    fn json_schema_keys_and_enum_strings_are_locked() {
        let mut inputs = base_inputs();
        inputs.graph = GraphAttachmentReading::Absent;
        inputs.trace = TraceReading::Present {
            records: 0,
            departure_records: 0,
            rank_first_steps: BTreeMap::new(),
            rank_last_boundary_target_ns: BTreeMap::new(),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            seq: Some(1),
            pinned: Some(false),
            ended_ns: Some(1_000),
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "note".to_string(),
            }],
            ..Default::default()
        }));
        let report = evaluate_bag_info(inputs);
        let v = serde_json::to_value(&report).expect("serialize report");

        let keys = |obj: &serde_json::Value| -> BTreeSet<String> {
            obj.as_object()
                .expect("JSON object")
                .keys()
                .cloned()
                .collect()
        };

        assert_eq!(
            keys(&v),
            BTreeSet::from(
                [
                    "bag",
                    "cerulion_version",
                    "completeness",
                    "evidence",
                    "finalized",
                    "kind",
                    "limiting_reason",
                    "next_step",
                    "replayability",
                    "report_version",
                    "summary",
                    "trigger",
                    "unknowns",
                ]
                .map(str::to_string)
            )
        );
        assert_eq!(
            keys(&v["completeness"]),
            BTreeSet::from(["detail", "status"].map(str::to_string))
        );
        assert_eq!(
            keys(&v["trigger"]),
            BTreeSet::from(
                [
                    "causes",
                    "causes_dropped",
                    "causes_dropped_exact",
                    "status",
                    "timestamp_clock",
                    "timestamp_ns",
                    "window",
                ]
                .map(str::to_string)
            )
        );
        assert_eq!(
            keys(&v["trigger"]["causes"][0]),
            BTreeSet::from(["detail", "kind", "subject"].map(str::to_string))
        );
        assert_eq!(
            keys(&v["replayability"]),
            BTreeSet::from(
                [
                    "play_recorded_messages",
                    "rerun_from_start",
                    "resume_saved_window",
                ]
                .map(str::to_string)
            )
        );
        for mode in [
            "play_recorded_messages",
            "rerun_from_start",
            "resume_saved_window",
        ] {
            assert_eq!(
                keys(&v["replayability"][mode]),
                BTreeSet::from(["reason", "status"].map(str::to_string))
            );
        }
        assert_eq!(
            keys(&v["limiting_reason"]),
            BTreeSet::from(["code", "message"].map(str::to_string))
        );
        assert_eq!(
            keys(&v["next_step"]),
            BTreeSet::from(["action", "command", "summary"].map(str::to_string))
        );

        // Lock exact enum wire strings.
        assert_eq!(
            serde_json::to_value(BagKind::FlashbackCapture).unwrap(),
            "flashback_capture"
        );
        assert_eq!(
            serde_json::to_value(BagKind::Recording).unwrap(),
            "recording"
        );
        assert_eq!(serde_json::to_value(BagKind::Unknown).unwrap(), "unknown");

        assert_eq!(
            serde_json::to_value(CompletenessStatus::Finalized).unwrap(),
            "finalized"
        );
        assert_eq!(
            serde_json::to_value(CompletenessStatus::TruncatedAtChunkBoundary).unwrap(),
            "truncated_at_chunk_boundary"
        );
        assert_eq!(
            serde_json::to_value(CompletenessStatus::TornTail).unwrap(),
            "torn_tail"
        );
        assert_eq!(
            serde_json::to_value(CompletenessStatus::Unreadable).unwrap(),
            "unreadable"
        );
        assert_eq!(
            serde_json::to_value(CompletenessStatus::NotFinalized).unwrap(),
            "not_finalized"
        );

        assert_eq!(serde_json::to_value(TriggerStatus::Known).unwrap(), "known");
        assert_eq!(
            serde_json::to_value(TriggerStatus::NotApplicable).unwrap(),
            "not_applicable"
        );
        assert_eq!(
            serde_json::to_value(TriggerStatus::Unknown).unwrap(),
            "unknown"
        );

        assert_eq!(
            serde_json::to_value(TimestampClock::RecorderClock).unwrap(),
            "recorder_clock"
        );
        assert_eq!(
            serde_json::to_value(TimestampClock::Unknown).unwrap(),
            "unknown"
        );

        assert_eq!(
            serde_json::to_value(CapabilityStatus::Supported).unwrap(),
            "supported"
        );
        assert_eq!(
            serde_json::to_value(CapabilityStatus::Unsupported).unwrap(),
            "unsupported"
        );
        assert_eq!(
            serde_json::to_value(CapabilityStatus::Unknown).unwrap(),
            "unknown"
        );

        assert_eq!(
            serde_json::to_value(NextStepAction::ResimVerify).unwrap(),
            "resim_verify"
        );
        assert_eq!(
            serde_json::to_value(NextStepAction::PlayRecordedMessages).unwrap(),
            "play_recorded_messages"
        );
        assert_eq!(
            serde_json::to_value(NextStepAction::ReRecord).unwrap(),
            "re_record"
        );
    }

    #[test]
    fn missing_invalid_and_gap_trace_manifests_block_reexecution() {
        let mut missing = base_inputs();
        missing.trace_manifests = TraceManifestsReading::Missing;
        let r_missing = evaluate_bag_info(missing);
        assert_eq!(
            r_missing.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            r_missing.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            r_missing.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("missing_trace_manifest")
        );

        let mut invalid = base_inputs();
        invalid.trace_manifests = TraceManifestsReading::Invalid("bad json".to_string());
        let r_invalid = evaluate_bag_info(invalid);
        assert_eq!(
            r_invalid.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("invalid_trace_manifest")
        );

        let mut gap = base_inputs();
        gap.trace_manifests = TraceManifestsReading::Gap {
            missing_rank: 1,
            present: vec![0, 2],
        };
        let r_gap = evaluate_bag_info(gap);
        assert_eq!(
            r_gap.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("trace_manifest_gap")
        );
    }

    #[test]
    fn single_rank_free_run_mid_run_evaluates_checkpoints_while_multi_rank_refuses() {
        let mut single = base_inputs();
        single.coordination = Some(RecordedCoordination::FreeRun);
        single.trace = TraceReading::Present {
            records: 30,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 40)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 50_000_000_000)]),
        };
        single.trace_manifests = TraceManifestsReading::Valid {
            worker_ranks: vec![0],
        };
        let mut sc = StateCoverage {
            version: 1,
            attached_mid_run: true,
            armed: None,
            rings_declared: 1,
            ring_ranks: BTreeMap::new(),
            state_record_format_version: Some(1),
            ranks_discovered: vec![0],
            ranks_missing: Vec::new(),
            rings_unavailable: BTreeMap::new(),
            records: 2,
            head_records_discarded: 0,
            malformed_records: 0,
            foreign_run_records: 0,
            nodes: BTreeMap::new(),
            unattributed_indices: BTreeMap::new(),
        };
        sc.nodes.insert(
            "controller".to_string(),
            StateNodeCoverage {
                ring: "r0".to_string(),
                node_idx: Some(0),
                anchors_complete: 2,
                anchors_torn: 0,
                anchors_skipped: 0,
                anchors_skipped_after_complete: 0,
                skip_causes: BTreeMap::new(),
                last_complete_step: Some(39),
                bytes: 64,
            },
        );
        single.state_coverage = StateCoverageReading::Present(Box::new(sc));

        let r_single = evaluate_bag_info(single.clone());
        assert_eq!(
            r_single.replayability.resume_saved_window.status,
            CapabilityStatus::Unknown
        );
        assert_eq!(
            r_single.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("checkpoint_step_unverified")
        );

        let mut multi = single;
        multi.trace = TraceReading::Present {
            records: 30,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 40), (1, 40)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 5_000_000_000), (1, 5_000_000_000)]),
        };
        multi.trace_manifests = TraceManifestsReading::Valid {
            worker_ranks: vec![0, 1],
        };
        let r_multi = evaluate_bag_info(multi);
        assert_eq!(
            r_multi.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            r_multi.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("free_run_resume_unsupported")
        );
    }

    #[test]
    fn enumeration_failures_appear_in_evidence_and_unknowns_even_when_enumerated() {
        let cov = RecordCoverage {
            version: 1,
            enumerated: true,
            enumeration_failures: 2,
            ..Default::default()
        };
        let mut inputs = base_inputs();
        inputs.coverage = CoverageReading::Present(cov);
        let report = evaluate_bag_info(inputs);
        let cov_ev = report
            .evidence
            .iter()
            .find(|e| e.source == cerulion_bagd::RECORD_COVERAGE_ATTACHMENT)
            .expect("record coverage evidence");
        assert_eq!(cov_ev.fact, "incomplete");
        assert!(cov_ev.detail.contains("2 failed enumeration scan(s)"));
        assert!(report
            .unknowns
            .iter()
            .any(|u| u.contains("2 live-topic enumeration scan(s) failed")));
    }

    #[test]
    fn evaluation_is_deterministic_across_runs() {
        let a = serde_json::to_string_pretty(&evaluate_bag_info(base_inputs())).unwrap();
        let b = serde_json::to_string_pretty(&evaluate_bag_info(base_inputs())).unwrap();
        assert_eq!(a, b);
    }

    #[test]
    fn shell_quote_arg_quotes_paths_with_spaces_and_single_quotes() {
        assert_eq!(shell_quote_arg("/tmp/a.mcap"), "/tmp/a.mcap");
        assert_eq!(shell_quote_arg("/tmp/my bag.mcap"), "'/tmp/my bag.mcap'");
        assert_eq!(shell_quote_arg("/tmp/it's.mcap"), "'/tmp/it'\\''s.mcap'");
    }

    #[test]
    fn f1_sliced_flashback_keeping_end_with_stale_checkpoint_step_is_rejected() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 30,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 150)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 90_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            seq: Some(11),
            ended_ns: Some(90_000_000_000),
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "sliced head".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: Some(119),
                nodes: Some(1),
                complete: Some(1),
                resimmable: Some(true),
                resim_covered_through_ns: Some(90_000_000_000),
                ..Default::default()
            }),
            ..Default::default()
        }));
        inputs.anchor_check =
            AnchorCheckReading::Refused("no complete checkpoint at step 149".to_string());

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::PlayRecordedMessages
        );
    }

    #[test]
    fn f2_large_legacy_bag_exceeding_upgrade_cap_is_not_playable() {
        let mut inputs = base_inputs();
        inputs.graph = GraphAttachmentReading::Absent;
        inputs.trace = TraceReading::Present {
            records: 0,
            departure_records: 0,
            rank_first_steps: BTreeMap::new(),
            rank_last_boundary_target_ns: BTreeMap::new(),
        };
        inputs.trace_manifests = TraceManifestsReading::Missing;
        inputs.scan.legacy_wire_header_topics = vec!["/imu".to_string()];
        inputs.scan.legacy_upgrade_bytes = cerulion_bag::LEGACY_UPGRADE_CAP_BYTES as u64 + 1;

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(report.next_step.action, NextStepAction::UpgradeOrMigrate);
        assert!(report.next_step.command.is_none());
    }

    #[test]
    fn f3_multi_worker_free_run_late_join_supported_for_continuous_rejected_for_rolling() {
        let mut continuous = base_inputs();
        continuous.coordination = Some(RecordedCoordination::FreeRun);
        continuous.trace_manifests = TraceManifestsReading::Valid {
            worker_ranks: vec![0, 1],
        };
        continuous.trace = TraceReading::Present {
            records: 40,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 0), (1, 5)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 1_000_000_000), (1, 1_000_000_000)]),
        };
        continuous.coverage = CoverageReading::Present(RecordCoverage {
            version: 1,
            enumerated: true,
            window_capture: false,
            ..Default::default()
        });

        let r_cont = evaluate_bag_info(continuous.clone());
        assert_eq!(
            r_cont.replayability.rerun_from_start.status,
            CapabilityStatus::Supported
        );
        assert_eq!(r_cont.next_step.action, NextStepAction::ResimVerify);

        let mut rolling = continuous;
        rolling.coverage = CoverageReading::Present(RecordCoverage {
            version: 1,
            enumerated: true,
            window_capture: true,
            ..Default::default()
        });
        let r_roll = evaluate_bag_info(rolling);
        assert_eq!(
            r_roll.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            r_roll.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
    }

    #[test]
    fn f4_leading_dash_bag_path_is_escaped_in_next_step_command() {
        let mut inputs = base_inputs();
        inputs.bag_path = "-capture.mcap".to_string();
        let report = evaluate_bag_info(inputs);
        let cmd = report
            .next_step
            .command
            .as_deref()
            .expect("command present");
        assert!(
            cmd.contains("./-capture.mcap") || cmd.contains("-- -capture.mcap"),
            "leading-dash path must not look like a flag: {cmd}"
        );
    }

    #[test]
    fn f6_trace_with_valid_step_0_and_unsupported_record_type_blocks_replay() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::trace_ring::TraceRingRecord;
        use cerulion_core::wire::WireHeader;

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("bad_trace_rec.mcap");
        let schema_hash = 0x1111_2222_3333_4444;
        let topics = vec![TopicSchema {
            topic: "/imu".to_string(),
            schema_name: "sensor_msgs/msg/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create");
        let mut buf = vec![0u8; WireHeader::SIZE + 8];
        let mut hdr = WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = buf.len() as u32;
        hdr.write_to_buf(&mut buf);
        writer
            .write_message("/imu", 1, 10_000_000, 10_000_000, &[&buf])
            .expect("write msg");
        let good = TraceRingRecord {
            step: 0,
            fire_time_ns: 10_000_000,
            duration_ns: 0,
            node_idx: 0,
            global_level: 0,
            record_type: RECORD_TYPE_STEP_BOUNDARY,
            reserved: 0,
        };
        let bad = TraceRingRecord {
            step: 0,
            fire_time_ns: 10_000_000,
            duration_ns: 0,
            node_idx: 0,
            global_level: 0,
            record_type: 99,
            reserved: 0,
        };
        writer
            .write_scheduler_trace(0, good.fire_time_ns, good.fire_time_ns, &good)
            .expect("write good");
        writer
            .write_scheduler_trace(1, bad.fire_time_ns, bad.fire_time_ns, &bad)
            .expect("write bad");
        writer
            .write_attachment(
                "graph.yaml",
                "application/yaml",
                0,
                0,
                b"name: g\nnodes:\n  - id: n\n    type: t\n",
            )
            .expect("graph");
        writer
            .write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                br#"{"node_ids":["n"]}"#,
            )
            .expect("manifest");
        writer.finalize().expect("finalize");

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_ne!(report.next_step.action, NextStepAction::ResimVerify);
    }

    #[test]
    fn f7_non_utf8_bag_path_flag_omits_command_on_all_platforms() {
        let mut utf8_inputs = base_inputs();
        utf8_inputs.bag_path = "bag.mcap".to_string();
        utf8_inputs.bag_path_utf8 = true;
        let utf8_report = evaluate_bag_info(utf8_inputs);
        assert_eq!(utf8_report.next_step.action, NextStepAction::ResimVerify);
        assert!(utf8_report.next_step.command.is_some());

        let mut inputs = base_inputs();
        inputs.bag_path = "bag_\u{fffd}.mcap".to_string();
        inputs.bag_path_utf8 = false;
        let report = evaluate_bag_info(inputs);
        assert_eq!(report.next_step.action, NextStepAction::ResimVerify);
        assert!(
            report.next_step.command.is_none(),
            "non-UTF-8 path must omit lossy command, got: {:?}",
            report.next_step.command
        );
    }

    // macOS APFS rejects non-UTF-8 filenames with EILSEQ (os error 92).
    #[cfg(target_os = "linux")]
    #[test]
    fn f7_non_utf8_bag_path_never_emits_replacement_char_command() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::wire::WireHeader;
        use std::ffi::OsString;
        use std::os::unix::ffi::OsStringExt;

        let dir = tempfile::tempdir().expect("tempdir");
        let mut raw_name = b"bag_".to_vec();
        raw_name.push(0xff);
        raw_name.extend_from_slice(b".mcap");
        let path = dir.path().join(OsString::from_vec(raw_name));

        let schema_hash = 0x1111_2222_3333_4444;
        let topics = vec![TopicSchema {
            topic: "/imu".to_string(),
            schema_name: "sensor_msgs/msg/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create");
        let mut buf = vec![0u8; WireHeader::SIZE + 8];
        let mut hdr = WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = buf.len() as u32;
        hdr.write_to_buf(&mut buf);
        writer
            .write_message("/imu", 1, 10_000_000, 10_000_000, &[&buf])
            .expect("write msg");
        writer.finalize().expect("finalize");

        let report = bag_info_report(&path, None).expect("report");
        assert!(
            report.next_step.command.is_none(),
            "non-UTF-8 path must omit lossy command, got: {:?}",
            report.next_step.command
        );
    }

    #[test]
    fn f8_descriptor_channel_with_all_rejected_frames_is_not_playable() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::wire::WireHeader;

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("all_rejected.mcap");
        let channel_hash = 0x1111_2222_3333_4444;
        let wrong_hash = 0x9999_8888_7777_6666;
        let topics = vec![TopicSchema {
            topic: "/imu".to_string(),
            schema_name: "sensor_msgs/msg/Imu".to_string(),
            schema_hash: channel_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create");
        let mut buf = vec![0u8; WireHeader::SIZE + 8];
        let mut hdr = WireHeader::new(wrong_hash, 1, 10_000_000);
        hdr.total_size = buf.len() as u32;
        hdr.write_to_buf(&mut buf);
        writer
            .write_message("/imu", 1, 10_000_000, 10_000_000, &[&buf])
            .expect("write msg");
        writer.finalize().expect("finalize");

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(report.next_step.action, NextStepAction::ReRecord);
    }

    #[test]
    fn f9_multi_worker_free_run_missing_rank_1_boundary_stream_blocks_replay() {
        let mut inputs = base_inputs();
        inputs.coordination = Some(RecordedCoordination::FreeRun);
        inputs.trace_manifests = TraceManifestsReading::Valid {
            worker_ranks: vec![0, 1],
        };
        inputs.trace = TraceReading::Present {
            records: 10,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 0)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 1_000_000_000)]),
        };

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_ne!(report.next_step.action, NextStepAction::ResimVerify);
    }

    fn write_minimal_replayable_bag(
        path: &Path,
        graph_yaml: &str,
        trace_records: &[cerulion_core::trace_ring::TraceRingRecord],
        extra_attachments: &[(&str, &str, &[u8])],
    ) {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::wire::WireHeader;

        let schema_hash = 0x1111_2222_3333_4444;
        let topics = vec![TopicSchema {
            topic: "/test_graph/n1/imu".to_string(),
            schema_name: "sensor_msgs/msg/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(path, BagWriterConfig::default(), &topics).expect("create bag");
        let mut buf = vec![0u8; WireHeader::SIZE + 8];
        let mut hdr = WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = buf.len() as u32;
        hdr.write_to_buf(&mut buf);
        writer
            .write_message("/test_graph/n1/imu", 1, 10_000_000, 10_000_000, &[&buf])
            .expect("write msg");
        for (i, rec) in trace_records.iter().enumerate() {
            writer
                .write_scheduler_trace(i as u32, rec.fire_time_ns, rec.fire_time_ns, rec)
                .expect("write trace");
        }
        writer
            .write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "application/yaml",
                10_000_000,
                10_000_000,
                graph_yaml.as_bytes(),
            )
            .expect("write graph");
        let mut has_manifest = false;
        for (name, mime, data) in extra_attachments {
            if *name == "__cerulion/trace_manifest_rank0.json" {
                has_manifest = true;
            }
            writer
                .write_attachment(name, mime, 10_000_000, 10_000_000, data)
                .expect("write extra attachment");
        }
        if !has_manifest {
            writer
                .write_attachment(
                    "__cerulion/trace_manifest_rank0.json",
                    "application/json",
                    10_000_000,
                    10_000_000,
                    br#"{"rank":0,"node_ids":["n1"]}"#,
                )
                .expect("write manifest");
        }
        writer.finalize().expect("finalize bag");
    }

    fn minimal_valid_graph_yaml() -> &'static str {
        "prefix: test_graph\nnodes:\n  - id: n1\n    type: sensor\n    outputs:\n      - name: imu\n        schema: sensor_msgs/Imu\n"
    }

    fn boundary_rec(step: u64, fire_time_ns: u64) -> cerulion_core::trace_ring::TraceRingRecord {
        cerulion_core::trace_ring::TraceRingRecord {
            step,
            fire_time_ns,
            duration_ns: 0,
            node_idx: 0,
            global_level: 0,
            record_type: RECORD_TYPE_STEP_BOUNDARY,
            reserved: 0,
        }
    }

    #[test]
    fn r2_f01_flashback_capture_close_is_not_reported_as_trigger_time() {
        let mut inputs = base_inputs();
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            seq: Some(7),
            pinned: Some(false),
            floor_ns: Some(10_000_000_000),
            achieved_from_ns: Some(10_000_000_000),
            ended_ns: Some(40_000_000_000),
            span_ms: Some(30_000),
            achieved_span_ms: Some(30_000),
            coverage_shortfall_ms: Some(0),
            window_span_ms: Some(30_000),
            window_cap_bytes: None,
            truncated_frames: Some(0),
            topics_with_no_frames: Some(0),
            causes: vec![FlashbackCauseRaw {
                kind: "panic".to_string(),
                subject: "n1".to_string(),
                detail: "boom".to_string(),
            }],
            causes_dropped: Some(0),
            causes_dropped_exact: Some(true),
            anchor: None,
            ..Default::default()
        }));

        let report = evaluate_bag_info(inputs);
        assert_eq!(report.trigger.status, TriggerStatus::Known);
        assert_eq!(
            report.trigger.timestamp_ns, None,
            "capture close ended_ns must not be reported as trigger timestamp_ns"
        );
        assert_eq!(report.trigger.timestamp_clock, TimestampClock::Unknown);
        assert_eq!(
            report.trigger.window.as_ref().and_then(|w| w.ended_ns),
            Some(40_000_000_000)
        );
    }

    #[test]
    fn r2_f02_sliced_bag_marks_copied_coverage_and_state_coverage_as_source_capture() {
        let dir = tempfile::tempdir().expect("tempdir");
        let src = dir.path().join("src.mcap");
        let sliced = dir.path().join("sliced.mcap");

        let trace = vec![boundary_rec(0, 10_000_000)];
        let flashback = br#"{"seq":1,"ended_ns":20000000,"causes":[{"kind":"manual"}]}"#;
        let mut sc = StateCoverage {
            version: 1,
            attached_mid_run: false,
            armed: None,
            rings_declared: 1,
            ring_ranks: BTreeMap::new(),
            ranks_discovered: Vec::new(),
            ranks_missing: Vec::new(),
            rings_unavailable: BTreeMap::new(),
            state_record_format_version: Some(
                cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION,
            ),
            records: 2,
            head_records_discarded: 0,
            malformed_records: 0,
            foreign_run_records: 0,
            nodes: BTreeMap::new(),
            unattributed_indices: BTreeMap::new(),
        };
        sc.nodes.insert(
            "n1".to_string(),
            cerulion_bagd::StateNodeCoverage {
                ring: "r0".to_string(),
                node_idx: Some(0),
                anchors_complete: 1,
                anchors_torn: 0,
                anchors_skipped: 0,
                anchors_skipped_after_complete: 0,
                skip_causes: BTreeMap::new(),
                last_complete_step: Some(0),
                bytes: 32,
            },
        );
        let state_cov = serde_json::to_vec(&sc).expect("serialize state_cov");
        let rec_cov = br#"{"version":1,"tapped":{},"untapped":{},"enumerated":true}"#;

        write_minimal_replayable_bag(
            &src,
            minimal_valid_graph_yaml(),
            &trace,
            &[
                (
                    cerulion_bagd::FLASHBACK_ATTACHMENT,
                    "application/json",
                    flashback,
                ),
                (
                    cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    &state_cov,
                ),
                (
                    cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                    "application/json",
                    rec_cov,
                ),
            ],
        );

        crate::bag_slice::bag_slice(
            &src,
            &sliced,
            &crate::bag_slice::SliceOptions {
                t0: None,
                t1: None,
                topics: Vec::new(),
                compression: None,
            },
        )
        .expect("slice bag");

        let report = bag_info_report(&sliced, None).expect("report sliced");
        for source_name in [
            cerulion_bagd::FLASHBACK_ATTACHMENT,
            cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
            cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
        ] {
            let item = report
                .evidence
                .iter()
                .find(|e| e.source == source_name)
                .unwrap_or_else(|| panic!("missing evidence item for {source_name}"));
            assert!(
                item.detail.to_ascii_lowercase().contains("source capture"),
                "evidence for {source_name} must identify source-capture scope, got: {:?}",
                item
            );
        }
    }

    #[test]
    fn r2_f03_mid_run_flashback_without_state_records_does_not_claim_resume_supported() {
        use cerulion_core::trace_ring::{TraceRingRecord, RECORD_TYPE_FIRE};

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("mid_run_no_state.mcap");
        let trace = vec![
            boundary_rec(10, 100_000_000),
            TraceRingRecord {
                step: 10,
                fire_time_ns: 100_000_000,
                duration_ns: 0,
                node_idx: 0,
                global_level: 0,
                record_type: RECORD_TYPE_FIRE,
                reserved: 0,
            },
        ];
        let flashback = br#"{
            "seq": 1,
            "ended_ns": 100000000,
            "causes": [{"kind": "manual"}],
            "anchor": {
                "embedded": true,
                "step": 9,
                "resimmable": true,
                "resim_covered_through_ns": 100000000
            }
        }"#;
        write_minimal_replayable_bag(
            &path,
            minimal_valid_graph_yaml(),
            &trace,
            &[(
                cerulion_bagd::FLASHBACK_ATTACHMENT,
                "application/json",
                flashback,
            )],
        );

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "bag without __cerulion/state records must not claim resume supported: {:?}",
            report.replayability.resume_saved_window
        );
    }

    #[test]
    fn r2_f04_torn_bag_reports_unscanned_counts_as_unknown() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("torn.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        write_minimal_replayable_bag(&path, minimal_valid_graph_yaml(), &trace, &[]);

        let bytes = std::fs::read(&path).expect("read bag");
        std::fs::write(&path, &bytes[..bytes.len().saturating_sub(128)]).expect("truncate bag");

        let report = bag_info_report(&path, None).expect("report torn");
        let v = serde_json::to_value(&report).expect("serialize");
        assert!(
            v["summary"]["total_frames"].is_null(),
            "unscanned torn bag must report total_frames as null, got: {}",
            v["summary"]["total_frames"]
        );
        assert!(
            v["summary"]["topic_count"].is_null(),
            "unscanned torn bag must report topic_count as null, got: {}",
            v["summary"]["topic_count"]
        );
        assert!(
            report
                .unknowns
                .iter()
                .any(|u| u.to_ascii_lowercase().contains("not scanned")),
            "unscanned torn bag must note unscanned counts in unknowns: {:?}",
            report.unknowns
        );
    }

    #[test]
    fn r2_f05_non_consecutive_step_boundaries_block_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("gap_boundaries.mcap");
        let trace = vec![boundary_rec(0, 10_000_000), boundary_rec(2, 20_000_000)];
        write_minimal_replayable_bag(&path, minimal_valid_graph_yaml(), &trace, &[]);

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "non-consecutive boundaries must block replay: {:?}",
            report.replayability.rerun_from_start
        );
    }

    #[test]
    fn r2_f06_finalized_bag_with_corrupt_chunk_crc_is_not_finalized_or_playable() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("corrupt_chunk.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        write_minimal_replayable_bag(&path, minimal_valid_graph_yaml(), &trace, &[]);

        let mut bytes = std::fs::read(&path).expect("read bag");
        let needle = b"sensor_msgs/msg/Imu";
        let pos = bytes
            .windows(needle.len())
            .position(|w| w == needle)
            .expect("find schema string in first chunk");
        bytes[pos] ^= 0x01;
        std::fs::write(&path, &bytes).expect("write corrupt bag");

        let report = bag_info_report(&path, None).expect("report corrupt");
        assert!(
            !report.finalized,
            "corrupt chunk must not be reported finalized"
        );
        assert_ne!(report.completeness.status, CompletenessStatus::Finalized);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(report.next_step.action, NextStepAction::ReRecord);
    }

    #[test]
    fn r2_f07_recorder_trace_format_too_new_or_invalid_blocks_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let trace = vec![boundary_rec(0, 10_000_000)];

        for (label, json) in [
            ("too_new", br#"{"trace_format":99}"#.as_slice()),
            ("negative", br#"{"trace_format":-1}"#.as_slice()),
        ] {
            let path = dir.path().join(format!("fmt_{label}.mcap"));
            write_minimal_replayable_bag(
                &path,
                minimal_valid_graph_yaml(),
                &trace,
                &[(
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    json,
                )],
            );
            let report = bag_info_report(&path, None).expect("report");
            assert_eq!(
                report.replayability.rerun_from_start.status,
                CapabilityStatus::Unsupported,
                "recorder.json ({label}) must block rerun_from_start: {:?}",
                report.replayability.rerun_from_start
            );
            assert_ne!(report.next_step.action, NextStepAction::ResimVerify);
        }
    }

    #[test]
    fn r2_f08_large_legacy_bag_exceeding_upgrade_cap_blocks_rerun_and_resume() {
        let mut inputs = base_inputs();
        inputs.scan.legacy_upgrade_bytes = cerulion_bag::LEGACY_UPGRADE_CAP_BYTES as u64 + 1;

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_ne!(report.next_step.action, NextStepAction::ResimVerify);
    }

    #[test]
    fn r2_f08b_earlier_hash_remap_exceeding_upgrade_cap_blocks_resim_but_allows_play() {
        let mut inputs = base_inputs();
        inputs.scan.legacy_upgrade_bytes = 0;
        inputs.scan.earlier_hash_topics = vec!["/imu".to_string()];
        inputs.earlier_hash_remap_bytes = cerulion_bag::LEGACY_UPGRADE_CAP_BYTES as u64 + 1;
        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Supported,
            "plain bag play streams earlier-hash remaps without materializing"
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "exceeding LEGACY_UPGRADE_CAP_BYTES via earlier-hash remaps must block rerun_from_start"
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "exceeding LEGACY_UPGRADE_CAP_BYTES via earlier-hash remaps must block resume_saved_window"
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("legacy_upgrade_cap_exceeded")
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::PlayRecordedMessages
        );
    }

    #[test]
    fn r2_f09_aggregate_incomplete_state_coverage_alone_does_not_reject_resume() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 10,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 5)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 1_000_000_000)]),
        };
        let mut sc = StateCoverage {
            version: 1,
            attached_mid_run: false,
            armed: None,
            rings_declared: 1,
            ring_ranks: BTreeMap::new(),
            ranks_discovered: Vec::new(),
            ranks_missing: Vec::new(),
            rings_unavailable: BTreeMap::new(),
            state_record_format_version: Some(
                cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION,
            ),
            records: 4,
            head_records_discarded: 0,
            malformed_records: 0,
            foreign_run_records: 0,
            nodes: BTreeMap::new(),
            unattributed_indices: BTreeMap::new(),
        };
        sc.nodes.insert(
            "n1".to_string(),
            cerulion_bagd::StateNodeCoverage {
                ring: "r0".to_string(),
                node_idx: Some(0),
                anchors_complete: 2,
                anchors_torn: 1,
                anchors_skipped: 0,
                anchors_skipped_after_complete: 0,
                skip_causes: BTreeMap::new(),
                last_complete_step: Some(4),
                bytes: 64,
            },
        );
        assert!(
            sc.is_incomplete(),
            "fixture must have aggregate is_incomplete() == true"
        );
        inputs.state_coverage = StateCoverageReading::Present(Box::new(sc));

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unknown,
            "aggregate state_coverage incompleteness alone must not reject resume: {:?}",
            report.replayability.resume_saved_window
        );
    }

    #[test]
    fn r2_f10_embedded_graph_failing_validate_graph_blocks_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("dup_node.mcap");
        let dup_graph =
            "name: dup\nnodes:\n  - id: n1\n    type: sensor\n  - id: n1\n    type: sensor\n";
        let trace = vec![boundary_rec(0, 10_000_000)];
        write_minimal_replayable_bag(&path, dup_graph, &trace, &[]);

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "graph failing validate_graph must block replay: {:?}",
            report.replayability.rerun_from_start
        );
    }

    #[test]
    fn r2_f11_single_worker_capture_with_only_unproven_boundary_step_blocks_verify_rerun() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("single_unproven_step.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        let flashback = br#"{
            "seq": 1,
            "ended_ns": 10000000,
            "causes": [{"kind": "manual"}],
            "anchor": {
                "embedded": false,
                "resimmable": true,
                "resim_covered_through_ns": 10000000
            },
            "handoff": {
                "trace_end_cut_steps": 0
            }
        }"#;
        write_minimal_replayable_bag(
            &path,
            minimal_valid_graph_yaml(),
            &trace,
            &[(
                cerulion_bagd::FLASHBACK_ATTACHMENT,
                "application/json",
                flashback,
            )],
        );

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Supported,
            "neutral --resim all supports single-worker capture with unproven boundary-only step: {:?}",
            report.replayability.rerun_from_start
        );
        assert_eq!(report.next_step.action, NextStepAction::Resim);
        let cmd = report
            .next_step
            .command
            .as_deref()
            .expect("neutral resim command");
        assert!(cmd.contains("--resim all") && !cmd.contains("--verify"));
    }

    fn r3_valid_graph_yaml() -> &'static str {
        "prefix: test_graph\nnodes:\n  - id: n1\n    type: sensor\n    outputs:\n      - name: imu\n        schema: sensor_msgs/Imu\n"
    }

    fn write_r3_bag(
        path: &Path,
        topic: &str,
        graph_yaml: &str,
        trace_records: &[cerulion_core::trace_ring::TraceRingRecord],
        state_records: &[Vec<u8>],
        extra_attachments: &[(&str, &str, &[u8])],
    ) {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::wire::WireHeader;

        let schema_hash = 0x1234_5678_9abc_def0u64;
        let topics = vec![TopicSchema {
            topic: topic.to_string(),
            schema_name: "sensor_msgs/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(path, BagWriterConfig::default(), &topics).expect("create r3 bag");
        let mut buf = vec![0u8; WireHeader::SIZE + 8];
        let mut hdr = WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = buf.len() as u32;
        hdr.write_to_buf(&mut buf);
        writer
            .write_message(topic, 1, 10_000_000, 10_000_000, &[&buf])
            .expect("write msg");
        for (i, rec) in trace_records.iter().enumerate() {
            writer
                .write_scheduler_trace(i as u32, rec.fire_time_ns, rec.fire_time_ns, rec)
                .expect("write trace");
        }
        for (i, raw) in state_records.iter().enumerate() {
            writer
                .write_message(
                    cerulion_bag::STATE_TOPIC,
                    i as u32,
                    10_000_000,
                    10_000_000,
                    &[raw.as_slice()],
                )
                .expect("write state record");
        }
        writer
            .write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "application/yaml",
                10_000_000,
                10_000_000,
                graph_yaml.as_bytes(),
            )
            .expect("write graph");
        let mut has_manifest = false;
        for (name, mime, data) in extra_attachments {
            if *name == "__cerulion/trace_manifest_rank0.json" {
                has_manifest = true;
            }
            writer
                .write_attachment(name, mime, 10_000_000, 10_000_000, data)
                .expect("write extra attachment");
        }
        if !has_manifest {
            writer
                .write_attachment(
                    "__cerulion/trace_manifest_rank0.json",
                    "application/json",
                    10_000_000,
                    10_000_000,
                    br#"{"rank":0,"node_ids":["n1"]}"#,
                )
                .expect("write manifest");
        }
        writer.finalize().expect("finalize r3 bag");
    }

    fn fire_rec(
        step: u64,
        fire_time_ns: u64,
        node_idx: u32,
    ) -> cerulion_core::trace_ring::TraceRingRecord {
        cerulion_core::trace_ring::TraceRingRecord {
            step,
            fire_time_ns,
            duration_ns: 0,
            node_idx,
            global_level: 0,
            record_type: cerulion_core::trace_ring::RECORD_TYPE_FIRE,
            reserved: 0,
        }
    }

    fn stop_rec(
        step: u64,
        fire_time_ns: u64,
        node_idx: u32,
    ) -> cerulion_core::trace_ring::TraceRingRecord {
        cerulion_core::trace_ring::TraceRingRecord {
            step,
            fire_time_ns,
            duration_ns: 0,
            node_idx,
            global_level: 1,
            record_type: cerulion_core::trace_ring::RECORD_TYPE_NODE_STOP,
            reserved: 0,
        }
    }

    fn minimal_anchor_record(run_id: u64, step: u64, node_idx: u32) -> Vec<u8> {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_FINAL_V2, STATE_RECORD_FORMAT_VERSION,
        };
        let payload = [0u8; 4];
        encode_record(
            &StateRecordHeader {
                run_id,
                step,
                node_idx,
                part: 0,
                kind: RECORD_KIND_FINAL_V2,
                len: payload.len() as u32,
                rank: 0,
                format_version: STATE_RECORD_FORMAT_VERSION,
            },
            &payload,
        )
        .to_vec()
    }

    #[test]
    fn r3_f01_zstd_corrupt_chunk_reports_unfinalized_json_instead_of_error() {
        let dir = tempfile::tempdir().expect("tempdir");
        let src = dir.path().join("src.mcap");
        let zstd_path = dir.path().join("zstd.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        write_r3_bag(
            &src,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[],
        );

        crate::bag_slice::bag_slice(
            &src,
            &zstd_path,
            &crate::bag_slice::SliceOptions {
                t0: None,
                t1: None,
                topics: Vec::new(),
                compression: Some(cerulion_bag::ChunkCompression::Zstd { level: 3 }),
            },
        )
        .expect("slice with zstd");

        // Flip bytes inside the first chunk's compressed stream (opcode 6 = Chunk).
        let mut bytes = std::fs::read(&zstd_path).expect("read zstd bag");
        let mut pos = 8usize;
        let mut flipped = false;
        while pos + 9 <= bytes.len() {
            let op = bytes[pos];
            let len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
            let body_start = pos + 9;
            let body_end = body_start + len;
            if op == 6 && body_end <= bytes.len() && len > 64 {
                for b in &mut bytes[body_end - 32..body_end - 8] {
                    *b ^= 0xFF;
                }
                flipped = true;
                break;
            }
            pos = body_end;
        }
        assert!(flipped, "must locate a zstd chunk to corrupt");
        std::fs::write(&zstd_path, &bytes).expect("write corrupt zstd bag");

        let report = bag_info_report(&zstd_path, None)
            .expect("corrupt zstd chunk must return JSON report, not Err");
        assert_ne!(
            report.completeness.status,
            CompletenessStatus::Finalized,
            "corrupt zstd chunk must not be reported finalized"
        );
        assert!(report.summary.total_frames.is_none());
        assert_eq!(
            report.replayability.play_recorded_messages.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(report.next_step.action, NextStepAction::ReRecord);
    }

    #[test]
    fn r3_f02_fire_without_step_boundary_blocks_rerun() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("fire_no_boundary.mcap");
        let trace = vec![
            boundary_rec(0, 10_000_000),
            fire_rec(0, 10_000_000, 0),
            fire_rec(1, 20_000_000, 0),
        ];
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[],
        );

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "FIRE at step 1 without STEP_BOUNDARY must block rerun: {:?}",
            report.replayability.rerun_from_start
        );
    }

    #[test]
    fn r3_f03_lossy_reexecuted_topic_blocks_resume_in_both_flashback_and_plain_branches() {
        let dir = tempfile::tempdir().expect("tempdir");
        let trace = vec![boundary_rec(2, 20_000_000), fire_rec(2, 20_000_000, 0)];
        let state_recs = vec![minimal_anchor_record(1, 1, 0)];
        let state_cov = serde_json::json!({
            "version": 1,
            "attached_mid_run": false,
            "rings_declared": 1,
            "ring_ranks": {"r0": 0},
            "ranks_discovered": [0],
            "ranks_missing": [],
            "rings_unavailable": {},
            "state_record_format_version": cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION,
            "records": 1,
            "head_records_discarded": 0,
            "malformed_records": 0,
            "foreign_run_records": 0,
            "nodes": {
                "n1": {
                    "ring": "r0",
                    "node_idx": 0,
                    "anchors_complete": 1,
                    "anchors_torn": 0,
                    "anchors_skipped": 0,
                    "anchors_skipped_after_complete": 0,
                    "skip_causes": {},
                    "last_complete_step": 1,
                    "bytes": 64
                }
            },
            "unattributed_indices": {}
        });
        let state_cov_bytes = serde_json::to_vec(&state_cov).unwrap();
        let rec_cov = br#"{
            "version": 1,
            "tapped": {
                "/test_graph/n1/imu": {
                    "source": "declared",
                    "attached_late": false,
                    "prefix_lost": 3
                }
            },
            "untapped": {},
            "enumerated": true,
            "window_capture": true
        }"#;
        let flashback = br#"{
            "seq": 1,
            "ended_ns": 20000000,
            "causes": [{"kind": "manual"}],
            "anchor": {
                "embedded": true,
                "step": 1,
                "resimmable": true,
                "resim_covered_through_ns": 20000000
            }
        }"#;

        let non_driver_rec = br#"{"trace_format":13,"node_external":{"n1":false}}"#;

        // Case A: Flashback branch (flashback.json present).
        let fb_path = dir.path().join("lossy_fb.mcap");
        write_r3_bag(
            &fb_path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &state_recs,
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    non_driver_rec,
                ),
                (
                    cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    &state_cov_bytes,
                ),
                (
                    cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                    "application/json",
                    rec_cov,
                ),
                (
                    cerulion_bagd::FLASHBACK_ATTACHMENT,
                    "application/json",
                    flashback,
                ),
            ],
        );
        let fb_report = bag_info_report(&fb_path, None).expect("fb report");
        assert_eq!(
            fb_report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "lossy re-executed topic must block Flashback resume: {:?}",
            fb_report.replayability.resume_saved_window
        );

        // Case B: Non-Flashback verified-anchor branch (flashback.json absent).
        let plain_path = dir.path().join("lossy_plain.mcap");
        write_r3_bag(
            &plain_path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &state_recs,
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    non_driver_rec,
                ),
                (
                    cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    &state_cov_bytes,
                ),
                (
                    cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                    "application/json",
                    rec_cov,
                ),
            ],
        );
        let plain_report = bag_info_report(&plain_path, None).expect("plain report");
        assert_eq!(
            plain_report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "lossy re-executed topic must block non-Flashback resume: {:?}",
            plain_report.replayability.resume_saved_window
        );
    }

    #[test]
    fn r3_f04_window_capture_without_flashback_manifest_reports_capture_and_unknown_trigger() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("window_no_fb.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        let rec_cov =
            br#"{"version":1,"tapped":{},"untapped":{},"enumerated":true,"window_capture":true}"#;
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[(
                cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                "application/json",
                rec_cov,
            )],
        );

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.kind,
            BagKind::FlashbackCapture,
            "window_capture: true without flashback.json must report flashback_capture"
        );
        assert_eq!(
            report.trigger.status,
            TriggerStatus::Unknown,
            "window_capture: true without flashback.json must report trigger unknown"
        );
    }

    #[test]
    fn r3_f05_migrated_bag_ignores_copied_source_capture_resimmable_false() {
        let dir = tempfile::tempdir().expect("tempdir");
        let src = dir.path().join("legacy_cap.mcap");
        let migrated = dir.path().join("migrated_cap.mcap");
        let legacy_graph = "prefix: test_graph\npolicy: {}\nnodes:\n  - id: n1\n    type: sensor\n    outputs:\n      - name: imu\n        schema: sensor_msgs/Imu\n";
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        let flashback = br#"{
            "seq": 1,
            "ended_ns": 10000000,
            "causes": [{"kind": "manual"}],
            "anchor": {
                "embedded": false,
                "resimmable": false,
                "resimmable_reason": "source capture had legacy graph"
            }
        }"#;
        write_r3_bag(
            &src,
            "/test_graph/n1/imu",
            legacy_graph,
            &trace,
            &[],
            &[(
                cerulion_bagd::FLASHBACK_ATTACHMENT,
                "application/json",
                flashback,
            )],
        );

        crate::bag_migrate::bag_migrate(
            &src,
            &crate::bag_migrate::MigrateOptions {
                out: Some(migrated.clone()),
                dry_run: false,
                assume_yes: true,
                schemas_dir: None,
            },
            crate::bag_migrate::MigrationStamp::at_epoch_ns(10_000_000),
            false,
            &mut |_| Ok(true),
        )
        .expect("migrate bag");

        let report = bag_info_report(&migrated, None).expect("report migrated");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unknown,
            "migrated bag with copied resimmable=false must report rerun_from_start=unknown (neither unsupported nor supported): {:?}",
            report.replayability.rerun_from_start
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::Resim,
            "migrated bag with copied resimmable=false must offer neutral --resim all without --verify: {:?}",
            report.next_step
        );
        assert!(
            !report
                .next_step
                .command
                .as_deref()
                .unwrap_or("")
                .contains("--verify"),
            "migrated bag with copied resimmable=false must not recommend --verify: {:?}",
            report.next_step.command
        );
    }

    #[test]
    fn r3_f06_invalid_recorder_driver_stamp_blocks_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        for (name, rec_json) in [
            (
                "bad_type.mcap",
                br#"{"trace_format":13,"node_external":{"n1":"no"}}"#.as_slice(),
            ),
            (
                "unknown_node.mcap",
                br#"{"trace_format":13,"node_external":{"n1":false,"ghost":true}}"#.as_slice(),
            ),
        ] {
            let path = dir.path().join(name);
            write_r3_bag(
                &path,
                "/test_graph/n1/imu",
                r3_valid_graph_yaml(),
                &trace,
                &[],
                &[(
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    rec_json,
                )],
            );
            let report = bag_info_report(&path, None).expect("report");
            assert_eq!(
                report.replayability.rerun_from_start.status,
                CapabilityStatus::Unsupported,
                "{name}: invalid driver_stamp must block rerun: {:?}",
                report.replayability.rerun_from_start
            );
        }
    }

    #[test]
    fn r3_f07_unproven_single_worker_final_step_keeps_neutral_resim_supported() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("single_unproven_neutral.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        let flashback = br#"{
            "seq": 1,
            "ended_ns": 10000000,
            "causes": [{"kind": "manual"}],
            "anchor": {
                "embedded": false,
                "resimmable": true,
                "resim_covered_through_ns": 10000000
            },
            "handoff": {
                "trace_end_cut_steps": 0
            }
        }"#;
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[(
                cerulion_bagd::FLASHBACK_ATTACHMENT,
                "application/json",
                flashback,
            )],
        );

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Supported,
            "neutral --resim all supports single-worker unproven final step: {:?}",
            report.replayability.rerun_from_start
        );
        assert_ne!(
            report.next_step.action,
            NextStepAction::ResimVerify,
            "must not recommend --verify when only step is unproven"
        );
        let cmd = report
            .next_step
            .command
            .as_deref()
            .expect("neutral resim command");
        assert!(
            cmd.contains("--resim all"),
            "expected neutral --resim all command, got: {cmd}"
        );
        assert!(
            !cmd.contains("--verify"),
            "command must not include --verify, got: {cmd}"
        );
    }

    #[test]
    fn r3_audit_malformed_env_json_blocks_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("bad_env.mcap");
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[(
                cerulion_bagd::ENV_JSON_ATTACHMENT,
                "application/json",
                b"[1,2,3]",
            )],
        );
        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "non-object env.json must block replay: {:?}",
            report.replayability.rerun_from_start
        );
    }

    #[test]
    fn r3_audit_unmodelled_topic_blocks_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("unmodelled_topic.mcap");
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        write_r3_bag(
            &path,
            "/unmodelled/foreign",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[],
        );
        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "unmodelled topic not marked discovered must block replay: {:?}",
            report.replayability.rerun_from_start
        );
    }

    #[test]
    fn r3_audit_graph_node_missing_from_rank_manifest_blocks_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("missing_node_manifest.mcap");
        let two_node_graph = "prefix: test_graph\nnodes:\n  - id: n1\n    type: sensor\n    outputs:\n      - name: imu\n        schema: sensor_msgs/Imu\n  - id: n2\n    type: sink\n";
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        let recorder = serde_json::json!({
            "trace_format": cerulion_core::trace_ring::SUPPORTED_TRACE_FORMAT,
            "coordination": "free_run",
        });
        let rec_bytes = serde_json::to_vec(&recorder).expect("recorder json");
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            two_node_graph,
            &trace,
            &[],
            &[(
                cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                "application/json",
                &rec_bytes,
            )],
        );
        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "free-run graph node missing from trace manifest must block replay: {:?}",
            report.replayability.rerun_from_start
        );
    }

    #[test]
    fn r3_audit_unexpected_stop_record_on_old_trace_format_blocks_replay() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("old_format_stop.mcap");
        let trace = vec![
            boundary_rec(0, 10_000_000),
            fire_rec(0, 10_000_000, 0),
            stop_rec(0, 10_000_000, 0),
        ];
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[(
                cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                "application/json",
                br#"{"trace_format":11}"#,
            )],
        );
        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "NODE_STOP record on trace_format < 12 must block replay: {:?}",
            report.replayability.rerun_from_start
        );
    }

    #[test]
    fn free_run_fed_bag_with_consumed_edge_does_not_recommend_verify_without_node_metadata() {
        let dir = tempfile::tempdir().expect("tempdir");
        let graph = "prefix: test_graph\nnodes:\n  - id: n1\n    type: relay\n    inputs:\n      - name: cam\n        source: /test_graph/ext/cam\n    outputs:\n      - name: imu\n        schema: sensor_msgs/Imu\n";
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        let recorder = serde_json::json!({
            "trace_format": cerulion_core::trace_ring::SUPPORTED_TRACE_FORMAT,
            "coordination": "free_run",
            "node_external": { "n1": false }
        });
        let rec_bytes = serde_json::to_vec(&recorder).expect("recorder json");

        // Subcase 1: manifest lacks `inputs` table -> bag-only precondition refuses `--verify`.
        let no_inputs_path = dir.path().join("free_run_fed_no_inputs.mcap");
        write_r3_bag(
            &no_inputs_path,
            "/test_graph/n1/imu",
            graph,
            &trace,
            &[],
            &[(
                cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                "application/json",
                &rec_bytes,
            )],
        );
        let report_no_inputs = bag_info_report(&no_inputs_path, None).expect("report");
        assert_eq!(
            report_no_inputs.replayability.rerun_from_start.status,
            CapabilityStatus::Supported,
            "neutral --resim all should remain supported: {:?}",
            report_no_inputs.replayability.rerun_from_start
        );
        assert_eq!(
            report_no_inputs.next_step.action,
            NextStepAction::Resim,
            "free-run fed bag without inputs table must not recommend --verify: {:?}",
            report_no_inputs.next_step
        );
        assert!(!report_no_inputs
            .next_step
            .command
            .as_deref()
            .unwrap_or("")
            .contains("--verify"));
        assert!(
            report_no_inputs
                .unknowns
                .iter()
                .any(|u| u.contains("--verify") && u.contains("refuses this bag")),
            "unknowns must explain bag-only --verify refusal: {:?}",
            report_no_inputs.unknowns
        );

        // Subcase 2: manifest carries valid `inputs` and `rims` (`per_edge`) ->
        // bag-only preconditions pass, full feed admission requires workspace node metadata,
        // so `--verify` is unknown and not recommended while neutral `--resim all` is supported.
        let with_inputs_path = dir.path().join("free_run_fed_with_inputs.mcap");
        let manifest_with_inputs = serde_json::json!({
            "rank": 0,
            "node_ids": ["n1"],
            "inputs": { "n1": ["cam"] },
            "read_log_capacity": 0,
            "read_log_capacities": { "n1": [[0, 0, 64]] }
        });
        let manifest_bytes = serde_json::to_vec(&manifest_with_inputs).expect("manifest json");
        write_r3_bag(
            &with_inputs_path,
            "/test_graph/n1/imu",
            graph,
            &trace,
            &[],
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    &rec_bytes,
                ),
                (
                    "__cerulion/trace_manifest_rank0.json",
                    "application/json",
                    &manifest_bytes,
                ),
            ],
        );
        let report = bag_info_report(&with_inputs_path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Supported,
            "neutral --resim all should remain supported: {:?}",
            report.replayability.rerun_from_start
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::Resim,
            "free-run fed bag must not recommend --verify without node metadata: {:?}",
            report.next_step
        );
        assert!(
            !report
                .next_step
                .command
                .as_deref()
                .unwrap_or("")
                .contains("--verify"),
            "next_step.command must not include --verify: {:?}",
            report.next_step.command
        );
        assert!(
            report
                .unknowns
                .iter()
                .any(|u| u.contains("--verify") && u.contains("read identity")),
            "unknowns must explain why --verify is not recommended: {:?}",
            report.unknowns
        );
    }

    fn framed_anchor_record(run_id: u64, step: u64, node_idx: u32) -> Vec<u8> {
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_FINAL_V2, STATE_RECORD_FORMAT_VERSION,
        };
        let mut sink = cerulion_core::state::VecSink::new();
        cerulion_core::state_restore::capture_anchor_blob(&7u64, &mut sink)
            .expect("capture framed anchor blob");
        let payload = sink.into_inner();
        encode_record(
            &StateRecordHeader {
                run_id,
                step,
                node_idx,
                part: 0,
                kind: RECORD_KIND_FINAL_V2,
                len: payload.len() as u32,
                rank: 0,
                format_version: STATE_RECORD_FORMAT_VERSION,
            },
            &payload,
        )
        .to_vec()
    }

    #[test]
    fn unstamped_lossy_mid_run_bag_reports_resume_unknown_with_driver_stamp_note() {
        let dir = tempfile::tempdir().expect("tempdir");
        let trace = vec![boundary_rec(5, 50_000_000), fire_rec(5, 50_000_000, 0)];
        let state = framed_anchor_record(1, 4, 0);
        let state_cov = serde_json::json!({
            "version": 1,
            "attached_mid_run": false,
            "rings_declared": 1,
            "ring_ranks": {"r0": 0},
            "ranks_discovered": [0],
            "ranks_missing": [],
            "rings_unavailable": {},
            "state_record_format_version": cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION,
            "records": 1,
            "head_records_discarded": 0,
            "malformed_records": 0,
            "foreign_run_records": 0,
            "nodes": {
                "n1": {
                    "ring": "r0",
                    "node_idx": 0,
                    "anchors_complete": 1,
                    "anchors_torn": 0,
                    "anchors_skipped": 0,
                    "anchors_skipped_after_complete": 0,
                    "skip_causes": {},
                    "last_complete_step": 4,
                    "bytes": 64
                }
            },
            "unattributed_indices": {}
        });
        let state_cov_bytes = serde_json::to_vec(&state_cov).expect("state_cov json");
        let cov_bytes = br#"{
            "version": 1,
            "tapped": {
                "/test_graph/n1/imu": {
                    "source": "declared",
                    "frames_recorded": 1,
                    "attached_late": false,
                    "prefix_lost": 3
                }
            },
            "untapped": {},
            "enumerated": true,
            "window_capture": true
        }"#;

        // Case A: unstamped recorder.json (no `node_external`) -> resume must be Unknown
        // with the missing driver-stamp note in unknowns.
        let unstamped_path = dir.path().join("unstamped_lossy.mcap");
        let unstamped_rec = br#"{"trace_format":13}"#;
        write_r3_bag(
            &unstamped_path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            std::slice::from_ref(&state),
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    unstamped_rec,
                ),
                (
                    cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    &state_cov_bytes,
                ),
                (
                    cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                    "application/json",
                    cov_bytes,
                ),
            ],
        );
        let unstamped_report = bag_info_report(&unstamped_path, None).expect("unstamped report");
        assert_eq!(
            unstamped_report.replayability.resume_saved_window.status,
            CapabilityStatus::Unknown,
            "unstamped lossy mid-run bag must report resume unknown, not unsupported: {:?}",
            unstamped_report.replayability.resume_saved_window
        );
        assert!(
            unstamped_report
                .unknowns
                .iter()
                .any(|u| u.contains("node_external")),
            "unknowns must name missing node_external driver stamp: {:?}",
            unstamped_report.unknowns
        );

        // Case B: stamped with `n1: false` (non-driver) -> resume must be Unsupported.
        let non_driver_path = dir.path().join("stamped_non_driver_lossy.mcap");
        let non_driver_rec = br#"{"trace_format":13,"node_external":{"n1":false}}"#;
        write_r3_bag(
            &non_driver_path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            std::slice::from_ref(&state),
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    non_driver_rec,
                ),
                (
                    cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    &state_cov_bytes,
                ),
                (
                    cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                    "application/json",
                    cov_bytes,
                ),
            ],
        );
        let non_driver_report = bag_info_report(&non_driver_path, None).expect("non-driver report");
        assert_eq!(
            non_driver_report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "stamped non-driver lossy topic must block resume: {:?}",
            non_driver_report.replayability.resume_saved_window
        );

        // Case C: stamped with `n1: true` (driver) -> resume must be Supported.
        let driver_path = dir.path().join("stamped_driver_lossy.mcap");
        let driver_rec = br#"{"trace_format":13,"node_external":{"n1":true}}"#;
        write_r3_bag(
            &driver_path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[state],
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    driver_rec,
                ),
                (
                    cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    &state_cov_bytes,
                ),
                (
                    cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                    "application/json",
                    cov_bytes,
                ),
            ],
        );
        let driver_report = bag_info_report(&driver_path, None).expect("driver report");
        assert_eq!(
            driver_report.replayability.resume_saved_window.status,
            CapabilityStatus::Supported,
            "stamped driver-only lossy topic must allow resume: {:?}",
            driver_report.replayability.resume_saved_window
        );
    }

    #[test]
    fn r5_real_torn_or_crc_damaged_bag_still_returns_json_report() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r5_crc_damaged.mcap");
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[],
        );
        // Corrupt a data byte inside the bag while keeping the MCAP footer
        // readable so `reader.completeness()` reports a real CRC/torn-tail
        // damage rather than a typed reader limit.
        let mut bytes = std::fs::read(&path).expect("read bag");
        let mid = bytes.len() / 2;
        bytes[mid] ^= 0xff;
        std::fs::write(&path, &bytes).expect("write damaged bag");

        let report = bag_info_report(&path, None)
            .expect("genuine CRC/torn-tail damage must still return a JSON report");
        assert!(!report.finalized);
        assert!(
            matches!(
                report.completeness.status,
                CompletenessStatus::TornTail | CompletenessStatus::Unreadable
            ),
            "expected torn_tail or unreadable for CRC-damaged bag, got {:?}",
            report.completeness
        );
        assert_eq!(report.next_step.action, NextStepAction::ReRecord);
    }

    #[test]
    fn reader_limit_classifier_distinguishes_limits_from_corruption() {
        use cerulion_bag::{BagError, CompressionErrorKind};

        assert!(is_reader_limit_bag_error(
            &BagError::UnsupportedWireHeader {
                topic: "/a".to_string(),
                version: 7,
            }
        ));
        assert!(is_reader_limit_bag_error(&BagError::LegacyUpgrade {
            reason: "cap exceeded".to_string(),
        }));
        assert!(is_reader_limit_bag_error(&BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            reason: "decompressed bag exceeds limit".to_string(),
        }));
        assert!(is_reader_limit_bag_error(&BagError::Compression {
            kind: CompressionErrorKind::Unsupported,
            reason: "unsupported codec".to_string(),
        }));
        assert!(!is_reader_limit_bag_error(&BagError::Compression {
            kind: CompressionErrorKind::Codec,
            reason: "zstd CRC32 mismatch".to_string(),
        }));
        assert!(!is_reader_limit_bag_error(&BagError::Malformed {
            reason: "truncated chunk".to_string(),
        }));
    }

    #[test]
    fn huge_unvalidated_trace_rank_without_manifests_completes_fast_without_oom() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::wire::WireHeader;

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("huge_rank_no_manifest.mcap");
        let schema_hash = 0x1111_2222_3333_4444u64;
        let topics = [TopicSchema {
            topic: "/test_graph/n1/imu".to_string(),
            schema_name: "sensor_msgs/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create bag");
        let mut frame = vec![0u8; WireHeader::SIZE + 8];
        let mut hdr = WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = frame.len() as u32;
        hdr.write_to_buf(&mut frame);
        writer
            .write_message("/test_graph/n1/imu", 1, 10_000_000, 10_000_000, &[&frame])
            .expect("write frame");
        let mut bad_rank_boundary = boundary_rec(0, 10_000_000);
        bad_rank_boundary.reserved = 20_000_000;
        writer
            .write_scheduler_trace(0, 10_000_000, 10_000_000, &bad_rank_boundary)
            .expect("write trace");
        writer
            .write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "application/yaml",
                10_000_000,
                10_000_000,
                r3_valid_graph_yaml().as_bytes(),
            )
            .expect("write graph");
        // Deliberately omit trace_manifest_rank0.json.
        writer.finalize().expect("finalize");

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("missing_trace_manifest"),
            "missing manifest must be the limiting reason: {:?}",
            report.limiting_reason
        );
    }

    #[test]
    fn source_capture_scopes_anchor_window_shortfall_and_state_rings_evidence() {
        let mut inputs = base_inputs();
        inputs.capture_scope = bag_cmd::CaptureMetadataScope::SourceCapture;
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            span_ms: Some(45_002),
            achieved_span_ms: Some(44_999),
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "test".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: Some(10),
                nodes: Some(2),
                complete: Some(2),
                resimmable: Some(true),
                resimmable_reason: Some("complete".to_string()),
                ..Default::default()
            }),
            ..Default::default()
        }));
        inputs.state_rings = StateRingsReading::Present {
            verdict: Some("swept 2 node state rings".to_string()),
        };

        let report = evaluate_bag_info(inputs);
        let anchor_ev = report
            .evidence
            .iter()
            .find(|e| e.fact == "source_capture_anchor_embedded")
            .expect("source_capture_anchor_embedded evidence item");
        assert!(
            anchor_ev.detail.starts_with("Copied from source capture"),
            "anchor detail must carry source-capture scope: {}",
            anchor_ev.detail
        );
        let shortfall_ev = report
            .evidence
            .iter()
            .find(|e| e.fact == "source_capture_window_shortfall")
            .expect("source_capture_window_shortfall evidence item");
        assert!(
            shortfall_ev
                .detail
                .starts_with("Copied from source capture"),
            "window_shortfall detail must carry source-capture scope: {}",
            shortfall_ev.detail
        );
        let rings_ev = report
            .evidence
            .iter()
            .find(|e| e.fact == "source_capture_state_rings_decision")
            .expect("source_capture_state_rings_decision evidence item");
        assert!(
            rings_ev.detail.starts_with("Copied from source capture"),
            "state_rings detail must carry source-capture scope: {}",
            rings_ev.detail
        );
    }

    #[test]
    fn unknown_reexecution_next_step_does_not_say_reexecution_unavailable() {
        let dir = tempfile::tempdir().expect("tempdir");
        let trace = vec![boundary_rec(5, 50_000_000), fire_rec(5, 50_000_000, 0)];
        let state = framed_anchor_record(1, 4, 0);
        let state_cov = serde_json::json!({
            "version": 1,
            "attached_mid_run": false,
            "rings_declared": 1,
            "ring_ranks": {"r0": 0},
            "ranks_discovered": [0],
            "ranks_missing": [],
            "rings_unavailable": {},
            "state_record_format_version": cerulion_core::state_ring::STATE_RECORD_FORMAT_VERSION,
            "records": 1,
            "head_records_discarded": 0,
            "malformed_records": 0,
            "foreign_run_records": 0,
            "nodes": {
                "n1": {
                    "ring": "r0",
                    "node_idx": 0,
                    "anchors_complete": 1,
                    "anchors_torn": 0,
                    "anchors_skipped": 0,
                    "anchors_skipped_after_complete": 0,
                    "skip_causes": {},
                    "last_complete_step": 4,
                    "bytes": 64
                }
            },
            "unattributed_indices": {}
        });
        let state_cov_bytes = serde_json::to_vec(&state_cov).expect("state_cov json");
        let cov_bytes = br#"{
            "version": 1,
            "tapped": {
                "/test_graph/n1/imu": {
                    "source": "declared",
                    "frames_recorded": 1,
                    "attached_late": false,
                    "prefix_lost": 3
                }
            },
            "untapped": {},
            "enumerated": true,
            "window_capture": true
        }"#;
        let path = dir.path().join("unstamped_lossy_next_step.mcap");
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            std::slice::from_ref(&state),
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    br#"{"trace_format":13}"#,
                ),
                (
                    cerulion_bagd::STATE_COVERAGE_ATTACHMENT,
                    "application/json",
                    &state_cov_bytes,
                ),
                (
                    cerulion_bagd::RECORD_COVERAGE_ATTACHMENT,
                    "application/json",
                    cov_bytes,
                ),
            ],
        );
        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unknown,
            "fixture must report resume unknown: {:?}",
            report.replayability.resume_saved_window
        );
        assert_ne!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Supported
        );
        assert!(
            !report
                .next_step
                .summary
                .contains("re-execution is unavailable"),
            "unknown re-execution must not be described as unavailable: {:?}",
            report.next_step
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::Resim,
            "unknown re-execution should offer resim: {:?}",
            report.next_step
        );
        let cmd = report
            .next_step
            .command
            .as_deref()
            .expect("resim command for a UTF-8 path");
        assert!(
            cmd.contains("--resim all") && !cmd.contains("--verify"),
            "command must be neutral resim: {cmd}"
        );
        assert!(
            report
                .next_step
                .summary
                .contains("depends on the workspace"),
            "summary must say the outcome depends on the workspace: {:?}",
            report.next_step
        );
    }

    #[test]
    fn r5_wire_header_v7_fails_identically_to_human_bag_info() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r5_wire_header_v7.mcap");
        let trace = vec![boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[],
        );
        let needle = cerulion_bag::SchemaDescriptor::new(0x1234_5678_9abc_def0u64, 8).encode();
        let mut patched_desc = needle;
        patched_desc[18..20].copy_from_slice(&7u16.to_le_bytes());
        let mut bytes = std::fs::read(&path).expect("read bag");
        let mut idx = 0usize;
        while let Some(rel) = bytes[idx..].windows(needle.len()).position(|w| w == needle) {
            let pos = idx + rel;
            bytes[pos..pos + needle.len()].copy_from_slice(&patched_desc);
            idx = pos + needle.len();
        }
        let data_end_hdr: [u8; 9] = [0x0f, 4, 0, 0, 0, 0, 0, 0, 0];
        let de_pos = bytes
            .windows(data_end_hdr.len())
            .rposition(|w| w == data_end_hdr)
            .expect("locate DataEnd record");
        bytes[de_pos + 9..de_pos + 13].copy_from_slice(&0u32.to_le_bytes());
        let len = bytes.len();
        bytes[len - 12..len - 8].copy_from_slice(&0u32.to_le_bytes());
        std::fs::write(&path, &bytes).expect("write v7 bag");

        let human_err = bag_cmd::bag_info(&path, None)
            .expect_err("human bag info must fail on wire header v7")
            .to_string();
        let json_err = bag_info_report(&path, None)
            .expect_err("bag info --json must fail on wire header v7 instead of partial report")
            .to_string();
        assert_eq!(json_err, human_err);
    }

    #[test]
    fn r5_unsupported_compression_fails_identically_to_human_bag_info() {
        let dir = tempfile::tempdir().expect("tempdir");
        let src = dir.path().join("r5_src.mcap");
        let path = dir.path().join("r5_lz4_chunk.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        write_r3_bag(
            &src,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[],
        );
        crate::bag_slice::bag_slice(
            &src,
            &path,
            &crate::bag_slice::SliceOptions {
                t0: None,
                t1: None,
                topics: Vec::new(),
                compression: Some(cerulion_bag::ChunkCompression::Zstd { level: 3 }),
            },
        )
        .expect("slice with zstd");

        // Replace compression string "zstd" with unsupported "lz4 " in chunk
        // header and chunk index, and zero DataEnd / summary CRCs.
        let mut bytes = std::fs::read(&path).expect("read");
        let mut patched = 0usize;
        let mut idx = 0usize;
        while let Some(rel) = bytes[idx..].windows(4).position(|w| w == b"zstd") {
            let pos = idx + rel;
            bytes[pos..pos + 4].copy_from_slice(b"lz4 ");
            idx = pos + 4;
            patched += 1;
        }
        assert!(patched >= 1, "expected zstd compression tag in bag");
        let data_end_hdr: [u8; 9] = [0x0f, 4, 0, 0, 0, 0, 0, 0, 0];
        let de_pos = bytes
            .windows(data_end_hdr.len())
            .rposition(|w| w == data_end_hdr)
            .expect("locate DataEnd");
        bytes[de_pos + 9..de_pos + 13].copy_from_slice(&0u32.to_le_bytes());
        let len = bytes.len();
        bytes[len - 12..len - 8].copy_from_slice(&0u32.to_le_bytes());
        std::fs::write(&path, &bytes).expect("write lz4 bag");

        let human_err = bag_cmd::bag_info(&path, None)
            .expect_err("human bag info must fail on unsupported compression")
            .to_string();
        let json_err = bag_info_report(&path, None)
            .expect_err("bag info --json must fail on unsupported compression")
            .to_string();
        assert_eq!(json_err, human_err);
    }

    #[test]
    fn r5_unfinalized_unsupported_compression_still_returns_json_report() {
        let dir = tempfile::tempdir().expect("tempdir");
        let src = dir.path().join("r5_nofooter_src.mcap");
        let zpath = dir.path().join("r5_nofooter_zstd.mcap");
        let trace = vec![boundary_rec(0, 10_000_000)];
        write_r3_bag(
            &src,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[],
        );
        crate::bag_slice::bag_slice(
            &src,
            &zpath,
            &crate::bag_slice::SliceOptions {
                t0: None,
                t1: None,
                topics: Vec::new(),
                compression: Some(cerulion_bag::ChunkCompression::Zstd { level: 3 }),
            },
        )
        .expect("slice with zstd");
        let mut bytes = std::fs::read(&zpath).expect("read");
        let mut idx = 0usize;
        while let Some(rel) = bytes[idx..].windows(4).position(|w| w == b"zstd") {
            let pos = idx + rel;
            bytes[pos..pos + 4].copy_from_slice(b"lz4 ");
            idx = pos + 4;
        }
        // Drop the summary section from the Footer record on, and close the
        // file with the trailing magic, as a recorder killed before finalize
        // leaves it.
        let magic: &[u8] = b"\x89MCAP0\r\n";
        let footer = (bytes.len() / 2..bytes.len() - 8 - 20)
            .rev()
            .find(|&p| {
                bytes[p] == 0x02
                    && u64::from_le_bytes(bytes[p + 1..p + 9].try_into().unwrap()) == 20
            })
            .expect("locate Footer");
        let mut cut = bytes[..footer].to_vec();
        cut.extend_from_slice(magic);
        let path = dir.path().join("r5_nofooter_lz4.mcap");
        std::fs::write(&path, &cut).expect("write unfinalized lz4 bag");

        let human =
            bag_cmd::bag_info(&path, None).expect("human bag info reports an unfinalized bag");
        assert!(
            human.contains(
                "TORN TAIL (bag chunk compression error: chunk uses unsupported compression"
            ),
            "human bag info reports the torn tail: {human}"
        );
        let report =
            bag_info_report(&path, None).expect("an unfinalized bag still returns its JSON report");
        assert!(!report.finalized);
        assert_eq!(report.completeness.status, CompletenessStatus::TornTail);
        assert!(report.completeness.detail.starts_with("TORN TAIL ("));
    }

    #[test]
    fn r5_free_run_no_inputs_missing_inputs_table_refuses_verify() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r5_timer_no_inputs_bad_manifest.mcap");
        let trace = vec![
            boundary_rec(0, 10_000_000),
            fire_rec(0, 10_000_000, 0),
            boundary_rec(1, 20_000_000),
        ];
        // One-node timer graph with no consumed edges (`!consumes`).
        let recorder = serde_json::json!({
            "trace_format": 13,
            "coordination": "free_run",
            "node_external": { "n1": false }
        });
        // Manifest omits usable `inputs` table (`inputz` instead of `inputs`).
        let bad_manifest = serde_json::json!({
            "rank": 0,
            "node_ids": ["n1"],
            "inputz": { "n1": [] }
        });
        write_r3_bag(
            &path,
            "/test_graph/n1/imu",
            r3_valid_graph_yaml(),
            &trace,
            &[],
            &[
                (
                    cerulion_bagd::RECORDER_JSON_ATTACHMENT,
                    "application/json",
                    recorder.to_string().as_bytes(),
                ),
                (
                    "__cerulion/trace_manifest_rank0.json",
                    "application/json",
                    bad_manifest.to_string().as_bytes(),
                ),
            ],
        );

        let report = bag_info_report(&path, None).expect("report");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Supported,
            "neutral --resim all is unaffected: {:?}",
            report.replayability.rerun_from_start
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::Resim,
            "missing inputs table must block --verify even when no edge is consumed: {:?}",
            report.next_step
        );
        let cmd = report.next_step.command.as_deref().unwrap_or("");
        assert!(
            cmd.contains("--resim all") && !cmd.contains("--verify"),
            "recommended command must omit --verify: {cmd}"
        );
        assert!(
            report
                .unknowns
                .iter()
                .any(|u| u.contains("--verify") && u.contains("refuses")),
            "unknowns must explain that --verify refuses the missing inputs table: {:?}",
            report.unknowns
        );
    }

    #[test]
    fn r5_legacy_upgrade_cap_exceeded_omits_migrate_command_and_does_not_say_in_place() {
        let mut inputs = base_inputs();
        inputs.graph = GraphAttachmentReading::Absent;
        inputs.trace = TraceReading::Present {
            records: 0,
            departure_records: 0,
            rank_first_steps: BTreeMap::new(),
            rank_last_boundary_target_ns: BTreeMap::new(),
        };
        inputs.trace_manifests = TraceManifestsReading::Missing;
        inputs.scan.legacy_wire_header_topics = vec!["/imu".to_string()];
        inputs.scan.legacy_upgrade_bytes = cerulion_bag::LEGACY_UPGRADE_CAP_BYTES as u64 + 1;

        let report = evaluate_bag_info(inputs);
        assert_eq!(report.next_step.action, NextStepAction::UpgradeOrMigrate);
        assert!(
            report.next_step.command.is_none(),
            "must not emit an unchecked `cerulion bag migrate` command: {:?}",
            report.next_step
        );
        assert!(
            !report.next_step.summary.contains("in place"),
            "bag migrate writes a new bag and never modifies in place: {:?}",
            report.next_step.summary
        );
        assert!(
            report.next_step.summary.contains("new bag")
                && report.next_step.summary.contains("recording-era"),
            "summary must note new bag and recording-era alternative: {:?}",
            report.next_step.summary
        );
    }

    #[test]
    fn r5_legacy_v1_bag_skips_materialization_and_reports_resim_unknown() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r5_legacy_v1_resim.mcap");
        let schema_hash = 0x1234_5678_9abc_def0u64;
        let topics = vec![TopicSchema {
            topic: "/test_graph/n1/imu".to_string(),
            schema_name: "sensor_msgs/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create bag");
        // Build a valid 32-byte V1 wire frame (first 32 bytes of WireHeader + 8B payload).
        let mut v2_buf = vec![0u8; cerulion_core::wire::WireHeader::SIZE];
        let mut hdr = cerulion_core::wire::WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = (cerulion_core::wire::V1_HEADER_SIZE + 8) as u32;
        hdr.write_to_buf(&mut v2_buf);
        let mut v1_frame = Vec::with_capacity(cerulion_core::wire::V1_HEADER_SIZE + 8);
        v1_frame.extend_from_slice(&v2_buf[..cerulion_core::wire::V1_HEADER_SIZE]);
        v1_frame.extend_from_slice(&0u64.to_le_bytes());
        writer
            .write_message(
                "/test_graph/n1/imu",
                1,
                10_000_000,
                10_000_000,
                &[&v1_frame],
            )
            .expect("write v1 frame");
        let trace = [boundary_rec(0, 10_000_000), fire_rec(0, 10_000_000, 0)];
        for (i, rec) in trace.iter().enumerate() {
            writer
                .write_scheduler_trace(i as u32, rec.fire_time_ns, rec.fire_time_ns, rec)
                .expect("write trace");
        }
        writer
            .write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "text/yaml",
                0,
                0,
                r3_valid_graph_yaml().as_bytes(),
            )
            .expect("graph");
        let manifest = serde_json::json!({ "rank": 0, "node_ids": ["n1"] });
        writer
            .write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                0,
                0,
                manifest.to_string().as_bytes(),
            )
            .expect("manifest");
        writer.finalize().expect("finalize");

        // Patch SchemaDescriptor wire_header_version from 2 -> 1.
        let needle = cerulion_bag::SchemaDescriptor::new(schema_hash, 8).encode();
        let mut patched_desc = needle;
        patched_desc[18..20].copy_from_slice(&1u16.to_le_bytes());
        let mut bytes = std::fs::read(&path).expect("read");
        let mut idx = 0usize;
        while let Some(rel) = bytes[idx..].windows(needle.len()).position(|w| w == needle) {
            let pos = idx + rel;
            bytes[pos..pos + needle.len()].copy_from_slice(&patched_desc);
            idx = pos + needle.len();
        }
        let data_end_hdr: [u8; 9] = [0x0f, 4, 0, 0, 0, 0, 0, 0, 0];
        let de_pos = bytes
            .windows(data_end_hdr.len())
            .rposition(|w| w == data_end_hdr)
            .expect("locate DataEnd");
        bytes[de_pos + 9..de_pos + 13].copy_from_slice(&0u32.to_le_bytes());
        let len = bytes.len();
        bytes[len - 12..len - 8].copy_from_slice(&0u32.to_le_bytes());
        std::fs::write(&path, &bytes).expect("write v1 bag");

        let report = bag_info_report(&path, None).expect("report on legacy v1 bag");
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unknown,
            "legacy v1 bag must skip arena materialization and report rerun unknown: {:?}",
            report.replayability.rerun_from_start
        );
        assert!(
            report
                .unknowns
                .iter()
                .any(|u| u.contains("legacy") && u.contains("materializ")),
            "unknowns must note skipped legacy materialization: {:?}",
            report.unknowns
        );
    }

    #[test]
    fn r6_step0_capture_resimmable_false_frame_gap_reports_unknown_not_unsupported_or_verify() {
        let mut inputs = base_inputs();
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "manual".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: Some(0),
                complete: Some(1),
                nodes: Some(1),
                resimmable: Some(false),
                resimmable_reason: Some(
                    "this capture's frames on '/test_graph/n1/imu' begin at sequence 2, but its trace resumes at step 0; `cerulion bag play --resim all --verify` cannot judge it."
                        .to_string(),
                ),
                resim_covered_through_ns: None,
                ..FlashbackAnchorRaw::default()
            }),
            ..FlashbackManifestFull::default()
        }));
        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unknown,
            "step-0 capture with resimmable=false must report rerun_from_start=unknown, not unsupported: {:?}",
            report.replayability.rerun_from_start
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::Resim,
            "must offer neutral --resim all, not playback or --verify: {:?}",
            report.next_step
        );
        let cmd = report.next_step.command.as_deref().unwrap_or("");
        assert!(
            cmd.contains("--resim all") && !cmd.contains("--verify"),
            "recommended command must be neutral --resim all without --verify: {cmd}"
        );
    }

    #[test]
    fn r6_sliced_mid_run_capture_copied_resimmable_false_reports_unknown_not_supported() {
        let mut inputs = base_inputs();
        inputs.capture_scope = bag_cmd::CaptureMetadataScope::SourceCapture;
        inputs.trace = TraceReading::Present {
            records: 20,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 40)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 4_000_000_000)]),
        };
        inputs.anchor_check = AnchorCheckReading::Verified {
            anchor_step: 39,
            restored_nodes: 2,
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "manual".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: Some(39),
                complete: Some(2),
                nodes: Some(2),
                resimmable: Some(false),
                resimmable_reason: Some(
                    "recorder observed TraceLapped while reading the trace ring".to_string(),
                ),
                resim_covered_through_ns: Some(4_000_000_000),
                ..FlashbackAnchorRaw::default()
            }),
            ..FlashbackManifestFull::default()
        }));
        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unknown,
            "copied resimmable=false must report resume_saved_window=unknown, not supported: {:?}",
            report.replayability.resume_saved_window
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::Resim,
            "must offer neutral --resim all without --verify: {:?}",
            report.next_step
        );
        let cmd = report.next_step.command.as_deref().unwrap_or("");
        assert!(
            cmd.contains("--resim all") && !cmd.contains("--verify"),
            "recommended command must omit --verify: {cmd}"
        );
    }

    #[test]
    fn r6_capture_resimmable_false_with_bag_refusal_stays_unsupported() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 5,
            departure_records: 0,
            rank_first_steps: BTreeMap::new(),
            rank_last_boundary_target_ns: BTreeMap::new(),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "manual".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(false),
                step: None,
                complete: Some(0),
                nodes: Some(1),
                resimmable: Some(false),
                resimmable_reason: Some("no step boundary".to_string()),
                resim_covered_through_ns: None,
                ..FlashbackAnchorRaw::default()
            }),
            ..FlashbackManifestFull::default()
        }));
        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
    }

    #[test]
    fn r6_missing_manifests_with_many_distinct_ranks_bounds_rank_maps_and_evidence() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::wire::WireHeader;

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r6_many_unvalidated_ranks.mcap");
        let schema_hash = 0x1111_2222_3333_4444u64;
        let topics = [TopicSchema {
            topic: "/test_graph/n1/imu".to_string(),
            schema_name: "sensor_msgs/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create bag");
        let mut frame = vec![0u8; WireHeader::SIZE + 8];
        let mut hdr = WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = frame.len() as u32;
        hdr.write_to_buf(&mut frame);
        writer
            .write_message("/test_graph/n1/imu", 1, 10_000_000, 10_000_000, &[&frame])
            .expect("write frame");
        for rank in 1u32..=50u32 {
            let mut rec = boundary_rec(rank as u64, 10_000_000 * rank as u64);
            rec.reserved = rank;
            writer
                .write_scheduler_trace(rank, rec.fire_time_ns, rec.fire_time_ns, &rec)
                .expect("write trace");
        }
        writer
            .write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "application/yaml",
                10_000_000,
                10_000_000,
                r3_valid_graph_yaml().as_bytes(),
            )
            .expect("write graph");
        writer.finalize().expect("finalize");

        let report = bag_info_report(&path, None).expect("report");
        let trace_ev = report
            .evidence
            .iter()
            .find(|e| e.source == cerulion_bag::SCHEDULER_TRACE_TOPIC)
            .expect("scheduler trace evidence");
        assert!(
            !trace_ev.detail.contains("rank 25 starts at step"),
            "evidence must not list unvalidated ranks when manifests are absent: {}",
            trace_ev.detail
        );
        assert!(
            trace_ev.detail.len() < 256,
            "evidence detail must stay bounded without valid manifests (len={}): {}",
            trace_ev.detail.len(),
            trace_ev.detail
        );
    }

    #[test]
    fn r7_malformed_flashback_manifest_preserves_mid_run_checkpoint_refusal() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 100,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 751)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 10_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Malformed("expected value at line 1".to_string());
        inputs.anchor_check = AnchorCheckReading::Refused(
            "lossy re-executed topic `/test_graph/n1/imu` cannot be seeded".to_string(),
        );

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "malformed flashback.json must not hide a mid-run checkpoint refusal"
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("missing_or_invalid_checkpoint_records")
        );
        assert_ne!(
            report.next_step.action,
            NextStepAction::Resim,
            "must not recommend --resim all when checkpoint verification refused"
        );
    }

    #[test]
    fn r7_missing_anchor_step_preserves_mid_run_checkpoint_refusal() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 100,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 751)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 10_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "manual".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: None,
                nodes: Some(1),
                complete: Some(1),
                resimmable: Some(true),
                ..FlashbackAnchorRaw::default()
            }),
            ..FlashbackManifestFull::default()
        }));
        inputs.anchor_check = AnchorCheckReading::Refused(
            "lossy re-executed topic `/test_graph/n1/imu` cannot be seeded".to_string(),
        );

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "missing anchor.step must not hide a mid-run checkpoint refusal"
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("missing_or_invalid_checkpoint_records")
        );
        assert_ne!(
            report.next_step.action,
            NextStepAction::Resim,
            "must not recommend --resim all when checkpoint verification refused"
        );
    }

    #[test]
    fn r7_missing_anchor_step_with_verified_checkpoint_reports_supported() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 100,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 751)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 10_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "manual".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: None,
                nodes: Some(1),
                complete: Some(1),
                resimmable: Some(true),
                ..FlashbackAnchorRaw::default()
            }),
            ..FlashbackManifestFull::default()
        }));
        inputs.anchor_check = AnchorCheckReading::Verified {
            anchor_step: 750,
            restored_nodes: 1,
        };

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Supported
        );
        assert!(report.limiting_reason.is_none());
        assert!(
            report
                .unknowns
                .iter()
                .any(|u| u.contains("omits `anchor.step`")),
            "expected omitted anchor.step note in unknowns: {:?}",
            report.unknowns
        );
    }

    #[test]
    fn r7_inspection_bound_exceeded_reports_resume_unknown() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Present {
            records: 100,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 751)]),
            rank_last_boundary_target_ns: BTreeMap::from([(0, 10_000_000_000)]),
        };
        inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
            causes: vec![FlashbackCauseRaw {
                kind: "manual".to_string(),
                subject: "operator".to_string(),
                detail: "manual".to_string(),
            }],
            anchor: Some(FlashbackAnchorRaw {
                embedded: Some(true),
                step: Some(750),
                nodes: Some(1),
                complete: Some(1),
                resimmable: Some(true),
                ..FlashbackAnchorRaw::default()
            }),
            ..FlashbackManifestFull::default()
        }));
        inputs.anchor_check = AnchorCheckReading::Unknown {
            code: "inspection_bound_exceeded".to_string(),
            reason: "Tie-band frames at anchor clock on topic `/test/tie` exceed the inspection bound of 65536 items; run `cerulion bag play --resim all` to evaluate mid-run resume.".to_string(),
        };

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unknown
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("inspection_bound_exceeded")
        );
        assert!(report
            .replayability
            .resume_saved_window
            .reason
            .contains("65536"));
        assert_eq!(report.next_step.action, NextStepAction::Resim);
        assert!(
            !report
                .next_step
                .command
                .as_deref()
                .unwrap_or("")
                .contains("--verify"),
            "bound-exceeded unknown must not recommend --verify"
        );
    }
    #[test]
    fn r8_inspection_bound_exceeded_still_reports_later_gate_refusal() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::state_ring::{
            encode_record, StateRecordHeader, RECORD_KIND_FINAL_V2, STATE_RECORD_FORMAT_VERSION,
        };
        use cerulion_core::trace_ring::{
            TraceRingRecord, RECORD_TYPE_FIRE, RECORD_TYPE_STEP_BOUNDARY,
        };
        use cerulion_core::wire::WireHeader;

        let graph = "prefix: obstacle_avoidance\nnodes:\n- id: laser_scanner\n  type: laser_scanner\n  inputs: []\n  outputs:\n  - name: scan\n    schema: sensor_msgs/LaserScan\n    max_slice_len: 4096\n- id: safety_controller\n  type: safety_controller\n  inputs:\n  - name: scan\n    source: laser_scanner/scan\n  outputs:\n  - name: linear_velocity\n    schema: geometry_msgs/Vector3\n";
        let recorder = serde_json::json!({"coordination": "lockstep", "node_external": {"laser_scanner": false, "safety_controller": false}, "trace_format": 13});
        let manifest = serde_json::json!({"rank": 0, "node_ids": ["laser_scanner", "safety_controller"], "inputs": {"laser_scanner": [], "safety_controller": ["scan"]}});
        let coverage = serde_json::json!({"version": 1, "window_capture": true, "enumerated": true, "all_channels_exact": true, "replay_grade": "full", "rings_declared": 1, "tapped": {"/obstacle_avoidance/laser_scanner/scan": {"source": "declared", "frames_recorded": 4, "attached_late": false, "schema_source": "declared"}, "/obstacle_avoidance/safety_controller/linear_velocity": {"source": "declared", "frames_recorded": 4, "attached_late": false, "schema_source": "declared"}}, "untapped": {}});
        let state_coverage = serde_json::json!({"version": 2, "armed": {"tag": "cer_run_r8", "cadence_steps": 750, "first_anchor_step": 0}, "rings_declared": 1, "ring_ranks": {"/cer_rg_r8": 0}, "state_record_format_version": 1, "records": 2, "nodes": {"laser_scanner": {"ring": "/cer_rg_r8", "node_idx": 0, "anchors_complete": 1, "last_complete_step": 750, "bytes": 8}, "safety_controller": {"ring": "/cer_rg_r8", "node_idx": 1, "anchors_complete": 1, "last_complete_step": 750, "bytes": 8}}});
        let flashback = serde_json::json!({"version": 1, "causes": [{"kind": "manual", "subject": "", "detail": "test"}], "anchor_target_ns": 751_000_000u64, "anchor": {"embedded": true, "step": 750, "nodes": 2, "complete": 2, "records": 2, "resimmable": true}});

        let build = |name: &str, duplicates: usize, extra_topic: bool| {
            let dir_path =
                std::env::temp_dir().join(format!("r8_bound_{name}_{}", std::process::id()));
            std::fs::create_dir_all(&dir_path).expect("mkdir");
            let path = dir_path.join("bag.mcap");
            let scan_hash = 0x5555_6666_7777_8888_u64;
            let vel_hash = 0x1111_2222_3333_4444_u64;
            let mut topics = vec![
                TopicSchema {
                    topic: "/obstacle_avoidance/laser_scanner/scan".to_string(),
                    schema_name: "sensor_msgs/LaserScan".to_string(),
                    schema_hash: scan_hash,
                    wire_fixed_size: 8,
                },
                TopicSchema {
                    topic: "/obstacle_avoidance/safety_controller/linear_velocity".to_string(),
                    schema_name: "geometry_msgs/Vector3".to_string(),
                    schema_hash: vel_hash,
                    wire_fixed_size: 8,
                },
            ];
            if extra_topic {
                topics.push(TopicSchema {
                    topic: "/r8/unmodelled".to_string(),
                    schema_name: "sensor_msgs/LaserScan".to_string(),
                    schema_hash: scan_hash,
                    wire_fixed_size: 8,
                });
            }
            let mut w =
                BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create");
            for (att, media, bytes) in [
                ("graph.yaml", "application/yaml", graph.as_bytes().to_vec()),
                (
                    "__cerulion/recorder.json",
                    "application/json",
                    recorder.to_string().into_bytes(),
                ),
                (
                    "__cerulion/trace_manifest_rank0.json",
                    "application/json",
                    manifest.to_string().into_bytes(),
                ),
                (
                    "__cerulion/record_coverage.json",
                    "application/json",
                    coverage.to_string().into_bytes(),
                ),
                (
                    "__cerulion/state_coverage.json",
                    "application/json",
                    state_coverage.to_string().into_bytes(),
                ),
                (
                    "__cerulion/flashback.json",
                    "application/json",
                    flashback.to_string().into_bytes(),
                ),
            ] {
                w.write_attachment(att, media, 0, 0, &bytes)
                    .expect("attachment");
            }
            let trace_id = w.scheduler_trace_channel_id();
            let state_id = w.state_channel_id();
            let frame = |hash: u64, seq: u32, ts: u64| {
                let mut buf = vec![0u8; WireHeader::SIZE + 8];
                let mut hdr = WireHeader::new(hash, seq, ts);
                hdr.total_size = buf.len() as u32;
                hdr.write_to_buf(&mut buf);
                buf
            };
            let trace = |step: u64, ts: u64, node: u32, level: u32, kind: u32| {
                TraceRingRecord {
                    step,
                    fire_time_ns: ts,
                    duration_ns: 0,
                    node_idx: node,
                    global_level: level,
                    record_type: kind,
                    reserved: 0,
                }
                .as_bytes()
            };
            let state = |node: u32| {
                encode_record(
                    &StateRecordHeader {
                        run_id: 7,
                        step: 750,
                        node_idx: node,
                        part: 0,
                        kind: RECORD_KIND_FINAL_V2,
                        len: 8,
                        rank: 0,
                        format_version: STATE_RECORD_FORMAT_VERSION,
                    },
                    &[node as u8; 8],
                )
                .to_vec()
            };
            w.write_chunk(|c| {
                for step in 751u64..=754 {
                    let ts = step * 1_000_000;
                    c.write_message(
                        trace_id,
                        0,
                        ts,
                        ts,
                        &[&trace(step, ts, 0, 0, RECORD_TYPE_FIRE)],
                    )?;
                    c.write_message(
                        trace_id,
                        0,
                        ts,
                        ts,
                        &[&trace(step, ts, 1, 1, RECORD_TYPE_FIRE)],
                    )?;
                    c.write_message(
                        trace_id,
                        0,
                        ts,
                        ts,
                        &[&trace(step, ts, 0, 0, RECORD_TYPE_STEP_BOUNDARY)],
                    )?;
                    c.write_message(
                        "/obstacle_avoidance/laser_scanner/scan",
                        step as u32,
                        ts,
                        ts,
                        &[&frame(scan_hash, step as u32, ts)],
                    )?;
                    c.write_message(
                        "/obstacle_avoidance/safety_controller/linear_velocity",
                        step as u32,
                        ts,
                        ts,
                        &[&frame(vel_hash, step as u32, ts)],
                    )?;
                }
                if extra_topic {
                    let ts = 752_000_000;
                    c.write_message("/r8/unmodelled", 0, ts, ts, &[&frame(scan_hash, 0, ts)])?;
                }
                for node in 0..2 {
                    c.write_message(state_id, node, 1_000, 1_000, &[&state(node)])?;
                }
                for _ in 0..duplicates {
                    for node in 0..2 {
                        c.write_message(state_id, node, 1_000, 1_000, &[&state(node)])?;
                    }
                }
                Ok(())
            })
            .expect("write chunk");
            w.finalize().expect("finalize");
            (dir_path, path)
        };

        let over = crate::replay_state::INSPECT_ITEM_BOUND / 2 + 1;
        let mut failures = Vec::new();
        for (name, duplicates, extra, want_status, want_code) in [
            (
                "over_bound_with_unmodelled_topic",
                over,
                true,
                "unsupported",
                Some("replay_precheck_refused"),
            ),
            (
                "over_bound",
                over,
                false,
                "unknown",
                Some("inspection_bound_exceeded"),
            ),
            (
                "under_bound_with_unmodelled_topic",
                0,
                true,
                "unsupported",
                None,
            ),
        ] {
            let (dir_path, path) = build(name, duplicates, extra);
            let json = bag_info_json(&path, None).expect("bag info json");
            let v: serde_json::Value = serde_json::from_str(&json).expect("json");
            let status = v["replayability"]["resume_saved_window"]["status"]
                .as_str()
                .unwrap_or("")
                .to_string();
            let code = v["limiting_reason"]["code"].as_str().map(str::to_string);
            println!(
                "R8 {name}: resume {status} limiting {code:?} reason {}",
                v["replayability"]["resume_saved_window"]["reason"]
                    .as_str()
                    .unwrap_or("")
            );
            if status != want_status || want_code.is_some_and(|want| code.as_deref() != Some(want))
            {
                failures.push(format!(
                    "{name}: resume {status} limiting {code:?}, want {want_status} {want_code:?}"
                ));
            }
            std::fs::remove_dir_all(&dir_path).ok();
        }
        assert!(failures.is_empty(), "{failures:#?}");
    }
    #[test]
    fn r8_inspection_bound_exceeded_still_reports_multi_worker_free_run_refusal() {
        use cerulion_bag::{BagReader, BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::state_ring::{StateRecordHeader, STATE_RECORD_HEADER_SIZE};
        let source = "../cerulion_cli/tests/fixtures/obstacle_avoidance.mcap";
        let over = crate::replay_state::INSPECT_ITEM_BOUND + 1;
        let mut failures = Vec::new();
        for (name, duplicates, later_steps) in [
            ("under", 0usize, 0usize),
            ("over", over, 0usize),
            ("over_later_steps", 0usize, over),
        ] {
            let reader = BagReader::open(source).expect("open");
            let channels = reader.channels().expect("channels");
            let topics: Vec<TopicSchema> = channels
                .iter()
                .filter(|c| !c.topic.starts_with("__cerulion/"))
                .map(|c| {
                    let d = c.descriptor.as_ref().expect("desc");
                    TopicSchema {
                        topic: c.topic.clone(),
                        schema_name: c.schema_name.clone(),
                        schema_hash: d.schema_hash,
                        wire_fixed_size: d.wire_fixed_size,
                    }
                })
                .collect();
            let dir = std::env::temp_dir().join(format!("r8nit_one_{name}_{}", std::process::id()));
            std::fs::create_dir_all(&dir).unwrap();
            let path = dir.join("bag.mcap");
            let mut w =
                BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create");
            let ids: std::collections::BTreeMap<u16, String> =
                channels.iter().map(|c| (c.id, c.topic.clone())).collect();
            let mut walk = reader.user_frames_as_recorded().expect("walk");
            let mut seq = 0u32;
            while let Some((cid, span)) = walk.next_user_frame().expect("next") {
                let topic = ids[&cid].clone();
                let bytes = reader.frame(&span).to_vec();
                let ts = cerulion_core::wire::WireHeader::read_from_buf(&bytes)
                    .map(|h| h.timestamp_ns)
                    .unwrap_or(0);
                seq = seq.wrapping_add(1);
                w.write_message(&topic, seq, ts, ts, &[&bytes])
                    .expect("frame");
            }
            drop(walk);
            let mut tseq = 0u32;
            for item in reader.trace_records().expect("trace") {
                let rec = item.expect("rec");
                if rec.step < 1 {
                    continue;
                }
                w.write_scheduler_trace(tseq, rec.fire_time_ns, rec.fire_time_ns, &rec)
                    .expect("trace");
                tseq += 1;
            }
            for att in reader.attachments().expect("atts") {
                if att.name == "__cerulion/state_coverage.json" {
                    let mut sc: serde_json::Value = serde_json::from_slice(&att.data).unwrap();
                    sc["ring_ranks"] = serde_json::json!({"/cer_rg_3359a8857f916958": 0});
                    sc["ranks_discovered"] = serde_json::json!([0]);
                    sc["nodes"]
                        .as_object_mut()
                        .unwrap()
                        .remove("safety_controller");
                    w.write_attachment(&att.name, &att.media_type, 0, 0, sc.to_string().as_bytes())
                        .expect("sc");
                    continue;
                }
                w.write_attachment(&att.name, &att.media_type, 0, 0, &att.data)
                    .expect("att");
            }
            let fb = serde_json::json!({"version": 1, "causes": [{"kind": "manual", "subject": "", "detail": "test"}], "anchor": {"embedded": true, "step": 0, "nodes": 1, "complete": 1, "records": 1, "resimmable": true}});
            w.write_attachment(
                "__cerulion/flashback.json",
                "application/json",
                0,
                0,
                fb.to_string().as_bytes(),
            )
            .expect("fb");
            let state_id = w.state_channel_id();
            let mut rank0 = Vec::new();
            for m in reader
                .recover_messages_on_topic("__cerulion/state")
                .expect("state")
            {
                let m = m.expect("m");
                let h = StateRecordHeader::from_bytes(
                    m.data.first_chunk::<STATE_RECORD_HEADER_SIZE>().unwrap(),
                );
                if h.rank == 0 {
                    rank0.push(m.data.to_vec());
                }
            }
            w.write_chunk(|c| {
                for s in &rank0 {
                    c.write_message(state_id, 0, 1_000, 1_000, &[s])?;
                }
                for _ in 0..duplicates {
                    for s in &rank0 {
                        c.write_message(state_id, 0, 1_000, 1_000, &[s])?;
                    }
                }
                if later_steps > 0 {
                    use cerulion_core::state_ring::{
                        encode_record, RECORD_KIND_CHUNK_V2, STATE_RECORD_FORMAT_VERSION,
                        STATE_RECORD_PAYLOAD,
                    };
                    let payload = vec![0xAAu8; STATE_RECORD_PAYLOAD];
                    for i in 0..later_steps {
                        let rec = encode_record(
                            &StateRecordHeader {
                                run_id: 7,
                                step: 1_000 + i as u64,
                                node_idx: 0,
                                part: 0,
                                kind: RECORD_KIND_CHUNK_V2,
                                len: payload.len() as u32,
                                rank: 0,
                                format_version: STATE_RECORD_FORMAT_VERSION,
                            },
                            &payload,
                        );
                        c.write_message(state_id, 0, 1_000, 1_000, &[&rec])?;
                    }
                }
                Ok(())
            })
            .expect("chunk");
            w.finalize().expect("finalize");
            let json = bag_info_json(&path, None).expect("json");
            let v: serde_json::Value = serde_json::from_str(&json).expect("parse");
            let status = v["replayability"]["resume_saved_window"]["status"]
                .as_str()
                .unwrap_or("")
                .to_string();
            let reason = v["replayability"]["resume_saved_window"]["reason"]
                .as_str()
                .unwrap_or("")
                .to_string();
            if status != "unsupported" || !reason.contains("2 worker ranks") {
                failures.push(format!("{name}: resume {status}: {reason}"));
            }
            std::fs::remove_dir_all(&dir).ok();
        }
        assert!(failures.is_empty(), "{failures:#?}");
    }

    #[test]
    fn r8_legacy_mid_run_multi_worker_free_run_refuses_resume() {
        let mut inputs = base_inputs();
        inputs.coordination = Some(RecordedCoordination::FreeRun);
        inputs.trace_manifests = TraceManifestsReading::Valid {
            worker_ranks: vec![0, 1],
        };
        inputs.trace = TraceReading::Present {
            records: 100,
            departure_records: 0,
            rank_first_steps: BTreeMap::from([(0, 51), (1, 51)]),
            rank_last_boundary_target_ns: BTreeMap::from([
                (0, 10_000_000_000),
                (1, 10_000_000_000),
            ]),
        };
        inputs.earlier_hash_remap_bytes = 4096;
        inputs.anchor_check = AnchorCheckReading::Unchecked;

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("free_run_resume_unsupported")
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::PlayRecordedMessages
        );
        assert!(
            !report
                .next_step
                .command
                .as_deref()
                .unwrap_or("")
                .contains("--resim"),
            "must not recommend --resim all for legacy multi-worker free-run mid-run bag: {:?}",
            report.next_step
        );
    }

    #[test]
    fn r8_unreadable_scheduler_trace_reports_reexecution_unsupported() {
        let mut inputs = base_inputs();
        inputs.trace = TraceReading::Unreadable("corrupt trace record payload length".to_string());

        let report = evaluate_bag_info(inputs);
        assert_eq!(
            report.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported
        );
        assert_eq!(
            report.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("unreadable_scheduler_trace")
        );
        assert_eq!(
            report.next_step.action,
            NextStepAction::PlayRecordedMessages
        );
        assert!(
            !report
                .next_step
                .command
                .as_deref()
                .unwrap_or("")
                .contains("--resim"),
            "must not recommend --resim all when scheduler trace is unreadable: {:?}",
            report.next_step
        );
    }

    #[test]
    fn r9_manifest_checkpoint_step_does_not_gate_verified_resume() {
        let make_inputs = |embedded: Option<bool>, step: Option<u64>| {
            let mut inputs = base_inputs();
            inputs.trace = TraceReading::Present {
                records: 100,
                departure_records: 0,
                rank_first_steps: BTreeMap::from([(0, 751)]),
                rank_last_boundary_target_ns: BTreeMap::from([(0, 10_000_000_000)]),
            };
            inputs.flashback = FlashbackFullReading::Present(Box::new(FlashbackManifestFull {
                causes: vec![FlashbackCauseRaw {
                    kind: "manual".to_string(),
                    subject: "operator".to_string(),
                    detail: "manual".to_string(),
                }],
                anchor: Some(FlashbackAnchorRaw {
                    embedded,
                    step,
                    nodes: Some(1),
                    complete: Some(1),
                    resimmable: Some(true),
                    ..FlashbackAnchorRaw::default()
                }),
                ..FlashbackManifestFull::default()
            }));
            inputs.anchor_check = AnchorCheckReading::Verified {
                anchor_step: 750,
                restored_nodes: 1,
            };
            inputs
        };

        // (a) Stale anchor.step != required step (750)
        let stale = evaluate_bag_info(make_inputs(Some(true), Some(49)));
        assert_eq!(
            stale.replayability.resume_saved_window.status,
            CapabilityStatus::Supported,
            "verified checkpoint must allow resume despite stale manifest anchor.step: {:?}",
            stale.replayability.resume_saved_window
        );
        assert!(stale.limiting_reason.is_none());
        assert!(
            stale
                .unknowns
                .iter()
                .any(|u| u.contains("flashback.json") && u.contains("49")),
            "stale manifest anchor.step should be noted in unknowns: {:?}",
            stale.unknowns
        );

        // (b) Omitted anchor.step
        let omitted = evaluate_bag_info(make_inputs(Some(true), None));
        assert_eq!(
            omitted.replayability.resume_saved_window.status,
            CapabilityStatus::Supported,
            "verified checkpoint must allow resume when manifest omits anchor.step: {:?}",
            omitted.replayability.resume_saved_window
        );
        assert!(omitted.limiting_reason.is_none());

        // (c) Manifest claims embedded: false despite verified checkpoint in __cerulion/state
        let not_embedded = evaluate_bag_info(make_inputs(Some(false), Some(750)));
        assert_eq!(
            not_embedded.replayability.resume_saved_window.status,
            CapabilityStatus::Supported,
            "verified checkpoint must allow resume despite manifest embedded=false: {:?}",
            not_embedded.replayability.resume_saved_window
        );
        assert!(not_embedded.limiting_reason.is_none());
    }

    #[test]
    fn r9_placeholder_schema_name_resolved_from_builtin_hash() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::wire::WireHeader;

        let walker = crate::topic_cmd::local_walker_from_workspace(None);
        let schema_hash = walker
            .schema_for_name("geometry_msgs/Vector3")
            .expect("built-in geometry_msgs/Vector3 must exist")
            .schema_hash();

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r9_attach_placeholder.mcap");
        let topics = [TopicSchema {
            topic: "/robot/vel".to_string(),
            schema_name: bag_cmd::ATTACH_SCHEMA_NAME.to_string(),
            schema_hash,
            wire_fixed_size: 24,
        }];
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create bag");
        let mut frame = vec![0u8; WireHeader::SIZE + 24];
        let mut hdr = WireHeader::new(schema_hash, 1, 10_000_000);
        hdr.total_size = frame.len() as u32;
        hdr.write_to_buf(&mut frame);
        writer
            .write_message("/robot/vel", 1, 10_000_000, 10_000_000, &[&frame])
            .expect("write frame");
        writer.finalize().expect("finalize");

        let report = bag_info_report(&path, None).expect("report");
        let channels = report.summary.channels.expect("finalized channels");
        assert_eq!(channels.len(), 1);
        assert_eq!(channels[0].schema_name, "geometry_msgs/Vector3");
    }

    fn r9_crc32(bytes: &[u8]) -> u32 {
        let mut crc = 0xFFFF_FFFFu32;
        for &b in bytes {
            crc ^= u32::from(b);
            for _ in 0..8 {
                let mask = (crc & 1).wrapping_neg();
                crc = (crc >> 1) ^ (0xEDB8_8320u32 & mask);
            }
        }
        !crc
    }

    /// Rewrite every 20-byte SchemaDescriptor in a finalized MCAP from
    /// `wire_header_version = 2` to `1` and update chunk/data-end/footer CRCs
    /// so `BagReader::legacy_wire_header_topics()` reports the user topic.
    fn r9_patch_bag_to_v1_wire_header(path: &std::path::Path) {
        let mut raw = std::fs::read(path).expect("read bag");
        let mut pos = 8usize;
        let mut summary_start = None;
        while pos + 9 <= raw.len() {
            let op = raw[pos];
            let rlen = u64::from_le_bytes(raw[pos + 1..pos + 9].try_into().unwrap()) as usize;
            let body_start = pos + 9;
            let body_end = body_start + rlen;
            match op {
                0x03 => {
                    // Top-level Schema record (data or summary): last 2 bytes of 20-byte
                    // SchemaDescriptor are `wire_header_version` (2 -> 1).
                    if rlen >= 20 && raw[body_end - 2..body_end] == 2u16.to_le_bytes() {
                        raw[body_end - 2..body_end].copy_from_slice(&1u16.to_le_bytes());
                    }
                }
                0x06 => {
                    // Chunk record: patch inner Schema records and refresh chunk CRC.
                    let clen = u32::from_le_bytes(
                        raw[body_start + 28..body_start + 32].try_into().unwrap(),
                    ) as usize;
                    let dlen = u64::from_le_bytes(
                        raw[body_start + 32 + clen..body_start + 40 + clen]
                            .try_into()
                            .unwrap(),
                    ) as usize;
                    let inner_start = body_start + 40 + clen;
                    let inner_end = inner_start + dlen;
                    let mut ipos = inner_start;
                    while ipos + 9 <= inner_end {
                        let iop = raw[ipos];
                        let ilen = u64::from_le_bytes(raw[ipos + 1..ipos + 9].try_into().unwrap())
                            as usize;
                        let ibody_end = ipos + 9 + ilen;
                        if iop == 0x03
                            && ilen >= 20
                            && raw[ibody_end - 2..ibody_end] == 2u16.to_le_bytes()
                        {
                            raw[ibody_end - 2..ibody_end].copy_from_slice(&1u16.to_le_bytes());
                        }
                        ipos = ibody_end;
                    }
                    let crc = r9_crc32(&raw[inner_start..inner_end]);
                    raw[body_start + 24..body_start + 28].copy_from_slice(&crc.to_le_bytes());
                }
                0x0F => {
                    // DataEnd: recompute CRC over bytes [8..pos]
                    let crc = r9_crc32(&raw[8..pos]);
                    raw[body_start..body_start + 4].copy_from_slice(&crc.to_le_bytes());
                    summary_start = Some(body_end);
                }
                0x02 => {
                    // Footer: recompute summary CRC over [summary_start..pos]
                    if let Some(ss) = summary_start {
                        let crc = r9_crc32(&raw[ss..pos]);
                        raw[body_start + 16..body_start + 20].copy_from_slice(&crc.to_le_bytes());
                    }
                    break;
                }
                _ => {}
            }
            pos = body_end;
        }
        std::fs::write(path, &raw).expect("write patched bag");
    }

    #[test]
    fn r9_legacy_bag_keeps_non_materializing_replay_refusals() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::trace_ring::{TraceRingRecord, RECORD_TYPE_FIRE, RECORD_TYPE_NODE_STOP};

        let make_legacy_32_frame = |schema_hash: u64, seq: u32, ts_ns: u64| -> Vec<u8> {
            // Version 1 32-byte wire header + 8-byte payload = 40 bytes total.
            let mut f = Vec::with_capacity(40);
            f.extend_from_slice(&schema_hash.to_le_bytes());
            f.extend_from_slice(&40u32.to_le_bytes()); // total_size
            f.extend_from_slice(&40u32.to_le_bytes()); // offset_table_offset
            f.extend_from_slice(&0u32.to_le_bytes()); // offset_table_count
            f.extend_from_slice(&seq.to_le_bytes()); // sequence
            f.extend_from_slice(&ts_ns.to_le_bytes()); // timestamp_ns
            f.extend_from_slice(&[0u8; 8]); // payload
            f
        };

        let schema_hash = 0x1111_2222_3333_4444u64;
        let topics = [TopicSchema {
            topic: "/test_graph/n1/imu".to_string(),
            schema_name: "sensor_msgs/Imu".to_string(),
            schema_hash,
            wire_fixed_size: 8,
        }];
        let manifest_rank0 = serde_json::json!({
            "version": 1,
            "rank": 0,
            "node_ids": ["n1"],
        })
        .to_string();
        let recorder_json = serde_json::json!({
            "version": 1,
            "trace_format": 12,
            "coordination": "lockstep",
            "node_external": { "n1": false },
        })
        .to_string();

        // (a) Legacy mid-run bag with an executed node and no checkpoint in __cerulion/state.
        let dir = tempfile::tempdir().expect("tempdir");
        let midrun_path = dir.path().join("r9_legacy_midrun_no_ckpt.mcap");
        {
            let mut w = BagWriter::create(&midrun_path, BagWriterConfig::default(), &topics)
                .expect("create");
            let frame = make_legacy_32_frame(schema_hash, 1, 100_000_000);
            w.write_message("/test_graph/n1/imu", 1, 100_000_000, 100_000_000, &[&frame])
                .expect("write frame");
            let b10 = boundary_rec(10, 100_000_000);
            let f10 = TraceRingRecord {
                step: 10,
                fire_time_ns: 100_000_000,
                duration_ns: 1_000,
                node_idx: 0,
                record_type: RECORD_TYPE_FIRE,
                global_level: 0,
                reserved: 0,
            };
            w.write_scheduler_trace(0, b10.fire_time_ns, b10.fire_time_ns, &b10)
                .expect("b10");
            w.write_scheduler_trace(1, f10.fire_time_ns, f10.fire_time_ns, &f10)
                .expect("f10");
            w.write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "application/yaml",
                100_000_000,
                100_000_000,
                r3_valid_graph_yaml().as_bytes(),
            )
            .expect("graph");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                100_000_000,
                100_000_000,
                manifest_rank0.as_bytes(),
            )
            .expect("manifest");
            w.write_attachment(
                "__cerulion/recorder.json",
                "application/json",
                100_000_000,
                100_000_000,
                recorder_json.as_bytes(),
            )
            .expect("recorder");
            w.finalize().expect("finalize");
        }
        r9_patch_bag_to_v1_wire_header(&midrun_path);
        assert_eq!(
            cerulion_bag::BagReader::open(&midrun_path)
                .expect("open midrun")
                .legacy_wire_header_topics()
                .expect("legacy topics"),
            vec!["/test_graph/n1/imu"]
        );
        let midrun_rep = bag_info_report(&midrun_path, None).expect("midrun report");
        assert_eq!(
            midrun_rep.replayability.resume_saved_window.status,
            CapabilityStatus::Unsupported,
            "legacy mid-run bag without checkpoint must report resume unsupported, not unknown: {:?} (limiting: {:?})",
            midrun_rep.replayability.resume_saved_window,
            midrun_rep.limiting_reason
        );
        assert_eq!(
            midrun_rep.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("missing_or_invalid_checkpoint_records"),
            "expected checkpoint refusal on legacy mid-run bag without checkpoint: {:?}",
            midrun_rep.limiting_reason
        );
        assert!(
            !midrun_rep
                .next_step
                .command
                .as_deref()
                .unwrap_or("")
                .contains("--resim"),
            "must not recommend --resim on legacy mid-run bag without checkpoint: {:?}",
            midrun_rep.next_step
        );

        // (b) Legacy step-0 bag with an unexpected stop record on trace_format=1
        // (passes read_trace_summary, refused by precheck's validate_stop_records).
        let bad_stop_path = dir.path().join("r9_legacy_bad_stop.mcap");
        let old_recorder_json = serde_json::json!({
            "version": 1,
            "trace_format": 1,
            "coordination": "lockstep",
            "node_external": { "n1": false },
        })
        .to_string();
        {
            let mut w = BagWriter::create(&bad_stop_path, BagWriterConfig::default(), &topics)
                .expect("create");
            let frame = make_legacy_32_frame(schema_hash, 1, 10_000_000);
            w.write_message("/test_graph/n1/imu", 1, 10_000_000, 10_000_000, &[&frame])
                .expect("write frame");
            let b0 = boundary_rec(0, 10_000_000);
            let bad_stop = TraceRingRecord {
                step: 0,
                fire_time_ns: 10_000_000,
                duration_ns: 1,
                node_idx: 0,
                record_type: RECORD_TYPE_NODE_STOP,
                global_level: 0,
                reserved: 0,
            };
            w.write_scheduler_trace(0, b0.fire_time_ns, b0.fire_time_ns, &b0)
                .expect("b0");
            w.write_scheduler_trace(1, bad_stop.fire_time_ns, bad_stop.fire_time_ns, &bad_stop)
                .expect("bad_stop");
            w.write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "application/yaml",
                10_000_000,
                10_000_000,
                r3_valid_graph_yaml().as_bytes(),
            )
            .expect("graph");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                10_000_000,
                10_000_000,
                manifest_rank0.as_bytes(),
            )
            .expect("manifest");
            w.write_attachment(
                "__cerulion/recorder.json",
                "application/json",
                10_000_000,
                10_000_000,
                old_recorder_json.as_bytes(),
            )
            .expect("recorder");
            w.finalize().expect("finalize");
        }
        r9_patch_bag_to_v1_wire_header(&bad_stop_path);
        assert_eq!(
            cerulion_bag::BagReader::open(&bad_stop_path)
                .expect("open bad_stop")
                .legacy_wire_header_topics()
                .expect("legacy topics"),
            vec!["/test_graph/n1/imu"]
        );
        let stop_rep = bag_info_report(&bad_stop_path, None).expect("stop report");
        assert_eq!(
            stop_rep.replayability.rerun_from_start.status,
            CapabilityStatus::Unsupported,
            "legacy bag with invalid stop record must report rerun unsupported, not unknown: {:?} (limiting: {:?})",
            stop_rep.replayability.rerun_from_start,
            stop_rep.limiting_reason
        );
        assert_eq!(
            stop_rep.limiting_reason.as_ref().map(|r| r.code.as_str()),
            Some("replay_precheck_refused"),
            "expected precheck refusal on legacy bag with invalid stop record: {:?}",
            stop_rep.limiting_reason
        );
        assert!(
            !stop_rep
                .next_step
                .command
                .as_deref()
                .unwrap_or("")
                .contains("--resim"),
            "must not recommend --resim on legacy bag with invalid stop record: {:?}",
            stop_rep.next_step
        );
    }

    #[test]
    fn r9_free_run_neutral_replay_refuses_when_read_log_or_frame_index_exceeds_budget() {
        use cerulion_bag::{BagWriter, BagWriterConfig, TopicSchema};
        use cerulion_core::trace_ring::{
            TraceRingRecord, RECORD_TYPE_FIRE, RECORD_TYPE_READ_OUTCOME,
        };
        use cerulion_core::wire::WireHeader;

        let graph_yaml = r#"
prefix: test_graph
nodes:
  - id: n1
    type: test_pub
    outputs:
      - name: out
        schema: geometry_msgs/Vector3
  - id: n2
    type: test_sub
    inputs:
      - name: inp
        source: n1/out
"#;
        let schema_hash = 0x1111_2222_3333_4444u64;
        let topic = "/test_graph/n1/out";
        let topics = [TopicSchema {
            topic: topic.to_string(),
            schema_name: "geometry_msgs/Vector3".to_string(),
            schema_hash,
            wire_fixed_size: 24,
        }];
        let manifest_rank0 = serde_json::json!({
            "version": 1,
            "rank": 0,
            "node_ids": ["n1", "n2"],
            "inputs": {
                "n1": [],
                "n2": ["inp"]
            },
            "producer_tokens": {},
            "rim": {
                "version": 1,
                "per_edge": {}
            }
        })
        .to_string();
        let recorder_json = serde_json::json!({
            "version": 1,
            "trace_format": 12,
            "coordination": "free_run",
            "node_external": { "n1": false, "n2": false },
        })
        .to_string();

        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("r9_freerun_budget.mcap");
        {
            let mut w =
                BagWriter::create(&path, BagWriterConfig::default(), &topics).expect("create");
            let mut tseq = 0u32;
            for step in 0u64..3u64 {
                let ts = (step + 1) * 100_000_000;
                let mut frame = vec![0u8; WireHeader::SIZE + 24];
                let mut hdr = WireHeader::new(schema_hash, (step + 1) as u32, ts);
                hdr.total_size = frame.len() as u32;
                hdr.write_to_buf(&mut frame);
                w.write_message(topic, (step + 1) as u32, ts, ts, &[&frame])
                    .expect("write frame");

                let b = boundary_rec(step, ts);
                w.write_scheduler_trace(tseq, ts, ts, &b).expect("b");
                tseq += 1;
                let f1 = TraceRingRecord {
                    step,
                    fire_time_ns: ts,
                    duration_ns: 1_000,
                    node_idx: 0,
                    record_type: RECORD_TYPE_FIRE,
                    global_level: 0,
                    reserved: 0,
                };
                w.write_scheduler_trace(tseq, ts, ts, &f1).expect("f1");
                tseq += 1;
                let f2 = TraceRingRecord {
                    step,
                    fire_time_ns: ts,
                    duration_ns: 1_000,
                    node_idx: 1,
                    record_type: RECORD_TYPE_FIRE,
                    global_level: 0,
                    reserved: 0,
                };
                w.write_scheduler_trace(tseq, ts, ts, &f2).expect("f2");
                tseq += 1;
                // Kind-6 read outcome for n2 (node_idx=1), input_idx=0, kind=0 (Ok), role=0.
                let r6 = TraceRingRecord {
                    step,
                    fire_time_ns: step + 1,
                    duration_ns: 1, // popped=1, run_count=0 -> 1 occurrence
                    node_idx: 1,
                    record_type: RECORD_TYPE_READ_OUTCOME,
                    global_level: 0,
                    reserved: 0,
                };
                w.write_scheduler_trace(tseq, ts, ts, &r6).expect("r6");
                tseq += 1;
            }
            w.write_attachment(
                cerulion_bagd::GRAPH_YAML_ATTACHMENT,
                "application/yaml",
                100_000_000,
                100_000_000,
                graph_yaml.as_bytes(),
            )
            .expect("graph");
            w.write_attachment(
                "__cerulion/trace_manifest_rank0.json",
                "application/json",
                100_000_000,
                100_000_000,
                manifest_rank0.as_bytes(),
            )
            .expect("manifest");
            w.write_attachment(
                "__cerulion/recorder.json",
                "application/json",
                100_000_000,
                100_000_000,
                recorder_json.as_bytes(),
            )
            .expect("recorder");
            w.finalize().expect("finalize");
        }

        // Baseline (default 3,000,000 budget): neutral replay is supported.
        let baseline = bag_info_report(&path, None).expect("baseline report");
        assert_eq!(
            baseline.replayability.rerun_from_start.status,
            CapabilityStatus::Supported,
            "baseline free-run bag under budget must be supported: {:?} (limiting: {:?})",
            baseline.replayability.rerun_from_start,
            baseline.limiting_reason
        );

        // Under read-log budget = 1 (3 reads in bag), neutral replay refuses.
        {
            let _guard = crate::replay_engine::override_read_log_record_budget(1);
            let rep = bag_info_report(&path, None).expect("report over read-log budget");
            assert_eq!(
                rep.replayability.rerun_from_start.status,
                CapabilityStatus::Unsupported,
                "free-run neutral replay over read-log budget must report unsupported: {:?}",
                rep.replayability.rerun_from_start
            );
            assert!(
                !rep.next_step
                    .command
                    .as_deref()
                    .unwrap_or("")
                    .contains("--resim"),
                "must not recommend --resim when read-log budget refuses neutral replay: {:?}",
                rep.next_step
            );
        }

        // Under frame-index budget = 1 (3 wire-header frames in bag), neutral replay refuses.
        {
            let _guard = crate::replay_engine::override_frame_index_record_budget(1);
            let rep = bag_info_report(&path, None).expect("report over frame-index budget");
            assert_eq!(
                rep.replayability.rerun_from_start.status,
                CapabilityStatus::Unsupported,
                "free-run neutral replay over frame-index budget must report unsupported: {:?}",
                rep.replayability.rerun_from_start
            );
            assert!(
                !rep.next_step
                    .command
                    .as_deref()
                    .unwrap_or("")
                    .contains("--resim"),
                "must not recommend --resim when frame-index budget refuses neutral replay: {:?}",
                rep.next_step
            );
        }
    }
}
