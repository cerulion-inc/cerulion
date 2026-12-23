//! The PURE rank-local re-derivation VERIFIER.
//!
//! Replay fires are **trace-driven**: the executor does not
//! re-decide what fires, it replays what the recording says fired
//! (re-derivation is the VERIFIER's job, never the fire
//! driver). That decision is forced rather than chosen, and it leaves a hole
//! this module fills: with nothing re-deciding, nothing would notice that a
//! candidate's `period_ms`, `throttle_ms` or `sync_window_ms` DECLARATION moved
//! since the recording. So the structural verdict — "would the schedule the bag
//! records have HAPPENED, given the clock and the reads the bag records?" — is
//! produced HERE, by re-deriving each **rank-local** decider and comparing it
//! POSITIONALLY against the recorded fire stream.
//!
//! # What is re-derived, and what is deliberately NOT
//!
//! The line is drawn at re-derivability, not at convenience:
//!
//! | decider | posture | why |
//! |---|---|---|
//! | `period_ms` schedule | RE-DERIVED | a function of the recorded clock alone |
//! | `throttle_ms` | RE-DERIVED (one direction — see below) | a function of the recorded clock + the node's own last fire |
//! | `sync_window_ms` / `unbounded_sync` | RE-DERIVED | a function of the recorded reads' WIRE stamps |
//! | FIFO pop counts | RE-DERIVED | a function of the read log's `popped` |
//! | the `block` pre-fire gate | **NOT re-derived** | cross-rank occupancy at decision instants the log records NOTHING about |
//!
//! The block edge gets a **conservation assert** instead ([`ConservationFinding`]):
//! per-edge credit conservation must hold under SOME legal interleave. It is
//! LOUD and typed, and it is **never a gate** — [`RederivationReport::is_clean`]
//! and [`RederivationReport::divergence_class`] both ignore it, because a
//! conservation breach is evidence about the recording, not a verdict on the
//! candidate's schedule. Feeding the block gate into re-derivation instead
//! would manufacture spurious divergence on exactly the block-paced graphs
//! MappedCredit ships for — which is the failure the verifier-only posture exists to prevent,
//! and which
//! `a_block_paced_period_producer_stands_down_instead_of_diverging` pins.
//!
//! # No second copy of any decider (the duplicated-rule class)
//!
//! Every rule this module needs is **called**, never restated. The Period
//! catch-up cap resolution is
//! [`cerulion_core::scheduler::catchup_clamp::effective_max_catchup`]; the
//! Period ADVANCE is
//! [`cerulion_core::scheduler::catchup_clamp::period_advance`]; the Sync fire
//! predicate is [`cerulion_core::scheduler::sync_aligned`]; the throttle defer
//! is [`cerulion_core::graph::runtime::throttle_defers`].
//!
//! Three of those four were MIRRORS when this module was written, because the
//! core's own copy was private — `Scheduler::check_sync`, the Period advance
//! inside `Scheduler::decide_node`, and the throttle disjunct captured into the
//! pre-fire closure. Nothing compiled against both spellings, so the two were
//! free to drift on exactly the rules whose job is to agree, and the Period pair
//! DID (`catchup_clamp`'s own doc records where). Each rule has since moved to a
//! callable place in the core and the local functions (`period_step`,
//! `sync_aligned`, `throttle_defers`) are thin delegating wrappers kept for
//! their module-local return shapes and their doc.
//!
//! What the wrappers still buy is the TESTING pairing: each is exposed so an
//! oracle can pin the predicate and the whole-engine verdict against ONE hand
//! oracle in one body. Two assertions over one oracle cannot drift into two
//! different beliefs about one rule — and now they cannot drift into two
//! different IMPLEMENTATIONS of it either.
//!
//! # Coverage — a stand-down is REPORTED, never silent
//!
//! Every place this module declines to judge emits a [`StandDown`] naming the
//! node, the decider and the reason. A verifier that quietly skipped a node
//! would report "compared clean" about a node it never looked at, which is the
//! rule ("a verdicting verifier cannot treat a deterministic-
//! truncation hole as compared clean") applied to every other hole as well.
//!
//! # Vocabulary
//!
//! A schedule mismatch is [`DivergenceClass::FireSchedule`] and NOTHING else —
//! this module mints no phrase of its own. The
//! renderer stays [`crate::replay_engine::divergence_class_phrase`].
//!
//! # Purity
//!
//! No clock, no filesystem, no transport: the inputs are numbers the replay
//! executor reads out of the bag, the output is a decision. That is what lets
//! every branch a healthy robot never reaches be oracle-tested.
//!
//! # Platform gate
//!
//! `#[cfg(unix)]` is INHERITED, not intrinsic: the module is pure and would
//! compile anywhere, but the one vocabulary it is required to slot into
//! ([`DivergenceClass`]) lives in the Unix-gated [`crate::replay_engine`]. A
//! second copy of that enum here is exactly the drift the rider forbids, so the
//! gate rides along. If the vocabulary ever un-gates, so can this.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::num::NonZeroU32;

use cerulion_core::read_outcome::{ReadOutcomeKind, ReadSiteRole};
use cerulion_core::replay_feed::EdgeIdentity;
use cerulion_core::scheduler::catchup_clamp::{derive_catchup_cap_override, effective_max_catchup};
use cerulion_core::scheduler::NodeStopCause;

use crate::replay_engine::DivergenceClass;

/// Above this many fires in ONE step the comparison drops to COUNTS and stops
/// materialising per-fire instants.
///
/// A real Period burst is bounded by one step's clock advance; a CORRUPT bag
/// carrying a clock jump of days against a 1 ms interval is not, and a verifier
/// must refuse to allocate on a number it read out of a file. The count
/// comparison is unaffected, so a divergence is still caught — only its
/// rendering thins.
pub const PERIOD_BURST_RENDER_CAP: u32 = 1024;

/// The per-step Sync burst ceiling — `cerulion_core`'s own
/// constant, never a mirror.
///
/// `Scheduler::decide_node`'s Sync arm answers an aligned step with
/// `FireKind::Sync { max_sets: DATA_PENDING_CARRY_CLAMP }` and
/// `tick_sync_burst` stops at it, so a step recording more fires than this is
/// impossible under EITHER delivery discipline (legacy fires exactly once;
/// per-set fires at most this many times).
///
/// A RE-EXPORT rather than a re-derivation from
/// `graph::topology::MAX_CONSUMER_DEPTH`: the tie between the burst cap and the
/// consumer-depth ceiling is the core's own semantic claim, and restating it
/// here would be a second copy of a rule whose whole job is to agree — the
/// duplicated-rule class this module keeps deleting. A re-export cannot drift, so it
/// needs no drift test; the LITERAL is pinned where it lives, by
/// `cerulion_core::graph::topology::tests::max_consumer_depth_pinned_at_64`.
pub const SYNC_BURST_MAX_SETS: u32 = cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP as u32;

/// How many CANDIDATE stamps `verify_sync` will hold for one
/// trigger input in one step.
///
/// The [`PERIOD_BURST_RENDER_CAP`] precedent, for the same reason: a verifier
/// must not allocate on a number it read out of a file. A step's candidate
/// count is already bounded by the read-log record budget, but a bag is
/// untrusted input and that budget is not this module's to rely on.
///
/// When the cap bites the feasibility arm takes the CONSERVATIVE branch — the
/// transversal is treated as EXISTING and no finding is emitted — because a
/// verifier must not convict because it ran out of room. The SUPPLY arm's
/// carried term is the stored vector's LENGTH, so the cap bounds it as well —
/// which is why EVERY input's carry is cut at its depth ceiling first
/// ([`NodeDecl::trigger_input_capacities`]): a carry that reached this cap would
/// pin arm A at the burst cap and skip arm B for the rest of the run. The cap
/// is therefore a per-STEP condition (this step's own records overflowed the
/// vector) with no state carried across steps.
pub const SYNC_CANDIDATE_CAP: usize = 1024;

/// The most heads a trigger input's CROSS-STEP carry may hold — half the
/// candidate cap, so a carried set can never fill the feasibility vector on
/// its own and the arm-B admission cap stays a per-STEP condition (a carry
/// ceiling clamped AT the cap filled the vector, the first
/// new record of the next step tripped `candidates_capped`, and every later
/// fire was accepted without a feasibility check — an out-of-window Sync fire
/// replayed CLEAN). An input whose physical ceiling (`capacity + 2`) exceeds
/// this room is not truncated: the node STANDS DOWN
/// ([`StandDownReason::QueueExceedsVerifierRoom`]) before its first step is
/// judged — a loud "no claim", never a silent decline, never a cut that drops
/// heads the matcher holds, and never a verdict on the steps that convict
/// before the carry would have been cut.
pub const SYNC_CARRY_ROOM: usize = SYNC_CANDIDATE_CAP / 2;

// Every input's cross-step carry is cut at its physical ceiling — its
// effective capacity (declared depth × publisher connections) + 2 (the
// `verify_sync` carry-forward below) — and that ceiling must fit the carry
// ROOM for the arm-B cap to stay a per-step condition. A single-connection
// input ALWAYS fits: the two constants live in different crates, so this pins
// the claim where a bump to either would fail to compile rather than silently
// turn every single-writer node into a stand-down. (A many-writer bus can
// exceed the room; that node stands down loudly rather than being cut.)
const _: () = assert!(
    cerulion_core::graph::topology::MAX_CONSUMER_DEPTH + 2 <= SYNC_CARRY_ROOM,
    "a single-connection input's depth + 2 ceiling must fit SYNC_CARRY_ROOM"
);

// ---------------------------------------------------------------------------
// Vocabulary
// ---------------------------------------------------------------------------

/// WHICH rule produced a finding or declined to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Decider {
    /// The `period_ms` whole-interval schedule.
    Period,
    /// The `throttle_ms` producer rate cap.
    Throttle,
    /// `sync_window_ms` / `unbounded_sync` alignment.
    Sync,
    /// Per-message FIFO: fires per step against the read log's `popped`.
    FifoPop,
    /// A `consume = latest` data trigger: at most one fire per step, and
    /// exactly one on a step whose trigger drain popped a frame unless the
    /// node is throttled.
    LatestFire,
    /// The cross-rank `block` credit edge. **Never re-derived** — it appears
    /// only on [`StandDown`]s and [`ConservationFinding`]s, so a reader of a
    /// stand-down list can tell "we declined to judge this node's schedule
    /// because of a block edge" from "we could not even run the conservation
    /// assert".
    BlockCredit,
    /// The RECORDING's own read log, judged before any rule is.
    ///
    /// Also never re-derived, and for the same reason [`Self::BlockCredit`]
    /// is not: it exists so a stand-down can say "no rule ran, because the
    /// record stream this node's rules would read is not one the recorder can
    /// have written". Naming a real decider there would claim that THAT rule
    /// looked and declined, when the truth is that the evidence was refused
    /// upstream of all of them — including for a node
    /// ([`TriggerDecl::Unmodelled`], a `Period` node) that has no read-driven
    /// rule to decline.
    ReadLog,
}

/// What a RESUMED pass RESTORED into its scheduler before the first step this
/// module judges: the `Sync` heads `Scheduler::restore_sync_input_timestamps`
/// minted from the anchor's framework section, per node, per input.
///
/// The branch this guards is reachable: `resolve_resume` admits a
/// `coordination: free_run` bag with exactly ONE worker rank into the ordinary
/// resume, and that pass is judged HERE (the verifier runs on every free-run
/// pass). A restored head is UNBACKED (a real stamp with no kind-6 record
/// behind it, since the read that filled it happened before the recording's
/// first retained step), so a Sync rule that folded only the records it can
/// see would judge a map MISSING those members and convict a healthy resume on
/// its first step (arm B: no transversal on an input whose head is real). The
/// heads are therefore SEEDED as the matcher's own: the scheduler holds them
/// (`HeadState::Filled { backed: false }` is still a filled head to
/// `align()`), so the verifier starts from them.
///
/// A from-start pass restores nothing ([`Self::none`]) and every rule runs
/// exactly as it does without a resume; the from-start oracles are pinned on
/// that.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct PassRestore {
    /// `node id -> (input -> wire stamp)`: what the anchor's framework section
    /// stated as each Sync node's `sync_input_timestamps` at the anchor step.
    sync_heads: BTreeMap<String, BTreeMap<String, u64>>,
    /// The pass resumed from an anchor, so its first step may fire a frame a
    /// step before the recording's first retained one popped
    /// ([`fifo_resume_seed`]).
    resumed: bool,
    /// The nodes whose stop the checkpoint a resumed pass began from STATES:
    /// stopped there, or running there on a bag at which every complete
    /// checkpoint part of a stopped node carries the stopped flag. Every other
    /// node of a resumed pass is one whose stop the
    /// recording does not state ([`Self::stop_unstated`]). Empty on every
    /// from-start pass and on every resumed pass of a bag that states no stop.
    stops_stated: BTreeSet<String>,
}

impl PassRestore {
    /// A pass that restored nothing: every from-start pass, of either mode.
    pub(crate) const fn none() -> Self {
        Self {
            sync_heads: BTreeMap::new(),
            resumed: false,
            stops_stated: BTreeSet::new(),
        }
    }

    /// The heads a resume plan restored (`ResumePlan::sync_input_timestamps`,
    /// exactly what `Scheduler::restore_sync_input_timestamps` was handed),
    /// on a resumed pass whose checkpoint states no node's stop.
    pub(crate) fn from_sync_heads(sync_heads: BTreeMap<String, BTreeMap<String, u64>>) -> Self {
        Self {
            sync_heads,
            resumed: true,
            stops_stated: BTreeSet::new(),
        }
    }

    /// The same restore, with the nodes whose stop the checkpoint states
    /// (`AnchorStops` in the engine: stopped, or running on a bag at
    /// `trace_format` 10 or later). The engine builds this set and the
    /// pass's [`PassStops::at_anchor`] seed from one `AnchorStops`, so every
    /// node seeded stopped at the anchor is in it.
    pub(crate) fn with_stops_stated(mut self, nodes: BTreeSet<String>) -> Self {
        self.stops_stated = nodes;
        self
    }

    /// On a resumed pass, does the checkpoint leave `node_id`'s stop unstated?
    /// A from-start pass re-executes every stop, so nothing is unstated there.
    fn stop_unstated(&self, node_id: &str) -> bool {
        self.resumed && !self.stops_stated.contains(node_id)
    }

    /// The restored heads of ONE node, if the anchor stated any.
    fn sync_heads_for(&self, node_id: &str) -> Option<&BTreeMap<String, u64>> {
        self.sync_heads.get(node_id)
    }
}

/// Where each node of the pass was STOPPED ([`StopPoint`]): at the checkpoint
/// a resumed pass began from, as that checkpoint states it; by a fire the
/// recording's trace states stopped it (a NODE-STOP record, on a bag at the
/// node-stops `trace_format` or later); or by a fire the re-execution performed (a
/// `NodeError::Fatal` return or the panic breaker), with the stopping fire's
/// position in that step's burst and its cause.
///
/// A stopped node never fires again, so the recording holds no fire of it
/// after the stop, and every decider must stop predicting there: the clock
/// still passes Period deadlines, and the boundary drain still pops a stopped
/// node's FIFO inputs and aligns its Sync heads, none of which is an owed fire
/// any more. An in-pass stop comes from the RE-EXECUTION, not from the
/// recording, so a recording that kept firing past the stop is still a
/// finding. Replay = Live puts the re-executed stop on the recorded one, and
/// a stop at the checkpoint on the stop the recorded run had made before it.
/// A recorded stop is noted before the step's re-execution, so the recording's
/// own stop is the one every rule judges by, and a re-executed stop that
/// disagrees with it is a finding of its own ([`first_stop_disagreement`]).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct PassStops {
    stopped_at: BTreeMap<String, StopPoint>,
}

/// Where ONE node was stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum StopPoint {
    /// The checkpoint a resumed pass began from states the node as stopped at
    /// `anchor_step`. Every step this module judges comes after it, so no
    /// step owes the node a fire, and no step is its stopping step.
    AtAnchor {
        /// The checkpoint's step, `S`.
        anchor_step: u64,
    },
    /// The re-execution stopped the node at `step` with `cause`, and `fires`
    /// is how many fires of the node that step's re-execution performed, the
    /// stopping fire included (`1` = the first fire of the burst stopped it).
    ///
    /// The position is what holds a stop INSIDE a burst to the recording: a
    /// replay that stops on the first of three recorded fires skips the other
    /// two, and the step alone cannot tell that from a replay that stopped on
    /// the third.
    InPass {
        /// The step whose fire stopped the node.
        step: u64,
        /// The stopping fire's position in that step's burst.
        fires: u32,
        /// Why the node stopped: a fatal error or the consecutive-panic
        /// breaker, the two stops that disable a node.
        cause: NodeStopCause,
    },
    /// The recording's trace states that the `fires`-th fire of the node at
    /// `step` stopped it, with `cause`. A stop whose cause leaves the node
    /// firing ([`NodeStopCause::fires_again`]: a poisoned entry, whose later
    /// fires skip its tick) changes no rule's expectation; any other is judged
    /// as [`Self::InPass`] is.
    Recorded {
        /// The step whose fire stopped the node.
        step: u64,
        /// The stopping fire's position among the node's fires of that step,
        /// from 1.
        fires: NonZeroU32,
        /// Why the node stopped.
        cause: NodeStopCause,
    },
}

impl StopPoint {
    /// Is `step` after the stop, so the node owes no fire there?
    fn is_after(self, step: u64) -> bool {
        match self {
            Self::AtAnchor { anchor_step } => step > anchor_step,
            Self::InPass { step: stop, .. } => step > stop,
            Self::Recorded {
                step: stop, cause, ..
            } => !cause.fires_again() && step > stop,
        }
    }

    /// Is `step` after a stop that released the node's `block` slots? A stop
    /// at the checkpoint released them before it, and a fatal error or a
    /// poisoned entry releases them at the stopping fire
    /// (`release_held_block_slots`), though a poisoned node keeps firing; the
    /// consecutive-panic breaker releases none, in the re-execution as in the
    /// recording.
    fn slots_released_after(self, step: u64) -> bool {
        self.slots_released_at().is_some_and(|stop| step > stop)
    }

    /// The step after which the stop released the node's `block` slots: the
    /// checkpoint's step for a stop at the checkpoint, the stopping step for
    /// a fatal error or a poisoned entry, and `None` for the
    /// consecutive-panic breaker, which releases none.
    fn slots_released_at(self) -> Option<u64> {
        match self {
            Self::AtAnchor { anchor_step } => Some(anchor_step),
            Self::InPass {
                step: stop, cause, ..
            }
            | Self::Recorded {
                step: stop, cause, ..
            } => match cause {
                NodeStopCause::FatalError | NodeStopCause::EntryPoisoned => Some(stop),
                NodeStopCause::DisabledAfterPanics => None,
            },
        }
    }

    /// At the step whose fire stopped the node in the pass, how many fires of
    /// it that step's re-execution performed; `None` at every other step, and
    /// at every step for a stop at the checkpoint.
    fn burst_at(self, step: u64) -> Option<u32> {
        match self {
            Self::InPass {
                step: stop, fires, ..
            } if stop == step => Some(fires),
            Self::Recorded {
                step: stop,
                fires,
                cause,
            } if stop == step && !cause.fires_again() => Some(fires.get()),
            Self::InPass { .. } | Self::AtAnchor { .. } | Self::Recorded { .. } => None,
        }
    }
}

impl PassStops {
    /// No node stopped.
    pub(crate) const fn none() -> Self {
        Self {
            stopped_at: BTreeMap::new(),
        }
    }

    /// The stops the checkpoint a resumed pass began from states: each node
    /// in `nodes` stopped at `anchor_step` ([`StopPoint::AtAnchor`]).
    pub(crate) fn at_anchor<'a>(
        anchor_step: u64,
        nodes: impl IntoIterator<Item = &'a str>,
    ) -> Self {
        Self {
            stopped_at: nodes
                .into_iter()
                .map(|node| (node.to_string(), StopPoint::AtAnchor { anchor_step }))
                .collect(),
        }
    }

    /// Note that `node_id` was stopped with `cause` by a fire at `step`, the
    /// `fires`-th fire of the node in that step (the stopping fire included).
    /// The FIRST stop wins: a node is stopped once, and a node stopped at the
    /// checkpoint keeps that stop.
    pub(crate) fn note(&mut self, node_id: &str, step: u64, fires: u32, cause: NodeStopCause) {
        self.stopped_at
            .entry(node_id.to_string())
            .or_insert(StopPoint::InPass { step, fires, cause });
    }

    /// Note the stop the recording's trace states at `step` ([`StopPoint::Recorded`]).
    /// The FIRST stop wins, as for [`Self::note`].
    pub(crate) fn note_recorded(&mut self, step: u64, stop: &StepStop) {
        self.stopped_at
            .entry(stop.node_id.clone())
            .or_insert(StopPoint::Recorded {
                step,
                fires: stop.fires,
                cause: stop.cause,
            });
    }

    /// Is `node_id` stopped, at the checkpoint or by a noted fire?
    pub(crate) fn contains(&self, node_id: &str) -> bool {
        self.stopped_at.contains_key(node_id)
    }

    /// Where `node_id` was stopped, if it was.
    fn stop_point(&self, node_id: &str) -> Option<StopPoint> {
        self.stopped_at.get(node_id).copied()
    }

    /// The step after which `node_id`'s stop released its `block` slots, if
    /// a stop did ([`StopPoint::slots_released_at`]).
    pub(crate) fn slots_released_at(&self, node_id: &str) -> Option<u64> {
        self.stop_point(node_id)?.slots_released_at()
    }
}

/// One node's stop at one step, as the recording's trace holds it (a
/// NODE-STOP record) or as the re-execution made it (the stopping fire's trace
/// entry).
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct StepStop {
    /// The stopped node.
    pub(crate) node_id: String,
    /// The rank the node ran on in the recording: its record's rank, or the
    /// rank the recorded manifests give the re-executed node.
    pub(crate) rank: u32,
    /// The stopping fire's position among the node's fires of the step, the
    /// stopping fire included (`1` = its first fire stopped it).
    pub(crate) fires: NonZeroU32,
    /// Why the node stopped.
    pub(crate) cause: NodeStopCause,
}

/// A step at which the re-execution's stop of one node differs from the stop
/// the recording's trace holds. Each stop is `(fires, cause)`: the stopping
/// fire's position among the node's fires of the step, and why. `rank` is the
/// rank the node ran on in the recording.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum StopDisagreement {
    /// The recording stops the node at the step; the re-execution does not.
    NotReExecuted {
        /// The node.
        node_id: String,
        /// Its recorded rank.
        rank: u32,
        /// The recording's stop.
        recorded: (NonZeroU32, NodeStopCause),
    },
    /// The re-execution stops the node at the step; the recording does not.
    NotRecorded {
        /// The node.
        node_id: String,
        /// Its recorded rank.
        rank: u32,
        /// The re-execution's stop.
        replayed: (NonZeroU32, NodeStopCause),
    },
    /// Both stop the node at the step, at another fire or for another cause.
    Differs {
        /// The node.
        node_id: String,
        /// Its recorded rank.
        rank: u32,
        /// The recording's stop.
        recorded: (NonZeroU32, NodeStopCause),
        /// The re-execution's stop.
        replayed: (NonZeroU32, NodeStopCause),
    },
}

impl StopDisagreement {
    /// The rank the node ran on in the recording.
    pub(crate) fn rank(&self) -> u32 {
        match self {
            Self::NotReExecuted { rank, .. }
            | Self::NotRecorded { rank, .. }
            | Self::Differs { rank, .. } => *rank,
        }
    }
}

impl fmt::Display for StopDisagreement {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let cause = |c: NodeStopCause| c.death_cause().as_wire();
        match self {
            Self::NotReExecuted {
                node_id,
                recorded: (fires, c),
                ..
            } => write!(
                f,
                "the recording stops node '{node_id}' at its fire {fires} of the step ({}), and \
                 this re-execution does not stop it there",
                cause(*c)
            ),
            Self::NotRecorded {
                node_id,
                replayed: (fires, c),
                ..
            } => write!(
                f,
                "this re-execution stops node '{node_id}' at its fire {fires} of the step ({}), \
                 and the recording holds no stop of it there",
                cause(*c)
            ),
            Self::Differs {
                node_id,
                recorded: (rf, rc),
                replayed: (pf, pc),
                ..
            } => write!(
                f,
                "the recording stops node '{node_id}' at its fire {rf} of the step ({}), and \
                 this re-execution stops it at its fire {pf} ({})",
                cause(*rc),
                cause(*pc)
            ),
        }
    }
}

/// PURE: the first node at one step whose re-executed stop differs from the
/// recorded one, or `None` when the two agree. The recorded stops are asked
/// first, in the order the trace holds them, then the re-executed stops the
/// recording does not hold, in the order the re-execution made them.
pub(crate) fn first_stop_disagreement(
    recorded: &[StepStop],
    replayed: &[StepStop],
) -> Option<StopDisagreement> {
    let side = |s: &StepStop| (s.fires, s.cause);
    for r in recorded {
        match replayed.iter().find(|p| p.node_id == r.node_id) {
            None => {
                return Some(StopDisagreement::NotReExecuted {
                    node_id: r.node_id.clone(),
                    rank: r.rank,
                    recorded: side(r),
                })
            }
            Some(p) if side(p) != side(r) => {
                return Some(StopDisagreement::Differs {
                    node_id: r.node_id.clone(),
                    rank: r.rank,
                    recorded: side(r),
                    replayed: side(p),
                })
            }
            Some(_) => {}
        }
    }
    replayed
        .iter()
        .find(|p| !recorded.iter().any(|r| r.node_id == p.node_id))
        .map(|p| StopDisagreement::NotRecorded {
            node_id: p.node_id.clone(),
            rank: p.rank,
            replayed: side(p),
        })
}

/// At the step a node was stopped in the pass, the recording holds the
/// predicted burst up to and including the stopping fire: the PREFIX of
/// `expected` whose length is the stopping fire's position, `fires`
/// ([`StopPoint::burst_at`]). A recording that stopped earlier or later in
/// the burst, or at other instants, or past the prediction, is a divergence.
fn is_stop_step_burst(expected: &StepFires, recorded: &StepFires, fires: u32) -> bool {
    let n = recorded.fire_count();
    if n == 0 || n != fires || n > expected.fire_count() {
        return false;
    }
    // Both sides were built with the same `render_instants` flag, so either
    // both carry instants or neither does.
    let want = expected.instants();
    want.is_empty() || want.get(..n as usize) == Some(recorded.instants())
}

/// A `period_ms` node that a `block` edge can hold ([`NodeDecl::may_be_held_by`])
/// fired a strict PREFIX of the burst `derived` owed at this step: fewer
/// fires, the `j`-th at `first_fire_ns + j * interval_ns`. That is what the
/// hold records, and nothing else: the pre-fire check defers the whole tick
/// (no fire) or stops the catch-up burst before its next fire, and every
/// fire it lets through is the next owed instant. `recorded_at` carries the
/// recorded instants whatever the burst's size, so a burst past
/// [`PERIOD_BURST_RENDER_CAP`] is checked fire by fire too.
fn is_block_held_period_burst(derived: &PeriodStep, interval_ns: u64, recorded_at: &[u64]) -> bool {
    u32::try_from(recorded_at.len()).is_ok_and(|n| n < derived.fire_count)
        && recorded_at.iter().enumerate().all(|(j, &at)| {
            let j = u64::try_from(j).unwrap_or(u64::MAX);
            at == derived
                .first_fire_ns
                .saturating_add(j.saturating_mul(interval_ns))
        })
}

/// After `node`'s stop, it fires no more: the expectation is
/// NO fire, whatever its rule would derive, and a recorded fire there is a
/// finding under `decider`. Returns `true` when it pushed that finding (the
/// rule then stops judging the node, as on any other finding).
///
/// Every rule asks this before its own arithmetic, because the inputs keep
/// moving after the stop: the boundary drain still pops a stopped node's
/// trigger inputs (FIFO would read each pop as an owed fire) and still aligns
/// its Sync heads (arm C would read an aligned head as an owed fire), and the
/// clock still passes its Period deadlines.
fn recorded_fire_after_stop(
    node: &NodeDecl,
    step: &RecordedStep,
    decider: Decider,
    with_instants: bool,
    report: &mut RederivationReport,
) -> bool {
    let recorded = recorded_fires(step, &node.node_id, with_instants);
    if recorded.fire_count() == 0 {
        return false;
    }
    report.findings.push(ScheduleFinding {
        node_id: node.node_id.clone(),
        step: step.step,
        decider,
        expected: StepFires::none(),
        recorded,
        unread: None,
        caveat: None,
    });
    true
}

/// May THIS BAG's kind-6 role bits be read as roles?
///
/// A named two-state rather than a `bool`, because every consumer in this
/// module takes it and `verify(.., true)` at a call site says nothing about
/// WHICH truth is being asserted — a caller that swapped it for the sibling
/// `block_gated` flag next door would compile and would silently read an
/// archived bag's zeroed bits as declarations. The bool survives at the
/// BOUNDARY (`replay_engine::PassInputs::roles_stamped`, which also
/// drives the injection steering) and is converted ONCE, where the bag's
/// `trace_format` is already the subject.
///
/// [`Self::Declined`] is not "the bits are absent" — it is "this reader may
/// not believe them", which is also the answer for a bag whose bits are right
/// there under a `trace_format` that predates them (the adversarial half of the
/// threshold).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RoleTrust {
    /// `trace_format >= replay_engine::ROLE_STAMPED_MIN_TRACE_FORMAT`: a
    /// record whose role NAMES a site (`Drain` / `Body`) may be steered on.
    Believed {
        /// `trace_format >= replay_engine::EVERY_CONSULT_MIN_TRACE_FORMAT`:
        /// every gated consult of this bag wrote a record, so a `NoFrame`
        /// under the `Drain` role is the empty drain's own record and not a
        /// shape no recorder writes. `false` on formats 5 and 6, whose empty
        /// drains wrote nothing.
        consults_recorded: bool,
    },
    /// Every archived bag, and any bag whose stamp forbids reading the bits.
    /// Every rule below takes its pre-roles arm, byte for byte.
    Declined,
}

impl RoleTrust {
    /// Whether roles may be steered on.
    pub fn believed(self) -> bool {
        matches!(self, Self::Believed { .. })
    }

    /// Whether every gated consult of this bag wrote a record. `false` under
    /// [`Self::Declined`]: the consult format sits above the role format, so
    /// a bag whose roles cannot be read wrote no consult records either.
    pub fn consults_recorded(self) -> bool {
        matches!(
            self,
            Self::Believed {
                consults_recorded: true
            }
        )
    }
}

impl RoleTrust {
    /// The ONE conversion, from the boundary's two bag terms: `roles_stamped`
    /// (`trace_format >= 5`) and `consults_recorded` (`trace_format >= 7`).
    ///
    /// A NAMED constructor rather than `impl From<bool>`, because every
    /// flag threaded beside these is also a `bool` (`block_gated`,
    /// `suppressible`, `is_last_pass`) and `RoleTrust::from(x)` reads as a
    /// conversion whatever `x` means, so the wrong one compiles and silently
    /// declares an archived bag's zeroed bits trustworthy. The name says which
    /// truths are being asserted, in the order the formats arrived.
    pub(crate) fn from_stamped(roles_stamped: bool, consults_recorded: bool) -> Self {
        // The consult format is above the role format, so the pair
        // (false, true) names no bag a reader can meet.
        debug_assert!(
            roles_stamped || !consults_recorded,
            "a bag cannot record every consult without stamping roles"
        );
        if roles_stamped {
            Self::Believed { consults_recorded }
        } else {
            Self::Declined
        }
    }
}

impl Decider {
    /// The stable label a finding renders under.
    pub fn label(self) -> &'static str {
        match self {
            Self::Period => "period_ms schedule",
            Self::Throttle => "throttle_ms gate",
            Self::Sync => "sync alignment",
            Self::FifoPop => "FIFO pop count",
            Self::LatestFire => "consume = latest fire count",
            Self::BlockCredit => "block credit",
            Self::ReadLog => "the recorded read log",
        }
    }
}

impl fmt::Display for Decider {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.label())
    }
}

// ---------------------------------------------------------------------------
// Inputs — what the replay executor reads out of the bag
// ---------------------------------------------------------------------------

/// A node's DECLARED trigger, as the replayed graph declares it.
///
/// This is the candidate's side of the comparison: the recording says what
/// fired, the declaration says what should have.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TriggerDecl {
    /// `#[cerulion_node(period_ms = N)]`.
    Period {
        /// The declared interval in nanoseconds.
        interval_ns: u64,
        /// The declared `max_catchup`, verbatim (`None` = undeclared).
        max_catchup: Option<u32>,
        /// The catch-up clamp's armed plane the recording ran under, if any:
        /// the SAME onset the replay hands its own scheduler. The per-step
        /// clamp is derived from it exactly as the live scheduler derives it
        /// ([`derive_catchup_cap_override`] at each step, then
        /// [`effective_max_catchup`]), never re-implemented and never
        /// flattened to one number: the clamp is in force only from the
        /// onset's first anchor step, and a from-start replay crosses that
        /// step.
        ///
        /// A per-run `Option<u32>` here would run the re-derivation UNCLAMPED
        /// while the recording and the replay both ran the clamp. Under
        /// lockstep the two never disagree (the quantum is the tightest
        /// period, so a Period node is never owed more than one fire per
        /// step); under a free-run rank's wall-following clock a wall stall
        /// owes several, the scheduler fires `ARMED_MAX_CATCHUP_DEFAULT` of
        /// them, and an unclamped verifier expects them all (measured on one
        /// Linux capture: `re-derived 6 fire(s) ... recorded 4` on a 300 ms
        /// stall, exit 6 against a candidate that did nothing wrong).
        arm_onset: Option<cerulion_core::scheduler::catchup_clamp::ArmOnset>,
    },
    /// `sync_window_ms = N` (`window_ns = Some`) or `unbounded_sync`
    /// (`window_ns = None`) over the node's `#[input(trigger)]` ports.
    Sync {
        /// The declared window, or `None` for `unbounded_sync`.
        window_ns: Option<u64>,
        /// The `#[input(trigger)]`-marked inputs, in declaration order.
        trigger_inputs: Vec<String>,
    },
    /// A data-trigger node.
    Data {
        /// The `#[input(trigger)]`-marked inputs, in declaration order.
        trigger_inputs: Vec<String>,
        /// How the live graph read the trigger input.
        drain: FifoDrain,
    },
    /// A data-trigger node whose trigger input declares `consume = latest`.
    DataLatest {
        /// The `#[input(trigger)]`-marked inputs, in declaration order.
        trigger_inputs: Vec<String>,
        /// How the live graph read the trigger input.
        drain: LatestDrain,
        /// The publishers the graph provisions the trigger input's topic
        /// with: the graph's producer count for a topic a graph node
        /// produces, the shared multi-publisher port cap for one the graph
        /// lists in `multi_publisher_topics`, and `None` for a topic no graph
        /// node produces, whose publisher count nothing caps. The transport
        /// enforces the cap only on a service the graph created: one that
        /// already existed with more publisher slots is opened with a warning
        /// and accepts publishers from outside the graph, so the unread-frame
        /// rule also counts every writer the read log names on the input
        /// ([`RecordedRead::writer`]). Read only where the input is read
        /// through two subscribers.
        writers: Option<u32>,
        /// The trigger input's declared queue depth (`#[input(depth = N)]`),
        /// from the same `InputMeta` entry that declares it `consume = latest`.
        /// The runtime sizes the trigger-drain subscriber's queue to at most
        /// it on each publisher connection, so that queue holds at most
        /// `depth` frames per writer. Read only where the input is read through two
        /// subscribers.
        depth: u32,
        /// The producer annotation rule the recording staged its read log
        /// under: [`EdgeIdentity::EveryEdge`] from `trace_format` 8 on,
        /// [`EdgeIdentity::MultiWriterEdges`] below it. Under the first a
        /// writer change on any edge stages an annotation, so a counted frame
        /// recorded before its read site's first annotation in the pass is a
        /// frame of the writer run the pass began inside, and the unread-frame
        /// rule counts that run's writer. Read only where the input is read
        /// through two subscribers.
        identity: EdgeIdentity,
    },
    /// A `sync_window_ms` node that aligns its trigger inputs on each
    /// message's `header.stamp` (capture time) instead of its wire stamp. The
    /// read log carries wire stamps only, so the Sync rule cannot re-derive
    /// this node's sets and stands down on it
    /// ([`StandDownReason::CaptureTimeSync`]).
    SyncOnCaptureTime {
        /// The `#[input(trigger)]`-marked inputs, in declaration order.
        trigger_inputs: Vec<String>,
    },
    /// Anything this module does not model (External, host-driven). No
    /// schedule re-derivation is attempted and no stand-down is emitted —
    /// there is no rule to decline.
    Unmodelled,
}

/// How the live graph read a `consume = latest` data-trigger input: through
/// one subscriber or through two.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LatestDrain {
    /// One subscriber: the step boundary's drain freezes the frame the tick
    /// then reads, so a step whose drain popped a frame fires the node. The
    /// recording staged no trigger-drain (`Drain`) read stage for the input.
    Unified,
    /// Two subscribers: the boundary drain pops the trigger subscriber's copy
    /// of each frame and the tick reads the body subscriber's copy. On an
    /// entry that answers the body probe (`NodeEntry::probes_trigger_input`)
    /// the step fires the node only while the body subscriber holds a frame no
    /// read has taken. On one that does not, the drain signals one arrival per
    /// counted frame and the scheduler's `consume = latest` arm spends them
    /// all in one fire, so the node fires once at every step whose drain
    /// counted a frame unless a pre-fire check holds it. The bag records
    /// neither which kind the entry was nor
    /// the probe's answers, so the input is judged by the rules that hold for
    /// both. The recording staged a trigger-drain read stage for the input,
    /// or, on a bag that states no per-input stage set, the input declares
    /// `block` or `sample(N)`, which never read through one subscriber.
    Separate,
    /// The bag states no per-input stage set and the declaration does not
    /// settle the drain: a `drop_oldest` input reads through one subscriber
    /// only when its node library exports the unified drain, the node is not a
    /// closure built with the unified drain off, and
    /// `CERULION_DRAIN_DISCIPLINE=separate` was not set, and such a bag records
    /// none of the three. The input is judged on the rules that hold on both
    /// drains, and a step only the unified drain would owe a fire stands down
    /// ([`StandDownReason::LatestDrainUnrecorded`]).
    Unrecorded,
}

/// How the live graph read a FIFO data-trigger input, for the FIFO carry
/// rule ([`TriggerDecl::Data`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FifoDrain {
    /// One subscriber: the step boundary's drain pops one frame into the
    /// frozen slot, or re-offers the frame a deferred fire left there, and
    /// the burst refills the slot after each fire, so at most one popped
    /// frame is left unfired at a step, and the replay pops it after the
    /// step's last fire, as the live burst did. The recording staged no
    /// trigger-drain (`Drain`) read stage for the input.
    Unified,
    /// Two subscribers: the trigger subscriber counts every frame it pops
    /// into the node's pending signals and each fire spends one, so a burst a
    /// pre-fire check stops leaves every unspent signal to later steps, up to
    /// the scheduler's clamp. The recording staged a trigger-drain read
    /// stage for the input, or, on a bag that states no per-input stage set,
    /// the input declares `block` or `sample(N)`, which never read through
    /// one subscriber.
    Separate,
    /// The bag states no per-input stage set and the declaration does not
    /// settle the drain: a `drop_oldest` input, which the core reads through
    /// one subscriber when the node can, and two when it cannot or the run
    /// sets `CERULION_DRAIN_DISCIPLINE=separate`
    /// (`NodeInfo::unifies_data_trigger` unifies only `drop_oldest`, so a
    /// `block` or `sample(N)` input on such a bag is [`Self::Separate`] by
    /// declaration). Judged on the one-frame carry, where only a declared
    /// throttle can leave a frame unfired below the cap, at any step: a
    /// `block` hold is not allowed for, so a held node can be convicted, and
    /// a short step at which its slot was full by the bag's own record says so
    /// ([`FindingCaveat::DrainUnrecordedHold`]). A node a `block` input in
    /// another rank holds ([`NodeDecl::held_across_ranks`]) is the exception:
    /// its rule stands down, and the refill plan takes it as deferrable at
    /// every step, as on any drain.
    Unrecorded,
}

/// One `block` input in a node's rank that reads a topic the node produces:
/// the consumer's credit slot, and what the bag records of what fills and
/// empties it.
///
/// The rank's runtime installs a pre-fire check on every producer of a topic
/// that a `block` input in the rank reads (`graph/runtime.rs`, the producer
/// block edges, by `TopicFlow::holds_its_producers`), and the check holds the
/// producer while the slot counts `depth` frames published and not drained
/// (`scheduler::block::judge_slot`: `outstanding >= depth`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BlockHoldEdge {
    /// The consuming node.
    pub consumer_node: String,
    /// Its `block` input.
    pub consumer_input: String,
    /// The input's depth: the slot's defer line.
    pub depth: u64,
    /// The frames sent to the slot, as far as the bag accounts for them.
    pub record: SlotRecord,
    /// The inputs the consumer's tick reads before this one at every fire.
    pub reads_before: ReadsBefore,
    /// How many frames one fire of the edge's producer can send on the topic.
    pub producer_sends: SendsPerFire,
}

/// How many frames one fire of a `block` edge's producer can send on the
/// slot's topic, as the producer's node info says
/// ([`BlockHoldEdge::producer_sends`]). The bag cannot say: a FIRE record
/// counts no frames, and the frames at a stamp do not say which of the fires
/// at that stamp sent them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SendsPerFire {
    /// At most one: the producer's info says it needs a publisher for every
    /// output it declares, which the `#[cerulion_node]` macro sets. Its
    /// generated tick loans each output at most once, on its first write, and
    /// sends it at most once, when the loan drops. A raw FFI info block that
    /// sets the flag is read the same way.
    AtMostOne,
    /// Any number: the producer's info does not set the flag. A raw FFI node
    /// can commit several frames on one output in one fire. A Python node
    /// sends at most one, but its info cannot set the flag.
    Unbounded,
}

/// What a bag records of the frames sent to one `block` slot.
///
/// A frame's wire stamp is the gating clock of the step that sent it: the
/// loan stamps the transport clock's `now_ns()`, which a deterministic run
/// holds fixed through a step (`graph::node::LazyOutput`), the placement the
/// replay's covered range reads frames by (`CoveredRangeReport`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SlotRecord {
    /// The bag records every frame on the topic: the wire stamp of each,
    /// ascending. The slot's consumer drains it only at its body reads, as
    /// `drain` says.
    Counted {
        /// Every recorded frame's wire stamp, ascending.
        frame_stamps: Vec<u64>,
        /// How one of the consumer's body reads drains the input.
        drain: BodyDrain,
    },
    /// The bag cannot account for every frame sent to the slot: it records no
    /// frames of the topic or a frame header it records does not parse; its
    /// record-health stamp is absent or malformed, keeps no entry for the
    /// topic, reports the topic lossy (frames lost, a wire-sequence anomaly or
    /// a reset sequence baseline) or written by several publishers (declared
    /// or observed), or any frame drained and never written; or the graph lists
    /// the topic in `multi_publisher_topics`. Or the bag does not pin the
    /// input's `block` policy and depth: its `recorder.json` names the input's
    /// queue with another policy or depth than the replayed build gives it, or,
    /// on a bag that names no queues, its graph does not set both
    /// `backpressure: block` and `depth:` for the input. Or the consumer's input
    /// sets `block_timeout_ms`, whose release forgives the slot's frames with no
    /// record; or the bag's fire records do not put the consumer on a later
    /// level than the producer (the same level, an earlier one, either node at
    /// more than one level, or either with no recorded fire), so its read can
    /// drain the slot before the producer decides in the same step, or the bag
    /// does not show the order; or the consumer drains the slot outside its
    /// body reads (a Sync node's trigger input, which its matcher pops). Or
    /// the bag's trace does not hold its node stops (a `trace_format` below
    /// 12, or none), so a consumer's stop, which releases its slot live,
    /// leaves no record. Such a slot never explains a step.
    Unaccounted,
}

/// How one body read of a `block` consumer's input drains the input's queue.
/// A single-frame take ([`ReadOutcomeKind::Taken`]) takes one frame on either
/// drain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BodyDrain {
    /// One frame per read: a FIFO trigger input, which takes the frame the
    /// read records as popped.
    PerFrame,
    /// To empty: a latest-value input (`consume = latest`, or any input that
    /// is not a FIFO trigger), whose read drains the queue to its newest frame
    /// and resyncs the slot: the tick's live read of a `block` input
    /// (`CerulionSubscriber::try_view`).
    ToEmpty,
}

/// The inputs a `block` consumer's tick reads before the edge's input at every
/// fire ([`BlockHoldEdge::reads_before`]): they say whether a consumer fire
/// with no read of the input recorded reached it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReadsBefore {
    /// The inputs a consumer whose info says it needs a publisher for every
    /// output it declares views before the edge's input, in declaration order.
    /// The `#[cerulion_node]` macro sets that flag, and its generated tick
    /// views each input once per fire in that order (an accumulate port is
    /// served from the node's own buffer, not viewed), the first that serves
    /// nothing ending the tick before any later input is read. A raw FFI info
    /// block or a hand-written entry that sets the flag is read the same way.
    Known(Vec<ViewedInput>),
    /// Replay cannot know which inputs the consumer's tick reads, or in what
    /// order: its info does not set the flag.
    Unknown,
}

/// One input a consumer's tick views before a `block` input
/// ([`ReadsBefore::Known`]), and how the tick reads it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ViewedInput {
    /// An input that wakes the node: its data trigger input, a Sync node's
    /// trigger-marked inputs, or every input of a node with no trigger
    /// policy. A fire can pass it with no body read recorded (the frame a
    /// single-subscriber drain froze), and a body read of it that served
    /// nothing ends that fire: a `NoFrame`, or a `Decimated` read, whose
    /// `sample(N)` gate dropped the frame it popped.
    Trigger(String),
    /// Any other input, frozen at the step's boundary or read live. A fire
    /// passes it only on a frame a body read of it at that step records, and a
    /// `NoFrame` ends the fire. A `Decimated` read does not: a frozen input
    /// still serves the frame it held.
    Context(String),
}

/// The `block` edges that MAY hold a node's fire after its trigger drain
/// popped, with no record of the hold in the bag.
///
/// The check runs after the step's trigger drain has popped, and the
/// recording keeps no record of its answer, so a step can pop a trigger frame
/// and record no fire with nothing in the bag to say why. Whether a hold was
/// possible at a given step is bounded from the recording, from each edge's
/// depth, the stamps of the frames recorded on its topic and its consumer's
/// body drains ([`SlotRecord`]). The FIFO, `period_ms` and Sync rules read
/// that bound; the `consume = latest` rule asks only whether an edge exists
/// ([`Self::any`]). A `block` edge is counted only where the bag's fire
/// records put its consumer on a later level than its producer: on any other
/// the consumer's read can drain the slot before the producer decides, or the
/// bag does not show the order, and the replay gives it
/// [`SlotRecord::Unaccounted`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BlockHoldEdges {
    edges: Vec<BlockHoldEdge>,
}

impl BlockHoldEdges {
    /// No `block` input in the node's rank reads a topic the node produces.
    pub fn none() -> Self {
        Self { edges: Vec::new() }
    }

    /// The `block` inputs in the node's rank that read a topic it produces.
    pub fn new(edges: Vec<BlockHoldEdge>) -> Self {
        Self { edges }
    }

    /// Does any `block` edge read a topic the node produces?
    pub fn any(&self) -> bool {
        !self.edges.is_empty()
    }

    /// The edges, in the rank topology's order.
    pub fn edges(&self) -> &[BlockHoldEdge] {
        &self.edges
    }
}

/// One node's declaration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeDecl {
    /// The graph node id, matching the recorded fires' `node_id`.
    pub node_id: String,
    /// Its trigger policy.
    pub trigger: TriggerDecl,
    /// `throttle_ms` in nanoseconds, if declared. Orthogonal to `trigger` —
    /// it stacks with every policy except `period_ms` (rejected at compile
    /// time), so a `Period` node carrying one is a declaration this module
    /// judges on the Period rule alone.
    pub throttle_ns: Option<u64>,
    /// The `block` edges in the node's rank that may hold its fire with no
    /// record in the bag ([`BlockHoldEdges`]). A `block` edge across ranks
    /// reaches this module as [`Self::held_across_ranks`] on its producer
    /// and, where its conservation is judged, as a [`BlockEdgeObservation`]
    /// on its consumer's rank; one inside the rank reaches it only as this
    /// field. Where the node's drain is known (the bag
    /// states it, or a `block` or `sample(N)` declaration settles it), the FIFO
    /// rule lets such a node leave a popped frame or a signal unfired at a step
    /// where an edge's slot was full by the bag's own record
    /// (`PreFireDeferral`), as a throttle lets it at a step its throttle window
    /// covers, and the replay pops a frame left in the slot after the step's
    /// last fire, as the live burst did. For a `drop_oldest` input on a bag
    /// with no stage set ([`FifoDrain::Unrecorded`]) the hold is not allowed
    /// for. The `period_ms` rule judges a step at which an edge's slot was
    /// full by the bag's own record on the first fires it owed, and the Sync
    /// rule does not convict an aligned set left unfired there; each notes the
    /// node at most once ([`HoldAllowedForNote`]). The
    /// `consume = latest` rule holds such a node to no fire it did not
    /// record: the first step that would owe one stands the rule down
    /// ([`StandDownReason::LatestBlockHeld`]). A `block` edge is counted only
    /// where the bag's fire records put its consumer on a later level than its
    /// producer; any other is [`SlotRecord::Unaccounted`].
    pub may_be_held_by: BlockHoldEdges,
    /// Does a `block` input in another rank read a topic this node produces?
    /// Live, that edge's credit word, in the consumer's process, can defer
    /// the node's fire at any step, and the bag records neither the word nor
    /// its readings. So the `period_ms`, FIFO and `consume = latest` rules
    /// stand the node down ([`StandDownReason::BlockGated`]), and the Sync
    /// rule stands down its owed-fire arm
    /// ([`StandDownReason::SuppressibleFire`]) and still judges the fires the
    /// bag records. The FIFO carry walk the replay
    /// plans its trailing refills from (`FifoCarry`) takes the node as
    /// deferrable at every step.
    pub held_across_ranks: bool,
    /// Does this node wire any input that is NOT
    /// `#[input(trigger)]`-marked?
    ///
    /// It decides whether a Sync fire may be assumed to CONSUME its trigger
    /// heads. The macro's generated tick nests one `try_view` per input in
    /// DECLARATION order and an earlier input yielding nothing collapses the
    /// chain (the pre-first-delivery WAIT —
    /// `transport::subscriber`'s `drain_for_trigger` states it verbatim). A
    /// fire proves every TRIGGER head is `Filled`, so with no non-trigger input
    /// the chain cannot collapse and every trigger head is read; with one, a
    /// head can survive the fire in the subscriber's frozen slot and the NEXT
    /// boundary re-offers it — silently, at the same stamp. So this flag is
    /// exactly "may a spent head come back".
    ///
    /// It WIDENS the supply/candidate carry (`verify_sync`'s "carry forward"
    /// block: a fire on such a node is credited with consuming no head) and
    /// nothing else. A widening can only make the verifier more permissive, which is
    /// why it is not a [`StandDownReason`] — the rule DOES run — but it is
    /// still operator-visible, as a [`CarriedHeadsNote`] in the report.
    pub has_non_trigger_inputs: bool,
    /// Per wired TRIGGER input, the input's EFFECTIVE queue capacity — its
    /// declared depth times the number of publisher connections on the topic
    /// it reads (iceoryx2 keeps ONE queue per publisher connection, each of
    /// the subscriber's declared depth, so a two-writer bus read at depth 10
    /// holds 20 heads) — with the frozen head and the parked `next_head`
    /// added, the physical ceiling on heads the scheduler can hold for that
    /// input at once. It BOUNDS the cross-step carry on every node: a fire on
    /// a [`Self::has_non_trigger_inputs`] node is credited with consuming
    /// nothing, and the ordinary carry grows by pops minus fires on a
    /// fast-input windowed pair, so without a ceiling the carry grows with the
    /// run and both wide-map arms go inert (arm A's supply pins at the burst
    /// cap, arm B is skipped once the candidates cap). A ceiling BELOW the
    /// real capacity is the opposite defect — it drops heads the matcher still
    /// holds and convicts a healthy replay — which is why the multiplier is
    /// part of the value. An input the map does
    /// not name takes `DEFAULT_CONSUMER_DEPTH` (one connection).
    pub trigger_input_capacities: BTreeMap<String, u32>,
}

/// One recorded FIRE (`RECORD_TYPE_FIRE`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordedFire {
    /// The firing node's id, resolved through the rank manifest.
    pub node_id: String,
    /// The record's `fire_time_ns` — the gating-clock instant of THIS fire.
    /// For a Period catch-up burst that is the interval deadline, not the
    /// step clock.
    pub fire_time_ns: u64,
}

/// One recorded kind-6 READ OUTCOME, resolved through the rank manifest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordedRead {
    /// The reading node's id.
    pub node_id: String,
    /// The input port name.
    pub input: String,
    /// The wire outcome kind — [`ReadOutcomeKind`] itself, never a second
    /// vocabulary (the no-second-copy rule).
    pub kind: ReadOutcomeKind,
    /// The served wire SEQUENCE (`None` = the no-frame sentinel).
    ///
    /// `u32`, matching the wire: `trace_ring`'s own doc says "a real wire
    /// sequence is a `u32`, so the two ranges can never collide" with the
    /// `u64::MAX` no-frame sentinel. A `u64` here against the `u32` in
    /// [`crate::replay_inject`] would make the caller narrow twice — silently
    /// TRUNCATING on one side and, on this one, dropping the frame join so a
    /// malformed record surfaces as
    /// [`StandDownReason::MissingWireStamp`] ("a served frame's wire stamp
    /// could not be joined"), which names the wrong cause. The narrowing
    /// happens ONCE, at the demux, and a value the wire cannot have produced is
    /// a corrupt bag rather than a silent degrade.
    pub served_seq: Option<u32>,
    /// Frames this drain consumed. On a [`ReadOutcomeKind::Truncated`] marker
    /// this is REINTERPRETED as the number of records dropped in that merge
    /// window, exactly as the wire defines it.
    pub popped: u32,
    /// The served frame's WIRE timestamp — the PRODUCER's gating clock at loan
    /// time, joined out of the bag's frame stream by `served_seq`.
    ///
    /// It is not in the kind-6 record itself; the caller performs the join,
    /// because only the caller holds the frames. `None` means "no frame served"
    /// or "the join failed", and Sync stands down loudly on the second.
    pub wire_stamp_ns: Option<u64>,
    /// The record's READ-SITE ROLE, verbatim off the wire.
    ///
    /// [`ReadSiteRole::Unstamped`] on every `trace_format` <= 4 bag (the bits
    /// were never written), which is why every consumer here ALSO takes a
    /// `RoleTrust`: whether a role may be BELIEVED is a property of the BAG,
    /// and a reader that keyed on the bits alone would behave identically
    /// today and would silently start believing whatever a future writer put
    /// there.
    pub role: ReadSiteRole,
    /// The writer a [`ReadOutcomeKind::Producer`] annotation names: its
    /// 64-bit producer token, the whole aux word of the record. It names the
    /// writer of every later record of its read site
    /// ([`cerulion_core::read_outcome::writer_run_site`]) on its stage, up to
    /// that site's next annotation. `None` on every other kind.
    pub writer: Option<u64>,
}

/// One recorded scheduler step on ONE rank.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordedStep {
    /// The logical step number.
    pub step: u64,
    /// The recorded `RECORD_TYPE_STEP_BOUNDARY` gating-clock target — the
    /// `current_time_ns` every decider on this rank saw at this step.
    pub clock_ns: u64,
    /// Every FIRE record in this step, in recorded order.
    pub fires: Vec<RecordedFire>,
    /// Every kind-6 record in this step.
    pub reads: Vec<RecordedRead>,
}

/// One cross-rank `block` edge, judged on its consumer's rank, with the
/// publish count the bag's frame stream carries for it. Its producer's rank
/// knows the edge as [`NodeDecl::held_across_ranks`].
///
/// `published_frames` comes from the FRAMES, not from the producer's fires: a
/// fire and a publish are not the same event (an output the tick never writes
/// never publishes), so counting fires would make a legitimately
/// silent tick read as a conservation under-run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BlockEdgeObservation {
    /// The edge's topic.
    pub topic: String,
    /// The consuming node.
    pub consumer_node: String,
    /// The consuming `#[input(backpressure = block)]` port.
    pub consumer_input: String,
    /// The declared `#[input(depth = N)]` ceiling.
    pub depth: u32,
    /// Frames the bag carries on this edge's topic, from its one in-graph
    /// producer and from any writer outside the graph.
    pub published_frames: u64,
}

// ---------------------------------------------------------------------------
// Outputs
// ---------------------------------------------------------------------------

/// What a decider says about ONE (node, step): how many fires, and — when the
/// decider fixes them — at which gating-clock instants.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct StepFires {
    count: u32,
    instants: Vec<u64>,
}

impl StepFires {
    /// No fire at all.
    pub fn none() -> Self {
        Self::default()
    }

    /// A count with no instants — the shape every decider but Period produces.
    pub fn count(count: u32) -> Self {
        Self {
            count,
            instants: Vec::new(),
        }
    }

    /// A fully-determined burst.
    pub fn at(instants: Vec<u64>) -> Self {
        Self {
            count: instants.len() as u32,
            instants,
        }
    }

    /// How many times the node fires at this step.
    ///
    /// The pair is PRIVATE. `instants` is either empty or exactly
    /// `count` long — every constructor above upholds that, and a struct
    /// literal was free to break it, which would have rendered "2 fire(s) at
    /// [t0, t1, t2]" into an operator's divergence finding.
    #[must_use]
    pub fn fire_count(&self) -> u32 {
        self.count
    }

    /// Each fire's gating-clock instant, in order. EMPTY when the decider
    /// constrains only the count (Sync, throttle, FIFO) or when the burst
    /// exceeded [`PERIOD_BURST_RENDER_CAP`].
    #[must_use]
    pub fn instants(&self) -> &[u64] {
        &self.instants
    }
}

impl fmt::Display for StepFires {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.instants.is_empty() {
            write!(f, "{} fire(s)", self.count)
        } else {
            write!(f, "{} fire(s) at {:?}", self.count, self.instants)
        }
    }
}

/// A rank-local decider's re-derivation disagreed with the recorded trace.
///
/// This is a [`DivergenceClass::FireSchedule`] finding and nothing else.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScheduleFinding {
    /// The node whose schedule diverged.
    pub node_id: String,
    /// The step at which the disagreement first appears.
    pub step: u64,
    /// Which rule produced it.
    pub decider: Decider,
    /// What the re-derivation says should have happened.
    pub expected: StepFires,
    /// What the trace records.
    pub recorded: StepFires,
    /// The counted frames behind a [`Decider::LatestFire`] finding on an
    /// input read through two subscribers; `None` on every other finding.
    pub unread: Option<UnreadFrames>,
    /// What the finding cannot rule out, said with it; `None` on most.
    pub caveat: Option<FindingCaveat>,
}

/// What a [`ScheduleFinding`] cannot rule out, rendered after it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FindingCaveat {
    /// A FIFO node fired fewer times than its pops owed at a step where the
    /// bag shows the slot of a `block` edge in its rank full
    /// (`PreFireDeferral`), on a bag that does not record how its
    /// `drop_oldest` trigger input was read
    /// ([`FifoDrain::Unrecorded`]): the hold is not allowed for there, so the
    /// step can be the hold.
    DrainUnrecordedHold,
    /// The step was excused as a hold by `block` slots that the bag shows
    /// released, the last of them at `release_step`, with no read of any of
    /// them by their consumers in between: the slot's producer fired while it
    /// counted its depth, or a producer that sends at most one frame per fire
    /// took its count past the depth. A slot that holds allows neither, so
    /// each was released with no record before then, and the hold is not
    /// allowed for.
    UnrecordedRelease {
        /// The step at which the last of those slots showed its release.
        release_step: u64,
    },
}

impl fmt::Display for FindingCaveat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DrainUnrecordedHold => f.write_str(
                "the bag does not record whether this node's trigger input was read through one \
                 subscriber or two, so a hold by a `block` input in its rank is not allowed for and \
                 can read as this divergence; a bag that records how a FIFO input was read is \
                 judged with the hold",
            ),
            Self::UnrecordedRelease { release_step } => write!(
                f,
                "the recording shows every `block` slot that excused this step released, the \
                 last of them at step {release_step}, with no read by their consumers in between: \
                 its producer fired while it counted its depth, or a producer that sends at most \
                 one frame per fire took it past its depth; a slot that holds allows neither, so \
                 each was released with no record and the hold is not allowed for"
            ),
        }
    }
}

/// The frames behind a [`Decider::LatestFire`] finding on an input read
/// through two subscribers ([`LatestDrain::Separate`], or
/// [`LatestDrain::Unrecorded`]).
///
/// Every frame reaches both subscribers. Of the frames the trigger subscriber
/// counted after the node's last fire, that fire's reads took at most
/// [`Self::read`]; a writer can have been handing at most one to the trigger
/// queue when an earlier read already took it, and at most one more to the
/// body queue when this step asked, so [`Self::in_delivery`] is two per
/// writer: the graph's publisher cap, or the writers the read log names on
/// the input when it names more. Before the node's first fire in the pass, a
/// read the read log does not hold can have taken one queue of them more
/// ([`Self::unlogged`]). Any frame past those sat unread in the body
/// subscriber when this step counted its arrivals, so the step owed the node a
/// fire and the recording holds none: an entry that answers the body probe
/// finds that frame, and one that does not fires on any counted frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnreadFrames {
    /// The trigger input.
    pub input: String,
    /// The newest frame this step's trigger drain counted, by wire sequence.
    pub newest_seq: Option<u32>,
    /// The step of the node's last fire in the pass; `None` before its first.
    pub last_fire: Option<u64>,
    /// Frames the trigger drain counted after that fire, this step's
    /// included.
    pub counted: u64,
    /// Frames that fire's reads took.
    pub read: u64,
    /// Frames the input's writers can still have been delivering: two per
    /// writer, the larger of the graph's publisher cap and the writers the
    /// read log names on the input.
    pub in_delivery: u64,
    /// Frames a read the read log does not hold can have taken: one queue of
    /// the input (its declared depth per writer) before the node's first fire
    /// in the pass ([`LatestBeforeFirstFireNote`]), none after.
    pub unlogged: u64,
}

impl fmt::Display for UnreadFrames {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "input '{}': the trigger drain counted {} frame(s) ",
            self.input, self.counted
        )?;
        match self.last_fire {
            Some(step) => write!(f, "after the fire at step {step}")?,
            None => f.write_str("before the node's first fire")?,
        }
        match self.newest_seq {
            Some(seq) => write!(f, ", the newest seq {seq} at this step")?,
            None => f.write_str(", the newest at this step")?,
        }
        write!(f, "; reads took {}", self.read)?;
        if self.unlogged > 0 {
            write!(
                f,
                ", a read the read log does not hold can have taken {} more,",
                self.unlogged
            )?;
        }
        write!(
            f,
            " and its writers can still have been delivering {}, so at least {} sat \
             unread in the queue the node reads and the step fired nothing",
            self.in_delivery,
            self.counted
                .saturating_sub(self.read)
                .saturating_sub(self.unlogged)
                .saturating_sub(self.in_delivery)
        )
    }
}

impl ScheduleFinding {
    /// The operator-facing class — always [`DivergenceClass::FireSchedule`].
    /// A method rather than a field so no caller can construct a finding
    /// carrying a different class.
    pub fn divergence_class(&self) -> DivergenceClass {
        DivergenceClass::FireSchedule
    }
}

impl fmt::Display for ScheduleFinding {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}: node '{}' step {} {} — re-derived {}, recorded {}",
            self.divergence_class().phrase(),
            self.node_id,
            self.step,
            self.decider,
            self.expected,
            self.recorded,
        )?;
        if let Some(frames) = &self.unread {
            write!(f, "; {frames}")?;
        }
        match &self.caveat {
            Some(caveat) => write!(f, "; {caveat}"),
            None => Ok(()),
        }
    }
}

/// How a block edge's credit conservation broke.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConservationBreach {
    /// More frames were drained than were ever published — the consumer popped
    /// something nobody produced.
    UnderRun,
    /// The final outstanding count exceeds the declared depth, so NO legal
    /// interleave of the recorded publishes and drains keeps the edge inside
    /// its ceiling.
    OverRun {
        /// `published - drained`: the outstanding count the edge cannot avoid
        /// reaching.
        outstanding: u64,
    },
}

/// A block edge's credit conservation does not hold under ANY legal interleave.
///
/// LOUD and typed, and deliberately **non-gating** — see
/// [`RederivationReport::is_clean`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConservationFinding {
    /// The edge's topic.
    pub topic: String,
    /// The consuming node.
    pub consumer_node: String,
    /// The consuming input.
    pub consumer_input: String,
    /// The declared depth.
    pub depth: u32,
    /// Frames published on the edge.
    pub published: u64,
    /// Frames drained by the consumer, from the read log.
    pub drained: u64,
    /// Which bound broke.
    pub breach: ConservationBreach,
}

impl fmt::Display for ConservationFinding {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let what = match self.breach {
            ConservationBreach::UnderRun => {
                format!("drained {} > published {}", self.drained, self.published)
            }
            ConservationBreach::OverRun { outstanding } => format!(
                "outstanding {} exceeds depth {} (published {}, drained {})",
                outstanding, self.depth, self.published, self.drained
            ),
        };
        write!(
            f,
            "block credit conservation broken on '{}' -> {}.{}: {} \
             (report-only — never a replay verdict)",
            self.topic, self.consumer_node, self.consumer_input, what,
        )
    }
}

/// Why a decider declined to judge.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StandDownReason {
    /// The node produces onto a cross-rank `block` edge, so its fires are
    /// gated by occupancy the log does not record.
    BlockGated,
    /// A Period node the recording never fired — there is no phase evidence to
    /// anchor the schedule on.
    NoPhaseAnchor,
    /// A Period node declaring a zero interval: the whole-interval advance is
    /// undefined and the live loop would not terminate on it either.
    ZeroInterval,
    /// A [`ReadOutcomeKind::Truncated`] marker sits on an input this decider
    /// reads, so its record stream has a deterministic hole.
    TruncatedReadLog,
    /// A [`ReadOutcomeKind::Decimated`] read sits on a trigger input: frames
    /// were popped and none delivered, so pops do not count fires.
    DecimatedRead,
    /// A trigger input served a frame whose WIRE stamp the caller could not
    /// join, so the alignment spread cannot be computed.
    MissingWireStamp,
    /// The node is gated by something that can only SUPPRESS a fire (a
    /// `throttle_ms` cap, or a block edge), so "aligned but did not fire"
    /// is not evidence of divergence. The opposite direction — "fired while
    /// misaligned" — is still judged.
    SuppressibleFire,
    /// A trigger input's physical queue (its effective
    /// capacity — declared depth × publisher connections — plus the frozen
    /// head and the parked `next_head`) exceeds [`SYNC_CARRY_ROOM`], the most
    /// heads the verifier can carry across a step without its feasibility
    /// arm going inert. The node is NOT judged — decided ONCE, before its
    /// first step (decided at the carry cut, a step that convicted
    /// before reaching the cut still judged it): cutting the carry below the
    /// queue would drop heads the matcher holds and convict a healthy replay;
    /// carrying them all would fill the candidate vector and accept every
    /// later fire unchecked. A many-writer bus read at a deep queue is the
    /// shape; a single-connection input can never reach it (const-asserted).
    QueueExceedsVerifierRoom,
    /// A trigger input's record stream carries reads whose SITE was INFERRED
    /// and whose inference has collapsed, so which stamps the scheduler's
    /// alignment map actually saw is not recoverable.
    ///
    /// **Raised only where the SITE was INFERRED rather than read.** The
    /// usual case is a `trace_format` <= 4 bag: the wire has no role
    /// bit, so this module infers the SITE from the KIND — and `DrainedBatch`
    /// is emitted by the sync drain (`try_receive_timestamps` →
    /// `drain_samples`) AND by a node body that calls
    /// `AnySubscriber::try_receive` on the same input. Those are two
    /// SUBSCRIBERS with two cursors, so their stamps differ, and only the
    /// drain's reached `sync_input_timestamps`. More than one KIND-inferred
    /// drain-site `DrainedBatch` for one `(node, input)` in one step is the
    /// collision, and nothing on such a bag can take it apart.
    ///
    /// It is **also reachable on a format-5 bag**, and that is not a leftover:
    /// [`ReadSiteRole::from_wire`] decodes an UNWRITTEN `0` to
    /// [`ReadSiteRole::Unstamped`], and such a record takes the pre-roles KIND
    /// arm at every consumer — so a stamped bag can carry drain-site reads
    /// whose site nothing on the wire actually named, and their collisions are
    /// exactly as unrecoverable as an archived bag's. (The value `3` is
    /// [`ReadSiteRole::Peek`], so a `0` is the only unnamed value.)
    ///
    /// **What it is NOT:** a collision among
    /// records whose role is EXPLICITLY [`ReadSiteRole::Drain`]. Those are not
    /// ambiguous at all — the wire named their site — and they are also not
    /// impossible: per-set Sync (the DEFAULT) mints several
    /// drain-role `DrainedBatch` records for one `(node, input)` in one step as
    /// its ORDINARY behaviour. See [`Self::ImpossibleReadShape`].
    AmbiguousReadSite,
    /// A ROLE-STAMPED bag carries a `(kind, role)` pair NO MINT
    /// SITE can produce — a `Drain` role on a BODY-ONLY outcome kind
    /// (`Served`, `Held`, `NoFrame`).
    ///
    /// # The shape this does NOT name, and why
    ///
    /// A tempting definition names a different shape: "two or
    /// more DRAIN-role `DrainedBatch` records for one `(node, input)` in one
    /// step", on the premise that *the drain runs exactly once per step per
    /// trigger input*. That premise does not hold under PER-SET Sync, which is
    /// the DEFAULT delivery discipline: ONE healthy `align()` mints
    /// a `FillBoundary` drain (`drain_for_trigger`), PLUS a
    /// `sync_peek_next_stamp` pop, PLUS up to `DATA_PENDING_CARRY_CLAMP`
    /// `sync_discard_head` pops — every one of them a `DrainedBatch` stamped
    /// [`ReadSiteRole::Drain`] on the same `(node, input)` in the same step,
    /// because the per-set matcher IS the scheduler reading on the node's
    /// behalf. So a detector built on that premise brands a HEALTHY per-set Sync
    /// recording "corrupt — re-record the bag", routinely, on exactly the graphs
    /// the feature exists for.
    ///
    /// # What is left, and why it is genuinely unproducible
    ///
    /// The mint-site table in `transport::subscriber` is the whole evidence:
    /// `Served` / `Held` / `NoFrame` are staged ONLY by the node body's own
    /// read paths (`try_view`, `snapshot_latest`), each passing
    /// [`ReadSiteRole::Body`] as a compile-time constant; the drain sites
    /// (`try_receive_for_drain`, `drain_for_trigger`, the two per-set Sync
    /// matcher ops) stage `DrainedBatch` and `Decimated` and nothing else
    /// (`drain_samples` itself stages only `DrainedBatch`, under either role;
    /// a `Body`-role `Decimated` comes from `try_view` / `snapshot_latest`). A
    /// record pairing `Drain` with a body-only kind therefore names a site that
    /// cannot have written it — with the bits BELIEVED, so it is not an
    /// inference that could be wrong. That is CORRUPTION, and it is reported as
    /// such, LOUDLY and PER NODE.
    ///
    /// `Truncated` and `Producer` are deliberately NOT judged: the overflow
    /// marker carries the STAGE's role (a `Body`-role stage genuinely holds
    /// drain-SITE records under the unified discipline) and a `Producer`
    /// annotation carries its paired READ's role, so both roles are legitimate
    /// on both. `Decimated` is minted at both sites.
    ///
    /// Only records whose role is EXPLICITLY [`ReadSiteRole::Drain`] on a
    /// BELIEVED bag can raise this: a corruption claim must rest on bits that
    /// were believed, so an unwritten `0` or the reserved `3` reaches
    /// [`Self::AmbiguousReadSite`]'s kind arm instead.
    ///
    /// REPORT-ONLY, like every other stand-down: the read log has been
    /// report-only since it existed, and making the first verdict-bearing
    /// read-log condition a by-product of a provenance change would be a scope
    /// smuggle. Whether the read log should ever cross into the verdict is a
    /// separate decision that is not yet made.
    ImpossibleReadShape,
    /// A `block` edge's returned credit cannot be attributed to
    /// the SUBSCRIBER PORT the runtime's credit mirror is wired to, so no
    /// correct `drained` count exists for it.
    ///
    /// # What the mirror actually counts
    ///
    /// `BlockDeferEdge::outstanding` (`graph/runtime.rs:958-1010`) is
    /// incremented once per publish and decremented by
    /// `CerulionSubscriber::record_block_drained`
    /// (`transport/subscriber.rs:1879`), which runs on the ONE subscriber the
    /// consumer's `register_block_probe` was installed on
    /// (`graph/runtime.rs:5168`) — the node's own BODY subscriber.
    ///
    /// # The two shapes that reach here, and the one that does not
    ///
    /// This is a NARROW decline, because the graph settles the common case
    /// (see `CreditBasis`). What is left:
    ///
    /// 1. **A pop under a role the wire did not NAME** — an unwritten `0` on a
    ///    bag whose roles are otherwise believed. Nothing
    ///    can place such a pop on a port: not the wire, which declined to say,
    ///    and not the graph, which knows the discipline but not which site this
    ///    record came from. A record that popped NOTHING is exempt — it enters
    ///    no sum, so it cannot skew one.
    /// 2. **A SYNC trigger input whose stream carries pops under BOTH roles.**
    ///    Per-set Sync unifies onto the probed subscriber
    ///    (`graph/runtime.rs:5683`) while legacy Sync keeps a dedicated
    ///    UNPROBED one (`:5791`), and `per_set_capable` (`:5587`) depends on
    ///    symbol presence and an env knob, neither of which is in the bag —
    ///    see `credit_basis` for why a `trace_format` 5 bag really can carry
    ///    either. Summing double-counts under legacy (a false UNDER-run, since
    ///    both ports see the same frames); body-only drops the boundary drain
    ///    under per-set (a false OVER-run). One role alone is the same number
    ///    either way and is counted.
    ///
    /// What does NOT reach here is the shape that matters most: a `block`
    /// DATA-trigger edge always shows Drain-role drain-sub records beside
    /// Body-role probed-sub pops, and declining that would decline every
    /// cross-rank block data-trigger edge there is. `graph/node.rs:777-788`
    /// settles it.
    ///
    /// Raised ONLY on a bag whose roles are BELIEVED. On an archived bag the
    /// pre-roles kind rule is kept verbatim and this is unreachable — that arm
    /// has its own imprecision, recorded at `verify_conservation`.
    UnattributableCredit,
    /// A trigger input's HEAD stamps move BACKWARD, so the
    /// alignment map cannot be carried across the discontinuity.
    ///
    /// Within one publisher epoch a head-naming record's stamp is
    /// non-decreasing: the fill, the refill and the promotion each name a frame
    /// at or after the one they replace. A regression is therefore a wire-stamp
    /// EPOCH RESET (a rebooted robot, a restarted worker, a re-attached bridge
    /// — `Scheduler::apply_sync_epoch_reset`), and a reset VOIDS every other
    /// input's held head with NO record at all (`sync_void_head` stages
    /// nothing). Nothing on the wire says which heads went, so the map this
    /// rule carries is no longer the scheduler's and the correct answer is to
    /// stop judging this node.
    ///
    /// It is also the guard that makes the "aligned but did not fire" direction
    /// sound at all: a `DiscardTie` whose refill found an empty, non-decimated
    /// queue leaves a spent LOW stamp in the map, and only per-input
    /// monotonicity keeps the resulting spread above the window.
    SyncHeadStampRegressed,
    /// A Sync node aligns its trigger inputs on `header.stamp` (capture
    /// time), and the read log carries only WIRE stamps, so the sets the
    /// scheduler picked cannot be re-derived from it. Judging such a node on
    /// wire stamps would convict a healthy run.
    CaptureTimeSync,
    /// A `consume = latest` input's drain is [`LatestDrain::Unrecorded`] and
    /// a step popped a frame without firing. Read through one subscriber that
    /// step owed a fire; read through two, its pop can be a frame an earlier
    /// read already took. The step is held to the one-fire bound and the
    /// unread-frame rule, which hold on both drains, and not to the fire only
    /// the unified drain owes.
    LatestDrainUnrecorded,
    /// A `consume = latest` input read through two subscribers counted more
    /// frames than the reads in the pass took, and its topic has no graph
    /// producer, so nothing caps how many of those frames its publishers can
    /// still have been delivering to the node's two queues, nor, before the
    /// node's first fire, how many a read the read log does not hold can have
    /// taken (`TriggerDecl::DataLatest::writers` is `None`). The unread-frame
    /// rule stops for the node; the one-fire bound still holds.
    LatestWritersUncapped,
    /// A `consume = latest` input read through two subscribers counted more
    /// frames since the node's last fire than the reads took and its writers
    /// can explain, and the read log does not name the writer of every one
    /// of those frames. The writers counted are the larger of the graph's
    /// publisher cap and the writers the read log names, and the cap holds
    /// only on a service the graph created: a topic opened on a service that
    /// already existed with more publisher slots accepts publishers from
    /// outside the graph. The read log names a counted frame's writer
    /// through its producer annotations, which a recorder stages on every
    /// edge from trace format 8 on and on a multi-writer edge before that,
    /// and names every frame of a count of more than one from trace format 9,
    /// when the count fits its read stage. From trace format 8 on, a frame
    /// recorded before its read site's first annotation in the pass, as on a
    /// bag that begins mid-run, is named as the writer of the run the pass
    /// began inside, one writer more; below it a single-writer edge names no
    /// writer. A frame the log does not name can be a writer's the count
    /// leaves out, so the step is not convicted. The carry stays until the
    /// node's next fire; after it, a count whose every frame since that fire
    /// is named is judged again and can be a finding.
    LatestWritersUnnamed,
    /// A `consume = latest` node produces a topic a `block` input in its own
    /// rank reads ([`NodeDecl::may_be_held_by`]), and a step owed it a
    /// fire it did not record: a step whose drain popped a frame on one
    /// subscriber, or a step whose counted frames outran the reads and the
    /// frames in delivery on two. The pre-fire check that holds such a node's
    /// fire while the `block` consumer's queue is full leaves no record, so
    /// the rule that owed the fire stops for the node; the one-fire bound
    /// still holds.
    LatestBlockHeld,
    /// A resumed pass holds no fire of a `consume = latest` node and no read
    /// its body made, while the node's trigger drain counted frames that owed
    /// it a fire: read through one subscriber, a step whose drain popped a
    /// frame; otherwise, a step whose counted frames outran the reads and the
    /// frames in delivery. A node a `NodeError::Fatal` return stopped
    /// before the pass's anchor records exactly that: a stopped node never
    /// fires, and the boundary drain keeps counting its trigger input. A
    /// running node the scheduler never fired in the pass records the same.
    /// Raised only where the recording does not state the node's stop: a bag
    /// below `trace_format` 10 whose part for the node carries no stopped
    /// flag, or a checkpoint that holds no complete part for the node (a node
    /// that saves no state, or a skipped or torn part). The
    /// resumed re-execution fires only what the recording fired, so it never
    /// stops the node either (the pass's `PassStops` hold no stop of it). The
    /// rule that owed the fire stops for the node, at the first step it would
    /// convict; the one-fire bound still holds.
    /// A from-start pass re-executes the stopping fire, a resumed pass holding
    /// any fire or body read of the node shows it ran in the pass, and a node
    /// the checkpoint states as stopped or running is judged as a from-start
    /// pass judges it, so none of them stands down.
    LatestUnfiredSinceAnchor,
    /// A resumed pass holds no fire of a FIFO `Data` node and no read its
    /// body made, while its trigger drain popped frames the node did not fire
    /// on: a stopped node never fires, and the boundary drain keeps popping
    /// its trigger inputs. Raised where [`Self::LatestUnfiredSinceAnchor`] is,
    /// for the same reason, at the first step whose pops the in-order input
    /// rule would convict; the rule stops for the node there.
    FifoUnfiredSinceAnchor,
    /// A resumed pass holds no fire of a `Sync` node and no read its body
    /// made, while its trigger inputs held an aligned set: the boundary drain
    /// keeps aligning a stopped node's heads. Raised where
    /// [`Self::LatestUnfiredSinceAnchor`] is, for the same reason, at the
    /// first aligned step the owed-fire rule would convict; that rule stops
    /// for the node. The feasibility and set-supply rules judge only recorded
    /// fires, and such a node has none.
    SyncUnfiredSinceAnchor,
}

impl StandDownReason {
    /// The stable label a stand-down renders under.
    pub fn label(&self) -> &'static str {
        match self {
            Self::BlockGated => "a cross-rank block edge gates its fires",
            Self::NoPhaseAnchor => "the recording carries no fire to anchor its phase on",
            Self::ZeroInterval => "the declared interval is zero",
            Self::TruncatedReadLog => "the read log is truncated on an input it reads",
            Self::DecimatedRead => "a trigger input read was decimated",
            Self::MissingWireStamp => "a served frame's wire stamp could not be joined",
            Self::SuppressibleFire => "a suppressing gate can explain a missing fire",
            Self::QueueExceedsVerifierRoom => {
                "a trigger input's queue holds more heads than the verifier can carry across \
                 a step"
            }
            Self::AmbiguousReadSite => {
                "a trigger input's reads cannot be attributed to one read site"
            }
            Self::ImpossibleReadShape => {
                "the recording carries a read shape no recorder can produce \
                 (corrupt recording — re-record the bag)"
            }
            Self::UnattributableCredit => {
                "the edge's reads cannot be attributed to the subscriber the \
                 block credit mirror is wired to"
            }
            Self::SyncHeadStampRegressed => {
                "a trigger input's head stamps move backward across the run"
            }
            Self::CaptureTimeSync => {
                "the node aligns on header.stamp, and the read log carries wire stamps only"
            }
            Self::LatestDrainUnrecorded => {
                "the bag does not record whether the consume = latest input was read through \
                 one subscriber or two, so a step that popped a frame is not held to a fire"
            }
            Self::LatestWritersUncapped => {
                "the consume = latest input's topic has no graph producer, so how many counted \
                 frames its publishers were still delivering is not bounded"
            }
            Self::LatestWritersUnnamed => {
                "the consume = latest input's counted frames outran what the reads and its \
                 writers explain, and the read log does not name the writer of every frame it \
                 counted, so a publisher beyond the graph's cap cannot be ruled out"
            }
            Self::LatestBlockHeld => {
                "the node produces a topic a block input in its own rank reads, and that edge's \
                 pre-fire check can hold the fire a step owed with no record in the bag"
            }
            Self::LatestUnfiredSinceAnchor => {
                "the resumed pass holds no fire of the node and no read its body made while its \
                 trigger drain counted frames, which a node stopped before the pass's anchor and \
                 a running node the scheduler never fired in the pass both record; the recording \
                 does not state whether the node had stopped at the anchor, which is what would \
                 tell the two apart"
            }
            Self::FifoUnfiredSinceAnchor => {
                "the resumed pass holds no fire of the node and no read its body made while its \
                 trigger drain popped frames, which a node stopped before the pass's anchor and \
                 a running node the scheduler never fired in the pass both record; the recording \
                 does not state whether the node had stopped at the anchor, which is what would \
                 tell the two apart"
            }
            Self::SyncUnfiredSinceAnchor => {
                "the resumed pass holds no fire of the node and no read its body made while its \
                 trigger inputs held an aligned set, which a node stopped before the pass's \
                 anchor and a running node the scheduler never fired in the pass both record; \
                 the recording does not state whether the node had stopped at the anchor, which \
                 is what would tell the two apart"
            }
        }
    }

    /// The STABLE machine token an operator or a CI job keys on.
    ///
    /// A sibling of [`crate::replay_inject::StandDownReason::code`], and for
    /// the same reason: the LABEL is prose that may be reworded, while a
    /// grep-able token must not move. It rides
    /// [`crate::replay_engine::RederivationNote::code`]: a per-node
    /// stand-down does have a token "that belongs to a closed set".
    /// This enum is exactly a closed set, and a CI
    /// job asking "did any bag report `impossible_read_shape` this week?"
    /// would otherwise have to substring-match a sentence.
    pub fn code(&self) -> &'static str {
        match self {
            Self::BlockGated => "block_gated",
            Self::NoPhaseAnchor => "no_phase_anchor",
            Self::ZeroInterval => "zero_interval",
            Self::TruncatedReadLog => "truncated_read_log",
            Self::DecimatedRead => "decimated_read",
            Self::MissingWireStamp => "missing_wire_stamp",
            Self::SuppressibleFire => "suppressible_fire",
            Self::QueueExceedsVerifierRoom => "queue_exceeds_verifier_room",
            Self::AmbiguousReadSite => "ambiguous_read_site",
            Self::ImpossibleReadShape => "impossible_read_shape",
            Self::UnattributableCredit => "unattributable_credit",
            Self::SyncHeadStampRegressed => "sync_head_stamp_regressed",
            Self::CaptureTimeSync => "capture_time_sync",
            Self::LatestDrainUnrecorded => "latest_drain_unrecorded",
            Self::LatestWritersUncapped => "latest_writers_uncapped",
            Self::LatestWritersUnnamed => "latest_writers_unnamed",
            Self::LatestBlockHeld => "latest_block_held",
            Self::LatestUnfiredSinceAnchor => "latest_unfired_since_anchor",
            Self::FifoUnfiredSinceAnchor => "fifo_unfired_since_anchor",
            Self::SyncUnfiredSinceAnchor => "sync_unfired_since_anchor",
        }
    }
}

impl fmt::Display for StandDownReason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.label())
    }
}

// Builds the test-only `EVERY_STAND_DOWN_REASON` and an exhaustive `match`
// from ONE list, so the list is every `StandDownReason` by construction: a new
// variant does not compile until it is listed, and a variant listed twice is
// an unreachable pattern.
macro_rules! every_stand_down_reason {
    ($($reason:ident),+ $(,)?) => {
        /// Every [`StandDownReason`], for the oracles that walk the closed
        /// set: its own token test, and the engine's check that no
        /// conservation cause's token collides with one of these.
        #[cfg(test)]
        pub(crate) const EVERY_STAND_DOWN_REASON: [StandDownReason;
            [$(StandDownReason::$reason),+].len()] = [$(StandDownReason::$reason),+];
        // The `match` with no wildcard arm that makes the list whole.
        #[cfg(test)]
        const _: fn(StandDownReason) = |reason| match reason {
            $(StandDownReason::$reason)|+ => {}
        };
    };
}
every_stand_down_reason!(
    BlockGated,
    NoPhaseAnchor,
    ZeroInterval,
    TruncatedReadLog,
    DecimatedRead,
    MissingWireStamp,
    SuppressibleFire,
    QueueExceedsVerifierRoom,
    AmbiguousReadSite,
    ImpossibleReadShape,
    UnattributableCredit,
    SyncHeadStampRegressed,
    CaptureTimeSync,
    LatestDrainUnrecorded,
    LatestWritersUncapped,
    LatestWritersUnnamed,
    LatestBlockHeld,
    LatestUnfiredSinceAnchor,
    FifoUnfiredSinceAnchor,
    SyncUnfiredSinceAnchor,
);

/// A decider declined to judge, and says so.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StandDown {
    /// The node (for [`Decider::BlockCredit`], the CONSUMING node of the edge).
    pub node_id: String,
    /// Which rule declined.
    pub decider: Decider,
    /// Why.
    pub reason: StandDownReason,
}

impl fmt::Display for StandDown {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "not verified: node '{}' {} — {}",
            self.node_id, self.decider, self.reason
        )
    }
}

/// How one input's `DrainedBatch` records split
/// between the two read SITES, on a bag whose roles are believed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InputReadSites {
    /// The input port.
    pub input: String,
    /// `DrainedBatch` records the wire attributes to the DRAIN site — the ones
    /// every rule in this module counts.
    pub drain_records: u64,
    /// `DrainedBatch` records the wire attributes to the node BODY — the ones
    /// role steering EXCLUDES, and which the pre-roles kind rule would have
    /// counted.
    pub body_records: u64,
    /// Frames the DRAIN-site records above popped.
    ///
    /// The RECORD counts
    /// alone were the wrong scale for the thing the census is evidence about.
    /// `verify_fifo` compares FIRES against a sum of `popped`, so three drain
    /// batches of one frame beside one body batch of a hundred is a stream
    /// whose records read 3-vs-1 "drain-heavy" while the exclusion removed 100
    /// of its 103 pops — the census stayed silent on exactly the shape it
    /// exists to explain. Both scales are carried, and either being body-heavy
    /// emits the note.
    pub drain_popped: u64,
    /// Frames the BODY-site records above popped — the ones role steering
    /// excluded from the pop sums.
    pub body_popped: u64,
}

/// The evidence a finding derived under ROLE
/// STEERING carries about the reads it was derived from.
///
/// Role steering makes the site EXACT, and the price of exactness is that a
/// body-role `DrainedBatch` — an accumulate-all `try_receive` in a node's own
/// tick — does not move the sync stamp map, does not count as a FIFO pop
/// and does not return block credit. That is correct, and it is also a
/// way for a finding to be RIGHT ABOUT THE NUMBERS AND WRONG ABOUT THE CAUSE:
/// on a stream that is mostly body reads, "expected 0 pops, recorded 3 fires"
/// may be describing the EXCLUSION rather than a schedule that diverged.
///
/// So a finding on such a stream carries its own census. It is evidence, never
/// a verdict — the finding stands exactly as it was, and this says what the
/// reader needs in order to interpret it. Emitted ONLY under
/// `RoleTrust::Believed` (there is no split to report otherwise) and ONLY
/// when some relevant input's body records OUTNUMBER its drain records.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadSiteCensus {
    /// The node the finding names.
    pub node_id: String,
    /// Which rule produced the finding this census belongs to.
    pub decider: Decider,
    /// The per-input split, in the order the inputs were declared.
    pub inputs: Vec<InputReadSites>,
}

impl fmt::Display for ReadSiteCensus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "node '{}' {}: this bag's roles are believed, so only DRAIN-site reads \
             fed the finding above — the drained-batch records on its inputs split \
             drain/body as ",
            self.node_id, self.decider
        )?;
        for (i, e) in self.inputs.iter().enumerate() {
            if i > 0 {
                f.write_str(", ")?;
            }
            write!(
                f,
                "{}=records {}/{}, pops {}/{}",
                e.input, e.drain_records, e.body_records, e.drain_popped, e.body_popped
            )?;
        }
        f.write_str(
            " (a body-heavy stream means the finding may describe the role EXCLUSION \
             rather than a diverged schedule — report-only, the finding stands)",
        )
    }
}

/// This Sync node was judged with CARRIED HEADS, because it wires
/// an input that is not `#[input(trigger)]`-marked.
///
/// The weakening, stated plainly: a Sync fire normally consumes one head per
/// trigger input, so the next step starts from the arrivals it recorded. A node
/// with a non-trigger input can collapse its tick's read chain (the
/// pre-first-delivery WAIT), leaving a fired head unread in the subscriber's
/// frozen slot — and the NEXT boundary silently re-offers it, at the same stamp,
/// with no record at either end. So this node's supply and candidate sets keep
/// the previous step's last stamp alive whether or not the fire consumed it.
///
/// It is NOT a [`StandDown`], and the distinction is exact: a stand-down claims
/// "no rule ran", while here every rule ran — just more permissively, in the
/// direction that can only DROP a finding, never invent one. What it costs is
/// the arm-B finding on a genuinely misaligned step whose only feasible tuple
/// uses a carried head, so an operator reading a CLEAN Sync verdict on such a
/// node should know it was judged on the wider evidence.
///
/// Report-only and never a gate — [`RederivationReport::is_clean`] ignores it,
/// exactly as it ignores [`RederivationReport::conservation`]. Emitted at most
/// once per node per report (`verify_sync` runs once per node).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CarriedHeadsNote {
    /// The Sync node judged with carried heads.
    pub node_id: String,
}

impl fmt::Display for CarriedHeadsNote {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "node '{}' sync alignment: judged with carried heads — this node \
             wires non-trigger inputs, so a fired head can be silently \
             re-offered at the next boundary and the alignment evidence is \
             widened to admit it (report-only; it can only DROP a finding, \
             never invent one)",
            self.node_id
        )
    }
}

/// A `consume = latest` input read through two subscribers was judged with
/// one queue excused before the node's first fire in the pass.
///
/// A read the read log does not hold can have taken frames whose copies the
/// trigger drain then counted: a node's `init` can read its inputs, and it
/// runs before a recording arms the read log, and a resumed pass starts after
/// reads its bag does not keep. Such a read took frames from the queue the
/// node reads while their copies sat in the trigger-drain queue, which holds
/// at most the input's declared depth per writer, so before the node's first
/// fire the unread-frame rule allows that many counted frames more
/// ([`UnreadFrames::unlogged`]), and that fire ends the allowance.
///
/// It is NOT a [`StandDown`], for the reason a [`CarriedHeadsNote`] is not:
/// the rule judged the steps the allowance covers, on an allowance that can
/// only drop a finding. A count past the queue is judged as one after a fire
/// is: a finding, unless a stand-down of the same node reported beside the
/// note names why not ([`StandDownReason::LatestWritersUnnamed`] excuses the
/// count; [`StandDownReason::LatestBlockHeld`] and
/// [`StandDownReason::LatestUnfiredSinceAnchor`] stop the rule for the node).
/// A node with no writer cap never gets the note: a count past its reads
/// stands the rule down as [`StandDownReason::LatestWritersUncapped`] before
/// the allowance is reached. Report-only and never a gate: [`RederivationReport::is_clean`] ignores it.
/// Emitted at most once per node and input, at the first count that needs the
/// allowance, and withdrawn when a read-log stand-down (a truncated or
/// decimated read, or a read shape no recorder produces) then stops the rule
/// for the node.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LatestBeforeFirstFireNote {
    /// The `consume = latest` node.
    pub node_id: String,
    /// The trigger input whose count needed the allowance.
    pub input: String,
}

impl fmt::Display for LatestBeforeFirstFireNote {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "node '{}' {}: input '{}' judged with one queue excused before the node's first \
             fire in the pass, since a read the read log does not hold (in the node's init, or \
             before a resumed pass's first retained step) can have taken that many of the \
             frames its trigger drain counted; a count past that queue is judged as one after a \
             fire is, a finding unless a stand-down of this node names why not (report-only; \
             the excuse can only drop a finding, never invent one)",
            self.node_id,
            Decider::LatestFire,
            self.input
        )
    }
}

/// Which rule judged a node with a hold allowed for ([`HoldAllowedForNote`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeldRule {
    /// The `period_ms` schedule.
    Period,
    /// The Sync alignment's owed fire.
    Sync,
}

impl HeldRule {
    /// The stable machine token of a note of this rule, a closed set:
    /// `period_block_held` or `sync_block_held`.
    pub fn code(self) -> &'static str {
        match self {
            Self::Period => "period_block_held",
            Self::Sync => "sync_block_held",
        }
    }
}

/// A `period_ms` or Sync node that a `block` input in its own rank can hold
/// ([`NodeDecl::may_be_held_by`]) was judged with that hold allowed for, at the
/// steps where the bag shows the edge's slot full. The pre-fire check that
/// holds such a node leaves no record, so the Period rule judges such a step
/// on the first fires it owed and moves the deadline to the first owed instant
/// it did not fire, and the Sync rule does not convict an aligned set left
/// unfired there. Every other step, and every fire the node recorded, is
/// judged as before, and a step only the hold excused is still a finding where
/// every slot that held there shows a release with no record before its
/// consumer next reads it ([`FindingCaveat::UnrecordedRelease`]).
///
/// It is NOT a [`StandDown`], for the reason a [`CarriedHeadsNote`] is not:
/// the rule judged the node, on an allowance that can only drop a finding, so
/// a stand-down would tell a reader the node went unjudged. Report-only and
/// never a gate: [`RederivationReport::is_clean`] ignores it. Emitted once per
/// node, at its first held step, and withdrawn when a stand-down then stops
/// the rule for the node.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HoldAllowedForNote {
    /// The held node.
    pub node_id: String,
    /// The rule that judged it with the hold allowed for.
    pub rule: HeldRule,
}

impl fmt::Display for HoldAllowedForNote {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.rule {
            HeldRule::Period => write!(
                f,
                "node '{}' {}: judged with a hold allowed for, since a block input in its own \
                 rank reads a topic the node produces and its pre-fire check can hold the period \
                 fires a step owed with no record in the bag; at a step where the bag shows the \
                 slot full the node is judged on the first fires it owed, unless every slot that \
                 held it there shows a release with no record before its consumer next reads it, \
                 and the rest of its schedule is still judged (report-only; the allowance can \
                 only drop a finding, never invent one)",
                self.node_id,
                Decider::Period
            ),
            HeldRule::Sync => write!(
                f,
                "node '{}' {}: judged with a hold allowed for, since a block input in its own \
                 rank reads a topic the node produces and its pre-fire check can hold an aligned \
                 set's fire with no record in the bag; at a step where the bag shows the slot \
                 full an aligned set left unfired is not convicted, unless every slot that held \
                 it there shows a release with no record before its consumer next reads it, and \
                 every other step and every set the node fired is still judged (report-only; the \
                 allowance can only drop a finding, never invent one)",
                self.node_id,
                Decider::Sync
            ),
        }
    }
}

/// Everything one rank's re-derivation concluded.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct RederivationReport {
    /// Schedule divergences — the GATING half.
    pub findings: Vec<ScheduleFinding>,
    /// Credit-conservation breaches — loud, and NEVER a gate.
    pub conservation: Vec<ConservationFinding>,
    /// Everything this run declined to judge, with its reason.
    pub stand_downs: Vec<StandDown>,
    /// Per-finding read-site evidence. Never a
    /// gate — [`Self::is_clean`] and [`Self::divergence_class`] both ignore
    /// it, exactly as they ignore [`Self::conservation`].
    pub read_site_census: Vec<ReadSiteCensus>,
    /// The Sync nodes judged on WIDENED evidence because they wire
    /// a non-trigger input. Never a gate — see [`CarriedHeadsNote`].
    pub carried_heads: Vec<CarriedHeadsNote>,
    /// The `consume = latest` inputs judged with one queue excused before
    /// their node's first fire. Never a gate, see
    /// [`LatestBeforeFirstFireNote`].
    pub before_first_fire: Vec<LatestBeforeFirstFireNote>,
    /// The `period_ms` and Sync nodes judged with a hold by a `block` input in
    /// their rank allowed for. Never a gate, see [`HoldAllowedForNote`].
    pub holds_allowed_for: Vec<HoldAllowedForNote>,
}

impl RederivationReport {
    /// Whether this rank's SCHEDULE verified clean.
    ///
    /// Conservation findings are deliberately excluded: they are evidence
    /// about the recording's credit accounting, not a claim that the
    /// candidate's fire schedule diverged, and the design states them as
    /// "loud on violation, never a gate". Making this read
    /// `findings.is_empty() && conservation.is_empty()` turns a report-only
    /// assert into a replay verdict, which is what
    /// `a_conservation_breach_is_loud_but_never_gates_the_verdict` pins.
    pub fn is_clean(&self) -> bool {
        self.findings.is_empty()
    }

    /// The class this report contributes to the replay verdict, or `None`.
    ///
    /// One class only: this module mints no vocabulary of its own.
    pub fn divergence_class(&self) -> Option<DivergenceClass> {
        (!self.findings.is_empty()).then_some(DivergenceClass::FireSchedule)
    }
}

// ---------------------------------------------------------------------------
// The mirrored predicates — each names the core location it restates
// ---------------------------------------------------------------------------

/// One step of the Period schedule.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PeriodStep {
    /// How many times the node fires at this step.
    pub fire_count: u32,
    /// The earliest un-fired interval — the first fire's gating instant.
    /// Meaningless when `fire_count == 0`.
    ///
    /// Deliberately NOT "0 when `fire_count == 0`": the shared
    /// `catchup_clamp::period_advance` reports 0 only when nothing was DUE, and
    /// a caller passing `cap = 0` gets a real deadline back beside a zero count
    /// (that is the "carry the deadline past `now`, mint no fires" reading two
    /// scheduler call sites use). A reader must key on `fire_count`, never on
    /// this field being zero.
    pub first_fire_ns: u64,
    /// The node's deadline AFTER this step.
    pub next_fire_ns: u64,
}

/// The Period advance, from the ONE place it is implemented:
/// [`cerulion_core::scheduler::catchup_clamp::period_advance`], which is what
/// the LIVE `Scheduler::decide_node` `Period` arm calls too.
///
/// A MIRROR here — the live arm advancing with a `while` loop while this
/// re-derived the same schedule in O(1) — would be the two-copies
/// class on the one rule whose entire job is to agree with itself. The core
/// owns the O(1) form and this delegates; the hand oracles below and
/// `the_period_mirror_and_the_engine_answer_one_hand_oracle` pin the SHARED
/// function, and `catchup_clamp`'s own arms pin it against a transliteration of
/// the `while` loop.
///
/// [`PeriodStep`] is kept as this module's own shape (its sibling predicates
/// return module-local types and its callers read it) and is a field-for-field
/// projection of the core's `PeriodAdvance`.
pub fn period_step(next_fire_ns: u64, now_ns: u64, interval_ns: u64, cap: u32) -> PeriodStep {
    let adv = cerulion_core::scheduler::catchup_clamp::period_advance(
        next_fire_ns,
        now_ns,
        interval_ns,
        cap,
    );
    PeriodStep {
        fire_count: adv.fire_count,
        first_fire_ns: adv.first_fire_ns,
        next_fire_ns: adv.next_fire_ns,
    }
}

/// The `throttle_ms` DEFER predicate, from the ONE place it is implemented:
/// [`cerulion_core::graph::runtime::throttle_defers`], which the live pre-fire
/// closure also calls.
///
/// A MIRROR of a closure captured into the scheduler at build
/// time would be uncallable, so nothing would compile against both and the two would be free to
/// drift (the duplicated-rule class). `<`, not `<=`: a node whose gap EQUALS the
/// throttle is allowed to fire, and
/// `the_throttle_mirror_and_the_engine_answer_one_hand_oracle` pins both sides
/// of the SHARED function.
pub fn throttle_defers(prior_fires: u64, now_ns: u64, last_fire_ns: u64, throttle_ns: u64) -> bool {
    cerulion_core::graph::runtime::throttle_defers(prior_fires, now_ns, last_fire_ns, throttle_ns)
}

/// The Sync FIRE predicate, delegated to [`cerulion_core::scheduler::sync_aligned`]
/// so the verifier's window rule is ONE function. The LIVE matcher
/// (`cerulion_core::scheduler::sync_match::next_sync_step`) does not call it —
/// it MIRRORS the same inclusive `<=` on its own descent — and the two are
/// pinned against each other by `the_window_boundary_is_inclusive_exactly_as_check_sync_was`
/// (core) and `the_sync_window_boundary_is_inclusive_on_both_sides` (here).
/// (There is no `Scheduler::check_sync`.)
///
/// A MIRROR of a private associated function would have nothing compiled
/// against both, so the two would be free to drift on exactly the rule
/// whose job is to agree (the duplicated-rule class). The rule lives at module scope in
/// the core and this delegates; the oracles below pin the SHARED function.
///
/// Two rules, in the core's own order:
///
/// 1. every declared trigger input must have a stamp (the core additionally
///    short-circuits on `timestamps.len() < inputs.len()` BEFORE calling the
///    shared rule, which cannot change the answer for a node whose input names
///    are unique — it is a fast path, not a rule);
/// 2. bounded sync only: `max(stamps) - min(stamps) <= window` — **inclusive**.
///
/// **The spread is over the WIRE STAMPS, never the consumer's clock.** A stamp
/// is the PRODUCING rank's gating clock at loan time; the consumer's clock only
/// decides WHEN the check runs. Computing the spread against the
/// consumer's `now` is the clock-domain error and would make a
/// perfectly aligned pair read as misaligned by the distance between the two
/// domains — which is what
/// `two_producer_clocks_align_on_their_own_stamps_not_the_consumers` pins.
pub fn sync_aligned(
    stamps: &BTreeMap<String, u64>,
    trigger_inputs: &[String],
    window_ns: Option<u64>,
) -> bool {
    // The RULE is `cerulion_core::scheduler::sync_aligned` — see this
    // function's doc for how the live matcher relates to it. What stays here is
    // the container adaptation: this module holds a `BTreeMap` rebuilt from a
    // bag, so the shared rule takes a LOOKUP and pays no conversion.
    cerulion_core::scheduler::sync_aligned(
        |name| stamps.get(name).copied(),
        trigger_inputs,
        window_ns,
    )
}

/// Does SOME choice of one candidate per trigger input fit inside
/// `window_ns`?
///
/// The FEASIBILITY question `verify_sync`'s arm B asks, rather than a
/// last-wins fold. Under per-set Sync a step
/// can carry SEVERAL head-naming records per input — `tick_sync_burst` runs
/// `fire → align(Refill)` in a loop — and the LAST of them describes the set
/// that was NOT fired (the refill that came up `Incomplete`). Judging the step
/// on that tuple reports a divergence on a healthy recording; judging it on
/// whether ANY tuple was legal cannot.
///
/// Strictly MORE permissive than the fold it replaces, because the fold's value
/// is always among the candidates — so it introduces no findings of its own.
///
/// # The sweep
///
/// Every candidate is tried as the MINIMUM of the tuple. For a fixed minimum
/// `lo`, the spread-minimising choice on every input is its SMALLEST candidate
/// `>= lo`, so one pass over the inputs decides that `lo`. The true minimum of
/// any feasible tuple is itself a candidate, so trying each in turn is complete.
///
/// The `<=` comparison is NOT re-implemented: the chosen tuple is handed to
/// [`sync_aligned`], hence to `cerulion_core::scheduler::sync_aligned`, so the
/// VERIFIER's inclusivity is one function. The LIVE matcher
/// (`sync_match::next_sync_step`) mirrors that `<=` rather than calling it, and
/// is pinned against it by `the_window_boundary_is_inclusive_exactly_as_check_sync_was`
/// (core) — `the_sync_window_boundary_is_inclusive_on_both_sides` drives this
/// side's both halves.
///
/// `None` window (`unbounded_sync`) is PRESENCE alone — the same early return
/// the core's rule takes — and so is a node declaring no trigger inputs at all
/// (defensive; the scheduler refuses such a node at `add_node`).
fn in_window_transversal(
    candidates: &BTreeMap<String, Vec<u64>>,
    trigger_inputs: &[String],
    window_ns: Option<u64>,
) -> bool {
    // Rule 1, the core's own: every declared trigger input must have a stamp.
    for input in trigger_inputs {
        match candidates.get(input) {
            Some(v) if !v.is_empty() => {}
            _ => return false,
        }
    }
    // Unbounded sync (and the no-trigger-input degenerate case): presence is
    // the whole condition, exactly as `cerulion_core::scheduler::sync_aligned`
    // has it.
    if window_ns.is_none() || trigger_inputs.is_empty() {
        return true;
    }

    let mut floors: Vec<u64> = trigger_inputs
        .iter()
        .filter_map(|i| candidates.get(i))
        .flatten()
        .copied()
        .collect();
    floors.sort_unstable();
    floors.dedup();

    let mut chosen: BTreeMap<String, u64> = BTreeMap::new();
    for lo in floors {
        chosen.clear();
        let mut complete = true;
        for input in trigger_inputs {
            let Some(v) = candidates.get(input) else {
                complete = false;
                break;
            };
            match v.iter().copied().filter(|s| *s >= lo).min() {
                Some(s) => {
                    chosen.insert(input.clone(), s);
                }
                None => {
                    complete = false;
                    break;
                }
            }
        }
        if complete && sync_aligned(&chosen, trigger_inputs, window_ns) {
            return true;
        }
    }
    false
}

/// The credit-conservation assert for ONE block edge.
///
/// Conservation holds iff SOME legal interleave of the recorded publishes and
/// drains keeps the edge inside its ceiling. Only the TOTALS decide it, and the
/// argument is short:
///
/// * `drained > published` is impossible outright — a drain consumes a frame,
///   so no ordering produces more drains than publishes;
/// * `published - drained > depth` is impossible because at the END every
///   publish has happened, so the final outstanding count is forced;
/// * otherwise a greedy interleave works — publish while `outstanding < depth`,
///   drain when a frame is available. It cannot stall: reaching `outstanding ==
///   depth` with no drains left means `published == drained + depth`, and
///   `published_total - drained_total <= depth` leaves nothing to publish.
pub fn conservation_breach(published: u64, drained: u64, depth: u32) -> Option<ConservationBreach> {
    if drained > published {
        return Some(ConservationBreach::UnderRun);
    }
    let outstanding = published - drained;
    (outstanding > u64::from(depth)).then_some(ConservationBreach::OverRun { outstanding })
}

// ---------------------------------------------------------------------------
// The engine
// ---------------------------------------------------------------------------

/// Re-derive every rank-local decider over ONE rank's recording and compare it
/// positionally against the recorded fire stream.
///
/// Deterministic: nodes are walked in declaration order and steps in recorded
/// order, so the report is a pure function of its inputs.
///
/// At most ONE finding per (node, decider): after a divergence the re-derived
/// state no longer describes the run, so every later step would mismatch too
/// and the flood would bury the first cause. The first mismatch is reported and
/// that decider stops for that node.
///
/// [`RoleTrust`] says whether this bag's kind-6 records carry
/// TRUSTWORTHY read-site roles (`trace_format >=
/// replay_engine::ROLE_STAMPED_MIN_TRACE_FORMAT`). [`RoleTrust::Declined`] —
/// every archived bag — keeps every rule below on its pre-roles arm, byte for
/// byte. It is a PARAMETER rather than something derived from the records
/// because a reader that keyed on the bits alone would behave identically on
/// today's corpus and would silently start believing whatever a future writer
/// put there.
///
/// `restore` is what a RESUMED pass put into its scheduler before its first
/// judged step ([`PassRestore`]). A `coordination: free_run` bag with ONE
/// worker rank resumes and is judged here, and `Scheduler::restore_sync_input_timestamps`
/// mints UNBACKED heads (a stamp with no kind-6 record), which would make the
/// Sync rule fold a map missing their members: so the restored Sync heads seed
/// the Sync rule's maps, and a from-start pass hands [`PassRestore::none`].
/// On a resumed pass the restore also names the nodes whose stop the
/// checkpoint states, and a node outside them that never runs in the pass
/// ([`unfired_since_anchor`]) stands each rule that owes it a fire down by
/// name instead of being convicted.
pub(crate) fn verify(
    nodes: &[NodeDecl],
    steps: &[RecordedStep],
    block_edges: &[BlockEdgeObservation],
    trust: RoleTrust,
    restore: &PassRestore,
    stops: &PassStops,
) -> RederivationReport {
    let mut report = RederivationReport::default();

    for node in nodes {
        let block_gated = node.held_across_ranks;

        // The RECORDING is
        // judged BEFORE any rule is, over ALL of this node's reads.
        //
        // `unproducible_read_shape` is a claim about the recorder, not about
        // Sync or FIFO; asked only where those two rules
        // happen to look, it would go unasked for a `Period` node, an
        // `Unmodelled` node, a block-gated `Data` node (`verify_fifo` returns
        // before its read loop) and, on every node, for every NON-trigger
        // input, since both loops filter on `trigger_inputs`. A bag can carry a
        // corrupt read shape on any of those and nothing would say so.
        //
        // A node whose stream carries one is stood down WHOLE and its trigger
        // rule is not run: every read-driven rule below would be arithmetic
        // over records the recorder cannot have written. `Decider::ReadLog`
        // rather than a real rule, because no rule looked — see its doc.
        // Exactly ONE stand-down per node, so the caller's per-note `warn!`
        // stays bounded however many corrupt records the stream holds.
        //
        // The two in-rule asks (`sync_read_sites_verdict`, `verify_fifo`) are
        // KEPT as belt: this sweep strictly subsumes them for every call that
        // arrives through `verify`, but each is also the local invariant of a
        // helper its own oracle tests drive directly, and a rule that computes
        // over a corrupt stream when called on its own is a worse default than
        // one redundant branch.
        if node_carries_unproducible_read(&node.node_id, steps, trust) {
            report.stand_downs.push(StandDown {
                node_id: node.node_id.clone(),
                decider: Decider::ReadLog,
                reason: StandDownReason::ImpossibleReadShape,
            });
        } else {
            // Asked once per node, over the whole pass: every rule below
            // judges a node of a from-start pass, a node whose stop the
            // checkpoint states, and a node the resumed pass shows ran.
            let owed_fire = unfired_since_anchor(restore, &node.node_id, steps, trust);
            match &node.trigger {
                TriggerDecl::Period {
                    interval_ns,
                    max_catchup,
                    arm_onset,
                } => {
                    verify_period(
                        node,
                        steps,
                        *interval_ns,
                        *max_catchup,
                        *arm_onset,
                        block_gated,
                        trust,
                        PreFireDeferral::new(node, restore.resumed, stops),
                        stops.stop_point(&node.node_id),
                        &mut report,
                    );
                }
                TriggerDecl::Sync {
                    window_ns,
                    trigger_inputs,
                } => {
                    verify_sync(
                        node,
                        steps,
                        *window_ns,
                        trigger_inputs,
                        block_gated,
                        trust,
                        restore.sync_heads_for(&node.node_id),
                        PreFireDeferral::new(node, restore.resumed, stops),
                        stops.stop_point(&node.node_id),
                        owed_fire,
                        &mut report,
                    );
                }
                TriggerDecl::Data {
                    trigger_inputs,
                    drain,
                } => {
                    verify_fifo(
                        node,
                        steps,
                        trigger_inputs,
                        *drain,
                        block_gated,
                        trust,
                        FifoCarry::new(node, *drain, restore.resumed, stops),
                        stops.stop_point(&node.node_id),
                        owed_fire,
                        &mut report,
                    );
                }
                TriggerDecl::DataLatest { trigger_inputs, .. } => {
                    verify_latest(
                        node,
                        steps,
                        trigger_inputs,
                        block_gated,
                        trust,
                        owed_fire,
                        stops.stop_point(&node.node_id),
                        &mut report,
                    );
                }
                // Judged on wire stamps, a node aligned on capture stamps
                // would be convicted on a healthy run: decline, loudly.
                TriggerDecl::SyncOnCaptureTime { .. } => {
                    report.stand_downs.push(StandDown {
                        node_id: node.node_id.clone(),
                        decider: Decider::Sync,
                        reason: StandDownReason::CaptureTimeSync,
                    });
                }
                TriggerDecl::Unmodelled => {}
            }
        }

        // The throttle gate is judged for EVERY policy, block edge or not. It
        // is one-directional (below), and block can only SUPPRESS a fire, so a
        // recorded fire the throttle forbids is a divergence whether or not the
        // node also carries credit.
        if let Some(throttle_ns) = node.throttle_ns {
            verify_throttle(node, steps, throttle_ns, &mut report);
        }
    }

    verify_conservation(nodes, steps, block_edges, trust, &mut report);
    census_read_sites(nodes, steps, trust, &mut report);
    report
}

/// Attach a [`ReadSiteCensus`] to every
/// finding that role steering could have MISATTRIBUTED.
///
/// Runs LAST, over the report the deciders just produced, so it is a pure
/// annotation pass and cannot change a verdict. TWO finding classes qualify,
/// and they are exactly the two whose arithmetic role steering still changes:
/// the Sync alignment map and the FIFO pop count.
///
/// # Why `Decider::BlockCredit` is NOT one of them any more
///
/// Filtering it to [`ConservationBreach::UnderRun`] on the ground
/// that "excluding drains can manufacture an under-run" gets the direction
/// INVERTED: excluding reads can only
/// LOWER `drained`, which makes `drained > published` (the under-run)
/// strictly HARDER and `published - drained > depth` (the over-run) strictly
/// EASIER — so the one class the census could reach would be the one it filtered
/// OUT, and the class it could actually mis-diagnose would carry no note.
///
/// The filter is not merely flipped, because [`verify_conservation`] does not
/// EXCLUDE anything by role: on a believed bag it sums every pop-bearing
/// record whatever its role, and where the roles cannot be attributed to a
/// subscriber port it declines outright
/// ([`StandDownReason::UnattributableCredit`]) rather than computing a number
/// off a subset. A conservation FINDING on a believed bag is therefore never
/// derived under a role exclusion, and an arm annotating one would have nothing
/// to say. Pinned by an oracle asserting a believed-bag conservation finding
/// carries NO census, so re-adding an arm fails a test rather than passing
/// silently.
///
/// # One note per finding is already one note per node
///
/// There is no dedup and none is needed: [`verify`] emits at most one finding
/// per `(node, decider)` and a node declares exactly one trigger, so at most
/// one of its findings can ever be census-qualifying. Per-finding emission is
/// what makes that bound structural instead of a rule this pass would have to
/// re-state.
fn census_read_sites(
    nodes: &[NodeDecl],
    steps: &[RecordedStep],
    trust: RoleTrust,
    report: &mut RederivationReport,
) {
    if !trust.believed() {
        // Nothing was excluded, so there is no split to report.
        return;
    }
    let mut pending: Vec<(String, Decider, Vec<String>)> = Vec::new();
    for f in &report.findings {
        if !matches!(
            f.decider,
            Decider::Sync | Decider::FifoPop | Decider::LatestFire
        ) {
            continue;
        }
        let Some(node) = nodes.iter().find(|n| n.node_id == f.node_id) else {
            continue;
        };
        let inputs = match &node.trigger {
            TriggerDecl::Sync { trigger_inputs, .. }
            | TriggerDecl::SyncOnCaptureTime { trigger_inputs }
            | TriggerDecl::Data { trigger_inputs, .. }
            | TriggerDecl::DataLatest { trigger_inputs, .. } => trigger_inputs.clone(),
            _ => continue,
        };
        pending.push((f.node_id.clone(), f.decider, inputs));
    }
    for (node_id, decider, inputs) in pending {
        let mut split = Vec::new();
        let mut body_heavy = false;
        for input in &inputs {
            let (mut drain_records, mut body_records) = (0u64, 0u64);
            let (mut drain_popped, mut body_popped) = (0u64, 0u64);
            for read in steps
                .iter()
                .flat_map(|s| s.reads.iter())
                .filter(|r| r.node_id == node_id && &r.input == input)
                .filter(|r| r.kind == ReadOutcomeKind::DrainedBatch)
            {
                match read.role {
                    // The format-5 peek/head mark: a `Peek` counts with `Drain`,
                    // because this census reports what role steering EXCLUDED
                    // from the pop-summing rules — and a peek is excluded from
                    // none of them ([`is_drain_site_read`] admits it). Its
                    // exclusion is from the sync HEAD fold alone, which is a
                    // different question and one a body-heavy split cannot
                    // describe.
                    ReadSiteRole::Drain | ReadSiteRole::Peek => {
                        drain_records += 1;
                        drain_popped = drain_popped.saturating_add(u64::from(read.popped));
                    }
                    ReadSiteRole::Body => {
                        body_records += 1;
                        body_popped = body_popped.saturating_add(u64::from(read.popped));
                    }
                    // A fallback record took the KIND arm and WAS counted, so
                    // it is neither excluded nor evidence of exclusion.
                    ReadSiteRole::Unstamped => {}
                }
            }
            // EITHER scale being body-heavy emits the note. The rules
            // this annotates sum `popped`, so the pop scale is the one that
            // matches their arithmetic; the record scale is kept because a
            // many-small-batches stream is body-heavy in a way the pop sum can
            // hide when the batches are of equal size.
            body_heavy |= body_records > drain_records || body_popped > drain_popped;
            split.push(InputReadSites {
                input: input.clone(),
                drain_records,
                body_records,
                drain_popped,
                body_popped,
            });
        }
        if body_heavy {
            report.read_site_census.push(ReadSiteCensus {
                node_id,
                decider,
                inputs: split,
            });
        }
    }
}

/// The fires of one node within one step, as a [`StepFires`].
fn recorded_fires(step: &RecordedStep, node_id: &str, with_instants: bool) -> StepFires {
    let mut count = 0u32;
    let mut instants = Vec::new();
    for fire in &step.fires {
        if fire.node_id == node_id {
            count = count.saturating_add(1);
            if with_instants {
                instants.push(fire.fire_time_ns);
            }
        }
    }
    // Through the constructors, so the empty-or-`count`-long invariant holds by
    // construction on BOTH arms rather than by this loop happening to agree.
    if with_instants {
        StepFires::at(instants)
    } else {
        StepFires::count(count)
    }
}

// Ten inputs, each a distinct fact about ONE node's Period rule: the
// declaration's three fields, the block gate, the read-site trust and the
// hold bound's walk from the pass's start, and where the node was stopped.
// Bundling them would only rename the list.
#[allow(clippy::too_many_arguments)]
fn verify_period(
    node: &NodeDecl,
    steps: &[RecordedStep],
    interval_ns: u64,
    max_catchup: Option<u32>,
    arm_onset: Option<cerulion_core::scheduler::catchup_clamp::ArmOnset>,
    block_gated: bool,
    trust: RoleTrust,
    mut deferral: PreFireDeferral,
    stop: Option<StopPoint>,
    report: &mut RederivationReport,
) {
    if block_gated {
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::Period,
            reason: StandDownReason::BlockGated,
        });
        return;
    }
    if interval_ns == 0 {
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::Period,
            reason: StandDownReason::ZeroInterval,
        });
        return;
    }

    // A node the checkpoint states as stopped owes no fire at any judged
    // step (every step of a resumed slice comes after the checkpoint), so it
    // needs no phase anchor: its first recorded fire is a finding.
    if let Some(StopPoint::AtAnchor { .. }) = stop {
        for step in steps {
            if recorded_fire_after_stop(node, step, Decider::Period, true, report) {
                return;
            }
        }
        return;
    }

    // Phase anchor: the FIRST recorded fire. A Period node's `first_fire_ns`
    // IS the pre-advance deadline the live arm read, so the anchor is exact
    // rather than a guess — and it is the one value no amount of clock
    // arithmetic can recover, which is why the first fire itself is not
    // verified. Everything after it is predicted.
    let Some(anchor_idx) = steps
        .iter()
        .position(|s| s.fires.iter().any(|f| f.node_id == node.node_id))
    else {
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::Period,
            reason: StandDownReason::NoPhaseAnchor,
        });
        return;
    };

    let mut next_fire_ns = steps[anchor_idx]
        .fires
        .iter()
        .find(|f| f.node_id == node.node_id)
        .map(|f| f.fire_time_ns)
        .expect("the anchor step contains a fire of this node (position() found one)");

    // The first step a hold shortened notes the node, once.
    let mut held_noted = false;
    // The steps only a hold shortened, each until a consumer's read confirms
    // it or a release with no record voids it ([`PendingExcuse`]), with what
    // each re-derived and recorded.
    let mut excuses: Vec<PendingExcuse> = Vec::new();
    let mut excused: Vec<(u64, StepFires, StepFires)> = Vec::new();
    // Whether the bag shows a `block` slot full at a step, counted over every
    // step of the pass, the ones before the anchor included.
    for (at, step) in steps[..anchor_idx].iter().enumerate() {
        deferral.step(
            step.step,
            step.clock_ns,
            next_clock_ns(steps, at),
            &step_fire_instants(step),
            &step.reads,
            trust,
        );
    }
    for (at, step) in steps.iter().enumerate().skip(anchor_idx) {
        let StepDeferral { hold_possible, .. } = deferral.step(
            step.step,
            step.clock_ns,
            next_clock_ns(steps, at),
            &step_fire_instants(step),
            &step.reads,
            trust,
        );
        // After the step that stopped the node, it fires no more: the
        // expectation is NO fire, whatever the clock says, and a recorded
        // fire there is a finding.
        if stop.is_some_and(|s| s.is_after(step.step)) {
            if recorded_fire_after_stop(node, step, Decider::Period, true, report) {
                return;
            }
            continue;
        }
        // The clamp the live scheduler ran under at THIS step: the
        // armed plane's cap from its onset step on, the declared cap always.
        let cap = effective_max_catchup(
            max_catchup,
            arm_onset.and_then(|onset| derive_catchup_cap_override(onset, step.step)),
        );
        let derived = period_step(next_fire_ns, step.clock_ns, interval_ns, cap);
        // Gated on the CAP alone, never on `fire_count > 0`: a step where the
        // re-derivation expects NO fire is exactly the step a spurious recorded
        // fire lands on, and dropping instants there would report
        // `1 fire(s)` with no instant — the diagnostic an operator needs most,
        // withheld at the one moment it exists for.
        let render_instants = derived.fire_count <= PERIOD_BURST_RENDER_CAP;
        let expected = if render_instants {
            StepFires::at(
                (0..derived.fire_count)
                    .map(|k| {
                        derived
                            .first_fire_ns
                            .saturating_add(u64::from(k).saturating_mul(interval_ns))
                    })
                    .collect(),
            )
        } else {
            StepFires::count(derived.fire_count)
        };
        let recorded = recorded_fires(step, &node.node_id, render_instants);
        let stop_burst = stop.and_then(|s| s.burst_at(step.step));
        // A step at which the bag shows the slot full that fired fewer fires
        // than it owed, none or the first of them at their instants, is the
        // hold, and the node's next deadline is the first owed instant it did
        // not fire: the decide gate defers before the advance, so the deadline
        // stays, and a catch-up burst the check stops leaves it at the first
        // owed instant it did not fire.
        let held_fires = (stop_burst.is_none() && hold_possible)
            .then(|| recorded_fires(step, &node.node_id, true))
            .filter(|at| is_block_held_period_burst(&derived, interval_ns, at.instants()));
        // The stopping step's burst ends at the stopping fire.
        let agrees = match stop_burst {
            Some(fires) => is_stop_step_burst(&expected, &recorded, fires),
            None => held_fires.is_some() || expected == recorded,
        };
        // A held step waits on the slots that held there, as a FIFO node's
        // does: a step at which every one of them shows a release with no
        // record before its consumer next reads it voids the step's excuse,
        // and the held step is the finding.
        if held_fires.is_some() {
            excuses.push(PendingExcuse::held(
                step.step,
                derived.fire_count,
                deferral.slot_steps(),
            ));
            excused.push((step.step, expected.clone(), recorded.clone()));
        }
        if let Some(void) = PendingExcuse::settle(&mut excuses, deferral.slot_steps(), step.step) {
            let (expected, recorded) = excused
                .iter()
                .find(|(at, ..)| *at == void.step)
                .map(|(_, expected, recorded)| (expected.clone(), recorded.clone()))
                .expect("a voided excuse is a held step this rule kept");
            report.findings.push(ScheduleFinding {
                node_id: node.node_id.clone(),
                step: void.step,
                decider: Decider::Period,
                expected,
                recorded,
                unread: None,
                caveat: Some(FindingCaveat::UnrecordedRelease {
                    release_step: void.release_step,
                }),
            });
            return;
        }
        excused.retain(|(at, ..)| excuses.iter().any(|e| e.step == *at));

        if !agrees {
            report.findings.push(ScheduleFinding {
                node_id: node.node_id.clone(),
                step: step.step,
                decider: Decider::Period,
                expected,
                recorded,
                unread: None,
                caveat: None,
            });
            return;
        }
        next_fire_ns = match held_fires {
            Some(at) => {
                if !held_noted {
                    report.holds_allowed_for.push(HoldAllowedForNote {
                        node_id: node.node_id.clone(),
                        rule: HeldRule::Period,
                    });
                    held_noted = true;
                }
                derived
                    .first_fire_ns
                    .saturating_add(u64::from(at.fire_count()).saturating_mul(interval_ns))
            }
            None => derived.next_fire_ns,
        };
    }
}

fn verify_throttle(
    node: &NodeDecl,
    steps: &[RecordedStep],
    throttle_ns: u64,
    report: &mut RederivationReport,
) {
    // ONE-DIRECTIONAL, and the direction is forced: the gate says when a fire
    // is FORBIDDEN, never when one is required. `throttle_ms` is mutually
    // exclusive with `period_ms` (rejected at compile time), so a throttled
    // node is data/sync/external-triggered and whether it WANTED to fire at a
    // quiet step is not re-derivable from the clock. A recorded fire the gate
    // forbids is therefore the whole of what this rule can catch — and it is
    // the half that matters, because it is what a changed `throttle_ms`
    // declaration produces.
    let mut prior_fires = 0u64;
    let mut last_fire_ns = 0u64;

    for step in steps {
        for fire in step.fires.iter().filter(|f| f.node_id == node.node_id) {
            if throttle_defers(prior_fires, step.clock_ns, last_fire_ns, throttle_ns) {
                report.findings.push(ScheduleFinding {
                    node_id: node.node_id.clone(),
                    step: step.step,
                    decider: Decider::Throttle,
                    expected: StepFires::none(),
                    recorded: StepFires::at(vec![fire.fire_time_ns]),
                    unread: None,
                    caveat: None,
                });
                return;
            }
            prior_fires = prior_fires.saturating_add(1);
            last_fire_ns = fire.fire_time_ns;
        }
    }
}

/// Does a node's trigger-input record stream carry reads
/// whose SITE was INFERRED and whose inference has collapsed — or, on a bag
/// whose roles are believed, a `(kind, role)` pair no mint site can produce?
///
/// # The AMBIGUITY half — INFERRED sites only
///
/// Where the site is inferred FROM THE KIND, `DrainedBatch` is not exclusively
/// a drain-site kind. It is what `drain_samples` stages, which the sync drain
/// reaches through `try_receive_timestamps`, and which a node BODY reaches
/// through `AnySubscriber::try_receive` (`pub`, reached from
/// `NodeContext::subscriber`; the accumulate-all pattern). Under Sync those are
/// two SUBSCRIBERS with two cursors on one topic, so their stamps differ — and
/// only the drain's ever reached `sync_input_timestamps`.
///
/// There is no record-level discriminator on such a bag, so this does not guess
/// which record belongs to which site. It reports the collision: **two or more
/// KIND-INFERRED drain-site `DrainedBatch` records for one `(node, input)` in
/// one step**. Detecting it ONCE stands the node down for the WHOLE run rather
/// than for that step — a body that reads an input this way does so on every
/// fire, so the signature is evidence about the node's CODE, not about one step.
///
/// The collision needs a KIND-INFERRED record IN IT.
/// "Kind-inferred" covers an UNSTAMPED bag
/// (`trace_format` <= 4) entirely, and on a STAMPED bag it covers exactly the
/// records whose role decoded to [`ReadSiteRole::Unstamped`] — which, since the
/// format-5 role definition filled the two-bit field, means a literal `0`. Those take
/// the pre-roles KIND arm at every consumer ([`is_drain_site_read`]), so their
/// collisions are exactly as unrecoverable as an archived bag's.
///
/// On a format-5 bag a `0` is unproducible by this recorder: every mint site
/// passes a role as a compile-time constant and `Unstamped` is not one a writer
/// may elect, so it can only arrive from a hand-edited bag or a foreign writer.
/// It is still READ rather than convicted — a corruption claim is reserved for a
/// shape whose site the wire NAMED (see [`unproducible_read_shape`]), and an
/// unnamed site is exactly the pre-roles condition this arm already handles.
///
/// A fold of records whose
/// roles are ALL believed is not a collision at all — every one of them was
/// named by the wire.
///
/// RESIDUAL, on kind-inferred reads only: a firing step in which the
/// drain was SILENT and only the body recorded yields exactly one
/// `DrainedBatch` and is indistinguishable, so it still mis-stamps. It is
/// narrow — a Sync fire is normally the drain's own doing — but it is real.
/// **Role stamping CLOSES it for BELIEVED roles**: such a step contributes no
/// DRAIN-role record at all, so the fold is exactly the scheduler's
/// alignment map.
///
/// # The CORRUPTION half — and the premise it must not rest on
///
/// Returning [`ReadSiteVerdict::Corrupt`] for **two or more
/// DRAIN-role `DrainedBatch` records in one step** would rest on the premise that *the
/// sync drain runs exactly once per step per trigger input*. That premise is
/// FALSE under PER-SET Sync, which is the DEFAULT: one healthy
/// `align()` mints a `FillBoundary` drain (`drain_for_trigger`), PLUS a
/// `sync_peek_next_stamp` pop, PLUS up to `DATA_PENDING_CARRY_CLAMP`
/// `sync_discard_head` pops — every one of them a scheduler-site record on
/// the same `(node, input)` in the same step, because the per-set matcher IS
/// the scheduler reading on the node's behalf. Such a detector would brand
/// HEALTHY per-set Sync recordings "corrupt — re-record the bag", routinely.
/// So there is NO such detector: a count of scheduler-site records in
/// one step is evidence about the MATCHER, not about the recorder, and with
/// the format-5 role definition the wire distinguishes the records a descent mints
/// ([`ReadSiteRole::Peek`]) from the ones that name the head, so the fold is
/// exact for ANY drain count and there is nothing to decline.
///
/// What survives is a claim the mint-site table really supports —
/// [`unproducible_read_shape`], per RECORD rather than per step. See its doc
/// for the evidence.
///
/// # ONE site rule
///
/// What counts as a drain-site read is [`is_drain_site_read`] and nothing else —
/// the same predicate `verify_fifo` and `verify_conservation` steer on, and the
/// one `verify_sync`'s narrower [`is_sync_head_record`] is DEFINED in terms of.
/// A SECOND spelling here would leave the detector blind to a role
/// it did not enumerate: a bare `role == Drain` filter counts zero of those
/// records while the shared predicate feeds every one of them into the sync fold,
/// so neither stand-down can fire and the collision goes silent.
///
/// Across a run, a proven corruption anywhere outranks an ambiguity elsewhere —
/// `Corrupt` is evidence about the RECORDING, and finding it later does not
/// make it less true.
fn sync_read_sites_verdict(
    node_id: &str,
    steps: &[RecordedStep],
    trigger_inputs: &[String],
    trust: RoleTrust,
) -> ReadSiteVerdict {
    let mut ambiguous = false;
    for step in steps {
        for input in trigger_inputs {
            let mut drain_site_reads = 0usize;
            let mut any_inferred = false;
            for read in step
                .reads
                .iter()
                .filter(|r| r.node_id == node_id && &r.input == input)
            {
                if unproducible_read_shape(read, trust) {
                    return ReadSiteVerdict::Corrupt;
                }
                if is_drain_site_read(read, trust) {
                    drain_site_reads += 1;
                    any_inferred |= !believed_role(read, trust);
                }
            }
            // A collision needs BOTH: more than one record in the fold, AND at
            // least one whose site nothing on the wire named. All-BELIEVED
            // drain roles are per-set Sync working exactly as designed (a
            // boundary drain plus the matcher's descent pops), so counting
            // those would convict a healthy bag. One INFERRED record beside a
            // believed one is still a collision — the believed one is
            // certainly the drain, the other is folded in and could be
            // anything — which is the "MIXED sets take the weaker
            // reading" rule.
            if drain_site_reads > 1 && any_inferred {
                ambiguous = true;
            }
        }
    }
    if ambiguous {
        ReadSiteVerdict::Ambiguous
    } else {
        ReadSiteVerdict::Attributable
    }
}

/// What [`sync_read_sites_verdict`] concluded about one node's trigger record
/// stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ReadSiteVerdict {
    /// Every read is attributable to one site — judge normally.
    Attributable,
    /// Kind-INFERRED sites collide: an unstamped bag (`trace_format` <= 4), or a
    /// stamped one whose colliding records carry an unwritten (`0`) role.
    Ambiguous,
    /// A believed record pairs a role with a kind that site cannot mint.
    Corrupt,
}

impl ReadSiteVerdict {
    /// The stand-down this verdict raises, or `None` when there is none.
    fn stand_down(self) -> Option<StandDownReason> {
        match self {
            Self::Attributable => None,
            Self::Ambiguous => Some(StandDownReason::AmbiguousReadSite),
            Self::Corrupt => Some(StandDownReason::ImpossibleReadShape),
        }
    }
}

/// Does this record's ROLE name a real site AND is this bag's format allowed to
/// say so?
///
/// The two halves of "may I steer on these bits", asked in one place so no
/// consumer can check the format and forget the reserved value (or the reverse).
fn believed_role(read: &RecordedRead, trust: RoleTrust) -> bool {
    trust.believed() && read.role.is_stamped()
}

/// Does this record pair a BELIEVED role with an
/// outcome kind that site cannot mint?
///
/// The evidence is the mint-site table in `cerulion_core::transport::subscriber`,
/// where every stage call passes its role as a compile-time constant:
///
/// | kind | minted at |
/// |---|---|
/// | `Served` / `Held` | the node BODY's read paths ONLY (`try_view`, `snapshot_latest`), always [`ReadSiteRole::Body`] |
/// | `NoFrame` | the body's latest-value read paths (`try_view`, `snapshot_latest`) under [`ReadSiteRole::Body`] on every format; from trace format 7 on ALSO every consult that found the queue empty AND that a replay of the bag also makes, under the CALL SITE's role: `drain_samples` under either role (the `DrainedBatch` row below says why), `drain_for_trigger` AT THE BOUNDARY SITE and the per-set Sync matcher's empty peek and head-advance refill under [`ReadSiteRole::Drain`]. A between-fires refill's empty answer is the probe that ended a burst and stages nothing |
/// | `DrainedBatch` / `Decimated` | BOTH sites (`DrainedBatch` via `drain_samples` under either role; `Decimated` via `try_view` / `snapshot_latest` under `Body` and via the three drain fns under `Drain`) |
/// | `Truncated` | the STAGE, so it carries the stage's role — and a `Body` stage genuinely holds drain-SITE records under the unified discipline |
/// | `Producer` | its PAIRED read's role, whichever that was |
///
/// The format-5 role definition adds a THIRD role with a much narrower mint set.
/// [`ReadSiteRole::Peek`] marks a record that NAMES A FRAME PARKED in the
/// per-set Sync matcher's `next_head`, and exactly one site can produce one:
/// `sync_peek_next_stamp`'s `Sample` arm, which stages `DrainedBatch` — plus,
/// on an annotated edge, the `Producer` token paired with that same read. Every
/// other kind is unproducible under it, and each for its own reason:
///
/// * `Served` / `Held` / `Taken` / `NoFrame`: body-only kinds, as above;
/// * `Decimated` — the peek's OWN decimated arm deliberately keeps `Drain`
///   (a decimated pop parks nothing, so there is no head to distinguish it
///   from), and no other site mints `Peek` at all;
/// * `Truncated` — the marker is minted by the STAGE from a `ReadStageRole`,
///   whose `From` impl is total over two variants and maps to `Body`/`Drain`.
///
/// So the unproducible pairings are `Drain` on a body-only kind, and `Peek` on
/// anything but `DrainedBatch`/`Producer`. Which kinds are body-only depends on
/// the format: `NoFrame` is body-only on formats 5 and 6, where an empty drain
/// wrote nothing, and a drain-site kind from 7 on, judged through
/// [`RoleTrust::consults_recorded`]. Neither is an inference that could be
/// wrong: the format says the bits may be read, the bits name a site, and no
/// code path in the recorder of that format can write those records.
/// CORRUPTION, reported as [`StandDownReason::ImpossibleReadShape`].
///
/// Deliberately NOT judged: `Body` on `DrainedBatch`/`Decimated` (legitimate —
/// the accumulate-all `try_receive` this whole rule exists to fend off),
/// `Drain` on `Truncated`/`Producer` (both roles legitimate, see the table),
/// and every pairing on a record whose role is not believed (a corruption claim
/// must rest on bits we trusted).
fn unproducible_read_shape(read: &RecordedRead, trust: RoleTrust) -> bool {
    if !believed_role(read, trust) {
        return false;
    }
    match read.role {
        ReadSiteRole::Drain => match read.kind {
            ReadOutcomeKind::Served | ReadOutcomeKind::Held | ReadOutcomeKind::Taken => true,
            // The empty drain's own record from format 7 on, a body kind
            // below it.
            ReadOutcomeKind::NoFrame => !trust.consults_recorded(),
            ReadOutcomeKind::DrainedBatch
            | ReadOutcomeKind::Decimated
            | ReadOutcomeKind::Truncated
            | ReadOutcomeKind::Producer
            | ReadOutcomeKind::BatchFrame => false,
        },
        ReadSiteRole::Peek => !matches!(
            read.kind,
            ReadOutcomeKind::DrainedBatch | ReadOutcomeKind::Producer | ReadOutcomeKind::BatchFrame
        ),
        // A body site mints every read kind, and an unbelieved role convicts
        // nothing (guarded above).
        ReadSiteRole::Body | ReadSiteRole::Unstamped => false,
    }
}

/// Does ANY read this node
/// recorded — on ANY input — pair a believed role with a kind that site cannot
/// mint?
///
/// The whole-node scope is the point. [`unproducible_read_shape`] is evidence
/// about the RECORDER, so it must not be scoped to whichever inputs a
/// particular rule happens to fold; see the sweep in [`verify`] for what that
/// scoping would miss.
fn node_carries_unproducible_read(node_id: &str, steps: &[RecordedStep], trust: RoleTrust) -> bool {
    steps
        .iter()
        .flat_map(|s| s.reads.iter())
        .filter(|r| r.node_id == node_id)
        .any(|r| unproducible_read_shape(r, trust))
}

/// Is this recorded read a DRAIN-site read — a read that CONSUMED
/// from the input's queue on the scheduler's behalf, whose pops paced the FIFO
/// and whose frames a `block` edge's credit accounting is conserved against?
///
/// On a bag whose roles are BELIEVED the wire says so, and BOTH scheduler sites
/// answer yes: [`ReadSiteRole::Drain`] and [`ReadSiteRole::Peek`]. A peek
/// really did take a frame out of the queue — its record is the ONLY place that
/// pop is accounted (its later promotion carries `popped: 0`) — so excluding it
/// here would lose a pop from the FIFO count and from `block` credit.
/// Otherwise the KIND is the site vocabulary and `DrainedBatch` is the whole of
/// it — the pre-roles rule, verbatim, which is what keeps every archived bag
/// reading exactly as it did.
///
/// # It is NOT the same question as [`is_sync_head_record`]
///
/// This one asks "did this read pop the queue"; that one asks "does this record
/// NAME THE HEAD the matcher aligned on". A peek answers yes here and no there,
/// which is exactly the distinction the `Peek` role was minted to carry — so
/// the two are separate predicates rather than one, and the narrower is defined
/// in terms of this one so they cannot come to disagree about the KIND rule.
///
/// ONE predicate for the pop-summing consumers (`verify_fifo`,
/// `verify_conservation`, and `sync_read_sites_verdict`'s collision test),
/// because three copies of one site rule is how they drift apart — which they
/// already had to be talked back into agreeing on once.
fn is_drain_site_read(read: &RecordedRead, trust: RoleTrust) -> bool {
    if read.kind != ReadOutcomeKind::DrainedBatch {
        return false;
    }
    if believed_role(read, trust) {
        return matches!(read.role, ReadSiteRole::Drain | ReadSiteRole::Peek);
    }
    true
}

/// The format-5 peek/head mark: does this record name the HEAD `verify_sync` must
/// fold — the frame the per-set Sync matcher was holding when it decided?
///
/// STRICTLY NARROWER than [`is_drain_site_read`], and the narrowing is the
/// whole of the peek/head mark. Every record it admits is a drain-site read;
/// what it additionally excludes, on a BELIEVED bag, is
/// [`ReadSiteRole::Peek`] — a frame the matcher popped to LOOK at and parked in
/// `next_head`. A peek's stamp is NEWER than the head's, and admitting it here
/// moves arm C's NARROW map to a frame the matcher parked, so an aligned and
/// unfired step reads as aligned on nothing and the owed-fire finding VANISHES
/// — pinned by `a_peek_stamp_never_explains_a_missing_fire`.
///
/// What REMAINS admitted is the set of records that say "the head is now this
/// frame": the boundary fill, the `Advance`/`DiscardTie` refill, and
/// `sync_discard_head`'s promotion of an already-peeked frame (a `Drain`-role
/// record at the promoted sequence with `popped: 0`). `drain_for_trigger`'s
/// R-promote — the post-fire refill promoting a parked frame — deliberately
/// records NOTHING (`transport::subscriber` states it as a decision), so the
/// NARROW map is NOT exact for every drain count: a head installed that way is
/// invisible here, which is the hole `verify_sync`'s WIDE set closes by
/// admitting the peek that parked it. A missing narrow head can only SUPPRESS
/// arm C, which is the direction that rule may err in.
///
/// On a bag whose roles cannot be believed this collapses to
/// [`is_drain_site_read`] — the pre-roles kind rule, byte for byte, which is
/// what keeps every archived bag reading as it did (and why such a stream's
/// collisions are still stood down as
/// [`StandDownReason::AmbiguousReadSite`] rather than folded).
fn is_sync_head_record(read: &RecordedRead, trust: RoleTrust) -> bool {
    if !is_drain_site_read(read, trust) {
        return false;
    }
    if believed_role(read, trust) {
        return read.role == ReadSiteRole::Drain;
    }
    true
}

/// Re-derive one Sync node's fire COUNT per step, over a
/// COUNTING + FEASIBILITY model.
///
/// # Why one end-of-step alignment check is not enough
///
/// A simpler model re-derives ONE quantity — "was the last-recorded head stamp
/// per trigger input in-window at the end of this step" — and asks three
/// questions of it. Under per-set Sync (the DEFAULT delivery discipline)
/// that quantity is not the scheduler's head map, and two of the three
/// questions are verdict-bearing (`ScheduleFinding` ⇒ exit 6):
///
/// * `count > 1 && aligned ⇒ expected 1` is FALSE on every healthy burst.
///   `decide_node`'s Sync arm answers with `FireKind::Sync { max_sets }` and
///   `tick_sync_burst` loops `fire → mark_sync_heads_emitted → align(Refill)`,
///   so several arrivals per input in one step legitimately fire several sets.
///   Sync never produces `FireKind::Single`: it answers with
///   `FireKind::Sync { max_sets }`, and `Single` exists only for External.
/// * `count > 0 && !aligned ⇒ expected none` is FALSE whenever the burst's
///   LAST refill comes up `Incomplete` out of window: that fold is last-wins, so
///   it judges the step against exactly the tuple the scheduler did NOT fire.
///
/// # The model
///
/// Two parallel per-input maps, both built by walking the step's reads in
/// recorded order:
///
/// * the **WIDE** set — [`is_drain_site_read`] (`Drain` ∪ `Peek` where roles
///   are believed). It feeds SUPPLY (arm A) and CANDIDATES (arm B). Admitting
///   `Peek` is what makes the silent R-promote free: a peek pops exactly one
///   frame into `next_head`, that frame becomes at most one head, and the peek
///   record accounts for exactly one unit of supply at exactly the right stamp.
///   When the promote is the RECORDED one (`sync_discard_head` mints a
///   `Drain`-at-`popped: 0` beside its peek) that one frame supplies TWO units;
///   the over-count is deliberate and harmless, because A and B are upper
///   bounds and an upper bound that is too high can only decline to convict.
/// * the **NARROW** map — [`is_sync_head_record`] (`Drain` only). It feeds the
///   OWED-FIRE arm (C), where the format-5 peek/head mark stays load-bearing:
///   admitting a peek there re-creates the false finding that mark prevents.
///
/// The three arms, in the order they are asked:
///
/// | arm | the question | evidence | `expected` |
/// |---|---|---|---|
/// | B | can NO in-window set be formed from the arrivals at all? | WIDE candidates | `none` |
/// | A | is the fire count above what the arrivals can supply? | WIDE supply | `count(bound)` |
/// | C | was a set aligned and unfired? | NARROW map | `count(1)` |
///
/// B before A because "no legal set exists at all" is the root cause and "too
/// many sets" the symptom. A and B are OVER-APPROXIMATIONS by construction —
/// they admit every head the recording could have held, including ones the wire
/// cannot see — so neither can false-fire. C keeps the exact model and gains
/// two guards (below).
///
/// # Carry — the only cross-step state
///
/// Per input, per map: `supply = carry_in + records_this_step`, and
/// `supply − k` heads SURVIVE the step, where `k` is the recorded fire count.
/// Heads arrive in per-input chronological record order and a fire consumes
/// the OLDEST, so the survivors are the LAST `supply − k` stamps — which is
/// the only order the recording preserves (across inputs of one node the
/// level-end read merge destroys chronology, so no per-FIRE re-derivation is
/// expressible — reads and fires carry no shared ordinal, and that is the whole
/// argument).
///
/// The WIDE carry keeps EVERY survivor's stamp, not just the
/// last one: a step routinely ends with an input holding a head AND a parked
/// `next_head` — a `NeedStamp` peek whose fire `tick_sync_burst`'s pre-fire
/// check then DEFERRED (`throttle_ms`, a `block` input), or simply the ordinary
/// post-fire shape — and a one-stamp carry kept the PARKED frame while
/// dropping the head the node fired on next step, so arm B could find no
/// tuple and convicted a healthy bag. A one-BIT carry had the matching flaw on
/// supply: two frames held across a boundary counted as one. The NARROW map
/// carries one stamp: it names the head the matcher is believed to HOLD, and
/// it is consumed by the `supply > k` rule without the widening.
///
/// **The `has_non_trigger_inputs` widening applies to the WIDE map ONLY.** On
/// such a node a recorded fire may have consumed NOTHING (the tick chain
/// collapsed on the context input; [`NodeDecl::has_non_trigger_inputs`]), so
/// the carry credits every fire with consuming ZERO heads: the WHOLE supply
/// survives the step (keeping ONE survivor, the most
/// recent stamp, would drop a held head whenever an input held a head AND a
/// parked `next_head` across a collapsed fire, and arm B would convict the next
/// real fire on the missing head). That is an UPPER bound on the heads the
/// input could have held, exactly what arms A and B need. Applying it to the
/// NARROW map would make arm C claim heads the scheduler may not have had,
/// i.e. it would CONVICT on a widening, and a widening must only ever permit.
/// Arm C's own soundness rests on the opposite reading: the silent re-offer
/// makes the NARROW map MISS a head, which can only SUPPRESS the arm.
///
/// # Arm C's stale-OPTIMISTIC sources — two guards, one unreachable by construction
///
/// In a `k == 0` step the only align pass is the boundary one, so the
/// end-of-step NARROW map IS the map `decide_node` saw — unless it has gone
/// stale-OPTIMISTIC, which it can in THREE ways:
///
/// * an EPOCH RESET voids partner heads with no record — caught by per-input
///   head-stamp MONOTONICITY, since a backward jump is what defines a reset
///   ([`StandDownReason::SyncHeadStampRegressed`], the monotonicity guard);
/// * a `DiscardTie` whose advance answered NOTHING leaves the discarded low
///   stamp standing (`mark_head_spent`, an `Emitted` tombstone, no record).
///   Monotonicity alone bounds the damage only while the input stays quiet
///   (partners move UP, so the spread stays above the window); the input's
///   NEXT fill is a real record that REPLACES the stamp, and the phantom's
///   unit of supply then survived a fire that consumed the fill (the
///   arm convicted a healthy run one quiet step later). So the spend is
///   MODELLED: a complete out-of-window NARROW tuple at a step's end drops its
///   minimum-stamp inputs, the exact set a `DiscardTie` advances (the
///   spent-tie guard);
/// * `restore_sync_input_timestamps`' UNBACKED heads have no record at all —
///   they are SEEDED from the pass's [`PassRestore`] instead (the maps start
///   from the heads the scheduler was restored with), so a resumed one-rank
///   free-run pass is judged from the state it really began in. This is a
///   seed rather than a guard; the "g5" numeral once used for a guard here
///   stays retired.
///
/// # Residuals
///
/// * an align pass that exhausts its op budget (a loud wiring desync) skips one
///   step's fire while its heads stay filled, so arm C calls that quiet step
///   an owed fire (loud on the recording side). A node STOPPED mid-run is not
///   a residual: [`PassStops`] ends the judging at its stop step, and a node
///   stopped before a resumed pass's anchor whose stop the checkpoint does
///   not state, and which the pass never runs, stands arm C down by name
///   ([`StandDownReason::SyncUnfiredSinceAnchor`]);
/// * [`ReadOutcomeKind::Decimated`] on a trigger input is ignored — a decimated
///   pop installs no head, so it moves none of the three arms (`verify_fifo`
///   declines on it for a different reason: pop counts).
// Eleven arguments. Bundling any subset into a struct would break the shape it
// shares with `verify_period` / `verify_fifo` / `verify_throttle` — every one of
// them is `(node, steps, its own declared parameters, the gates, report)` — and
// a per-rule parameter bag for exactly ONE of the four is a worse boundary than
// the argument count it hides. Each argument is a NAMED type or a declared
// value, never a positional bool pair (`RoleTrust` and `OwedFire` are
// two-state enums precisely so a swapped call site cannot compile).
#[allow(clippy::too_many_arguments)]
fn verify_sync(
    node: &NodeDecl,
    steps: &[RecordedStep],
    window_ns: Option<u64>,
    trigger_inputs: &[String],
    block_gated: bool,
    trust: RoleTrust,
    restored: Option<&BTreeMap<String, u64>>,
    mut deferral: PreFireDeferral,
    stop: Option<StopPoint>,
    owed_fire: OwedFire,
    report: &mut RederivationReport,
) {
    // Asked BEFORE any stamp is folded: an edge carrying both sites' reads has
    // no recoverable alignment map, and a verdict built on one would be a
    // guess. Whole-run scope — see the helper.
    if let Some(reason) =
        sync_read_sites_verdict(&node.node_id, steps, trigger_inputs, trust).stand_down()
    {
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::Sync,
            reason,
        });
        return;
    }
    // Asked BEFORE the first step is
    // judged, not at the carry cut. The cut runs only on a step that passed
    // arms B, A and C, so a check living there let an over-room node be
    // CONVICTED on its first step — a verdict on a node this rule says is
    // unjudgeable (and one the operator could not tell from a sound one).
    // Whole-run scope, like the read-site verdict above: the room is a
    // property of the node's queues, not of any step.
    if queue_exceeds_verifier_room(node, trigger_inputs) {
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::Sync,
            reason: StandDownReason::QueueExceedsVerifierRoom,
        });
        return;
    }
    // A gate that can only SUPPRESS a fire makes "aligned but did not fire"
    // un-judgeable, so that direction stands down while "fired while
    // misaligned" and "fired more sets than the arrivals supply" stay live.
    let suppressible = block_gated || node.throttle_ns.is_some();
    if suppressible {
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::Sync,
            reason: StandDownReason::SuppressibleFire,
        });
    }
    // The carry widening is OPERATOR-VISIBLE: the rule DOES run, so this is a
    // note rather than a stand-down — but a reader of a clean Sync verdict on
    // such a node should know it was judged on wider evidence.
    // Once per node, structurally: `verify_sync` runs once per node. WITHDRAWN
    // (`withdraw_carried_heads`) on the three in-loop stand-downs below, since
    // a node that was not judged cannot have been judged on carried heads;
    // a FINDING keeps it. `SuppressibleFire` above is not a
    // withdrawal: arms A and B still run under it.
    // A node the checkpoint states as stopped owes no fire at any step, so
    // no verdict on it rests on carried heads, a finding that it fired
    // included. Nor does one on a node the pass never ran whose stop the
    // checkpoint does not state (`OwedFire::StandsDown`): it has no recorded
    // fire for arms A and B to judge, and arm C reads only the narrow map.
    let note_at = report.carried_heads.len();
    if node.has_non_trigger_inputs
        && matches!(owed_fire, OwedFire::Judged)
        && !matches!(stop, Some(StopPoint::AtAnchor { .. }))
    {
        report.carried_heads.push(CarriedHeadsNote {
            node_id: node.node_id.clone(),
        });
    }
    // Arm C's stand-down for a node the pass never ran, pushed once.
    let mut unfired_noted = false;
    // WIDE carry: per input, the STAMPS of every head this rule admits the
    // matcher may still hold at the step boundary — the `supply − k` most
    // recent ones (see the fn doc's carry section), each a unit of the next
    // step's supply AND a candidate for its transversal. A `Vec`, not one
    // stamp: a step can end with an input holding a head AND a parked
    // `next_head` (a `NeedStamp` peek whose fire the pre-fire check DEFERRED —
    // the first-fire-defer shape (see
    // `a_head_beside_a_parked_peek_survives_a_deferred_fire_into_the_next_step`
    // below), and the ordinary post-fire
    // shape too), and a carry that kept only the LAST stamp dropped the head
    // the node then fired on, convicting a healthy bag.
    let mut wide_carry: BTreeMap<String, Vec<u64>> = BTreeMap::new();
    // The carry is BOUNDED at each input's physical ceiling — its queue depth
    // plus the frozen head plus the parked `next_head` (`depth + 2`, see the
    // cut below) — on EVERY node, so it can never reach `SYNC_CANDIDATE_CAP`
    // (const-asserted beside that constant). That bound is what makes the
    // in-step candidate cap a per-STEP condition with no cross-step state:
    // a carry cut for ROOM would drop the OLDEST heads, exactly what a slow
    // partner's next arrival aligns with, and every rule tried for
    // remembering that loss (a one-step flag; a per-input mark cleared on an
    // empty carry) was either spent by a quiet step or silenced arm B for the
    // rest of the run on a fast-input windowed pair, whose carry grows by
    // pops minus fires and would have reached the room cap in seconds.
    // A head more than `depth + 2` pops old
    // is a head the scheduler had already dropped, so cutting there loses
    // nothing the matcher holds.
    // NARROW map: the head this rule believes the matcher was holding. Its own
    // carry is the ordinary `supply > k` rule — never the carry widening.
    let mut narrow: BTreeMap<String, u64> = BTreeMap::new();
    // The first aligned step a `block` hold left unfired notes the node, once,
    // and a stand-down below withdraws the note (`withdraw_hold_allowed_for`).
    let mut held_noted = false;
    let held_at = report.holds_allowed_for.len();
    // The aligned steps only a hold left unfired, each until a consumer's read
    // confirms it or a release with no record voids it ([`PendingExcuse`]).
    let mut excuses: Vec<PendingExcuse> = Vec::new();
    // The highest NARROW stamp ever SEEN on each input, which is a different
    // quantity from the live head above and outlives it: the monotonicity guard is a claim
    // about the RECORD STREAM (head-naming stamps are non-decreasing within one
    // publisher epoch), and a head consumed by a fire leaves the map while the
    // stream's floor stands. Keying the guard on the live map would silence it
    // for exactly the run shapes it exists to catch — every fire clears the
    // head it would have compared against.
    let mut narrow_floor: BTreeMap<String, u64> = BTreeMap::new();
    // The heads a RESUMED pass restored
    // before its first judged step ([`PassRestore`]). Each is a head the
    // scheduler really holds (unbacked, but FILLED), so it seeds all three
    // maps exactly as a drain record naming that stamp would have: the NARROW
    // head (arm C's alignment and the narrow supply), the g4 floor (a later
    // head-naming stamp below a restored one is the same epoch reset it is
    // for a recorded one), and the WIDE carry (a candidate for the first
    // step's transversal and one unit of its supply). Only this node's
    // TRIGGER inputs: the section is keyed by the inputs the matcher aligns,
    // and a stray key names nothing this rule folds.
    if let Some(heads) = restored {
        for input in trigger_inputs {
            if let Some(&ts) = heads.get(input) {
                narrow.insert(input.clone(), ts);
                narrow_floor.insert(input.clone(), ts);
                wide_carry.insert(input.clone(), vec![ts]);
            }
        }
    }

    // Whether the bag shows a `block` slot full at a step.
    for (at, step) in steps.iter().enumerate() {
        let StepDeferral { hold_possible, .. } = deferral.step(
            step.step,
            step.clock_ns,
            next_clock_ns(steps, at),
            &step_fire_instants(step),
            &step.reads,
            trust,
        );
        // After the step that stopped the node, no rule below applies: the
        // drain still aligns its heads, but a stopped node owes no fire.
        if stop.is_some_and(|s| s.is_after(step.step)) {
            if recorded_fire_after_stop(node, step, Decider::Sync, false, report) {
                return;
            }
            continue;
        }
        // A step whose slot answers void an earlier held step's excuse
        // convicts that step, whatever this step's reads and fires give: the
        // void rests on the slots alone, so it comes before a stand-down of
        // the rule from this step's reads and before arms B and A.
        if let Some(void) = PendingExcuse::voided(&excuses, deferral.slot_steps(), step.step) {
            report.findings.push(ScheduleFinding {
                node_id: node.node_id.clone(),
                step: void.step,
                decider: Decider::Sync,
                expected: StepFires::count(void.supply),
                // A held step fired no set.
                recorded: StepFires::count(0),
                unread: None,
                caveat: Some(FindingCaveat::UnrecordedRelease {
                    release_step: void.release_step,
                }),
            });
            return;
        }
        // Per-step WIDE evidence. `records` is the SUPPLY scale (a count, never
        // stored) and `candidates` the FEASIBILITY scale (bounded by
        // `SYNC_CANDIDATE_CAP`).
        let mut wide_records: BTreeMap<String, u32> = BTreeMap::new();
        let mut candidates: BTreeMap<String, Vec<u64>> = BTreeMap::new();
        // EVERY wide stamp this step saw on each
        // input, in record order and UNCAPPED — the cross-step carry is cut
        // from the tail of this, because `candidates` stops retaining stamps
        // at `SYNC_CANDIDATE_CAP` and its last entry on an over-cap step is
        // the cap-boundary record's stamp, not the head the matcher really
        // kept. Reading the carry off the capped vector convicted a valid
        // trace (1,025 records on one input, the next step's partner aligning
        // only with record 1,025) with a false Sync finding. Bounded by the
        // step's own read count, which is already in memory.
        let mut step_stamps: BTreeMap<String, Vec<u64>> = BTreeMap::new();
        let mut narrow_records: BTreeMap<String, u32> = BTreeMap::new();
        let mut candidates_capped = false;
        // The NARROW map as it stood BEFORE this step's records — the other
        // half of the narrow supply.
        let narrow_before: BTreeMap<String, u64> = narrow.clone();

        // One admission rule for the feasibility scale, whatever the source:
        // a stamp past the cap is COUNTED (supply) but not RETAINED, and the
        // step's arm B then declines rather than judging a set it cannot see.
        let admit_candidate = |candidates: &mut BTreeMap<String, Vec<u64>>,
                               capped: &mut bool,
                               input: &str,
                               ts: u64| {
            let slot = candidates.entry(input.to_string()).or_default();
            if slot.len() < SYNC_CANDIDATE_CAP {
                slot.push(ts);
            } else {
                *capped = true;
            }
        };

        // Seed the candidate sets with the carried heads, so a step with no
        // arrivals on an input can still form a tuple with the heads it kept.
        for input in trigger_inputs {
            if let Some(carried) = wide_carry.get(input) {
                for &ts in carried {
                    admit_candidate(&mut candidates, &mut candidates_capped, input, ts);
                }
            }
        }

        for read in step
            .reads
            .iter()
            .filter(|r| r.node_id == node.node_id && trigger_inputs.contains(&r.input))
        {
            match read.kind {
                // A deterministic hole in the record stream means neither map
                // is any longer the map the scheduler held.
                ReadOutcomeKind::Truncated => {
                    withdraw_carried_heads(report, note_at);
                    withdraw_hold_allowed_for(report, held_at);
                    report.stand_downs.push(StandDown {
                        node_id: node.node_id.clone(),
                        decider: Decider::Sync,
                        reason: StandDownReason::TruncatedReadLog,
                    });
                    return;
                }
                // A real ARRIVAL AT THE SYNC DRAIN is what supplies a head. The
                // vocabulary is the SITE (`ReadOutcomeKind::DrainedBatch`'s own
                // doc: it "distinguishes SITE ROLE (trigger drain vs body
                // read), never queue discipline"), and the caller feeds this
                // module BOTH sites' records under one `(node, input)`.
                //
                // `Served` is deliberately NOT here: `sync_input_timestamps` is
                // written off the DRAIN, never by the node body's `try_view`,
                // and under Sync the body reads a SEPARATE subscriber with its
                // own cursor — so a frame landing between the drain
                // and the tick would move the map with a stamp the matcher
                // never saw. `Held` is not an arrival either (the hold replays
                // the frame the map already carries); `NoFrame` / `Decimated`
                // deliver nothing.
                //
                // On a ROLE-STAMPED bag the exclusion is by ROLE
                // rather than by kind, so a BODY `DrainedBatch` (the
                // accumulate-all `try_receive` this rule exists to fend off) is
                // excluded because the wire SAYS it is a body read.
                ReadOutcomeKind::DrainedBatch if is_drain_site_read(read, trust) => {
                    // Asked over the WIDE set, not just the head-naming one: a
                    // stamp-less candidate cannot enter the transversal and a
                    // stamp-less record cannot be placed, so silently dropping
                    // it would LOWER supply and NARROW the candidate set —
                    // both in the convicting direction.
                    let Some(ts) = read.wire_stamp_ns else {
                        withdraw_carried_heads(report, note_at);
                        withdraw_hold_allowed_for(report, held_at);
                        report.stand_downs.push(StandDown {
                            node_id: node.node_id.clone(),
                            decider: Decider::Sync,
                            reason: StandDownReason::MissingWireStamp,
                        });
                        return;
                    };
                    *wide_records.entry(read.input.clone()).or_insert(0) += 1;
                    step_stamps.entry(read.input.clone()).or_default().push(ts);
                    admit_candidate(&mut candidates, &mut candidates_capped, &read.input, ts);

                    if is_sync_head_record(read, trust) {
                        // The monotonicity guard: within one publisher epoch a
                        // head-naming stamp is non-decreasing, so a backward
                        // jump is an EPOCH RESET — which voids partner heads
                        // with no record at all.
                        if let Some(prev) = narrow_floor.get(&read.input) {
                            if ts < *prev {
                                withdraw_carried_heads(report, note_at);
                                withdraw_hold_allowed_for(report, held_at);
                                report.stand_downs.push(StandDown {
                                    node_id: node.node_id.clone(),
                                    decider: Decider::Sync,
                                    reason: StandDownReason::SyncHeadStampRegressed,
                                });
                                return;
                            }
                        }
                        narrow_floor.insert(read.input.clone(), ts);
                        *narrow_records.entry(read.input.clone()).or_insert(0) += 1;
                        narrow.insert(read.input.clone(), ts);
                    }
                }
                _ => {}
            }
        }

        let recorded = recorded_fires(step, &node.node_id, false);
        let k = recorded.count;

        // ── arm B: FEASIBILITY ────────────────────────────────────────────
        //
        // Skipped when the candidate cap bit: a verifier must not convict
        // because it ran out of room (the conservative arm is "a transversal
        // exists").
        if k > 0
            && !candidates_capped
            && !in_window_transversal(&candidates, trigger_inputs, window_ns)
        {
            report.findings.push(ScheduleFinding {
                node_id: node.node_id.clone(),
                step: step.step,
                decider: Decider::Sync,
                expected: StepFires::none(),
                recorded,
                unread: None,
                caveat: None,
            });
            return;
        }

        // ── arm A: the SET-SUPPLY ceiling ─────────────────────────────────
        //
        // `k` fires need `k` heads on EVERY trigger input, and the scheduler
        // itself stops at `SYNC_BURST_MAX_SETS`. Both bounds are inequalities
        // over an over-approximated supply, so the arm is sound under either
        // delivery discipline: legacy supplies one arrival per input per step
        // and re-derives the "exactly once" answer, per-set admits the burst.
        //
        // `expected` is an UPPER BOUND rendered as a count; `ScheduleFinding`'s
        // `Display` ("re-derived N fire(s), recorded M fire(s)") reads
        // correctly for it.
        let expected_max = trigger_inputs
            .iter()
            .map(|input| {
                carried_heads(&wide_carry, input)
                    .saturating_add(wide_records.get(input).copied().unwrap_or(0))
            })
            .min()
            .unwrap_or(u32::MAX)
            .min(SYNC_BURST_MAX_SETS);
        if k > expected_max {
            report.findings.push(ScheduleFinding {
                node_id: node.node_id.clone(),
                step: step.step,
                decider: Decider::Sync,
                expected: StepFires::count(expected_max),
                recorded,
                unread: None,
                caveat: None,
            });
            return;
        }

        // ── arm C: the OWED FIRE ──────────────────────────────────────────
        //
        // A node the pass never ran, whose stop the checkpoint does not
        // state, can be one stopped before the anchor, which owes no fire:
        // its first owed fire stands arm C down by name, once, and arm C
        // owes nothing at any later step. Arms B and A judge only recorded
        // fires, and such a node has none. At a step where the bag shows a
        // `block` slot full, the hold can defer the step's first aligned set,
        // at the decide gate or the burst's first re-check, with no record:
        // such a step owes no fire, the first one notes the node
        // ([`HoldAllowedForNote`]), and the node is still judged on every other
        // step and on arms A and B. Such a
        // step waits on the slots that held there, as a FIFO node's does: a
        // step at which every one of them shows a release with no record
        // before its consumer next reads it voids the excuse, and the held
        // step is the finding.
        if k == 0 && sync_aligned(&narrow, trigger_inputs, window_ns) && !suppressible {
            match owed_fire {
                OwedFire::Judged if hold_possible => {
                    if !held_noted {
                        report.holds_allowed_for.push(HoldAllowedForNote {
                            node_id: node.node_id.clone(),
                            rule: HeldRule::Sync,
                        });
                        held_noted = true;
                    }
                    excuses.push(PendingExcuse::held(step.step, 1, deferral.slot_steps()));
                }
                OwedFire::Judged => {
                    report.findings.push(ScheduleFinding {
                        node_id: node.node_id.clone(),
                        step: step.step,
                        decider: Decider::Sync,
                        expected: StepFires::count(1),
                        recorded,
                        unread: None,
                        caveat: None,
                    });
                    return;
                }
                OwedFire::StandsDown if !unfired_noted => {
                    report.stand_downs.push(StandDown {
                        node_id: node.node_id.clone(),
                        decider: Decider::Sync,
                        reason: StandDownReason::SyncUnfiredSinceAnchor,
                    });
                    unfired_noted = true;
                }
                OwedFire::StandsDown => {}
            }
        }
        // The step's own excuse waits on the slots that held there, and a
        // read of a slot confirms every excuse it gave; the check above
        // already reported any void this step's slots give.
        let voided = PendingExcuse::settle(&mut excuses, deferral.slot_steps(), step.step);
        debug_assert!(
            voided.is_none(),
            "the check before the step's reads reports every void its slots give"
        );

        // ── carry forward ─────────────────────────────────────────────────
        //
        // A head survives a step iff supply > fires: a fire consumes ONE head
        // per input, and per-set tombstones only the FILLED heads and re-aligns
        // mid-step, so a post-fire refill legitimately leaves a head standing
        // (a whole-map clear on every fire is the LEGACY discipline, and reads a
        // healthy burst's refill as a phantom). The survivors are the LAST
        // `supply − k` stamps in per-input chronological order — carried-in
        // first, then this step's records — because a fire consumes the
        // OLDEST head and the matcher's parked `next_head` is always its most
        // recent pop. Cut from `step_stamps` (uncapped), never from
        // `candidates` (the capped vector's last
        // entry on an over-cap step is the cap-boundary record, not the head
        // the matcher kept), and bounded at the input's PHYSICAL ceiling
        // (`depth + 2`) on every node — see the cut below.
        for input in trigger_inputs {
            let h = wide_records.get(input).copied().unwrap_or(0);
            let supply = carried_heads(&wide_carry, input).saturating_add(h);
            // `supply >= k` here: arm A returned on the opposite.
            //
            // The carry widening (collapse × carry): on a
            // node with a non-trigger input a recorded fire may have CONSUMED
            // NOTHING — the tick chain collapsed on the context input before it
            // read any trigger head, and every head stays in its frozen slot to
            // be re-offered silently at the next boundary. The recording cannot
            // tell such a fire from a real one, so the only sound carry is to
            // credit a fire on a `has_non_trigger_inputs` node with consuming
            // ZERO heads: every head of this step's supply survives (bounded at
            // `depth + 2`; see the cut below). The WIDE map
            // only (see the fn doc); the NARROW map below is consumed without
            // the widening.
            // The input's PHYSICAL ceiling: it can never hold more heads than
            // its queues (one per publisher connection, each of its declared
            // depth — `trigger_input_capacities`) plus the frozen head plus
            // the parked `next_head`, so a stamp past `capacity + 2` newer
            // pops is a head the scheduler had already dropped — on EVERY
            // node (the first bound covered only the widened branch, whose fires
            // consume nothing and whose carry would otherwise grow with the
            // run; the ordinary branch grows the
            // same way on a fast-input windowed pair, by pops minus fires,
            // and a carry allowed to reach the room cap pinned arm A at the
            // burst cap and skipped arm B for the rest of the run, letting a
            // narrowed window replay CLEAN). The bound keeps the NEWEST
            // heads, which is what the matcher holds under drop-oldest.
            // A ceiling past the carry ROOM is a STAND-DOWN, never a clamp:
            // clamped AT the cap the carry filled the feasibility vector and
            // arm B went inert for the rest of the run; cut BELOW the
            // queue it drops heads the matcher holds.
            // That stand-down is decided ONCE, before the first step is
            // judged (`queue_exceeds_verifier_room`) — deciding it
            // here let a step that convicted before reaching the cut judge a
            // node this rule calls unjudgeable — so every ceiling this loop
            // sees fits the room.
            let ceiling = input_carry_ceiling(node, input);
            debug_assert!(
                ceiling <= SYNC_CARRY_ROOM,
                "an over-room input is stood down before the first step is judged"
            );
            let survivors = if node.has_non_trigger_inputs {
                // A widened fire consumes nothing: every head of the supply
                // survives, up to the ceiling.
                (supply as usize).min(ceiling)
            } else {
                (supply.saturating_sub(k) as usize).min(ceiling)
            };
            // `ceiling <= SYNC_CARRY_ROOM < SYNC_CANDIDATE_CAP` here, so the
            // carry can never seed a capped candidate set on its own.
            let mut stamps = wide_carry.remove(input).unwrap_or_default();
            if let Some(seen) = step_stamps.get(input) {
                stamps.extend_from_slice(seen);
            }
            if stamps.len() > survivors {
                stamps.drain(..stamps.len() - survivors);
            }
            if !stamps.is_empty() {
                wide_carry.insert(input.clone(), stamps);
            }

            // The NARROW map is consumed on the SAME rule and WITHOUT the carry
            // widening (see the fn doc): a head this rule can no longer account
            // for is REMOVED, so a quiet step after a fire is not read as an
            // owed fire on a map the scheduler had already spent.
            let narrow_supply = u32::from(narrow_before.contains_key(input))
                .saturating_add(narrow_records.get(input).copied().unwrap_or(0));
            if narrow_supply <= k {
                narrow.remove(input);
            }
        }

        // The `DiscardTie` SPEND, modelled — arm C's third guard.
        //
        // The scheduler's last align pass of this step ended on something other
        // than `Fire` (a fire would have raised `k`, and an in-window complete
        // tuple with `k == 0` was arm C's business above). When the NARROW
        // tuple is COMPLETE and OUT OF WINDOW at the step's end, that pass
        // reached `SyncStep::DiscardTie` on the inputs at the MINIMUM stamp and
        // advanced each; a refill that answered a frame is a `Drain` record
        // this map already holds, so a min-stamp input still standing here is
        // one whose advance answered NOTHING — `mark_head_spent`, an `Emitted`
        // tombstone with NO record. Left in the map it is a PHANTOM: the
        // `supply > k` rule above credited it on the input's next fired step
        // (carried-in `1` + one fresh fill = `2 > 1`), so the fill's stamp
        // survived a fire that consumed it, and the following quiet step read
        // as an owed fire — `ScheduleFinding`, exit 6, on a recording the
        // scheduler executed correctly. Removal is the safe direction (fewer
        // narrow heads can only SUPPRESS arm C), and it is exact on the
        // silent-spend shape; an epoch reset's silently voided partners land
        // here too, since the resetting stamp is the new maximum.
        if let Some(window) = window_ns {
            let complete = trigger_inputs.iter().all(|i| narrow.contains_key(i));
            if complete {
                let (lo, hi) = trigger_inputs
                    .iter()
                    .filter_map(|i| narrow.get(i).copied())
                    .fold((u64::MAX, 0u64), |(lo, hi), ts| (lo.min(ts), hi.max(ts)));
                if hi.saturating_sub(lo) > window {
                    for input in trigger_inputs {
                        if narrow.get(input) == Some(&lo) {
                            narrow.remove(input);
                        }
                    }
                }
            }
        }
    }
}

/// Withdraw the [`CarriedHeadsNote`] `verify_sync` pushed for a
/// node it then STOOD DOWN on mid-loop.
///
/// The note says "every rule ran, on widened evidence"; a stand-down says "no
/// rule ran". Both in one report about one node is a contradiction, so the
/// three in-loop stand-downs call this before returning. A FINDING keeps the
/// note: a conviction is a judgment, and it was reached on the widened carry.
fn withdraw_carried_heads(report: &mut RederivationReport, note_at: usize) {
    report.carried_heads.truncate(note_at);
}

/// Withdraw the [`HoldAllowedForNote`] `verify_sync` pushed for a node it then
/// stood down on mid-loop, for the reason [`withdraw_carried_heads`] gives: the
/// note says the rule judged the node, the stand-down that no rule did.
fn withdraw_hold_allowed_for(report: &mut RederivationReport, note_at: usize) {
    report.holds_allowed_for.truncate(note_at);
}

/// A trigger input's PHYSICAL carry ceiling — its effective
/// capacity (declared depth × publisher connections,
/// [`NodeDecl::trigger_input_capacities`]; an unnamed input reads as one
/// connection at the default depth) plus the frozen head plus the parked
/// `next_head`. The most heads the scheduler can still hold, so the most the
/// verifier may carry across a step for that input.
fn input_carry_ceiling(node: &NodeDecl, input: &str) -> usize {
    let capacity = node
        .trigger_input_capacities
        .get(input)
        .copied()
        .unwrap_or(cerulion_core::graph::topology::DEFAULT_CONSUMER_DEPTH as u32);
    capacity as usize + 2
}

/// PURE — does ANY trigger input's carry ceiling exceed
/// [`SYNC_CARRY_ROOM`]? Asked by `verify_sync` ONCE per node, before the first
/// step is judged: such a node is stood down
/// ([`StandDownReason::QueueExceedsVerifierRoom`]) rather than judged on the
/// steps that happen to convict before the carry cut would have noticed (a
/// check living at the cut is one a
/// convicting step never reaches).
fn queue_exceeds_verifier_room(node: &NodeDecl, trigger_inputs: &[String]) -> bool {
    trigger_inputs
        .iter()
        .any(|input| input_carry_ceiling(node, input) > SYNC_CARRY_ROOM)
}

/// How many heads `verify_sync`'s WIDE carry admits an input may
/// still hold at a step boundary — the carried-in half of that step's supply.
///
/// A free function rather than a closure over the carry map because the
/// carry-forward loop both reads it and rewrites the map in one iteration.
fn carried_heads(wide_carry: &BTreeMap<String, Vec<u64>>, input: &str) -> u32 {
    wide_carry
        .get(input)
        .map_or(0, |v| u32::try_from(v.len()).unwrap_or(u32::MAX))
}

// Ten parameters, in the shape of `verify_sync`'s.
#[allow(clippy::too_many_arguments)]
fn verify_fifo(
    node: &NodeDecl,
    steps: &[RecordedStep],
    trigger_inputs: &[String],
    drain: FifoDrain,
    block_gated: bool,
    trust: RoleTrust,
    mut carry: FifoCarry,
    stop: Option<StopPoint>,
    owed_fire: OwedFire,
    report: &mut RederivationReport,
) {
    if block_gated {
        // A block defer suppresses the fire but the boundary drain has already
        // popped, so pops legitimately exceed fires on a credit-paced node.
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::FifoPop,
            reason: StandDownReason::BlockGated,
        });
        return;
    }

    // What each step left unfired, and whether a check could defer it there
    // (`carry`, the walk the replay's refill plan takes too).
    for (at, step) in steps.iter().enumerate() {
        let next_clock = next_clock_ns(steps, at);
        let fires = step_fire_instants(step);
        // After the step that stopped the node, the drain still pops its
        // inputs, but a stopped node owes no fire for them.
        if stop.is_some_and(|s| s.is_after(step.step)) {
            if recorded_fire_after_stop(node, step, Decider::FifoPop, false, report) {
                return;
            }
            continue;
        }
        let popped = match fifo_step_pops(&node.node_id, trigger_inputs, &step.reads, trust) {
            Ok(popped) => popped,
            Err(reason) => {
                // The step's slot answers can void an earlier held step's
                // excuse, which convicts that step whatever this step's reads
                // give its pop count: the void rests on the slots alone.
                if let Some(void) = carry.voided_at(
                    step.step,
                    step.clock_ns,
                    next_clock,
                    &fires,
                    &step.reads,
                    trust,
                ) {
                    report_fifo_void(node, steps, void, owed_fire, report);
                    return;
                }
                report.stand_downs.push(StandDown {
                    node_id: node.node_id.clone(),
                    decider: Decider::FifoPop,
                    reason,
                });
                return;
            }
        };
        let recorded = recorded_fires(step, &node.node_id, false);
        let judged = carry.step(
            popped,
            recorded.count,
            step.step,
            step.clock_ns,
            next_clock,
            &fires,
            &step.reads,
            trust,
        );
        let supply = judged.supply;
        if let Some(void) = judged.voided {
            report_fifo_void(node, steps, void, owed_fire, report);
            return;
        }

        // The stopping step's burst ends at the stopping fire: one fire per
        // pop up to it, so exactly as many as the re-execution performed, at
        // least one and at most `supply`.
        let stop_burst = stop.and_then(|s| s.burst_at(step.step));
        let agrees = match stop_burst {
            Some(fires) => recorded.count == fires && (1..=supply).contains(&recorded.count),
            None => judged.outcome.is_ok(),
        };
        if !agrees {
            // A `drop_oldest` node on a bag with no stage set is judged
            // without the hold, so a short step at which the bag shows a slot
            // full says so. A step that fired fewer than `supply` is the
            // short one: the subtraction has no answer there.
            let short = recorded.count.checked_sub(supply).is_none();
            let caveat = (stop_burst.is_none()
                && drain == FifoDrain::Unrecorded
                && judged.hold_possible
                && short)
                .then_some(FindingCaveat::DrainUnrecordedHold);
            match owed_fire {
                OwedFire::Judged => report.findings.push(ScheduleFinding {
                    node_id: node.node_id.clone(),
                    step: step.step,
                    decider: Decider::FifoPop,
                    expected: StepFires::count(supply),
                    recorded,
                    unread: None,
                    caveat,
                }),
                // A node the pass never ran, whose stop the checkpoint does
                // not state, can be one stopped before the anchor, which owes
                // no fire for any pop: the rule stops for it by name.
                OwedFire::StandsDown => report.stand_downs.push(StandDown {
                    node_id: node.node_id.clone(),
                    decider: Decider::FifoPop,
                    reason: StandDownReason::FifoUnfiredSinceAnchor,
                }),
            }
            return;
        }
    }
}

/// Report the FIFO step a later release voided ([`VoidedExcuse`]): a finding
/// at that step, its supply against the fires it recorded, with the caveat
/// that says why; or, for a node the pass never ran whose stop the checkpoint
/// does not state, the rule's stand-down by name.
fn report_fifo_void(
    node: &NodeDecl,
    steps: &[RecordedStep],
    void: VoidedExcuse,
    owed_fire: OwedFire,
    report: &mut RederivationReport,
) {
    let excused = steps
        .iter()
        .find(|s| s.step == void.step)
        .map_or(StepFires::count(0), |s| {
            recorded_fires(s, &node.node_id, false)
        });
    match owed_fire {
        OwedFire::Judged => report.findings.push(ScheduleFinding {
            node_id: node.node_id.clone(),
            step: void.step,
            decider: Decider::FifoPop,
            expected: StepFires::count(void.supply),
            recorded: excused,
            unread: None,
            caveat: Some(FindingCaveat::UnrecordedRelease {
                release_step: void.release_step,
            }),
        }),
        OwedFire::StandsDown => report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::FifoPop,
            reason: StandDownReason::FifoUnfiredSinceAnchor,
        }),
    }
}

/// PURE: a FIFO `Data` node's frames POPPED at its trigger inputs in one
/// step's reads: the drain-site `DrainedBatch` pops, the per-message FIFO
/// pop (`Served` / `Held` are body reads of an already-popped frame, and on a
/// role-stamped bag so is a body `DrainedBatch`).
///
/// # Errors
///
/// The [`StandDownReason`] a read shape forbids a pop count over: a
/// `(kind, role)` pair no mint site produces, a `Truncated` marker, or a
/// `Decimated` read.
pub(crate) fn fifo_step_pops(
    node_id: &str,
    trigger_inputs: &[String],
    reads: &[RecordedRead],
    trust: RoleTrust,
) -> Result<u32, StandDownReason> {
    let mut popped = 0u32;
    for read in reads
        .iter()
        .filter(|r| r.node_id == node_id && trigger_inputs.contains(&r.input))
    {
        if unproducible_read_shape(read, trust) {
            return Err(StandDownReason::ImpossibleReadShape);
        }
        match read.kind {
            ReadOutcomeKind::Truncated => return Err(StandDownReason::TruncatedReadLog),
            ReadOutcomeKind::Decimated => return Err(StandDownReason::DecimatedRead),
            ReadOutcomeKind::DrainedBatch if is_drain_site_read(read, trust) => {
                popped = popped.saturating_add(read.popped);
            }
            _ => {}
        }
    }
    Ok(popped)
}

/// A FIFO `Data` step whose recorded fires no carry rule explains.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FifoCarryMismatch {
    /// The frames, or signals, the step had to fire on: its pops plus what it
    /// carried in, held to the clamp on two subscribers ([`fifo_supply`]).
    pub supply: u32,
    /// Fires the recording holds for the step.
    pub fires: u32,
}

/// PURE: the frame a FIFO `Data` node's burst carries OUT of one step.
///
/// The live burst (`Scheduler::tick_data_burst`) fires once per frame and,
/// when its signalled count is spent, asks the refill hook for another frame
/// before it checks the [`cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP`]
/// cap and the node's pre-fire check. When either stops the burst there, the
/// refilled frame stays frozen unfired and the next step's first fire serves
/// it without a pop; a pre-fire check that defers the first fire (a throttle,
/// or a `block` edge that holds the node) leaves the boundary drain's frame
/// frozen the same way. So with `supply = popped + carried_in`:
///
/// * `fires == supply`: nothing carries out (`Ok(false)`);
/// * `supply == fires + 1`, and `fires` is the cap or the node has a pre-fire
///   check that can defer a fire (`deferrable`, [`fifo_carry_deferrable`]):
///   one frame carries out (`Ok(true)`).
///
/// This is the rule of a node read through one subscriber
/// ([`FifoDrain::Unified`]); [`fifo_step_backlog`] is the rule of one read
/// through two.
///
/// # Errors
///
/// [`FifoCarryMismatch`] for every other pair: more than one frame unfired, a
/// frame unfired below the cap on a node no pre-fire check can defer, or more
/// fires than frames.
pub(crate) fn fifo_step_carry(
    carried_in: bool,
    popped: u32,
    fires: u32,
    deferrable: bool,
) -> Result<bool, FifoCarryMismatch> {
    let cap = u32::try_from(cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP).unwrap_or(u32::MAX);
    let supply = popped.saturating_add(u32::from(carried_in));
    if fires == supply {
        Ok(false)
    } else if supply == fires.saturating_add(1) && (fires == cap || deferrable) {
        Ok(true)
    } else {
        Err(FifoCarryMismatch { supply, fires })
    }
}

/// PURE: the signals a FIFO `Data` node read through two subscribers
/// ([`FifoDrain::Separate`]) carries OUT of one step.
///
/// The trigger subscriber signals every frame it pops, and each fire spends
/// one signal. A burst that a pre-fire check stops gives the unspent signals
/// back (`Scheduler::tick_data_burst`), and the scheduler holds no more than
/// [`cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP`] signals for a node,
/// the same number as the burst cap, so a burst never stops at the cap with a
/// signal left. So with `supply = min(popped + carried_in, clamp)`:
///
/// * `fires == supply`: nothing carries out (`Ok(0)`);
/// * `fires < supply` and `deferrable` ([`fifo_carry_deferrable`]): the rest
///   carries out (`Ok(supply - fires)`).
///
/// # Errors
///
/// [`FifoCarryMismatch`] for every other pair: a signal unfired on a node no
/// pre-fire check can defer, or more fires than signals.
pub(crate) fn fifo_step_backlog(
    carried_in: u32,
    popped: u32,
    fires: u32,
    deferrable: bool,
) -> Result<u32, FifoCarryMismatch> {
    let clamp =
        u32::try_from(cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP).unwrap_or(u32::MAX);
    let supply = popped.saturating_add(carried_in).min(clamp);
    match supply.checked_sub(fires) {
        Some(0) => Ok(0),
        Some(left) if deferrable => Ok(left),
        _ => Err(FifoCarryMismatch { supply, fires }),
    }
}

/// PURE: what a FIFO `Data` node read through `drain` carries OUT of one
/// step, as a count: [`fifo_step_carry`]'s one frame (`0` or `1`) on
/// [`FifoDrain::Unified`] and [`FifoDrain::Unrecorded`],
/// [`fifo_step_backlog`]'s signals on [`FifoDrain::Separate`].
///
/// # Errors
///
/// The rule's [`FifoCarryMismatch`].
pub(crate) fn fifo_carry_out(
    drain: FifoDrain,
    carried_in: u32,
    popped: u32,
    fires: u32,
    deferrable: bool,
) -> Result<u32, FifoCarryMismatch> {
    match drain {
        FifoDrain::Unified | FifoDrain::Unrecorded => {
            fifo_step_carry(carried_in > 0, popped, fires, deferrable).map(u32::from)
        }
        FifoDrain::Separate => fifo_step_backlog(carried_in, popped, fires, deferrable),
    }
}

/// PURE: can a pre-fire check have stopped a FIFO `Data` node's burst below
/// the cap at this step and left a popped frame or a signal unfired? The
/// `deferrable` of [`fifo_step_carry`] and [`fifo_step_backlog`].
///
/// Where the node's drain is known (the bag states it, or a `block` or
/// `sample(N)` declaration settles it) it is the step's answer
/// ([`PreFireDeferral::step`]): its throttle window covered the step, or a
/// `block` slot was full by the bag's own record. On [`FifoDrain::Unrecorded`] (a
/// `drop_oldest` input on a bag with no stage set) a declared throttle defers
/// at any step, and a hold never does.
pub(crate) fn fifo_carry_deferrable(
    drain: FifoDrain,
    throttle_declared: bool,
    throttle_defers_now: bool,
    hold_possible_now: bool,
) -> bool {
    match drain {
        FifoDrain::Unified | FifoDrain::Separate => throttle_defers_now || hold_possible_now,
        FifoDrain::Unrecorded => throttle_declared,
    }
}

/// PURE: the frames, or signals, a FIFO `Data` node read through `drain` had
/// to fire on at a step: its pops plus what it carried in, held to the
/// scheduler's clamp on two subscribers ([`fifo_step_backlog`]).
pub(crate) fn fifo_supply(drain: FifoDrain, carried_in: u32, popped: u32) -> u32 {
    let clamp =
        u32::try_from(cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP).unwrap_or(u32::MAX);
    match drain {
        FifoDrain::Unified | FifoDrain::Unrecorded => popped.saturating_add(carried_in),
        FifoDrain::Separate => popped.saturating_add(carried_in).min(clamp),
    }
}

/// One edge's slot, bounded from below.
#[derive(Debug, Clone)]
struct SlotBound {
    consumer_node: String,
    consumer_input: String,
    depth: u64,
    /// The recorded frames' stamps, ascending, and how the consumer's body
    /// reads drain them; `None` once nothing bounds the slot: from the step
    /// after a truncated read of the input, a drain whose site the read log
    /// does not say, or, before any body read of the input is recorded, a
    /// consumer fire the bag does not show ended before the input, the slot
    /// allows for none. A resumed pass before the consumer
    /// first reads its queue empty, and a latest-value input after a consumer
    /// fire that can hide a drain of it, leave `frames` set and `queued`
    /// unknown.
    frames: Option<(Vec<u64>, BodyDrain)>,
    /// The first stamp not yet folded in.
    next_frame: usize,
    /// The fewest frames the slot can count at the start of the next step:
    /// `None` while it is unknown (a resumed pass, before the consumer first
    /// reads its queue empty, or a latest-value input after a consumer fire
    /// that can hide a drain of it, until the consumer next reads it).
    queued: Option<u64>,
    /// Drains inside the current shared clock past what the bound has
    /// counted: they took frames stamped at that clock, which count only at
    /// its last step, so they are owed against those frames there.
    owed: u64,
    /// An empty read inside the current shared clock: none of the frames
    /// stamped at that clock is counted, since nothing places them before or
    /// after the read.
    clock_frames_void: bool,
    /// Has the pass recorded a body read of the consumer's input yet?
    read_seen: bool,
    /// Is the next step the pass's first?
    first: bool,
    /// Where the consumer stopped: a stopped consumer releases its slot for
    /// good (`release_held_block_slots`).
    consumer_stop: Option<StopPoint>,
    /// Has the slot shown a release the bag does not record ([`Self::step`])?
    /// It holds nothing from then on.
    unrecorded_release: bool,
    /// The inputs the consumer's tick reads before this one.
    reads_before: ReadsBefore,
    /// How many frames one fire of the producer can send on the topic.
    producer_sends: SendsPerFire,
}

/// One slot's answer at one step ([`SlotBound::step`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct SlotStep {
    /// The bag shows the slot full at the step's pre-fire check.
    pub hold: bool,
    /// The slot showed a release the bag does not record at the step, which
    /// a slot that holds never does ([`SlotBound::step`]): it holds nothing
    /// from here on.
    pub unrecorded_release: bool,
    /// The consumer's body read the input at the step, after the producer's
    /// checks, so the slot was still armed at every check up to them.
    pub read: bool,
}

impl SlotBound {
    /// Fold in one step: whether the bag shows the slot full at the step's
    /// pre-fire check, then the step's sends and the consumer's drains. `next_clock_ns`
    /// is the next step's gating clock (`None` on the pass's last step): a
    /// frame whose stamp several steps share counts at the last of them.
    /// `producer_fired` says whether the bag records a fire of the edge's
    /// producer at the step.
    #[allow(clippy::too_many_arguments)]
    fn step(
        &mut self,
        step: u64,
        clock_ns: u64,
        next_clock_ns: Option<u64>,
        producer_fired: bool,
        fires: &[(&str, u64)],
        reads: &[RecordedRead],
        trust: RoleTrust,
    ) -> SlotStep {
        let Some((stamps, drain)) = &self.frames else {
            return SlotStep::default();
        };
        let drain = *drain;
        if self.first {
            // Frames stamped before the pass's first step are not its sends.
            self.next_frame = stamps.partition_point(|&at| at < clock_ns);
            self.first = false;
        }
        let clock_continues = next_clock_ns == Some(clock_ns);
        // A frame stamped between the step before and this one counts here.
        // On a bag the replay accepts there is none: the recording
        // consistency check refuses a frame of a graph-produced topic whose
        // stamp is no step's clock (exit 2).
        let older = stamps[self.next_frame..]
            .iter()
            .take_while(|&&at| at < clock_ns)
            .count();
        let at_clock = if clock_continues {
            0
        } else {
            stamps[self.next_frame + older..]
                .iter()
                .take_while(|&&at| at == clock_ns)
                .count()
        };
        self.next_frame += older + at_clock;
        let counted = if self.clock_frames_void {
            older
        } else {
            older + at_clock
        };
        let sent = u64::try_from(counted).unwrap_or(u64::MAX);
        let released = self
            .consumer_stop
            .is_some_and(|s| s.slots_released_after(step));
        let owed_now = if clock_continues { 0 } else { self.owed };
        let count = self
            .queued
            .map(|q| q.saturating_add(sent).saturating_sub(owed_now));
        // While it holds, a slot stops its producer at the depth. The producer
        // is checked at the decide gate (`Scheduler::decide_node`) and before
        // every fire of its burst, the first included (`Scheduler::tick_data_burst`
        // for a Data node, the catch-up loop of `Scheduler::tick_node` for a
        // `period_ms` node, `Scheduler::tick_sync_burst` for a Sync node), and
        // the check holds it while the slot
        // counts its depth (`scheduler::block::judge_slot`: `outstanding >=
        // depth`); each frame counts on the slot when it is sent
        // (`CerulionPublisher::send_counted`). A counted edge's consumer fires
        // on a later level than its producer, and a step runs its levels in
        // order, each deciding before it fires (`GraphRuntime::step_live`:
        // `run_level`, or `run_level_snapshot_phase` and then
        // `run_level_tick_phase` around a mid-level rendezvous), so no read or
        // stop of the consumer comes between the step's start and the
        // producer's first check: the count before the step's sends is at most
        // the slot's there. So a producer that fires at a step whose slot
        // already counts its depth before the step's sends was released with
        // no record, whatever the fire sends. A producer that sends at most one
        // frame per fire stops at the depth, so a slot that counts past it was
        // released too; any other producer can send several frames in one fire
        // from a slot below its depth, and its count past the depth shows
        // nothing. A slot its consumer's stop already released shows both after
        // the stop, and is skipped.
        let before_sends = self.queued.map(|q| {
            q.saturating_add(u64::try_from(older).unwrap_or(u64::MAX))
                .saturating_sub(owed_now)
        });
        let fired_at_depth = producer_fired && before_sends.is_some_and(|c| c >= self.depth);
        let past_depth =
            self.producer_sends == SendsPerFire::AtMostOne && count.is_some_and(|c| c > self.depth);
        let unrecorded_release =
            !released && !self.unrecorded_release && (fired_at_depth || past_depth);
        self.unrecorded_release |= unrecorded_release;
        let hold = !released && !self.unrecorded_release && count.is_some_and(|c| c >= self.depth);
        let mut removed = 0u64;
        let mut emptied = false;
        let mut lost = false;
        let mut body_read = false;
        for read in reads
            .iter()
            .filter(|r| r.node_id == self.consumer_node && r.input == self.consumer_input)
        {
            match read.kind {
                ReadOutcomeKind::Truncated => lost = true,
                ReadOutcomeKind::NoFrame => {
                    if believed_role(read, trust) && read.role == ReadSiteRole::Body {
                        emptied = true;
                        body_read = true;
                    }
                }
                // Minted only at a body read, on every format.
                ReadOutcomeKind::Served | ReadOutcomeKind::Held => {
                    removed = removed.saturating_add(u64::from(read.popped));
                    emptied |= drain == BodyDrain::ToEmpty;
                    body_read = true;
                }
                // A single-frame take (trace format 13) removes the frames it
                // popped and leaves the rest queued on every input, so the
                // word pays those and nothing more
                // (`CerulionSubscriber::try_receive_one`): it never empties
                // the slot, whatever the input's drain.
                ReadOutcomeKind::Taken => {
                    removed = removed.saturating_add(u64::from(read.popped));
                    body_read = true;
                }
                // Minted at both sites: a body drain only where the role says
                // so, and one whose site the bag cannot say leaves the slot
                // unbounded.
                ReadOutcomeKind::DrainedBatch | ReadOutcomeKind::Decimated => {
                    if !believed_role(read, trust) {
                        lost = true;
                    } else if read.role == ReadSiteRole::Body {
                        removed = removed.saturating_add(u64::from(read.popped));
                        emptied |= drain == BodyDrain::ToEmpty;
                        body_read = true;
                    }
                }
                ReadOutcomeKind::Producer | ReadOutcomeKind::BatchFrame => {}
            }
        }
        self.read_seen |= body_read;
        let consumer_fires = fires
            .iter()
            .filter(|(id, _)| *id == self.consumer_node)
            .count();
        // A `block` input is read only by its consumer's tick, which records
        // the read unless its receive fails. A latest-value read whose receive
        // fails can have popped first; a FIFO one has taken only frames too
        // short for a wire header, which leave the edge unaccounted. So a
        // consumer fire with no read of it recorded ended before the input,
        // took nothing countable from a FIFO input, or, on a latest-value
        // input, hid a drain the bag lost. A fire the bag shows ended at an
        // input the tick reads earlier drained nothing (`fires_ended_before`);
        // any other one is unexplained.
        let unexplained = !body_read
            && consumer_fires
                > fires_ended_before(
                    &self.reads_before,
                    &self.consumer_node,
                    consumer_fires,
                    reads,
                    trust,
                );
        // On a latest-value input such a drain follows the producer's checks
        // of this step, so the step keeps its count, and the slot is unknown
        // from the next step until the consumer next reads it. A body read of
        // the input empties the slot whatever such a drain took, and a FIFO
        // input drains only at the reads its consumer's body makes, so no read
        // of it there is no drain.
        let drain_unrecorded = drain == BodyDrain::ToEmpty && unexplained;
        if let Some(q) = self.queued {
            let available = q.saturating_add(sent);
            if clock_continues {
                self.queued = Some(available.saturating_sub(removed));
                self.owed = self.owed.saturating_add(removed.saturating_sub(available));
            } else {
                self.queued = Some(available.saturating_sub(owed_now).saturating_sub(removed));
                self.owed = 0;
            }
        }
        if drain_unrecorded {
            self.queued = None;
            self.owed = 0;
        }
        if emptied {
            // A body read that found the queue empty, or one that drains it
            // to its newest frame, resyncs the slot's queued count and backlog
            // to zero (`credit::CreditWord::record_drained_to_empty`). In a
            // rank's step order a producer sends before its consumer reads (a
            // counted edge's consumer fires on a later level than its producer
            // by the bag's fire records), so nothing the step sent is left,
            // and inside a shared clock none
            // of the clock's frames can be placed after the read.
            self.queued = Some(0);
            self.owed = 0;
            self.clock_frames_void = clock_continues;
        } else if !clock_continues {
            self.clock_frames_void = false;
        }
        // Before the bag records any body read of the input, an unexplained
        // fire is one the read log may not record the input's reads of at
        // all, so the slot allows for none.
        if lost || (unexplained && !self.read_seen) {
            self.frames = None;
        }
        SlotStep {
            hold,
            unrecorded_release,
            read: body_read,
        }
    }
}

/// PURE: how many of a `block` consumer's `fires` at a step the bag shows
/// ended before its tick reached the input, from the step's `reads` of the
/// inputs `before` names ([`ViewedInput`]). A believed body read of one that
/// served nothing ends the fire that made it: a `NoFrame`, and on a trigger
/// input a `Decimated` read too. A fire reads each such input once, through a
/// read that records each call, or a context input frozen at the step's
/// boundary serves its one record to every fire of the step. So a context
/// input whose only record at the step is a believed body `NoFrame` ended
/// every fire there (all `fires`), and otherwise each empty read is one fire
/// that ended there. Where the count reaches the step's fires, none of them
/// read the input. A consumer whose tick replay cannot know shows none.
/// `reads` holds one entry per read, a folded run expanded.
fn fires_ended_before(
    before: &ReadsBefore,
    consumer: &str,
    fires: usize,
    reads: &[RecordedRead],
    trust: RoleTrust,
) -> usize {
    let ReadsBefore::Known(inputs) = before else {
        return 0;
    };
    let mut ended = 0;
    for viewed in inputs {
        let (name, trigger) = match viewed {
            ViewedInput::Trigger(name) => (name, true),
            ViewedInput::Context(name) => (name, false),
        };
        let mut recorded = 0;
        let mut empty = 0;
        for read in reads.iter().filter(|r| {
            r.node_id == consumer && r.input == *name && r.kind != ReadOutcomeKind::Producer
        }) {
            recorded += 1;
            let served_nothing = read.kind == ReadOutcomeKind::NoFrame
                || (trigger && read.kind == ReadOutcomeKind::Decimated);
            if served_nothing && believed_role(read, trust) && read.role == ReadSiteRole::Body {
                empty += 1;
            }
        }
        if !trigger && recorded == 1 && empty == 1 {
            return fires;
        }
        ended += empty;
    }
    ended
}

/// What a node's pre-fire check can have done at a step ([`PreFireDeferral::step`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct StepDeferral {
    /// The throttle window covered the step.
    pub throttle_defers: bool,
    /// A `block` slot was full by the bag's own record.
    pub hold_possible: bool,
}

/// PURE state: whether a node's pre-fire check can have deferred its fire at
/// each step of a pass, read off the recording alone. The FIFO rule reads both
/// halves; the Period and Sync rules read the hold (the Period rule reads no
/// throttle, which `#[cerulion_node]` refuses on a `period_ms` node, and a
/// throttle stands the Sync rule's owed-fire arm down
/// ([`StandDownReason::SuppressibleFire`])). A Period node's check runs
/// at the decide gate and again before each catch-up fire, a Sync node's at
/// the decide gate and before each aligned set it fires; a Period fire's
/// instant is its deadline, not the step's clock, but the hold half reads only
/// the slot, whose frames carry the step's clock, so the count is the step's
/// either way.
///
/// Every check of a Data node's step runs at the step's gating clock, which
/// every fire of the step records (`FireKind::Data` takes `current_time_ns`
/// as its `fire_time_ns`): once at the decide gate (`Scheduler::decide_node`,
/// before any trigger policy) and once before every fire of the burst,
/// after its refill (`Scheduler::tick_data_burst`). Two checks can defer it:
///
/// * The node's `throttle_ms`, judged EXACTLY by the predicate the live check
///   calls ([`throttle_defers`], strict: a gap of exactly the throttle fires)
///   on the node's fire count and last fire instant: at the decide gate those
///   of its fires before the step, and before a further fire those after the
///   step's own fires, which is how a throttled node fires at most once per
///   step. On a resumed pass the node's fires before the anchor are not
///   recorded, and the last of them is at or before the pass's first step, so
///   until its first fire in the pass the throttle can defer only while the
///   current step's clock is within one throttle of the first step's clock.
/// * A `block` edge ([`BlockHoldEdge`]), which holds the node while its slot
///   counts `depth` frames (`scheduler::block::judge_slot`: `outstanding >=
///   depth`). The recording keeps neither the slot nor its reading, so the
///   rule counts the slot from the bag, and the count stays at or below the
///   slot's: a step is excused only where that count reaches `depth`, and an
///   under-count only convicts. The count after the step before, plus every
///   frame the bag records on the topic at the step ([`SlotRecord::Counted`]),
///   with none of the step's drains: in a rank's step order a producer sends
///   before its consumer reads, since a `block` edge is counted only where the
///   bag's fire records put its consumer on a later level than its producer
///   (any other is [`SlotRecord::Unaccounted`]). A frame whose stamp several steps share counts
///   at the last of them, and a drain at an earlier one is owed against it
///   there. Each send counts one frame (`CerulionPublisher::record_block_published`),
///   and each frame the consumer's body subscriber drains takes one off
///   (`CerulionSubscriber::record_block_drained`). The frames a body read
///   removes are its `popped`: a `Served` or `Held` read is minted only at a
///   body site on every format ([`is_body_read`]), and a `DrainedBatch` or
///   `Decimated` read, minted at both sites, is a body read where its role is
///   believed and says so. A body read that finds the queue empty, where its
///   role is believed, or any body read of an input that drains to its newest
///   frame ([`BodyDrain::ToEmpty`]), leaves the slot empty, and inside a
///   shared clock none of that clock's frames is counted. A consumer's stop
///   releases its slot for good, so from the step after it the edge holds
///   nothing: a fatal error, or a poisoned entry, whose node keeps firing
///   with its tick skipped ([`StopPoint::slots_released_after`]); the
///   consecutive-panic breaker releases none. While a slot holds, the check
///   stops the producer at its depth before each of its fires, so a producer
///   that fires at a step whose slot already counts its depth before the
///   step's sends was released with no record. A producer whose info says it
///   sends at most one frame per fire ([`SendsPerFire::AtMostOne`]) never
///   takes a slot that holds past its depth either, so its count past the
///   depth is a release too; any other producer can send several frames in
///   one fire from a slot below its depth. From the step of such a release
///   the slot holds nothing, and a step only it excused since its consumer
///   last read it is voided ([`PendingExcuse::settle`]), a finding that says
///   why ([`FindingCaveat::UnrecordedRelease`]). A slot its consumer's stop already
///   released shows both after the stop, and is not held to them.
///   Where the bag cannot account for every frame sent or drained,
///   the edge explains no step: an unaccounted record
///   ([`SlotRecord::Unaccounted`], which an input that sets
///   `block_timeout_ms` always gives, since its release forgives the slot's
///   frames with no record, one whose `block` policy and depth the bag does
///   not pin, one whose producer the bag shows sending more frames at a stamp
///   than it fired there, at a step the trace proves other than one that shares
///   the clock of a last step it does not, and every edge of a bag whose trace
///   does not hold its node stops); on the consumer's input, from the step
///   after a truncated read stream's marker, a drain whose site the read log
///   does not say, or, before any body read of the input is recorded, a
///   consumer fire the bag does not show ended before the input; and on a
///   latest-value input, from the step after a consumer
///   fire that can hide a drain of it through the step at which the consumer
///   next reads it. Such an input is read only by its consumer's tick, which
///   records the read unless its receive fails, and a read whose receive
///   fails can have popped first, so a fire with no read of it recorded can
///   hide a drain unless the bag shows the tick ended at an input it reads
///   earlier ([`ReadsBefore`]). A FIFO input drains only at its consumer's
///   recorded reads: a FIFO read records the frame it takes before its view
///   checks the frame, and one whose receive fails has taken only frames too
///   short for a wire header, whose stamps the bag cannot read, so their edge
///   is unaccounted; a fire with no read of the input recorded drains nothing. A
///   resumed pass does not know what the slot held at its anchor,
///   so the edge explains no step until the consumer first reads its queue
///   empty. Frames stamped before the pass's first step are not its sends.
#[derive(Debug, Clone)]
pub(crate) struct PreFireDeferral {
    node_id: String,
    throttle_ns: Option<u64>,
    prior_fires: u64,
    last_fire_ns: u64,
    resumed: bool,
    first_clock_ns: Option<u64>,
    slots: Vec<SlotBound>,
    /// Each slot's answer at the last step folded in, in slot order.
    slot_steps: Vec<SlotStep>,
}

impl PreFireDeferral {
    /// The bounds of `node` at the start of a pass (`resumed` when it begins
    /// at a checkpoint), with the stops of the pass's nodes.
    pub(crate) fn new(node: &NodeDecl, resumed: bool, stops: &PassStops) -> Self {
        let slots = node
            .may_be_held_by
            .edges()
            .iter()
            .map(|edge| SlotBound {
                consumer_node: edge.consumer_node.clone(),
                consumer_input: edge.consumer_input.clone(),
                depth: edge.depth,
                frames: match &edge.record {
                    SlotRecord::Counted {
                        frame_stamps,
                        drain,
                    } => Some((frame_stamps.clone(), *drain)),
                    SlotRecord::Unaccounted => None,
                },
                next_frame: 0,
                queued: (!resumed).then_some(0),
                owed: 0,
                clock_frames_void: false,
                read_seen: false,
                first: true,
                consumer_stop: stops.stop_point(&edge.consumer_node),
                unrecorded_release: false,
                reads_before: edge.reads_before.clone(),
                producer_sends: edge.producer_sends,
            })
            .collect::<Vec<_>>();
        let slot_steps = vec![SlotStep::default(); slots.len()];
        Self {
            node_id: node.node_id.clone(),
            throttle_ns: node.throttle_ns,
            prior_fires: 0,
            last_fire_ns: 0,
            resumed,
            first_clock_ns: None,
            slots,
            slot_steps,
        }
    }

    /// Each slot's answer at the last step folded in ([`Self::step`]), in the
    /// order of the node's [`BlockHoldEdges`].
    pub(crate) fn slot_steps(&self) -> &[SlotStep] {
        &self.slot_steps
    }

    /// Whether the throttle and a hold can have deferred the node at `step`,
    /// whose gating clock is `clock_ns` (and the next step's
    /// `next_clock_ns`, `None` on the pass's last), from the step's `fires`
    /// (every fire of the rank, `(node, fire instant)`) and `reads`; then the
    /// step is folded in.
    pub(crate) fn step(
        &mut self,
        step: u64,
        clock_ns: u64,
        next_clock_ns: Option<u64>,
        fires: &[(&str, u64)],
        reads: &[RecordedRead],
        trust: RoleTrust,
    ) -> StepDeferral {
        let first_clock_ns = *self.first_clock_ns.get_or_insert(clock_ns);
        let own: Vec<u64> = fires
            .iter()
            .filter(|(id, _)| *id == self.node_id)
            .map(|&(_, at)| at)
            .collect();
        let own_count = u64::try_from(own.len()).unwrap_or(u64::MAX);
        let throttle = self.throttle_ns.is_some_and(|throttle_ns| {
            let before_anchor = self.resumed
                && self.prior_fires == 0
                && throttle_defers(1, clock_ns, first_clock_ns, throttle_ns);
            before_anchor
                || throttle_defers(self.prior_fires, clock_ns, self.last_fire_ns, throttle_ns)
                || own.last().is_some_and(|&last| {
                    throttle_defers(
                        self.prior_fires.saturating_add(own_count),
                        clock_ns,
                        last,
                        throttle_ns,
                    )
                })
        });
        self.prior_fires = self.prior_fires.saturating_add(own_count);
        if let Some(&last) = own.last() {
            self.last_fire_ns = last;
        }
        let mut hold = false;
        let fired = !own.is_empty();
        for (slot, answer) in self.slots.iter_mut().zip(self.slot_steps.iter_mut()) {
            *answer = slot.step(step, clock_ns, next_clock_ns, fired, fires, reads, trust);
            hold |= answer.hold;
        }
        StepDeferral {
            throttle_defers: throttle,
            hold_possible: hold,
        }
    }
}

/// The gating clock of the step after `steps[at]`, `None` after the last:
/// what [`PreFireDeferral`] needs to place a frame several steps' clocks
/// share.
fn next_clock_ns(steps: &[RecordedStep], at: usize) -> Option<u64> {
    steps.get(at + 1).map(|s| s.clock_ns)
}

/// Every fire of `step`, as `(node, fire instant)`: what [`PreFireDeferral`]
/// folds.
fn step_fire_instants(step: &RecordedStep) -> Vec<(&str, u64)> {
    step.fires
        .iter()
        .map(|f| (f.node_id.as_str(), f.fire_time_ns))
        .collect()
}

/// One step of a FIFO `Data` node's carry rule ([`FifoCarry::step`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FifoStep {
    /// The frames, or signals, the step had to fire on ([`fifo_supply`]).
    pub supply: u32,
    /// Could a `block` slot have held the node at the step?
    pub hold_possible: bool,
    /// What the step carries out, or the mismatch no carry explains.
    pub outcome: Result<u32, FifoCarryMismatch>,
    /// An earlier step's excuse that this step voids: every slot whose hold
    /// excused it showed a release by here ([`SlotBound::step`]), with no read
    /// by its consumer since.
    pub voided: Option<VoidedExcuse>,
}

/// A step a hold excused, voided by a later step by which every slot that
/// held there showed a release ([`FifoStep::voided`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct VoidedExcuse {
    /// The excused step.
    pub step: u64,
    /// The frames, or signals, it had to fire on.
    pub supply: u32,
    /// The step at which the last of those slots showed its release.
    pub release_step: u64,
}

/// A step only a hold excused, with the slots that held there, until one of
/// their consumers reads, which shows its slot armed at the step, or every one
/// of them shows a release first, which voids it. Two excuses whose slots are
/// the same settle together, so only the earlier is kept ([`Self::settle`]).
/// The FIFO, `period_ms` and Sync rules each keep their own list.
#[derive(Debug, Clone, PartialEq, Eq)]
struct PendingExcuse {
    step: u64,
    supply: u32,
    slots: Vec<usize>,
}

impl PendingExcuse {
    /// `step`, which only a hold excused, with the `supply` it had to fire
    /// on, waiting on the slots whose answer at the step held (`slots`,
    /// [`PreFireDeferral::slot_steps`]).
    fn held(step: u64, supply: u32, slots: &[SlotStep]) -> Self {
        Self {
            step,
            supply,
            slots: (0..slots.len()).filter(|&i| slots[i].hold).collect(),
        }
    }

    /// The earliest of the `pending` excuses that the last step's slot answers
    /// (`slots`, at `step`) void: every slot that vouches for it shows a
    /// release with no record there. It changes nothing: [`Self::settle`] voids
    /// the same excuse, then confirms and drops the rest. A slot that holds at
    /// a step shows no release there ([`SlotBound::step`]), so the step's own
    /// excuse is never voided at that step, and a rule can ask this before it
    /// judges the step.
    fn voided(pending: &[Self], slots: &[SlotStep], step: u64) -> Option<VoidedExcuse> {
        pending
            .iter()
            .find(|e| e.slots.iter().all(|&i| slots[i].unrecorded_release))
            .map(|e| VoidedExcuse {
                step: e.step,
                supply: e.supply,
                release_step: step,
            })
    }

    /// Settle the `pending` excuses on the last step's slot answers (`slots`,
    /// at `step`): a slot that showed a release stops vouching for each, and
    /// the earliest one no slot vouches for any more is voided; then a
    /// consumer's read confirms every excuse its slot gave, since its slot was
    /// armed at each of those checks.
    ///
    /// Excuses with the same slots meet the same releases and the same reads,
    /// and only the earliest of them can be voided, so only the earliest is
    /// kept: the pending list holds at most one excuse per set of slots, and a
    /// hold of any length costs the same per step.
    fn settle(pending: &mut Vec<Self>, slots: &[SlotStep], step: u64) -> Option<VoidedExcuse> {
        for excuse in pending.iter_mut() {
            excuse.slots.retain(|&i| !slots[i].unrecorded_release);
        }
        let mut at = 0;
        while at < pending.len() {
            if pending[..at].iter().any(|e| e.slots == pending[at].slots) {
                pending.remove(at);
            } else {
                at += 1;
            }
        }
        let voided = pending
            .iter()
            .find(|e| e.slots.is_empty())
            .map(|e| VoidedExcuse {
                step: e.step,
                supply: e.supply,
                release_step: step,
            });
        pending.retain(|e| !e.slots.is_empty() && !e.slots.iter().any(|&i| slots[i].read));
        voided
    }
}

/// PURE state: one FIFO `Data` node's carry rule across the steps of a pass,
/// the ONE walk [`verify_fifo`] and the replay's trailing-refill plan share.
///
/// A node a `block` edge across ranks holds ([`NodeDecl::held_across_ranks`])
/// is deferrable at every step, whatever its drain: the edge's credit word
/// can stop its burst at any step with no record in the bag. Only the refill
/// plan walks such a node, since [`verify_fifo`] stands it down first.
#[derive(Debug, Clone)]
pub(crate) struct FifoCarry {
    drain: FifoDrain,
    throttle_declared: bool,
    held_across_ranks: bool,
    deferral: PreFireDeferral,
    carried: u32,
    first: bool,
    resumed: bool,
    pending: Vec<PendingExcuse>,
}

impl FifoCarry {
    /// The rule for `node` read through `drain`, at the start of a pass, with
    /// the stops of the pass's nodes.
    pub(crate) fn new(node: &NodeDecl, drain: FifoDrain, resumed: bool, stops: &PassStops) -> Self {
        Self {
            drain,
            throttle_declared: node.throttle_ns.is_some(),
            held_across_ranks: node.held_across_ranks,
            deferral: PreFireDeferral::new(node, resumed, stops),
            carried: 0,
            first: true,
            resumed,
            pending: Vec::new(),
        }
    }

    /// Judge `step`: the node `popped` frames at its trigger inputs and
    /// `fired` times; `fires` and `reads` are the whole step's, and
    /// `next_clock_ns` the next step's gating clock. A mismatch leaves
    /// nothing carried.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step(
        &mut self,
        popped: u32,
        fired: u32,
        step: u64,
        clock_ns: u64,
        next_clock_ns: Option<u64>,
        fires: &[(&str, u64)],
        reads: &[RecordedRead],
        trust: RoleTrust,
    ) -> FifoStep {
        let StepDeferral {
            throttle_defers: throttle_now,
            hold_possible: hold_now,
        } = self
            .deferral
            .step(step, clock_ns, next_clock_ns, fires, reads, trust);
        if fifo_resume_seed(self.resumed && self.first, popped, fired) {
            self.carried = self.carried.max(1);
        }
        self.first = false;
        let supply = fifo_supply(self.drain, self.carried, popped);
        let deferrable = self.held_across_ranks
            || fifo_carry_deferrable(self.drain, self.throttle_declared, throttle_now, hold_now);
        let outcome = fifo_carry_out(self.drain, self.carried, popped, fired, deferrable);
        // A step only the hold excused waits on the slots that held there. A
        // hold across ranks has no slot here, so a step it excuses waits on
        // nothing.
        let without_hold = self.held_across_ranks
            || fifo_carry_deferrable(self.drain, self.throttle_declared, throttle_now, false);
        if outcome.is_ok()
            && fifo_carry_out(self.drain, self.carried, popped, fired, without_hold).is_err()
        {
            self.pending.push(PendingExcuse::held(
                step,
                supply,
                self.deferral.slot_steps(),
            ));
        }
        self.carried = *outcome.as_ref().unwrap_or(&0);
        let voided = PendingExcuse::settle(&mut self.pending, self.deferral.slot_steps(), step);
        FifoStep {
            supply,
            hold_possible: hold_now,
            outcome,
            voided,
        }
    }

    /// Fold in `step`, which the rule cannot judge from its reads, and give
    /// the earlier held step its slot answers void, if any
    /// ([`PendingExcuse::voided`]). The rule stops at that step either way, so
    /// nothing else is carried.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn voided_at(
        &mut self,
        step: u64,
        clock_ns: u64,
        next_clock_ns: Option<u64>,
        fires: &[(&str, u64)],
        reads: &[RecordedRead],
        trust: RoleTrust,
    ) -> Option<VoidedExcuse> {
        self.deferral
            .step(step, clock_ns, next_clock_ns, fires, reads, trust);
        PendingExcuse::voided(&self.pending, self.deferral.slot_steps(), step)
    }

    /// Fold in a step the rule does not judge, so the bounds keep moving.
    pub(crate) fn skip(
        &mut self,
        step: u64,
        clock_ns: u64,
        next_clock_ns: Option<u64>,
        fires: &[(&str, u64)],
        reads: &[RecordedRead],
        trust: RoleTrust,
    ) {
        self.deferral
            .step(step, clock_ns, next_clock_ns, fires, reads, trust);
        self.first = false;
        self.carried = 0;
        self.pending.clear();
    }
}

/// One per-set `Sync` node's trailing-refill walk across a rank's recorded
/// steps. Mirrors [`FifoCarry`] for a held or capped `Sync` burst: live
/// `Scheduler::tick_sync_burst` runs `align_node_sync_heads(.., Refill)` after
/// each fire, so when a `block` slot, `throttle_ms`, or the per-step burst cap
/// defers the next set, the recording holds a post-fire drain pop that an unfed
/// replay's `tick_replay_burst` must reproduce.
#[derive(Debug, Clone)]
pub(crate) struct SyncTrailingCarry {
    node_id: String,
    trigger_inputs: Vec<String>,
    ceilings: BTreeMap<String, u32>,
    held_across_ranks: bool,
    has_non_trigger_inputs: bool,
    deferral: PreFireDeferral,
    carried: BTreeMap<String, u32>,
    first: bool,
    resumed: bool,
}

impl SyncTrailingCarry {
    /// Start a trailing-refill walk for `node` (a `TriggerDecl::Sync` node).
    pub(crate) fn new(
        node: &NodeDecl,
        trigger_inputs: &[String],
        resumed: bool,
        stops: &PassStops,
    ) -> Self {
        let ceilings = trigger_inputs
            .iter()
            .map(|inp| {
                (
                    inp.clone(),
                    u32::try_from(input_carry_ceiling(node, inp)).unwrap_or(u32::MAX),
                )
            })
            .collect();
        Self {
            node_id: node.node_id.clone(),
            trigger_inputs: trigger_inputs.to_vec(),
            ceilings,
            held_across_ranks: node.held_across_ranks,
            has_non_trigger_inputs: node.has_non_trigger_inputs,
            deferral: PreFireDeferral::new(node, resumed, stops),
            carried: BTreeMap::new(),
            first: true,
            resumed,
        }
    }

    /// Fold `step` and return `true` iff the node's recorded burst at `step`
    /// ended on a post-fire refill pop that a deferrable pre-fire check or the
    /// burst cap left unfired.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step(
        &mut self,
        fired: u32,
        step: u64,
        clock_ns: u64,
        next_clock_ns: Option<u64>,
        fires: &[(&str, u64)],
        reads: &[RecordedRead],
        trust: RoleTrust,
    ) -> bool {
        let StepDeferral {
            throttle_defers,
            hold_possible,
        } = self
            .deferral
            .step(step, clock_ns, next_clock_ns, fires, reads, trust);
        let mut pops: BTreeMap<&str, u32> = BTreeMap::new();
        for read in reads {
            if read.node_id != self.node_id
                || !self.trigger_inputs.iter().any(|inp| inp == &read.input)
            {
                continue;
            }
            match read.kind {
                ReadOutcomeKind::Truncated => {
                    self.first = false;
                    self.carried.clear();
                    return false;
                }
                ReadOutcomeKind::DrainedBatch
                    if read.popped > 0 && is_drain_site_read(read, trust) =>
                {
                    let count = pops.entry(read.input.as_str()).or_insert(0);
                    *count = count.saturating_add(1);
                }
                _ => {}
            }
        }
        let first_resumed = self.resumed && self.first;
        self.first = false;
        let mut had_refill_pop = false;
        for inp in &self.trigger_inputs {
            let popped = pops.get(inp.as_str()).copied().unwrap_or(0);
            let mut carried_in = self.carried.get(inp).copied().unwrap_or(0);
            if first_resumed && fired > popped {
                carried_in = carried_in.max(fired - popped);
            }
            let supply = carried_in.saturating_add(popped);
            let ceiling = self.ceilings.get(inp).copied().unwrap_or(u32::MAX);
            // Mirror `verify_sync`'s carry widening: on a node with a
            // non-trigger context input, a scheduled tick can return early on
            // missing context before reading its trigger heads, leaving them
            // frozen to be re-offered silently at the next boundary.
            let survivors = if self.has_non_trigger_inputs {
                supply.min(ceiling)
            } else {
                supply.saturating_sub(fired).min(ceiling)
            };
            if survivors > 0 {
                self.carried.insert(inp.clone(), survivors);
            } else {
                self.carried.remove(inp);
            }
            if popped > 0 && supply > fired {
                had_refill_pop = true;
            }
        }
        let cap =
            u32::try_from(cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP).unwrap_or(u32::MAX);
        let deferrable = self.held_across_ranks || throttle_defers || hold_possible;
        fired > 0 && had_refill_pop && (fired == cap || deferrable)
    }
}

/// PURE: does a RESUMED pass's first step of a FIFO `Data` node start with a
/// carried frame? Its recording begins after the anchor, so a frame the step
/// before it popped and left unfired has no pop record here: the first step
/// then fires exactly one more time than it pops. Only on the first step of
/// a resumed pass (`first_resumed`).
pub(crate) fn fifo_resume_seed(first_resumed: bool, popped: u32, fires: u32) -> bool {
    first_resumed && fires == popped.saturating_add(1)
}

/// The `consume = latest` data-trigger rule.
///
/// A latest node's step fires it at most once, and a step whose trigger drain
/// popped a frame fires it exactly once: the read drains the queue to its
/// newest frame, so no popped frame is owed a fire of its own. A step that
/// popped nothing may still fire once, on a frame an earlier step popped and
/// no tick read (a deferred fire, or a tick that never reached the input), so
/// it is held to the bound alone. A `throttle_ms` node may defer a step that
/// popped, so it too is held to the bound alone; the throttle rule judges its
/// spacing. The stop and read-shape handling is [`verify_fifo`]'s.
///
/// An input read through two subscribers ([`LatestDrain::Separate`]) is held
/// to the bound on every step and to the unread-frame rule instead of the
/// per-pop fire. Its drain records are the trigger subscriber's pops, which
/// include frames an earlier body read already drained, and the live step
/// mints a fire only when its probe finds a frame in the body subscriber, or,
/// on an entry that does not answer the probe, one signal per counted frame,
/// which the scheduler's `consume = latest` arm spends in one fire. That only
/// adds fires, never a second one in a step, so the bound holds for both. The
/// log records neither which kind the entry was, nor the probe's answer, nor
/// the body queue, so a pop owes no
/// fire of its own; what it does owe is that a frame the trigger drain counted
/// was taken by a read or followed by a fire ([`LatestUnread::step`]). A step
/// whose counted frames outrun what the last fire's reads took plus two
/// frames per writer still being delivered owes a fire, and one that records
/// none is a finding naming those frames ([`UnreadFrames`]). Before the node's
/// first fire in the pass, from the start or resumed, one queue of the input
/// more is excused, and the excuse is reported once per input as a judged
/// note ([`LatestBeforeFirstFireNote`]), not as a stand-down. The writers
/// are the larger of the graph's publisher cap and the writers the read log
/// names on the input ([`LatestWriters`]), and a count past what they explain
/// is convicted only when the read log names the writer of every frame
/// counted since the last fire; otherwise the step stands down
/// ([`StandDownReason::LatestWritersUnnamed`]).
///
/// On [`LatestDrain::Unrecorded`] both of those rules run, since they hold on
/// either drain, and a step that popped and did not fire, which only the
/// unified drain would owe a fire, stands down once per node
/// ([`StandDownReason::LatestDrainUnrecorded`]).
///
/// A node that produces a topic a `block` input in its own rank reads
/// ([`NodeDecl::may_be_held_by`]) can have a fire held by that edge's
/// pre-fire check after its drain popped, with no record. The first step that
/// would owe it a fire it did not record, on either drain, stands the owing
/// rule down by name ([`StandDownReason::LatestBlockHeld`]); until then both
/// rules judge it, and the one-fire bound runs throughout.
///
/// A stop reaches this rule from the re-execution, or from a checkpoint that
/// states the node stopped (`stop`). A resumed pass re-executes only the fires
/// its recording holds, so a node stopped before the pass's anchor whose stop
/// the checkpoint does not state is never stopped in it. Such a node fires
/// nothing and reads nothing in the pass while its trigger drain keeps
/// counting, so on such a pass that holds no fire of the node and no read its
/// body made (`owed_fire`, [`unfired_since_anchor`]), the rule that owes a fire
/// stands down by name instead of convicting
/// ([`StandDownReason::LatestUnfiredSinceAnchor`]): on one subscriber, once,
/// at the first step whose pop owes the node a fire, and otherwise at the
/// first step the unread-frame rule would convict. The one-fire bound runs
/// throughout. A node the checkpoint states as running is judged in full.
#[allow(clippy::too_many_arguments)]
fn verify_latest(
    node: &NodeDecl,
    steps: &[RecordedStep],
    trigger_inputs: &[String],
    block_gated: bool,
    trust: RoleTrust,
    owed_fire: OwedFire,
    stop: Option<StopPoint>,
    report: &mut RederivationReport,
) {
    if block_gated {
        report.stand_downs.push(StandDown {
            node_id: node.node_id.clone(),
            decider: Decider::LatestFire,
            reason: StandDownReason::BlockGated,
        });
        return;
    }
    let (drain, writers, depth, identity) = match node.trigger {
        TriggerDecl::DataLatest {
            drain,
            writers,
            depth,
            identity,
            ..
        } => (drain, writers, depth, identity),
        _ => (
            LatestDrain::Unified,
            None,
            0,
            EdgeIdentity::MultiWriterEdges,
        ),
    };
    // One carry per trigger input. A throttled node may defer the fire a
    // counted frame owes, so it is held to the bound alone on either drain.
    let mut unread: Option<Vec<LatestUnread>> = (drain != LatestDrain::Unified
        && node.throttle_ns.is_none())
    .then(|| trigger_inputs.iter().map(|_| LatestUnread::new()).collect());
    let mut unrecorded_noted = false;
    let mut block_noted = false;
    let mut unfired_noted = false;
    let mut excuses_noted: Vec<StandDownReason> = Vec::new();
    // The judged notes this call pushes, withdrawn by the read-log
    // stand-downs below (`withdraw_before_first_fire`).
    let note_at = report.before_first_fire.len();
    let mut before_first_fire_noted = vec![false; trigger_inputs.len()];
    let mut pops = vec![LatestStepPops::default(); trigger_inputs.len()];
    let mut writers_named = vec![LatestWriters::new(identity); trigger_inputs.len()];
    for step in steps {
        if stop.is_some_and(|s| s.is_after(step.step)) {
            if recorded_fire_after_stop(node, step, Decider::LatestFire, false, report) {
                return;
            }
            continue;
        }
        let mut popped = 0u32;
        pops.fill(LatestStepPops::default());
        for read in step.reads.iter().filter(|r| r.node_id == node.node_id) {
            let Some(idx) = trigger_inputs.iter().position(|i| *i == read.input) else {
                continue;
            };
            if unproducible_read_shape(read, trust) {
                withdraw_before_first_fire(report, note_at);
                report.stand_downs.push(StandDown {
                    node_id: node.node_id.clone(),
                    decider: Decider::LatestFire,
                    reason: StandDownReason::ImpossibleReadShape,
                });
                return;
            }
            match read.kind {
                ReadOutcomeKind::Truncated => {
                    withdraw_before_first_fire(report, note_at);
                    report.stand_downs.push(StandDown {
                        node_id: node.node_id.clone(),
                        decider: Decider::LatestFire,
                        reason: StandDownReason::TruncatedReadLog,
                    });
                    return;
                }
                ReadOutcomeKind::Decimated => {
                    withdraw_before_first_fire(report, note_at);
                    report.stand_downs.push(StandDown {
                        node_id: node.node_id.clone(),
                        decider: Decider::LatestFire,
                        reason: StandDownReason::DecimatedRead,
                    });
                    return;
                }
                ReadOutcomeKind::DrainedBatch if is_drain_site_read(read, trust) => {
                    popped = popped.saturating_add(read.popped);
                }
                _ => {}
            }
            pops[idx].add(read, trust, &mut writers_named[idx]);
        }
        let recorded = recorded_fires(step, &node.node_id, false);
        let at_stop = stop.and_then(|s| s.burst_at(step.step)).is_some();
        // A pop owes the fire only on one subscriber, and only where neither a
        // throttle nor an in-rank `block` pre-fire check can have held it.
        let pop_owes_fire = popped > 0
            && node.throttle_ns.is_none()
            && drain == LatestDrain::Unified
            && !node.may_be_held_by.any()
            && !at_stop;
        // A node the pass never ran can be one stopped before the anchor,
        // which owes no fire for a pop.
        let owes_one = match owed_fire {
            OwedFire::Judged => pop_owes_fire,
            OwedFire::StandsDown => false,
        };
        let expected = if owes_one { 1 } else { recorded.count.min(1) };
        if recorded.count != expected {
            report.findings.push(ScheduleFinding {
                node_id: node.node_id.clone(),
                step: step.step,
                decider: Decider::LatestFire,
                expected: StepFires::count(expected),
                recorded,
                unread: None,
                caveat: None,
            });
            return;
        }
        if drain == LatestDrain::Unrecorded
            && popped > 0
            && recorded.count == 0
            && node.throttle_ns.is_none()
            && !at_stop
            && !unrecorded_noted
        {
            report.stand_downs.push(StandDown {
                node_id: node.node_id.clone(),
                decider: Decider::LatestFire,
                reason: StandDownReason::LatestDrainUnrecorded,
            });
            unrecorded_noted = true;
        }
        if drain == LatestDrain::Unified
            && node.may_be_held_by.any()
            && popped > 0
            && recorded.count == 0
            && node.throttle_ns.is_none()
            && !at_stop
            && !block_noted
        {
            report.stand_downs.push(StandDown {
                node_id: node.node_id.clone(),
                decider: Decider::LatestFire,
                reason: StandDownReason::LatestBlockHeld,
            });
            block_noted = true;
        }
        match owed_fire {
            OwedFire::StandsDown if pop_owes_fire && !unfired_noted => {
                report.stand_downs.push(StandDown {
                    node_id: node.node_id.clone(),
                    decider: Decider::LatestFire,
                    reason: StandDownReason::LatestUnfiredSinceAnchor,
                });
                unfired_noted = true;
            }
            OwedFire::StandsDown | OwedFire::Judged => {}
        }
        // The stopping step's fire ends the node, so nothing it counted is
        // owed a later fire.
        if at_stop {
            continue;
        }
        let mut unbounded = None;
        if let Some(carries) = unread.as_mut() {
            for ((((carry, input), step_pops), named), noted) in carries
                .iter_mut()
                .zip(trigger_inputs)
                .zip(&pops)
                .zip(&writers_named)
                .zip(before_first_fire_noted.iter_mut())
            {
                match carry.step(
                    step.step,
                    input,
                    step_pops,
                    recorded.count > 0,
                    LatestWriterCount {
                        cap: writers,
                        named: named.count(),
                    },
                    depth,
                    node.may_be_held_by.any(),
                ) {
                    LatestUnreadVerdict::Explained => {}
                    // The rule judged the step on the allowance: a judged
                    // note, once per input, never a stand-down.
                    LatestUnreadVerdict::ExcusedBeforeFirstFire => {
                        if !*noted {
                            *noted = true;
                            report.before_first_fire.push(LatestBeforeFirstFireNote {
                                node_id: node.node_id.clone(),
                                input: input.clone(),
                            });
                        }
                    }
                    // The carry is kept and later steps are judged against
                    // it; the note, once per node and reason, says the excuse
                    // was used.
                    LatestUnreadVerdict::Excused(reason) => {
                        if !excuses_noted.contains(&reason) {
                            excuses_noted.push(reason.clone());
                            report.stand_downs.push(StandDown {
                                node_id: node.node_id.clone(),
                                decider: Decider::LatestFire,
                                reason,
                            });
                        }
                    }
                    LatestUnreadVerdict::Owed(frames) => match owed_fire {
                        OwedFire::Judged => {
                            report.findings.push(ScheduleFinding {
                                node_id: node.node_id.clone(),
                                step: step.step,
                                decider: Decider::LatestFire,
                                expected: StepFires::count(1),
                                recorded,
                                unread: Some(frames),
                                caveat: None,
                            });
                            return;
                        }
                        // A stop before the anchor owes no fire, and nothing
                        // in the pass can show the node was not stopped there.
                        OwedFire::StandsDown => {
                            unbounded = Some(StandDownReason::LatestUnfiredSinceAnchor);
                            break;
                        }
                    },
                    LatestUnreadVerdict::Unbounded(reason) => {
                        unbounded = Some(reason);
                        break;
                    }
                }
            }
        }
        if let Some(reason) = unbounded {
            report.stand_downs.push(StandDown {
                node_id: node.node_id.clone(),
                decider: Decider::LatestFire,
                reason,
            });
            unread = None;
        }
    }
}

/// Withdraw the [`LatestBeforeFirstFireNote`]s `verify_latest` pushed for a
/// node a read-log stand-down then stops the rule for.
///
/// The note says the rule judged the input on a wider allowance, and a
/// read-log stand-down says the rule declined the node, so the report keeps
/// only the stand-down, as [`withdraw_carried_heads`] does for a Sync node. A
/// finding keeps the note, and so does a stand-down that stops only the
/// unread-frame rule: the steps before it were judged on the allowance.
fn withdraw_before_first_fire(report: &mut RederivationReport, note_at: usize) {
    report.before_first_fire.truncate(note_at);
}

/// Whether the rules that owe a node a fire (the FIFO rule, the
/// `consume = latest` rules and the `Sync` owed-fire arm) judge it, or stand
/// down as unfired since the anchor ([`unfired_since_anchor`]), answered once
/// per node before any rule runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OwedFire {
    /// Every rule judges the node: a from-start pass, a node the checkpoint
    /// states as stopped or running, or a node that fires or reads in its
    /// body anywhere in the pass.
    Judged,
    /// A resumed pass whose checkpoint does not state the node's stop holds
    /// no fire of it and no read its body made, so nothing in the pass tells
    /// a node stopped before the anchor from a running node the scheduler
    /// never fired. The first step a rule that owes the node a fire would
    /// convict stands that rule down by name
    /// ([`StandDownReason::FifoUnfiredSinceAnchor`],
    /// [`StandDownReason::LatestUnfiredSinceAnchor`],
    /// [`StandDownReason::SyncUnfiredSinceAnchor`]).
    StandsDown,
}

/// PURE: the [`OwedFire`] of `node_id` on a pass that restored
/// `restore`. A resumed pass re-executes only the fires its recording holds,
/// so a node stopped before the anchor whose stop the checkpoint does not
/// state ([`PassRestore::stop_unstated`]) is never stopped in it, and only a
/// fire or a body read in the pass ([`node_ran_in_pass`]) shows the node ran.
fn unfired_since_anchor(
    restore: &PassRestore,
    node_id: &str,
    steps: &[RecordedStep],
    trust: RoleTrust,
) -> OwedFire {
    if restore.stop_unstated(node_id) && !node_ran_in_pass(node_id, steps, trust) {
        OwedFire::StandsDown
    } else {
        OwedFire::Judged
    }
}

/// Does the pass hold a fire of `node_id`, or a read its body made
/// ([`is_body_read`]), at any step? A node's body reads only inside a tick,
/// and every tick is a recorded fire, so a node with neither did not run in
/// the pass, which is what a node stopped before the pass began records.
fn node_ran_in_pass(node_id: &str, steps: &[RecordedStep], trust: RoleTrust) -> bool {
    steps.iter().any(|step| {
        step.fires.iter().any(|f| f.node_id == node_id)
            || step
                .reads
                .iter()
                .any(|r| r.node_id == node_id && is_body_read(r, trust))
    })
}

/// Was this record minted by a read the node's body made, on any input?
/// `Served`, `Held` and `Taken` are minted only there; a `NoFrame` is too, except one
/// whose believed role is [`ReadSiteRole::Drain`], an empty consult of the
/// boundary drain; a `DrainedBatch` or `Decimated` read is one only when its
/// believed role is [`ReadSiteRole::Body`], since the drain sites mint both
/// kinds. Annotations and the overflow marker read nothing.
fn is_body_read(read: &RecordedRead, trust: RoleTrust) -> bool {
    match read.kind {
        ReadOutcomeKind::Served | ReadOutcomeKind::Held | ReadOutcomeKind::Taken => true,
        ReadOutcomeKind::NoFrame => {
            !(believed_role(read, trust) && read.role == ReadSiteRole::Drain)
        }
        ReadOutcomeKind::DrainedBatch | ReadOutcomeKind::Decimated => {
            believed_role(read, trust) && read.role == ReadSiteRole::Body
        }
        ReadOutcomeKind::Truncated | ReadOutcomeKind::Producer | ReadOutcomeKind::BatchFrame => {
            false
        }
    }
}

/// One step's records on one `consume = latest` trigger input, split by the
/// site that popped them.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct LatestStepPops {
    /// Frames the drain site popped: every drain-site `DrainedBatch`
    /// ([`is_drain_site_read`]).
    drained: u32,
    /// The part of [`Self::drained`] whose read site the bag does not name:
    /// on a step the node fired, such a `DrainedBatch` can be the tick's own
    /// `try_receive`.
    unsited: u32,
    /// Frames the node body's reads took: `Served`, `Held`, `Taken` and `NoFrame`,
    /// which only a body read mints, and a `DrainedBatch` whose believed role
    /// is `Body`.
    read: u32,
    /// The newest frame a drain-site `DrainedBatch` named, by wire sequence.
    newest_seq: Option<u32>,
    /// The part of [`Self::drained`] whose writer the read log does not name
    /// ([`LatestWriters::fold`]).
    unnamed: u32,
}

impl LatestStepPops {
    /// Fold one record in, in record order, through `writers`, the input's
    /// named writers. Annotations (`Producer`, `BatchFrame`) pop nothing;
    /// `Truncated` and `Decimated` stand the rule down before this.
    fn add(&mut self, read: &RecordedRead, trust: RoleTrust, writers: &mut LatestWriters) {
        self.unnamed = self.unnamed.saturating_add(writers.fold(read, trust));
        match read.kind {
            ReadOutcomeKind::DrainedBatch if is_drain_site_read(read, trust) => {
                self.drained = self.drained.saturating_add(read.popped);
                if !believed_role(read, trust) {
                    self.unsited = self.unsited.saturating_add(read.popped);
                }
                if read.served_seq.is_some() {
                    self.newest_seq = read.served_seq;
                }
            }
            ReadOutcomeKind::DrainedBatch
            | ReadOutcomeKind::Served
            | ReadOutcomeKind::Held
            | ReadOutcomeKind::Taken
            | ReadOutcomeKind::NoFrame => {
                self.read = self.read.saturating_add(read.popped);
            }
            ReadOutcomeKind::Decimated
            | ReadOutcomeKind::Truncated
            | ReadOutcomeKind::Producer
            | ReadOutcomeKind::BatchFrame => {}
        }
    }
}

/// The writers the read log names on one `consume = latest` trigger input,
/// and the state that says whether it names the writer of each frame the
/// trigger drain counts.
///
/// A recorder stages a [`ReadOutcomeKind::Producer`] annotation before a
/// record whose writer is not the writer of its read site's open run, and the
/// annotation names the writer of every later record of that site on its
/// stage, up to the next one; a multi-writer edge annotates every record. A
/// `DrainedBatch` names the newest frame it counted, and from trace format 9
/// the `BatchFrame` records before it name each other frame, when they and
/// the read fit the read stage. A writer that published nothing the drain
/// counted contributes no counted frame, so the writers named bound the
/// writers of every counted frame the log names.
///
/// Under [`EdgeIdentity::EveryEdge`] (trace format 8 on) every edge carries
/// the annotation and a stage's runs open at its arm, and from trace format
/// 11 again at the head of every checkpoint window (the step after each step a
/// checkpoint was due at, whose boundary carries the reopen flag), so a site's
/// records before its first annotation in the pass belong to the run the pass
/// began inside: a bag that begins mid-run (a resumed pass, a ring capture)
/// below format 11 does not hold the annotation that opened it, and one at 11
/// or later that begins at a window head holds it. A pair the stage cannot admit
/// leaves the site's run on its old writer and leaves a `Truncated` marker,
/// which stands the rule down. The frames those records name, a
/// `DrainedBatch`'s newest and each `BatchFrame` before it, are that one
/// writer's, counted as one writer more than the annotations name
/// ([`Self::count`]); a writer the pass annotates later can be that writer
/// again, and counting it twice only widens the allowance. Under
/// [`EdgeIdentity::MultiWriterEdges`] a single-writer edge carries no
/// annotation, so such a record names no writer.
#[derive(Debug, Clone, PartialEq, Eq)]
struct LatestWriters {
    /// Whether a site's records before its first annotation belong to the
    /// run the pass began inside ([`EdgeIdentity::EveryEdge`]).
    inherits_runs: bool,
    /// Every writer an annotation on the input named so far in the pass.
    named: BTreeSet<u64>,
    /// Per read site, the writer of its open run: the last annotation of the
    /// site, `None` before one.
    run: [Option<u64>; 2],
    /// Per read site, the `BatchFrame` records since the site's last read
    /// whose writer its open run, or the run the pass began inside, names.
    batch_named: [u32; 2],
    /// Per read site, whether one of those `BatchFrame` records came before
    /// the site's first annotation.
    batch_inherited: [bool; 2],
    /// Whether a frame the trigger drain counted belongs to the run its site
    /// was inside when the pass began.
    inherited: bool,
}

impl LatestWriters {
    /// No writer named yet, on a read log staged under `identity`.
    fn new(identity: EdgeIdentity) -> Self {
        Self {
            inherits_runs: identity == EdgeIdentity::EveryEdge,
            named: BTreeSet::new(),
            run: [None; 2],
            batch_named: [0; 2],
            batch_inherited: [false; 2],
            inherited: false,
        }
    }

    /// How many distinct writers the read log has named on the input: the
    /// writers its annotations name, and one more once a counted frame
    /// belongs to the run the pass began inside.
    fn count(&self) -> u32 {
        u32::try_from(self.named.len())
            .unwrap_or(u32::MAX)
            .saturating_add(u32::from(self.inherited))
    }

    /// Fold one record of the input in, in record order, and answer how many
    /// of the frames it counted the read log names no writer for: on a
    /// drain-site `DrainedBatch` ([`is_drain_site_read`]), the frames it
    /// popped past the `BatchFrame` records before it and the newest frame it
    /// names itself, each counted only where its site has an open run or the
    /// site's records belong to the run the pass began inside; zero on every
    /// other record.
    fn fold(&mut self, read: &RecordedRead, trust: RoleTrust) -> u32 {
        let site = cerulion_core::read_outcome::writer_run_site(read.role);
        match read.kind {
            ReadOutcomeKind::Producer => {
                if let Some(writer) = read.writer {
                    self.named.insert(writer);
                }
                self.run[site] = read.writer;
                0
            }
            ReadOutcomeKind::BatchFrame => {
                if self.run[site].is_some() {
                    self.batch_named[site] = self.batch_named[site].saturating_add(1);
                } else if self.inherits_runs {
                    self.batch_named[site] = self.batch_named[site].saturating_add(1);
                    self.batch_inherited[site] = true;
                }
                0
            }
            ReadOutcomeKind::Served
            | ReadOutcomeKind::Held
            | ReadOutcomeKind::Taken
            | ReadOutcomeKind::NoFrame
            | ReadOutcomeKind::DrainedBatch
            | ReadOutcomeKind::Decimated
            | ReadOutcomeKind::Truncated => {
                let batch = std::mem::take(&mut self.batch_named[site]);
                let batch_inherited = std::mem::take(&mut self.batch_inherited[site]);
                if !is_drain_site_read(read, trust) {
                    return 0;
                }
                let inherited = self.run[site].is_none() && self.inherits_runs;
                let own = read.served_seq.is_some() && (self.run[site].is_some() || inherited);
                if read.popped > 0 && (batch_inherited || (own && inherited)) {
                    self.inherited = true;
                }
                read.popped
                    .saturating_sub(batch.saturating_add(u32::from(own)))
            }
        }
    }
}

/// The writers [`LatestUnread::step`] judges a count against.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct LatestWriterCount {
    /// `TriggerDecl::DataLatest::writers`: the publishers the graph
    /// provisions the topic with, `None` when nothing caps them.
    cap: Option<u32>,
    /// The distinct writers the read log has named on the input so far in
    /// the pass ([`LatestWriters::count`]).
    named: u32,
}

/// What one step of [`LatestUnread::step`] concluded.
#[derive(Debug, Clone, PartialEq, Eq)]
enum LatestUnreadVerdict {
    /// Every frame counted so far was taken by a read, or can still have been
    /// in delivery.
    Explained,
    /// The step owed the node a fire and fired nothing.
    Owed(UnreadFrames),
    /// Counted frames that a read the read log does not hold explains:
    /// before the node's first fire in the pass, up to one queue of the input
    /// past the reads and the frames in delivery
    /// ([`LatestBeforeFirstFireNote`]). The rule judged the step on that
    /// allowance and the carry stays, so a later count past it is judged as
    /// one after a fire is.
    ExcusedBeforeFirstFire,
    /// Counted frames that only a writer the read log does not name can
    /// explain ([`StandDownReason::LatestWritersUnnamed`]). The step is not
    /// convicted and the carry stays, so a later count is still judged: one
    /// past every excuse is a finding once the read log names the writer of
    /// every frame counted since the node's last fire.
    Excused(StandDownReason),
    /// Counted frames that something the bag does not record can explain
    /// on every later step too: the rule stops for the node.
    Unbounded(StandDownReason),
}

/// The unread-frame rule's state for one `consume = latest` input read
/// through two subscribers: what the trigger drain counted after the node's
/// last fire, and what that fire's reads took.
///
/// Every frame reaches both subscribers, and the node body reads only inside
/// a tick, so only at a step the node fires. A frame the trigger drain counts
/// after the last fire is therefore one of: a frame that fire's reads took
/// (it reached the body queue after that step's drain and before its read),
/// a frame an earlier read took while its writer was still handing it to the
/// trigger queue, a frame its writer is still handing to the body queue, or a
/// frame that sits unread in the body queue. A writer hands over one frame at
/// a time, so the middle two are at most one each per writer. The fourth
/// makes the live step's body probe answer that a read finds a frame, and the
/// step that counted it then fires the node. An entry that does not answer
/// the probe fires at every step whose drain counted any frame (a pre-fire
/// check aside, which [`verify_latest`] judges apart), so the rule
/// holds for it too, and judges it more leniently than one fire per counting
/// step, which the bag cannot tell it owed.
///
/// Before the node's first fire in the pass a fifth kind is possible: a frame
/// a read the read log does not hold took (the node's `init`, which runs
/// before a recording arms the read log, or a read before a resumed pass's
/// first retained step). Such a read drained the queue the node reads while
/// the copies of what it took still sat in the trigger-drain queue, so there
/// are at most as many as that queue holds: the input's declared depth per
/// writer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct LatestUnread {
    /// The node's last fire in the pass.
    last_fire: Option<u64>,
    /// Frames the trigger drain counted after it.
    counted: u64,
    /// Frames its reads took, and any read on a later step.
    read: u64,
    /// The part of [`Self::counted`] whose writer the read log does not name.
    unnamed: u64,
    /// The node has fired in the pass, so the pass holds every read that can
    /// have taken a frame counted after that fire. Until then one queue of the
    /// input past the reads and the frames in delivery is excused.
    anchored: bool,
}

impl LatestUnread {
    fn new() -> Self {
        Self {
            last_fire: None,
            counted: 0,
            read: 0,
            unnamed: 0,
            anchored: false,
        }
    }

    /// Fold one step in. `fired` is whether the recording holds a fire of
    /// the node at this step; `writers` holds `TriggerDecl::DataLatest`'s
    /// cap and the writers the read log names, and `depth` is
    /// `TriggerDecl::DataLatest`'s; `block_held` is
    /// [`BlockHoldEdges::any`] of [`NodeDecl::may_be_held_by`].
    ///
    /// A count is checked against the reads first. Past them it needs the
    /// writer count: with no cap the frames in delivery have no bound, and the
    /// rule stops for the node; with one, the writers are the larger of the
    /// cap and the writers named. Past the frames in delivery, and before the
    /// node's first fire, one queue of the input is excused. A count past all
    /// of that is owed a fire, unless an in-rank `block` hold can have held
    /// it, or a counted frame since the last fire has no named writer and can
    /// be a writer's the count leaves out.
    #[allow(clippy::too_many_arguments)]
    fn step(
        &mut self,
        step: u64,
        input: &str,
        pops: &LatestStepPops,
        fired: bool,
        writers: LatestWriterCount,
        depth: u32,
        block_held: bool,
    ) -> LatestUnreadVerdict {
        if fired {
            // The fire's read takes every frame the body queue holds, this
            // step's arrivals included, so the count starts again. A pop
            // whose site the bag does not name can be that read's.
            *self = Self {
                last_fire: Some(step),
                counted: 0,
                read: u64::from(pops.read).saturating_add(u64::from(pops.unsited)),
                unnamed: 0,
                anchored: true,
            };
            return LatestUnreadVerdict::Explained;
        }
        self.read = self.read.saturating_add(u64::from(pops.read));
        if pops.drained == 0 {
            return LatestUnreadVerdict::Explained;
        }
        self.counted = self.counted.saturating_add(u64::from(pops.drained));
        self.unnamed = self.unnamed.saturating_add(u64::from(pops.unnamed));
        if self.counted <= self.read {
            return LatestUnreadVerdict::Explained;
        }
        let Some(cap) = writers.cap else {
            return LatestUnreadVerdict::Unbounded(StandDownReason::LatestWritersUncapped);
        };
        let writers = cap.max(writers.named);
        let in_delivery = u64::from(writers).saturating_mul(2);
        let delivered = self.read.saturating_add(in_delivery);
        if self.counted <= delivered {
            return LatestUnreadVerdict::Explained;
        }
        let unlogged = if self.anchored {
            0
        } else {
            u64::from(depth).saturating_mul(u64::from(writers))
        };
        if self.counted <= delivered.saturating_add(unlogged) {
            return LatestUnreadVerdict::ExcusedBeforeFirstFire;
        }
        if block_held {
            return LatestUnreadVerdict::Unbounded(StandDownReason::LatestBlockHeld);
        }
        if self.unnamed > 0 {
            return LatestUnreadVerdict::Excused(StandDownReason::LatestWritersUnnamed);
        }
        LatestUnreadVerdict::Owed(UnreadFrames {
            input: input.to_string(),
            newest_seq: pops.newest_seq,
            last_fire: self.last_fire,
            counted: self.counted,
            read: self.read,
            in_delivery,
            unlogged,
        })
    }
}

/// Which records on a `block` edge are pops of the subscriber the credit
/// mirror is wired to.
///
/// The wire names the SITE; only the DRAIN DISCIPLINE maps a site to a PORT,
/// and the bag does not record it. But for one shape the GRAPH settles it, and
/// that shape is the primary one this verifier exists for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CreditBasis {
    /// The consumer input is a DATA-trigger input, so the discipline is
    /// SEPARATE **by construction** and only BODY-role pops touch the mirror.
    ///
    /// Two structural facts, neither of them a heuristic:
    ///
    /// 1. `NodeInfo::unifies_data_trigger` (`graph/node.rs:777-788`) unifies a
    ///    data trigger onto the body subscriber ONLY when its backpressure is
    ///    `DropOldest`. A `block` data trigger therefore NEVER unifies, so it
    ///    always gets the dedicated trigger-drain subscriber built at
    ///    `graph/runtime.rs:5540` — which receives a read-outcome STAGE but no
    ///    `register_block_probe` (that call is at `:5168`, on the node's own
    ///    body subscriber). Its pops are real pops of a real port, and that
    ///    port's queue is not what gates the producer.
    /// 2. The `CERULION_DRAIN_DISCIPLINE=separate` seam only ever forces
    ///    Unified BACK to Separate (`graph/runtime.rs:5355`), so it cannot move
    ///    a block data trigger that is already Separate. The env knob is
    ///    invisible in the bag, and here it does not need to be.
    ///
    /// So the Drain-role records on such an edge are evidence about the
    /// UNPROBED port and are ignored — not because they are untrustworthy, but
    /// because they are not about the quantity being re-derived.
    BodyOnly,
    /// Every pop-bearing record on this edge is a pop of the ONE probed
    /// subscriber, whatever role it carries.
    ///
    /// The non-trigger case is structural: a `block` input is excluded from the
    /// step-boundary snapshot (`graph/runtime.rs:11440`), it has no
    /// trigger-drain subscriber at all, and the node body reads it live through
    /// `try_view` on the probed sub. A `Period` / `External` node's input is the
    /// same shape. The per-set Sync case is the unification at
    /// `graph/runtime.rs:5683`: the boundary drain runs on the BODY subscriber,
    /// so its Drain-role pops ARE mirror decrements, and a second `try_view` in
    /// one tick adds a Body-role pop of the same port.
    AllPops,
    /// The graph does not settle it and the record stream does not either.
    Undecidable,
}

/// Which [`CreditBasis`] this edge takes, from the consumer's DECLARED trigger.
///
/// # The Sync fork is genuinely undecidable, and this is where that is said
///
/// A Sync trigger input is per-set (UNIFIED onto the probed body subscriber,
/// `graph/runtime.rs:5683`) or LEGACY (its own dedicated, UNPROBED drain
/// subscriber, `:5791`), and `per_set_capable` (`:5587`) is
/// `supports_sync_head_ops && unifies_trigger_drain && !force_separate_discipline`.
/// None of those three terms is recoverable from a bag:
///
/// * `supports_sync_head_ops` is SYMBOL PRESENCE on the loaded entry
///   (`graph/node.rs:5617` — `self.sync_head_op_ffi.is_some()`), and that export
///   is **additive with no ABI bump** (`graph/node.rs:3917`). A cdylib without
///   it is WARNED, never refused (`graph/runtime.rs:5590-5599`), so a
///   `trace_format` 5 bag really can carry a legacy-Sync node. `ClosureNodeEntry`
///   returns `false` outright (`graph/node.rs:2950`).
/// * `force_separate_discipline` is an env knob that is not in the manifest.
///
/// Summing both roles is exact under per-set and DOUBLE-COUNTS under legacy —
/// iceoryx2 delivers each frame to both ports — which can push `drained` past
/// `published` and manufacture a false UNDER-run. Counting body-only is exact
/// under legacy and drops the boundary drain (most of the credit) under
/// per-set, manufacturing a false OVER-run. Both are reachable, so a Sync edge
/// whose stream shows pops under BOTH roles is [`CreditBasis::Undecidable`].
///
/// It costs little in practice: a per-set Sync body read is served from the
/// FROZEN slot and records NOTHING, so the ordinary per-set stream is
/// drain-only and is still counted exactly. Only the second-`try_view`-in-one-
/// tick shape declines.
fn credit_basis(nodes: &[NodeDecl], edge: &BlockEdgeObservation) -> CreditBasis {
    let Some(node) = nodes.iter().find(|n| n.node_id == edge.consumer_node) else {
        // No declaration ⇒ no discipline ⇒ no basis. Guessing here would be a
        // guess about which PORT the pops came from.
        return CreditBasis::Undecidable;
    };
    match &node.trigger {
        TriggerDecl::Data { trigger_inputs, .. }
        | TriggerDecl::DataLatest { trigger_inputs, .. }
            if trigger_inputs.contains(&edge.consumer_input) =>
        {
            CreditBasis::BodyOnly
        }
        TriggerDecl::Sync { trigger_inputs, .. }
            if trigger_inputs.contains(&edge.consumer_input) =>
        {
            CreditBasis::Undecidable
        }
        // Capture-time matching builds ONLY on a per-set Sync node
        // (`graph/sync_capture.rs` refuses it otherwise), so its trigger
        // drain is unified onto the probed body subscriber and both roles'
        // pops are pops of that one port. The legacy reading does not exist
        // for it, so there is no fork to decline.
        TriggerDecl::SyncOnCaptureTime { trigger_inputs }
            if trigger_inputs.contains(&edge.consumer_input) =>
        {
            CreditBasis::AllPops
        }
        // A non-trigger input of ANY node, and every input of a Period /
        // External / Unmodelled node: one probed subscriber, no drain sub.
        _ => CreditBasis::AllPops,
    }
}

/// Re-derive each cross-rank `block` edge's credit conservation from the read
/// log, and report an edge whose recorded numbers no legal interleave explains.
///
/// # `drained` is a count of pops on ONE subscriber — the PROBED one
///
/// The runtime enforces `block` against `BlockDeferEdge::outstanding`
/// (`graph/runtime.rs:958-1010`): the publisher increments it once per send
/// (`register_block_outstanding`, `:5005`) and the consumer decrements it in
/// `record_block_drained` (`transport/subscriber.rs:1879`), reached from
/// `drain_samples` (`:2410`, EVERY role) and from the `try_view` live arm's
/// `drain_to_latest_with_accounting` (`:2847`, which mints `Served` /
/// `Decimated` / `NoFrame` carrying a REAL pop count). All of them run on the
/// single subscriber `register_block_probe` was installed on
/// (`graph/runtime.rs:5168`) — the node's own BODY subscriber. Re-deriving that
/// quantity therefore means summing the pops taken on THAT port, whatever KIND
/// or ROLE the record wears:
///
/// * a body `try_receive` (the accumulate-all pattern) pops it under `Body`;
/// * so does a second `try_view` in one tick, whose live arm records `Served`;
/// * and a UNIFIED per-set Sync boundary drain pops it under `Drain`, because
///   `drain_for_trigger` runs on the body subscriber (`graph/runtime.rs:5683`).
///
/// Restricting the sum to `DrainedBatch` — the pre-roles rule — loses the first
/// two: a non-trigger `block` input is excluded from the step-boundary
/// snapshot (`graph/runtime.rs:11440`), so it is read live by the body and
/// records only `Served`/`NoFrame`, and such an edge re-derives `drained == 0`
/// and reports an OVER-run the moment `published` passes `depth`. Restricting
/// it further to the DRAIN role drops the accumulate-all case too. So every
/// pop-bearing record counts.
///
/// `Producer` is excluded because its `popped` is not one — a producer
/// annotation puts the full 64-bit token in the aux slot, so the low half the
/// popped field reads is part of that token. `Truncated` is excluded because
/// its `popped` is the count of records DROPPED in a merge window.
///
/// # Which records those are is settled by the GRAPH, not by the wire
///
/// The wire names the SITE, not the PORT, and only the DRAIN DISCIPLINE maps
/// one to the other. The bag does not record the discipline — but it does carry
/// the graph, and for the shape this verifier primarily exists for the graph
/// settles it outright. See [`CreditBasis`] and [`credit_basis`]: a `block`
/// DATA-trigger input is SEPARATE by construction (`graph/node.rs:777-788`
/// unifies only `DropOldest`), so only BODY-role pops touch the mirror; a
/// non-trigger input and a `Period`/`External` node's input have no drain
/// subscriber at all, so every pop is the probed port's. Only the Sync fork is
/// genuinely undecidable, and only when its stream carries pops under BOTH
/// roles — that edge declines as
/// [`StandDownReason::UnattributableCredit`] rather than picking a reading.
///
/// This is the difference between a verifier that reports and one that
/// declines: a rule that declines EVERY mixed stream declines — by fact 1 of
/// [`CreditBasis::BodyOnly`] — every cross-rank `block` data-trigger edge
/// there is.
///
/// # The archived arm is the pre-roles rule, verbatim
///
/// On [`RoleTrust::Declined`] nothing above applies: the sum is `DrainedBatch`
/// popped and only that, exactly as before roles existed, so every archived bag
/// re-derives the number it always did. That arm keeps the two imprecisions
/// named above — a `Served`-only edge reads `drained == 0`, and under SEPARATE
/// the count is the UNPROBED port's — and they are left alone deliberately:
/// they cannot be fixed without the port evidence the bag lacks, and an
/// archived bag's numbers must never change.
fn verify_conservation(
    nodes: &[NodeDecl],
    steps: &[RecordedStep],
    block_edges: &[BlockEdgeObservation],
    trust: RoleTrust,
    report: &mut RederivationReport,
) {
    for edge in block_edges {
        // The believed arm's two per-SITE sums, kept apart so their
        // co-occurrence is visible; and the archived arm's pre-roles sum.
        let (mut drain_pops, mut body_pops, mut kind_pops) = (0u64, 0u64, 0u64);
        let mut truncated = false;
        let mut corrupt = false;
        let mut unattributable_role = false;
        for step in steps {
            for read in step
                .reads
                .iter()
                .filter(|r| r.node_id == edge.consumer_node && r.input == edge.consumer_input)
            {
                // A `(kind, role)` pair no mint site can produce is evidence
                // about the RECORDING, and this rule is about to do ARITHMETIC
                // on those very bits — a believed-`Drain` `Served` would be
                // summed as a drain pop. Asked per EDGE because conservation is
                // keyed on an edge, not on the node sweep's scope.
                if unproducible_read_shape(read, trust) {
                    corrupt = true;
                    continue;
                }
                match read.kind {
                    ReadOutcomeKind::Truncated => truncated = true,
                    // Its `popped` slot is part of the producer token.
                    ReadOutcomeKind::Producer => {}
                    // One frame of the read that follows; that read carries
                    // the pop count.
                    ReadOutcomeKind::BatchFrame => {}
                    ReadOutcomeKind::Served
                    | ReadOutcomeKind::Held
                    | ReadOutcomeKind::Taken
                    | ReadOutcomeKind::NoFrame
                    | ReadOutcomeKind::DrainedBatch
                    | ReadOutcomeKind::Decimated => {
                        if !trust.believed() {
                            if read.kind == ReadOutcomeKind::DrainedBatch {
                                kind_pops = kind_pops.saturating_add(u64::from(read.popped));
                            }
                        } else if read.popped > 0 {
                            // A record that popped NOTHING moved no credit, so
                            // it belongs to neither sum and — the reason this
                            // guard is here rather than on the match — an
                            // unattributable one cannot skew a total it does
                            // not enter. A `NoFrame` under a role nothing named
                            // must not stand a healthy edge down.
                            match read.role {
                                // The format-5 peek/head mark: a `Peek` pop is the
                                // SCHEDULER's, on the SAME port a `Drain` pop
                                // takes — the per-set matcher's R-pop runs on
                                // whichever subscriber `drain_for_trigger` does
                                // — so the two sum together. What separates
                                // them is which record NAMES THE HEAD, which is
                                // `verify_sync`'s question and not this one:
                                // here the quantity is pops on a port.
                                ReadSiteRole::Drain | ReadSiteRole::Peek => {
                                    drain_pops = drain_pops.saturating_add(u64::from(read.popped));
                                }
                                ReadSiteRole::Body => {
                                    body_pops = body_pops.saturating_add(u64::from(read.popped));
                                }
                                // An unwritten `0` on a stamped bag: the wire
                                // named no site, so this pop belongs to no port.
                                ReadSiteRole::Unstamped => unattributable_role = true,
                            }
                        }
                    }
                }
            }
        }

        // Precedence: what is known about the RECORDING outranks what is known
        // about the READ LOG, which outranks what is known about the SITES —
        // each answer is strictly stronger evidence than the next, and a
        // corrupt stream makes the other two questions moot.
        if corrupt {
            report.stand_downs.push(StandDown {
                node_id: edge.consumer_node.clone(),
                decider: Decider::BlockCredit,
                reason: StandDownReason::ImpossibleReadShape,
            });
            continue;
        }

        if truncated {
            // Every sum above is a FLOOR under truncation, and a floor on
            // `drained` makes `published - drained` a CEILING — so it can only
            // manufacture a false OVER-run, never an under-run. Declining is
            // the correct answer either way.
            report.stand_downs.push(StandDown {
                node_id: edge.consumer_node.clone(),
                decider: Decider::BlockCredit,
                reason: StandDownReason::TruncatedReadLog,
            });
            continue;
        }

        let basis = credit_basis(nodes, edge);
        // A role the wire did not NAME cannot be placed on a port by anything —
        // not by the graph, not by the stream. It is the one decline the
        // structural rule below cannot absorb, and it is only ever reachable on
        // a believed bag (an unwritten `0`).
        let role_unnamed = trust.believed() && unattributable_role;
        // …and the Sync fork, which the graph settles for every OTHER shape.
        // Only a stream that actually carries pops under BOTH roles is
        // ambiguous: one role alone is the same number under either discipline.
        let discipline_unknown = trust.believed()
            && basis == CreditBasis::Undecidable
            && drain_pops > 0
            && body_pops > 0;
        if role_unnamed || discipline_unknown {
            report.stand_downs.push(StandDown {
                node_id: edge.consumer_node.clone(),
                decider: Decider::BlockCredit,
                reason: StandDownReason::UnattributableCredit,
            });
            continue;
        }

        let drained = if trust.believed() {
            match basis {
                // The Drain-role records are the UNPROBED trigger-drain sub's;
                // they are real pops of a real port, and not of the one the
                // mirror counts.
                CreditBasis::BodyOnly => body_pops,
                // One probed port, so every pop on it is a decrement — or an
                // undecidable edge whose stream carried only ONE role, where
                // both readings give this same number.
                CreditBasis::AllPops | CreditBasis::Undecidable => {
                    drain_pops.saturating_add(body_pops)
                }
            }
        } else {
            kind_pops
        };

        if let Some(breach) = conservation_breach(edge.published_frames, drained, edge.depth) {
            report.conservation.push(ConservationFinding {
                topic: edge.topic.clone(),
                consumer_node: edge.consumer_node.clone(),
                consumer_input: edge.consumer_input.clone(),
                depth: edge.depth,
                published: edge.published_frames,
                drained,
                breach,
            });
        }
    }
}

// ---------------------------------------------------------------------------
// Oracle tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;
    /// A wall-faithful free-run epoch — the shape a per-rank controlled clock
    /// really carries (the `real_ns()` init), not a from-zero toy.
    const EPOCH: u64 = 1_700_000_000_000_000_000;

    /// One hand-written Period oracle row: `(next_fire, now, interval, cap)`
    /// against `(fire_count, first_fire, next_fire)`.
    type PeriodOracleRow = ((u64, u64, u64, u32), (u32, u64, u64));
    /// One hand-written throttle oracle row:
    /// `(prior_fires, now, last_fire, throttle)` against "defers?".
    type ThrottleOracleRow = ((u64, u64, u64, u64), bool);
    /// One hand-written conservation oracle row: `(published, drained, depth)`
    /// against the breach, if any.
    type ConservationOracleRow = ((u64, u64, u32), Option<ConservationBreach>);

    fn node(id: &str, trigger: TriggerDecl) -> NodeDecl {
        NodeDecl {
            node_id: id.to_string(),
            trigger,
            throttle_ns: None,
            // The NARROW default. Every oracle below that does not
            // specifically drive the carry widening declares a node whose
            // every wired input is trigger-marked, which is exactly the shape
            // in which a fire provably CONSUMES its heads — so their numbers
            // mean what they always meant.
            has_non_trigger_inputs: false,
            trigger_input_capacities: BTreeMap::new(),
            may_be_held_by: BlockHoldEdges::none(),
            held_across_ranks: false,
        }
    }

    fn period(interval_ns: u64, max_catchup: Option<u32>) -> TriggerDecl {
        TriggerDecl::Period {
            interval_ns,
            max_catchup,
            arm_onset: None,
        }
    }

    /// A Period node recorded under an ARMED capture plane whose first anchor
    /// is due at `first_anchor_step`; the clamp is in force from that step on.
    fn period_armed(interval_ns: u64, first_anchor_step: u64) -> TriggerDecl {
        TriggerDecl::Period {
            interval_ns,
            max_catchup: None,
            arm_onset: Some(cerulion_core::scheduler::catchup_clamp::ArmOnset {
                armed: true,
                first_anchor_step,
            }),
        }
    }

    fn fire(id: &str, at: u64) -> RecordedFire {
        RecordedFire {
            node_id: id.to_string(),
            fire_time_ns: at,
        }
    }

    fn step(step: u64, clock_ns: u64, fires: Vec<RecordedFire>) -> RecordedStep {
        RecordedStep {
            step,
            clock_ns,
            fires,
            reads: Vec::new(),
        }
    }

    fn read(
        node_id: &str,
        input: &str,
        kind: ReadOutcomeKind,
        popped: u32,
        stamp: Option<u64>,
    ) -> RecordedRead {
        RecordedRead {
            node_id: node_id.to_string(),
            input: input.to_string(),
            kind,
            served_seq: Some(1),
            popped,
            wire_stamp_ns: stamp,
            // The pre-roles default. Every oracle below drives
            // `verify` with `roles_stamped = false`, i.e. the archived-bag arm,
            // so these vectors keep meaning exactly what they meant. The
            // ROLE-STAMPED arms build their reads through `read_with_role`.
            role: ReadSiteRole::Unstamped,
            writer: None,
        }
    }

    /// A recorded read carrying a REAL read-site role — the
    /// stamped-bag half of every oracle that has one.
    fn read_with_role(
        node_id: &str,
        input: &str,
        kind: ReadOutcomeKind,
        popped: u32,
        stamp: Option<u64>,
        role: ReadSiteRole,
    ) -> RecordedRead {
        RecordedRead {
            role,
            ..read(node_id, input, kind, popped, stamp)
        }
    }

    fn inputs(names: &[&str]) -> Vec<String> {
        names.iter().map(|s| s.to_string()).collect()
    }

    /// [`verify`] for a FROM-START pass, the shape every from-start oracle
    /// below was written for, restored nothing (`PassRestore::none()`), so
    /// each of them reads exactly as it did before the gate came back.
    fn verify_unrestored(
        nodes: &[NodeDecl],
        steps: &[RecordedStep],
        block_edges: &[BlockEdgeObservation],
        trust: RoleTrust,
    ) -> RederivationReport {
        verify(
            nodes,
            steps,
            block_edges,
            trust,
            &PassRestore::none(),
            &PassStops::none(),
        )
    }

    // -- the PassRestore seed ------------------------------------------------

    /// A Sync node with ONE restored head and the fusion shape the resume
    /// arms replay: `cam` arrived before the recording's first retained step
    /// (so its head is a restored stamp with NO kind-6 record), `lidar`
    /// arrives on the first resumed step, and the recording says the node
    /// fired there. `(cam, lidar)` is the node's declared trigger pair.
    fn restored_cam_at(stamp: u64) -> PassRestore {
        let mut per_input = BTreeMap::new();
        per_input.insert("cam".to_string(), stamp);
        let mut heads = BTreeMap::new();
        heads.insert("fuse".to_string(), per_input);
        PassRestore::from_sync_heads(heads)
    }

    fn fuse_node() -> NodeDecl {
        node(
            "fuse",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )
    }

    fn drain_at(input: &str, at: u64) -> RecordedRead {
        read_with_role(
            "fuse",
            input,
            ReadOutcomeKind::DrainedBatch,
            1,
            Some(EPOCH + at),
            ReadSiteRole::Drain,
        )
    }

    /// The first resumed step: the recorded fire the restored head explains.
    fn first_resumed_step_with_lidar_at(at: u64) -> Vec<RecordedStep> {
        vec![RecordedStep {
            step: 7,
            clock_ns: EPOCH + 5 * MS,
            fires: vec![fire("fuse", EPOCH + 5 * MS)],
            reads: vec![drain_at("lidar", at)],
        }]
    }

    #[test]
    fn a_restored_sync_head_seeds_the_first_resumed_steps_transversal() {
        // THE gate, and its mutant, in one body. With the seed, `cam`'s
        // restored 1000 ms head and `lidar`'s recorded 1010 ms arrival form an
        // in-window transversal, and the recorded fire is exactly what the
        // scheduler did: CLEAN. Without it (a from-start pass, or the seed
        // dropped), `cam` has no candidate at all, arm B finds no transversal
        // for a step that fired, and a healthy resume is CONVICTED on its
        // first step: the fold over a map missing its members that the
        // `PassRestore` doc names.
        let n = fuse_node();
        let steps = first_resumed_step_with_lidar_at(1010 * MS);

        let restored = verify(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
            &restored_cam_at(EPOCH + 1000 * MS),
            &PassStops::none(),
        );
        assert!(
            restored.is_clean(),
            "the restored head is a candidate and a unit of supply: {:?}",
            restored.findings
        );
        assert!(
            restored.stand_downs.is_empty(),
            "…and nothing stood down: {:?}",
            restored.stand_downs
        );

        let bare = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(bare.findings.len(), 1, "{:?}", bare.findings);
        let f = &bare.findings[0];
        assert_eq!(f.node_id, "fuse");
        assert_eq!(f.step, 7);
        assert_eq!(f.decider, Decider::Sync);
        assert_eq!(
            f.expected,
            StepFires::none(),
            "arm B: no transversal exists without the restored head"
        );
    }

    #[test]
    fn a_restored_sync_head_is_the_g4_floor_for_the_stamps_that_follow() {
        // A restored head names a stamp the publisher's epoch had reached, so a
        // later head-naming stamp BELOW it is the same epoch reset guard g4
        // catches between two recorded heads. With the seed the regression is
        // seen and the node stands down; without it the 900 ms stamp is the
        // first floor this rule ever saw, `(900, 905)` align, and the run
        // reads clean: the difference IS the seeded floor.
        let n = fuse_node();
        let steps = vec![RecordedStep {
            step: 7,
            clock_ns: EPOCH + 5 * MS,
            fires: vec![fire("fuse", EPOCH + 5 * MS)],
            reads: vec![drain_at("cam", 900 * MS), drain_at("lidar", 905 * MS)],
        }];

        let restored = verify(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
            &restored_cam_at(EPOCH + 1000 * MS),
            &PassStops::none(),
        );
        assert_eq!(
            restored.stand_downs,
            vec![StandDown {
                node_id: "fuse".to_string(),
                decider: Decider::Sync,
                reason: StandDownReason::SyncHeadStampRegressed,
            }]
        );
        assert!(restored.is_clean(), "a stand-down is not a finding");

        let bare = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(bare.is_clean() && bare.stand_downs.is_empty(), "{bare:?}");
    }

    #[test]
    fn a_restore_naming_another_node_or_a_non_trigger_input_seeds_nothing() {
        // The seed is keyed by NODE and folded over the node's TRIGGER inputs
        // only: a restore that names a different node, or an input the
        // matcher does not align, leaves the verdict exactly the unrestored
        // one: the same arm-B finding on the same step.
        let n = fuse_node();
        let steps = first_resumed_step_with_lidar_at(1010 * MS);
        let bare = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(bare.findings.len(), 1);

        let mut other_node = BTreeMap::new();
        other_node.insert("other".to_string(), {
            let mut m = BTreeMap::new();
            m.insert("cam".to_string(), EPOCH + 1000 * MS);
            m
        });
        let mut stray_input = BTreeMap::new();
        stray_input.insert("fuse".to_string(), {
            let mut m = BTreeMap::new();
            m.insert("ctx".to_string(), EPOCH + 1000 * MS);
            m
        });
        for (label, restore) in [
            ("another node", PassRestore::from_sync_heads(other_node)),
            (
                "a non-trigger input",
                PassRestore::from_sync_heads(stray_input),
            ),
            ("nothing", PassRestore::none()),
        ] {
            let report = verify(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
                &restore,
                &PassStops::none(),
            );
            assert_eq!(
                report.findings, bare.findings,
                "a restore naming {label} must change nothing"
            );
        }
        assert_eq!(PassRestore::none(), PassRestore::default());
    }

    // -- Period ------------------------------------------------------------

    /// The MIRROR and the whole ENGINE, driven against ONE hand-written oracle
    /// in one body — the two-copies discipline made checkable: a mirror that
    /// drifted from what the engine actually applies would fail here even if
    /// each half agreed with itself.
    ///
    /// The oracle is hand-computed from the rule
    /// `crates/cerulion_core/src/scheduler/mod.rs`'s Period arm states, never from
    /// this module's own arithmetic.
    #[test]
    fn the_period_mirror_and_the_engine_answer_one_hand_oracle() {
        // (next_fire, now, interval, cap) -> (fire_count, first_fire, next_fire)
        let oracle: &[PeriodOracleRow] = &[
            // Deadline still ahead ⇒ no fire, deadline untouched.
            ((100, 90, 10, u32::MAX), (0, 0, 100)),
            // Exactly due ⇒ one fire, deadline advances one interval.
            ((100, 100, 10, u32::MAX), (1, 100, 110)),
            // 25 ns behind a 10 ns interval ⇒ 3 whole intervals past `now`.
            ((100, 125, 10, u32::MAX), (3, 100, 130)),
            // Same gap, capped at 2 ⇒ 2 fires, but the deadline STILL skips
            // ahead past `now` (the live arm's `>= cap` skip-ahead).
            ((100, 125, 10, 2), (2, 100, 130)),
            // cap == 0 ⇒ zero fires AND the skip-ahead still runs (the `>=`
            // is satisfied at zero, which a `>` version of that comparison
            // would miss). Two SCHEDULER call sites now depend on exactly this
            // reading — `reset_node` and `restore_period_schedule`'s forward arm
            // both advance a deadline with no fires — so it is a production
            // shape, not only a boundary this oracle happens to cover.
            ((100, 125, 10, 0), (0, 100, 130)),
        ];
        for &((next_fire, now, interval, cap), (fc, ff, nf)) in oracle {
            let got = period_step(next_fire, now, interval, cap);
            assert_eq!(
                got,
                PeriodStep {
                    fire_count: fc,
                    first_fire_ns: if fc == 0 && next_fire > now { 0 } else { ff },
                    next_fire_ns: nf,
                },
                "period_step({next_fire}, {now}, {interval}, {cap})"
            );
        }

        // The SAME rule through the engine: a 10 ms node on a 10 ms step grid
        // fires once per step, and the engine must agree with the mirror.
        let nodes = vec![node("ticker", period(10 * MS, None))];
        let steps = vec![
            step(0, EPOCH, vec![fire("ticker", EPOCH)]),
            step(1, EPOCH + 10 * MS, vec![fire("ticker", EPOCH + 10 * MS)]),
            step(2, EPOCH + 20 * MS, vec![fire("ticker", EPOCH + 20 * MS)]),
        ];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
        assert_eq!(report.divergence_class(), None);
        assert!(report.stand_downs.is_empty());
    }

    /// A 10 ms ticker whose 3rd fire (step 2) stopped it: steps 3 and 4 hold
    /// no fire unless `step3_fires` puts one there.
    fn stopped_ticker_steps(step3_fires: Vec<RecordedFire>) -> Vec<RecordedStep> {
        vec![
            step(0, EPOCH, vec![fire("ticker", EPOCH)]),
            step(1, EPOCH + 10 * MS, vec![fire("ticker", EPOCH + 10 * MS)]),
            step(2, EPOCH + 20 * MS, vec![fire("ticker", EPOCH + 20 * MS)]),
            step(3, EPOCH + 30 * MS, step3_fires),
            step(4, EPOCH + 40 * MS, vec![]),
        ]
    }

    /// `node_id` stopped by the FIRST fire of its burst at `step`.
    fn stopped_at(node_id: &str, step: u64) -> PassStops {
        stopped_at_fire(node_id, step, 1)
    }

    /// `node_id` stopped by a fatal error at the `fires`-th fire of its burst
    /// at `step`.
    fn stopped_at_fire(node_id: &str, step: u64, fires: u32) -> PassStops {
        let mut stops = PassStops::none();
        stops.note(node_id, step, fires, NodeStopCause::FatalError);
        stops
    }

    fn verify_with_stops(
        nodes: &[NodeDecl],
        steps: &[RecordedStep],
        stops: &PassStops,
    ) -> RederivationReport {
        verify(
            nodes,
            steps,
            &[],
            RoleTrust::Declined,
            &PassRestore::none(),
            stops,
        )
    }

    /// A node stopped at step 2 fires no more, and the verifier stops
    /// predicting there. The mutant (no stop carried) is the false finding a
    /// fatal node used to raise: step 3 expected at 30 ms, recorded nothing.
    #[test]
    fn a_period_node_stopped_by_its_fire_expects_no_later_fire() {
        let nodes = vec![node("ticker", period(10 * MS, None))];
        let steps = stopped_ticker_steps(vec![]);
        let report = verify_with_stops(&nodes, &steps, &stopped_at("ticker", 2));
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let unaware = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert_eq!(unaware.findings.len(), 1, "{:?}", unaware.findings);
        assert_eq!(unaware.findings[0].step, 3);
        assert_eq!(
            unaware.findings[0].expected,
            StepFires::at(vec![EPOCH + 30 * MS])
        );
        assert_eq!(unaware.findings[0].recorded, StepFires::none());
    }

    /// A recorded fire AFTER the stop is a finding: the re-executed node
    /// stopped, the recording kept firing.
    #[test]
    fn a_recorded_fire_after_the_stop_is_caught_and_named() {
        let nodes = vec![node("ticker", period(10 * MS, None))];
        let steps = stopped_ticker_steps(vec![fire("ticker", EPOCH + 30 * MS)]);
        let report = verify_with_stops(&nodes, &steps, &stopped_at("ticker", 2));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        let f = &report.findings[0];
        assert_eq!(f.node_id, "ticker");
        assert_eq!(f.step, 3);
        assert_eq!(f.decider, Decider::Period);
        assert_eq!(f.expected, StepFires::none());
        assert_eq!(f.recorded, StepFires::at(vec![EPOCH + 30 * MS]));
    }

    /// A fire missing BEFORE the stop is still a finding.
    #[test]
    fn a_missing_fire_before_the_stop_is_still_caught() {
        let nodes = vec![node("ticker", period(10 * MS, None))];
        let steps = vec![
            step(0, EPOCH, vec![fire("ticker", EPOCH)]),
            step(1, EPOCH + 10 * MS, vec![]),
            step(2, EPOCH + 20 * MS, vec![fire("ticker", EPOCH + 20 * MS)]),
        ];
        let report = verify_with_stops(&nodes, &steps, &stopped_at("ticker", 2));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 1);
        assert_eq!(
            report.findings[0].expected,
            StepFires::at(vec![EPOCH + 10 * MS])
        );
        assert_eq!(report.findings[0].recorded, StepFires::none());
    }

    /// A stop inside a catch-up burst: three deadlines are owed at step 1 and
    /// the 2nd fire stopped the node, so the recording holds the first two.
    /// That prefix is clean; a burst with a wrong instant, or no fire at all
    /// at the stopping step, is not.
    #[test]
    fn a_stop_inside_a_burst_accepts_only_the_burst_prefix() {
        let nodes = vec![node("ticker", period(10 * MS, None))];
        let burst = |fires: Vec<RecordedFire>| {
            vec![
                step(0, EPOCH, vec![fire("ticker", EPOCH)]),
                step(1, EPOCH + 30 * MS, fires),
                step(2, EPOCH + 40 * MS, vec![]),
            ]
        };
        let stops = stopped_at_fire("ticker", 1, 2);

        let prefix = burst(vec![
            fire("ticker", EPOCH + 10 * MS),
            fire("ticker", EPOCH + 20 * MS),
        ]);
        let report = verify_with_stops(&nodes, &prefix, &stops);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let skewed = burst(vec![
            fire("ticker", EPOCH + 10 * MS),
            fire("ticker", EPOCH + 30 * MS),
        ]);
        let report = verify_with_stops(&nodes, &skewed, &stops);
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 1);
        assert_eq!(
            report.findings[0].recorded,
            StepFires::at(vec![EPOCH + 10 * MS, EPOCH + 30 * MS])
        );

        let empty = burst(vec![]);
        let report = verify_with_stops(&nodes, &empty, &stops);
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 1);
        assert_eq!(report.findings[0].recorded, StepFires::none());
    }

    /// The recording holds all three fires of a catch-up burst, but the
    /// re-execution stopped on the FIRST and skipped the other two: the stop
    /// is at a different fire of the same burst, and that is a finding even
    /// where the node publishes nothing for the data check to catch. The
    /// mirror (recording stopped on the first, replay on the third) is one too.
    #[test]
    fn a_replay_that_stops_at_another_fire_of_the_burst_is_caught() {
        let nodes = vec![node("ticker", period(10 * MS, None))];
        let burst = |fires: Vec<RecordedFire>| {
            vec![
                step(0, EPOCH, vec![fire("ticker", EPOCH)]),
                step(1, EPOCH + 30 * MS, fires),
                step(2, EPOCH + 40 * MS, vec![]),
            ]
        };
        let all_three = burst(vec![
            fire("ticker", EPOCH + 10 * MS),
            fire("ticker", EPOCH + 20 * MS),
            fire("ticker", EPOCH + 30 * MS),
        ]);
        let report = verify_with_stops(&nodes, &all_three, &stopped_at_fire("ticker", 1, 1));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        let f = &report.findings[0];
        assert_eq!((f.step, f.decider), (1, Decider::Period));
        assert_eq!(
            f.recorded,
            StepFires::at(vec![EPOCH + 10 * MS, EPOCH + 20 * MS, EPOCH + 30 * MS])
        );

        // The control: the same recording against a replay that stopped on
        // the third fire is clean.
        let report = verify_with_stops(&nodes, &all_three, &stopped_at_fire("ticker", 1, 3));
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let first_only = burst(vec![fire("ticker", EPOCH + 10 * MS)]);
        let report = verify_with_stops(&nodes, &first_only, &stopped_at_fire("ticker", 1, 3));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 1);
        assert_eq!(
            report.findings[0].recorded,
            StepFires::at(vec![EPOCH + 10 * MS])
        );
    }

    /// The stop-step rule, on its own: the predicted burst's prefix whose
    /// length is the stopping fire's position, by count and instants.
    #[test]
    fn the_stop_step_burst_rule_matches_hand_cases() {
        let three = StepFires::at(vec![10, 20, 30]);
        let rows: &[(StepFires, u32, bool)] = &[
            (StepFires::at(vec![10]), 1, true),
            (StepFires::at(vec![10, 20]), 2, true),
            (StepFires::at(vec![10, 20, 30]), 3, true),
            (StepFires::at(vec![10, 20, 30]), 1, false),
            (StepFires::at(vec![10]), 2, false),
            (StepFires::none(), 1, false),
            (StepFires::none(), 0, false),
            (StepFires::at(vec![20]), 1, false),
            (StepFires::at(vec![10, 20, 30, 40]), 4, false),
        ];
        for (recorded, fires, want) in rows {
            assert_eq!(
                is_stop_step_burst(&three, recorded, *fires),
                *want,
                "{recorded:?} stopped at fire {fires} against {three:?}"
            );
        }
        // Count-only (a burst above the render cap): the count decides.
        assert!(is_stop_step_burst(
            &StepFires::count(40),
            &StepFires::count(7),
            7
        ));
        assert!(!is_stop_step_burst(
            &StepFires::count(40),
            &StepFires::count(7),
            8
        ));
        assert!(!is_stop_step_burst(
            &StepFires::count(40),
            &StepFires::count(41),
            41
        ));
        assert!(!is_stop_step_burst(
            &StepFires::count(40),
            &StepFires::count(0),
            0
        ));
    }

    /// The first note wins, and an unnoted node has no stop.
    #[test]
    fn pass_stops_keeps_the_first_stop_of_a_node() {
        let mut stops = PassStops::none();
        stops.note("a", 4, 2, NodeStopCause::FatalError);
        stops.note("a", 9, 1, NodeStopCause::FatalError);
        assert_eq!(
            stops.stop_point("a"),
            Some(StopPoint::InPass {
                step: 4,
                fires: 2,
                cause: NodeStopCause::FatalError,
            })
        );
        assert!(stops.contains("a"));
        assert!(!stops.contains("b"));
        assert_eq!(stops.stop_point("b"), None);
        assert_eq!(PassStops::none(), PassStops::default());
    }

    /// Both stop kinds against a hand table: a stop at the checkpoint comes
    /// before every judged step, has no stopping step and released the node's
    /// slots before it; an in-pass stop is after its own step only, carries
    /// its burst at that step alone, and releases the slots after it unless
    /// the consecutive-panic breaker made it.
    #[test]
    fn a_stop_point_answers_its_hand_table() {
        let at_anchor = StopPoint::AtAnchor { anchor_step: 3 };
        let in_pass = StopPoint::InPass {
            step: 5,
            fires: 2,
            cause: NodeStopCause::FatalError,
        };
        let breaker = StopPoint::InPass {
            step: 5,
            fires: 3,
            cause: NodeStopCause::DisabledAfterPanics,
        };
        let rows: &[(StopPoint, u64, bool, Option<u32>, bool)] = &[
            (at_anchor, 2, false, None, false),
            (at_anchor, 3, false, None, false),
            (at_anchor, 4, true, None, true),
            (at_anchor, 9, true, None, true),
            (in_pass, 4, false, None, false),
            (in_pass, 5, false, Some(2), false),
            (in_pass, 6, true, None, true),
            (breaker, 5, false, Some(3), false),
            (breaker, 6, true, None, false),
        ];
        for (stop, step, after, burst, released) in rows {
            assert_eq!(stop.is_after(*step), *after, "{stop:?} at step {step}");
            assert_eq!(stop.burst_at(*step), *burst, "{stop:?} at step {step}");
            assert_eq!(
                stop.slots_released_after(*step),
                *released,
                "{stop:?} at step {step}"
            );
        }
    }

    /// The per-step note cannot move a stop the checkpoint stated: a node
    /// seeded at the anchor keeps it whatever the pass notes later, while a
    /// node the checkpoint did not name takes its in-pass stop.
    #[test]
    fn pass_stops_seeded_at_the_anchor_are_not_renoted() {
        let mut stops = PassStops::at_anchor(3, ["sink", "relay"]);
        stops.note("sink", 4, 0, NodeStopCause::FatalError);
        stops.note("other", 6, 1, NodeStopCause::FatalError);
        let at_anchor = Some(StopPoint::AtAnchor { anchor_step: 3 });
        assert_eq!(stops.stop_point("sink"), at_anchor);
        assert_eq!(stops.stop_point("relay"), at_anchor);
        assert_eq!(
            stops.stop_point("other"),
            Some(StopPoint::InPass {
                step: 6,
                fires: 1,
                cause: NodeStopCause::FatalError,
            })
        );
        assert_eq!(PassStops::at_anchor(3, []), PassStops::none());
    }

    /// A fire position from 1.
    fn nz(n: u32) -> NonZeroU32 {
        NonZeroU32::new(n).expect("a fire position counts from 1")
    }

    /// A recorded stop against the same hand table: a stop that ends the
    /// node's fires is judged as an in-pass stop is, and a poisoned entry's
    /// stop, after which the node keeps firing, owes nothing and cuts no burst
    /// but releases the slots after it, as a fatal stop does.
    #[test]
    fn a_recorded_stop_point_answers_its_hand_table() {
        let fatal = StopPoint::Recorded {
            step: 5,
            fires: nz(2),
            cause: NodeStopCause::FatalError,
        };
        let breaker = StopPoint::Recorded {
            step: 5,
            fires: nz(3),
            cause: NodeStopCause::DisabledAfterPanics,
        };
        let poisoned = StopPoint::Recorded {
            step: 5,
            fires: nz(1),
            cause: NodeStopCause::EntryPoisoned,
        };
        let rows: &[(StopPoint, u64, bool, Option<u32>, bool)] = &[
            (fatal, 4, false, None, false),
            (fatal, 5, false, Some(2), false),
            (fatal, 6, true, None, true),
            (breaker, 5, false, Some(3), false),
            (breaker, 9, true, None, false),
            (poisoned, 4, false, None, false),
            (poisoned, 5, false, None, false),
            (poisoned, 6, false, None, true),
        ];
        for (stop, step, after, burst, released) in rows {
            assert_eq!(stop.is_after(*step), *after, "{stop:?} at step {step}");
            assert_eq!(stop.burst_at(*step), *burst, "{stop:?} at step {step}");
            assert_eq!(
                stop.slots_released_after(*step),
                *released,
                "{stop:?} at step {step}"
            );
        }
    }

    /// A recorded stop is noted like any other: the first stop of a node wins,
    /// so a node the checkpoint states keeps that stop and a later note of the
    /// same node moves nothing.
    #[test]
    fn a_recorded_stop_is_noted_first_wins() {
        let stop = |node: &str, fires: u32, cause: NodeStopCause| StepStop {
            node_id: node.to_string(),
            rank: 0,
            fires: nz(fires),
            cause,
        };
        let mut stops = PassStops::at_anchor(3, ["sink"]);
        stops.note_recorded(5, &stop("sink", 1, NodeStopCause::FatalError));
        stops.note_recorded(6, &stop("relay", 2, NodeStopCause::EntryPoisoned));
        stops.note("relay", 6, 1, NodeStopCause::FatalError);
        stops.note_recorded(8, &stop("relay", 1, NodeStopCause::FatalError));
        assert_eq!(
            stops.stop_point("sink"),
            Some(StopPoint::AtAnchor { anchor_step: 3 })
        );
        assert_eq!(
            stops.stop_point("relay"),
            Some(StopPoint::Recorded {
                step: 6,
                fires: nz(2),
                cause: NodeStopCause::EntryPoisoned,
            })
        );
        assert!(stops.contains("relay"));
    }

    /// The stop comparison at one step, against a hand table: agreement, each
    /// of the three ways to differ, and the order the first difference is
    /// taken in (recorded stops first, in trace order, then the re-executed
    /// stops the recording does not hold).
    #[test]
    fn the_first_stop_disagreement_answers_its_hand_table() {
        use NodeStopCause::{DisabledAfterPanics, EntryPoisoned, FatalError};
        let stop = |node: &str, fires: u32, cause: NodeStopCause| StepStop {
            node_id: node.to_string(),
            rank: 0,
            fires: nz(fires),
            cause,
        };
        let a1 = stop("a", 1, FatalError);
        let b2 = stop("b", 2, EntryPoisoned);
        // Agreement, in any order, and an empty step.
        assert_eq!(first_stop_disagreement(&[], &[]), None);
        assert_eq!(
            first_stop_disagreement(&[a1.clone(), b2.clone()], &[b2.clone(), a1.clone()]),
            None
        );
        // A recorded stop the re-execution did not make.
        assert_eq!(
            first_stop_disagreement(std::slice::from_ref(&a1), &[]),
            Some(StopDisagreement::NotReExecuted {
                node_id: "a".to_string(),
                rank: 0,
                recorded: (nz(1), FatalError),
            })
        );
        // A re-executed stop the recording does not hold.
        assert_eq!(
            first_stop_disagreement(&[], std::slice::from_ref(&b2)),
            Some(StopDisagreement::NotRecorded {
                node_id: "b".to_string(),
                rank: 0,
                replayed: (nz(2), EntryPoisoned),
            })
        );
        // Another fire, and another cause.
        assert_eq!(
            first_stop_disagreement(std::slice::from_ref(&a1), &[stop("a", 2, FatalError)]),
            Some(StopDisagreement::Differs {
                node_id: "a".to_string(),
                rank: 0,
                recorded: (nz(1), FatalError),
                replayed: (nz(2), FatalError),
            })
        );
        assert_eq!(
            first_stop_disagreement(
                std::slice::from_ref(&a1),
                &[stop("a", 1, DisabledAfterPanics)]
            ),
            Some(StopDisagreement::Differs {
                node_id: "a".to_string(),
                rank: 0,
                recorded: (nz(1), FatalError),
                replayed: (nz(1), DisabledAfterPanics),
            })
        );
        // Order: the recorded stops are asked first, so a missing recorded stop
        // of "b" is named before an unrecorded stop of "c" that precedes it in
        // the re-execution.
        assert_eq!(
            first_stop_disagreement(
                &[a1.clone(), b2.clone()],
                &[stop("c", 1, FatalError), a1.clone()]
            ),
            Some(StopDisagreement::NotReExecuted {
                node_id: "b".to_string(),
                rank: 0,
                recorded: (nz(2), EntryPoisoned),
            })
        );
        // Each disagreement carries the rank of the stop it names: the
        // recorded stop's, or the re-executed node's when the recording
        // holds none.
        let on_rank = |stop: StepStop, rank: u32| StepStop { rank, ..stop };
        assert_eq!(
            first_stop_disagreement(&[on_rank(a1.clone(), 3)], &[]).map(|d| d.rank()),
            Some(3)
        );
        assert_eq!(
            first_stop_disagreement(&[on_rank(a1.clone(), 3)], &[stop("a", 2, FatalError)])
                .map(|d| d.rank()),
            Some(3)
        );
        assert_eq!(
            first_stop_disagreement(&[], &[on_rank(b2.clone(), 2)]).map(|d| d.rank()),
            Some(2)
        );
        // …and among the unrecorded stops, the re-execution's order.
        assert_eq!(
            first_stop_disagreement(
                std::slice::from_ref(&a1),
                &[
                    stop("d", 1, FatalError),
                    a1.clone(),
                    stop("c", 1, FatalError)
                ]
            ),
            Some(StopDisagreement::NotRecorded {
                node_id: "d".to_string(),
                rank: 0,
                replayed: (nz(1), FatalError),
            })
        );
    }

    /// Each disagreement renders the node, both stops' positions and their
    /// causes in the node-death vocabulary.
    #[test]
    fn a_stop_disagreement_renders_each_side() {
        use NodeStopCause::{EntryPoisoned, FatalError};
        assert_eq!(
            StopDisagreement::NotReExecuted {
                node_id: "sink".to_string(),
                rank: 0,
                recorded: (nz(1), FatalError),
            }
            .to_string(),
            "the recording stops node 'sink' at its fire 1 of the step (returned_fatal_error), \
             and this re-execution does not stop it there"
        );
        assert_eq!(
            StopDisagreement::NotRecorded {
                node_id: "sink".to_string(),
                rank: 0,
                replayed: (nz(2), EntryPoisoned),
            }
            .to_string(),
            "this re-execution stops node 'sink' at its fire 2 of the step \
             (entry_poisoned_after_panic), and the recording holds no stop of it there"
        );
        assert_eq!(
            StopDisagreement::Differs {
                node_id: "sink".to_string(),
                rank: 0,
                recorded: (nz(2), FatalError),
                replayed: (nz(1), EntryPoisoned),
            }
            .to_string(),
            "the recording stops node 'sink' at its fire 2 of the step (returned_fatal_error), \
             and this re-execution stops it at its fire 1 (entry_poisoned_after_panic)"
        );
    }

    /// The checkpoint step of the resumed rule tests below: each slice
    /// begins at step 4.
    const ANCHOR_STEP: u64 = 3;

    /// `node_id` stated stopped by the checkpoint at [`ANCHOR_STEP`].
    fn stopped_at_anchor(node_id: &str) -> PassStops {
        PassStops::at_anchor(ANCHOR_STEP, [node_id])
    }

    /// A resumed pass whose checkpoint states no node's stop.
    fn resumed_unstated() -> PassRestore {
        PassRestore::from_sync_heads(BTreeMap::new())
    }

    /// A resumed pass whose checkpoint states `node_id` running.
    fn stated_running(node_id: &str) -> PassRestore {
        resumed_unstated().with_stops_stated([node_id.to_string()].into())
    }

    /// [`verify`] on a resumed pass restored with `restore`. With
    /// `Some(node)` the checkpoint states `node` stopped at [`ANCHOR_STEP`],
    /// as the engine hands it: seeded in the stops and stated in the restore.
    /// With `None` it states no stop.
    fn judge_resumed(
        nodes: &[NodeDecl],
        steps: &[RecordedStep],
        edges: &[BlockEdgeObservation],
        trust: RoleTrust,
        restore: PassRestore,
        stopped: Option<&str>,
    ) -> RederivationReport {
        match stopped {
            Some(node) => verify(
                nodes,
                steps,
                edges,
                trust,
                &restore.with_stops_stated([node.to_string()].into()),
                &stopped_at_anchor(node),
            ),
            None => verify(nodes, steps, edges, trust, &restore, &PassStops::none()),
        }
    }

    /// The `(step, decider)` of every finding in `report`.
    fn finding_steps(report: &RederivationReport) -> Vec<(u64, Decider)> {
        report
            .findings
            .iter()
            .map(|f| (f.step, f.decider))
            .collect()
    }

    /// The reason of every stand-down in `report`.
    fn stand_down_reasons(report: &RederivationReport) -> Vec<StandDownReason> {
        report
            .stand_downs
            .iter()
            .map(|sd| sd.reason.clone())
            .collect()
    }

    /// `nodes` with `node_id` held by a `block` edge across ranks, which
    /// stands its rule down.
    fn held_across_ranks(mut nodes: Vec<NodeDecl>, node_id: &str) -> Vec<NodeDecl> {
        for node in nodes.iter_mut().filter(|n| n.node_id == node_id) {
            node.held_across_ranks = true;
        }
        nodes
    }

    /// A resumed slice, steps 4 to 7, of the FIFO `Data` node `sink`: the
    /// drain pops one frame at every step, and the recording fires `sink`
    /// at `fires_at`.
    fn fifo_resumed_slice(fires_at: &[u64]) -> Vec<RecordedStep> {
        (ANCHOR_STEP + 1..ANCHOR_STEP + 5)
            .map(|n| RecordedStep {
                step: n,
                clock_ns: EPOCH + n * 10 * MS,
                fires: if fires_at.contains(&n) {
                    vec![fire("sink", EPOCH + n * 10 * MS)]
                } else {
                    vec![]
                },
                reads: vec![drained("sink", "inp", None)],
            })
            .collect()
    }

    /// A FIFO `Data` node the checkpoint states as stopped owes no fire for
    /// any pop of the resumed slice, throttled or not. Where the checkpoint
    /// states it running, the same slice convicts at its first pop, or,
    /// throttled, at the second, once the one frame a throttle may defer is
    /// held. Recorded fires after the stop are one finding expecting none, at
    /// the first of them, and an in-pass stop noted at the first resumed step
    /// with no fire, which a restore that states the stop without the seed
    /// would note, is a finding too. A `block` gate stands the node down
    /// first, stop or no stop.
    #[test]
    fn a_fifo_node_stopped_at_the_anchor_owes_no_fire_for_any_resumed_pop() {
        let mut throttled = fifo_node();
        throttled[0].throttle_ns = Some(20 * MS);
        let judge = |nodes: &[NodeDecl], steps: &[RecordedStep], stopped: Option<&str>| {
            judge_resumed(
                nodes,
                steps,
                &[],
                RoleTrust::Declined,
                resumed_unstated(),
                stopped,
            )
        };
        let quiet = fifo_resumed_slice(&[]);
        for nodes in [fifo_node(), throttled.clone()] {
            let report = judge(&nodes, &quiet, Some("sink"));
            assert_eq!(report, RederivationReport::default(), "{report:?}");
            assert_eq!(
                report,
                judge(&nodes, &quiet, Some("sink")),
                "two runs agree"
            );
        }
        let running = |nodes: &[NodeDecl]| {
            verify(
                nodes,
                &quiet,
                &[],
                RoleTrust::Declined,
                &stated_running("sink"),
                &PassStops::none(),
            )
        };
        let unaware = running(&fifo_node());
        assert_eq!(finding_steps(&unaware), vec![(4, Decider::FifoPop)]);
        assert_eq!(unaware.findings[0].expected, StepFires::count(1));
        let unaware = running(&throttled);
        assert_eq!(finding_steps(&unaware), vec![(5, Decider::FifoPop)]);
        assert_eq!(unaware.findings[0].expected, StepFires::count(2));

        let late = judge(&fifo_node(), &fifo_resumed_slice(&[6, 7]), Some("sink"));
        assert_eq!(finding_steps(&late), vec![(6, Decider::FifoPop)]);
        assert_eq!(late.findings[0].expected, StepFires::none());
        assert_eq!(late.findings[0].recorded, StepFires::count(1));

        let unseeded = verify(
            &fifo_node(),
            &quiet,
            &[],
            RoleTrust::Declined,
            &stated_running("sink"),
            &stopped_at_fire("sink", 4, 0),
        );
        assert_eq!(finding_steps(&unseeded), vec![(4, Decider::FifoPop)]);

        let gated = judge_resumed(
            &held_across_ranks(fifo_node(), "sink"),
            &quiet,
            &[],
            RoleTrust::Declined,
            resumed_unstated(),
            Some("sink"),
        );
        assert_eq!(
            stand_down_reasons(&gated),
            vec![StandDownReason::BlockGated]
        );
    }

    /// A `consume = latest` node the checkpoint states as stopped owes no fire
    /// on either drain, and the report holds nothing at all, the judged note
    /// included, because no step is judged. Where the checkpoint states the
    /// node running, the unified drain is a finding at the first pop, and on
    /// two subscribers the unread-frame rule is a finding at the seventh
    /// count; where the stop is unstated, that rule stands down by name.
    #[test]
    fn a_latest_node_stopped_at_the_anchor_owes_no_fire_on_either_drain() {
        let slice = |len: u64, fired_at: Option<u64>| -> Vec<RecordedStep> {
            (ANCHOR_STEP + 1..ANCHOR_STEP + 1 + len)
                .map(|n| latest_step(n, fired_at == Some(n), vec![counted(n as u32)]))
                .collect()
        };
        let unified = latest_node_with(LatestDrain::Unified, Some(1), LATEST_DEPTH);
        let separate = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let judge = |nodes: &[NodeDecl], steps: &[RecordedStep], stopped: Option<&str>| {
            judge_resumed(nodes, steps, &[], BELIEVED, resumed_unstated(), stopped)
        };
        for nodes in [&unified, &separate] {
            let report = judge(nodes, &slice(20, None), Some("sink"));
            assert_eq!(report, RederivationReport::default(), "{report:?}");
            let late = judge(nodes, &slice(20, Some(6)), Some("sink"));
            assert_eq!(finding_steps(&late), vec![(6, Decider::LatestFire)]);
            assert_eq!(late.findings[0].expected, StepFires::none());
        }
        let unaware = verify(
            &unified,
            &slice(4, None),
            &[],
            BELIEVED,
            &stated_running("sink"),
            &PassStops::none(),
        );
        assert_eq!(finding_steps(&unaware), vec![(4, Decider::LatestFire)]);

        let unstated = judge(&separate, &slice(20, None), None);
        assert!(unstated.is_clean(), "{:?}", unstated.findings);
        assert_eq!(
            stand_down_reasons(&unstated),
            vec![StandDownReason::LatestUnfiredSinceAnchor]
        );
        let running = verify(
            &separate,
            &slice(20, None),
            &[],
            BELIEVED,
            &stated_running("sink"),
            &PassStops::none(),
        );
        assert!(running.stand_downs.is_empty(), "{:?}", running.stand_downs);
        assert_eq!(
            finding_steps(&running),
            vec![(ANCHOR_STEP + 7, Decider::LatestFire)],
            "a node the checkpoint states running is judged in full"
        );
    }

    /// Below trace format 10 a checkpoint states only the nodes the scheduler
    /// had stopped, so one that states `ticker` stopped leaves `sink`'s stop
    /// unstated: on two subscribers the unread-frame rule stands down by name
    /// for `sink`, exactly as on a checkpoint that states no stop. The stopped
    /// `ticker` adds nothing to the report.
    #[test]
    fn stating_another_nodes_stop_leaves_a_latest_nodes_stop_unstated() {
        let steps: Vec<RecordedStep> = (ANCHOR_STEP + 1..ANCHOR_STEP + 21)
            .map(|n| latest_step(n, false, vec![counted(n as u32)]))
            .collect();
        let mut nodes = latest_node_with(LatestDrain::Separate, Some(1), 4);
        nodes.push(node("ticker", period(MS, None)));
        let report = judge_resumed(
            &nodes,
            &steps,
            &[],
            BELIEVED,
            resumed_unstated(),
            Some("ticker"),
        );
        assert!(report.is_clean(), "{:?}", report.findings);
        assert_eq!(
            report,
            RederivationReport {
                stand_downs: vec![StandDown {
                    node_id: "sink".to_string(),
                    decider: Decider::LatestFire,
                    reason: StandDownReason::LatestUnfiredSinceAnchor,
                }],
                before_first_fire: excused_before_first_fire(),
                ..RederivationReport::default()
            }
        );
    }

    /// A Sync node the checkpoint states as stopped owes no fire when its
    /// restored head and a fresh arrival align, and a recorded fire of it is
    /// a finding expecting none. Where the checkpoint states the node
    /// running, the same aligned pair is owed a fire.
    #[test]
    fn a_sync_node_stopped_at_the_anchor_owes_no_fire_on_its_restored_heads() {
        let slice = |fired: bool| {
            vec![RecordedStep {
                step: ANCHOR_STEP + 1,
                clock_ns: EPOCH + 1015 * MS,
                fires: if fired {
                    vec![fire("fuse", EPOCH + 1015 * MS)]
                } else {
                    vec![]
                },
                reads: vec![drain_at("lidar", 1010 * MS)],
            }]
        };
        let judge = |steps: &[RecordedStep], stopped: Option<&str>| {
            judge_resumed(
                &[fuse_node()],
                steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
                restored_cam_at(EPOCH + 1000 * MS),
                stopped,
            )
        };
        let seeded = judge(&slice(false), Some("fuse"));
        assert_eq!(seeded, RederivationReport::default(), "{seeded:?}");
        // Judged at no step, so not judged on carried heads either.
        let mut wide = fuse_node();
        wide.has_non_trigger_inputs = true;
        let wide = judge_resumed(
            &[wide],
            &slice(false),
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
            restored_cam_at(EPOCH + 1000 * MS),
            Some("fuse"),
        );
        assert_eq!(wide, RederivationReport::default(), "{wide:?}");
        let late = judge(&slice(true), Some("fuse"));
        assert_eq!(finding_steps(&late), vec![(ANCHOR_STEP + 1, Decider::Sync)]);
        assert_eq!(late.findings[0].expected, StepFires::none());
        let unaware = verify(
            &[fuse_node()],
            &slice(false),
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
            &restored_cam_at(EPOCH + 1000 * MS).with_stops_stated(["fuse".to_string()].into()),
            &PassStops::none(),
        );
        assert_eq!(
            finding_steps(&unaware),
            vec![(ANCHOR_STEP + 1, Decider::Sync)]
        );
        assert_eq!(unaware.findings[0].recorded, StepFires::none());
    }

    /// A Period node the checkpoint states as stopped has no phase anchor in
    /// the slice and needs none: the slice with no fire is clean where the
    /// unaware pass stands down `no_phase_anchor`, and recorded fires are one
    /// finding, at the first, with its instant. A zero interval or a `block`
    /// gate still stands the node down first.
    #[test]
    fn a_period_node_stopped_at_the_anchor_needs_no_phase_anchor() {
        let slice = |fired_at: &[u64]| -> Vec<RecordedStep> {
            (ANCHOR_STEP + 1..ANCHOR_STEP + 5)
                .map(|n| {
                    let at = EPOCH + n * 10 * MS;
                    let fires = if fired_at.contains(&n) {
                        vec![fire("ticker", at)]
                    } else {
                        vec![]
                    };
                    step(n, at, fires)
                })
                .collect()
        };
        let ticker = vec![node("ticker", period(10 * MS, None))];
        let judge = |nodes: &[NodeDecl],
                     steps: &[RecordedStep],
                     edges: &[BlockEdgeObservation],
                     stopped: Option<&str>| {
            judge_resumed(
                nodes,
                steps,
                edges,
                RoleTrust::Declined,
                resumed_unstated(),
                stopped,
            )
        };
        let seeded = judge(&ticker, &slice(&[]), &[], Some("ticker"));
        assert_eq!(seeded, RederivationReport::default(), "{seeded:?}");
        let unaware = judge(&ticker, &slice(&[]), &[], None);
        assert_eq!(
            stand_down_reasons(&unaware),
            vec![StandDownReason::NoPhaseAnchor]
        );
        let late = judge(&ticker, &slice(&[6, 7]), &[], Some("ticker"));
        assert_eq!(finding_steps(&late), vec![(6, Decider::Period)]);
        assert_eq!(late.findings[0].expected, StepFires::none());
        assert_eq!(
            late.findings[0].recorded,
            StepFires::at(vec![EPOCH + 60 * MS])
        );
        let zero = judge(
            &[node("ticker", period(0, None))],
            &slice(&[6]),
            &[],
            Some("ticker"),
        );
        assert_eq!(
            stand_down_reasons(&zero),
            vec![StandDownReason::ZeroInterval]
        );
        assert!(zero.is_clean());
        let gated = judge(
            &held_across_ranks(ticker.clone(), "ticker"),
            &slice(&[6]),
            &[],
            Some("ticker"),
        );
        assert_eq!(
            stand_down_reasons(&gated),
            vec![StandDownReason::BlockGated]
        );
        assert!(gated.is_clean());
    }

    /// The parity guard. One recording of five nodes judged twice: from its
    /// start, where the FIFO sink, the latest sink and the ticker stop on
    /// their fires at step 2, and from a checkpoint at step 3 that states
    /// those three stopped. After the stop the two passes judge nothing for
    /// them, so the two reports are equal: no finding, and the same static
    /// stand-downs for a zero-interval node and a capture-time Sync node,
    /// which neither pass judges on its own clock or wire stamps.
    #[test]
    fn a_seeded_resumed_pass_reports_what_its_from_start_pass_reports_after_the_stop() {
        let nodes = vec![
            node(
                "fifo",
                TriggerDecl::Data {
                    trigger_inputs: inputs(&["inp"]),
                    drain: FifoDrain::Unified,
                },
            ),
            node(
                "latest",
                TriggerDecl::DataLatest {
                    trigger_inputs: inputs(&["inp"]),
                    drain: LatestDrain::Unified,
                    writers: Some(1),
                    depth: LATEST_DEPTH,
                    identity: EdgeIdentity::EveryEdge,
                },
            ),
            node("ticker", period(10 * MS, None)),
            node("zero", period(0, None)),
            node(
                "fusion",
                TriggerDecl::SyncOnCaptureTime {
                    trigger_inputs: inputs(&["cam", "lidar"]),
                },
            ),
        ];
        let at = |n: u64| EPOCH + n * 10 * MS;
        let recording: Vec<RecordedStep> = (0..8u64)
            .map(|n| RecordedStep {
                step: n,
                clock_ns: at(n),
                fires: if n <= 2 {
                    vec![
                        fire("fifo", at(n)),
                        fire("latest", at(n)),
                        fire("ticker", at(n)),
                    ]
                } else {
                    vec![]
                },
                reads: vec![
                    read_with_role(
                        "fifo",
                        "inp",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        None,
                        ReadSiteRole::Drain,
                    ),
                    read_with_role(
                        "latest",
                        "inp",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        None,
                        ReadSiteRole::Drain,
                    ),
                ],
            })
            .collect();
        let mut from_start_stops = PassStops::none();
        for stopped in ["fifo", "latest", "ticker"] {
            from_start_stops.note(stopped, 2, 1, NodeStopCause::FatalError);
        }
        let from_start = verify(
            &nodes,
            &recording,
            &[],
            BELIEVED,
            &PassRestore::none(),
            &from_start_stops,
        );
        let resumed = verify(
            &nodes,
            &recording[ANCHOR_STEP as usize + 1..],
            &[],
            BELIEVED,
            &resumed_unstated()
                .with_stops_stated(["fifo", "latest", "ticker"].map(String::from).into()),
            &PassStops::at_anchor(ANCHOR_STEP, ["fifo", "latest", "ticker"]),
        );
        assert!(from_start.is_clean(), "{:?}", from_start.findings);
        assert_eq!(resumed.findings, from_start.findings);
        assert_eq!(resumed.stand_downs, from_start.stand_downs);
        assert_eq!(
            resumed
                .stand_downs
                .iter()
                .map(|sd| (sd.node_id.as_str(), sd.reason.clone()))
                .collect::<Vec<_>>(),
            vec![
                ("zero", StandDownReason::ZeroInterval),
                ("fusion", StandDownReason::CaptureTimeSync),
            ]
        );
    }

    /// The throttle rule judges a node the checkpoint states as stopped, as
    /// it judges every node: a crafted recorded fire 10 ms after another
    /// against a 20 ms cap is the same throttle finding from the start and
    /// from the checkpoint, beside the finding that a stopped node fired.
    #[test]
    fn a_stamped_stopped_nodes_throttle_rule_still_runs() {
        let mut relay = node(
            "relay",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        relay.throttle_ns = Some(20 * MS);
        let steps = vec![
            step(4, EPOCH + 40 * MS, vec![fire("relay", EPOCH + 40 * MS)]),
            step(5, EPOCH + 50 * MS, vec![fire("relay", EPOCH + 50 * MS)]),
        ];
        let throttle_findings = |report: &RederivationReport| -> Vec<u64> {
            report
                .findings
                .iter()
                .filter(|f| f.decider == Decider::Throttle)
                .map(|f| f.step)
                .collect()
        };
        let seeded = verify(
            std::slice::from_ref(&relay),
            &steps,
            &[],
            RoleTrust::Declined,
            &resumed_unstated().with_stops_stated(["relay".to_string()].into()),
            &stopped_at_anchor("relay"),
        );
        let from_start = verify_unrestored(
            std::slice::from_ref(&relay),
            &steps,
            &[],
            RoleTrust::Declined,
        );
        assert_eq!(throttle_findings(&seeded), vec![5]);
        assert_eq!(throttle_findings(&from_start), vec![5]);
        assert_eq!(
            finding_steps(&seeded)
                .into_iter()
                .filter(|(_, d)| *d == Decider::FifoPop)
                .collect::<Vec<_>>(),
            vec![(4, Decider::FifoPop)],
            "the stopped node's first recorded fire is a finding of its own"
        );
    }

    // -- a node the pass never ran, whose stop the checkpoint does not state --

    /// `sink`'s FIFO stand-down for a node the resumed pass never ran.
    fn fifo_unfired() -> StandDown {
        StandDown {
            node_id: "sink".to_string(),
            decider: Decider::FifoPop,
            reason: StandDownReason::FifoUnfiredSinceAnchor,
        }
    }

    /// `sink`'s `consume = latest` stand-down for a node the resumed pass
    /// never ran.
    fn latest_unfired() -> StandDown {
        StandDown {
            node_id: "sink".to_string(),
            decider: Decider::LatestFire,
            reason: StandDownReason::LatestUnfiredSinceAnchor,
        }
    }

    /// `fuse`'s Sync stand-down for a node the resumed pass never ran.
    fn sync_unfired() -> StandDown {
        StandDown {
            node_id: "fuse".to_string(),
            decider: Decider::Sync,
            reason: StandDownReason::SyncUnfiredSinceAnchor,
        }
    }

    /// The FIFO node `sink` on the trigger inputs `inp` and `aux`.
    fn two_input_fifo_node() -> Vec<NodeDecl> {
        vec![node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp", "aux"]),
                drain: FifoDrain::Unified,
            },
        )]
    }

    /// [`fifo_node`] under a 20 ms `throttle_ms`.
    fn throttled_fifo_node() -> Vec<NodeDecl> {
        let mut nodes = fifo_node();
        nodes[0].throttle_ns = Some(20 * MS);
        nodes
    }

    /// Steps 4 to 7 of a resumed slice in which the drain pops one frame on
    /// each of `sink`'s `inputs` at every step and the recording fires
    /// `sink` at `fires_at`.
    fn fifo_slice_on(inputs: &[&str], fires_at: &[u64]) -> Vec<RecordedStep> {
        fifo_resumed_slice(fires_at)
            .into_iter()
            .map(|mut s| {
                s.reads = inputs.iter().map(|i| drained("sink", i, None)).collect();
                s
            })
            .collect()
    }

    /// Steps 4 to 4 + `len` - 1 of a resumed slice of the `consume = latest`
    /// node `sink`: the drain counts frame `n` at every step `n` from
    /// `first_pop` on, and the recording fires `sink` at `fires_at`.
    fn latest_slice(len: u64, first_pop: u64, fires_at: &[u64]) -> Vec<RecordedStep> {
        (ANCHOR_STEP + 1..ANCHOR_STEP + 1 + len)
            .map(|n| {
                let reads = if n >= first_pop {
                    vec![counted(n as u32)]
                } else {
                    vec![]
                };
                latest_step(n, fires_at.contains(&n), reads)
            })
            .collect()
    }

    /// The trust a format-5 bag's role bits carry, as the Sync oracles use.
    const SYNC_TRUST: RoleTrust = RoleTrust::Believed {
        consults_recorded: false,
    };

    /// Steps 4 to 4 + `len` - 1 of a resumed slice of the Sync node `fuse`:
    /// at every step `n` the drain fills `cam` at `1000 + 20k` ms and `lidar`
    /// at `1010 + 20k` ms (`k = n - 4`), an aligned pair inside the 50 ms
    /// window, and the recording fires `fuse` at `fires_at`.
    fn sync_slice(len: u64, fires_at: &[u64]) -> Vec<RecordedStep> {
        (ANCHOR_STEP + 1..ANCHOR_STEP + 1 + len)
            .map(|n| {
                let k = n - (ANCHOR_STEP + 1);
                let at = EPOCH + (1015 + 20 * k) * MS;
                RecordedStep {
                    step: n,
                    clock_ns: at,
                    fires: if fires_at.contains(&n) {
                        vec![fire("fuse", at)]
                    } else {
                        vec![]
                    },
                    reads: vec![
                        drain_at("cam", (1000 + 20 * k) * MS),
                        drain_at("lidar", (1010 + 20 * k) * MS),
                    ],
                }
            })
            .collect()
    }

    /// [`fuse_node`] wiring a non-trigger input, so its Sync rule runs on
    /// carried heads.
    fn wide_fuse_node() -> NodeDecl {
        let mut n = fuse_node();
        n.has_non_trigger_inputs = true;
        n
    }

    /// [`verify`] of `nodes` over `steps` on a pass restored with `restore`,
    /// with no stop.
    fn judge_unstopped(
        nodes: &[NodeDecl],
        steps: &[RecordedStep],
        trust: RoleTrust,
        restore: &PassRestore,
    ) -> RederivationReport {
        verify(nodes, steps, &[], trust, restore, &PassStops::none())
    }

    /// The hand table of a resumed FIFO slice that never fires `sink`: one
    /// input convicts at its first pop, expecting the one frame; two inputs
    /// at the first step, expecting both frames; a throttled node at the
    /// second step, once the one frame its throttle may defer is held and a
    /// second is popped. Where the checkpoint does not state the stop, each
    /// stands the rule down by name instead, once, with no finding; where it
    /// states the node running, each is the finding of the table.
    #[test]
    fn an_unstated_fifo_node_that_never_runs_in_a_resumed_pass_stands_down_by_name() {
        /// `(shape, nodes, inputs popped, convicting step, frames expected)`.
        type Row<'a> = (&'a str, Vec<NodeDecl>, &'a [&'a str], u64, u32);
        let table: [Row; 3] = [
            ("one input", fifo_node(), &["inp"], 4, 1),
            ("two inputs", two_input_fifo_node(), &["inp", "aux"], 4, 2),
            ("throttled", throttled_fifo_node(), &["inp"], 5, 2),
        ];
        for (shape, nodes, on, step, expected) in table {
            let slice = fifo_slice_on(on, &[]);
            let unstated =
                judge_unstopped(&nodes, &slice, RoleTrust::Declined, &resumed_unstated());
            assert_eq!(
                unstated,
                RederivationReport {
                    stand_downs: vec![fifo_unfired()],
                    ..RederivationReport::default()
                },
                "{shape}"
            );
            let running =
                judge_unstopped(&nodes, &slice, RoleTrust::Declined, &stated_running("sink"));
            assert_eq!(
                finding_steps(&running),
                vec![(step, Decider::FifoPop)],
                "{shape}"
            );
            assert_eq!(
                running.findings[0].expected,
                StepFires::count(expected),
                "{shape}"
            );
            assert!(
                running.stand_downs.is_empty(),
                "{shape}: {:?}",
                running.stand_downs
            );
        }
        let sd = fifo_unfired();
        assert_eq!(sd.reason.code(), "fifo_unfired_since_anchor");
        assert_eq!(
            sd.reason.label(),
            "the resumed pass holds no fire of the node and no read its body made while its \
             trigger drain popped frames, which a node stopped before the pass's anchor and a \
             running node the scheduler never fired in the pass both record; the recording \
             does not state whether the node had stopped at the anchor, which is what would \
             tell the two apart"
        );
        let rendered = sd.to_string();
        assert!(
            rendered.starts_with("not verified: node 'sink' FIFO pop count ")
                && rendered.ends_with(sd.reason.label()),
            "{rendered}"
        );
    }

    /// A unified `consume = latest` node that never runs in a resumed slice
    /// whose first step pops nothing and whose next five steps each pop a
    /// frame: where the checkpoint states it running the slice convicts at
    /// step 5, the first pop, expecting one fire; where the stop is unstated
    /// the rule stands down by name, once, and no later pop is a finding.
    /// Read through two subscribers the unread-frame rule stands down under
    /// the same name.
    #[test]
    fn an_unstated_unified_latest_node_that_never_runs_stands_down_by_name() {
        let unified = latest_node_with(LatestDrain::Unified, Some(1), LATEST_DEPTH);
        let slice = latest_slice(6, 5, &[]);
        let unstated = judge_unstopped(&unified, &slice, BELIEVED, &resumed_unstated());
        assert_eq!(
            unstated,
            RederivationReport {
                stand_downs: vec![latest_unfired()],
                ..RederivationReport::default()
            }
        );
        let running = judge_unstopped(&unified, &slice, BELIEVED, &stated_running("sink"));
        assert_eq!(finding_steps(&running), vec![(5, Decider::LatestFire)]);
        assert_eq!(running.findings[0].expected, StepFires::count(1));
        assert_eq!(running.findings[0].recorded, StepFires::none());

        let separate = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let deep = latest_slice(20, 4, &[]);
        let unstated = judge_unstopped(&separate, &deep, BELIEVED, &resumed_unstated());
        assert!(unstated.is_clean(), "{:?}", unstated.findings);
        assert_eq!(unstated.stand_downs, vec![latest_unfired()]);
    }

    /// A Sync node that never runs in a resumed slice whose first step drains
    /// an aligned `(cam, lidar)` pair: where the checkpoint states it running
    /// that step owes a fire, a finding at step 4; where the stop is
    /// unstated, arm C stands down by name instead. On a node that wires a
    /// non-trigger input the carried-heads note stays beside the finding, and
    /// none is pushed beside the stand-down: such a node has no recorded fire,
    /// so no rule judged it on carried heads. A pair that a restored `cam`
    /// head and a fresh `lidar` arrival align stands down the same way.
    #[test]
    fn an_unstated_sync_node_with_an_aligned_set_and_no_fire_stands_down_at_arm_c() {
        let slice = sync_slice(1, &[]);
        for (wide, n) in [(false, fuse_node()), (true, wide_fuse_node())] {
            let nodes = [n];
            let notes = if wide {
                vec![CarriedHeadsNote {
                    node_id: "fuse".to_string(),
                }]
            } else {
                vec![]
            };
            let unstated = judge_unstopped(&nodes, &slice, SYNC_TRUST, &resumed_unstated());
            assert_eq!(
                unstated,
                RederivationReport {
                    stand_downs: vec![sync_unfired()],
                    ..RederivationReport::default()
                },
                "wide: {wide}"
            );
            let running = judge_unstopped(&nodes, &slice, SYNC_TRUST, &stated_running("fuse"));
            assert_eq!(
                finding_steps(&running),
                vec![(4, Decider::Sync)],
                "wide: {wide}"
            );
            assert_eq!(running.findings[0].expected, StepFires::count(1));
            assert_eq!(running.carried_heads, notes, "wide: {wide}");
        }
        let mut restored_pair = sync_slice(1, &[]);
        restored_pair[0].reads.retain(|r| r.input == "lidar");
        let restored = restored_cam_at(EPOCH + 1000 * MS);
        let unstated = judge_unstopped(&[fuse_node()], &restored_pair, SYNC_TRUST, &restored);
        assert!(unstated.is_clean(), "{:?}", unstated.findings);
        assert_eq!(unstated.stand_downs, vec![sync_unfired()]);
        let running = judge_unstopped(
            &[fuse_node()],
            &restored_pair,
            SYNC_TRUST,
            &restored.with_stops_stated(["fuse".to_string()].into()),
        );
        assert_eq!(finding_steps(&running), vec![(4, Decider::Sync)]);
        let sd = sync_unfired();
        assert_eq!(sd.reason.code(), "sync_unfired_since_anchor");
        assert_eq!(
            sd.reason.label(),
            "the resumed pass holds no fire of the node and no read its body made while its \
             trigger inputs held an aligned set, which a node stopped before the pass's anchor \
             and a running node the scheduler never fired in the pass both record; the \
             recording does not state whether the node had stopped at the anchor, which is \
             what would tell the two apart"
        );
        let rendered = sd.to_string();
        assert!(
            rendered.starts_with("not verified: node 'fuse' sync alignment ")
                && rendered.ends_with(sd.reason.label()),
            "{rendered}"
        );
    }

    /// A node a resumed pass fires once, with no read its body made, ran in
    /// the pass, so its stop being unstated stands nothing down: FIFO fires
    /// on step 4's pop and convicts on step 5's, the unified latest node the
    /// same, and the Sync node fires on step 4's pair and is owed a fire for
    /// step 5's.
    #[test]
    fn a_resumed_node_that_fires_with_no_body_read_is_judged_not_stood_down() {
        let fifo = judge_unstopped(
            &fifo_node(),
            &fifo_slice_on(&["inp"], &[4]),
            RoleTrust::Declined,
            &resumed_unstated(),
        );
        let unified = latest_node_with(LatestDrain::Unified, Some(1), LATEST_DEPTH);
        let latest = judge_unstopped(
            &unified,
            &latest_slice(4, 4, &[4]),
            BELIEVED,
            &resumed_unstated(),
        );
        let sync = judge_unstopped(
            &[fuse_node()],
            &sync_slice(2, &[4]),
            SYNC_TRUST,
            &resumed_unstated(),
        );
        for (report, decider) in [
            (&fifo, Decider::FifoPop),
            (&latest, Decider::LatestFire),
            (&sync, Decider::Sync),
        ] {
            assert_eq!(finding_steps(report), vec![(5, decider)]);
            assert_eq!(report.findings[0].expected, StepFires::count(1));
            assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        }
    }

    /// A node with a read its body made in a resumed pass, on an input no
    /// rule counts, and no fire, ran in the pass too: each rule judges it,
    /// and the slice convicts at its first owed fire, step 4.
    #[test]
    fn a_resumed_node_with_a_body_read_and_no_fire_is_judged() {
        let body = |node_id: &str, trust: RoleTrust| -> RecordedRead {
            let role = match trust {
                RoleTrust::Declined => ReadSiteRole::Unstamped,
                RoleTrust::Believed { .. } => ReadSiteRole::Body,
            };
            read_with_role(node_id, "ctx", ReadOutcomeKind::Served, 1, None, role)
        };
        let mut fifo_steps = fifo_slice_on(&["inp"], &[]);
        fifo_steps[2].reads.push(body("sink", RoleTrust::Declined));
        let mut latest_steps = latest_slice(4, 4, &[]);
        latest_steps[2].reads.push(body("sink", BELIEVED));
        let mut sync_steps = sync_slice(1, &[]);
        sync_steps[0].reads.push(body("fuse", SYNC_TRUST));
        let reports = [
            (
                judge_unstopped(
                    &fifo_node(),
                    &fifo_steps,
                    RoleTrust::Declined,
                    &resumed_unstated(),
                ),
                Decider::FifoPop,
            ),
            (
                judge_unstopped(
                    &latest_node_with(LatestDrain::Unified, Some(1), LATEST_DEPTH),
                    &latest_steps,
                    BELIEVED,
                    &resumed_unstated(),
                ),
                Decider::LatestFire,
            ),
            (
                judge_unstopped(&[fuse_node()], &sync_steps, SYNC_TRUST, &resumed_unstated()),
                Decider::Sync,
            ),
        ];
        for (report, decider) in &reports {
            assert_eq!(finding_steps(report), vec![(4, *decider)]);
            assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        }
    }

    /// A node the checkpoint states as running, and every node of a
    /// from-start pass, is judged by every rule: the quiet slices of the
    /// three rules convict at step 4, their first owed fire, under both
    /// restores.
    #[test]
    fn a_stated_running_node_and_a_from_start_pass_convict_at_their_first_owed_fire() {
        let unified = latest_node_with(LatestDrain::Unified, Some(1), LATEST_DEPTH);
        /// `(nodes, quiet slice, trust, node id, the rule that convicts)`.
        type Case<'a> = (
            &'a [NodeDecl],
            Vec<RecordedStep>,
            RoleTrust,
            &'a str,
            Decider,
        );
        let cases: [Case; 3] = [
            (
                &fifo_node(),
                fifo_slice_on(&["inp"], &[]),
                RoleTrust::Declined,
                "sink",
                Decider::FifoPop,
            ),
            (
                &unified,
                latest_slice(4, 4, &[]),
                BELIEVED,
                "sink",
                Decider::LatestFire,
            ),
            (
                &[fuse_node()],
                sync_slice(1, &[]),
                SYNC_TRUST,
                "fuse",
                Decider::Sync,
            ),
        ];
        for (nodes, steps, trust, id, decider) in &cases {
            for restore in [stated_running(id), PassRestore::none()] {
                let report = judge_unstopped(nodes, steps, *trust, &restore);
                assert_eq!(finding_steps(&report), vec![(4, *decider)], "{restore:?}");
                assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
            }
        }
    }

    /// The stand-down waits for the step its rule would convict: a throttled
    /// FIFO node whose one frame the throttle may still defer, a unified
    /// latest node whose drain pops nothing, and a Sync node whose `cam`
    /// never fills are owed no fire, so nothing is stood down for them.
    #[test]
    fn the_stand_down_waits_for_the_step_that_would_convict() {
        let fifo = judge_unstopped(
            &throttled_fifo_node(),
            &fifo_slice_on(&["inp"], &[])[..1],
            RoleTrust::Declined,
            &resumed_unstated(),
        );
        let latest = judge_unstopped(
            &latest_node_with(LatestDrain::Unified, Some(1), LATEST_DEPTH),
            &latest_slice(4, 99, &[]),
            BELIEVED,
            &resumed_unstated(),
        );
        let mut lidar_only = sync_slice(3, &[]);
        for s in &mut lidar_only {
            s.reads.retain(|r| r.input == "lidar");
        }
        let sync = judge_unstopped(&[fuse_node()], &lidar_only, SYNC_TRUST, &resumed_unstated());
        for report in [fifo, latest, sync] {
            assert_eq!(report, RederivationReport::default(), "{report:?}");
        }
    }

    /// The latched stand-downs are pushed once however many later steps
    /// would have convicted: five popping steps of a unified latest node, and
    /// three aligned pairs of a Sync node wiring a non-trigger input, each
    /// give exactly one stand-down and no finding or note. Where the
    /// checkpoint states the node running, each convicts at its first owed
    /// step, the Sync node beside its carried-heads note.
    #[test]
    fn a_latched_stand_down_is_pushed_once_however_many_steps_would_convict() {
        let unified = latest_node_with(LatestDrain::Unified, Some(1), LATEST_DEPTH);
        let latest = judge_unstopped(
            &unified,
            &latest_slice(5, 4, &[]),
            BELIEVED,
            &resumed_unstated(),
        );
        assert_eq!(
            latest,
            RederivationReport {
                stand_downs: vec![latest_unfired()],
                ..RederivationReport::default()
            }
        );
        let wide = [wide_fuse_node()];
        let aligned = sync_slice(3, &[]);
        let sync = judge_unstopped(&wide, &aligned, SYNC_TRUST, &resumed_unstated());
        assert_eq!(
            sync,
            RederivationReport {
                stand_downs: vec![sync_unfired()],
                ..RederivationReport::default()
            }
        );
        let running = judge_unstopped(&wide, &aligned, SYNC_TRUST, &stated_running("fuse"));
        assert_eq!(finding_steps(&running), vec![(4, Decider::Sync)]);
        assert_eq!(
            running.carried_heads,
            vec![CarriedHeadsNote {
                node_id: "fuse".to_string(),
            }]
        );
    }

    /// One resumed slice of three nodes no step fires, judged twice: the two
    /// reports are equal, and hold one stand-down per rule in declaration
    /// order and no finding.
    #[test]
    fn three_unfired_nodes_stand_down_in_declaration_order_on_two_verify_calls() {
        let nodes = vec![
            node(
                "fifo",
                TriggerDecl::Data {
                    trigger_inputs: inputs(&["inp"]),
                    drain: FifoDrain::Unified,
                },
            ),
            node(
                "latest",
                TriggerDecl::DataLatest {
                    trigger_inputs: inputs(&["inp"]),
                    drain: LatestDrain::Unified,
                    writers: Some(1),
                    depth: LATEST_DEPTH,
                    identity: EdgeIdentity::EveryEdge,
                },
            ),
            fuse_node(),
        ];
        let steps: Vec<RecordedStep> = sync_slice(4, &[])
            .into_iter()
            .map(|mut s| {
                for id in ["fifo", "latest"] {
                    s.reads.push(read_with_role(
                        id,
                        "inp",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        None,
                        ReadSiteRole::Drain,
                    ));
                }
                s
            })
            .collect();
        let judge = || judge_unstopped(&nodes, &steps, SYNC_TRUST, &resumed_unstated());
        let first = judge();
        assert_eq!(first, judge(), "two runs agree");
        assert!(first.is_clean(), "{:?}", first.findings);
        assert_eq!(
            first
                .stand_downs
                .iter()
                .map(|sd| (sd.node_id.as_str(), sd.reason.code()))
                .collect::<Vec<_>>(),
            vec![
                ("fifo", "fifo_unfired_since_anchor"),
                ("latest", "latest_unfired_since_anchor"),
                ("fuse", "sync_unfired_since_anchor"),
            ]
        );
    }

    /// The per-node answer every rule keys on, from its hand table: only a
    /// resumed pass that leaves the node's stop unstated and holds no fire and
    /// no body read of it answers `StandsDown`.
    #[test]
    fn unfired_since_anchor_answers_its_hand_table() {
        let quiet = fifo_slice_on(&["inp"], &[]);
        let fired = fifo_slice_on(&["inp"], &[6]);
        let mut body = fifo_slice_on(&["inp"], &[]);
        body[1]
            .reads
            .push(read("sink", "ctx", ReadOutcomeKind::Served, 1, None));
        let rows: [(&str, PassRestore, &[RecordedStep], OwedFire); 6] = [
            (
                "unstated, quiet",
                resumed_unstated(),
                &quiet,
                OwedFire::StandsDown,
            ),
            (
                "unstated, fired",
                resumed_unstated(),
                &fired,
                OwedFire::Judged,
            ),
            (
                "unstated, body read",
                resumed_unstated(),
                &body,
                OwedFire::Judged,
            ),
            ("stated", stated_running("sink"), &quiet, OwedFire::Judged),
            (
                "from the start",
                PassRestore::none(),
                &quiet,
                OwedFire::Judged,
            ),
            (
                "another node stated",
                stated_running("other"),
                &quiet,
                OwedFire::StandsDown,
            ),
        ];
        for (label, restore, steps, expected) in rows {
            assert_eq!(
                unfired_since_anchor(&restore, "sink", steps, RoleTrust::Declined),
                expected,
                "{label}"
            );
        }
    }

    fn drained(node_id: &str, input: &str, stamp: Option<u64>) -> RecordedRead {
        read(node_id, input, ReadOutcomeKind::DrainedBatch, 1, stamp)
    }

    /// A Data node whose fire at step 1 stopped it. Step 1 drained two frames
    /// and fired once (the burst ended at the stopping fire); step 2 drained
    /// one more frame and, stopped, fired `step2_fires`.
    fn stopped_fifo_steps(step2_fires: Vec<RecordedFire>) -> Vec<RecordedStep> {
        let at = |n: u64| EPOCH + n * 10 * MS;
        vec![
            RecordedStep {
                step: 0,
                clock_ns: at(0),
                fires: vec![fire("sink", at(0))],
                reads: vec![drained("sink", "inp", None)],
            },
            RecordedStep {
                step: 1,
                clock_ns: at(1),
                fires: vec![fire("sink", at(1))],
                reads: vec![drained("sink", "inp", None), drained("sink", "inp", None)],
            },
            RecordedStep {
                step: 2,
                clock_ns: at(2),
                fires: step2_fires,
                reads: vec![drained("sink", "inp", None)],
            },
        ]
    }

    fn fifo_node() -> Vec<NodeDecl> {
        vec![node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        )]
    }

    /// The drain keeps popping a stopped Data node's input, so FIFO must not
    /// read those pops as owed fires. The mutant (no stop carried) is the
    /// false finding a fatal node used to raise at its stopping step.
    #[test]
    fn a_fifo_node_stopped_by_its_fire_owes_no_fire_for_later_pops() {
        let steps = stopped_fifo_steps(vec![]);
        let report = verify_with_stops(&fifo_node(), &steps, &stopped_at("sink", 1));
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let unaware = verify_unrestored(&fifo_node(), &steps, &[], RoleTrust::Declined);
        assert_eq!(unaware.findings.len(), 1, "{:?}", unaware.findings);
        assert_eq!(unaware.findings[0].step, 1);
        assert_eq!(unaware.findings[0].decider, Decider::FifoPop);
        assert_eq!(unaware.findings[0].expected, StepFires::count(2));
        assert_eq!(unaware.findings[0].recorded, StepFires::count(1));
    }

    /// Step 1 drained two frames and the recording fired once. A replay that
    /// stopped on its SECOND fire of that step disagrees with the recording
    /// about where the burst ended, and that is a finding.
    #[test]
    fn a_fifo_replay_that_stops_at_another_fire_of_the_burst_is_caught() {
        let steps = stopped_fifo_steps(vec![]);
        let report = verify_with_stops(&fifo_node(), &steps, &stopped_at_fire("sink", 1, 2));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        let f = &report.findings[0];
        assert_eq!((f.step, f.decider), (1, Decider::FifoPop));
        assert_eq!(f.expected, StepFires::count(2));
        assert_eq!(f.recorded, StepFires::count(1));
    }

    /// A recorded fire after the FIFO stop is caught, and a stopping step
    /// with no fire at all is not a stop.
    #[test]
    fn a_fifo_fire_after_the_stop_or_an_empty_stop_step_is_caught() {
        let late = stopped_fifo_steps(vec![fire("sink", EPOCH + 20 * MS)]);
        let report = verify_with_stops(&fifo_node(), &late, &stopped_at("sink", 1));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        let f = &report.findings[0];
        assert_eq!((f.step, f.decider), (2, Decider::FifoPop));
        assert_eq!(f.expected, StepFires::none());
        assert_eq!(f.recorded, StepFires::count(1));

        let mut empty = stopped_fifo_steps(vec![]);
        empty[1].fires.clear();
        let report = verify_with_stops(&fifo_node(), &empty, &stopped_at("sink", 1));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 1);
        assert_eq!(report.findings[0].expected, StepFires::count(2));
        assert_eq!(report.findings[0].recorded, StepFires::none());
    }

    /// A Sync node whose fire at step 0 stopped it. Step 1 drains a fresh
    /// aligned pair, which the stopped node does not fire on.
    fn stopped_sync_steps(step1_fires: Vec<RecordedFire>) -> (Vec<NodeDecl>, Vec<RecordedStep>) {
        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(5 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        let steps = vec![
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("fusion", EPOCH)],
                reads: vec![
                    drained("fusion", "cam", Some(EPOCH)),
                    drained("fusion", "lidar", Some(EPOCH + MS)),
                ],
            },
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 10 * MS,
                fires: step1_fires,
                reads: vec![
                    drained("fusion", "cam", Some(EPOCH + 10 * MS)),
                    drained("fusion", "lidar", Some(EPOCH + 11 * MS)),
                ],
            },
        ];
        (nodes, steps)
    }

    /// The drain keeps aligning a stopped Sync node's heads, so arm C must not
    /// read the aligned pair as an owed fire. The mutant (no stop carried)
    /// raises exactly that finding.
    #[test]
    fn a_sync_node_stopped_by_its_fire_owes_no_fire_for_later_aligned_heads() {
        let (nodes, steps) = stopped_sync_steps(vec![]);
        let report = verify_with_stops(&nodes, &steps, &stopped_at("fusion", 0));
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let unaware = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert_eq!(unaware.findings.len(), 1, "{:?}", unaware.findings);
        let f = &unaware.findings[0];
        assert_eq!((f.step, f.decider), (1, Decider::Sync));
        assert_eq!(f.expected, StepFires::count(1));
        assert_eq!(f.recorded, StepFires::none());
    }

    /// A recorded Sync fire after the stop is caught and named.
    #[test]
    fn a_sync_fire_after_the_stop_is_caught() {
        let (nodes, steps) = stopped_sync_steps(vec![fire("fusion", EPOCH + 10 * MS)]);
        let report = verify_with_stops(&nodes, &steps, &stopped_at("fusion", 0));
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        let f = &report.findings[0];
        assert_eq!((f.step, f.decider), (1, Decider::Sync));
        assert_eq!(f.expected, StepFires::none());
        assert_eq!(f.recorded, StepFires::count(1));
    }

    /// A catch-up burst: the step clock jumps 3 intervals, so the recording
    /// carries 3 fires at the 3 interval deadlines — NOT 3 fires at the step
    /// clock. An implementation that stamped the step clock onto each fire
    /// fails on the instants.
    #[test]
    fn a_period_catch_up_burst_matches_its_interval_deadlines() {
        let nodes = vec![node("ticker", period(10 * MS, None))];
        let steps = vec![
            step(0, EPOCH, vec![fire("ticker", EPOCH)]),
            step(
                1,
                EPOCH + 30 * MS,
                vec![
                    fire("ticker", EPOCH + 10 * MS),
                    fire("ticker", EPOCH + 20 * MS),
                    fire("ticker", EPOCH + 30 * MS),
                ],
            ),
        ];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// THE anti-tautology arm for every clean Period test above: a fire that
    /// lands one step EARLY is caught, and the finding names node / step /
    /// decider / expected-vs-recorded.
    ///
    /// The grid is deliberately 33 ms, not 1 ms or 30 ms: `WALL_EPOCH_NS`
    /// divides both of those, so a phase-preserving and a phase-DISCARDING
    /// implementation coincide on them and the arm would pass either way.
    #[test]
    fn a_period_fire_one_step_early_is_caught_and_named() {
        let interval = 33 * MS;
        let nodes = vec![node("scanner", period(interval, None))];
        let steps = vec![
            step(0, EPOCH, vec![fire("scanner", EPOCH)]),
            // Step 1's clock has not reached the next deadline, yet the
            // recording fires: one step early.
            step(1, EPOCH + 20 * MS, vec![fire("scanner", EPOCH + interval)]),
            step(2, EPOCH + 40 * MS, vec![fire("scanner", EPOCH + interval)]),
        ];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(!report.is_clean());
        assert_eq!(
            report.divergence_class(),
            Some(DivergenceClass::FireSchedule)
        );
        assert_eq!(report.findings.len(), 1, "one finding per (node, decider)");
        let f = &report.findings[0];
        assert_eq!(f.node_id, "scanner");
        assert_eq!(f.step, 1);
        assert_eq!(f.decider, Decider::Period);
        assert_eq!(f.expected, StepFires::none());
        assert_eq!(f.recorded, StepFires::at(vec![EPOCH + interval]));
        assert_eq!(f.divergence_class(), DivergenceClass::FireSchedule);
        // The rendering carries the ONE vocabulary, never a bare exit code.
        assert!(f.to_string().contains("fire-schedule divergence"), "{f}");
    }

    /// A wall stall under an ARMED plane. The wall-following clock jumps
    /// 300 ms across one step, six deadlines are owed, and the live scheduler
    /// fires `ARMED_MAX_CATCHUP_DEFAULT` (4) of them then skips its deadline
    /// past the stall, so the recording holds four fires and a replay running
    /// the same clamp produces four. The verifier must expect FOUR too.
    ///
    /// Three arms in one body, against a hand oracle: armed from before the
    /// stall (clean), not armed at all (the unclamped answer: `re-derived 6,
    /// recorded 4`, exit 6 against a candidate that did nothing wrong), and
    /// armed only AFTER the stall step (the clamp was not yet in force, so the
    /// same six are expected and the finding stands). The third arm is what
    /// forbids flattening the onset to one per-run cap.
    #[test]
    fn a_period_stall_under_an_armed_plane_expects_the_clamped_fire_count() {
        use cerulion_core::scheduler::catchup_clamp::ARMED_MAX_CATCHUP_DEFAULT;
        let interval = 50 * MS;
        assert_eq!(
            ARMED_MAX_CATCHUP_DEFAULT, 4,
            "the oracle below is written for a cap of 4"
        );
        // Steps 0 and 1 tick at the period; step 2 arrives 300 ms after step 1
        // (owed: 100, 150, 200, 250, 300, 350 ms) and the clamp fired the first
        // four; step 3 is back on the period, at the skipped-ahead deadline.
        let steps = vec![
            step(0, EPOCH, vec![fire("ticker", EPOCH)]),
            step(1, EPOCH + interval, vec![fire("ticker", EPOCH + interval)]),
            step(
                2,
                EPOCH + 7 * interval,
                (2..6)
                    .map(|k| fire("ticker", EPOCH + k * interval))
                    .collect(),
            ),
            step(
                3,
                EPOCH + 8 * interval,
                vec![fire("ticker", EPOCH + 8 * interval)],
            ),
        ];

        // Armed from the start: the clamp explains the four fires and the
        // skipped-ahead fourth step alike.
        let armed = vec![node("ticker", period_armed(interval, 0))];
        let report = verify_unrestored(&armed, &steps, &[], RoleTrust::Declined);
        assert!(
            report.is_clean(),
            "the verifier must run the clamp the recording ran: {:?}",
            report.findings
        );
        assert!(report.stand_downs.is_empty());

        // Not armed: the six owed fires are expected, and four is a divergence.
        let unarmed = vec![node("ticker", period(interval, None))];
        let report = verify_unrestored(&unarmed, &steps, &[], RoleTrust::Declined);
        assert!(!report.is_clean());
        let f = &report.findings[0];
        assert_eq!(
            (f.node_id.as_str(), f.step, f.decider),
            ("ticker", 2, Decider::Period)
        );
        assert!(f.to_string().contains("6 fire(s)"), "{f}");
        assert!(f.to_string().contains("4 fire(s)"), "{f}");

        // Armed only from step 3: step 2 ran unclamped, so the same six are
        // expected there: the onset is a per-step fact, not a per-run cap.
        let late = vec![node("ticker", period_armed(interval, 3))];
        let report = verify_unrestored(&late, &steps, &[], RoleTrust::Declined);
        assert!(!report.is_clean());
        assert_eq!(report.findings[0].step, 2);

        // Armed AT the stall step: the onset step is the FIRST clamped step
        // (`>=`, as the live `cadence_due` reads it), so step 2 is clamped and
        // the recording is clean. This is the arm a cap derived from any
        // constant step cannot pass together with the one above.
        let at_onset = vec![node("ticker", period_armed(interval, 2))];
        let report = verify_unrestored(&at_onset, &steps, &[], RoleTrust::Declined);
        assert!(
            report.is_clean(),
            "the onset step is itself clamped: {:?}",
            report.findings
        );
    }

    /// A Period node the recording never fired has no phase to anchor on, and
    /// says so rather than reporting "clean".
    #[test]
    fn a_period_node_that_never_fired_stands_down_instead_of_reporting_clean() {
        let nodes = vec![node("silent", period(10 * MS, None))];
        let steps = vec![step(0, EPOCH, vec![]), step(1, EPOCH + 10 * MS, vec![])];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean());
        assert_eq!(
            report.stand_downs,
            vec![StandDown {
                node_id: "silent".to_string(),
                decider: Decider::Period,
                reason: StandDownReason::NoPhaseAnchor,
            }]
        );
    }

    /// A zero interval is refused rather than looped on — the live arm's own
    /// `while *next_fire <= now { *next_fire += 0 }` would never terminate.
    #[test]
    fn a_zero_interval_period_node_stands_down_rather_than_looping() {
        let nodes = vec![node("broken", period(0, None))];
        let steps = vec![step(0, EPOCH, vec![fire("broken", EPOCH)])];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean());
        assert_eq!(report.stand_downs[0].reason, StandDownReason::ZeroInterval);
    }

    // -- The block fence ---------------------------------------------------

    /// **The block-fence arm.** A block-paced Period producer's fires are gated
    /// by cross-rank occupancy the log records nothing about, so its schedule
    /// STANDS DOWN — it does not diverge.
    ///
    /// The trace here is the real shape: step 2's deadline passed and the
    /// recording carries no fire, because the credit word was exhausted.
    /// Feeding the block edge into re-derivation (i.e. deleting the
    /// `block_gated` stand-down) turns exactly that into a spurious
    /// fire-schedule divergence, which is the failure the decision exists to
    /// prevent.
    #[test]
    fn a_block_paced_period_producer_stands_down_instead_of_diverging() {
        let nodes = vec![node("producer", period(10 * MS, None))];
        let steps = vec![
            step(0, EPOCH, vec![fire("producer", EPOCH)]),
            step(1, EPOCH + 10 * MS, vec![fire("producer", EPOCH + 10 * MS)]),
            // Deadline EPOCH+20ms has passed; credit was exhausted, so no fire.
            step(2, EPOCH + 20 * MS, vec![]),
            step(3, EPOCH + 30 * MS, vec![]),
        ];
        let held = held_across_ranks(nodes.clone(), "producer");
        let report = verify_unrestored(&held, &steps, &[], RoleTrust::Declined);
        assert!(
            report.is_clean(),
            "a credit-paced producer must not diverge: {:?}",
            report.findings
        );
        assert_eq!(report.divergence_class(), None);
        assert!(report.stand_downs.contains(&StandDown {
            node_id: "producer".to_string(),
            decider: Decider::Period,
            reason: StandDownReason::BlockGated,
        }));
        // ANTI-TAUTOLOGY: the identical trace of a node NO block edge holds IS
        // a divergence, so the clean verdict above is the fence doing work and
        // not a fixture that could never diverge.
        let bare = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(!bare.is_clean());
        assert_eq!(bare.findings[0].step, 2);
    }

    /// A node a `block` edge across ranks holds stands each rule that owes
    /// it a fire down: the `period_ms`, Sync owed-fire, FIFO and
    /// `consume = latest` rules, in declaration order, on one step that
    /// fires nothing and reads nothing. The same four nodes held by nothing
    /// are judged: the Period node, never fired, has no phase anchor, and the
    /// other three owe nothing on such a step.
    #[test]
    fn a_node_held_across_ranks_stands_each_rule_down_by_name() {
        let nodes = vec![
            node("ticker", period(10 * MS, None)),
            node(
                "fusion",
                TriggerDecl::Sync {
                    window_ns: Some(50 * MS),
                    trigger_inputs: inputs(&["cam", "lidar"]),
                },
            ),
            node(
                "relay",
                TriggerDecl::Data {
                    trigger_inputs: inputs(&["inp"]),
                    drain: FifoDrain::Unified,
                },
            ),
            node(
                "latest",
                TriggerDecl::DataLatest {
                    trigger_inputs: inputs(&["inp"]),
                    drain: LatestDrain::Unified,
                    writers: Some(1),
                    depth: 4,
                    identity: EdgeIdentity::EveryEdge,
                },
            ),
        ];
        let steps = vec![step(0, EPOCH, vec![])];
        let mut held = nodes.clone();
        for node in &mut held {
            node.held_across_ranks = true;
        }
        let report = verify_unrestored(&held, &steps, &[], RoleTrust::Declined);
        let judged: Vec<(&str, Decider, &str)> = report
            .stand_downs
            .iter()
            .map(|sd| (sd.node_id.as_str(), sd.decider, sd.reason.code()))
            .collect();
        assert_eq!(
            judged,
            vec![
                ("ticker", Decider::Period, "block_gated"),
                ("fusion", Decider::Sync, "suppressible_fire"),
                ("relay", Decider::FifoPop, "block_gated"),
                ("latest", Decider::LatestFire, "block_gated"),
            ]
        );
        assert!(report.is_clean(), "{:?}", report.findings);
        let bare = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert_eq!(
            stand_down_reasons(&bare),
            vec![StandDownReason::NoPhaseAnchor]
        );
    }

    /// The FIFO carry walk takes a node a `block` edge across ranks holds as
    /// deferrable at every step: a step that pops a frame and fires nothing
    /// carries it, and the step waits on no slot, so nothing voids it. The
    /// same node held by nothing cannot leave a frame unfired below the cap.
    #[test]
    fn a_node_held_across_ranks_carries_a_frame_at_any_step() {
        let mut relay = node(
            "relay",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        let walk = |decl: &NodeDecl| {
            let mut carry = FifoCarry::new(decl, FifoDrain::Unified, false, &PassStops::none());
            [(1, 0, 0), (1, 1, 1)]
                .iter()
                .map(|&(popped, fired, at)| {
                    let step = carry.step(
                        popped,
                        fired,
                        at,
                        EPOCH + at * MS,
                        Some(EPOCH + (at + 1) * MS),
                        &[],
                        &[],
                        RoleTrust::Declined,
                    );
                    (step.supply, step.outcome, step.voided)
                })
                .collect::<Vec<_>>()
        };
        let bare = walk(&relay);
        relay.held_across_ranks = true;
        assert_eq!(walk(&relay), vec![(1, Ok(1), None), (2, Ok(1), None)]);
        assert_eq!(
            bare,
            vec![
                (
                    1,
                    Err(FifoCarryMismatch {
                        supply: 1,
                        fires: 0
                    }),
                    None
                ),
                (1, Ok(0), None),
            ]
        );
    }

    /// The step after which a node's stop released its `block` slots: the
    /// stopping step for a fatal error, a poisoned entry and a recorded fatal
    /// stop, the checkpoint's step for a stop the checkpoint states, and none
    /// for the consecutive-panic breaker or a node that never stopped.
    #[test]
    fn a_stop_releases_its_slots_after_its_step_unless_the_breaker_made_it() {
        let mut stops = PassStops::at_anchor(ANCHOR_STEP, ["anchored"]);
        stops.note("fatal", 4, 1, NodeStopCause::FatalError);
        stops.note("poisoned", 5, 2, NodeStopCause::EntryPoisoned);
        stops.note("breaker", 6, 1, NodeStopCause::DisabledAfterPanics);
        stops.note_recorded(
            7,
            &StepStop {
                node_id: "recorded".to_string(),
                rank: 0,
                fires: NonZeroU32::new(1).unwrap(),
                cause: NodeStopCause::FatalError,
            },
        );
        let released: Vec<Option<u64>> = [
            "anchored", "fatal", "poisoned", "breaker", "recorded", "running",
        ]
        .iter()
        .map(|node| stops.slots_released_at(node))
        .collect();
        assert_eq!(
            released,
            vec![Some(ANCHOR_STEP), Some(4), Some(5), None, Some(7), None]
        );
    }

    // -- Throttle ----------------------------------------------------------

    /// The mirror and the engine against ONE hand oracle, with BOTH sides of
    /// the `<` boundary pinned: a gap EQUAL to the throttle is allowed, one
    /// nanosecond under it defers.
    #[test]
    fn the_throttle_mirror_and_the_engine_answer_one_hand_oracle() {
        // (prior_fires, now, last_fire, throttle) -> defers?
        let oracle: &[ThrottleOracleRow] = &[
            // Never fired ⇒ nothing to throttle against.
            ((0, 100, 0, 50), false),
            // Gap 49 < 50 ⇒ defer.
            ((1, 149, 100, 50), true),
            // Gap 50 is NOT < 50 ⇒ allowed. The `<`-vs-`<=` boundary.
            ((1, 150, 100, 50), false),
            // Gap 51 ⇒ allowed.
            ((1, 151, 100, 50), false),
            // A clock that ran backwards saturates to 0 ⇒ defer, never panic.
            ((1, 90, 100, 50), true),
        ];
        for &((prior, now, last, throttle), expect) in oracle {
            assert_eq!(
                throttle_defers(prior, now, last, throttle),
                expect,
                "throttle_defers({prior}, {now}, {last}, {throttle})"
            );
        }

        // The SAME boundary through the engine: fires exactly `throttle_ns`
        // apart are legal, so the report is clean.
        let mut n = node(
            "relay",
            TriggerDecl::Data {
                trigger_inputs: vec![],
                drain: FifoDrain::Unified,
            },
        );
        n.throttle_ns = Some(5 * MS);
        n.trigger = TriggerDecl::Unmodelled; // isolate the throttle rule
        let steps = vec![
            step(0, EPOCH, vec![fire("relay", EPOCH)]),
            step(1, EPOCH + 5 * MS, vec![fire("relay", EPOCH + 5 * MS)]),
            step(2, EPOCH + 10 * MS, vec![fire("relay", EPOCH + 10 * MS)]),
        ];
        let report = verify_unrestored(&[n], &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// A trace whose gaps genuinely respect the cap verifies clean, and the
    /// deferred steps (no fire) are not mistaken for a missing fire.
    #[test]
    fn a_throttled_trace_that_respects_its_cap_verifies_clean() {
        let mut n = node("relay", TriggerDecl::Unmodelled);
        n.throttle_ns = Some(20 * MS);
        let steps = vec![
            step(0, EPOCH, vec![fire("relay", EPOCH)]),
            step(1, EPOCH + 10 * MS, vec![]), // deferred by the throttle
            step(2, EPOCH + 20 * MS, vec![fire("relay", EPOCH + 20 * MS)]),
            step(3, EPOCH + 30 * MS, vec![]), // deferred again
        ];
        let report = verify_unrestored(&[n], &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// A fire INSIDE the throttle window is caught and named.
    #[test]
    fn a_fire_inside_the_throttle_window_is_caught_and_named() {
        let mut n = node("relay", TriggerDecl::Unmodelled);
        n.throttle_ns = Some(20 * MS);
        let steps = vec![
            step(0, EPOCH, vec![fire("relay", EPOCH)]),
            // 10 ms after the last fire, against a 20 ms cap.
            step(1, EPOCH + 10 * MS, vec![fire("relay", EPOCH + 10 * MS)]),
        ];
        let report = verify_unrestored(&[n], &steps, &[], RoleTrust::Declined);
        assert!(!report.is_clean());
        let f = &report.findings[0];
        assert_eq!(f.node_id, "relay");
        assert_eq!(f.step, 1);
        assert_eq!(f.decider, Decider::Throttle);
        assert_eq!(f.expected, StepFires::none());
        assert_eq!(f.recorded, StepFires::at(vec![EPOCH + 10 * MS]));
        assert_eq!(
            report.divergence_class(),
            Some(DivergenceClass::FireSchedule)
        );
    }

    // -- Sync --------------------------------------------------------------

    /// A node aligned on `header.stamp` is judged by no wire-stamp rule. The
    /// same fire over WIRE stamps 300 ms apart, which convicts a publish-time
    /// node on a 50 ms window, is declined by name on a capture-time node:
    /// its capture stamps may well have matched.
    #[test]
    fn a_capture_time_sync_node_stands_down_instead_of_being_judged_on_wire_stamps() {
        let steps = || {
            vec![RecordedStep {
                step: 0,
                clock_ns: EPOCH + 400 * MS,
                fires: vec![fire("fusion", EPOCH + 400 * MS)],
                reads: vec![
                    read(
                        "fusion",
                        "cam",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH + 100 * MS),
                    ),
                    read(
                        "fusion",
                        "lidar",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH + 400 * MS),
                    ),
                ],
            }]
        };
        // The control: on publish time this fire is misaligned and convicted.
        let wire = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        let report = verify_unrestored(&wire, &steps(), &[], RoleTrust::Declined);
        assert!(!report.findings.is_empty(), "the control must convict");

        let capture = vec![node(
            "fusion",
            TriggerDecl::SyncOnCaptureTime {
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        let report = verify_unrestored(&capture, &steps(), &[], RoleTrust::Declined);
        assert!(report.findings.is_empty(), "{:?}", report.findings);
        assert_eq!(
            report
                .stand_downs
                .iter()
                .map(|s| (s.node_id.as_str(), s.decider, s.reason.clone()))
                .collect::<Vec<_>>(),
            vec![("fusion", Decider::Sync, StandDownReason::CaptureTimeSync)]
        );
    }

    /// **The clock-domain arm.** Two trigger inputs stamped by TWO DIFFERENT
    /// producing ranks, 30 ms apart, against a 50 ms window — aligned. The
    /// consumer's own clock sits 500 ms above both, which is what separates the
    /// two implementations: the spread is `max(stamp) - min(stamp)` = 30 ms
    /// (aligned), while any rule reaching for the consumer's `now` — the
    /// cross-clock error — reads ~500 ms and calls a perfectly aligned pair
    /// misaligned.
    #[test]
    fn two_producer_clocks_align_on_their_own_stamps_not_the_consumers() {
        let cam_stamp = EPOCH + 100 * MS; // producing rank A
        let lidar_stamp = EPOCH + 130 * MS; // producing rank B, 30 ms apart
        let consumer_clock = EPOCH + 600 * MS; // ~500 ms above BOTH stamps

        // The mirror, against a hand oracle.
        let mut stamps = BTreeMap::new();
        stamps.insert("cam".to_string(), cam_stamp);
        stamps.insert("lidar".to_string(), lidar_stamp);
        assert!(
            sync_aligned(&stamps, &inputs(&["cam", "lidar"]), Some(50 * MS)),
            "a 30 ms spread is inside a 50 ms window"
        );
        // The discriminator, spelled out: the consumer-clock reading is not
        // merely different, it is over the window by an order of magnitude.
        assert!(consumer_clock - cam_stamp > 50 * MS);

        // The SAME case through the engine.
        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: consumer_clock,
            fires: vec![fire("fusion", consumer_clock)],
            reads: vec![
                read(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(cam_stamp),
                ),
                read(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(lidar_stamp),
                ),
            ],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(
            report.is_clean(),
            "the spread is over the stamps: {:?}",
            report.findings
        );
    }

    /// The window comparison pinned on BOTH sides: `<=` is inclusive, so a
    /// spread EQUAL to the window aligns and one nanosecond more does not.
    #[test]
    fn the_sync_window_boundary_is_inclusive_on_both_sides() {
        let base = EPOCH + 7 * MS;
        let window = 50 * MS;
        for (spread, expect_aligned) in [(window - 1, true), (window, true), (window + 1, false)] {
            let mut stamps = BTreeMap::new();
            stamps.insert("a".to_string(), base);
            stamps.insert("b".to_string(), base + spread);
            assert_eq!(
                sync_aligned(&stamps, &inputs(&["a", "b"]), Some(window)),
                expect_aligned,
                "spread {spread} against window {window}"
            );

            // And through the engine, on the same three spreads: a trace that
            // FIRES is clean iff the spread aligns.
            let nodes = vec![node(
                "fusion",
                TriggerDecl::Sync {
                    window_ns: Some(window),
                    trigger_inputs: inputs(&["a", "b"]),
                },
            )];
            let steps = vec![RecordedStep {
                step: 0,
                clock_ns: base + spread + MS,
                fires: vec![fire("fusion", base + spread + MS)],
                reads: vec![
                    read("fusion", "a", ReadOutcomeKind::DrainedBatch, 1, Some(base)),
                    read(
                        "fusion",
                        "b",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(base + spread),
                    ),
                ],
            }];
            let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
            assert_eq!(
                report.is_clean(),
                expect_aligned,
                "engine verdict at spread {spread}"
            );
        }
    }

    /// A trace claiming a fire while the spread is OUTSIDE the window is caught
    /// and named — the archetype of an edited `sync_window_ms`.
    #[test]
    fn a_sync_fire_outside_the_window_is_caught_and_named() {
        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        let steps = vec![RecordedStep {
            step: 4,
            clock_ns: EPOCH + 300 * MS,
            fires: vec![fire("fusion", EPOCH + 300 * MS)],
            reads: vec![
                read(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 100 * MS),
                ),
                // 200 ms apart against a 50 ms window.
                read(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 300 * MS),
                ),
            ],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(!report.is_clean());
        let f = &report.findings[0];
        assert_eq!(f.node_id, "fusion");
        assert_eq!(f.step, 4);
        assert_eq!(f.decider, Decider::Sync);
        assert_eq!(f.expected, StepFires::none());
        assert_eq!(f.recorded, StepFires::count(1));
        assert!(f.to_string().contains("sync alignment"), "{f}");
        assert_eq!(
            report.divergence_class(),
            Some(DivergenceClass::FireSchedule)
        );
    }

    /// `unbounded_sync` (`window_ns: None`) takes `sync_aligned`'s own
    /// `window_ns: None` arm (`Self::sync_aligned` delegates to
    /// `cerulion_core::scheduler::sync_aligned`, the shared rule): all inputs
    /// present is the whole condition, so a spread that a bounded window
    /// would refuse still fires — and a MISSING input still does not.
    #[test]
    fn unbounded_sync_fires_on_presence_alone_and_not_before() {
        let nodes = vec![node(
            "fused",
            TriggerDecl::Sync {
                window_ns: None,
                trigger_inputs: inputs(&["a", "b"]),
            },
        )];
        let steps = vec![
            // Step 0: only `a` has arrived ⇒ must NOT fire.
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![],
                reads: vec![read(
                    "fused",
                    "a",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                )],
            },
            // Step 1: `b` arrives a FULL SECOND later — no window to violate.
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 1_000 * MS,
                fires: vec![fire("fused", EPOCH + 1_000 * MS)],
                reads: vec![read(
                    "fused",
                    "b",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 1_000 * MS),
                )],
            },
        ];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        // The same stamps under a BOUNDED 50 ms window are a divergence — the
        // anti-tautology half, proving the unbounded arm is not vacuous.
        let bounded = vec![node(
            "fused",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        )];
        assert!(!verify_unrestored(&bounded, &steps, &[], RoleTrust::Declined,).is_clean());
    }

    /// A Sync input is stamped by its DRAIN, never by the
    /// node body's own read of the same port.
    ///
    /// The wire carries no role bit, so this module is handed BOTH sites'
    /// records under one `(node, input)` and has to tell them apart by KIND —
    /// which is what the kind vocabulary is for. Under Sync the body reads a
    /// SEPARATE subscriber with its own cursor, so a frame landing between the
    /// drain and the tick gives the body read a NEWER stamp; folded into the
    /// alignment map it moves `max(stamp)` and pushes a genuinely aligned pair
    /// outside its window. The step it lands in is always a step the node
    /// FIRED (a body read happens inside a tick), so the damage is precisely a
    /// false "fired while misaligned".
    ///
    /// Restoring `ReadOutcomeKind::Served` to the arrival arm fails
    /// the first half with a `Decider::Sync` finding at step 0.
    #[test]
    fn a_sync_inputs_body_read_does_not_stamp_its_alignment() {
        let cam = EPOCH + 100 * MS;
        let lidar = EPOCH + 130 * MS; // 30 ms apart — inside a 50 ms window
                                      // The frame the tick's own `try_view` served, 300 ms above `lidar`:
                                      // read as an arrival it blows the window wide open.
        let body = EPOCH + 400 * MS;
        let clock = EPOCH + 500 * MS;

        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        let drain_reads = vec![
            read("fusion", "cam", ReadOutcomeKind::DrainedBatch, 1, Some(cam)),
            read(
                "fusion",
                "lidar",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(lidar),
            ),
        ];

        let mut with_body = drain_reads.clone();
        with_body.push(read(
            "fusion",
            "cam",
            ReadOutcomeKind::Served,
            1,
            Some(body),
        ));
        with_body.push(read(
            "fusion",
            "lidar",
            ReadOutcomeKind::Served,
            1,
            Some(lidar),
        ));
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: clock,
            fires: vec![fire("fusion", clock)],
            reads: with_body,
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(
            report.is_clean(),
            "a body read is not an arrival: {:?}",
            report.findings
        );

        // ANTI-TAUTOLOGY: the SAME stamp arriving at the DRAIN really is an
        // arrival and really does break the window — so the discriminator is
        // the record's KIND, not its value, and this arm is not passing because
        // the stamp was harmless.
        //
        // The drain carries it INSTEAD OF the earlier one rather than beside
        // it: one drain record per input per step is the only shape the sync
        // drain can produce, and two would be the ambiguous
        // shape, which is stood down rather than judged — so writing the arm
        // that way would prove nothing about the kind rule.
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: clock,
            fires: vec![fire("fusion", clock)],
            reads: vec![
                read(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(body),
                ),
                read(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(lidar),
                ),
            ],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(!report.is_clean());
        assert_eq!(report.findings[0].decider, Decider::Sync);
        assert!(
            report
                .stand_downs
                .iter()
                .all(|s| s.reason != StandDownReason::AmbiguousReadSite),
            "the arm must reach the alignment rule, not the site-ambiguity gate"
        );
    }

    /// ONE arrival per input supplies ONE set, so a step recording TWO fires on
    /// one arrival each is a divergence.
    ///
    /// # The claim, and what it is not
    ///
    /// This arm does NOT read "an ALIGNED Sync step fires EXACTLY ONCE", as if
    /// `Scheduler::evaluate_node` answered `FireKind::Single` and a
    /// `check_sync` cleared the stamp map on the fire. There is no `check_sync`
    /// and Sync does not produce `FireKind::Single` (it exists
    /// only for External): per-set Sync (the DEFAULT) answers with
    /// `FireKind::Sync { max_sets }` and `tick_sync_burst` fires once per
    /// COMPLETE SET, so "exactly once" is false on every healthy burst — and
    /// the discipline that would restore it is not decidable from a bag (there
    /// is no positive LEGACY witness on the wire).
    ///
    /// The claim is the SET-SUPPLY ceiling, and on THIS shape the two
    /// answers coincide exactly: `min_i supply(i)` over one arrival per input
    /// with no carry is 1, so every assertion below survives verbatim —
    /// `expected == count(1)`, `recorded == count(2)`, the suppressible half
    /// (a suppressor takes the count DOWN, so it explains a 0 and never a 2),
    /// and the one-fire anti-tautology.
    ///
    /// The THIRD block is what the ceiling buys: the SAME two fires with TWO
    /// records per input is CLEAN, because two arrivals supply two sets. That
    /// is the per-set burst, and an "exactly once" arm calls it exit 6.
    ///
    /// Deleting the supply ceiling makes the first two blocks read
    /// clean; a `count > 1 && aligned ⇒ expected 1` arm fails the third (and
    /// `a_per_set_burst_of_aligned_sets_is_not_a_schedule_divergence`).
    #[test]
    fn an_aligned_sync_step_that_fired_twice_is_caught() {
        let a = EPOCH + 10 * MS;
        let b = EPOCH + 20 * MS; // aligned inside a 50 ms window
        let clock = EPOCH + 30 * MS;
        let reads = vec![
            read("fusion", "a", ReadOutcomeKind::DrainedBatch, 1, Some(a)),
            read("fusion", "b", ReadOutcomeKind::DrainedBatch, 1, Some(b)),
        ];

        // Plain Sync: two fires where the rule allows one.
        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        )];
        let steps = vec![RecordedStep {
            step: 3,
            clock_ns: clock,
            fires: vec![fire("fusion", clock), fire("fusion", clock)],
            reads: reads.clone(),
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(!report.is_clean());
        let f = &report.findings[0];
        assert_eq!(f.step, 3);
        assert_eq!(f.decider, Decider::Sync);
        assert_eq!(f.expected, StepFires::count(1));
        assert_eq!(f.recorded, StepFires::count(2));

        // A SUPPRESSIBLE Sync node is caught too: a suppressor can only take
        // the count DOWN to 0, so it explains a 0 and never a 2. Its
        // one-directional stand-down is still recorded.
        let throttled = vec![NodeDecl {
            throttle_ns: Some(5 * MS),
            ..node(
                "fusion",
                TriggerDecl::Sync {
                    window_ns: Some(50 * MS),
                    trigger_inputs: inputs(&["a", "b"]),
                },
            )
        }];
        let report = verify_unrestored(&throttled, &steps, &[], RoleTrust::Declined);
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.decider == Decider::Sync && f.recorded == StepFires::count(2)),
            "suppression cannot explain a SECOND fire: {:?}",
            report.findings
        );

        // ANTI-TAUTOLOGY: the same aligned step firing ONCE is clean, so the
        // arm above pins the COUNT rather than refusing alignment outright.
        let once = vec![RecordedStep {
            step: 3,
            clock_ns: clock,
            fires: vec![fire("fusion", clock)],
            reads: reads.clone(),
        }];
        assert!(verify_unrestored(&nodes, &once, &[], RoleTrust::Declined).is_clean());

        // The SAME two fires with TWO arrivals per input is CLEAN.
        // Two sets were supplied, so `tick_sync_burst` firing twice is the
        // DEFAULT discipline working — not a divergence. This block is the one
        // a `count > 1 && aligned` arm would call exit 6.
        //
        // It runs on a ROLE-STAMPED bag deliberately: on an ARCHIVED one two
        // kind-inferred drain-site records for one `(node, input)` in one step
        // are the AMBIGUITY signature, so the node would not be JUDGED at all
        // and "clean" would be a claim about the site gate rather than about
        // the supply model (an unstamped bag that survives the gate
        // carries at most one drain-site record per input per step, which is
        // exactly the shape the first two blocks drive).
        let drain = |input: &str, stamp: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                ReadSiteRole::Drain,
            )
        };
        let burst = vec![RecordedStep {
            step: 3,
            clock_ns: clock,
            fires: vec![fire("fusion", clock), fire("fusion", clock)],
            reads: vec![
                drain("a", a),
                drain("b", b),
                drain("a", a + 5 * MS),
                drain("b", b + 5 * MS),
            ],
        }];
        let clean = verify_unrestored(
            &nodes,
            &burst,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            clean.is_clean(),
            "two arrivals per input SUPPLY two sets — the per-set burst: {clean:?}"
        );
        assert!(
            clean.stand_downs.is_empty(),
            "…and the node was really JUDGED, not stood down: {:?}",
            clean.stand_downs
        );
    }

    /// A trigger input carrying reads from BOTH of
    /// its read sites stands the node DOWN — never a guessed alignment.
    ///
    /// `DrainedBatch` is not exclusively a drain-site kind: `drain_samples`
    /// stages it, the sync drain reaches it via `try_receive_timestamps`, and a
    /// node body reaches the SAME function via the `pub`
    /// `AnySubscriber::try_receive` (`NodeContext::subscriber` hands it out).
    /// Under Sync those are two subscribers with two cursors, so a body read
    /// carries a different — usually newer — stamp, and folding it into the
    /// alignment map changes the spread the scheduler actually saw.
    ///
    /// There is no record-level discriminator, so the rule keys on the one
    /// shape the drain alone cannot produce: it runs ONCE per step per trigger
    /// input, so two `DrainedBatch` records for one `(node, input)` in one step
    /// is structural evidence the edge is contaminated.
    ///
    /// Deleting the pre-pass makes the first half report a
    /// `Decider::Sync` FINDING — a divergence on a live-consistent trace.
    #[test]
    fn a_trigger_input_carrying_both_read_sites_stands_the_node_down() {
        let cam = EPOCH + 100 * MS;
        let lidar = EPOCH + 130 * MS; // 30 ms apart — inside a 50 ms window
                                      // The body's own `try_receive` popped a newer frame during the tick.
        let body = EPOCH + 400 * MS;
        let clock = EPOCH + 500 * MS;

        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: clock,
            fires: vec![fire("fusion", clock)],
            reads: vec![
                read("fusion", "cam", ReadOutcomeKind::DrainedBatch, 1, Some(cam)),
                read(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(lidar),
                ),
                // The SECOND drain-kind record on `cam` in ONE step: the sync
                // drain cannot have produced it.
                read(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(body),
                ),
            ],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(
            report.findings.is_empty(),
            "an unrecoverable alignment map must not yield a verdict: {:?}",
            report.findings
        );
        assert!(
            report
                .stand_downs
                .iter()
                .any(|s| s.decider == Decider::Sync
                    && s.reason == StandDownReason::AmbiguousReadSite),
            "…it must SAY it declined: {:?}",
            report.stand_downs
        );

        // WHOLE-RUN scope: a body that reads an input this way does so on every
        // fire, so one sighting disqualifies the node — a LATER step whose
        // stamps are plainly misaligned still yields no finding.
        let mut steps = steps;
        steps.push(RecordedStep {
            step: 1,
            clock_ns: clock + 500 * MS,
            fires: vec![fire("fusion", clock + 500 * MS)],
            reads: vec![
                read("fusion", "cam", ReadOutcomeKind::DrainedBatch, 1, Some(cam)),
                read(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(cam + 900 * MS),
                ),
            ],
        });
        assert!(
            verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined)
                .findings
                .is_empty(),
            "the stand-down covers the whole run, not one step"
        );
    }

    /// ANTI-TAUTOLOGY for the arm above: the rule keys on the IMPOSSIBLE shape,
    /// not on "a Sync node has drain records".
    ///
    /// Without this, standing every Sync node down would pass that test — and
    /// would silently retire the whole decider.
    #[test]
    fn one_drain_record_per_input_per_step_is_not_ambiguous() {
        let a = EPOCH + 10 * MS;
        let b = EPOCH + 20 * MS;
        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        )];
        // One drain record per input per step, across two steps, PLUS body
        // `Served` reads (which the site rule already excludes) — none of it is
        // the ambiguous shape.
        let steps = vec![
            RecordedStep {
                step: 0,
                clock_ns: EPOCH + 30 * MS,
                fires: vec![fire("fusion", EPOCH + 30 * MS)],
                reads: vec![
                    read("fusion", "a", ReadOutcomeKind::DrainedBatch, 1, Some(a)),
                    read("fusion", "b", ReadOutcomeKind::DrainedBatch, 1, Some(b)),
                    read("fusion", "a", ReadOutcomeKind::Served, 1, Some(a)),
                    read("fusion", "b", ReadOutcomeKind::Served, 1, Some(b)),
                ],
            },
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 60 * MS,
                fires: vec![fire("fusion", EPOCH + 60 * MS)],
                reads: vec![
                    read(
                        "fusion",
                        "a",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(a + 40 * MS),
                    ),
                    read(
                        "fusion",
                        "b",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(b + 40 * MS),
                    ),
                ],
            },
        ];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
        assert!(
            !report
                .stand_downs
                .iter()
                .any(|s| s.reason == StandDownReason::AmbiguousReadSite),
            "the ordinary shape must still be JUDGED: {:?}",
            report.stand_downs
        );

        // …and the decider is still live on it: the same edge, misaligned, is
        // still caught. Without this the arm above could pass on a rule that
        // stood every node down for some other reason.
        let mut misaligned = steps;
        misaligned[1].reads[1] = read(
            "fusion",
            "b",
            ReadOutcomeKind::DrainedBatch,
            1,
            Some(b + 900 * MS),
        );
        assert!(!verify_unrestored(&nodes, &misaligned, &[], RoleTrust::Declined,).is_clean());
    }

    /// A trigger input whose wire stamp could not be joined stands the node
    /// down rather than guessing an alignment.
    #[test]
    fn a_sync_input_with_no_joinable_stamp_stands_down() {
        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        )];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![],
            reads: vec![read("fusion", "a", ReadOutcomeKind::DrainedBatch, 1, None)],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean());
        assert_eq!(
            report.stand_downs[0].reason,
            StandDownReason::MissingWireStamp
        );
    }

    // -- FIFO pop counts ---------------------------------------------------

    /// Per-message FIFO: one pop, one fire. A step popping three frames fires
    /// three times.
    #[test]
    fn fifo_fires_match_the_read_logs_pop_counts() {
        let nodes = vec![node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        )];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![
                fire("sink", EPOCH),
                fire("sink", EPOCH),
                fire("sink", EPOCH),
            ],
            reads: vec![
                read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None),
                read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None),
                read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None),
                // A body read of an already-popped frame must NOT be counted.
                read("sink", "inp", ReadOutcomeKind::Served, 0, None),
            ],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        // The anti-tautology half: drop one fire and the mismatch is caught.
        let mut short = steps.clone();
        short[0].fires.pop();
        let bad = verify_unrestored(&nodes, &short, &[], RoleTrust::Declined);
        assert!(!bad.is_clean());
        assert_eq!(bad.findings[0].decider, Decider::FifoPop);
        assert_eq!(bad.findings[0].expected, StepFires::count(3));
        assert_eq!(bad.findings[0].recorded, StepFires::count(2));
    }

    /// The carry rule of a FIFO burst over one step, against hand oracles: no
    /// carry when fires equal the frames supplied; one frame carried out when
    /// the burst fired the cap with one frame left; a mismatch otherwise.
    #[test]
    fn a_fifo_step_carries_one_frame_out_only_at_the_burst_cap() {
        let cap = u32::try_from(cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP).unwrap();
        // Below the cap: one fire per frame, nothing carried.
        assert_eq!(fifo_step_carry(false, 3, 3, false), Ok(false));
        // A carried-in frame is fired without a pop.
        assert_eq!(fifo_step_carry(true, 2, 3, false), Ok(false));
        // The cap with one frame left over: the trailing refill carries it.
        assert_eq!(fifo_step_carry(false, cap + 1, cap, false), Ok(true));
        // A carried-in frame plus a full cap of pops carries one out again.
        assert_eq!(fifo_step_carry(true, cap, cap, false), Ok(true));
        // The step after a carry: its first fire serves the carried frame.
        assert_eq!(fifo_step_carry(true, cap - 1, cap, false), Ok(false));
        // A frame unfired below the cap.
        assert_eq!(
            fifo_step_carry(false, 5, 4, false),
            Err(FifoCarryMismatch {
                supply: 5,
                fires: 4
            })
        );
        // Two frames unfired at the cap.
        assert_eq!(
            fifo_step_carry(false, cap + 2, cap, false),
            Err(FifoCarryMismatch {
                supply: cap + 2,
                fires: cap
            })
        );
        // More fires than frames.
        assert_eq!(
            fifo_step_carry(false, 2, 3, false),
            Err(FifoCarryMismatch {
                supply: 2,
                fires: 3
            })
        );
        // A throttled node carries one frame below the cap: a refill after its
        // last fire, or a deferred first fire on the boundary's frame.
        assert_eq!(fifo_step_carry(false, 5, 4, true), Ok(true));
        assert_eq!(fifo_step_carry(false, 1, 0, true), Ok(true));
        assert_eq!(fifo_step_carry(true, 0, 1, true), Ok(false));
        // Still never two.
        assert_eq!(
            fifo_step_carry(false, 6, 4, true),
            Err(FifoCarryMismatch {
                supply: 6,
                fires: 4
            })
        );
        // The resume seed: only the first step of a resumed pass, and only one
        // fire more than pops.
        assert!(fifo_resume_seed(true, 3, 4));
        assert!(!fifo_resume_seed(false, 3, 4));
        assert!(!fifo_resume_seed(true, 3, 3));
        assert!(!fifo_resume_seed(true, 3, 5));
    }

    /// A burst that fires the cap with one frame left over pops one more frame
    /// than it fires, and the next step fires that frame without a pop: the
    /// pop-count rule reads both steps clean. Without the carry it convicts
    /// the cap step (cap + 1 pops against cap fires).
    #[test]
    fn a_capped_fifo_burst_carries_its_trailing_frame_into_the_next_step() {
        let cap = usize::try_from(cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP).unwrap();
        let nodes = vec![node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        )];
        let step = |n: u64, fires: usize, pops: usize| RecordedStep {
            step: n,
            clock_ns: EPOCH + n,
            fires: (0..fires).map(|_| fire("sink", EPOCH + n)).collect(),
            reads: (0..pops)
                .map(|_| read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None))
                .collect(),
        };
        let steps = vec![step(0, cap, cap + 1), step(1, cap, cap - 1), step(2, 3, 3)];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        // Below the cap, one frame unfired is still a finding.
        let below = vec![step(0, 3, 4)];
        let bad = verify_unrestored(&nodes, &below, &[], RoleTrust::Declined);
        assert_eq!(bad.findings.len(), 1, "{:?}", bad.findings);
        assert_eq!(bad.findings[0].expected, StepFires::count(4));
        assert_eq!(bad.findings[0].recorded, StepFires::count(3));
    }

    /// A RESUMED pass's first step fires a frame the step before the anchor
    /// popped, so it fires one more time than it pops: clean on a resumed
    /// pass, a finding on a from-start one.
    #[test]
    fn a_resumed_fifo_pass_seeds_the_frame_carried_across_its_anchor() {
        let nodes = vec![node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        )];
        let steps = vec![
            RecordedStep {
                step: 5,
                clock_ns: EPOCH,
                fires: vec![fire("sink", EPOCH), fire("sink", EPOCH)],
                reads: vec![read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None)],
            },
            RecordedStep {
                step: 6,
                clock_ns: EPOCH + 1,
                fires: vec![fire("sink", EPOCH + 1)],
                reads: vec![read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None)],
            },
        ];
        let resumed = verify(
            &nodes,
            &steps,
            &[],
            RoleTrust::Declined,
            &PassRestore::from_sync_heads(BTreeMap::new()),
            &PassStops::none(),
        );
        assert!(resumed.is_clean(), "unexpected: {:?}", resumed.findings);
        let from_start = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert_eq!(from_start.findings.len(), 1, "{:?}", from_start.findings);
    }

    // -- a FIFO node a `block` input in its rank holds, and a `block` consumer -

    /// One hand-built hold edge: its label, the `(step, relay pops, relay
    /// fires, sink body pops)` rows, and the step a relay nothing holds is
    /// convicted at.
    type HoldEdgeCase = (&'static str, Vec<(u64, u32, u32, u32)>, u64, PassStops);
    /// One hand-built step no hold explains: its label, the rows, and the
    /// finding's step, supply and recorded fires.
    type HeldFindingCase = (&'static str, Vec<(u64, u32, u32, u32)>, u64, u32, u32);

    /// A bag whose read-site roles are believed, as every bag this build
    /// records is.
    const STAMPED: RoleTrust = RoleTrust::Believed {
        consults_recorded: true,
    };

    /// What a step's pre-fire check can have done.
    fn defers(throttle_defers: bool, hold_possible: bool) -> StepDeferral {
        StepDeferral {
            throttle_defers,
            hold_possible,
        }
    }

    /// The slot record of a topic whose every frame is one fire of one of
    /// `producers` in `steps`, stamped with its step's clock, as a node built
    /// with `#[cerulion_node]` that writes its one output on every fire
    /// records it, drained one frame per body read.
    fn sent_by(steps: &[RecordedStep], producers: &[&str]) -> SlotRecord {
        SlotRecord::Counted {
            frame_stamps: steps
                .iter()
                .flat_map(|step| {
                    step.fires
                        .iter()
                        .filter(|f| producers.contains(&f.node_id.as_str()))
                        .map(move |_| step.clock_ns)
                })
                .collect(),
            drain: BodyDrain::PerFrame,
        }
    }

    /// The slot record of a topic whose frames are stamped at `clocks_us`,
    /// microseconds after [`EPOCH`], drained one frame per body read.
    fn stamped_at(clocks_us: &[u64]) -> SlotRecord {
        SlotRecord::Counted {
            frame_stamps: clocks_us.iter().map(|us| EPOCH + us * 1_000).collect(),
            drain: BodyDrain::PerFrame,
        }
    }

    /// One `block` input, `consumer.inp` at `depth`, with `record`, on a
    /// consumer whose tick replay cannot know, from a producer that sends at
    /// most one frame per fire ([`SendsPerFire::AtMostOne`]), as a
    /// `#[cerulion_node]` node does.
    fn slot(consumer: &str, depth: u64, record: SlotRecord) -> BlockHoldEdge {
        BlockHoldEdge {
            consumer_node: consumer.to_string(),
            consumer_input: "inp".to_string(),
            depth,
            record,
            reads_before: ReadsBefore::Unknown,
            producer_sends: SendsPerFire::AtMostOne,
        }
    }

    /// The one `block` edge `relay` produces into, `sink.inp` at `depth`,
    /// filled by the relay's fires in `steps`.
    fn sink_holds(depth: u64, steps: &[RecordedStep]) -> BlockHoldEdges {
        BlockHoldEdges::new(vec![slot("sink", depth, sent_by(steps, &["relay"]))])
    }

    /// A `block` edge in a node's rank, read by a node the case does not
    /// judge: the `consume = latest` rule asks only that one exists.
    fn held_in_rank() -> BlockHoldEdges {
        BlockHoldEdges::new(vec![slot("downstream", 1, SlotRecord::Unaccounted)])
    }

    /// One step at `clock_us` microseconds after [`EPOCH`]: per node `(id,
    /// trigger-drain pops, fires, body pops)`, each pop a role-stamped record
    /// (a `DrainedBatch` at the drain site, a `Served` at the body site).
    fn fifo_step(n: u64, clock_us: u64, nodes: &[(&str, u32, u32, u32)]) -> RecordedStep {
        let at = EPOCH + clock_us * 1_000;
        let drain = |id: &str| {
            read_with_role(
                id,
                "inp",
                ReadOutcomeKind::DrainedBatch,
                1,
                None,
                ReadSiteRole::Drain,
            )
        };
        let body = |id: &str| {
            read_with_role(
                id,
                "inp",
                ReadOutcomeKind::Served,
                1,
                None,
                ReadSiteRole::Body,
            )
        };
        RecordedStep {
            step: n,
            clock_ns: at,
            fires: nodes
                .iter()
                .flat_map(|&(id, _, fires, _)| (0..fires).map(move |_| fire(id, at)))
                .collect(),
            reads: nodes
                .iter()
                .flat_map(|&(id, pops, _, body_pops)| {
                    (0..pops)
                        .map(move |_| drain(id))
                        .chain((0..body_pops).map(move |_| body(id)))
                })
                .collect(),
        }
    }

    /// `(step, relay pops, relay fires, sink body pops)` rows on a 5 ms step.
    fn relay_steps(rows: &[(u64, u32, u32, u32)]) -> Vec<RecordedStep> {
        rows.iter()
            .map(|&(n, pops, fires, drained)| {
                fifo_step(
                    n,
                    n * 5_000,
                    &[("relay", pops, fires, 0), ("sink", 0, 0, drained)],
                )
            })
            .collect()
    }

    /// `steps` with `read` added to step `n`'s reads.
    fn with_read(mut steps: Vec<RecordedStep>, n: u64, read: RecordedRead) -> Vec<RecordedStep> {
        steps
            .iter_mut()
            .find(|s| s.step == n)
            .expect("the step the case names")
            .reads
            .push(read);
        steps
    }

    fn fifo_decl(
        id: &str,
        drain: FifoDrain,
        holds: BlockHoldEdges,
        throttle_ns: Option<u64>,
    ) -> NodeDecl {
        let mut decl = node(
            id,
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain,
            },
        );
        decl.may_be_held_by = holds;
        decl.throttle_ns = throttle_ns;
        decl
    }

    fn relay(holds: BlockHoldEdges) -> Vec<NodeDecl> {
        vec![fifo_decl("relay", FifoDrain::Unified, holds, None)]
    }

    /// `(node, step, expected, recorded)` of every finding.
    fn findings_of(report: &RederivationReport) -> Vec<(String, u64, StepFires, StepFires)> {
        report
            .findings
            .iter()
            .map(|f| {
                (
                    f.node_id.clone(),
                    f.step,
                    f.expected.clone(),
                    f.recorded.clone(),
                )
            })
            .collect()
    }

    fn finding(
        node: &str,
        step: u64,
        expected: u32,
        recorded: u32,
    ) -> (String, u64, StepFires, StepFires) {
        (
            node.to_string(),
            step,
            StepFires::count(expected),
            StepFires::count(recorded),
        )
    }

    /// The relay (one subscriber) and the sink (a `block` trigger input, so
    /// two subscribers; `throttle_ms = 50`) of one real recording of `src`
    /// (5 ms) -> `relay` -> `sink` (depth 2), all in one rank.
    fn ws1_nodes(relay_holds: BlockHoldEdges, sink_drain: FifoDrain) -> Vec<NodeDecl> {
        vec![
            fifo_decl("relay", FifoDrain::Unified, relay_holds, None),
            fifo_decl("sink", sink_drain, BlockHoldEdges::none(), Some(50 * MS)),
        ]
    }

    /// Rows `(step, clock in us, relay pops, relay fires, sink pops, sink
    /// fires, sink body pops)` as steps.
    fn chain_steps(rows: &[(u64, u64, u32, u32, u32, u32, u32)]) -> Vec<RecordedStep> {
        rows.iter()
            .map(|&(n, us, rp, rf, sp, sf, sb)| {
                fifo_step(n, us, &[("relay", rp, rf, 0), ("sink", sp, sf, sb)])
            })
            .collect()
    }

    /// That recording's active steps, hand-counted from its fire and read
    /// records as `(step, clock in us, relay pops, relay fires, sink pops, sink
    /// fires, sink body pops)`:
    ///
    /// * steps 1 to 3: the relay pops and fires one frame each; the sink fires
    ///   the first and its body read takes it, then counts the next two with
    ///   its throttle closed;
    /// * step 4: three frames sent, one taken, so the sink's slot is at its
    ///   depth, 2: the relay pops sequence 3 and is held;
    /// * step 11: the sink fires and its body takes one frame;
    /// * step 12: the slot has room for one, so the relay fires its held frame,
    ///   its refill pops sequence 4 and the slot holds it again; the sink
    ///   counts the relay's new frame;
    /// * steps 23 and 24, 35 and 36: the same pair again.
    fn ws1_steps() -> Vec<RecordedStep> {
        chain_steps(&[
            (1, 4_580, 1, 1, 1, 1, 1),
            (2, 9_610, 1, 1, 1, 0, 0),
            (3, 14_600, 1, 1, 1, 0, 0),
            (4, 19_620, 1, 0, 0, 0, 0),
            (11, 54_600, 0, 0, 0, 1, 1),
            (12, 55_770, 1, 1, 1, 0, 0),
            (23, 105_710, 0, 0, 0, 1, 1),
            (24, 106_840, 1, 1, 1, 0, 0),
            (35, 155_750, 0, 0, 0, 1, 1),
            (36, 156_860, 1, 1, 1, 0, 0),
        ])
    }

    /// The same chain recorded across two worker ranks by the auto partition,
    /// rank 1 holding `relay` and `sink`, hand-counted the same way: the
    /// relay fires steps 1, 3 and 4 and the sink takes the first, so the hold
    /// engages at step 5; each relay fire after a sink fire (14, 26, 38)
    /// serves the held frame.
    fn ws2_auto_steps() -> Vec<RecordedStep> {
        chain_steps(&[
            (1, 5_204, 1, 1, 1, 1, 1),
            (3, 9_952, 1, 1, 1, 0, 0),
            (4, 14_937, 1, 1, 1, 0, 0),
            (5, 19_918, 1, 0, 0, 0, 0),
            (13, 55_992, 0, 0, 0, 1, 1),
            (14, 57_139, 1, 1, 1, 0, 0),
            (25, 106_003, 0, 0, 0, 1, 1),
            (26, 107_136, 1, 1, 1, 0, 0),
            (37, 156_014, 0, 0, 0, 1, 1),
            (38, 157_141, 1, 1, 1, 0, 0),
        ])
    }

    /// The recording reads clean, the held relay on its one-frame carry and
    /// the sink on its count. Judged with nothing holding the relay, the relay
    /// is convicted at step 4 (one pop, no fire); judged as one subscriber, the
    /// sink is convicted at step 3 (a counted frame carried in, one more
    /// counted, none fired). The auto partition's recording reads the same:
    /// clean held, and convicted at step 5 with nothing holding the relay.
    #[test]
    fn a_held_relay_and_its_throttled_block_consumer_read_clean() {
        let steps = ws1_steps();
        let held = || ws1_nodes(sink_holds(2, &steps), FifoDrain::Separate);
        let clean = verify_unrestored(&held(), &steps, &[], STAMPED);
        assert!(clean.is_clean(), "unexpected: {:?}", clean.findings);
        assert!(clean.stand_downs.is_empty(), "{:?}", clean.stand_downs);
        assert_eq!(
            clean,
            verify_unrestored(&held(), &steps, &[], STAMPED),
            "two runs over one recording are one report"
        );

        let unheld = verify_unrestored(
            &ws1_nodes(BlockHoldEdges::none(), FifoDrain::Separate),
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&unheld), vec![finding("relay", 4, 1, 0)]);
        assert_eq!(
            unheld.findings[0].caveat, None,
            "the bag states the relay's drain"
        );

        let one_subscriber = verify_unrestored(
            &ws1_nodes(sink_holds(2, &steps), FifoDrain::Unified),
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&one_subscriber), vec![finding("sink", 3, 2, 0)]);

        let unaccounted = verify_unrestored(
            &ws1_nodes(
                BlockHoldEdges::new(vec![slot("sink", 2, SlotRecord::Unaccounted)]),
                FifoDrain::Separate,
            ),
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(
            findings_of(&unaccounted),
            vec![finding("relay", 4, 1, 0)],
            "a slot the bag cannot account for explains no step"
        );

        let auto = ws2_auto_steps();
        let auto_held = verify_unrestored(
            &ws1_nodes(sink_holds(2, &auto), FifoDrain::Separate),
            &auto,
            &[],
            STAMPED,
        );
        assert!(auto_held.is_clean(), "unexpected: {:?}", auto_held.findings);
        let auto_unheld = verify_unrestored(
            &ws1_nodes(BlockHoldEdges::none(), FifoDrain::Separate),
            &auto,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&auto_unheld), vec![finding("relay", 5, 1, 0)]);
    }

    /// Each rule's answer over the first steps of the recording, hand-counted:
    /// the sink's throttle covers every step from its fire at step 1 (after
    /// that fire, then 5.03 ms, 10.02 ms and 15.04 ms into its 50 ms window;
    /// at step 11, 50.02 ms on, the window has passed at the decide gate and
    /// the step's own fire covers the rest). The relay's bound reaches the
    /// slot's depth at step 3 (three frames sent, one taken), which is what
    /// excuses its step 4 pop. On a bag whose roles cannot be believed the
    /// sink's trigger-drain reads are `DrainedBatch` records, which either
    /// site mints, so nothing bounds the slot and no step is excused.
    #[test]
    fn a_step_is_excused_only_when_its_throttle_or_slot_bound_allows_it() {
        let steps = ws1_steps();
        let none = PassStops::none();
        let mut sink = PreFireDeferral::new(
            &fifo_decl(
                "sink",
                FifoDrain::Separate,
                BlockHoldEdges::none(),
                Some(50 * MS),
            ),
            false,
            &none,
        );
        let relay_decl = fifo_decl("relay", FifoDrain::Unified, sink_holds(2, &steps), None);
        let mut relay = PreFireDeferral::new(&relay_decl, false, &none);
        let mut declined = PreFireDeferral::new(&relay_decl, false, &none);
        let mut seen = Vec::new();
        for (i, step) in steps.iter().enumerate() {
            let next = steps.get(i + 1).map(|s| s.clock_ns);
            let fires: Vec<(&str, u64)> = step
                .fires
                .iter()
                .map(|f| (f.node_id.as_str(), f.fire_time_ns))
                .collect();
            let (n, at, reads) = (step.step, step.clock_ns, &step.reads);
            seen.push((
                n,
                {
                    let d = sink.step(n, at, next, &fires, reads, STAMPED);
                    (d.throttle_defers, d.hold_possible)
                },
                relay
                    .step(n, at, next, &fires, reads, STAMPED)
                    .hold_possible,
                declined
                    .step(n, at, next, &fires, reads, RoleTrust::Declined)
                    .hold_possible,
            ));
        }
        assert_eq!(
            seen[..5],
            [
                (1, (true, false), false, false),
                (2, (true, false), false, false),
                (3, (true, false), true, false),
                (4, (true, false), true, false),
                (11, (true, false), true, false),
            ]
        );
    }

    /// The throttle's line, judged by the live predicate: a gap of exactly the
    /// throttle fires, one nanosecond less defers; a node that has never fired
    /// passes. A resumed pass's node may have fired at or before its first
    /// step, so before its first fire in the pass it defers only while the
    /// current step's clock is within one throttle of the first step's.
    #[test]
    fn the_throttle_defers_exactly_where_the_live_check_does() {
        let none = PassStops::none();
        let throttled = fifo_decl(
            "sink",
            FifoDrain::Separate,
            BlockHoldEdges::none(),
            Some(50 * MS),
        );
        let mut d = PreFireDeferral::new(&throttled, false, &none);
        assert_eq!(
            d.step(0, EPOCH, None, &[], &[], STAMPED),
            defers(false, false),
            "never fired"
        );
        // The step's own fire: the check before a further fire reads it.
        assert!(
            d.step(1, EPOCH + MS, None, &[("sink", EPOCH + MS)], &[], STAMPED)
                .throttle_defers
        );
        assert!(
            d.step(2, EPOCH + 51 * MS - 1, None, &[], &[], STAMPED)
                .throttle_defers,
            "1 ns inside the window"
        );
        assert!(
            !d.step(3, EPOCH + 51 * MS, None, &[], &[], STAMPED)
                .throttle_defers,
            "exactly the throttle"
        );
        let mut resumed = PreFireDeferral::new(&throttled, true, &none);
        assert!(
            resumed
                .step(5, EPOCH, None, &[], &[], STAMPED)
                .throttle_defers,
            "a fire before the anchor"
        );
        assert!(
            resumed
                .step(6, EPOCH + 50 * MS - 1, None, &[], &[], STAMPED)
                .throttle_defers
        );
        assert!(
            !resumed
                .step(7, EPOCH + 50 * MS, None, &[], &[], STAMPED)
                .throttle_defers,
            "the window has passed"
        );
        let unthrottled = fifo_decl("sink", FifoDrain::Separate, BlockHoldEdges::none(), None);
        let mut d = PreFireDeferral::new(&unthrottled, true, &none);
        assert_eq!(
            d.step(0, EPOCH, None, &[("sink", EPOCH)], &[], STAMPED),
            defers(false, false)
        );
    }

    /// A slot's first step and a resumed pass. On a pass from the start, a
    /// frame stamped before its first step is not its send: with one frame
    /// stamped 1 ms before step 0 and one at step 1 the slot counts one, below
    /// a depth of 2. On a resumed pass the slot's count is unknown, so nothing
    /// is excused whatever it is sent, until the consumer reads its queue
    /// empty: from that read on it counts the step's own sends, two by step 8.
    #[test]
    fn a_slot_counts_from_its_first_step_and_a_resumed_one_from_an_empty_read() {
        let none = PassStops::none();
        let edge = |stamps: Vec<u64>| {
            fifo_decl(
                "relay",
                FifoDrain::Unified,
                BlockHoldEdges::new(vec![slot(
                    "sink",
                    2,
                    SlotRecord::Counted {
                        frame_stamps: stamps,
                        drain: BodyDrain::PerFrame,
                    },
                )]),
                None,
            )
        };
        let mut fresh = PreFireDeferral::new(&edge(vec![EPOCH - MS, EPOCH + MS]), false, &none);
        assert_eq!(
            fresh.step(0, EPOCH, None, &[], &[], STAMPED),
            defers(false, false)
        );
        assert_eq!(
            fresh.step(1, EPOCH + MS, None, &[], &[], STAMPED),
            defers(false, false)
        );

        let stamps = vec![EPOCH, EPOCH + 2 * MS, EPOCH + 3 * MS];
        let taken = [read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::Served,
            1,
            None,
            ReadSiteRole::Body,
        )];
        let empty = [read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::NoFrame,
            0,
            None,
            ReadSiteRole::Body,
        )];
        let mut resumed = PreFireDeferral::new(&edge(stamps), true, &none);
        assert_eq!(
            resumed.step(5, EPOCH, None, &[], &taken, STAMPED),
            defers(false, false)
        );
        assert_eq!(
            resumed.step(6, EPOCH + MS, None, &[], &empty, STAMPED),
            defers(false, false)
        );
        assert_eq!(
            resumed.step(7, EPOCH + 2 * MS, None, &[], &[], STAMPED),
            defers(false, false)
        );
        assert_eq!(
            resumed.step(8, EPOCH + 3 * MS, None, &[], &[], STAMPED),
            defers(false, true)
        );
    }

    /// The carry rules on hand-built steps. One subscriber (the relay): a step
    /// a pre-fire check can defer leaves one popped frame unfired below the
    /// cap, never two. Two subscribers (the sink): every unspent signal
    /// carries, up to the scheduler's clamp of 64.
    #[test]
    fn the_fifo_carry_rules_carry_what_a_deferred_burst_leaves() {
        let clamp = u32::try_from(cerulion_core::scheduler::DATA_PENDING_CARRY_CLAMP).unwrap();
        assert_eq!(clamp, 64, "the scheduler's clamp and burst cap");
        // The relay: one pop one fire; the onset; a held frame re-offered; a
        // held frame fired and the next frozen; a release that fires the held
        // frame and five refills.
        assert_eq!(fifo_step_carry(false, 1, 1, true), Ok(false));
        assert_eq!(fifo_step_carry(false, 1, 0, true), Ok(true));
        assert_eq!(fifo_step_carry(true, 0, 0, true), Ok(true));
        assert_eq!(fifo_step_carry(true, 1, 1, true), Ok(true));
        assert_eq!(fifo_step_carry(true, 5, 6, true), Ok(false));
        assert_eq!(
            fifo_step_carry(false, 2, 0, true),
            Err(FifoCarryMismatch {
                supply: 2,
                fires: 0
            })
        );
        assert_eq!(
            fifo_step_carry(false, 1, 2, true),
            Err(FifoCarryMismatch {
                supply: 1,
                fires: 2
            })
        );
        assert_eq!(
            fifo_step_carry(false, 1, 0, false),
            Err(FifoCarryMismatch {
                supply: 1,
                fires: 0
            })
        );
        // The sink: its counts; every signal fired; the clamp.
        assert_eq!(fifo_step_backlog(0, 1, 1, true), Ok(0));
        assert_eq!(fifo_step_backlog(1, 2, 3, false), Ok(0));
        assert_eq!(fifo_step_backlog(0, 1, 0, true), Ok(1));
        assert_eq!(fifo_step_backlog(1, 1, 0, true), Ok(2));
        assert_eq!(fifo_step_backlog(2, 0, 1, true), Ok(1));
        assert_eq!(fifo_step_backlog(60, 10, 0, true), Ok(clamp));
        assert_eq!(fifo_step_backlog(0, clamp + 1, clamp, false), Ok(0));
        // Nothing deferrable, at and below the cap: the clamped supply is the
        // mismatch's.
        assert_eq!(
            fifo_step_backlog(0, 64, 63, false),
            Err(FifoCarryMismatch {
                supply: 64,
                fires: 63
            })
        );
        assert_eq!(
            fifo_step_backlog(1, 64, 63, false),
            Err(FifoCarryMismatch {
                supply: 64,
                fires: 63
            })
        );
        assert_eq!(
            fifo_step_backlog(0, 63, 62, false),
            Err(FifoCarryMismatch {
                supply: 63,
                fires: 62
            })
        );
        assert_eq!(
            fifo_step_backlog(0, 1, 2, true),
            Err(FifoCarryMismatch {
                supply: 1,
                fires: 2
            })
        );
        // The dispatcher, the supply and the deferral, per drain.
        assert_eq!(fifo_carry_out(FifoDrain::Unified, 1, 1, 1, true), Ok(1));
        assert_eq!(fifo_carry_out(FifoDrain::Separate, 1, 1, 0, true), Ok(2));
        assert_eq!(
            fifo_carry_out(FifoDrain::Unrecorded, 0, clamp + 1, clamp, false),
            Ok(1)
        );
        assert_eq!(
            fifo_carry_out(FifoDrain::Unrecorded, 1, 1, 0, true),
            Err(FifoCarryMismatch {
                supply: 2,
                fires: 0
            })
        );
        assert_eq!(fifo_supply(FifoDrain::Separate, 60, 10), clamp);
        assert_eq!(fifo_supply(FifoDrain::Unified, 1, 70), 71);
        assert_eq!(fifo_supply(FifoDrain::Unrecorded, 1, 70), 71);
        for drain in [FifoDrain::Unified, FifoDrain::Separate] {
            assert!(fifo_carry_deferrable(drain, false, true, false));
            assert!(fifo_carry_deferrable(drain, false, false, true));
            assert!(
                !fifo_carry_deferrable(drain, true, false, false),
                "a declared throttle outside its window"
            );
        }
        assert!(fifo_carry_deferrable(
            FifoDrain::Unrecorded,
            true,
            false,
            false
        ));
        assert!(!fifo_carry_deferrable(
            FifoDrain::Unrecorded,
            false,
            true,
            true
        ));
    }

    /// The bound counts the frames the bag records on the topic, never the
    /// producers' fires. Hand-built on depth 2 as `(step, relay pops, relay
    /// fires, sink body pops)`: a relay whose step 1 fire published nothing
    /// (a filter tick) has one frame in the slot at step 2, so its step 2 pop
    /// left unfired is a finding; a relay whose one step 0 fire published two
    /// frames fills the slot, so its second pop left unfired is the hold; a
    /// second producer's frame at step 0 counts the same.
    #[test]
    fn the_slot_bound_counts_the_recorded_frames_of_the_topic() {
        let edge = |record| BlockHoldEdges::new(vec![slot("sink", 2, record)]);
        let filtered = relay_steps(&[(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 0, 0)]);
        let one_frame = verify_unrestored(&relay(edge(stamped_at(&[0]))), &filtered, &[], STAMPED);
        assert_eq!(findings_of(&one_frame), vec![finding("relay", 2, 1, 0)]);
        let both = verify_unrestored(
            &relay(edge(stamped_at(&[0, 5_000]))),
            &filtered,
            &[],
            STAMPED,
        );
        assert!(both.is_clean(), "{:?}", both.findings);

        let one_fire_two_pops = relay_steps(&[(0, 2, 1, 0)]);
        let two_frames = verify_unrestored(
            &relay(edge(stamped_at(&[0, 0]))),
            &one_fire_two_pops,
            &[],
            STAMPED,
        );
        assert!(two_frames.is_clean(), "{:?}", two_frames.findings);
        let one = verify_unrestored(
            &relay(edge(stamped_at(&[0]))),
            &one_fire_two_pops,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&one), vec![finding("relay", 0, 2, 1)]);

        let shared = vec![fifo_step(0, 0, &[("relay", 2, 1, 0), ("other", 0, 1, 0)])];
        let counted = verify_unrestored(
            &relay(edge(sent_by(&shared, &["relay", "other"]))),
            &shared,
            &[],
            STAMPED,
        );
        assert!(counted.is_clean(), "{:?}", counted.findings);
        let alone = verify_unrestored(
            &relay(edge(sent_by(&shared, &["relay"]))),
            &shared,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&alone), vec![finding("relay", 0, 2, 1)]);
    }

    /// A node any of whose edges the bag shows full can be held, and only then:
    /// rows `(0: one pop, one fire)` and `(1: one pop, no fire)` with no
    /// drain read clean on edges at depths 1 and 4, and at depths 1 and 1, and
    /// are a finding at step 1 at depths 3 and 4.
    #[test]
    fn a_node_is_held_where_any_of_its_edges_can_be_full() {
        let steps = relay_steps(&[(0, 1, 1, 0), (1, 1, 0, 0)]);
        let edges = |a: u64, b: u64| {
            BlockHoldEdges::new(vec![
                slot("sink", a, sent_by(&steps, &["relay"])),
                slot("other", b, sent_by(&steps, &["relay"])),
            ])
        };
        for (a, b) in [(1, 4), (1, 1)] {
            let report = verify_unrestored(&relay(edges(a, b)), &steps, &[], STAMPED);
            assert!(
                report.is_clean(),
                "depths {a} and {b}: {:?}",
                report.findings
            );
        }
        let neither = verify_unrestored(&relay(edges(3, 4)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&neither), vec![finding("relay", 1, 1, 0)]);
    }

    /// What the consumer's reads and its stop do to the bound, hand-built on
    /// depth 2, each a relay that leaves a pop unfired where the slot no
    /// longer holds it. The rows are `(step, relay pops, relay fires, sink body
    /// pops)`, and [`fifo_step`] node entries in the case whose sink fires with
    /// no read:
    ///
    /// * the sink stops at step 1, which releases its slot for good, so the
    ///   relay's step 2 pop is a finding;
    /// * after the relay's step 3 hold the sink takes a frame at each of steps
    ///   3 and 4 through a read that records nothing and pays the slot nothing
    ///   (`CerulionSubscriber::try_receive_one` in a bag below trace format
    ///   13; from 13 a take records its read and pays), so the slot counts two frames
    ///   its queue no longer holds; at step 5 its body reads the queue empty,
    ///   which resyncs the slot, so the frame the relay carries unfired at step
    ///   6 is a finding. Without that read the slot still counts two, and so it
    ///   does with the empty read at the drain site, which says nothing of the
    ///   body's queue. A bag whose roles cannot be believed shows no empty read
    ///   as the body's, so the rule counts two there as well, where the run
    ///   these rows narrate resynced the word; no such bag counts a slot, since
    ///   roles are believed from a trace format older than the one that holds
    ///   node stops, so that half pins the rule alone;
    /// * a truncated read stream of the sink's input loses its drains, so from
    ///   its marker at step 2 nothing bounds the slot and the step 3 frame
    ///   carried unfired is a finding; without the marker it is the hold;
    /// * one body read that drains two frames takes both off, so step 2's
    ///   second pop left unfired is a finding.
    #[test]
    fn the_bound_follows_the_consumer_reads_and_stop() {
        let stopped = relay_steps(&[(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 0, 0)]);
        let mut stops = PassStops::none();
        stops.note("sink", 1, 1, NodeStopCause::FatalError);
        let held = verify(
            &relay(sink_holds(2, &stopped)),
            &stopped,
            &[],
            STAMPED,
            &PassRestore::none(),
            &PassStops::none(),
        );
        assert!(held.is_clean(), "{:?}", held.findings);
        let released = verify(
            &relay(sink_holds(2, &stopped)),
            &stopped,
            &[],
            STAMPED,
            &PassRestore::none(),
            &stops,
        );
        assert_eq!(findings_of(&released), vec![finding("relay", 2, 1, 0)]);

        let empty = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::NoFrame,
            0,
            None,
            ReadSiteRole::Body,
        );
        let taken = || {
            vec![
                fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
                fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
                fifo_step(2, 10_000, &[("relay", 1, 1, 0)]),
                fifo_step(3, 15_000, &[("relay", 1, 0, 0), ("sink", 0, 1, 0)]),
                fifo_step(4, 20_000, &[("sink", 0, 1, 0)]),
                fifo_step(5, 25_000, &[("sink", 0, 1, 0)]),
                fifo_step(6, 30_000, &[]),
            ]
        };
        let emptied = with_read(taken(), 5, empty);
        let reset = verify_unrestored(&relay(sink_holds(2, &emptied)), &emptied, &[], STAMPED);
        assert_eq!(findings_of(&reset), vec![finding("relay", 6, 1, 0)]);
        let kept = taken();
        let not_reset = verify_unrestored(&relay(sink_holds(2, &kept)), &kept, &[], STAMPED);
        assert!(not_reset.is_clean(), "{:?}", not_reset.findings);
        // An empty read that is not the body's says nothing of the slot's
        // queue, and the rule takes none whose role it cannot believe as the
        // body's.
        let drain_site = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::NoFrame,
            0,
            None,
            ReadSiteRole::Drain,
        );
        let trigger_empty = with_read(taken(), 5, drain_site);
        let kept_by_site = verify_unrestored(
            &relay(sink_holds(2, &trigger_empty)),
            &trigger_empty,
            &[],
            STAMPED,
        );
        assert!(kept_by_site.is_clean(), "{:?}", kept_by_site.findings);
        let kept_by_trust = verify_unrestored(
            &relay(sink_holds(2, &emptied)),
            &emptied,
            &[],
            RoleTrust::Declined,
        );
        assert!(kept_by_trust.is_clean(), "{:?}", kept_by_trust.findings);

        let marker = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::Truncated,
            0,
            None,
            ReadSiteRole::Body,
        );
        let truncated_rows = [(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 0, 0), (3, 0, 0, 0)];
        let truncated = with_read(relay_steps(&truncated_rows), 2, marker);
        let lost = verify_unrestored(&relay(sink_holds(2, &truncated)), &truncated, &[], STAMPED);
        assert_eq!(findings_of(&lost), vec![finding("relay", 3, 1, 0)]);
        let whole = relay_steps(&truncated_rows);
        let bounded = verify_unrestored(&relay(sink_holds(2, &whole)), &whole, &[], STAMPED);
        assert!(bounded.is_clean(), "{:?}", bounded.findings);

        let batch = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::DrainedBatch,
            2,
            None,
            ReadSiteRole::Body,
        );
        let batched = with_read(
            relay_steps(&[(0, 1, 1, 0), (1, 1, 1, 0), (2, 2, 1, 0)]),
            1,
            batch,
        );
        let drained = verify_unrestored(&relay(sink_holds(2, &batched)), &batched, &[], STAMPED);
        assert_eq!(findings_of(&drained), vec![finding("relay", 2, 2, 1)]);
    }

    /// On a bag whose read-site roles cannot be believed, a `Served` read
    /// still drains the slot (it is minted only at a body site), and a
    /// `DrainedBatch` read, which either site mints, leaves the slot unbounded
    /// from then on. Hand-built on depth 2: the sink takes the step 1 frame,
    /// so the relay's step 2 pop left unfired is a finding under either
    /// trust; the same take as a body `DrainedBatch` keeps the slot bounded
    /// where roles are believed (step 3 is the hold) and unbounded where they
    /// are not (step 3 is a finding).
    #[test]
    fn a_bag_whose_roles_are_not_believed_counts_only_body_minted_drains() {
        let served = relay_steps(&[(0, 1, 1, 0), (1, 1, 1, 1), (2, 1, 0, 0)]);
        for trust in [STAMPED, RoleTrust::Declined] {
            let report = verify_unrestored(&relay(sink_holds(2, &served)), &served, &[], trust);
            assert_eq!(
                findings_of(&report),
                vec![finding("relay", 2, 1, 0)],
                "{trust:?}"
            );
        }
        let batch = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::DrainedBatch,
            1,
            None,
            ReadSiteRole::Body,
        );
        let batched = with_read(
            relay_steps(&[(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 1, 0), (3, 1, 0, 0)]),
            1,
            batch,
        );
        let believed = verify_unrestored(&relay(sink_holds(2, &batched)), &batched, &[], STAMPED);
        assert!(believed.is_clean(), "{:?}", believed.findings);
        let declined = verify_unrestored(
            &relay(sink_holds(2, &batched)),
            &batched,
            &[],
            RoleTrust::Declined,
        );
        assert_eq!(findings_of(&declined), vec![finding("relay", 3, 1, 0)]);
    }

    /// A resumed pass does not know what the slot held at its anchor: a relay
    /// held at depth 2 whose first resumed step pops a frame and fires none is
    /// a finding, as it is judged from a pass's start, until the consumer
    /// reads its queue empty. After such a read at step 1 and two frames
    /// sent, a pop left unfired at step 4 is the hold. A throttled
    /// consumer that never fires on a resumed pass is convicted once the
    /// window from the pass's first step has passed: the sink counts a frame
    /// a step on a 5 ms step and owes them all at step 10.
    #[test]
    fn a_resumed_pass_bounds_the_slot_and_the_throttle_from_its_first_step() {
        let resumed = PassRestore::from_sync_heads(BTreeMap::new())
            .with_stops_stated(BTreeSet::from(["relay".to_string(), "sink".to_string()]));
        let first = relay_steps(&[(0, 1, 0, 0)]);
        let holds = |steps: &[RecordedStep]| sink_holds(2, steps);
        let unknown = verify(
            &relay(holds(&first)),
            &first,
            &[],
            STAMPED,
            &resumed,
            &PassStops::none(),
        );
        assert_eq!(findings_of(&unknown), vec![finding("relay", 0, 1, 0)]);
        let from_start = verify_unrestored(&relay(holds(&first)), &first, &[], STAMPED);
        assert_eq!(findings_of(&from_start), vec![finding("relay", 0, 1, 0)]);

        let empty = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::NoFrame,
            0,
            None,
            ReadSiteRole::Body,
        );
        let after_empty = with_read(
            relay_steps(&[
                (0, 1, 1, 0),
                (1, 0, 0, 0),
                (2, 1, 1, 0),
                (3, 1, 1, 0),
                (4, 1, 0, 0),
            ]),
            1,
            empty,
        );
        let known = verify(
            &relay(holds(&after_empty)),
            &after_empty,
            &[],
            STAMPED,
            &resumed,
            &PassStops::none(),
        );
        assert!(known.is_clean(), "{:?}", known.findings);

        let sink = [fifo_decl(
            "sink",
            FifoDrain::Separate,
            BlockHoldEdges::none(),
            Some(50 * MS),
        )];
        let counting: Vec<RecordedStep> = (0..=10)
            .map(|n| fifo_step(n, n * 5_000, &[("sink", 1, 0, 0)]))
            .collect();
        let report = verify(&sink, &counting, &[], STAMPED, &resumed, &PassStops::none());
        assert_eq!(findings_of(&report), vec![finding("sink", 10, 11, 0)]);
        let inside = verify(
            &sink,
            &counting[..10],
            &[],
            STAMPED,
            &resumed,
            &PassStops::none(),
        );
        assert!(inside.is_clean(), "{:?}", inside.findings);
    }

    /// What the bag's record and the consumer's reads add to the bound,
    /// hand-built on depth 2 (depth 1 for the tie) as `(step, relay pops,
    /// relay fires, sink body pops)`:
    ///
    /// * two steps that share a clock: the relay pops a frame at the first and
    ///   fires at the second, whose frame carries the shared stamp, so the
    ///   frame is the second step's send and the first step's pop is a
    ///   finding;
    /// * a consumer whose input drains to its newest frame: after the relay's
    ///   hold through steps 2 to 4 its body read at step 4, a `Served` or a
    ///   body `DrainedBatch` read, empties the queue, so with the relay's
    ///   step 5 frame the slot counts one and the relay's step 6 pop is a
    ///   finding, where one frame per read leaves two counted;
    /// * a consumer that fires with no read of the input recorded: from the
    ///   step after it nothing bounds the slot, so the frame carried into step
    ///   3 is a finding.
    #[test]
    fn the_bound_follows_the_bags_clocks_and_the_consumer_reads() {
        let tied = vec![
            fifo_step(0, 0, &[("relay", 1, 0, 0)]),
            fifo_step(1, 0, &[("relay", 0, 1, 0)]),
        ];
        let tie = verify_unrestored(&relay(sink_holds(1, &tied)), &tied, &[], STAMPED);
        assert_eq!(findings_of(&tie), vec![finding("relay", 0, 1, 0)]);

        let rows = [
            (0, 1, 1, 0),
            (1, 1, 1, 0),
            (2, 1, 0, 0),
            (3, 0, 0, 0),
            (4, 0, 0, 1),
            (5, 0, 1, 0),
            (6, 1, 0, 0),
        ];
        let steps = relay_steps(&rows);
        let to_empty = {
            let SlotRecord::Counted { frame_stamps, .. } = sent_by(&steps, &["relay"]) else {
                unreachable!("sent_by counts")
            };
            BlockHoldEdges::new(vec![slot(
                "sink",
                2,
                SlotRecord::Counted {
                    frame_stamps,
                    drain: BodyDrain::ToEmpty,
                },
            )])
        };
        let latest = verify_unrestored(&relay(to_empty), &steps, &[], STAMPED);
        assert_eq!(findings_of(&latest), vec![finding("relay", 6, 1, 0)]);
        let per_frame = verify_unrestored(&relay(sink_holds(2, &steps)), &steps, &[], STAMPED);
        assert!(per_frame.is_clean(), "{:?}", per_frame.findings);
        // The same take as a body `DrainedBatch` read (an `accumulate` input's
        // drain) empties the queue too, and only on an input that drains to
        // its newest frame.
        let batch_rows = [
            (0, 1, 1, 0),
            (1, 1, 1, 0),
            (2, 1, 0, 0),
            (3, 0, 0, 0),
            (4, 0, 0, 0),
            (5, 0, 1, 0),
            (6, 1, 0, 0),
        ];
        let batch = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::DrainedBatch,
            1,
            None,
            ReadSiteRole::Body,
        );
        let batched = with_read(relay_steps(&batch_rows), 4, batch);
        let drained_to = |drain| {
            let SlotRecord::Counted { frame_stamps, .. } = sent_by(&batched, &["relay"]) else {
                unreachable!("sent_by counts")
            };
            BlockHoldEdges::new(vec![slot(
                "sink",
                2,
                SlotRecord::Counted {
                    frame_stamps,
                    drain,
                },
            )])
        };
        let batch_empties = verify_unrestored(
            &relay(drained_to(BodyDrain::ToEmpty)),
            &batched,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&batch_empties), vec![finding("relay", 6, 1, 0)]);
        let batch_takes_one = verify_unrestored(
            &relay(drained_to(BodyDrain::PerFrame)),
            &batched,
            &[],
            STAMPED,
        );
        assert!(batch_takes_one.is_clean(), "{:?}", batch_takes_one.findings);

        let unread_rows = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0)]),
            fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
            fifo_step(2, 10_000, &[("relay", 1, 0, 0), ("sink", 0, 1, 0)]),
            fifo_step(3, 15_000, &[("relay", 0, 0, 0)]),
        ];
        let unread = verify_unrestored(
            &relay(sink_holds(2, &unread_rows)),
            &unread_rows,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&unread), vec![finding("relay", 3, 1, 0)]);
        let quiet: Vec<RecordedStep> = unread_rows
            .iter()
            .cloned()
            .map(|mut s| {
                s.fires.retain(|f| f.node_id != "sink");
                s
            })
            .collect();
        let bounded = verify_unrestored(&relay(sink_holds(2, &quiet)), &quiet, &[], STAMPED);
        assert!(bounded.is_clean(), "{:?}", bounded.findings);
    }

    /// The hold's edges on a relay read through one subscriber, each
    /// hand-built as `(step, relay pops, relay fires, sink body pops)` on a
    /// depth-1 `block` input, every one a shape the scheduler can record: an
    /// onset at the second step (the first frame sent and not yet taken), a
    /// hold that releases in full and engages again, and a consumer that
    /// stops at step 2 and releases its slot for good, after which the relay
    /// fires everything it holds. Each reads clean for a held relay and
    /// convicts the first held step of a relay nothing holds. The stop is what
    /// the last one is judged on: after it, a step that leaves one frame
    /// unfired is a finding. With no stop known, the relay fires at step 3
    /// while the slot already counts its depth, with no read since step 0,
    /// which a slot that holds never allows, so it was released with no
    /// record: the holds at steps 1 and 2 are voided, and step 1 is the
    /// finding.
    #[test]
    fn a_held_fifo_relay_is_judged_at_every_edge_of_its_hold() {
        let stopped_at_2 = || {
            let mut stops = PassStops::none();
            stops.note("sink", 2, 1, NodeStopCause::FatalError);
            stops
        };
        let cases: Vec<HoldEdgeCase> = vec![
            (
                "onset at step 1",
                vec![(0, 1, 1, 0), (1, 1, 0, 0), (2, 0, 0, 0)],
                1,
                PassStops::none(),
            ),
            (
                "release and re-engage",
                vec![
                    (0, 1, 1, 0),
                    (1, 1, 0, 1),
                    (2, 0, 1, 1),
                    (3, 1, 1, 0),
                    (4, 1, 0, 1),
                    (5, 0, 1, 0),
                ],
                1,
                PassStops::none(),
            ),
            (
                "consumer stops",
                vec![(0, 1, 1, 0), (1, 1, 0, 0), (2, 0, 0, 0), (3, 5, 6, 0)],
                1,
                stopped_at_2(),
            ),
        ];
        let judged = |holds, steps: &[RecordedStep], stops: &PassStops| {
            verify(
                &relay(holds),
                steps,
                &[],
                STAMPED,
                &PassRestore::none(),
                stops,
            )
        };
        for (label, rows, onset, stops) in &cases {
            let steps = relay_steps(rows);
            let held = judged(sink_holds(1, &steps), &steps, stops);
            assert!(held.is_clean(), "{label}: {:?}", held.findings);
            let unheld = verify_unrestored(&relay(BlockHoldEdges::none()), &steps, &[], STAMPED);
            assert_eq!(unheld.findings.len(), 1, "{label}: {:?}", unheld.findings);
            assert_eq!(unheld.findings[0].step, *onset, "{label}");
        }
        let one_left = relay_steps(&[(0, 1, 1, 0), (1, 1, 0, 0), (2, 0, 0, 0), (3, 5, 5, 0)]);
        let after_stop = judged(sink_holds(1, &one_left), &one_left, &stopped_at_2());
        assert_eq!(findings_of(&after_stop), vec![finding("relay", 3, 6, 5)]);
        let no_stop = judged(sink_holds(1, &one_left), &one_left, &PassStops::none());
        assert_eq!(findings_of(&no_stop), vec![finding("relay", 1, 1, 0)]);
        assert_eq!(
            no_stop.findings[0].caveat,
            Some(FindingCaveat::UnrecordedRelease { release_step: 3 })
        );
    }

    /// A held relay is convicted wherever no hold explains its step: a hold at
    /// step 0, before anything was sent; a relay that freezes for good while
    /// its consumer drains (the slot has room again at step 3); two popped
    /// frames unfired; more fires than frames; a second frame unfired while
    /// one is held (the boundary re-offers a held frame, it never pops
    /// another). Depth 2 throughout.
    #[test]
    fn a_held_fifo_relay_is_still_convicted_where_no_hold_explains_it() {
        let cases: &[HeldFindingCase] = &[
            ("a hold before any frame", vec![(0, 1, 0, 0)], 0, 1, 0),
            (
                "a freeze while the consumer drains",
                vec![(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 0, 1), (3, 0, 0, 1)],
                3,
                1,
                0,
            ),
            (
                "two unfired",
                vec![(0, 1, 1, 0), (1, 1, 1, 0), (2, 2, 0, 0)],
                2,
                2,
                0,
            ),
            (
                "more fires than frames",
                vec![(0, 1, 1, 0), (1, 1, 2, 0)],
                1,
                1,
                2,
            ),
            (
                "a second frame unfired while one is held",
                vec![(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 0, 0), (3, 1, 0, 0)],
                3,
                2,
                0,
            ),
        ];
        for (label, rows, step, supply, fires) in cases {
            let steps = relay_steps(rows);
            let report = verify_unrestored(&relay(sink_holds(2, &steps)), &steps, &[], STAMPED);
            assert_eq!(
                findings_of(&report),
                vec![finding("relay", *step, *supply, *fires)],
                "{label}"
            );
            assert_eq!(
                report.findings[0].caveat, None,
                "{label}: the bag states the drain"
            );
        }
    }

    /// A throttled consumer read through two subscribers with nothing
    /// downstream: it fires at step 0 and counts one frame per step after.
    /// Every step inside its 50 ms window carries the count, and the first
    /// step past it (step 10, 50 ms after the fire) owes every counted frame.
    #[test]
    fn a_throttled_two_subscriber_consumer_owes_its_count_once_the_window_passes() {
        let sink = [fifo_decl(
            "sink",
            FifoDrain::Separate,
            BlockHoldEdges::none(),
            Some(50 * MS),
        )];
        let mut steps = vec![fifo_step(0, 0, &[("sink", 1, 1, 1)])];
        steps.extend((1..=10).map(|n| fifo_step(n, n * 5_000, &[("sink", 1, 0, 0)])));
        let report = verify_unrestored(&sink, &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("sink", 10, 10, 0)]);
        let inside = verify_unrestored(&sink, &steps[..10], &[], STAMPED);
        assert!(inside.is_clean(), "{:?}", inside.findings);
    }

    /// The middle node of a `block` chain: its own trigger input is `block`,
    /// so it reads through two subscribers, and the `block` input after it
    /// (depth 2) holds it. Hand-built as `(step, its pops, its fires, the
    /// consumer's body pops)`: it fires steps 0 to 2, the consumer taking the
    /// first; at steps 3 to 6 it counts four frames held; each release (steps
    /// 11 and 21, after the consumer's body takes a frame at steps 10 and 20)
    /// fires one while one more frame arrives. Read clean on its count, a
    /// finding at step 4 as one subscriber and at step 3 with nothing holding
    /// it.
    #[test]
    fn a_held_fifo_node_read_through_two_subscribers_carries_its_count() {
        let rows = [
            (0, 1, 1, 1),
            (1, 1, 1, 0),
            (2, 1, 1, 0),
            (3, 1, 0, 0),
            (4, 1, 0, 0),
            (5, 1, 0, 0),
            (6, 1, 0, 0),
            (10, 0, 0, 1),
            (11, 0, 1, 0),
            (12, 1, 0, 0),
            (20, 0, 0, 1),
            (21, 0, 1, 0),
            (22, 1, 0, 0),
        ];
        let steps = relay_steps(&rows);
        let mid = |drain, holds| [fifo_decl("relay", drain, holds, None)];
        let separate = verify_unrestored(
            &mid(FifoDrain::Separate, sink_holds(2, &steps)),
            &steps,
            &[],
            STAMPED,
        );
        assert!(separate.is_clean(), "unexpected: {:?}", separate.findings);
        let unified = verify_unrestored(
            &mid(FifoDrain::Unified, sink_holds(2, &steps)),
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&unified), vec![finding("relay", 4, 2, 0)]);
        let unheld = verify_unrestored(
            &mid(FifoDrain::Separate, BlockHoldEdges::none()),
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&unheld), vec![finding("relay", 3, 1, 0)]);
    }

    /// The same recording on a bag that does not record how the relay's
    /// `drop_oldest` trigger input was read: the relay is judged without the
    /// hold, convicted at step 4 (one pop, no fire), and its finding carries
    /// the caveat, since the slot was full there by the bag's own record. The sink's
    /// `block` trigger input settles its drain by declaration, so it is still
    /// read clean on its count.
    #[test]
    fn a_held_relay_whose_drain_the_bag_does_not_record_is_judged_without_the_hold() {
        let steps = ws1_steps();
        let nodes = vec![
            fifo_decl("relay", FifoDrain::Unrecorded, sink_holds(2, &steps), None),
            fifo_decl(
                "sink",
                FifoDrain::Separate,
                BlockHoldEdges::none(),
                Some(50 * MS),
            ),
        ];
        let report = verify_unrestored(&nodes, &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 4, 1, 0)]);
        assert_eq!(
            report.findings[0].caveat,
            Some(FindingCaveat::DrainUnrecordedHold)
        );
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(
            report.findings[0].to_string(),
            "fire-schedule divergence: node 'relay' step 4 FIFO pop count \u{2014} re-derived 1 \
             fire(s), recorded 0 fire(s); the bag does not record whether this node's trigger \
             input was read through one subscriber or two, so a hold by a `block` input in its \
             rank is not allowed for and can read as this divergence; a bag that records how a \
             FIFO input was read is judged with the hold"
        );
    }

    /// The caveat rides only a short step of a held node whose drain the bag
    /// does not settle, at a step where the slot was full by the bag's own record: an
    /// unthrottled node short by one, a throttled one short by two (short by
    /// one, its throttle already excuses it). Not an over-fire, not a step
    /// whose slot the bag does not show full, not a stopping step, not a node whose
    /// drain the bag states, not one nothing holds.
    #[test]
    fn the_unrecorded_drain_caveat_rides_only_a_short_step_a_hold_can_explain() {
        let short_one = relay_steps(&[(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 0, 0)]);
        let short_two = relay_steps(&[(0, 1, 1, 0), (1, 1, 1, 0), (2, 2, 0, 0)]);
        let over_fire = relay_steps(&[(0, 1, 1, 0), (1, 1, 2, 0)]);
        let before_any = relay_steps(&[(0, 1, 0, 0)]);
        let decl = |drain, holds, throttle| fifo_decl("relay", drain, holds, throttle);
        let cases: Vec<(&str, NodeDecl, &[RecordedStep], Option<FindingCaveat>)> = vec![
            (
                "held, unthrottled, short by one",
                decl(FifoDrain::Unrecorded, sink_holds(2, &short_one), None),
                &short_one,
                Some(FindingCaveat::DrainUnrecordedHold),
            ),
            (
                "held, throttled, short by two",
                decl(FifoDrain::Unrecorded, sink_holds(2, &short_two), Some(MS)),
                &short_two,
                Some(FindingCaveat::DrainUnrecordedHold),
            ),
            (
                "an over-fire",
                decl(FifoDrain::Unrecorded, sink_holds(2, &over_fire), None),
                &over_fire,
                None,
            ),
            (
                "a slot the bag does not show full",
                decl(FifoDrain::Unrecorded, sink_holds(2, &before_any), None),
                &before_any,
                None,
            ),
            (
                "a bag that records the drain",
                decl(FifoDrain::Unified, sink_holds(2, &short_two), None),
                &short_two,
                None,
            ),
            (
                "nothing holds it",
                decl(FifoDrain::Unrecorded, BlockHoldEdges::none(), None),
                &short_one,
                None,
            ),
        ];
        for (label, decl, steps, caveat) in &cases {
            let report = verify_unrestored(std::slice::from_ref(decl), steps, &[], STAMPED);
            assert_eq!(report.findings.len(), 1, "{label}: {:?}", report.findings);
            assert_eq!(report.findings[0].caveat, *caveat, "{label}");
        }
        let throttled_one = verify_unrestored(
            &[decl(
                FifoDrain::Unrecorded,
                sink_holds(2, &short_one),
                Some(MS),
            )],
            &short_one,
            &[],
            STAMPED,
        );
        assert!(throttled_one.is_clean(), "{:?}", throttled_one.findings);
        // The stopping step: the relay stops on step 1's first fire, which
        // recorded none.
        let stop_step = relay_steps(&[(0, 1, 1, 0), (1, 2, 0, 0)]);
        let mut stops = PassStops::none();
        stops.note("relay", 1, 1, NodeStopCause::FatalError);
        let stopped = verify(
            &[decl(FifoDrain::Unrecorded, sink_holds(1, &stop_step), None)],
            &stop_step,
            &[],
            STAMPED,
            &PassRestore::none(),
            &stops,
        );
        assert_eq!(stopped.findings.len(), 1, "{:?}", stopped.findings);
        assert_eq!(stopped.findings[0].caveat, None);
    }

    /// Two steps that share a clock place a frame stamped at that clock at the
    /// last of them, so a drain at the first takes a frame the bound has not
    /// counted yet: it is owed against that frame, never lost. Depth 1: the
    /// relay fires at step 0 and the sink takes the frame in the same step;
    /// step 1 shares the clock and is empty; the relay's step 2 pop left
    /// unfired is a finding, since the slot holds nothing.
    #[test]
    fn a_drain_inside_a_shared_clock_is_owed_against_its_frames() {
        let steps = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 0, 1)]),
            fifo_step(1, 0, &[]),
            fifo_step(2, 5_000, &[("relay", 1, 0, 0)]),
        ];
        let report = verify_unrestored(&relay(sink_holds(1, &steps)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 2, 1, 0)]);
    }

    /// An empty read inside steps that share a clock: the frames stamped at
    /// that clock cannot be placed before or after it, so none of them is
    /// counted, and the bound stays at or below the slot's count. Depth 1: the
    /// relay fires at steps 0 and 2, the sink takes the first frame at step 0
    /// and reads its queue empty at step 1, all three at one clock; the
    /// relay's step 3 pop left unfired is a finding. The next clock's frames
    /// count again: a step 3 that pops two and fires one fills the slot with
    /// its own frame, and the pop it left unfired is the hold.
    #[test]
    fn an_empty_read_inside_a_shared_clock_counts_none_of_its_frames() {
        let empty = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::NoFrame,
            0,
            None,
            ReadSiteRole::Body,
        );
        let shared = |last: (&'static str, u32, u32, u32)| {
            with_read(
                vec![
                    fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 0, 1)]),
                    fifo_step(1, 0, &[]),
                    fifo_step(2, 0, &[("relay", 1, 1, 0)]),
                    fifo_step(3, 5_000, &[last]),
                ],
                1,
                empty.clone(),
            )
        };
        let steps = shared(("relay", 1, 0, 0));
        let report = verify_unrestored(&relay(sink_holds(1, &steps)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 3, 1, 0)]);
        let refilled = shared(("relay", 2, 1, 0));
        let report = verify_unrestored(&relay(sink_holds(1, &refilled)), &refilled, &[], STAMPED);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// The relay's frames as the slot `sink.inp` at `depth` counts them,
    /// drained the way `drain` says.
    fn sink_slot(depth: u64, steps: &[RecordedStep], drain: BodyDrain) -> BlockHoldEdges {
        let SlotRecord::Counted { frame_stamps, .. } = sent_by(steps, &["relay"]) else {
            unreachable!("sent_by counts")
        };
        BlockHoldEdges::new(vec![slot(
            "sink",
            depth,
            SlotRecord::Counted {
                frame_stamps,
                drain,
            },
        )])
    }

    /// A latest-value consumer fire with no read recorded can hide a drain,
    /// which follows the relay's checks of that step: the step keeps its
    /// count and the slot is unknown from the next. Depth 2: the relay fires
    /// one frame at each of steps 0 and 1, the sink's step 0 read draining the
    /// first, and at step 2 the relay pops two and fires one, which fills the
    /// slot, so the pop left unfired is the hold, while the sink fires with no
    /// read. At step 3 the relay pops two and fires two, the first fire taking
    /// the frame it held, and holds the second: the slot is unknown, so the
    /// step is the finding. With the step 2 read present and believed empty,
    /// the slot is empty after step 2, the relay's two step 3 frames fill it,
    /// and the step reads clean.
    #[test]
    fn a_latest_value_consumer_fire_with_no_read_leaves_the_slot_unknown() {
        let unread = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
            fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
            fifo_step(2, 10_000, &[("relay", 2, 1, 0), ("sink", 0, 1, 0)]),
            fifo_step(3, 15_000, &[("relay", 2, 2, 0)]),
        ];
        let report = verify_unrestored(
            &relay(sink_slot(2, &unread, BodyDrain::ToEmpty)),
            &unread,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&report), vec![finding("relay", 3, 3, 2)]);

        let read_empty = with_read(
            unread.clone(),
            2,
            read_with_role(
                "sink",
                "inp",
                ReadOutcomeKind::NoFrame,
                0,
                None,
                ReadSiteRole::Body,
            ),
        );
        let report = verify_unrestored(
            &relay(sink_slot(2, &read_empty, BodyDrain::ToEmpty)),
            &read_empty,
            &[],
            STAMPED,
        );
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// The slot a consumer fire with no read left unknown is known again from
    /// the step after the consumer's next read, which empties a latest-value
    /// input. Depth 2: the sink reads at steps 0 and 2 and fires with no read
    /// at step 3, while the relay fires one frame a step. A step 4 that pops
    /// two and fires one, before any read, is the finding; with the sink
    /// reading at step 4 instead, the step 5 frame and the first of step 6
    /// fill the slot, and step 6's second pop left unfired is the hold.
    #[test]
    fn a_slot_left_unknown_by_an_unread_fire_is_known_at_the_next_read() {
        let lead = |rest: Vec<RecordedStep>| {
            let mut steps = vec![
                fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
                fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
                fifo_step(2, 10_000, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
                fifo_step(3, 15_000, &[("relay", 1, 1, 0), ("sink", 0, 1, 0)]),
            ];
            steps.extend(rest);
            steps
        };
        let judge = |steps: &[RecordedStep]| {
            verify_unrestored(
                &relay(sink_slot(2, steps, BodyDrain::ToEmpty)),
                steps,
                &[],
                STAMPED,
            )
        };
        let unknown = lead(vec![fifo_step(4, 20_000, &[("relay", 2, 1, 0)])]);
        assert_eq!(
            findings_of(&judge(&unknown)),
            vec![finding("relay", 4, 2, 1)]
        );
        let known = lead(vec![
            fifo_step(4, 20_000, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
            fifo_step(5, 25_000, &[("relay", 1, 1, 0)]),
            fifo_step(6, 30_000, &[("relay", 2, 1, 0)]),
        ]);
        let report = judge(&known);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// A FIFO input drains only at the reads its consumer's body makes, so a
    /// consumer fire that reads it not at all drains nothing and the slot
    /// keeps its count. Depth 2: the sink takes the step 0 frame, the relay's
    /// steps 1 and 2 frames fill the slot, the sink fires with no read at step
    /// 2, and the relay's step 3 pop left unfired is the hold: the steps read
    /// clean.
    #[test]
    fn a_fifo_input_its_consumer_fires_without_reading_keeps_its_count() {
        let steps = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
            fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
            fifo_step(2, 10_000, &[("relay", 1, 1, 0), ("sink", 0, 1, 0)]),
            fifo_step(3, 15_000, &[("relay", 1, 0, 0)]),
        ];
        let report = verify_unrestored(
            &relay(sink_slot(2, &steps, BodyDrain::PerFrame)),
            &steps,
            &[],
            STAMPED,
        );
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// The relay's frames as the slot `sink.inp` at `depth` counts them,
    /// drained to empty, on a consumer whose tick reads `before` ahead of
    /// `inp`.
    fn sink_slot_reading(depth: u64, steps: &[RecordedStep], before: &[&str]) -> BlockHoldEdges {
        let SlotRecord::Counted { frame_stamps, .. } = sent_by(steps, &["relay"]) else {
            unreachable!("sent_by counts")
        };
        let counted = SlotRecord::Counted {
            frame_stamps,
            drain: BodyDrain::ToEmpty,
        };
        BlockHoldEdges::new(vec![BlockHoldEdge {
            reads_before: ReadsBefore::Known(
                before
                    .iter()
                    .map(|name| ViewedInput::Context((*name).to_string()))
                    .collect(),
            ),
            ..slot("sink", depth, counted)
        }])
    }

    /// The rows of the healthy-collapse vectors: depth 2, the relay firing
    /// one frame at each of steps 0 and 1, the sink's step 0 read draining the
    /// first, then the sink firing `fires` times at step 1 with `reads` and no
    /// read of `inp`, and at step 2 the relay popping two and firing one
    /// before the sink reads `inp`.
    fn collapse_rows(fires: u32, reads: Vec<RecordedRead>) -> Vec<RecordedStep> {
        let mut steps = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
            fifo_step(1, 5_000, &[("relay", 1, 1, 0), ("sink", 0, fires, 0)]),
            fifo_step(2, 10_000, &[("relay", 2, 1, 0), ("sink", 0, 1, 1)]),
        ];
        steps[1].reads.extend(reads);
        steps
    }

    /// A read of the sink's input `input`: `kind`, popping `popped`, at
    /// `role`.
    fn sink_read(
        input: &str,
        kind: ReadOutcomeKind,
        popped: u32,
        role: ReadSiteRole,
    ) -> RecordedRead {
        read_with_role("sink", input, kind, popped, None, role)
    }

    /// The generated tick reads each input it views once per fire, in
    /// declaration order, and ends at the first that serves nothing, so a
    /// fire whose earlier input records a believed body `NoFrame` never
    /// reached the `block` input and drained nothing. On the collapse rows
    /// with the sink reading `a` ahead of `inp`, the step 1 fire ends at `a`,
    /// so the slot keeps the relay's step 1 frame; the relay's step 2 frame
    /// fills it, and the pop left unfired is the hold. A `NoFrame`
    /// whose role is not believed says nothing of where the tick ended, and a
    /// consumer whose tick replay cannot know reads nothing off it: both
    /// leave the slot unknown at step 2, and the step is the finding.
    #[test]
    fn a_fire_that_ends_before_a_latest_value_input_keeps_its_count() {
        let ended = collapse_rows(
            1,
            vec![sink_read(
                "a",
                ReadOutcomeKind::NoFrame,
                0,
                ReadSiteRole::Body,
            )],
        );
        let report = verify_unrestored(
            &relay(sink_slot_reading(2, &ended, &["a"])),
            &ended,
            &[],
            STAMPED,
        );
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let unbelieved = collapse_rows(
            1,
            vec![sink_read(
                "a",
                ReadOutcomeKind::NoFrame,
                0,
                ReadSiteRole::Unstamped,
            )],
        );
        let report = verify_unrestored(
            &relay(sink_slot_reading(2, &unbelieved, &["a"])),
            &unbelieved,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&report), vec![finding("relay", 2, 2, 1)]);

        let report = verify_unrestored(
            &relay(sink_slot(2, &ended, BodyDrain::ToEmpty)),
            &ended,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&report), vec![finding("relay", 2, 2, 1)]);
    }

    /// Each believed body `NoFrame` of an earlier `block` input stands for one
    /// fire that ended there, so a step whose fires outnumber them can hide a
    /// drain. The collapse rows with the sink firing twice at step 1: one tick
    /// ends at `a`, the other reads `a` and records no read of `inp`, so the
    /// slot is unknown at step 2 and the pop left unfired is the finding.
    #[test]
    fn fires_past_the_ones_that_ended_early_leave_the_slot_unknown() {
        let steps = collapse_rows(
            2,
            vec![
                sink_read("a", ReadOutcomeKind::NoFrame, 0, ReadSiteRole::Body),
                sink_read("a", ReadOutcomeKind::Served, 1, ReadSiteRole::Body),
            ],
        );
        let report = verify_unrestored(
            &relay(sink_slot_reading(2, &steps, &["a"])),
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&report), vec![finding("relay", 2, 2, 1)]);
    }

    /// Only an input the tick reads before the `block` input can end it
    /// there: an input read after it records its `NoFrame` on a fire that
    /// read the `block` input first, and the trigger drain's empty consult of
    /// an earlier input is not the tick's read. On the collapse rows with the
    /// step 1 `NoFrame` on `b`, which the sink reads after `inp`, or on `a` at
    /// the drain site, the slot is unknown at step 2 and the pop left unfired
    /// is the finding.
    #[test]
    fn a_no_frame_after_the_input_or_at_the_drain_ends_no_fire_before_it() {
        for (label, read) in [
            (
                "read after the input",
                sink_read("b", ReadOutcomeKind::NoFrame, 0, ReadSiteRole::Body),
            ),
            (
                "the trigger drain's consult",
                sink_read("a", ReadOutcomeKind::NoFrame, 0, ReadSiteRole::Drain),
            ),
        ] {
            let steps = collapse_rows(1, vec![read]);
            let report = verify_unrestored(
                &relay(sink_slot_reading(2, &steps, &["a"])),
                &steps,
                &[],
                STAMPED,
            );
            assert_eq!(
                findings_of(&report),
                vec![finding("relay", 2, 2, 1)],
                "{label}"
            );
        }
    }

    /// The relay's frames as the slot `sink.inp` at `depth` counts them,
    /// drained the way `drain` says, on a consumer whose tick views the
    /// trigger inputs `triggers` and the other inputs `contexts` before `inp`.
    fn sink_slot_viewing(
        depth: u64,
        steps: &[RecordedStep],
        drain: BodyDrain,
        triggers: &[&str],
        contexts: &[&str],
    ) -> BlockHoldEdges {
        let SlotRecord::Counted { frame_stamps, .. } = sent_by(steps, &["relay"]) else {
            unreachable!("sent_by counts")
        };
        let viewed = triggers
            .iter()
            .map(|name| ViewedInput::Trigger((*name).to_string()))
            .chain(
                contexts
                    .iter()
                    .map(|name| ViewedInput::Context((*name).to_string())),
            )
            .collect();
        BlockHoldEdges::new(vec![BlockHoldEdge {
            reads_before: ReadsBefore::Known(viewed),
            ..slot(
                "sink",
                depth,
                SlotRecord::Counted {
                    frame_stamps,
                    drain,
                },
            )
        }])
    }

    /// One step on a 5 ms step of the startup vectors: the relay's `(pops,
    /// fires)`, the sink's fires and body pops of `inp`, and the sink's other
    /// reads.
    fn startup_step(
        n: u64,
        relay: (u32, u32),
        sink: (u32, u32),
        reads: Vec<RecordedRead>,
    ) -> RecordedStep {
        let mut step = fifo_step(
            n,
            n * 5_000,
            &[("relay", relay.0, relay.1, 0), ("sink", 0, sink.0, sink.1)],
        );
        step.reads.extend(reads);
        step
    }

    /// The tick of a consumer whose context input has had no delivery yet
    /// ends at that input, which a step-boundary snapshot records as one body
    /// `NoFrame` served to every fire of the step, so a first fire that ends
    /// there leaves the slot counted. Depth 1, the sink's tick viewing its
    /// trigger `s` and its context `cfg` before `inp`: the relay fires one
    /// frame at step 0 and is held from step 1, the sink fires at every step,
    /// and its tick ends at `cfg` at steps 0 to 2 (`NoFrame`, one record a
    /// step, two fires at step 1). At step 3 `cfg` serves and the sink takes
    /// the frame, and at step 4 the relay fires the frame it held and holds
    /// the next. Every pop left unfired is the hold and the pass reads clean.
    /// A relay that pops at step 4 and fires nothing, with the slot empty,
    /// is the finding; so is the step after a first fire whose `cfg` read
    /// served and whose `inp` read is not recorded, a read log that never
    /// records the input; and so is a step after two fires that read the
    /// slot's input past a `block` input that was empty for one of them.
    #[test]
    fn a_first_fire_that_ends_at_a_context_input_before_its_first_delivery_keeps_the_slot() {
        let cfg = |kind, popped| sink_read("cfg", kind, popped, ReadSiteRole::Body);
        let rows = |cfg0: RecordedRead, last_relay: (u32, u32)| {
            vec![
                startup_step(0, (1, 1), (1, 0), vec![cfg0]),
                startup_step(1, (1, 0), (2, 0), vec![cfg(ReadOutcomeKind::NoFrame, 0)]),
                startup_step(2, (0, 0), (1, 0), vec![cfg(ReadOutcomeKind::NoFrame, 0)]),
                startup_step(3, (0, 0), (1, 1), vec![cfg(ReadOutcomeKind::Served, 1)]),
                startup_step(4, last_relay, (1, 1), vec![cfg(ReadOutcomeKind::Held, 0)]),
            ]
        };
        let judge = |steps: &[RecordedStep], contexts: &[&str]| {
            verify_unrestored(
                &relay(sink_slot_viewing(
                    1,
                    steps,
                    BodyDrain::ToEmpty,
                    &["s"],
                    contexts,
                )),
                steps,
                &[],
                STAMPED,
            )
        };
        let healthy = rows(cfg(ReadOutcomeKind::NoFrame, 0), (1, 1));
        let report = judge(&healthy, &["cfg"]);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let dropped = rows(cfg(ReadOutcomeKind::NoFrame, 0), (1, 0));
        assert_eq!(
            findings_of(&judge(&dropped, &["cfg"])),
            vec![finding("relay", 4, 2, 0)]
        );
        let unrecorded = rows(cfg(ReadOutcomeKind::Served, 1), (1, 1));
        assert_eq!(
            findings_of(&judge(&unrecorded, &["cfg"])),
            vec![finding("relay", 1, 1, 0)]
        );

        let a = |kind, popped| sink_read("a", kind, popped, ReadSiteRole::Body);
        let past_a = vec![
            startup_step(0, (1, 1), (1, 0), vec![a(ReadOutcomeKind::NoFrame, 0)]),
            startup_step(
                1,
                (1, 0),
                (2, 0),
                vec![
                    a(ReadOutcomeKind::NoFrame, 0),
                    a(ReadOutcomeKind::Served, 1),
                ],
            ),
            startup_step(2, (0, 0), (1, 0), vec![a(ReadOutcomeKind::NoFrame, 0)]),
        ];
        assert_eq!(
            findings_of(&judge(&past_a, &["a"])),
            vec![finding("relay", 2, 1, 0)]
        );
    }

    /// An earlier `block` input whose producer starts late ends the first
    /// fire with a live `NoFrame`, its only record at the step, so the slot
    /// stays counted. Depth 1, the sink viewing `t` and the `block` input `a`
    /// before `inp`: `a` is empty at the even steps and serves at the odd
    /// ones, where the sink takes the slot's frame; the relay fires at steps 0
    /// and 2 and is held at steps 1 and 3, and the pass reads clean.
    #[test]
    fn a_first_fire_that_ends_at_a_block_input_whose_producer_starts_late_keeps_the_slot() {
        let a = |kind, popped| sink_read("a", kind, popped, ReadSiteRole::Body);
        let steps = vec![
            startup_step(0, (1, 1), (1, 0), vec![a(ReadOutcomeKind::NoFrame, 0)]),
            startup_step(1, (1, 0), (1, 1), vec![a(ReadOutcomeKind::Served, 1)]),
            startup_step(2, (0, 1), (1, 0), vec![a(ReadOutcomeKind::NoFrame, 0)]),
            startup_step(3, (1, 0), (1, 1), vec![a(ReadOutcomeKind::Served, 1)]),
        ];
        let report = verify_unrestored(
            &relay(sink_slot_viewing(
                1,
                &steps,
                BodyDrain::ToEmpty,
                &["t"],
                &["a"],
            )),
            &steps,
            &[],
            STAMPED,
        );
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// On a resumed pass the slot is unknown until the consumer first reads
    /// its queue empty, and a first fire that ends at an earlier input does
    /// not lose it for the pass. Depth 2, the sink viewing `s` and `cfg`
    /// before `inp`: at step 0 its tick ends at `cfg`, at step 1 it reads the
    /// slot empty, the relay's frames at steps 2 and 3 fill it, and the step 3
    /// pop left unfired is the hold.
    #[test]
    fn a_resumed_pass_whose_first_fire_ends_before_the_input_is_known_at_its_first_read() {
        let cfg = |kind, popped| sink_read("cfg", kind, popped, ReadSiteRole::Body);
        let steps = vec![
            startup_step(0, (1, 1), (1, 0), vec![cfg(ReadOutcomeKind::NoFrame, 0)]),
            startup_step(1, (1, 1), (1, 1), vec![cfg(ReadOutcomeKind::Served, 1)]),
            startup_step(2, (1, 1), (0, 0), vec![]),
            startup_step(3, (2, 1), (0, 0), vec![]),
        ];
        let resumed = PassRestore::from_sync_heads(BTreeMap::new())
            .with_stops_stated(BTreeSet::from(["relay".to_string(), "sink".to_string()]));
        let report = verify(
            &relay(sink_slot_viewing(
                2,
                &steps,
                BodyDrain::ToEmpty,
                &["s"],
                &["cfg"],
            )),
            &steps,
            &[],
            STAMPED,
            &resumed,
            &PassStops::none(),
        );
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// A `sample(N)` trigger input read before the `block` input ends the
    /// fire whose frame its gate drops: the live read records `Decimated` and
    /// serves nothing. On the collapse rows with the sink viewing the trigger
    /// `s` ahead of `inp`, a `Decimated` read of `s` at step 1 keeps the
    /// count, and the relay's step 2 pop left unfired is the hold. A context
    /// input frozen at the step's boundary still serves the frame it held
    /// after a decimated snapshot, so a `Decimated` read of one ends nothing:
    /// the slot is unknown at step 2 and the pop left unfired is the finding.
    #[test]
    fn a_fire_whose_sample_gate_drops_the_trigger_frame_keeps_the_count() {
        let decimated = |input| sink_read(input, ReadOutcomeKind::Decimated, 1, ReadSiteRole::Body);
        let gated = collapse_rows(1, vec![decimated("s")]);
        let report = verify_unrestored(
            &relay(sink_slot_viewing(
                2,
                &gated,
                BodyDrain::ToEmpty,
                &["s"],
                &[],
            )),
            &gated,
            &[],
            STAMPED,
        );
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        let held = collapse_rows(1, vec![decimated("c")]);
        let report = verify_unrestored(
            &relay(sink_slot_viewing(2, &held, BodyDrain::ToEmpty, &[], &["c"])),
            &held,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&report), vec![finding("relay", 2, 2, 1)]);
    }

    /// A slot that counts past its depth from a producer that sends at most one
    /// frame per fire holds nothing from that step on: while it holds, the
    /// check stops the producer at the depth. Depth 4, a
    /// latest-value input on a consumer throttled to one fire per 50 ms, on a
    /// 20 ms step: the sink fires at steps 0, 3, 6 and so on through 30, taking
    /// every frame, so the slot never reaches 4. It stops at its step 30 fire
    /// (a `NodeError::Fatal`, which releases its slot), the relay fires one
    /// frame a step to step 39, pops a frame at step 40 and fires nothing
    /// although nothing could hold it, and fires the frame it kept and the
    /// next at step 41. With no stop known the slot counts five frames at
    /// step 35, past its depth, so it holds nothing from there and step 40 is
    /// the finding; with the stop known it is released after step 30, and step
    /// 40 is the same finding.
    #[test]
    fn a_slot_that_counts_past_its_depth_holds_nothing_from_there() {
        let steps: Vec<RecordedStep> = (0..=41)
            .map(|n| {
                let relay = match n {
                    40 => ("relay", 1, 0, 0),
                    41 => ("relay", 1, 2, 0),
                    _ => ("relay", 1, 1, 0),
                };
                if n <= 30 && n % 3 == 0 {
                    fifo_step(n, n * 20_000, &[relay, ("sink", 0, 1, 1)])
                } else {
                    fifo_step(n, n * 20_000, &[relay])
                }
            })
            .collect();
        let decls = relay(sink_slot(4, &steps, BodyDrain::ToEmpty));
        let report = verify_unrestored(&decls, &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 40, 1, 0)]);
        assert_eq!(report.findings[0].caveat, None);

        let mut stops = PassStops::none();
        stops.note("sink", 30, 1, NodeStopCause::FatalError);
        let report = verify(&decls, &steps, &[], STAMPED, &PassRestore::none(), &stops);
        assert_eq!(findings_of(&report), vec![finding("relay", 40, 1, 0)]);
    }

    /// A consumer's recorded stop releases its slot from the next step when it
    /// releases the slot live: a fatal error or a poisoned entry, though a
    /// poisoned node keeps firing; the consecutive-panic breaker releases
    /// none. Depth 2 on a FIFO input: the sink takes the step 0 frame, the
    /// relay fills the slot, the sink takes a frame at step 3 and stops
    /// there, and the relay fires one frame at step 4 and pops one at step 5
    /// that it does not fire. A poisoned sink also fires at step 4 with no
    /// read (its tick skipped); a fatal or breaker stop ends the sink's
    /// fires. Released after step 3, nothing holds the relay at step 5, so it
    /// is the finding; armed, the slot counts two there and the step is the
    /// hold.
    #[test]
    fn a_consumer_stop_releases_its_slot_where_it_does_live() {
        let judged = |cause, sink_fires_at_4| {
            let steps = vec![
                fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
                fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
                fifo_step(2, 10_000, &[("relay", 1, 1, 0)]),
                fifo_step(3, 15_000, &[("sink", 0, 1, 1)]),
                fifo_step(
                    4,
                    20_000,
                    &[("relay", 1, 1, 0), ("sink", 0, sink_fires_at_4, 0)],
                ),
                fifo_step(5, 25_000, &[("relay", 1, 0, 0)]),
            ];
            let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
            let mut stops = PassStops::none();
            stops.note_recorded(
                3,
                &StepStop {
                    node_id: "sink".to_string(),
                    rank: 0,
                    fires: NonZeroU32::MIN,
                    cause,
                },
            );
            verify(&decls, &steps, &[], STAMPED, &PassRestore::none(), &stops)
        };
        for (cause, sink_fires_at_4) in [
            (NodeStopCause::EntryPoisoned, 1),
            (NodeStopCause::FatalError, 0),
        ] {
            assert_eq!(
                findings_of(&judged(cause, sink_fires_at_4)),
                vec![finding("relay", 5, 1, 0)],
                "{cause:?}"
            );
        }
        let breaker = judged(NodeStopCause::DisabledAfterPanics, 0);
        assert!(breaker.is_clean(), "{:?}", breaker.findings);
    }

    /// Depth 2 on a FIFO input: the sink reads one frame at step 0, the relay
    /// fills the slot at steps 1 and 2, pops a frame at step 3 and fires
    /// nothing, which the full slot excuses, and at step 4 fires the frame it
    /// kept and the next: the slot then counts four with no read of it by the
    /// sink since step 0. `sink_at_3` is one more `(node, pops, fires, body
    /// pops)` entry at step 3, as [`fifo_step`] takes it.
    fn voided_hold_steps(sink_at_3: (&'static str, u32, u32, u32)) -> Vec<RecordedStep> {
        vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
            fifo_step(1, 1_000, &[("relay", 1, 1, 0)]),
            fifo_step(2, 2_000, &[("relay", 1, 1, 0)]),
            fifo_step(3, 3_000, &[("relay", 1, 0, 0), sink_at_3]),
            fifo_step(4, 4_000, &[("relay", 1, 2, 0)]),
        ]
    }

    /// A hold the slot later counts past its depth for, with no read of it by
    /// its consumer in between, is voided: from a producer that sends at most
    /// one frame per fire, a slot that holds never passes its depth, so it was
    /// released before then with no record, and the step it excused is the
    /// finding, saying why.
    #[test]
    fn a_hold_its_slot_later_counts_past_the_depth_for_is_the_finding() {
        let steps = voided_hold_steps(("relay", 0, 0, 0));
        let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
        let report = verify_unrestored(&decls, &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 3, 1, 0)]);
        assert_eq!(
            report.findings[0].caveat,
            Some(FindingCaveat::UnrecordedRelease { release_step: 4 })
        );
        assert_eq!(
            report.findings[0].to_string(),
            "fire-schedule divergence: node 'relay' step 3 FIFO pop count \u{2014} re-derived 1 \
             fire(s), recorded 0 fire(s); the recording shows every `block` slot that excused \
             this step released, the last of them at step 4, with no read by their consumers \
             in between: its producer fired while it counted its depth, or a producer that \
             sends at most one frame per fire took it past its depth; a slot that holds allows \
             neither, so each was released with no record and the hold is not allowed for"
        );
    }

    /// The step that shows the release voids the hold whatever the step's own
    /// reads give its pop count: a truncated read of the relay's input at step
    /// 4, which stands the rule down from there, comes after the void.
    #[test]
    fn a_hold_a_later_release_voids_is_the_finding_before_that_steps_stand_down() {
        let mut steps = voided_hold_steps(("relay", 0, 0, 0));
        steps[4].reads.push(read_with_role(
            "relay",
            "inp",
            ReadOutcomeKind::Truncated,
            0,
            None,
            ReadSiteRole::Drain,
        ));
        let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
        let report = verify_unrestored(&decls, &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 3, 1, 0)]);
        assert_eq!(
            report.findings[0].caveat,
            Some(FindingCaveat::UnrecordedRelease { release_step: 4 })
        );
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
    }

    /// A read of the slot by its consumer after the hold shows the slot armed
    /// at it, so a later count past the depth leaves the hold standing: the
    /// same steps with the sink reading its frame at step 3 read clean.
    #[test]
    fn a_consumer_read_after_the_hold_keeps_it() {
        let steps = voided_hold_steps(("sink", 0, 1, 1));
        let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
        let report = verify_unrestored(&decls, &steps, &[], STAMPED);
        assert!(report.is_clean(), "{:?}", report.findings);
    }

    /// A consumer read confirms every hold its slot gave since the consumer
    /// last read it. Depth 2 on a FIFO input: the sink takes the step 0 frame,
    /// the relay fills the slot and pops a frame at step 3 that it keeps
    /// unfired through step 5, the sink reads a frame at step 5, and at step 6
    /// the relay fires the frame it kept and two more, so the slot counts four
    /// with no read since step 5. The step 5 read shows the slot armed at the
    /// checks of steps 3, 4 and 5, so those holds stand and the steps read
    /// clean.
    #[test]
    fn a_consumer_read_confirms_every_hold_its_slot_gave_before_it() {
        let steps = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
            fifo_step(1, 1_000, &[("relay", 1, 1, 0)]),
            fifo_step(2, 2_000, &[("relay", 1, 1, 0)]),
            fifo_step(3, 3_000, &[("relay", 1, 0, 0)]),
            fifo_step(4, 4_000, &[]),
            fifo_step(5, 5_000, &[("sink", 0, 1, 1)]),
            fifo_step(6, 6_000, &[("relay", 2, 3, 0)]),
        ];
        let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
        let report = verify_unrestored(&decls, &steps, &[], STAMPED);
        assert!(report.is_clean(), "{:?}", report.findings);
    }

    /// A hold that lasts with no read of its slot keeps one pending excuse, its
    /// first step's, so each held step costs the same however long the hold
    /// runs. Depth 2 on a FIFO input: the sink takes the step 0 frame, the
    /// relay fills the slot and pops a frame at step 3 that it keeps unfired
    /// through step 10002, the sink never reads again, and at step 10003 the
    /// relay fires the frame it kept and two more, so the slot counts five:
    /// step 3, the first step the hold excused, is the finding, voided at step
    /// 10003.
    #[test]
    fn a_hold_of_ten_thousand_steps_with_no_read_voids_its_first_step() {
        const LAST: u64 = 10_003;
        let mut steps = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
            fifo_step(1, 1_000, &[("relay", 1, 1, 0)]),
            fifo_step(2, 2_000, &[("relay", 1, 1, 0)]),
            fifo_step(3, 3_000, &[("relay", 1, 0, 0)]),
        ];
        steps.extend((4..LAST).map(|n| fifo_step(n, n * 1_000, &[])));
        steps.push(fifo_step(LAST, LAST * 1_000, &[("relay", 2, 3, 0)]));
        let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
        let report = verify_unrestored(&decls, &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 3, 1, 0)]);
        assert_eq!(
            report.findings[0].caveat,
            Some(FindingCaveat::UnrecordedRelease { release_step: LAST })
        );
    }

    /// A hold that lasts with no read of its slot keeps one pending excuse,
    /// whatever its length: excuses with the same slots settle together, so
    /// only the first held step's stays. Depth 2 on a FIFO input, as `(step,
    /// relay pops, relay fires)`: the sink takes the step 0 frame, the relay
    /// fills the slot at steps 1 and 2, pops a frame at step 3 that it keeps
    /// unfired through step 1002, and the sink never reads again. After each
    /// of steps 0 to 2 nothing is pending; after each step from 3 on, step 3's
    /// excuse alone is.
    #[test]
    fn a_hold_with_no_read_keeps_one_pending_excuse_however_long_it_lasts() {
        const LAST: u64 = 1_002;
        let mut rows: Vec<(u64, u32, u32)> = vec![(0, 1, 1), (1, 1, 1), (2, 1, 1), (3, 1, 0)];
        rows.extend((4..=LAST).map(|n| (n, 0, 0)));
        let steps: Vec<RecordedStep> = rows
            .iter()
            .map(|&(n, pops, fires)| {
                if n == 0 {
                    fifo_step(n, 0, &[("relay", pops, fires, 0), ("sink", 0, 1, 1)])
                } else {
                    fifo_step(n, n * 1_000, &[("relay", pops, fires, 0)])
                }
            })
            .collect();
        let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
        let mut carry = FifoCarry::new(&decls[0], FifoDrain::Unified, false, &PassStops::none());
        for (at, (step, &(n, pops, fires))) in steps.iter().zip(&rows).enumerate() {
            let next_clock_ns = steps.get(at + 1).map(|s| s.clock_ns);
            let fired: Vec<(&str, u64)> = step
                .fires
                .iter()
                .map(|f| (f.node_id.as_str(), f.fire_time_ns))
                .collect();
            let judged = carry.step(
                pops,
                fires,
                n,
                step.clock_ns,
                next_clock_ns,
                &fired,
                &step.reads,
                STAMPED,
            );
            assert!(judged.outcome.is_ok(), "step {n}: {:?}", judged.outcome);
            assert_eq!(judged.voided, None, "step {n}");
            let pending: Vec<u64> = carry.pending.iter().map(|e| e.step).collect();
            let expected: &[u64] = if n >= 3 { &[3] } else { &[] };
            assert_eq!(pending, expected, "pending after step {n}");
        }
    }

    /// `edges` with every producer able to send several frames in one fire
    /// ([`SendsPerFire::Unbounded`]), as a raw FFI node can.
    fn sending_any(edges: BlockHoldEdges) -> BlockHoldEdges {
        BlockHoldEdges::new(
            edges
                .edges()
                .iter()
                .cloned()
                .map(|e| BlockHoldEdge {
                    producer_sends: SendsPerFire::Unbounded,
                    ..e
                })
                .collect(),
        )
    }

    /// Depth 1 on a FIFO input: at step 0 the relay pops two frames and fires
    /// twice, sending nothing from its first fire and two frames from its
    /// second, and the sink reads one; at step 1 the relay pops a frame and
    /// fires nothing. Each step 0 check found the slot empty, and at step 1
    /// the slot counts one, its depth, at the relay's check.
    fn two_frame_fire_steps() -> Vec<RecordedStep> {
        vec![
            fifo_step(0, 0, &[("relay", 2, 2, 0), ("sink", 0, 1, 1)]),
            fifo_step(1, 5_000, &[("relay", 1, 0, 0)]),
        ]
    }

    /// A producer that can send several frames in one fire counts past its
    /// slot's depth with nothing released: on the two-frame-fire rows the slot
    /// counts two at step 0 and one at step 1, so the step 1 pop left unfired
    /// is the hold, and the steps read clean.
    #[test]
    fn a_slot_a_several_frame_fire_counts_past_its_depth_still_holds() {
        let steps = two_frame_fire_steps();
        let decls = relay(sending_any(sink_holds(1, &steps)));
        let report = verify_unrestored(&decls, &steps, &[], STAMPED);
        assert!(report.is_clean(), "{:?}", report.findings);
    }

    /// A producer that sends at most one frame per fire stops at its slot's
    /// depth, so a count past it is a release with no record: the same
    /// two-frame-fire rows from a one-frame producer hold nothing after step 0,
    /// and the step 1 pop left unfired is the finding.
    #[test]
    fn a_slot_a_one_frame_producer_counts_past_its_depth_holds_nothing() {
        let steps = two_frame_fire_steps();
        let report = verify_unrestored(&relay(sink_holds(1, &steps)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 1, 1, 0)]);
        assert_eq!(report.findings[0].caveat, None);
    }

    /// Depth 1 on a FIFO input: at step 0 the relay pops three frames and
    /// fires twice, sending nothing and then two frames, so its check before
    /// a third fire finds the slot full; at step 1 it fires nothing and the
    /// sink reads one frame.
    fn filled_by_one_fire_steps() -> Vec<RecordedStep> {
        vec![
            fifo_step(0, 0, &[("relay", 3, 2, 0)]),
            fifo_step(1, 5_000, &[("sink", 0, 1, 1)]),
        ]
    }

    /// A fire that sends several frames fills its slot at its own step, and
    /// the hold that follows stands: from a producer that can send several
    /// frames in one fire the step 0 frame left unfired is the hold, and the
    /// steps read clean; from a one-frame producer the slot counts past its
    /// depth at step 0, so nothing holds there and step 0 is the finding.
    #[test]
    fn a_several_frame_fire_that_fills_its_slot_excuses_its_steps_unfired_frame() {
        let steps = filled_by_one_fire_steps();
        let any = verify_unrestored(
            &relay(sending_any(sink_holds(1, &steps))),
            &steps,
            &[],
            STAMPED,
        );
        assert!(any.is_clean(), "{:?}", any.findings);
        let one = verify_unrestored(&relay(sink_holds(1, &steps)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&one), vec![finding("relay", 0, 3, 2)]);
    }

    /// Depth 1 on a FIFO input: the relay fires one frame at step 0 and the
    /// sink never reads; the relay pops a frame at step 1 that it keeps
    /// unfired, which the full slot excuses, and fires it at step 2; the
    /// slot's record says what that fire sent.
    fn fire_at_full_steps() -> Vec<RecordedStep> {
        vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0)]),
            fifo_step(1, 5_000, &[("relay", 1, 0, 0)]),
            fifo_step(2, 10_000, &[("relay", 0, 1, 0)]),
        ]
    }

    /// A producer that fires while its slot already counts its depth was
    /// released with no record, whatever the fire sends: its check holds it
    /// there. On the fire-at-full rows, from a producer that can send several
    /// frames in one fire, the step 2 fire comes at a count of one, the depth,
    /// so the step 1 hold is voided with the caveat, whether the fire sends a
    /// frame or none; the same holds where the step 0 fires sent two frames
    /// and the count before step 2 is two.
    #[test]
    fn a_producer_that_fires_at_a_full_slot_was_released_whatever_it_sends() {
        let steps = fire_at_full_steps();
        let voided = |report: &RederivationReport| {
            assert_eq!(findings_of(report), vec![finding("relay", 1, 1, 0)]);
            assert_eq!(
                report.findings[0].caveat,
                Some(FindingCaveat::UnrecordedRelease { release_step: 2 })
            );
        };
        let nothing_sent = BlockHoldEdges::new(vec![BlockHoldEdge {
            producer_sends: SendsPerFire::Unbounded,
            ..slot("sink", 1, stamped_at(&[0]))
        }]);
        voided(&verify_unrestored(
            &relay(nothing_sent),
            &steps,
            &[],
            STAMPED,
        ));
        let one_sent = relay(sending_any(sink_holds(1, &steps)));
        voided(&verify_unrestored(&one_sent, &steps, &[], STAMPED));
        let mut above = steps.clone();
        above[0] = fifo_step(0, 0, &[("relay", 2, 2, 0)]);
        let above_decls = relay(sending_any(sink_holds(1, &above)));
        voided(&verify_unrestored(&above_decls, &above, &[], STAMPED));
    }

    /// Depth 1 on a latest-value input: the relay fires once at step 0 and
    /// sends two frames, pops a frame at step 1 that it keeps unfired through
    /// step 2, at which the sink reads the queue empty, and fires the kept
    /// frame at step 3, sending two more. The relay's check found the slot
    /// empty at each fire, and at its depth at steps 1 and 2.
    fn one_fire_two_frames_steps() -> Vec<RecordedStep> {
        vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0)]),
            fifo_step(1, 5_000, &[("relay", 1, 0, 0)]),
            fifo_step(2, 10_000, &[("sink", 0, 1, 1)]),
            fifo_step(3, 15_000, &[("relay", 0, 1, 0)]),
        ]
    }

    /// The one-fire-two-frames rows' slot, at depth 1 on a latest-value input,
    /// its frames stamped at steps 0 and 3, from a producer that sends as
    /// `producer_sends` says.
    fn one_fire_two_frames_slot(producer_sends: SendsPerFire) -> BlockHoldEdges {
        BlockHoldEdges::new(vec![BlockHoldEdge {
            producer_sends,
            ..slot(
                "sink",
                1,
                SlotRecord::Counted {
                    frame_stamps: [0, 0, 15_000, 15_000]
                        .iter()
                        .map(|us| EPOCH + us * 1_000)
                        .collect(),
                    drain: BodyDrain::ToEmpty,
                },
            )
        }])
    }

    /// One fire that sends two frames takes its slot past the depth with
    /// nothing released when its producer can send several frames in one
    /// fire: the one-fire-two-frames rows then hold at steps 1 and 2 and read
    /// clean. From a producer that sends at most one frame per fire the same
    /// count shows a release at step 0, so nothing holds at step 1 and it is
    /// the finding.
    #[test]
    fn a_fire_that_sends_two_frames_holds_its_slot_by_what_its_producer_can_send() {
        let steps = one_fire_two_frames_steps();
        let edge = one_fire_two_frames_slot;
        let any = verify_unrestored(&relay(edge(SendsPerFire::Unbounded)), &steps, &[], STAMPED);
        assert!(any.is_clean(), "{:?}", any.findings);
        let one = verify_unrestored(&relay(edge(SendsPerFire::AtMostOne)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&one), vec![finding("relay", 1, 1, 0)]);
    }

    /// The several-frame, fire-at-full and one-fire-two-frames rows judged
    /// twice give one report each time, field for field and in its rendering.
    #[test]
    fn the_several_frame_and_fire_at_full_rows_judge_the_same_twice() {
        let two = two_frame_fire_steps();
        let filled = filled_by_one_fire_steps();
        let full = fire_at_full_steps();
        let one_fire = one_fire_two_frames_steps();
        let cases = [
            (relay(sending_any(sink_holds(1, &two))), two.clone()),
            (relay(sink_holds(1, &two)), two),
            (relay(sending_any(sink_holds(1, &filled))), filled.clone()),
            (relay(sink_holds(1, &filled)), filled),
            (relay(sending_any(sink_holds(1, &full))), full),
            (
                relay(one_fire_two_frames_slot(SendsPerFire::Unbounded)),
                one_fire.clone(),
            ),
            (
                relay(one_fire_two_frames_slot(SendsPerFire::AtMostOne)),
                one_fire,
            ),
        ];
        for (decls, steps) in &cases {
            let first = verify_unrestored(decls, steps, &[], STAMPED);
            let second = verify_unrestored(decls, steps, &[], STAMPED);
            assert_eq!(first, second);
            assert_eq!(format!("{first:?}"), format!("{second:?}"));
        }
    }

    /// A slot its consumer's stop has released counts past its depth after the
    /// stop with nothing wrong: the same steps with the sink stopped by a
    /// fatal error at its step 3 fire, which returned before it read the input
    /// (a tick replay cannot see into, so the fire drains nothing), keep the
    /// step 3 hold.
    #[test]
    fn a_slot_released_by_its_consumers_stop_is_not_held_to_its_depth() {
        let steps = voided_hold_steps(("sink", 0, 1, 0));
        let decls = relay(sink_slot(2, &steps, BodyDrain::PerFrame));
        let mut stops = PassStops::none();
        stops.note("sink", 3, 1, NodeStopCause::FatalError);
        let report = verify(&decls, &steps, &[], STAMPED, &PassRestore::none(), &stops);
        assert!(report.is_clean(), "{:?}", report.findings);
    }

    /// An empty read leaves the slot empty. Depth 2: the sink takes the step 0
    /// frame and the relay fills the slot. After the relay's step 3 hold the
    /// sink takes a frame through a read that records nothing and pays the
    /// slot nothing (`CerulionSubscriber::try_receive_one` in a bag below trace
    /// format 13; from 13 a take records its read and pays), so the slot
    /// counts one frame its queue no longer holds; it reads the other at step
    /// 4, and at step 5 reads the frame the relay fires there and then reads
    /// its queue empty, which leaves the slot empty. The relay's step 6 pop of
    /// two and fire of one then leaves a frame unfired with one frame in the
    /// slot, which is a finding; without the empty read the slot counts two
    /// there and the step is the hold.
    #[test]
    fn an_empty_read_leaves_the_slot_empty() {
        let empty = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::NoFrame,
            0,
            None,
            ReadSiteRole::Body,
        );
        let rows = || {
            vec![
                fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 1)]),
                fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
                fifo_step(2, 10_000, &[("relay", 1, 1, 0)]),
                fifo_step(3, 15_000, &[("relay", 1, 0, 0), ("sink", 0, 1, 0)]),
                fifo_step(4, 20_000, &[("sink", 0, 1, 1)]),
                fifo_step(5, 25_000, &[("relay", 0, 1, 0), ("sink", 0, 1, 1)]),
                fifo_step(6, 30_000, &[("relay", 2, 1, 0)]),
            ]
        };
        let kept = rows();
        let report = verify_unrestored(&relay(sink_holds(2, &kept)), &kept, &[], STAMPED);
        assert!(report.is_clean(), "{:?}", report.findings);
        let steps = with_read(rows(), 5, empty);
        let report = verify_unrestored(&relay(sink_holds(2, &steps)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 6, 2, 1)]);
    }

    /// A take takes one frame off the slot and leaves the rest counted, on a
    /// latest-value input as on a FIFO one: unlike a `Served` read of a
    /// latest-value input, which drains its queue to the newest frame, a
    /// `Taken` read empties nothing.
    ///
    /// Hand oracle, depth 2: the relay sends one frame at each of steps 0 to
    /// 3, and the sink takes one at steps 0 and 2. The slot counts 0, 1, 1, 2
    /// after steps 0 to 3, so at step 4 it is full and the relay's pop left
    /// unfired is the hold: clean on both drains. The same steps with the
    /// takes recorded as `Served` reads of a latest-value input empty the slot
    /// at step 2, so it counts 1 at step 4 and the pop is a finding; on a FIFO
    /// input a `Served` read takes one frame too, and the steps read clean.
    #[test]
    fn a_take_leaves_the_frames_behind_it_counted_on_every_drain() {
        let rows = |kind: ReadOutcomeKind| {
            let take = || read_with_role("sink", "inp", kind, 1, None, ReadSiteRole::Body);
            let steps = vec![
                fifo_step(0, 0, &[("relay", 1, 1, 0), ("sink", 0, 1, 0)]),
                fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
                fifo_step(2, 10_000, &[("relay", 1, 1, 0), ("sink", 0, 1, 0)]),
                fifo_step(3, 15_000, &[("relay", 1, 1, 0)]),
                fifo_step(4, 20_000, &[("relay", 1, 0, 0)]),
            ];
            with_read(with_read(steps, 0, take()), 2, take())
        };
        let judge = |kind: ReadOutcomeKind, drain: BodyDrain| {
            let steps = rows(kind);
            verify_unrestored(&relay(sink_slot(2, &steps, drain)), &steps, &[], STAMPED)
        };
        for drain in [BodyDrain::ToEmpty, BodyDrain::PerFrame] {
            let report = judge(ReadOutcomeKind::Taken, drain);
            assert!(report.is_clean(), "{drain:?}: {:?}", report.findings);
        }
        assert_eq!(
            findings_of(&judge(ReadOutcomeKind::Served, BodyDrain::ToEmpty)),
            vec![finding("relay", 4, 1, 0)]
        );
        let report = judge(ReadOutcomeKind::Served, BodyDrain::PerFrame);
        assert!(report.is_clean(), "{:?}", report.findings);
    }

    /// A read of a latest-value input empties the slot, the frame its own step
    /// sent included, since a producer sends before its consumer reads; on a
    /// resumed pass that read is the one that makes the slot known. Depth 1:
    /// the relay fires at step 0 and the sink fires and its latest-value read
    /// takes the frame, so the relay's step 1 pop left unfired is a finding.
    /// With the slot known from that read, a step 1 fire fills it, and the
    /// relay's step 2 pop left unfired is the hold: that pass reads clean,
    /// where a slot still unknown would convict it.
    #[test]
    fn a_latest_value_read_on_a_resumed_pass_empties_the_slot_of_its_steps_own_frame() {
        let judge = |steps: &[RecordedStep]| {
            let SlotRecord::Counted { frame_stamps, .. } = sent_by(steps, &["relay"]) else {
                unreachable!("sent_by counts")
            };
            let holds = BlockHoldEdges::new(vec![slot(
                "sink",
                1,
                SlotRecord::Counted {
                    frame_stamps,
                    drain: BodyDrain::ToEmpty,
                },
            )]);
            let resumed = PassRestore::from_sync_heads(BTreeMap::new())
                .with_stops_stated(BTreeSet::from(["relay".to_string(), "sink".to_string()]));
            verify(
                &relay(holds),
                steps,
                &[],
                STAMPED,
                &resumed,
                &PassStops::none(),
            )
        };
        let read = fifo_step(0, 0, &[("relay", 0, 1, 0), ("sink", 1, 1, 1)]);
        let emptied = vec![read.clone(), fifo_step(1, 5_000, &[("relay", 1, 0, 0)])];
        assert_eq!(
            findings_of(&judge(&emptied)),
            vec![finding("relay", 1, 1, 0)]
        );
        let known = vec![
            read,
            fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
            fifo_step(2, 10_000, &[("relay", 1, 0, 0)]),
        ];
        let report = judge(&known);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
    }

    /// A frame whose stamp no step's clock carries counts at the next step,
    /// with that step's own: at depth 3 the relay's frame at 0 ms, one stamped
    /// at 2 ms and one at the 5 ms step fill the slot there, so the relay's
    /// step 1 pop left unfired is the hold. Without the 5 ms frame it is a
    /// finding. A bag the replay accepts holds no such frame (the recording
    /// consistency check refuses one, exit 2); this pins the count's
    /// arithmetic, not a recording a run can make.
    #[test]
    fn a_frame_stamped_between_two_steps_counts_at_the_next_with_its_own() {
        let steps = vec![
            fifo_step(0, 0, &[("relay", 1, 1, 0)]),
            fifo_step(1, 5_000, &[("relay", 1, 0, 0)]),
        ];
        let holds = |frame_stamps: Vec<u64>| {
            BlockHoldEdges::new(vec![slot(
                "sink",
                3,
                SlotRecord::Counted {
                    frame_stamps,
                    drain: BodyDrain::PerFrame,
                },
            )])
        };
        let held = verify_unrestored(
            &relay(holds(vec![EPOCH, EPOCH + 2 * MS, EPOCH + 5 * MS])),
            &steps,
            &[],
            STAMPED,
        );
        assert!(held.is_clean(), "unexpected: {:?}", held.findings);
        let short = verify_unrestored(
            &relay(holds(vec![EPOCH, EPOCH + 2 * MS])),
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(findings_of(&short), vec![finding("relay", 1, 1, 0)]);
    }

    /// A resumed pass knows nothing of the slot before its consumer reads it
    /// empty, so frames sent in the pass do not prove a hold: at depth 1 a
    /// fire at step 0 then a pop left unfired at step 1 is a finding, and at
    /// depth 2 two fires then a pop left unfired at step 2. From the pass's
    /// start each of those slots is full and reads clean.
    #[test]
    fn a_resumed_slot_is_unknown_until_its_consumer_reads_it_empty() {
        let resumed = PassRestore::from_sync_heads(BTreeMap::new())
            .with_stops_stated(BTreeSet::from(["relay".to_string(), "sink".to_string()]));
        for (depth, rows, step) in [
            (1, vec![(0, 1, 1, 0), (1, 1, 0, 0)], 1),
            (2, vec![(0, 1, 1, 0), (1, 1, 1, 0), (2, 1, 0, 0)], 2),
        ] {
            let steps = relay_steps(&rows);
            let unknown = verify(
                &relay(sink_holds(depth, &steps)),
                &steps,
                &[],
                STAMPED,
                &resumed,
                &PassStops::none(),
            );
            assert_eq!(
                findings_of(&unknown),
                vec![finding("relay", step, 1, 0)],
                "depth {depth}"
            );
            let from_start =
                verify_unrestored(&relay(sink_holds(depth, &steps)), &steps, &[], STAMPED);
            assert!(
                from_start.is_clean(),
                "depth {depth}: {:?}",
                from_start.findings
            );
        }
    }

    /// Only a read the bound counts as the consumer's body read shows its
    /// reads are recorded: a consumer that fires with only a trigger-drain
    /// record of the input leaves the slot unbounded from that step, so the
    /// frame carried into step 3 is a finding.
    #[test]
    fn only_a_body_read_shows_the_consumers_reads_are_recorded() {
        let drain_only = read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::DrainedBatch,
            1,
            None,
            ReadSiteRole::Drain,
        );
        let steps = with_read(
            vec![
                fifo_step(0, 0, &[("relay", 1, 1, 0)]),
                fifo_step(1, 5_000, &[("relay", 1, 1, 0)]),
                fifo_step(2, 10_000, &[("relay", 1, 0, 0), ("sink", 0, 1, 0)]),
                fifo_step(3, 15_000, &[("relay", 0, 0, 0)]),
            ],
            2,
            drain_only,
        );
        let report = verify_unrestored(&relay(sink_holds(2, &steps)), &steps, &[], STAMPED);
        assert_eq!(findings_of(&report), vec![finding("relay", 3, 1, 0)]);
    }

    // -- a Period or Sync node a `block` input in its rank holds -------------

    /// One recorded step: its clock and fires, as nanoseconds after
    /// [`EPOCH`], plus per FIFO node `(id, trigger pops, fires, body pops)`.
    fn timed_step(
        n: u64,
        clock: u64,
        fires_at: &[(&str, u64)],
        fifo: &[(&str, u32, u32, u32)],
    ) -> RecordedStep {
        let mut built = fifo_step(n, 0, fifo);
        built.clock_ns = EPOCH + clock;
        for f in &mut built.fires {
            f.fire_time_ns = EPOCH + clock;
        }
        built
            .fires
            .extend(fires_at.iter().map(|&(id, at)| fire(id, EPOCH + at)));
        built
    }

    /// The `block` edge `src` sends into, `sink.inp` at `depth`, filled by
    /// `src`'s fires in `steps`: a fire's frame carries its step's clock, not
    /// its deadline.
    fn src_holds(depth: u64, steps: &[RecordedStep]) -> BlockHoldEdges {
        BlockHoldEdges::new(vec![slot("sink", depth, sent_by(steps, &["src"]))])
    }

    /// The note of `node` judged by `rule` with a hold allowed for.
    fn held_note(node: &str, rule: HeldRule) -> HoldAllowedForNote {
        HoldAllowedForNote {
            node_id: node.to_string(),
            rule,
        }
    }

    fn held_period(interval_ns: u64, max_catchup: Option<u32>, holds: BlockHoldEdges) -> NodeDecl {
        let mut decl = node("src", period(interval_ns, max_catchup));
        decl.may_be_held_by = holds;
        decl
    }

    /// One real recording of `src` (5 ms period) -> `sink` (`block`, depth 2,
    /// `throttle_ms = 50`) in one rank, hand-counted from its first seven
    /// steps, the clocks and fire instants in ns:
    ///
    /// * steps 1 to 3: `src` fires its 5 ms schedule (4.8285, 9.8285, 14.8285
    ///   ms); the sink fires the first frame, its body takes it, and it counts
    ///   the next two;
    /// * step 4 (54.89 ms): three frames sent and one taken, so the slot is at
    ///   its depth: `src` is held at the decide gate and fires none of the
    ///   four catch-up fires it owes (`max_catchup` 4: 19.8285 to 34.8285 ms);
    ///   the sink fires one and takes it;
    /// * step 5: `src` fires the first owed instant (19.8285 ms) into the
    ///   place that freed, and the re-check holds the rest; the sink counts it;
    /// * steps 6 and 7: the same, from 24.8285 ms.
    fn ws3_steps() -> Vec<RecordedStep> {
        vec![
            timed_step(1, 4_844_917, &[("src", 4_828_500)], &[("sink", 1, 1, 1)]),
            timed_step(2, 9_868_084, &[("src", 9_828_500)], &[("sink", 1, 0, 0)]),
            timed_step(3, 14_862_167, &[("src", 14_828_500)], &[("sink", 1, 0, 0)]),
            timed_step(4, 54_891_167, &[], &[("sink", 0, 1, 1)]),
            timed_step(5, 56_149_584, &[("src", 19_828_500)], &[("sink", 1, 0, 0)]),
            timed_step(6, 104_936_834, &[], &[("sink", 0, 1, 1)]),
            timed_step(7, 106_126_542, &[("src", 24_828_500)], &[("sink", 1, 0, 0)]),
        ]
    }

    fn ws3_nodes(src_holds: BlockHoldEdges) -> Vec<NodeDecl> {
        vec![
            held_period(5 * MS, Some(4), src_holds),
            fifo_decl(
                "sink",
                FifoDrain::Separate,
                BlockHoldEdges::none(),
                Some(50 * MS),
            ),
        ]
    }

    /// The recording reads clean with the held source judged on every step:
    /// the hold is noted once, at step 4, as a judged note and not a
    /// stand-down, and its next deadline is the first owed instant it did not
    /// fire. Judged with
    /// nothing holding it, step 4 is a `period_ms` schedule finding: four
    /// owed fires re-derived at their instants, none recorded.
    #[test]
    fn a_held_period_producer_is_judged_on_the_prefix_of_its_owed_fires() {
        let steps = ws3_steps();
        let held = verify_unrestored(&ws3_nodes(src_holds(2, &steps)), &steps, &[], STAMPED);
        assert!(held.is_clean(), "unexpected: {:?}", held.findings);
        assert!(held.stand_downs.is_empty(), "{:?}", held.stand_downs);
        assert_eq!(
            held.holds_allowed_for,
            vec![held_note("src", HeldRule::Period)]
        );
        assert_eq!(held.holds_allowed_for[0].rule.code(), "period_block_held");
        assert_eq!(
            held.holds_allowed_for[0].to_string(),
            "node 'src' period_ms schedule: judged with a hold allowed for, since a block input \
             in its own rank reads a topic the node produces and its pre-fire check can hold the \
             period fires a step owed with no record in the bag; at a step where the bag shows \
             the slot full the node is judged on the first fires it owed, unless every slot that \
             held it there shows a release with no record before its consumer next reads it, and \
             the rest of its schedule is still judged (report-only; the allowance can only drop a \
             finding, never invent one)"
        );
        assert_eq!(
            held,
            verify_unrestored(&ws3_nodes(src_holds(2, &steps)), &steps, &[], STAMPED)
        );

        let unheld = verify_unrestored(&ws3_nodes(BlockHoldEdges::none()), &steps, &[], STAMPED);
        assert_eq!(unheld.findings.len(), 1, "{:?}", unheld.findings);
        let finding = &unheld.findings[0];
        assert_eq!((finding.node_id.as_str(), finding.step), ("src", 4));
        assert_eq!(
            finding.expected,
            StepFires::at(vec![
                EPOCH + 19_828_500,
                EPOCH + 24_828_500,
                EPOCH + 29_828_500,
                EPOCH + 34_828_500
            ])
        );
        assert_eq!(finding.recorded, StepFires::at(vec![]));
    }

    /// The slot is counted over the steps before the node's first fire too. A
    /// sink fire at step 0, before `src` first fires at step 1, with no read
    /// of its input recorded, says the bag does not hold the sink's reads, so
    /// nothing bounds the slot: step 4, which fires none of the four fires it
    /// owes, is the finding. With a body read at that fire that finds the
    /// queue empty, the slot is counted as before and step 4 is the hold.
    #[test]
    fn a_consumer_fire_before_the_anchor_with_no_read_of_its_input_allows_no_hold() {
        let unread = |reads: Vec<RecordedRead>| {
            let mut steps = vec![RecordedStep {
                step: 0,
                clock_ns: EPOCH + MS,
                fires: vec![fire("sink", EPOCH + MS)],
                reads,
            }];
            steps.extend(ws3_steps());
            steps
        };
        let steps = unread(vec![]);
        let judged = verify_unrestored(
            &[held_period(5 * MS, Some(4), src_holds(2, &steps))],
            &steps,
            &[],
            STAMPED,
        );
        assert_eq!(judged.findings.len(), 1, "{:?}", judged.findings);
        let finding = &judged.findings[0];
        assert_eq!((finding.node_id.as_str(), finding.step), ("src", 4));
        assert_eq!(finding.recorded, StepFires::at(vec![]));
        assert!(judged.stand_downs.is_empty(), "{:?}", judged.stand_downs);
        assert!(
            judged.holds_allowed_for.is_empty(),
            "{:?}",
            judged.holds_allowed_for
        );

        let read = unread(vec![read_with_role(
            "sink",
            "inp",
            ReadOutcomeKind::NoFrame,
            0,
            None,
            ReadSiteRole::Body,
        )]);
        let held = verify_unrestored(
            &[held_period(5 * MS, Some(4), src_holds(2, &read))],
            &read,
            &[],
            STAMPED,
        );
        assert!(held.is_clean(), "unexpected: {:?}", held.findings);
        assert!(held.stand_downs.is_empty(), "{:?}", held.stand_downs);
        assert_eq!(
            held.holds_allowed_for,
            vec![held_note("src", HeldRule::Period)]
        );
    }

    /// The held rule keeps judging after the hold engages, so what a
    /// whole-node stand-down would let through is still caught: a fire off
    /// the owed instants, a fire past what the step owed, a held step of a
    /// node whose `period_ms` changed, and a capped burst judged under a
    /// raised `max_catchup`. A depth-1 hold (one fire, then held until each
    /// release) reads clean. A step at which the bag does not show the slot
    /// full is a finding: a shortened step before the slot reaches its depth,
    /// and one after the consumer drained it.
    #[test]
    fn a_held_period_producer_is_still_convicted_off_its_schedule() {
        let src = |at: u64| [("src", at)];
        let drained = [("sink", 1, 1, 1)];
        // Depth 1: fires at 5 and 10 ms, held at 15 ms, then one owed fire per
        // release (the deadline moves 5 ms each time); the sink takes a frame
        // in the step before each release.
        let depth_one = vec![
            timed_step(1, 5 * MS, &src(5 * MS), &drained),
            timed_step(2, 10 * MS, &src(10 * MS), &[]),
            timed_step(3, 15 * MS, &[], &drained),
            timed_step(4, 60 * MS, &src(15 * MS), &drained),
            timed_step(5, 110 * MS, &src(20 * MS), &[]),
        ];
        let held = |steps: &[RecordedStep]| [held_period(5 * MS, None, src_holds(1, steps))];
        assert!(verify_unrestored(&held(&depth_one), &depth_one, &[], STAMPED).is_clean());
        let unheld = verify_unrestored(
            &[held_period(5 * MS, None, BlockHoldEdges::none())],
            &depth_one,
            &[],
            STAMPED,
        );
        assert_eq!(unheld.findings[0].step, 3);

        // Resumed at step 2: the slot is unknown until the sink reads its
        // queue empty, which a frame-by-frame read never does, so the step 3
        // hold is not allowed for. From the start, the same steps read clean.
        let later = &depth_one[1..];
        assert!(verify_unrestored(&held(later), later, &[], STAMPED).is_clean());
        let resumed = PassRestore::from_sync_heads(BTreeMap::new())
            .with_stops_stated(BTreeSet::from(["src".to_string(), "sink".to_string()]));
        let found = verify(
            &held(later),
            later,
            &[],
            STAMPED,
            &resumed,
            &PassStops::none(),
        )
        .findings;
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].step, 3);

        // Off the owed instants: step 4 fires at 16 ms where 15 was owed.
        let mut off = depth_one.clone();
        off[3] = timed_step(4, 60 * MS, &src(16 * MS), &drained);
        let found = verify_unrestored(&held(&off), &off, &[], STAMPED).findings;
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].step, 4);

        // Before the slot is full: at depth 2, two frames sent by step 2 and
        // one taken do not fill it at step 3.
        let early = [held_period(5 * MS, None, src_holds(2, &depth_one))];
        let found = verify_unrestored(&early, &depth_one[..3], &[], STAMPED).findings;
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].step, 3);

        // After the consumer drained it: at depth 1, the sink takes the step 2
        // frame at step 3, so a step 4 that fires none of what it owes is not
        // a hold.
        let freed = vec![
            timed_step(1, 5 * MS, &src(5 * MS), &drained),
            timed_step(2, 10 * MS, &src(10 * MS), &[]),
            timed_step(3, 15 * MS, &[], &drained),
            timed_step(4, 20 * MS, &[], &[]),
        ];
        let found = verify_unrestored(&held(&freed), &freed, &[], STAMPED).findings;
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].step, 4);

        // Past what the step owed: three fires where max_catchup 2 owed two.
        // Depth 3, and the sink takes step 1's frame, so the slot counts 0
        // before step 2's sends and 3 after them: full at the step, with no
        // release. The three fires sit on the owed grid, so only the bound
        // that a held burst fires fewer than it owed convicts the step.
        let extra = vec![
            timed_step(1, 5 * MS, &src(5 * MS), &drained),
            timed_step(
                2,
                40 * MS,
                &[("src", 10 * MS), ("src", 15 * MS), ("src", 20 * MS)],
                &[],
            ),
        ];
        let capped = [held_period(5 * MS, Some(2), src_holds(3, &extra))];
        let found = verify_unrestored(&capped, &extra, &[], STAMPED).findings;
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(
            (found[0].step, &found[0].expected, &found[0].recorded),
            (
                2,
                &StepFires::at(vec![EPOCH + 10 * MS, EPOCH + 15 * MS]),
                &StepFires::at(vec![EPOCH + 10 * MS, EPOCH + 15 * MS, EPOCH + 20 * MS])
            )
        );

        // A `period_ms` change after the onset: the recording ran 5 ms (fires
        // 5, held at 40 while the sink takes that frame, fires the owed 10 at
        // 41 into the room it freed); a 10 ms declaration owes 15 first, so
        // step 3 is off its schedule.
        let changed = vec![
            timed_step(1, 5 * MS, &src(5 * MS), &[]),
            timed_step(2, 40 * MS, &[], &drained),
            timed_step(3, 41 * MS, &src(10 * MS), &[]),
        ];
        assert!(verify_unrestored(
            &[held_period(5 * MS, Some(4), src_holds(1, &changed))],
            &changed,
            &[],
            STAMPED
        )
        .is_clean());
        let found = verify_unrestored(
            &[held_period(10 * MS, Some(4), src_holds(1, &changed))],
            &changed,
            &[],
            STAMPED,
        )
        .findings;
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].step, 3);

        // A raised `max_catchup`, on a depth-5 slot the sink takes a frame
        // from at step 2: the recording's cap of 4 fired 10..25 ms at 60 ms,
        // filling the slot, and skipped to 65, fired into the place the sink
        // freed; a cap of 8 reads those four as a held prefix of eight and owes
        // 30 ms next, so the 65 ms fire is off it.
        let burst = vec![
            timed_step(1, 5 * MS, &src(5 * MS), &[]),
            timed_step(
                2,
                60 * MS,
                &[
                    ("src", 10 * MS),
                    ("src", 15 * MS),
                    ("src", 20 * MS),
                    ("src", 25 * MS),
                ],
                &drained,
            ),
            timed_step(3, 65 * MS, &src(65 * MS), &[]),
        ];
        assert!(verify_unrestored(
            &[held_period(5 * MS, Some(4), src_holds(5, &burst))],
            &burst,
            &[],
            STAMPED
        )
        .is_clean());
        let found = verify_unrestored(
            &[held_period(5 * MS, Some(8), src_holds(5, &burst))],
            &burst,
            &[],
            STAMPED,
        )
        .findings;
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].step, 3);
    }

    /// The prefix predicate on hand-built bursts: fewer fires at the owed
    /// instants, an empty prefix included; never the whole burst, an instant
    /// off the grid, or more fires than owed. A burst past the render cap is
    /// judged fire by fire.
    #[test]
    fn a_held_period_burst_is_a_strict_prefix_of_the_owed_fires() {
        let owed = PeriodStep {
            fire_count: 4,
            first_fire_ns: 100,
            next_fire_ns: 140,
        };
        assert!(is_block_held_period_burst(&owed, 10, &[]));
        assert!(is_block_held_period_burst(&owed, 10, &[100]));
        assert!(is_block_held_period_burst(&owed, 10, &[100, 110, 120]));
        assert!(!is_block_held_period_burst(
            &owed,
            10,
            &[100, 110, 120, 130]
        ));
        assert!(!is_block_held_period_burst(
            &owed,
            10,
            &[100, 110, 120, 130, 140]
        ));
        assert!(!is_block_held_period_burst(&owed, 10, &[101]));
        assert!(!is_block_held_period_burst(&owed, 10, &[110]));
        let none = PeriodStep {
            fire_count: 0,
            first_fire_ns: 0,
            next_fire_ns: 100,
        };
        assert!(!is_block_held_period_burst(&none, 10, &[]));
        let big = PERIOD_BURST_RENDER_CAP + 5;
        let past_cap = PeriodStep {
            fire_count: big,
            first_fire_ns: 0,
            next_fire_ns: u64::from(big) * 10,
        };
        let at: Vec<u64> = (0..u64::from(PERIOD_BURST_RENDER_CAP) + 1)
            .map(|j| j * 10)
            .collect();
        assert!(is_block_held_period_burst(&past_cap, 10, &at));
        let mut off = at;
        off[PERIOD_BURST_RENDER_CAP as usize] += 1;
        assert!(!is_block_held_period_burst(&past_cap, 10, &off));
    }

    /// A held `period_ms` step waits on the slot that held there, as a FIFO
    /// node's does. Hand-built, depth 1, `max_catchup` 4: `src` fires 5 ms at
    /// step 1, which fills the slot; step 2 (10 ms) fires none of the one fire
    /// it owes while the slot counts its depth, the hold; step 3 (15 ms)
    /// fires both owed instants, 10 and 15 ms. A slot that holds stops `src`
    /// at its depth, so a fire at step 3 with no read by the sink since shows
    /// the slot released with no record: step 2 is the finding, and says so.
    /// With the sink's body taking the frame at step 2, after `src`'s checks,
    /// the hold is confirmed there and the steps read clean. Judged with
    /// nothing holding it, step 2 is a finding with no caveat.
    #[test]
    fn a_held_period_step_a_later_release_with_no_record_voids_is_the_finding() {
        let unread = vec![
            timed_step(1, 5 * MS, &[("src", 5 * MS)], &[]),
            timed_step(2, 10 * MS, &[], &[]),
            timed_step(3, 15 * MS, &[("src", 10 * MS), ("src", 15 * MS)], &[]),
        ];
        let held = |steps: &[RecordedStep]| [held_period(5 * MS, Some(4), src_holds(1, steps))];
        let voided = verify_unrestored(&held(&unread), &unread, &[], STAMPED);
        assert_eq!(
            voided.findings,
            vec![ScheduleFinding {
                node_id: "src".to_string(),
                step: 2,
                decider: Decider::Period,
                expected: StepFires::at(vec![EPOCH + 10 * MS]),
                recorded: StepFires::at(vec![]),
                unread: None,
                caveat: Some(FindingCaveat::UnrecordedRelease { release_step: 3 }),
            }]
        );
        assert!(voided.stand_downs.is_empty(), "{:?}", voided.stand_downs);
        assert_eq!(
            voided.holds_allowed_for,
            vec![held_note("src", HeldRule::Period)]
        );
        assert_eq!(
            voided,
            verify_unrestored(&held(&unread), &unread, &[], STAMPED)
        );

        let mut read = unread.clone();
        read[1] = timed_step(2, 10 * MS, &[], &[("sink", 1, 1, 1)]);
        let confirmed = verify_unrestored(&held(&read), &read, &[], STAMPED);
        assert!(confirmed.is_clean(), "unexpected: {:?}", confirmed.findings);
        assert!(
            confirmed.stand_downs.is_empty(),
            "{:?}",
            confirmed.stand_downs
        );
        assert_eq!(
            confirmed.holds_allowed_for,
            vec![held_note("src", HeldRule::Period)]
        );

        let unheld = verify_unrestored(
            &[held_period(5 * MS, Some(4), BlockHoldEdges::none())],
            &unread,
            &[],
            STAMPED,
        );
        assert_eq!(unheld.findings.len(), 1, "{:?}", unheld.findings);
        assert_eq!(
            (unheld.findings[0].step, unheld.findings[0].caveat),
            (2, None)
        );
    }

    /// A Sync node whose output a depth-1 `block` input reads: an aligned set
    /// it left unfired while the bag shows its slot full is not convicted, the
    /// node is noted once with the hold allowed for, and it is still judged,
    /// so a later fire while misaligned is a finding. Hand-built: it fires at step 0, so the slot
    /// holds that frame at step 1, where the set is left unfired and the
    /// consumer fires and its body takes the frame; the held set fires at step
    /// 2, which fills the slot again, and step 3's aligned set is left unfired
    /// too. Two held steps, one note. Not held, or held before it has sent a
    /// frame, or after its consumer took the frame (a step later, or in the
    /// step that sent it), the aligned unfired step is the finding, and so is
    /// one at the step after a held step whose read emptied the slot. Each of
    /// the rule's stand-downs at a later step withdraws the note.
    #[test]
    fn a_held_sync_node_is_noted_once_and_still_judged() {
        let unheld_node = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        );
        // The node, held by `ctl.inp` at depth 1, which each of its fires in
        // `steps` fills.
        let held_over = |steps: &[RecordedStep]| {
            let mut n = unheld_node.clone();
            n.may_be_held_by =
                BlockHoldEdges::new(vec![slot("ctl", 1, sent_by(steps, &["fusion"]))]);
            [n]
        };
        let head = |input: &str, at: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(at),
                ReadSiteRole::Drain,
            )
        };
        let aligned = |step: u64, at: u64, fired: bool| RecordedStep {
            step,
            clock_ns: at,
            fires: if fired {
                vec![fire("fusion", at)]
            } else {
                vec![]
            },
            reads: vec![head("a", at), head("b", at)],
        };
        let ctl_takes_one = read_with_role(
            "ctl",
            "inp",
            ReadOutcomeKind::Served,
            1,
            None,
            ReadSiteRole::Body,
        );
        let mut first_held = aligned(1, EPOCH + 10 * MS, false);
        first_held.reads.push(ctl_takes_one.clone());
        first_held.fires.push(fire("ctl", EPOCH + 10 * MS));
        let quiet = vec![
            aligned(0, EPOCH, true),
            first_held,
            RecordedStep {
                step: 2,
                clock_ns: EPOCH + 100 * MS,
                fires: vec![fire("fusion", EPOCH + 100 * MS)],
                reads: vec![],
            },
            aligned(3, EPOCH + 110 * MS, false),
        ];
        let held = verify_unrestored(&held_over(&quiet), &quiet, &[], STAMPED);
        assert!(held.is_clean(), "unexpected: {:?}", held.findings);
        // Resumed at step 0, the slot is unknown until the consumer reads its
        // queue empty, which a frame-by-frame read never does: the step 1 set
        // left unfired is the finding.
        let resumed = verify(
            &held_over(&quiet),
            &quiet,
            &[],
            STAMPED,
            &PassRestore::from_sync_heads(BTreeMap::new())
                .with_stops_stated(BTreeSet::from(["fusion".to_string(), "ctl".to_string()])),
            &PassStops::none(),
        );
        assert_eq!(resumed.findings.len(), 1, "{:?}", resumed.findings);
        assert_eq!(resumed.findings[0].step, 1);
        assert!(held.stand_downs.is_empty(), "{:?}", held.stand_downs);
        assert_eq!(
            held.holds_allowed_for,
            vec![held_note("fusion", HeldRule::Sync)]
        );
        assert_eq!(held.holds_allowed_for[0].rule.code(), "sync_block_held");
        assert_eq!(
            held.holds_allowed_for[0].to_string(),
            "node 'fusion' sync alignment: judged with a hold allowed for, since a block input in \
             its own rank reads a topic the node produces and its pre-fire check can hold an \
             aligned set's fire with no record in the bag; at a step where the bag shows the slot \
             full an aligned set left unfired is not convicted, unless every slot that held it \
             there shows a release with no record before its consumer next reads it, and every \
             other step and every set the node fired is still judged (report-only; the allowance \
             can only drop a finding, never invent one)"
        );

        // After the first held step, step 3 fires on two heads 400 ms apart,
        // outside the 50 ms window (the held set of step 3 above would carry
        // an aligned pair it could fire on).
        let mut loud = quiet[..3].to_vec();
        loud[2].reads.push(ctl_takes_one.clone());
        loud[2].fires.push(fire("ctl", EPOCH + 100 * MS));
        loud.push(RecordedStep {
            step: 3,
            clock_ns: EPOCH + 200 * MS,
            fires: vec![fire("fusion", EPOCH + 200 * MS)],
            reads: vec![head("a", EPOCH + 200 * MS), head("b", EPOCH + 600 * MS)],
        });
        let bad = verify_unrestored(&held_over(&loud), &loud, &[], STAMPED);
        assert_eq!(bad.findings.len(), 1, "{:?}", bad.findings);
        assert_eq!(bad.findings[0].step, 3);

        // Held before it has sent a frame: step 0 left unfired.
        let first = vec![aligned(0, EPOCH, false)];
        let early = verify_unrestored(&held_over(&first), &first, &[], STAMPED);
        assert_eq!(early.findings.len(), 1, "{:?}", early.findings);
        assert_eq!(early.findings[0].step, 0);

        // After its consumer took the frame at step 1: step 2 left unfired.
        // Sent and taken in one step: the consumer's body takes step 0's frame
        // in step 0, so the slot is empty at step 1, and the aligned set left
        // unfired there is the finding.
        let mut sent_and_taken = aligned(0, EPOCH, true);
        sent_and_taken.reads.push(ctl_takes_one.clone());
        sent_and_taken.fires.push(fire("ctl", EPOCH));
        let same_step = vec![sent_and_taken, aligned(1, EPOCH + 10 * MS, false)];
        let taken = verify_unrestored(&held_over(&same_step), &same_step, &[], STAMPED);
        assert_eq!(taken.findings.len(), 1, "{:?}", taken.findings);
        assert_eq!(taken.findings[0].step, 1);
        assert!(taken.stand_downs.is_empty(), "{:?}", taken.stand_downs);
        assert!(
            taken.holds_allowed_for.is_empty(),
            "{:?}",
            taken.holds_allowed_for
        );

        let freed = vec![
            aligned(0, EPOCH, true),
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 10 * MS,
                fires: vec![fire("ctl", EPOCH + 10 * MS)],
                reads: vec![ctl_takes_one],
            },
            aligned(2, EPOCH + 20 * MS, false),
        ];
        let drained = verify_unrestored(&held_over(&freed), &freed, &[], STAMPED);
        assert_eq!(drained.findings.len(), 1, "{:?}", drained.findings);
        assert_eq!(drained.findings[0].step, 2);

        // Held at step 1, then not: `ctl`'s read there empties the slot, so
        // the aligned set step 2 leaves unfired owes its fire. That step is the
        // finding, with no caveat, beside the one note of the held step.
        let then_unheld = vec![
            aligned(0, EPOCH, true),
            quiet[1].clone(),
            aligned(2, EPOCH + 20 * MS, false),
        ];
        let owed = verify_unrestored(&held_over(&then_unheld), &then_unheld, &[], STAMPED);
        assert_eq!(
            owed.findings,
            vec![ScheduleFinding {
                node_id: "fusion".to_string(),
                step: 2,
                decider: Decider::Sync,
                expected: StepFires::count(1),
                recorded: StepFires::count(0),
                unread: None,
                caveat: None,
            }]
        );
        assert!(owed.stand_downs.is_empty(), "{:?}", owed.stand_downs);
        assert_eq!(owed.holds_allowed_for, held.holds_allowed_for);

        // A stand-down after the held step stops the rule for the node, so the
        // note that the rule judged the node is withdrawn: step 2's head on `a`
        // is stamped before step 1's.
        let mut regressed = quiet[..2].to_vec();
        regressed.push(RecordedStep {
            step: 2,
            clock_ns: EPOCH + 20 * MS,
            fires: vec![],
            reads: vec![head("a", EPOCH), head("b", EPOCH + 20 * MS)],
        });
        let stood = verify_unrestored(&held_over(&regressed), &regressed, &[], STAMPED);
        assert!(stood.is_clean(), "unexpected: {:?}", stood.findings);
        assert_eq!(
            stood.stand_downs,
            vec![StandDown {
                node_id: "fusion".to_string(),
                decider: Decider::Sync,
                reason: StandDownReason::SyncHeadStampRegressed,
            }]
        );
        assert!(
            stood.holds_allowed_for.is_empty(),
            "{:?}",
            stood.holds_allowed_for
        );
        // The same from each of the rule's two other stand-downs at a step:
        // a truncated read of `a` at step 2, and a drain-site read of it with
        // no wire stamp.
        let cuts = [
            (
                "truncated",
                read_with_role(
                    "fusion",
                    "a",
                    ReadOutcomeKind::Truncated,
                    0,
                    None,
                    ReadSiteRole::Drain,
                ),
                StandDownReason::TruncatedReadLog,
            ),
            (
                "unstamped",
                read_with_role(
                    "fusion",
                    "a",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    None,
                    ReadSiteRole::Drain,
                ),
                StandDownReason::MissingWireStamp,
            ),
        ];
        let judged: Vec<_> = cuts
            .iter()
            .map(|(shape, cut_read, _)| {
                let mut cut = quiet[..2].to_vec();
                cut.push(RecordedStep {
                    step: 2,
                    clock_ns: EPOCH + 20 * MS,
                    fires: vec![],
                    reads: vec![cut_read.clone()],
                });
                let stood = verify_unrestored(&held_over(&cut), &cut, &[], STAMPED);
                (
                    *shape,
                    stood.findings,
                    stood.stand_downs,
                    stood.holds_allowed_for,
                )
            })
            .collect();
        let expected: Vec<_> = cuts
            .iter()
            .map(|(shape, _, reason)| {
                (
                    *shape,
                    Vec::new(),
                    vec![StandDown {
                        node_id: "fusion".to_string(),
                        decider: Decider::Sync,
                        reason: reason.clone(),
                    }],
                    Vec::new(),
                )
            })
            .collect();
        assert_eq!(judged, expected);

        let unheld = verify_unrestored(&[unheld_node], &quiet, &[], STAMPED);
        assert_eq!(unheld.findings.len(), 1, "{:?}", unheld.findings);
        assert_eq!(unheld.findings[0].step, 1);
        assert!(unheld.stand_downs.is_empty(), "{:?}", unheld.stand_downs);
        assert!(
            unheld.holds_allowed_for.is_empty(),
            "{:?}",
            unheld.holds_allowed_for
        );
    }

    /// A held Sync step waits on the slot that held there, as a FIFO node's
    /// does. Hand-built, depth 1: the node fires at step 0, which fills the
    /// slot, and leaves step 1's aligned set unfired while the slot counts its
    /// depth, the hold; it fires at step 2 on the set it carried. A slot that
    /// holds stops the node at its depth, so that fire with no read by `ctl`
    /// since shows the slot released with no record: step 1 is the finding,
    /// and says so. With `ctl`'s body taking the frame at step 1, after the
    /// node's checks, the hold is confirmed there and the steps read clean.
    #[test]
    fn a_held_sync_step_a_later_release_with_no_record_voids_is_the_finding() {
        let head = |input: &str, at: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(at),
                ReadSiteRole::Drain,
            )
        };
        let aligned = |step: u64, at: u64, fired: bool| RecordedStep {
            step,
            clock_ns: at,
            fires: if fired {
                vec![fire("fusion", at)]
            } else {
                vec![]
            },
            reads: vec![head("a", at), head("b", at)],
        };
        let held_over = |steps: &[RecordedStep]| {
            let mut n = node(
                "fusion",
                TriggerDecl::Sync {
                    window_ns: Some(50 * MS),
                    trigger_inputs: inputs(&["a", "b"]),
                },
            );
            n.may_be_held_by =
                BlockHoldEdges::new(vec![slot("ctl", 1, sent_by(steps, &["fusion"]))]);
            [n]
        };
        let unread = vec![
            aligned(0, EPOCH, true),
            aligned(1, EPOCH + 10 * MS, false),
            RecordedStep {
                step: 2,
                clock_ns: EPOCH + 100 * MS,
                fires: vec![fire("fusion", EPOCH + 100 * MS)],
                reads: vec![],
            },
        ];
        let voided = verify_unrestored(&held_over(&unread), &unread, &[], STAMPED);
        assert_eq!(
            voided.findings,
            vec![ScheduleFinding {
                node_id: "fusion".to_string(),
                step: 1,
                decider: Decider::Sync,
                expected: StepFires::count(1),
                recorded: StepFires::count(0),
                unread: None,
                caveat: Some(FindingCaveat::UnrecordedRelease { release_step: 2 }),
            }]
        );
        assert!(voided.stand_downs.is_empty(), "{:?}", voided.stand_downs);
        assert_eq!(
            voided.holds_allowed_for,
            vec![held_note("fusion", HeldRule::Sync)]
        );
        assert_eq!(
            voided,
            verify_unrestored(&held_over(&unread), &unread, &[], STAMPED)
        );

        // The step that shows the release voids the held step whatever else
        // its reads or fires give: a stand-down of the rule from its own reads
        // (a head stamped before step 1's, a truncated read, a drain-site read
        // with no wire stamp), or a set-supply ceiling its two fires on one
        // carried set would break, comes after the void.
        let mut regressed = unread.clone();
        regressed[2].reads = vec![head("a", EPOCH)];
        let mut truncated = unread.clone();
        truncated[2].reads = vec![read_with_role(
            "fusion",
            "a",
            ReadOutcomeKind::Truncated,
            0,
            None,
            ReadSiteRole::Drain,
        )];
        let mut unstamped = unread.clone();
        unstamped[2].reads = vec![read_with_role(
            "fusion",
            "a",
            ReadOutcomeKind::DrainedBatch,
            1,
            None,
            ReadSiteRole::Drain,
        )];
        let mut twice = unread.clone();
        twice[2].fires.push(fire("fusion", EPOCH + 100 * MS));
        let shapes = [
            ("regressed", regressed),
            ("truncated", truncated),
            ("unstamped", unstamped),
            ("fired twice", twice),
        ];
        let judged: Vec<_> = shapes
            .iter()
            .map(|(shape, steps)| {
                let report = verify_unrestored(&held_over(steps), steps, &[], STAMPED);
                (
                    *shape,
                    report.findings,
                    report.stand_downs,
                    report.holds_allowed_for,
                )
            })
            .collect();
        let expected: Vec<_> = shapes
            .iter()
            .map(|(shape, _)| {
                (
                    *shape,
                    voided.findings.clone(),
                    Vec::new(),
                    vec![held_note("fusion", HeldRule::Sync)],
                )
            })
            .collect();
        assert_eq!(judged, expected);

        let mut read = unread.clone();
        read[1].reads.push(read_with_role(
            "ctl",
            "inp",
            ReadOutcomeKind::Served,
            1,
            None,
            ReadSiteRole::Body,
        ));
        read[1].fires.push(fire("ctl", EPOCH + 10 * MS));
        let confirmed = verify_unrestored(&held_over(&read), &read, &[], STAMPED);
        assert!(confirmed.is_clean(), "unexpected: {:?}", confirmed.findings);
        assert!(
            confirmed.stand_downs.is_empty(),
            "{:?}",
            confirmed.stand_downs
        );
        assert_eq!(
            confirmed.holds_allowed_for,
            vec![held_note("fusion", HeldRule::Sync)]
        );
    }

    // -- consume = latest ---------------------------------------------------

    fn latest_node() -> Vec<NodeDecl> {
        latest_node_on(LatestDrain::Unified, Some(1))
    }

    /// The declared depth of `sink`'s input in [`latest_node_on`].
    const LATEST_DEPTH: u32 = 2;

    /// A `consume = latest` node `sink` on `inp`, read through `drain`, its
    /// topic written by at most `writers` publishers, at
    /// [`LATEST_DEPTH`].
    fn latest_node_on(drain: LatestDrain, writers: Option<u32>) -> Vec<NodeDecl> {
        latest_node_with(drain, writers, LATEST_DEPTH)
    }

    /// [`latest_node_on`] at a declared input `depth`, on a bag recorded at
    /// trace format 8 or later.
    fn latest_node_with(drain: LatestDrain, writers: Option<u32>, depth: u32) -> Vec<NodeDecl> {
        latest_node_recorded(drain, writers, depth, EdgeIdentity::EveryEdge)
    }

    /// [`latest_node_with`] on a bag whose read log was staged under
    /// `identity`: [`EdgeIdentity::MultiWriterEdges`] below trace format 8.
    fn latest_node_recorded(
        drain: LatestDrain,
        writers: Option<u32>,
        depth: u32,
        identity: EdgeIdentity,
    ) -> Vec<NodeDecl> {
        vec![node(
            "sink",
            TriggerDecl::DataLatest {
                trigger_inputs: inputs(&["inp"]),
                drain,
                writers,
                depth,
                identity,
            },
        )]
    }

    /// The one judged note `sink`'s input gets when its counts before the
    /// node's first fire use the excused queue.
    fn excused_before_first_fire() -> Vec<LatestBeforeFirstFireNote> {
        vec![LatestBeforeFirstFireNote {
            node_id: "sink".to_string(),
            input: "inp".to_string(),
        }]
    }

    /// A record on `(sink, inp)` at a real read-site role and wire sequence.
    fn latest_read(
        kind: ReadOutcomeKind,
        seq: u32,
        popped: u32,
        role: ReadSiteRole,
    ) -> RecordedRead {
        RecordedRead {
            served_seq: Some(seq),
            ..read_with_role("sink", "inp", kind, popped, None, role)
        }
    }

    /// The trigger drain's count of one frame, `seq`.
    fn counted(seq: u32) -> RecordedRead {
        latest_read(ReadOutcomeKind::DrainedBatch, seq, 1, ReadSiteRole::Drain)
    }

    /// The tick's read, serving `seq` and taking `popped` frames.
    fn body_read(seq: u32, popped: u32) -> RecordedRead {
        latest_read(ReadOutcomeKind::Served, seq, popped, ReadSiteRole::Body)
    }

    /// One step of a `sink` recording: its fire, if any, and its records.
    fn latest_step(n: u64, fired: bool, reads: Vec<RecordedRead>) -> RecordedStep {
        RecordedStep {
            step: n,
            clock_ns: EPOCH + n,
            fires: if fired {
                vec![fire("sink", EPOCH + n)]
            } else {
                vec![]
            },
            reads,
        }
    }

    /// The trust a format-7 bag's role bits carry.
    const BELIEVED: RoleTrust = RoleTrust::Believed {
        consults_recorded: true,
    };

    /// A body probe that always answers that the queue is empty: the trigger
    /// drain counts frames 0 to 4, one a step, and the node never fires.
    fn never_fired_on_its_counted_frames() -> Vec<RecordedStep> {
        (0..5u32)
            .map(|s| latest_step(u64::from(s), false, vec![counted(s)]))
            .collect()
    }

    /// A healthy recording of an input read through two subscribers. Frame 1
    /// is counted while its writer is still handing it to the body queue and
    /// fires at the next step; frame 3 lands after step 2's count and step 2's
    /// read takes it, so step 3's count of it fires nothing; frame 4 is in
    /// delivery at step 4 and read at step 5; frame 5 is in delivery when the
    /// recording ends.
    fn healthy_two_subscriber_recording() -> Vec<RecordedStep> {
        vec![
            latest_step(0, false, vec![counted(1)]),
            latest_step(1, true, vec![body_read(1, 1)]),
            latest_step(2, true, vec![counted(2), body_read(3, 2)]),
            latest_step(3, false, vec![counted(3)]),
            latest_step(4, false, vec![counted(4)]),
            latest_step(5, true, vec![body_read(4, 1)]),
            latest_step(6, false, vec![counted(5)]),
        ]
    }

    /// The trigger drain's count of `popped` frames, the newest `seq`.
    fn counted_burst(seq: u32, popped: u32) -> RecordedRead {
        latest_read(
            ReadOutcomeKind::DrainedBatch,
            seq,
            popped,
            ReadSiteRole::Drain,
        )
    }

    /// The tick's read finding the queue it reads empty.
    fn empty_body_read() -> RecordedRead {
        RecordedRead {
            served_seq: None,
            ..read_with_role(
                "sink",
                "inp",
                ReadOutcomeKind::NoFrame,
                0,
                None,
                ReadSiteRole::Body,
            )
        }
    }

    /// A healthy recording of an input read through two subscribers by an
    /// entry that answers no body probe. The boundary drain signals one
    /// arrival per counted frame, and the scheduler's `consume = latest` arm
    /// fires the node once however many arrivals are pending, so the node
    /// fires once at every step whose trigger drain counted a frame. Step 1 counts three
    /// frames and its read takes them and frame 4, which landed after that
    /// count; step 2 counts frame 4 and fires on it, and its read finds
    /// nothing; step 3 counts nothing and fires nothing; step 4 counts two
    /// frames; step 6's tick does not read the input.
    fn unprobed_two_subscriber_recording() -> Vec<RecordedStep> {
        vec![
            latest_step(0, true, vec![counted(0), body_read(0, 1)]),
            latest_step(1, true, vec![counted_burst(3, 3), body_read(4, 4)]),
            latest_step(2, true, vec![counted(4), empty_body_read()]),
            latest_step(3, false, vec![]),
            latest_step(4, true, vec![counted_burst(6, 2), body_read(6, 2)]),
            latest_step(5, true, vec![counted(7), body_read(7, 1)]),
            latest_step(6, true, vec![counted(8)]),
        ]
    }

    /// A latest node's drain pops a whole burst and fires ONCE; a step that
    /// popped nothing fires at most once (a held frame re-offered).
    #[test]
    fn a_latest_node_fires_once_per_step_that_popped() {
        let steps = vec![
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("sink", EPOCH)],
                reads: vec![read("sink", "inp", ReadOutcomeKind::DrainedBatch, 5, None)],
            },
            step(1, EPOCH + 1, vec![]),
            step(2, EPOCH + 2, vec![fire("sink", EPOCH + 2)]),
        ];
        let report = verify_unrestored(&latest_node(), &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);

        // The FIFO rule on the same log expects five fires at step 0: the
        // declaration is what decides.
        let fifo = vec![node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        )];
        let as_fifo = verify_unrestored(&fifo, &steps, &[], RoleTrust::Declined);
        assert_eq!(as_fifo.findings[0].expected, StepFires::count(5));
    }

    /// Both directions of the latest rule are caught: a second fire in one
    /// step, and no fire on a step whose drain popped.
    #[test]
    fn a_latest_node_that_fires_twice_or_not_at_all_on_a_pop_is_caught() {
        let popped = |fires| RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires,
            reads: vec![read("sink", "inp", ReadOutcomeKind::DrainedBatch, 3, None)],
        };
        let twice = verify_unrestored(
            &latest_node(),
            &[popped(vec![fire("sink", EPOCH), fire("sink", EPOCH)])],
            &[],
            RoleTrust::Declined,
        );
        assert_eq!(twice.findings[0].decider, Decider::LatestFire);
        assert_eq!(twice.findings[0].expected, StepFires::count(1));
        assert_eq!(twice.findings[0].recorded, StepFires::count(2));

        let none = verify_unrestored(&latest_node(), &[popped(vec![])], &[], RoleTrust::Declined);
        assert_eq!(none.findings[0].expected, StepFires::count(1));
        assert_eq!(none.findings[0].recorded, StepFires::count(0));

        let mut held = step(0, EPOCH, vec![fire("sink", EPOCH), fire("sink", EPOCH)]);
        held.reads.clear();
        let twice_unpopped = verify_unrestored(&latest_node(), &[held], &[], RoleTrust::Declined);
        assert_eq!(
            twice_unpopped.findings[0].recorded,
            StepFires::count(2),
            "the bound holds on a step that popped nothing too"
        );
    }

    /// On the separate drain the trigger subscriber's pops include frames an
    /// earlier body read already drained: step 0's read takes frames 1 and 2
    /// (`Served`, popped 2) after the drain counted frame 1, and step 1's drain
    /// pops frame 2 again with nothing left to read, so the step fires nothing.
    #[test]
    fn a_separate_drain_latest_step_may_pop_a_frame_a_read_already_took() {
        let steps = vec![
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("sink", EPOCH)],
                reads: vec![
                    read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None),
                    read("sink", "inp", ReadOutcomeKind::Served, 2, None),
                ],
            },
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 1,
                fires: vec![],
                reads: vec![read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None)],
            },
        ];
        let separate = latest_node_on(LatestDrain::Separate, Some(1));
        let report = verify_unrestored(&separate, &steps, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);

        // The anti-tautology half: on the unified drain the same step owes its
        // fire, and the bound still holds on the separate drain.
        let unified = verify_unrestored(&latest_node(), &steps, &[], RoleTrust::Declined);
        assert_eq!(unified.findings[0].decider, Decider::LatestFire);
        assert_eq!(unified.findings[0].expected, StepFires::count(1));
        assert_eq!(unified.findings[0].recorded, StepFires::count(0));
        let mut twice = steps.clone();
        twice[0].fires.push(fire("sink", EPOCH));
        let bound = verify_unrestored(&separate, &twice, &[], RoleTrust::Declined);
        assert_eq!(bound.findings[0].decider, Decider::LatestFire);
        assert_eq!(bound.findings[0].recorded, StepFires::count(2));
    }

    /// A node read through two subscribers whose trigger drain counts a frame
    /// every step and which never fires (a body probe that always answers
    /// that the queue is empty) is a finding naming the node, the input, the
    /// step that owed the fire and the frames it counted. One writer can be
    /// delivering at most two of them, and before the node's first fire a
    /// read the read log does not hold can have taken one queue more (two
    /// frames at [`LATEST_DEPTH`], named once), so the fifth count owes the
    /// fire.
    ///
    /// The comparison needs no read-site role: the node body reads only
    /// inside a tick, so every pop at a step the node did not fire is the
    /// trigger drain's, and an archived bag's reading of the same records
    /// convicts at the same step. The recording names its writer ([`named`]).
    #[test]
    fn a_separate_drain_latest_node_that_never_fires_on_counted_frames_is_caught() {
        let separate = latest_node_on(LatestDrain::Separate, Some(1));
        let regressed = named(never_fired_on_its_counted_frames());
        let report = verify_unrestored(&separate, &regressed, &[], BELIEVED);
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(report.before_first_fire, excused_before_first_fire());
        assert_eq!(
            report.findings,
            vec![ScheduleFinding {
                node_id: "sink".to_string(),
                step: 4,
                decider: Decider::LatestFire,
                expected: StepFires::count(1),
                recorded: StepFires::count(0),
                unread: Some(UnreadFrames {
                    input: "inp".to_string(),
                    newest_seq: Some(4),
                    last_fire: None,
                    counted: 5,
                    read: 0,
                    in_delivery: 2,
                    unlogged: 2,
                }),
                caveat: None,
            }]
        );
        let rendered = report.findings[0].to_string();
        for part in [
            "node 'sink' step 4",
            "input 'inp'",
            "counted 5 frame(s)",
            "seq 4",
            "before the node's first fire",
            "does not hold can have taken 2 more",
        ] {
            assert!(rendered.contains(part), "{part:?} missing from: {rendered}");
        }

        let mut unstamped = regressed.clone();
        for read in unstamped.iter_mut().flat_map(|s| s.reads.iter_mut()) {
            read.role = ReadSiteRole::Unstamped;
        }
        let archived = verify_unrestored(&separate, &unstamped, &[], RoleTrust::Declined);
        assert_eq!(archived.findings, report.findings);
        assert_eq!(archived.stand_downs, report.stand_downs);
        assert_eq!(archived.before_first_fire, report.before_first_fire);

        // After a fire whose read took three frames, the first three counts
        // are those frames, the next two can be in delivery, and the sixth
        // owes the fire.
        let mut after_a_read = vec![latest_step(0, true, vec![body_read(0, 3)])];
        after_a_read.extend((1..=6u32).map(|s| latest_step(u64::from(s), false, vec![counted(s)])));
        let late = verify_unrestored(&separate, &named(after_a_read), &[], BELIEVED);
        assert_eq!(late.findings.len(), 1, "{:?}", late.findings);
        assert_eq!(late.findings[0].step, 6);
        let frames = late.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.last_fire,
                frames.counted,
                frames.read,
                frames.in_delivery
            ),
            (Some(0), 6, 3, 2)
        );
        assert!(
            late.findings[0]
                .to_string()
                .contains("after the fire at step 0"),
            "{}",
            late.findings[0]
        );
    }

    /// The control: a healthy recording read through two subscribers, with a
    /// frame counted before it reached the body queue, a pop of a frame the
    /// previous read took, and a frame still in delivery when the recording
    /// ends, re-derives clean with nothing stood down. The same recording
    /// judged as one subscriber is a finding, so the clean verdict is the
    /// separate drain's.
    #[test]
    fn a_healthy_separate_drain_latest_recording_re_derives_clean() {
        let healthy = healthy_two_subscriber_recording();
        let report = verify_unrestored(
            &latest_node_on(LatestDrain::Separate, Some(1)),
            &healthy,
            &[],
            BELIEVED,
        );
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);

        let unified = verify_unrestored(&latest_node(), &healthy, &[], BELIEVED);
        assert_eq!(unified.findings[0].step, 0, "{:?}", unified.findings);
        assert_eq!(unified.findings[0].unread, None);
    }

    /// An entry that answers no body probe signals on every counted arrival
    /// and fires once at every step that counted one, and the bag does not
    /// record whether an entry answered it. Its
    /// recording, one fire at every step whose drain counted a frame, a
    /// three-frame count and a count of a frame the last read took included,
    /// re-derives clean with nothing stood down: on either reading of the
    /// roles, with or without a writer cap, and on a drain the bag does not
    /// record. Its per-frame signals still give one fire a step, so a second
    /// fire at the three-frame step is a finding on the one-fire bound, with
    /// nothing stood down.
    #[test]
    fn an_unprobed_separate_drain_latest_recording_re_derives_clean() {
        let unprobed = unprobed_two_subscriber_recording();
        for writers in [Some(1), None] {
            let separate = latest_node_on(LatestDrain::Separate, writers);
            for trust in [BELIEVED, RoleTrust::Declined] {
                let report = verify_unrestored(&separate, &unprobed, &[], trust);
                assert!(
                    report.is_clean(),
                    "{writers:?} {trust:?}: {:?}",
                    report.findings
                );
                assert!(
                    report.stand_downs.is_empty(),
                    "{writers:?} {trust:?}: {:?}",
                    report.stand_downs
                );
            }
        }
        let unrecorded = verify_unrestored(
            &latest_node_on(LatestDrain::Unrecorded, Some(1)),
            &unprobed,
            &[],
            BELIEVED,
        );
        assert!(
            unrecorded.is_clean() && unrecorded.stand_downs.is_empty(),
            "{unrecorded:?}"
        );

        let mut twice = unprobed.clone();
        twice[1].fires.push(fire("sink", EPOCH + 1));
        let bound = verify_unrestored(
            &latest_node_on(LatestDrain::Separate, Some(1)),
            &twice,
            &[],
            BELIEVED,
        );
        assert!(bound.stand_downs.is_empty(), "{:?}", bound.stand_downs);
        assert_eq!(bound.findings.len(), 1, "{:?}", bound.findings);
        assert_eq!(bound.findings[0].step, 1);
        assert_eq!(bound.findings[0].recorded, StepFires::count(2));
        assert_eq!(bound.findings[0].unread, None);
    }

    /// The same entry, stalled: it fires on every count through step 2,
    /// whose read finds nothing, then fires nothing while its trigger drain
    /// counts two frames a step. A step that popped and fired nothing is
    /// owed no fire of its own, since the bag cannot say the entry answered
    /// no probe; the count passes the reads and the two frames one writer
    /// can be delivering at step 4, which is the finding. An archived bag
    /// credits step 2's unsited pop as a possible read and convicts at the
    /// same step. A drain the bag does not record names that once, at step
    /// 3, and step 4 is the same finding.
    #[test]
    fn an_unprobed_separate_drain_latest_node_that_stops_firing_is_still_caught() {
        let mut stalled = unprobed_two_subscriber_recording()[..3].to_vec();
        stalled.push(latest_step(3, false, vec![counted_burst(6, 2)]));
        stalled.push(latest_step(4, false, vec![counted_burst(8, 2)]));
        stalled.push(latest_step(5, false, vec![counted_burst(10, 2)]));
        let stalled = named(stalled);
        let separate = latest_node_on(LatestDrain::Separate, Some(1));
        let report = verify_unrestored(&separate, &stalled, &[], BELIEVED);
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(
            report.findings,
            vec![ScheduleFinding {
                node_id: "sink".to_string(),
                step: 4,
                decider: Decider::LatestFire,
                expected: StepFires::count(1),
                recorded: StepFires::count(0),
                unread: Some(UnreadFrames {
                    input: "inp".to_string(),
                    newest_seq: Some(8),
                    last_fire: Some(2),
                    counted: 4,
                    read: 0,
                    in_delivery: 2,
                    unlogged: 0,
                }),
                caveat: None,
            }]
        );
        let archived = verify_unrestored(&separate, &stalled, &[], RoleTrust::Declined);
        assert!(
            archived.stand_downs.is_empty(),
            "{:?}",
            archived.stand_downs
        );
        assert_eq!(archived.findings.len(), 1, "{:?}", archived.findings);
        assert_eq!(archived.findings[0].step, 4);
        assert_eq!(
            archived.findings[0]
                .unread
                .as_ref()
                .map(|f| (f.counted, f.read)),
            Some((4, 1))
        );

        let unrecorded = verify_unrestored(
            &latest_node_on(LatestDrain::Unrecorded, Some(1)),
            &stalled,
            &[],
            BELIEVED,
        );
        assert_eq!(
            unrecorded.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::LatestFire,
                reason: StandDownReason::LatestDrainUnrecorded,
            }]
        );
        assert_eq!(unrecorded.findings, report.findings);
    }

    /// Where the bag lacks what the comparison needs, the rule stands down
    /// LOUDLY instead of passing: an input whose topic no graph node produces
    /// has no cap on the frames its publishers can still have been
    /// delivering. It stands down only once a counted frame needs that
    /// excuse: a recording whose every count a read explains is judged in
    /// full. A resumed pass that holds no fire of the node and no read its
    /// body made, which is what a node stopped before the pass's anchor
    /// records, stands down by name once a count passes the queue excused
    /// before the node's first fire. One whose node fires in it is judged as
    /// a from-start one, and a count past the reads and the frames in
    /// delivery after that fire is a finding.
    #[test]
    fn a_separate_drain_latest_input_the_bag_cannot_bound_stands_down_loudly() {
        let uncapped = latest_node_on(LatestDrain::Separate, None);
        let stood_down = |reason| {
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::LatestFire,
                reason,
            }]
        };
        for steps in [
            never_fired_on_its_counted_frames(),
            healthy_two_subscriber_recording(),
        ] {
            let report = verify_unrestored(&uncapped, &steps, &[], BELIEVED);
            assert!(report.is_clean(), "{:?}", report.findings);
            assert_eq!(
                report.stand_downs,
                stood_down(StandDownReason::LatestWritersUncapped)
            );
        }
        // Every count after step 1 is a frame a read took: nothing to excuse.
        let explained = healthy_two_subscriber_recording()[1..].to_vec();
        let full = verify_unrestored(&uncapped, &explained, &[], BELIEVED);
        assert!(full.is_clean() && full.stand_downs.is_empty(), "{full:?}");

        let separate = latest_node_on(LatestDrain::Separate, Some(1));
        let resumed = PassRestore::from_sync_heads(BTreeMap::new());
        let unanchored = verify(
            &separate,
            &never_fired_on_its_counted_frames(),
            &[],
            BELIEVED,
            &resumed,
            &PassStops::none(),
        );
        assert!(unanchored.is_clean(), "{:?}", unanchored.findings);
        assert_eq!(
            unanchored.stand_downs,
            stood_down(StandDownReason::LatestUnfiredSinceAnchor)
        );
        assert_eq!(unanchored.before_first_fire, excused_before_first_fire());
        let mut anchored_late = vec![latest_step(0, true, vec![body_read(0, 1)])];
        anchored_late
            .extend((1..=4u32).map(|s| latest_step(u64::from(s), false, vec![counted(s)])));
        let judged = verify(
            &separate,
            &anchored_late,
            &[],
            BELIEVED,
            &resumed,
            &PassStops::none(),
        );
        assert!(judged.stand_downs.is_empty(), "{:?}", judged.stand_downs);
        assert_eq!(judged.findings.len(), 1, "{:?}", judged.findings);
        assert_eq!(judged.findings[0].step, 4);
    }

    /// A latest input whose drain the bag does not record is judged on the
    /// rules that hold on both drains. A step that popped and did not fire
    /// stands down loudly, once, instead of the per-pop fire only one
    /// subscriber owes (which would convict a healthy two-subscriber
    /// recording), and a node that never fires on its counted frames is
    /// still caught. A recording whose every pop fires has nothing to stand
    /// down.
    #[test]
    fn a_latest_input_whose_drain_the_bag_does_not_record_stands_down_loudly() {
        let unrecorded = latest_node_on(LatestDrain::Unrecorded, Some(1));
        let not_recorded = vec![StandDown {
            node_id: "sink".to_string(),
            decider: Decider::LatestFire,
            reason: StandDownReason::LatestDrainUnrecorded,
        }];

        let healthy = verify_unrestored(
            &unrecorded,
            &healthy_two_subscriber_recording(),
            &[],
            BELIEVED,
        );
        assert!(healthy.is_clean(), "{:?}", healthy.findings);
        assert_eq!(healthy.stand_downs, not_recorded);

        let regressed = verify_unrestored(
            &unrecorded,
            &named(never_fired_on_its_counted_frames()),
            &[],
            BELIEVED,
        );
        assert_eq!(regressed.stand_downs, not_recorded);
        assert_eq!(regressed.before_first_fire, excused_before_first_fire());
        assert_eq!(regressed.findings.len(), 1, "{:?}", regressed.findings);
        assert_eq!(regressed.findings[0].step, 4);

        let every_pop_fires: Vec<RecordedStep> = (0..4u32)
            .map(|s| latest_step(u64::from(s), true, vec![counted(s)]))
            .collect();
        let one_subscriber = verify_unrestored(&unrecorded, &every_pop_fires, &[], BELIEVED);
        assert!(one_subscriber.is_clean(), "{:?}", one_subscriber.findings);
        assert!(
            one_subscriber.stand_downs.is_empty(),
            "{:?}",
            one_subscriber.stand_downs
        );
        let twice = {
            let mut steps = every_pop_fires.clone();
            steps[1].fires.push(fire("sink", EPOCH + 1));
            steps
        };
        let bound = verify_unrestored(&unrecorded, &twice, &[], BELIEVED);
        assert_eq!(bound.findings[0].step, 1);
        assert_eq!(bound.findings[0].recorded, StepFires::count(2));
    }

    /// A separate-drain `sink` recording that a `block` input in its rank
    /// holds back: the fire at step 0 reads one frame, the consumer's queue is
    /// then full, so its pre-fire check holds every fire through step 9 while
    /// the trigger drain counts one frame a step, and the fire at step 10
    /// reads what the body queue kept.
    fn held_back_by_a_block_edge_in_its_rank() -> Vec<RecordedStep> {
        let mut steps = vec![latest_step(0, true, vec![counted(0), body_read(0, 1)])];
        steps.extend((1..=9u32).map(|s| latest_step(u64::from(s), false, vec![counted(s)])));
        steps.push(latest_step(10, true, vec![counted(10), body_read(10, 4)]));
        steps
    }

    /// `sink` on `drain` and one writer, producing a topic a `block` input in
    /// its own rank reads.
    fn block_producing_latest_node(drain: LatestDrain) -> Vec<NodeDecl> {
        let mut nodes = latest_node_on(drain, Some(1));
        nodes[0].may_be_held_by = held_in_rank();
        nodes
    }

    /// The `consume = latest` rules never convict a node for a fire that a
    /// `block` input in its own rank can have held: the edge's pre-fire check
    /// holds the fire after the trigger drain popped and leaves no record. On
    /// two subscribers the step whose counted frames outrun the reads and the
    /// frames in delivery stands the unread-frame rule down by name; without
    /// the flag the same recording is a false finding at step 4. A node whose
    /// every count is explained has nothing to stand down, and the one-fire
    /// bound still convicts.
    #[test]
    fn a_separate_drain_latest_node_a_block_edge_in_its_rank_holds_back_is_not_convicted() {
        let held = named(held_back_by_a_block_edge_in_its_rank());
        let block_held = vec![StandDown {
            node_id: "sink".to_string(),
            decider: Decider::LatestFire,
            reason: StandDownReason::LatestBlockHeld,
        }];
        let separate = block_producing_latest_node(LatestDrain::Separate);
        let report = verify_unrestored(&separate, &held, &[], BELIEVED);
        assert!(report.is_clean(), "{:?}", report.findings);
        assert_eq!(report.stand_downs, block_held);

        // Read through an unrecorded drain, the same steps stand the
        // unread-frame rule down the same way, besides the unrecorded drain's
        // own note.
        let unrecorded = verify_unrestored(
            &block_producing_latest_node(LatestDrain::Unrecorded),
            &held,
            &[],
            BELIEVED,
        );
        assert!(unrecorded.is_clean(), "{:?}", unrecorded.findings);
        assert!(
            unrecorded.stand_downs.contains(&block_held[0]),
            "{:?}",
            unrecorded.stand_downs
        );

        // The anti-tautology half: the flag is what clears it.
        let unflagged = verify_unrestored(
            &latest_node_on(LatestDrain::Separate, Some(1)),
            &held,
            &[],
            BELIEVED,
        );
        assert_eq!(unflagged.findings.len(), 1, "{:?}", unflagged.findings);
        assert_eq!(unflagged.findings[0].step, 4);
        assert!(unflagged.findings[0].unread.is_some());

        let healthy = verify_unrestored(
            &separate,
            &healthy_two_subscriber_recording(),
            &[],
            BELIEVED,
        );
        assert!(healthy.is_clean(), "{:?}", healthy.findings);
        assert!(healthy.stand_downs.is_empty(), "{:?}", healthy.stand_downs);

        let mut twice = held.clone();
        twice[0].fires.push(fire("sink", EPOCH));
        let bound = verify_unrestored(&separate, &twice, &[], BELIEVED);
        assert_eq!(bound.findings[0].step, 0);
        assert_eq!(bound.findings[0].recorded, StepFires::count(2));
    }

    /// On one subscriber a step whose drain popped owes the fire, unless a
    /// `block` input in the node's own rank can have held it: the first such
    /// step stands the per-pop rule down by name, once, and the one-fire
    /// bound keeps running. Without the flag the same recording is a false
    /// finding at step 1. A recording whose every pop fires has nothing to
    /// stand down.
    #[test]
    fn a_unified_latest_node_a_block_edge_in_its_rank_holds_back_is_not_convicted() {
        let held: Vec<RecordedStep> = (0..=10u32)
            .map(|s| latest_step(u64::from(s), s == 0 || s == 10, vec![counted(s)]))
            .collect();
        let unified = block_producing_latest_node(LatestDrain::Unified);
        let report = verify_unrestored(&unified, &held, &[], BELIEVED);
        assert!(report.is_clean(), "{:?}", report.findings);
        assert_eq!(
            report.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::LatestFire,
                reason: StandDownReason::LatestBlockHeld,
            }]
        );

        let unflagged = verify_unrestored(&latest_node(), &held, &[], BELIEVED);
        assert_eq!(unflagged.findings.len(), 1, "{:?}", unflagged.findings);
        assert_eq!(unflagged.findings[0].step, 1);
        assert_eq!(unflagged.findings[0].expected, StepFires::count(1));

        let every_pop_fires: Vec<RecordedStep> = (0..4u32)
            .map(|s| latest_step(u64::from(s), true, vec![counted(s)]))
            .collect();
        let one_subscriber = verify_unrestored(&unified, &every_pop_fires, &[], BELIEVED);
        assert!(one_subscriber.is_clean(), "{:?}", one_subscriber.findings);
        assert!(
            one_subscriber.stand_downs.is_empty(),
            "{:?}",
            one_subscriber.stand_downs
        );
        let mut twice = held.clone();
        twice[10].fires.push(fire("sink", EPOCH + 10));
        let bound = verify_unrestored(&unified, &twice, &[], BELIEVED);
        assert_eq!(bound.findings[0].step, 10);
        assert_eq!(bound.findings[0].recorded, StepFires::count(2));
    }

    /// A resumed pass checks a count against the frames in delivery before it
    /// asks for the excuse before the node's first fire, and keeps its carry
    /// when it does excuse one. A first retained step that counts one frame
    /// still in delivery is judged with nothing stood down, so the node that
    /// later stops firing is caught; and a pass whose counts before the
    /// node's first fire do need a read before the recording names that once
    /// and still catches the node that stops firing after its first fire.
    /// Neither holds the annotation that opened its writer's run: its counts
    /// are that one writer's.
    #[test]
    fn a_resumed_latest_pass_is_judged_from_the_frames_in_delivery_and_its_first_fire() {
        let resumed = PassRestore::from_sync_heads(BTreeMap::new());
        let separate = latest_node_on(LatestDrain::Separate, Some(1));
        let judge = |steps: &[RecordedStep]| {
            verify(
                &separate,
                steps,
                &[],
                BELIEVED,
                &resumed,
                &PassStops::none(),
            )
        };

        let mut in_delivery = vec![
            latest_step(0, false, vec![counted(0)]),
            latest_step(1, true, vec![body_read(0, 1)]),
        ];
        in_delivery.extend((2..=6u32).map(|s| latest_step(u64::from(s), false, vec![counted(s)])));
        let judged = judge(&in_delivery);
        assert!(judged.stand_downs.is_empty(), "{:?}", judged.stand_downs);
        assert_eq!(judged.findings.len(), 1, "{:?}", judged.findings);
        assert_eq!(judged.findings[0].step, 5);
        let frames = judged.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.last_fire,
                frames.counted,
                frames.read,
                frames.in_delivery
            ),
            (Some(1), 4, 1, 2)
        );

        let mut excused_then_fired: Vec<RecordedStep> = (0..=3u32)
            .map(|s| latest_step(u64::from(s), false, vec![counted(s)]))
            .collect();
        excused_then_fired.push(latest_step(4, true, vec![body_read(4, 1)]));
        excused_then_fired
            .extend((5..=9u32).map(|s| latest_step(u64::from(s), false, vec![counted(s)])));
        let reanchored = judge(&excused_then_fired);
        assert!(
            reanchored.stand_downs.is_empty(),
            "{:?}",
            reanchored.stand_downs
        );
        assert_eq!(reanchored.before_first_fire, excused_before_first_fire());
        assert_eq!(reanchored.findings.len(), 1, "{:?}", reanchored.findings);
        assert_eq!(reanchored.findings[0].step, 8);
        assert_eq!(
            reanchored.findings[0].unread.as_ref().map(|f| f.last_fire),
            Some(Some(4))
        );
    }

    /// A node can read its inputs in its `init`, which runs before a
    /// recording arms the read log. Four frames a producer published before
    /// that read are taken there while their copies stay in the trigger
    /// queue, so the first step counts four frames no recorded read took and
    /// the body probe finds nothing to fire on. Before the node's first fire
    /// one queue of the input (its depth per writer) is excused, named once,
    /// and the fire at step 1 ends the excuse. A count past that queue before
    /// the first fire is a finding, and so is one past the reads and the
    /// frames in delivery after it.
    #[test]
    fn frames_a_node_read_in_its_init_are_excused_up_to_one_queue_before_its_first_fire() {
        let deep = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let read_in_init = latest_step(
            0,
            false,
            vec![latest_read(
                ReadOutcomeKind::DrainedBatch,
                3,
                4,
                ReadSiteRole::Drain,
            )],
        );
        let healthy = vec![
            read_in_init.clone(),
            latest_step(1, true, vec![counted(4), body_read(4, 1)]),
        ];
        let report = verify_unrestored(&deep, &healthy, &[], BELIEVED);
        assert!(report.is_clean(), "{:?}", report.findings);
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(report.before_first_fire, excused_before_first_fire());

        let mut past_one_queue = vec![read_in_init];
        past_one_queue
            .extend((1..=3u32).map(|s| latest_step(u64::from(s), false, vec![counted(s + 3)])));
        let unfired = verify_unrestored(&deep, &named(past_one_queue), &[], BELIEVED);
        assert_eq!(unfired.findings.len(), 1, "{:?}", unfired.findings);
        assert_eq!(unfired.findings[0].step, 3);
        let frames = unfired.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.last_fire,
                frames.counted,
                frames.read,
                frames.in_delivery,
                frames.unlogged
            ),
            (None, 7, 0, 2, 4)
        );

        let mut stops_after_it = healthy;
        stops_after_it
            .extend((2..=5u32).map(|s| latest_step(u64::from(s), false, vec![counted(s + 3)])));
        let anchored = verify_unrestored(&deep, &named(stops_after_it), &[], BELIEVED);
        assert!(
            anchored.stand_downs.is_empty(),
            "{:?}",
            anchored.stand_downs
        );
        assert_eq!(anchored.before_first_fire, excused_before_first_fire());
        assert_eq!(anchored.findings.len(), 1, "{:?}", anchored.findings);
        assert_eq!(anchored.findings[0].step, 5);
        let frames = anchored.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.last_fire,
                frames.counted,
                frames.read,
                frames.in_delivery,
                frames.unlogged
            ),
            (Some(1), 4, 1, 2, 0)
        );
    }

    /// The queue excused before a node's first fire widens the unread-frame
    /// rule, and the rule still judges the node, so the excuse is reported as
    /// a judged note and never as a stand-down: a node whose init read four
    /// frames re-derives clean with nothing stood down and one note naming
    /// the node and the input, which never renders as "not verified", and a
    /// node whose count passes that queue is a finding beside the same note
    /// with nothing stood down. A read-log stand-down that then stops the
    /// rule for the node withdraws the note, as a Sync node's carried-heads
    /// note is withdrawn; a stand-down of the unread-frame rule alone keeps
    /// it, because the steps before it were judged on the allowance, and the
    /// note's text says a count past the queue is a finding unless a
    /// stand-down of the node names why not, which is true beside that
    /// stand-down too.
    #[test]
    fn the_queue_excused_before_a_first_fire_is_reported_as_judged_not_as_not_verified() {
        let deep = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let init_copies = latest_step(
            0,
            false,
            vec![latest_read(
                ReadOutcomeKind::DrainedBatch,
                3,
                4,
                ReadSiteRole::Drain,
            )],
        );
        let healthy = vec![
            init_copies.clone(),
            latest_step(1, true, vec![counted(4), body_read(4, 1)]),
        ];
        let report = verify_unrestored(&deep, &healthy, &[], BELIEVED);
        assert!(report.is_clean(), "{:?}", report.findings);
        assert!(
            report.stand_downs.is_empty(),
            "the node was judged: {:?}",
            report.stand_downs
        );
        assert_eq!(report.before_first_fire, excused_before_first_fire());
        let rendered = report.before_first_fire[0].to_string();
        assert_eq!(
            rendered,
            "node 'sink' consume = latest fire count: input 'inp' judged with one queue \
             excused before the node's first fire in the pass, since a read the read log \
             does not hold (in the node's init, or before a resumed pass's first retained \
             step) can have taken that many of the frames its trigger drain counted; a count \
             past that queue is judged as one after a fire is, a finding unless a stand-down \
             of this node names why not (report-only; the excuse can only drop a finding, \
             never invent one)"
        );
        assert!(!rendered.contains("not verified"), "{rendered}");

        let mut past_one_queue = vec![init_copies];
        past_one_queue
            .extend((1..=3u32).map(|s| latest_step(u64::from(s), false, vec![counted(s + 3)])));
        let past_one_queue = named(past_one_queue);
        let unfired = verify_unrestored(&deep, &past_one_queue, &[], BELIEVED);
        assert_eq!(unfired.findings.len(), 1, "{:?}", unfired.findings);
        assert_eq!(unfired.findings[0].step, 3);
        assert!(
            unfired.stand_downs.is_empty(),
            "a finding and a stand-down for one rule on one node: {:?}",
            unfired.stand_downs
        );
        assert_eq!(unfired.before_first_fire, excused_before_first_fire());

        let mut truncated = healthy.clone();
        truncated[1].reads.insert(
            0,
            RecordedRead {
                served_seq: None,
                ..latest_read(ReadOutcomeKind::Truncated, 0, 1, ReadSiteRole::Drain)
            },
        );
        let declined = verify_unrestored(&deep, &truncated, &[], BELIEVED);
        assert_eq!(
            declined.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::LatestFire,
                reason: StandDownReason::TruncatedReadLog,
            }]
        );
        assert!(
            declined.before_first_fire.is_empty(),
            "a node the rule declined was not judged on the allowance: {:?}",
            declined.before_first_fire
        );

        let mut block_producing = deep.clone();
        block_producing[0].may_be_held_by = held_in_rank();
        let held = verify_unrestored(&block_producing, &past_one_queue, &[], BELIEVED);
        assert!(held.is_clean(), "{:?}", held.findings);
        assert_eq!(
            held.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::LatestFire,
                reason: StandDownReason::LatestBlockHeld,
            }]
        );
        assert_eq!(held.before_first_fire, excused_before_first_fire());
        assert_eq!(held.before_first_fire[0].to_string(), rendered);
    }

    /// The excuse before a node's first fire is one queue, not the rest of
    /// the pass. A resumed pass whose node first fires at its end, after its
    /// trigger drain counted a thousand frames, is a finding at the step
    /// whose count passes the reads, two frames per writer in delivery and
    /// one queue (depth 4 and one writer: the seventh count), and a
    /// from-start pass whose node never fires is judged the same way. The
    /// resumed bag begins inside its writer's run and the from-start one
    /// holds the annotation that opens it. Two writers double both
    /// allowances. A topic no graph node produces bounds neither, so the rule
    /// stands down by name.
    #[test]
    fn a_count_before_a_first_fire_is_a_finding_once_it_passes_one_queue() {
        let mut mid_run: Vec<RecordedStep> = (0..1000u32)
            .map(|s| latest_step(u64::from(s), false, vec![counted(s)]))
            .collect();
        let from_start = named(mid_run.clone());
        mid_run.push(latest_step(1000, true, vec![body_read(1000, 1)]));
        let resumed = PassRestore::from_sync_heads(BTreeMap::new());
        let judge = |writers, restore: &PassRestore| {
            let never = if restore.resumed {
                &mid_run
            } else {
                &from_start
            };
            verify(
                &latest_node_with(LatestDrain::Separate, writers, 4),
                never,
                &[],
                BELIEVED,
                restore,
                &PassStops::none(),
            )
        };
        for restore in [resumed.clone(), PassRestore::none()] {
            let report = judge(Some(1), &restore);
            assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
            assert_eq!(report.before_first_fire, excused_before_first_fire());
            assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
            assert_eq!(report.findings[0].step, 6);
            let frames = report.findings[0]
                .unread
                .as_ref()
                .expect("the counted frames");
            assert_eq!(
                (
                    frames.last_fire,
                    frames.counted,
                    frames.read,
                    frames.in_delivery,
                    frames.unlogged
                ),
                (None, 7, 0, 2, 4)
            );
        }
        let two_writers = judge(Some(2), &resumed);
        assert_eq!(two_writers.findings.len(), 1, "{:?}", two_writers.findings);
        assert_eq!(two_writers.findings[0].step, 12);

        let uncapped = judge(None, &resumed);
        assert!(uncapped.is_clean(), "{:?}", uncapped.findings);
        assert_eq!(
            uncapped.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::LatestFire,
                reason: StandDownReason::LatestWritersUncapped,
            }]
        );
    }

    /// A node a `NodeError::Fatal` return stopped before a resumed pass's
    /// anchor fires nothing and reads nothing in the pass, while its trigger
    /// drain keeps counting what its writer publishes. The bag records no
    /// stop and the resumed re-execution fires only what the recording fired,
    /// so no stop reaches the rule, and twenty counts at depth 4 and one
    /// writer are not a finding. A from-start pass re-executes the stopping
    /// fire, so there the same counts with no stop are a finding at the
    /// seventh. A node the resumed pass shows alive is still judged: one
    /// that fires at the first retained step and then stops firing is a
    /// finding at the fourth count after that fire, and one that fires only
    /// at the end of the pass is a finding at the seventh count before it.
    /// A read its body made on any input shows it ran too; an empty consult
    /// of the boundary drain does not. The stand-down waits for the count
    /// the rule would convict: a stopped node whose counts stay inside the
    /// excused queue has nothing stood down for it. An archived reading of
    /// the same records and a drain the bag does not record stand down the
    /// same way.
    #[test]
    fn a_node_stopped_before_a_resumed_pass_is_not_convicted_on_the_frames_it_never_read() {
        let deep = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let resumed = PassRestore::from_sync_heads(BTreeMap::new());
        let judge = |steps: &[RecordedStep], restore: &PassRestore| {
            verify(&deep, steps, &[], BELIEVED, restore, &PassStops::none())
        };
        let unfired = StandDown {
            node_id: "sink".to_string(),
            decider: Decider::LatestFire,
            reason: StandDownReason::LatestUnfiredSinceAnchor,
        };
        let stopped: Vec<RecordedStep> = (0..20u32)
            .map(|s| latest_step(u64::from(s), false, vec![counted(s)]))
            .collect();
        let report = judge(&stopped, &resumed);
        assert!(report.is_clean(), "{:?}", report.findings);
        assert_eq!(report.stand_downs, vec![unfired.clone()]);
        assert_eq!(report.before_first_fire, excused_before_first_fire());
        assert_eq!(unfired.reason.code(), "latest_unfired_since_anchor");
        assert_eq!(
            unfired.reason.label(),
            "the resumed pass holds no fire of the node and no read its body made while its \
             trigger drain counted frames, which a node stopped before the pass's anchor and a \
             running node the scheduler never fired in the pass both record; the recording \
             does not state whether the node had stopped at the anchor, which is what would \
             tell the two apart"
        );
        let rendered = unfired.to_string();
        assert!(
            rendered.starts_with("not verified: node 'sink' consume = latest fire count ")
                && rendered.ends_with(unfired.reason.label()),
            "{rendered}"
        );
        // The judged note beside it does not claim the count past the queue
        // was a finding: it names the stand-down as the exception.
        assert!(
            report.before_first_fire[0]
                .to_string()
                .contains("a finding unless a stand-down of this node names why not"),
            "{}",
            report.before_first_fire[0]
        );
        assert_eq!(report, judge(&stopped, &resumed), "two runs agree");

        let archived = verify(
            &deep,
            &stopped,
            &[],
            RoleTrust::Declined,
            &resumed,
            &PassStops::none(),
        );
        assert!(archived.is_clean(), "{:?}", archived.findings);
        assert_eq!(archived.stand_downs, report.stand_downs);
        assert_eq!(archived.before_first_fire, report.before_first_fire);
        let unrecorded = verify(
            &latest_node_with(LatestDrain::Unrecorded, Some(1), 4),
            &stopped,
            &[],
            BELIEVED,
            &resumed,
            &PassStops::none(),
        );
        assert!(unrecorded.is_clean(), "{:?}", unrecorded.findings);
        assert_eq!(unrecorded.stand_downs.last(), Some(&unfired));

        let inside_the_queue = judge(&stopped[..4], &resumed);
        assert!(
            inside_the_queue.is_clean(),
            "{:?}",
            inside_the_queue.findings
        );
        assert!(
            inside_the_queue.stand_downs.is_empty(),
            "{:?}",
            inside_the_queue.stand_downs
        );
        assert_eq!(
            inside_the_queue.before_first_fire,
            excused_before_first_fire()
        );

        let mut empty_consult = stopped.clone();
        empty_consult[10].reads.push(RecordedRead {
            served_seq: None,
            ..latest_read(ReadOutcomeKind::NoFrame, 0, 0, ReadSiteRole::Drain)
        });
        assert_eq!(judge(&empty_consult, &resumed), report);

        let from_start = judge(&named(stopped.clone()), &PassRestore::none());
        assert_eq!(from_start.findings.len(), 1, "{:?}", from_start.findings);
        assert_eq!(from_start.findings[0].step, 6);
        assert!(
            !from_start.stand_downs.contains(&unfired),
            "{:?}",
            from_start.stand_downs
        );

        for body in [
            empty_body_read(),
            RecordedRead {
                input: "ctx".to_string(),
                ..body_read(30, 1)
            },
        ] {
            let mut read_once = stopped.clone();
            read_once[10].reads.push(body.clone());
            let ran = judge(&read_once, &resumed);
            assert_eq!(ran.findings.len(), 1, "{body:?}: {:?}", ran.findings);
            assert_eq!(ran.findings[0].step, 6, "{body:?}");
            assert!(!ran.stand_downs.contains(&unfired), "{body:?}");
        }

        let mut stalls = vec![latest_step(0, true, vec![counted(0), body_read(0, 1)])];
        stalls.extend(stopped[1..].iter().cloned());
        let stalled = judge(&stalls, &resumed);
        assert_eq!(stalled.findings.len(), 1, "{:?}", stalled.findings);
        assert_eq!(stalled.findings[0].step, 4);
        assert_eq!(
            stalled.findings[0].unread.as_ref().map(|f| (
                f.last_fire,
                f.counted,
                f.read,
                f.in_delivery,
                f.unlogged
            )),
            Some((Some(0), 4, 1, 2, 0))
        );

        let mut fires_late = stopped.clone();
        fires_late.push(latest_step(20, true, vec![body_read(20, 1)]));
        let late = judge(&fires_late, &resumed);
        assert_eq!(late.findings.len(), 1, "{:?}", late.findings);
        assert_eq!(late.findings[0].step, 6);
    }

    /// One of the two writers of `sink`'s topic in the writer tests below.
    const WRITER_A: u64 = 0xA11C_E000_0000_0001;
    /// The other.
    const WRITER_B: u64 = 0xB0B0_0000_0000_0002;

    /// A producer annotation on `sink`'s trigger drain naming `writer`: the
    /// writer of every drain-site record after it, up to the next annotation.
    fn annotation(writer: u64, seq: u32) -> RecordedRead {
        RecordedRead {
            writer: Some(writer),
            ..latest_read(ReadOutcomeKind::Producer, seq, 0, ReadSiteRole::Drain)
        }
    }

    /// The trigger drain's count of `frames`, each a writer and its wire
    /// sequence in pop order, as a current recorder stages it: a `BatchFrame`
    /// for every frame but the newest, which the `DrainedBatch` names, and an
    /// annotation before each record whose writer is not the one before it,
    /// the first record's included.
    fn named_count(frames: &[(u64, u32)]) -> Vec<RecordedRead> {
        let popped = u32::try_from(frames.len()).expect("a test burst");
        let mut out = Vec::new();
        let mut run = None;
        for (pos, &(writer, seq)) in frames.iter().enumerate() {
            if run != Some(writer) {
                out.push(annotation(writer, seq));
                run = Some(writer);
            }
            out.push(if pos + 1 == frames.len() {
                counted_burst(seq, popped)
            } else {
                latest_read(ReadOutcomeKind::BatchFrame, seq, 0, ReadSiteRole::Drain)
            });
        }
        out
    }

    /// `steps` as a current recorder stages them from the start of a
    /// recording for one writer of `sink`'s topic, [`WRITER_A`]: the
    /// annotation that opens the writer's run on the trigger drain before its
    /// first count, and a `BatchFrame` before a count of more than one for
    /// each of its frames but the newest, each at the count's own role. A bag
    /// that begins mid-run does not hold that annotation.
    fn named(steps: Vec<RecordedStep>) -> Vec<RecordedStep> {
        let mut opened = false;
        steps
            .into_iter()
            .map(|mut step| {
                let mut reads = Vec::with_capacity(step.reads.len());
                for read in std::mem::take(&mut step.reads) {
                    if read.kind == ReadOutcomeKind::DrainedBatch && read.role != ReadSiteRole::Body
                    {
                        let newest = read.served_seq.unwrap_or(0);
                        if !opened {
                            reads.push(RecordedRead {
                                role: read.role,
                                ..annotation(WRITER_A, newest)
                            });
                            opened = true;
                        }
                        for back in (1..read.popped).rev() {
                            reads.push(latest_read(
                                ReadOutcomeKind::BatchFrame,
                                newest.wrapping_sub(back),
                                0,
                                read.role,
                            ));
                        }
                    }
                    reads.push(read);
                }
                step.reads = reads;
                step
            })
            .collect()
    }

    /// A graph-owned topic opened on a service that already existed with more
    /// publisher slots than the graph provisions accepts a publisher from
    /// outside the graph, so the graph's cap of one writer bounds nothing.
    /// Two writers at depth 4 fill the trigger queue with eight frames; the
    /// node's init read their eight copies from the queue it reads, so the
    /// first step counts all eight and the body probe finds nothing to fire
    /// on. The read log names both writers, and their two queues are
    /// excused before the node's first fire, named once. Two queues and no
    /// more: the thirteenth count before the first fire is a finding with the
    /// two writers' allowances in it. A bag that does not name the writer of
    /// every frame stands the count down by name instead of convicting it on
    /// the cap, whether it carries no annotation or batch frame or, as a
    /// recorder without batch frames does, names only the newest frame of
    /// the count.
    #[test]
    fn a_second_writer_the_read_log_names_widens_the_queue_before_the_first_fire() {
        let deep = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let init_copies: Vec<(u64, u32)> = (0..4)
            .map(|s| (WRITER_A, s))
            .chain((0..4).map(|s| (WRITER_B, 100 + s)))
            .collect();
        let mut first_fire = named_count(&[(WRITER_A, 4)]);
        first_fire.push(body_read(4, 1));
        let healthy = vec![
            latest_step(0, false, named_count(&init_copies)),
            latest_step(1, true, first_fire),
        ];
        let report = verify_unrestored(&deep, &healthy, &[], BELIEVED);
        assert!(report.is_clean(), "{:?}", report.findings);
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(report.before_first_fire, excused_before_first_fire());

        let mut stalled = vec![healthy[0].clone()];
        stalled.extend((1..=5u32).map(|s| {
            let writer = if s % 2 == 0 { WRITER_A } else { WRITER_B };
            latest_step(u64::from(s), false, named_count(&[(writer, 200 + s)]))
        }));
        let past = verify_unrestored(&deep, &stalled, &[], BELIEVED);
        assert!(past.stand_downs.is_empty(), "{:?}", past.stand_downs);
        assert_eq!(past.before_first_fire, excused_before_first_fire());
        assert_eq!(past.findings.len(), 1, "{:?}", past.findings);
        assert_eq!(past.findings[0].step, 5);
        let frames = past.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.counted,
                frames.read,
                frames.in_delivery,
                frames.unlogged
            ),
            (13, 0, 4, 8)
        );

        let unnamed_writers = vec![StandDown {
            node_id: "sink".to_string(),
            decider: Decider::LatestFire,
            reason: StandDownReason::LatestWritersUnnamed,
        }];
        let unannotated: Vec<RecordedStep> = healthy
            .iter()
            .map(|step| RecordedStep {
                reads: step
                    .reads
                    .iter()
                    .filter(|r| {
                        !matches!(
                            r.kind,
                            ReadOutcomeKind::Producer | ReadOutcomeKind::BatchFrame
                        )
                    })
                    .cloned()
                    .collect(),
                ..step.clone()
            })
            .collect();
        let named_none = verify_unrestored(&deep, &unannotated, &[], BELIEVED);
        assert!(named_none.is_clean(), "{:?}", named_none.findings);
        assert_eq!(named_none.stand_downs, unnamed_writers);

        let mut newest_only = healthy.clone();
        newest_only[0].reads = vec![annotation(WRITER_B, 103), counted_burst(103, 8)];
        let one_named = verify_unrestored(&deep, &newest_only, &[], BELIEVED);
        assert!(one_named.is_clean(), "{:?}", one_named.findings);
        assert_eq!(one_named.stand_downs, unnamed_writers);
    }

    /// After a fire whose read took three frames, two writers the read log
    /// names can each be delivering two of the frames the trigger drain
    /// counts, so the first three counts are those frames, the next four can
    /// be in delivery, and the eighth owes the fire. The same counts with no
    /// annotation are, on a bag from trace format 8 on, the one writer the
    /// pass began inside, and the sixth owes the fire. On a bag below it they
    /// name no writer and stand down by name at the sixth, the first the
    /// graph's cap of one writer cannot explain, and the carry stays until
    /// the next fire: after it, a count whose every frame since that fire is
    /// named is judged again, and one writer named after that fire is held to
    /// two frames in delivery.
    #[test]
    fn a_second_writer_the_read_log_names_doubles_the_frames_in_delivery() {
        let separate = latest_node_on(LatestDrain::Separate, Some(1));
        let older = latest_node_recorded(
            LatestDrain::Separate,
            Some(1),
            LATEST_DEPTH,
            EdgeIdentity::MultiWriterEdges,
        );
        let mut steps = vec![latest_step(0, true, vec![body_read(0, 3)])];
        steps.extend((1..=8u32).map(|s| {
            let writer = if s % 2 == 0 { WRITER_A } else { WRITER_B };
            latest_step(u64::from(s), false, named_count(&[(writer, s)]))
        }));
        let report = verify_unrestored(&separate, &steps, &[], BELIEVED);
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 8);
        let frames = report.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.last_fire,
                frames.counted,
                frames.read,
                frames.in_delivery
            ),
            (Some(0), 8, 3, 4)
        );

        let mut unnamed: Vec<RecordedStep> = (0..=8u32)
            .map(|s| {
                if s == 0 {
                    latest_step(0, true, vec![body_read(0, 3)])
                } else {
                    latest_step(u64::from(s), false, vec![counted(s)])
                }
            })
            .collect();
        let inherited = verify_unrestored(&separate, &unnamed, &[], BELIEVED);
        assert!(
            inherited.stand_downs.is_empty(),
            "{:?}",
            inherited.stand_downs
        );
        assert_eq!(inherited.findings.len(), 1, "{:?}", inherited.findings);
        assert_eq!(inherited.findings[0].step, 6);
        assert_eq!(
            inherited.findings[0].unread.as_ref().map(|f| (
                f.last_fire,
                f.counted,
                f.read,
                f.in_delivery
            )),
            Some((Some(0), 6, 3, 2))
        );
        let stood_down = verify_unrestored(&older, &unnamed, &[], BELIEVED);
        assert!(stood_down.is_clean(), "{:?}", stood_down.findings);
        assert_eq!(
            stood_down.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::LatestFire,
                reason: StandDownReason::LatestWritersUnnamed,
            }]
        );
        unnamed.push(latest_step(9, true, vec![body_read(9, 1)]));
        unnamed.extend(
            (10..=13u32).map(|s| latest_step(u64::from(s), false, named_count(&[(WRITER_A, s)]))),
        );
        let judged_again = verify_unrestored(&older, &unnamed, &[], BELIEVED);
        assert_eq!(judged_again.stand_downs, stood_down.stand_downs);
        assert_eq!(
            judged_again.findings.len(),
            1,
            "{:?}",
            judged_again.findings
        );
        assert_eq!(judged_again.findings[0].step, 13);
        assert_eq!(
            judged_again.findings[0].unread.as_ref().map(|f| (
                f.last_fire,
                f.counted,
                f.read,
                f.in_delivery
            )),
            Some((Some(9), 4, 1, 2))
        );
    }

    /// A counted frame's writer is named only through its own read site's
    /// open run: an annotation on the node body's reads names nothing the
    /// trigger drain counts, and a count names its newest frame and each
    /// `BatchFrame` before it whose site has a run. The run carries to the
    /// site's later counts. Before the drain site's first annotation, a bag
    /// from trace format 8 on names the count's newest frame as the writer
    /// of the run the pass began inside, one writer more, and a bag below it
    /// names nothing. An archived bag's unstamped roles share one site.
    #[test]
    fn the_read_log_names_a_counted_frame_only_through_its_own_sites_run() {
        for (identity, before_the_run, writers) in [
            (EdgeIdentity::MultiWriterEdges, 2, 2),
            (EdgeIdentity::EveryEdge, 1, 3),
        ] {
            let mut named = LatestWriters::new(identity);
            let body_annotation = RecordedRead {
                role: ReadSiteRole::Body,
                ..annotation(WRITER_A, 0)
            };
            assert_eq!(named.fold(&body_annotation, BELIEVED), 0);
            assert_eq!(named.fold(&body_read(0, 1), BELIEVED), 0);
            assert_eq!(
                named.fold(&counted_burst(2, 2), BELIEVED),
                before_the_run,
                "{identity:?}"
            );
            assert_eq!(named.fold(&annotation(WRITER_B, 4), BELIEVED), 0);
            let batch = latest_read(ReadOutcomeKind::BatchFrame, 3, 0, ReadSiteRole::Drain);
            assert_eq!(named.fold(&batch, BELIEVED), 0);
            assert_eq!(named.fold(&counted_burst(4, 3), BELIEVED), 1);
            assert_eq!(named.fold(&counted(5), BELIEVED), 0);
            assert_eq!(named.count(), writers, "{identity:?}");
        }

        let mut archived = LatestWriters::new(EdgeIdentity::MultiWriterEdges);
        let unstamped = |read: RecordedRead| RecordedRead {
            role: ReadSiteRole::Unstamped,
            ..read
        };
        let declined = RoleTrust::Declined;
        assert_eq!(
            archived.fold(&unstamped(annotation(WRITER_A, 0)), declined),
            0
        );
        assert_eq!(archived.fold(&unstamped(counted(0)), declined), 0);
        assert_eq!(archived.fold(&unstamped(counted_burst(2, 2)), declined), 1);
        assert_eq!(archived.count(), 1);
    }

    /// A `BatchFrame` names a frame only of the read it precedes, and only
    /// through its site's run. Before the drain site's first annotation, a
    /// bag from trace format 8 on names batch frames as the writer of the
    /// run the pass began inside, one writer more, even when an annotation
    /// opens a new run before the read; a bag below it names none of them.
    /// The credit ends at its read: the next count of more than one with no
    /// batch frames names only its newest frame. A count that names no
    /// served frame and carries no batch frames names no writer on either.
    #[test]
    fn a_batch_frame_names_a_counted_frame_only_for_the_read_it_precedes() {
        let drain_batch =
            |seq| latest_read(ReadOutcomeKind::BatchFrame, seq, 0, ReadSiteRole::Drain);
        for (identity, unnamed_before_the_run, inherited) in [
            (EdgeIdentity::MultiWriterEdges, 3, 0),
            (EdgeIdentity::EveryEdge, 0, 1),
        ] {
            let mut before_any = LatestWriters::new(identity);
            assert_eq!(before_any.fold(&drain_batch(1), BELIEVED), 0);
            assert_eq!(before_any.fold(&drain_batch(2), BELIEVED), 0);
            assert_eq!(
                before_any.fold(&counted_burst(3, 3), BELIEVED),
                unnamed_before_the_run,
                "{identity:?}"
            );
            assert_eq!(before_any.count(), inherited, "{identity:?}");

            let mut new_run = LatestWriters::new(identity);
            assert_eq!(new_run.fold(&drain_batch(1), BELIEVED), 0);
            assert_eq!(new_run.fold(&annotation(WRITER_B, 2), BELIEVED), 0);
            assert_eq!(
                new_run.fold(&counted_burst(2, 2), BELIEVED),
                1 - inherited,
                "{identity:?}"
            );
            assert_eq!(new_run.count(), 1 + inherited, "{identity:?}");

            let mut credit = LatestWriters::new(identity);
            assert_eq!(credit.fold(&annotation(WRITER_A, 0), BELIEVED), 0);
            assert_eq!(credit.fold(&drain_batch(0), BELIEVED), 0);
            assert_eq!(credit.fold(&counted_burst(1, 2), BELIEVED), 0);
            assert_eq!(
                credit.fold(&counted_burst(4, 3), BELIEVED),
                2,
                "{identity:?}"
            );
            assert_eq!(credit.count(), 1, "{identity:?}");

            let mut seqless = LatestWriters::new(identity);
            let no_served_frame = |popped| RecordedRead {
                served_seq: None,
                ..counted_burst(0, popped)
            };
            assert_eq!(
                seqless.fold(&no_served_frame(1), BELIEVED),
                1,
                "{identity:?}"
            );
            assert_eq!(
                seqless.fold(&no_served_frame(2), BELIEVED),
                2,
                "{identity:?}"
            );
            assert_eq!(seqless.count(), 0, "{identity:?}");
        }
    }

    /// A bag that begins mid-run (a resumed pass, a ring capture) does not
    /// hold the annotation that opened its writer's run on the trigger drain:
    /// a recorder stages one when a site's run opens, so every count in the
    /// bag is bare. From trace format 8 on a writer change on any edge
    /// stages an annotation, so those counts are the one writer the bag began
    /// inside, and a node that misses the fire its counts owe before its
    /// first fire in the pass is a finding at the seventh count (depth 4, one
    /// writer), as on a bag that holds the annotation.
    #[test]
    fn a_pass_that_begins_inside_a_writer_run_still_convicts_a_node_that_stops_firing() {
        let deep = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let resumed = PassRestore::from_sync_heads(BTreeMap::new());
        let mut bare: Vec<RecordedStep> = (0..20u32)
            .map(|s| latest_step(u64::from(s), false, vec![counted(s)]))
            .collect();
        bare.push(latest_step(20, true, vec![body_read(20, 1)]));
        let report = verify(&deep, &bare, &[], BELIEVED, &resumed, &PassStops::none());
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(report.before_first_fire, excused_before_first_fire());
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 6);
        let frames = report.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.last_fire,
                frames.counted,
                frames.read,
                frames.in_delivery,
                frames.unlogged
            ),
            (None, 7, 0, 2, 4)
        );

        // Below trace format 8 a single-writer edge carries no annotation, so
        // the same counts name no writer and stand down by name.
        let older = latest_node_recorded(
            LatestDrain::Separate,
            Some(1),
            4,
            EdgeIdentity::MultiWriterEdges,
        );
        let unnamed = vec![StandDown {
            node_id: "sink".to_string(),
            decider: Decider::LatestFire,
            reason: StandDownReason::LatestWritersUnnamed,
        }];
        let report = verify(&older, &bare, &[], BELIEVED, &resumed, &PassStops::none());
        assert!(report.is_clean(), "{:?}", report.findings);
        assert_eq!(report.stand_downs, unnamed);

        // A count that names no served frame names no writer either.
        let mut seqless = bare;
        seqless[3].reads[0].served_seq = None;
        let report = verify(&deep, &seqless, &[], BELIEVED, &resumed, &PassStops::none());
        assert!(report.is_clean(), "{:?}", report.findings);
        assert_eq!(report.stand_downs, unnamed);
    }

    /// A writer that starts publishing inside such a bag opens its run with
    /// an annotation, and the writer the bag began inside still counts: two
    /// writers at depth 4 excuse twelve counts before the node's first fire,
    /// and the thirteenth is a finding with both writers' allowances in it.
    /// The node fires at the end of the pass, so the pass shows it ran.
    #[test]
    fn a_writer_change_inside_the_pass_counts_beside_the_writer_it_began_inside() {
        let deep = latest_node_with(LatestDrain::Separate, Some(1), 4);
        let resumed = PassRestore::from_sync_heads(BTreeMap::new());
        let mut steps: Vec<RecordedStep> = (0..6u32)
            .map(|s| latest_step(u64::from(s), false, vec![counted(s)]))
            .collect();
        steps.push(latest_step(
            6,
            false,
            vec![annotation(WRITER_B, 106), counted(106)],
        ));
        steps.extend((7..20u32).map(|s| latest_step(u64::from(s), false, vec![counted(100 + s)])));
        steps.push(latest_step(20, true, vec![body_read(120, 1)]));
        let report = verify(&deep, &steps, &[], BELIEVED, &resumed, &PassStops::none());
        assert!(report.stand_downs.is_empty(), "{:?}", report.stand_downs);
        assert_eq!(report.before_first_fire, excused_before_first_fire());
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert_eq!(report.findings[0].step, 12);
        let frames = report.findings[0]
            .unread
            .as_ref()
            .expect("the counted frames");
        assert_eq!(
            (
                frames.counted,
                frames.read,
                frames.in_delivery,
                frames.unlogged
            ),
            (13, 0, 4, 8)
        );
    }

    /// A throttled latest node may defer a step that popped: it is held to the
    /// one-fire bound only.
    #[test]
    fn a_throttled_latest_node_may_skip_a_step_that_popped() {
        let mut nodes = latest_node();
        nodes[0].throttle_ns = Some(5_000_000);
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![],
            reads: vec![read("sink", "inp", ReadOutcomeKind::DrainedBatch, 2, None)],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(
            report
                .findings
                .iter()
                .all(|f| f.decider != Decider::LatestFire),
            "{:?}",
            report.findings
        );
    }

    /// A truncated read log is a deterministic HOLE, so the pop-count rule
    /// declines rather than reporting the floor as a divergence — the
    /// rule ("a verdicting verifier cannot treat a truncation hole as compared
    /// clean") applied to this decider.
    #[test]
    fn a_truncated_read_log_stands_the_pop_count_down_rather_than_diverging() {
        let nodes = vec![node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        )];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("sink", EPOCH), fire("sink", EPOCH)],
            reads: vec![
                read("sink", "inp", ReadOutcomeKind::DrainedBatch, 1, None),
                // The marker says a record that WOULD have followed was
                // dropped at the rim; `popped` is the drop count, not a pop.
                read("sink", "inp", ReadOutcomeKind::Truncated, 1, None),
            ],
        }];
        let report = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert!(
            report.is_clean(),
            "a truncation hole must not read as divergence: {:?}",
            report.findings
        );
        assert_eq!(
            report.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::FifoPop,
                reason: StandDownReason::TruncatedReadLog,
            }]
        );
        // ANTI-TAUTOLOGY: the same fires with the marker replaced by a real
        // pop verify clean, so the stand-down is the marker's doing and not a
        // fixture that could never diverge either way.
        let mut healed = steps.clone();
        healed[0].reads[1].kind = ReadOutcomeKind::DrainedBatch;
        let ok = verify_unrestored(&nodes, &healed, &[], RoleTrust::Declined);
        assert!(ok.is_clean());
        assert!(ok.stand_downs.is_empty());
    }

    // -- Block credit conservation ----------------------------------------

    /// Conservation holds when SOME legal interleave exists — pinned on both
    /// sides of each bound by a hand oracle, then through the engine.
    #[test]
    fn conservation_holds_under_some_legal_interleave() {
        // (published, drained, depth) -> breach?
        let oracle: &[ConservationOracleRow] = &[
            ((10, 10, 4), None),
            ((14, 10, 4), None), // outstanding == depth: the inclusive edge
            (
                (15, 10, 4),
                Some(ConservationBreach::OverRun { outstanding: 5 }),
            ),
            ((10, 11, 4), Some(ConservationBreach::UnderRun)),
            ((0, 0, 0), None),
        ];
        for &((published, drained, depth), expect) in oracle {
            assert_eq!(
                conservation_breach(published, drained, depth),
                expect,
                "conservation_breach({published}, {drained}, {depth})"
            );
        }

        let edges = vec![BlockEdgeObservation {
            topic: "/blk".to_string(),
            consumer_node: "sink".to_string(),
            consumer_input: "inp".to_string(),
            depth: 4,
            published_frames: 6,
        }];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![],
            reads: vec![
                read("sink", "inp", ReadOutcomeKind::DrainedBatch, 3, None),
                read("sink", "inp", ReadOutcomeKind::DrainedBatch, 2, None),
            ],
        }];
        let report = verify_unrestored(&[], &steps, &edges, RoleTrust::Declined);
        assert!(report.conservation.is_empty(), "{:?}", report.conservation);
        assert!(report.is_clean());
    }

    /// **The non-gating arm.** A conservation breach is LOUD — a typed finding
    /// that names the edge and both counts — and it does NOT gate the verdict:
    /// `is_clean()` stays true and `divergence_class()` stays `None`, because
    /// the design states the assert as "loud on violation, never a gate".
    ///
    /// Making conservation a gate (folding it into `is_clean` /
    /// `divergence_class`) fails exactly here.
    #[test]
    fn a_conservation_breach_is_loud_but_never_gates_the_verdict() {
        let edges = vec![BlockEdgeObservation {
            topic: "/blk".to_string(),
            consumer_node: "sink".to_string(),
            consumer_input: "inp".to_string(),
            depth: 2,
            published_frames: 9,
        }];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![],
            reads: vec![read("sink", "inp", ReadOutcomeKind::DrainedBatch, 3, None)],
        }];
        let report = verify_unrestored(&[], &steps, &edges, RoleTrust::Declined);

        // LOUD.
        assert_eq!(
            report.conservation,
            vec![ConservationFinding {
                topic: "/blk".to_string(),
                consumer_node: "sink".to_string(),
                consumer_input: "inp".to_string(),
                depth: 2,
                published: 9,
                drained: 3,
                breach: ConservationBreach::OverRun { outstanding: 6 },
            }]
        );
        assert!(report.conservation[0]
            .to_string()
            .contains("report-only — never a replay verdict"));

        // NEVER A GATE.
        assert!(
            report.is_clean(),
            "conservation must not gate the schedule verdict"
        );
        assert_eq!(report.divergence_class(), None);
        assert!(report.findings.is_empty());
    }

    /// A truncated consumer read log makes `drained` a FLOOR, which can only
    /// manufacture a false under-run — so the edge stands down instead.
    #[test]
    fn a_truncated_consumer_log_stands_conservation_down() {
        let edges = vec![BlockEdgeObservation {
            topic: "/blk".to_string(),
            consumer_node: "sink".to_string(),
            consumer_input: "inp".to_string(),
            depth: 2,
            published_frames: 1,
        }];
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![],
            reads: vec![
                read("sink", "inp", ReadOutcomeKind::DrainedBatch, 5, None),
                read("sink", "inp", ReadOutcomeKind::Truncated, 2, None),
            ],
        }];
        let report = verify_unrestored(&[], &steps, &edges, RoleTrust::Declined);
        assert!(
            report.conservation.is_empty(),
            "a floor must not read as an under-run: {:?}",
            report.conservation
        );
        assert_eq!(
            report.stand_downs,
            vec![StandDown {
                node_id: "sink".to_string(),
                decider: Decider::BlockCredit,
                reason: StandDownReason::TruncatedReadLog,
            }]
        );
        // ANTI-TAUTOLOGY: without the marker the same counts ARE an under-run.
        let mut healed = steps.clone();
        healed[0].reads.pop();
        assert_eq!(
            verify_unrestored(&[], &healed, &edges, RoleTrust::Declined).conservation[0].breach,
            ConservationBreach::UnderRun
        );
    }

    // -- Composition -------------------------------------------------------

    /// A throttled Sync node: the throttle can SUPPRESS an aligned fire, so
    /// the "aligned but did not fire" direction stands down while "fired while
    /// misaligned" stays judged.
    #[test]
    fn a_suppressible_sync_node_keeps_only_the_direction_it_can_judge() {
        let mut n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        );
        n.throttle_ns = Some(500 * MS);

        // Aligned, and the recording does NOT fire — the throttle explains it.
        let quiet = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![],
            reads: vec![
                read("fusion", "a", ReadOutcomeKind::DrainedBatch, 1, Some(EPOCH)),
                read("fusion", "b", ReadOutcomeKind::DrainedBatch, 1, Some(EPOCH)),
            ],
        }];
        let report = verify_unrestored(std::slice::from_ref(&n), &quiet, &[], RoleTrust::Declined);
        assert!(report.is_clean(), "unexpected: {:?}", report.findings);
        assert!(report.stand_downs.contains(&StandDown {
            node_id: "fusion".to_string(),
            decider: Decider::Sync,
            reason: StandDownReason::SuppressibleFire,
        }));

        // MISALIGNED and the recording fires anyway — still caught.
        let loud = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                read("fusion", "a", ReadOutcomeKind::DrainedBatch, 1, Some(EPOCH)),
                read(
                    "fusion",
                    "b",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 400 * MS),
                ),
            ],
        }];
        let bad = verify_unrestored(&[n], &loud, &[], RoleTrust::Declined);
        assert!(!bad.is_clean());
        assert_eq!(bad.findings[0].decider, Decider::Sync);
    }

    /// Determinism: the same inputs give the same report, and node declaration
    /// order fixes the finding order.
    #[test]
    fn the_report_is_a_deterministic_function_of_its_inputs() {
        let nodes = vec![
            node("zeta", period(10 * MS, None)),
            node("alpha", period(10 * MS, None)),
        ];
        let steps = vec![
            step(0, EPOCH, vec![fire("zeta", EPOCH), fire("alpha", EPOCH)]),
            // Both diverge at step 1 (neither deadline reached, both fire).
            step(
                1,
                EPOCH + MS,
                vec![
                    fire("zeta", EPOCH + 10 * MS),
                    fire("alpha", EPOCH + 10 * MS),
                ],
            ),
        ];
        let a = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        let b = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert_eq!(a, b);
        assert_eq!(
            a.findings
                .iter()
                .map(|f| f.node_id.as_str())
                .collect::<Vec<_>>(),
            vec!["zeta", "alpha"],
            "declaration order, not alphabetical"
        );
    }

    // =======================================================================
    // The READ-SITE ROLE branch. Pure oracles, beside the rules
    // they judge (no crafted-bag or e2e arms here).
    // =======================================================================

    /// The ONE site predicate all three consumers share, as a hand table.
    ///
    /// The UNSTAMPED rows are the archived-bag rule verbatim (kind IS the site), and
    /// they are what every archived bag flows through; the STAMPED rows are
    /// the exact split the wire now supplies.
    #[test]
    fn the_drain_site_predicate_answers_its_hand_table() {
        let table = [
            // (kind, role, roles_stamped, expected)
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Unstamped,
                false,
                true,
            ),
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Drain,
                true,
                true,
            ),
            // THE row the role bit exists for: a BODY batch (an accumulate-all
            // `try_receive` in a node's own tick) is NOT the drain.
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Body,
                true,
                false,
            ),
            // A stamped bag whose record carries an UNWRITTEN `0` decodes to
            // `Unstamped` and takes the pre-roles arm rather than guessing.
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Unstamped,
                true,
                true,
            ),
            // The format-5 peek/head mark: a PEEK popped the queue on the scheduler's
            // behalf, so it IS a drain-site read here — its `popped` is the only
            // place that pop is accounted, and refusing it loses a frame from
            // the FIFO sum and from `block` credit. What excludes it from the
            // sync fold is `is_sync_head_record`, a different question.
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Peek,
                true,
                true,
            ),
            // A role on an ARCHIVED bag is never believed, whatever the bits
            // happen to say — the gate is the FORMAT.
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Body,
                false,
                true,
            ),
            // Every other kind is a body read under both arms.
            (ReadOutcomeKind::Served, ReadSiteRole::Drain, true, false),
            (ReadOutcomeKind::Held, ReadSiteRole::Drain, true, false),
            (ReadOutcomeKind::Truncated, ReadSiteRole::Drain, true, false),
        ];
        for (kind, role, stamped, expected) in table {
            let r = read_with_role("n", "i", kind, 1, Some(EPOCH), role);
            assert_eq!(
                is_drain_site_read(&r, RoleTrust::from_stamped(stamped, false)),
                expected,
                "is_drain_site_read({kind:?}, {role:?}, roles_stamped={stamped})"
            );
        }
    }

    /// The impossible shape predicate's FORMAT row: a `Drain` role on a
    /// `NoFrame` is the empty drain's own record from trace format 7 on and a
    /// shape no recorder wrote below it; `Served` and `Held` under `Drain` are
    /// convicted on every believed bag; `Peek` on a `NoFrame` is convicted on
    /// both; nothing is convicted on a declined one. The conversion from the
    /// two bag terms is pinned beside it.
    #[test]
    fn the_impossible_shape_predicate_branches_on_the_consult_format() {
        let believed_pre7 = RoleTrust::Believed {
            consults_recorded: false,
        };
        let believed_v7 = RoleTrust::Believed {
            consults_recorded: true,
        };
        let table = [
            // (kind, role, trust, unproducible)
            (
                ReadOutcomeKind::NoFrame,
                ReadSiteRole::Drain,
                believed_pre7,
                true,
            ),
            (
                ReadOutcomeKind::NoFrame,
                ReadSiteRole::Drain,
                believed_v7,
                false,
            ),
            (
                ReadOutcomeKind::NoFrame,
                ReadSiteRole::Drain,
                RoleTrust::Declined,
                false,
            ),
            (
                ReadOutcomeKind::Served,
                ReadSiteRole::Drain,
                believed_pre7,
                true,
            ),
            (
                ReadOutcomeKind::Served,
                ReadSiteRole::Drain,
                believed_v7,
                true,
            ),
            (
                ReadOutcomeKind::Held,
                ReadSiteRole::Drain,
                believed_v7,
                true,
            ),
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Drain,
                believed_v7,
                false,
            ),
            (
                ReadOutcomeKind::Decimated,
                ReadSiteRole::Drain,
                believed_v7,
                false,
            ),
            (
                ReadOutcomeKind::NoFrame,
                ReadSiteRole::Body,
                believed_v7,
                false,
            ),
            (
                ReadOutcomeKind::NoFrame,
                ReadSiteRole::Peek,
                believed_pre7,
                true,
            ),
            (
                ReadOutcomeKind::NoFrame,
                ReadSiteRole::Peek,
                believed_v7,
                true,
            ),
            (
                ReadOutcomeKind::DrainedBatch,
                ReadSiteRole::Peek,
                believed_v7,
                false,
            ),
            (
                ReadOutcomeKind::NoFrame,
                ReadSiteRole::Unstamped,
                believed_v7,
                false,
            ),
        ];
        for (kind, role, trust, want) in table {
            let r = read_with_role("n", "i", kind, 0, None, role);
            assert_eq!(
                unproducible_read_shape(&r, trust),
                want,
                "unproducible_read_shape({kind:?}, {role:?}, {trust:?})"
            );
        }
        // The accessors the predicate reads, and the conversion that feeds them.
        assert!(believed_pre7.believed() && !believed_pre7.consults_recorded());
        assert!(believed_v7.believed() && believed_v7.consults_recorded());
        assert!(!RoleTrust::Declined.believed() && !RoleTrust::Declined.consults_recorded());
        assert_eq!(RoleTrust::from_stamped(true, true), believed_v7);
        assert_eq!(RoleTrust::from_stamped(true, false), believed_pre7);
        assert_eq!(RoleTrust::from_stamped(false, false), RoleTrust::Declined);
    }

    /// The detector's THREE verdicts, as a hand table over the two shapes that
    /// discriminate them. The CORRUPT arm must not rest on the
    /// false premise that the sync drain runs once per step.
    ///
    /// * **AMBIGUITY** is a fold carrying more than one drain-site record of
    ///   which at least ONE is KIND-INFERRED. That covers every archived bag,
    ///   and on a stamped bag exactly the records whose role decoded to
    ///   [`ReadSiteRole::Unstamped`] (an unwritten `0`, or the RESERVED `3`).
    /// * **CORRUPTION** is a BELIEVED `Drain` role on a BODY-ONLY kind — a
    ///   `(kind, role)` pair the mint-site table says cannot be written.
    /// * **ATTRIBUTABLE** is everything else, and the headline row is the one
    ///   this table exists for: N drain-role `DrainedBatch` records for one
    ///   `(node, input)` in one step is PER-SET SYNC WORKING (a `FillBoundary`
    ///   drain plus the matcher's `sync_peek_next_stamp` / `sync_discard_head`
    ///   pops), and a once-per-step premise would call it "corrupt — re-record the
    ///   bag".
    ///
    /// The CORRUPT rows drive EVERY body-only kind and EVERY legitimate
    /// pairing, because a table that only drove `Served` would pass an
    /// implementation that hardcoded it.
    #[test]
    fn the_read_site_verdict_separates_ambiguity_from_corruption() {
        let inputs = inputs(&["cam"]);
        let rec = |kind: ReadOutcomeKind, role: ReadSiteRole| {
            read_with_role("fusion", "cam", kind, 1, Some(EPOCH), role)
        };
        let batch = |role: ReadSiteRole| rec(ReadOutcomeKind::DrainedBatch, role);
        let step_of = |step: u64, reads: Vec<RecordedRead>| RecordedStep {
            step,
            clock_ns: EPOCH,
            fires: Vec::new(),
            reads,
        };
        let verdict = |steps: &[RecordedStep], trust| {
            sync_read_sites_verdict("fusion", steps, &inputs, trust)
        };
        let two_batches =
            |a: ReadSiteRole, b: ReadSiteRole| vec![step_of(0, vec![batch(a), batch(b)])];

        // ── AMBIGUITY: the answer on an archived bag.
        let steps = two_batches(ReadSiteRole::Unstamped, ReadSiteRole::Unstamped);
        assert_eq!(
            verdict(&steps, RoleTrust::Declined),
            ReadSiteVerdict::Ambiguous
        );
        assert_eq!(
            verdict(&steps, RoleTrust::Declined).stand_down(),
            Some(StandDownReason::AmbiguousReadSite)
        );
        // …and on a STAMPED bag whose colliding records carry an UNWRITTEN `0`
        // (a hand-edited or foreign-written bag — no mint site can elect it):
        // they are drain-site reads BY KIND, the collision is real, and nothing
        // on the wire named a site.
        assert_eq!(
            verdict(
                &steps,
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            ReadSiteVerdict::Ambiguous,
            "a stamped bag whose colliding records carry an unnamed role must \
             report the collision it really has — never nothing"
        );
        // MIXED: one believed `Drain` beside one inferred record is still a
        // collision — the inferred one is in the fold and could be anything.
        assert_eq!(
            verdict(
                &two_batches(ReadSiteRole::Drain, ReadSiteRole::Unstamped),
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            ReadSiteVerdict::Ambiguous,
            "MIXED sets take the weaker reading"
        );

        // ── THE HEADLINE ROW: N drain-role batches in one step
        //    is PER-SET SYNC, not corruption. Driven at 2 and at 5, because the
        //    matcher's descent legitimately mints a whole run of them.
        assert_eq!(
            verdict(
                &two_batches(ReadSiteRole::Drain, ReadSiteRole::Drain),
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            ReadSiteVerdict::Attributable,
            "ONE healthy per-set Sync align() mints a FillBoundary drain PLUS a \
             peek pop PLUS discard-head pops, every one of them a drain-role \
             DrainedBatch on the same (node, input) in the same step"
        );
        let five_drains = vec![step_of(
            0,
            (0..5).map(|_| batch(ReadSiteRole::Drain)).collect(),
        )];
        assert_eq!(
            verdict(
                &five_drains,
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            ReadSiteVerdict::Attributable,
            "a deeper descent is more of the same, not more corrupt"
        );

        // ── ATTRIBUTABLE: drain + body — THE residual the roles close. The
        //    identical record stream stands the node down on an archived bag.
        let steps = two_batches(ReadSiteRole::Drain, ReadSiteRole::Body);
        assert_eq!(
            verdict(
                &steps,
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            ReadSiteVerdict::Attributable
        );
        assert_eq!(
            verdict(
                &steps,
                RoleTrust::Believed {
                    consults_recorded: false
                }
            )
            .stand_down(),
            None
        );
        assert_eq!(
            verdict(&steps, RoleTrust::Declined),
            ReadSiteVerdict::Ambiguous,
            "the SAME stream on an archived bag still stands down"
        );

        // ── CORRUPTION: a believed `Drain` on a kind only the BODY mints.
        for kind in [
            ReadOutcomeKind::Served,
            ReadOutcomeKind::Held,
            ReadOutcomeKind::NoFrame,
        ] {
            let steps = vec![step_of(0, vec![rec(kind, ReadSiteRole::Drain)])];
            assert_eq!(
                verdict(
                    &steps,
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                ),
                ReadSiteVerdict::Corrupt,
                "{kind:?} is staged ONLY by the node body's own read paths, so a \
                 believed Drain role on it names a site that cannot have written it"
            );
            assert_eq!(
                verdict(
                    &steps,
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                )
                .stand_down(),
                Some(StandDownReason::ImpossibleReadShape)
            );
            // The SAME record on a bag whose bits are declined proves nothing:
            // a corruption claim must rest on bits that were believed.
            assert_eq!(
                verdict(&steps, RoleTrust::Declined),
                ReadSiteVerdict::Attributable,
                "{kind:?}: the bits were DECLINED, so they cannot convict"
            );
            // And a BODY role on the same kind is what a recorder really writes.
            assert_eq!(
                verdict(
                    &[step_of(0, vec![rec(kind, ReadSiteRole::Body)])],
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                ),
                ReadSiteVerdict::Attributable,
                "{kind:?} at the BODY site is the ordinary shape"
            );
        }
        // The kinds BOTH sites mint, and the two whose role is not a call-site
        // role at all, are never convictable — an over-eager predicate that
        // judged every `Drain` role would fail here.
        for kind in [
            ReadOutcomeKind::DrainedBatch,
            ReadOutcomeKind::Decimated,
            ReadOutcomeKind::Truncated,
            ReadOutcomeKind::Producer,
        ] {
            assert_eq!(
                verdict(
                    &[step_of(0, vec![rec(kind, ReadSiteRole::Drain)])],
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                ),
                ReadSiteVerdict::Attributable,
                "{kind:?} carries a legitimate Drain role"
            );
        }

        // ── With the format-5 role definition: `Peek` has exactly ONE mint —
        //    `sync_peek_next_stamp`'s `Sample` arm, which stages
        //    `DrainedBatch`, plus the `Producer` token paired with that same
        //    read on an annotated edge. Every OTHER kind under it is a
        //    `(kind, role)` pair no recorder can write.
        for kind in [ReadOutcomeKind::DrainedBatch, ReadOutcomeKind::Producer] {
            assert_eq!(
                verdict(
                    &[step_of(0, vec![rec(kind, ReadSiteRole::Peek)])],
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                ),
                ReadSiteVerdict::Attributable,
                "{kind:?} at the PEEK site is what the matcher really writes"
            );
        }
        for kind in [
            ReadOutcomeKind::Served,
            ReadOutcomeKind::Held,
            ReadOutcomeKind::NoFrame,
            // The peek's OWN decimated arm keeps `Drain` (a decimated pop parks
            // nothing), so this pairing is unproducible too — the arm that
            // makes the decision in `sync_peek_next_stamp` checkable offline.
            ReadOutcomeKind::Decimated,
            // A marker carries a STAGE role, and `From<ReadStageRole>` is total
            // over two variants, neither of which is `Peek`.
            ReadOutcomeKind::Truncated,
        ] {
            let steps = vec![step_of(0, vec![rec(kind, ReadSiteRole::Peek)])];
            assert_eq!(
                verdict(
                    &steps,
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                ),
                ReadSiteVerdict::Corrupt,
                "{kind:?} under a believed PEEK role names a site that cannot \
                 have written it"
            );
            assert_eq!(
                verdict(&steps, RoleTrust::Declined),
                ReadSiteVerdict::Attributable,
                "{kind:?}: the bits were DECLINED, so they cannot convict"
            );
        }

        // ── WHOLE-RUN PRECEDENCE: a proven corruption in a LATER step outranks
        //    an earlier ambiguity — `Corrupt` is evidence about the recording,
        //    and meeting it second does not make it less true.
        let steps = vec![
            step_of(
                0,
                vec![
                    batch(ReadSiteRole::Unstamped),
                    batch(ReadSiteRole::Unstamped),
                ],
            ),
            step_of(1, vec![rec(ReadOutcomeKind::Served, ReadSiteRole::Drain)]),
        ];
        assert_eq!(
            verdict(
                &steps,
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            ReadSiteVerdict::Corrupt,
            "an early ambiguity must not mask a later PROVEN impossible shape"
        );

        // Both stand-down reasons render their own words (an operator reading
        // one must not be told the other's cause), and each carries its own
        // stable machine token.
        assert!(StandDownReason::ImpossibleReadShape
            .label()
            .contains("corrupt recording"));
        assert_ne!(
            StandDownReason::ImpossibleReadShape.label(),
            StandDownReason::AmbiguousReadSite.label()
        );
        assert_eq!(
            StandDownReason::ImpossibleReadShape.code(),
            "impossible_read_shape"
        );
        assert_eq!(
            StandDownReason::AmbiguousReadSite.code(),
            "ambiguous_read_site"
        );
    }

    /// Every [`StandDownReason`] carries a DISTINCT, stable machine token, and
    /// the token is not the label.
    ///
    /// The tokens are what a CI job greps; the labels are prose that may be
    /// reworded. Two reasons sharing a token would silently merge two
    /// conditions in whatever dashboard reads them, which is the class this
    /// repo has already paid for once (`total_failures=` vs four spellings).
    #[test]
    fn every_stand_down_reason_has_its_own_machine_token() {
        let all = EVERY_STAND_DOWN_REASON;
        let codes: std::collections::BTreeSet<&str> = all.iter().map(|r| r.code()).collect();
        assert_eq!(codes.len(), all.len(), "every reason's token is distinct");
        for r in &all {
            assert!(
                !r.code().is_empty() && r.code() != r.label(),
                "{r:?}: the token is a grep key, never the rewordable sentence"
            );
            assert!(
                r.code().chars().all(|c| c.is_ascii_lowercase() || c == '_'),
                "{r:?}: tokens are snake_case ASCII, matching `replay_inject`'s"
            );
        }
    }

    /// The unproducible `(kind, role)` pair is
    /// judged on a DATA node's FIFO stream too, not only where the Sync verdict
    /// happens to ask.
    ///
    /// It exists because deleting `verify_fifo`'s check killed NOTHING —
    /// measured, the whole suite stayed green — which is the shape a rule
    /// written at one of two call sites always has. A pop count derived from a
    /// stream carrying a record the recorder cannot have written is arithmetic
    /// over fiction, and it lands under [`Decider::FifoPop`] rather than
    /// `Sync`, so a reader can tell WHICH rule declined.
    ///
    /// Three claims, because the first alone is satisfied by a `verify_fifo`
    /// that stands every node down: the corrupt stream STANDS DOWN and produces
    /// NO finding (the whole point — an arithmetic verdict on it would be
    /// worse than none), an ARCHIVED reading of the identical stream does NOT
    /// (the bits were declined), and a HEALTHY stream is judged normally.
    #[test]
    fn a_data_nodes_unproducible_read_stands_the_fifo_rule_down() {
        let n = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        let corrupt_stream = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("sink", EPOCH)],
            reads: vec![
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ),
                // `Served` is staged ONLY by the node body's own read paths.
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::Served,
                    0,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ),
            ],
        }];

        let believed = verify_unrestored(
            std::slice::from_ref(&n),
            &corrupt_stream,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(
            believed
                .stand_downs
                .iter()
                .map(|s| (s.decider, s.reason.clone()))
                .collect::<Vec<_>>(),
            vec![(Decider::ReadLog, StandDownReason::ImpossibleReadShape)],
            "the RECORDING is judged before any rule is, and exactly once"
        );
        assert!(
            believed.findings.is_empty(),
            "…and produces no arithmetic verdict over records no recorder wrote: {:?}",
            believed.findings
        );

        // ARCHIVED: the same bits, declined. The FIFO rule judges normally (one
        // drain pop, one fire), so the stand-down above really is about the
        // BELIEVED role rather than about the record's shape.
        let archived = verify_unrestored(
            std::slice::from_ref(&n),
            &corrupt_stream,
            &[],
            RoleTrust::Declined,
        );
        assert!(
            archived.stand_downs.is_empty() && archived.findings.is_empty(),
            "an archived bag cannot convict on bits it may not read: {:?} / {:?}",
            archived.stand_downs,
            archived.findings
        );

        // HEALTHY: the same node, a producible stream. Without this the
        // stand-down above is satisfied by a rule that declines on everything.
        let healthy = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("sink", EPOCH)],
            reads: vec![
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ),
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::Served,
                    0,
                    Some(EPOCH),
                    ReadSiteRole::Body,
                ),
            ],
        }];
        let ok = verify_unrestored(
            std::slice::from_ref(&n),
            &healthy,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            ok.stand_downs.is_empty() && ok.is_clean(),
            "a body-role `Served` beside a drain-role batch is the ORDINARY \
             shape: {:?} / {:?}",
            ok.stand_downs,
            ok.findings
        );
    }

    /// A finding derived under ROLE
    /// STEERING on a BODY-HEAVY stream carries the split it was derived from.
    ///
    /// The FIFO shape, because it is the sharpest: role steering excludes the
    /// body batches from the pop count, so the node's `expected 1 pop` against
    /// `recorded 3 fires` is arithmetic the EXCLUSION produced. The finding
    /// stands (it is what the numbers say); the census is what lets a reader
    /// see why it might be describing the exclusion rather than a divergence.
    ///
    /// THREE claims, and the last two are what stop it being a rubber stamp: an
    /// ARCHIVED bag emits none (nothing was excluded), and a DRAIN-HEAVY stream
    /// emits none either (the exclusion cannot explain the finding).
    #[test]
    fn a_finding_on_a_body_heavy_stream_carries_its_read_site_census() {
        let n = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        let batch = |role: ReadSiteRole| {
            read_with_role(
                "sink",
                "inp",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH),
                role,
            )
        };
        // One drain pop, THREE body batches, and three recorded fires: under
        // role steering the pop count is 1 and the fire count is 3.
        let body_heavy = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![
                fire("sink", EPOCH),
                fire("sink", EPOCH),
                fire("sink", EPOCH),
            ],
            reads: vec![
                batch(ReadSiteRole::Drain),
                batch(ReadSiteRole::Body),
                batch(ReadSiteRole::Body),
                batch(ReadSiteRole::Body),
            ],
        }];

        let believed = verify_unrestored(
            std::slice::from_ref(&n),
            &body_heavy,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(
            believed.findings.len(),
            1,
            "the exclusion really does produce a finding: {:?}",
            believed.findings
        );
        assert_eq!(
            believed.read_site_census,
            vec![ReadSiteCensus {
                node_id: "sink".to_string(),
                decider: Decider::FifoPop,
                inputs: vec![InputReadSites {
                    input: "inp".to_string(),
                    drain_records: 1,
                    body_records: 3,
                    drain_popped: 1,
                    body_popped: 3,
                }],
            }],
            "the finding carries the split it was derived from"
        );
        assert!(
            !believed.is_clean(),
            "the census is EVIDENCE, never a rescue — the finding stands"
        );
        let rendered = believed.read_site_census[0].to_string();
        assert!(
            rendered.contains("inp=records 1/3, pops 1/3") && rendered.contains("report-only"),
            "the note names the split and says it is not a verdict: {rendered}"
        );

        // ARCHIVED: nothing was excluded, so there is no split to report. (The
        // node stands down on the kind-inferred collision instead, which is the
        // pre-roles answer and is why `findings` is empty here.)
        let archived = verify_unrestored(
            std::slice::from_ref(&n),
            &body_heavy,
            &[],
            RoleTrust::Declined,
        );
        assert!(
            archived.read_site_census.is_empty(),
            "an archived bag has no drain/body split: {:?}",
            archived.read_site_census
        );

        // DRAIN-HEAVY: the same finding shape, but the exclusion cannot explain
        // it, so no census. Without this the census would be a rubber stamp on
        // every finding a stamped bag produces.
        let drain_heavy = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("sink", EPOCH), fire("sink", EPOCH)],
            reads: vec![batch(ReadSiteRole::Drain), batch(ReadSiteRole::Body)],
        }];
        let d = verify_unrestored(
            &[n],
            &drain_heavy,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(d.findings.len(), 1, "still a finding: {:?}", d.findings);
        assert!(
            d.read_site_census.is_empty(),
            "a drain-heavy stream's finding is not explained by the exclusion: {:?}",
            d.read_site_census
        );
    }

    /// The stamp fold, one flag apart: a BODY `DrainedBatch` carrying a stamp
    /// that would push a genuinely aligned pair outside its window is EXCLUDED
    /// on a stamped bag, and folded in (reporting a divergence on a trace that
    /// is fine) on an unstamped one.
    ///
    /// This is the hazard `verify_sync` documents at length —
    /// "a frame landing between the drain and the tick gives the body read a
    /// NEWER stamp … reporting a divergence on a trace that is fine" — with
    /// the role now able to say so.
    #[test]
    fn a_body_batch_does_not_move_the_sync_stamp_map_on_a_stamped_bag() {
        let nodes = vec![node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        )];
        // cam and lidar are aligned at the DRAIN (10 ms apart). A body read on
        // `cam` carries a stamp 400 ms later — inside the same step, because
        // the body reads its own subscriber with its own cursor.
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                read_with_role(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ),
                read_with_role(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 10 * MS),
                    ReadSiteRole::Drain,
                ),
                read_with_role(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 400 * MS),
                    ReadSiteRole::Body,
                ),
            ],
        }];

        let stamped = verify_unrestored(
            &nodes,
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            stamped.is_clean(),
            "the DRAIN stamps are 10 ms apart — aligned: {:?}",
            stamped.findings
        );
        assert!(
            stamped.stand_downs.is_empty(),
            "a drain+body stream is attributable on a stamped bag: {:?}",
            stamped.stand_downs
        );

        // The SAME stream read as an archived bag: two `DrainedBatch` records
        // for one `(node, input)` in one step is the ambiguity signature, so
        // the node stands down rather than being judged on a stamp map that
        // may not be the scheduler's.
        let archived = verify_unrestored(&nodes, &steps, &[], RoleTrust::Declined);
        assert_eq!(
            archived
                .stand_downs
                .iter()
                .map(|s| s.reason.clone())
                .collect::<Vec<_>>(),
            vec![StandDownReason::AmbiguousReadSite]
        );
    }

    /// FIFO and conservation count the DRAIN's pops, and on a stamped bag a
    /// body batch's pops are excluded exactly. One flag apart, one hand
    /// oracle each.
    #[test]
    fn a_body_batch_is_not_counted_as_a_pop_or_as_returned_credit() {
        // ── FIFO: one drain pop, one fire. A body batch on the same input
        //    would make the expected pop count 2 and the fire count 1.
        let n = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("sink", EPOCH)],
            reads: vec![
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ),
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Body,
                ),
            ],
        }];
        assert!(
            verify_unrestored(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )
            .is_clean(),
            "one DRAIN pop, one fire"
        );
        let archived =
            verify_unrestored(std::slice::from_ref(&n), &steps, &[], RoleTrust::Declined);
        assert!(
            !archived.is_clean(),
            "counting BOTH batches expects 2 pops against 1 fire"
        );

        // ── Conservation does NOT share that rule, and the difference is the
        //    subject of `a_block_edge_whose_pops_span_two_sites_declines`
        //    below: a body pop on a `block` input really did decrement the
        //    credit mirror, so the pops are not excluded — they are either
        //    summed or declined, depending on whether the stream evidences one
        //    subscriber port or two. Here it is two, so the edge declines.
        let edges = vec![BlockEdgeObservation {
            topic: "/t".to_string(),
            consumer_node: "sink".to_string(),
            consumer_input: "inp".to_string(),
            depth: 1,
            published_frames: 3,
        }];
        let stamped = verify_unrestored(
            &[],
            &steps,
            &edges,
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            stamped.conservation.is_empty(),
            "a two-site stream yields no credit number at all: {:?}",
            stamped.conservation
        );
        assert_eq!(
            stamped
                .stand_downs
                .iter()
                .map(|s| (s.decider, s.reason.clone()))
                .collect::<Vec<_>>(),
            vec![(Decider::BlockCredit, StandDownReason::UnattributableCredit)],
            "…it declines, and names the reason"
        );
        // ARCHIVED: the pre-roles rule verbatim — `DrainedBatch` popped, both records,
        // so 2 drained against 3 published is 1 outstanding at depth 1: clean.
        let archived = verify_unrestored(&[], &steps, &edges, RoleTrust::Declined);
        assert!(
            archived.conservation.is_empty() && archived.stand_downs.is_empty(),
            "the pre-roles arm counts both batches and finds nothing: {:?} {:?}",
            archived.conservation,
            archived.stand_downs
        );
    }

    // -- The corrupt-shape sweep -------------------------------

    /// [`unproducible_read_shape`] is a claim about the RECORDING, so it
    /// is asked for every node and every input — not only where a read-driven
    /// rule happens to look.
    ///
    /// The three arms are the three holes the per-rule asks left, each verified
    /// against the shipping code rather than imagined: a `Period` node runs no
    /// read loop at all; a block-gated `Data` node returns from `verify_fifo`
    /// BEFORE its read loop; and both read loops filter on
    /// `trigger_inputs.contains`, so a NON-trigger input's records would never be
    /// examined by anything. A corrupt record on any of them would be silent.
    #[test]
    fn a_corrupt_read_shape_stands_a_node_down_whatever_rule_would_have_judged_it() {
        // `Served` under `Drain`: minted by no site in `transport::subscriber`.
        let corrupt = |input: &str| {
            read_with_role(
                "n",
                input,
                ReadOutcomeKind::Served,
                0,
                Some(EPOCH),
                ReadSiteRole::Drain,
            )
        };
        let declined = |report: &RederivationReport| {
            report
                .stand_downs
                .iter()
                .filter(|s| s.reason == StandDownReason::ImpossibleReadShape)
                .map(|s| s.decider)
                .collect::<Vec<_>>()
        };

        // (a) a Period node — no read-driven rule to decline.
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("n", EPOCH)],
            reads: vec![corrupt("inp")],
        }];
        let n = node("n", period(10 * MS, None));
        assert_eq!(
            declined(&verify_unrestored(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )),
            vec![Decider::ReadLog],
            "a Period node's corrupt read is reported"
        );

        // (b) a block-gated Data node — `verify_fifo` returns before its loop.
        let n = node(
            "n",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        assert_eq!(
            declined(&verify_unrestored(
                &held_across_ranks(vec![n.clone()], "n"),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )),
            vec![Decider::ReadLog],
            "a block-gated Data node's corrupt read is reported"
        );

        // (c) a NON-trigger input — outside every rule's `trigger_inputs` fold.
        let non_trigger = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("n", EPOCH)],
            reads: vec![corrupt("context")],
        }];
        assert_eq!(
            declined(&verify_unrestored(
                std::slice::from_ref(&n),
                &non_trigger,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )),
            vec![Decider::ReadLog],
            "a corrupt read on a NON-trigger input is reported"
        );

        // ANTI-TAUTOLOGY, both directions: the identical stream on an ARCHIVED
        // bag makes no corruption claim (the bits were not believed), and a
        // HEALTHY believed stream makes none either.
        assert!(
            declined(&verify_unrestored(
                std::slice::from_ref(&n),
                &non_trigger,
                &[],
                RoleTrust::Declined,
            ))
            .is_empty(),
            "an archived bag's identical bits are not a corruption claim"
        );
        let healthy = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("n", EPOCH)],
            reads: vec![read_with_role(
                "n",
                "inp",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH),
                ReadSiteRole::Drain,
            )],
        }];
        assert!(
            declined(&verify_unrestored(
                std::slice::from_ref(&n),
                &healthy,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            ))
            .is_empty(),
            "a healthy believed stream is not corrupt"
        );
    }

    // -- Block credit attribution ------------------------------

    /// The conservation rule mirrors the runtime's DECREMENT SITES, and the
    /// oracle walks every shape a recorder can produce for a `block` edge.
    ///
    /// Each row is `(reads, expected)`, hand-derived from
    /// `transport::subscriber`'s mint-site table and the probe wiring at
    /// `graph/runtime.rs:5168` — never from this module's own arithmetic. The
    /// edge is depth 1 with 3 frames published, so `drained` decides between a
    /// clean edge (>= 2) and an over-run (< 2).
    #[test]
    fn block_credit_is_summed_per_port_or_declined() {
        let edges = vec![BlockEdgeObservation {
            topic: "/t".to_string(),
            consumer_node: "sink".to_string(),
            consumer_input: "inp".to_string(),
            depth: 1,
            published_frames: 3,
        }];
        let r = |kind: ReadOutcomeKind, popped: u32, role: ReadSiteRole| {
            read_with_role("sink", "inp", kind, popped, Some(EPOCH), role)
        };
        // A NON-TRIGGER `block` input: excluded from the step-boundary snapshot
        // (`graph/runtime.rs:11440`) and served live by the body off the ONE
        // probed subscriber, with no trigger-drain sub in existence. Basis
        // `AllPops`, decided by the graph rather than assumed.
        let consumer = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["trig"]),
                drain: FifoDrain::Unified,
            },
        );
        let run = |reads: Vec<RecordedRead>, trust: RoleTrust| {
            let steps = vec![RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: Vec::new(),
                reads,
            }];
            let report = verify_unrestored(std::slice::from_ref(&consumer), &steps, &edges, trust);
            (
                report.conservation.iter().map(|c| c.drained).next(),
                report.conservation.iter().map(|c| c.breach).next(),
                report
                    .stand_downs
                    .iter()
                    // Scoped to the CREDIT decider: with a real node
                    // declaration in play the whole-node corrupt-shape sweep
                    // fires too (`Decider::ReadLog`), and this matrix is about
                    // what the credit rule concluded.
                    .filter(|s| s.decider == Decider::BlockCredit)
                    .map(|s| s.reason.clone())
                    .collect::<Vec<_>>(),
            )
        };

        use ReadOutcomeKind as K;
        use ReadSiteRole as R;

        // UNIFIED per-set Sync: the boundary drain runs on the BODY (probed)
        // subscriber, so its Drain-role pops ARE the mirror's decrements.
        assert_eq!(
            run(
                vec![r(K::DrainedBatch, 2, R::Drain)],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![]),
            "2 of 3 drained at depth 1 is clean"
        );

        // NON-TRIGGER `block` input: excluded from the step-boundary snapshot,
        // so the body reads it live and records `Served` — never a
        // `DrainedBatch`. The pre-roles rule reads `drained == 0` here and
        // reports an over-run on a healthy edge; this is THE headline case.
        assert_eq!(
            run(
                vec![r(K::Served, 2, R::Body)],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![]),
            "a Served-only edge's pops are real credit"
        );
        assert_eq!(
            run(vec![r(K::Served, 2, R::Body)], RoleTrust::Declined).1,
            Some(ConservationBreach::OverRun { outstanding: 3 }),
            "…and the ARCHIVED arm still reads 0 drained, byte-unchanged"
        );

        // An accumulate-all `try_receive` in a node body pops the probed port
        // under `Body`, and a junk-skipped drain records `NoFrame` carrying a
        // real pop count. Both are credit.
        assert_eq!(
            run(
                vec![r(K::DrainedBatch, 1, R::Body), r(K::NoFrame, 1, R::Body)],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![]),
            "a body batch and a junk-skipping NoFrame both returned credit"
        );

        // A REAL over-run still reports, with the exact drained count.
        assert_eq!(
            run(
                vec![r(K::Served, 1, R::Body)],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (
                Some(1),
                Some(ConservationBreach::OverRun { outstanding: 2 }),
                vec![]
            ),
            "1 of 3 drained at depth 1 over-runs"
        );

        // BOTH sites popped on a NON-TRIGGER input: there is no trigger-drain
        // subscriber for such an input at all, so both are pops of the one
        // probed port and the sum is exact. (The Sync fork, where the same
        // shape IS undecidable, is pinned in
        // `block_credit_basis_follows_the_consumers_declared_trigger`.)
        assert_eq!(
            run(
                vec![r(K::DrainedBatch, 2, R::Drain), r(K::Served, 1, R::Body)],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![]),
            "one probed port, so every pop is credit"
        );

        // A pop the wire attributes to NO site (an unwritten 0 / the RESERVED
        // 3) cannot be placed on a port either.
        assert_eq!(
            run(
                vec![r(K::DrainedBatch, 2, R::Unstamped)],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![StandDownReason::UnattributableCredit]),
        );
        // …but an unstamped record that popped NOTHING enters no sum, so it
        // must not stand a healthy edge down.
        assert_eq!(
            run(
                vec![
                    r(K::DrainedBatch, 2, R::Drain),
                    r(K::NoFrame, 0, R::Unstamped)
                ],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![]),
            "a zero-pop unstamped record is not evidence of a second port"
        );

        // A `Producer` annotation's `popped` slot is part of the 64-bit token,
        // so it is not a pop. Counting it here would read 2 + a token fragment.
        assert_eq!(
            run(
                vec![
                    r(K::DrainedBatch, 2, R::Drain),
                    r(K::Producer, 4_000_000, R::Drain)
                ],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![]),
            "a producer annotation is not a pop"
        );

        // PRECEDENCE: corrupt outranks truncated outranks unattributable.
        assert_eq!(
            run(
                vec![
                    r(K::Served, 0, R::Drain),
                    r(K::Truncated, 9, R::Drain),
                    r(K::DrainedBatch, 1, R::Drain),
                    r(K::Served, 1, R::Body),
                ],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![StandDownReason::ImpossibleReadShape]),
        );
        assert_eq!(
            run(
                vec![
                    r(K::Truncated, 9, R::Drain),
                    r(K::DrainedBatch, 1, R::Drain),
                    r(K::Served, 1, R::Body),
                ],
                RoleTrust::Believed {
                    consults_recorded: false
                }
            ),
            (None, None, vec![StandDownReason::TruncatedReadLog]),
        );
    }

    /// Which records count as returned credit
    /// is decided by the CONSUMER'S DECLARED TRIGGER, not by the wire.
    ///
    /// A credit rule that declines every stream carrying pops
    /// under both roles is useless: by `NodeInfo::unifies_data_trigger`
    /// (`graph/node.rs:777-788`, which unifies a data trigger only when its
    /// backpressure is `DropOldest`) a `block` DATA trigger is ALWAYS Separate,
    /// so that shape is EVERY cross-rank block data-trigger edge there is. Such
    /// a verifier declines the case it exists for.
    ///
    /// Each arm is a hand oracle over a depth-1 edge carrying 6 published
    /// frames, so `drained` alone decides between clean, an over-run and an
    /// under-run — and the three bases give three different answers to the same
    /// record stream, which is what makes the basis load-bearing rather than
    /// decorative.
    #[test]
    fn block_credit_basis_follows_the_consumers_declared_trigger() {
        let edges = vec![BlockEdgeObservation {
            topic: "/t".to_string(),
            consumer_node: "sink".to_string(),
            consumer_input: "inp".to_string(),
            depth: 1,
            published_frames: 6,
        }];
        let r = |kind: ReadOutcomeKind, popped: u32, role: ReadSiteRole| {
            read_with_role("sink", "inp", kind, popped, Some(EPOCH), role)
        };
        let run = |decls: &[NodeDecl], reads: Vec<RecordedRead>| {
            let steps = vec![RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: Vec::new(),
                reads,
            }];
            let report = verify_unrestored(
                decls,
                &steps,
                &edges,
                RoleTrust::Believed {
                    consults_recorded: false,
                },
            );
            (
                report.conservation.iter().map(|c| c.drained).next(),
                report.conservation.iter().map(|c| c.breach).next(),
                report
                    .stand_downs
                    .iter()
                    .filter(|s| s.decider == Decider::BlockCredit)
                    .map(|s| s.reason.clone())
                    .collect::<Vec<_>>(),
            )
        };
        use ReadOutcomeKind as K;
        use ReadSiteRole as R;

        // ── (a) DATA trigger + block ⇒ SEPARATE by construction.
        //
        // The counts are deliberately UNEQUAL — the trigger-drain sub popped 6
        // while the body consumed 4 (a throttled body) — because equal counts
        // cannot tell the three bases apart. Only the BODY pops decremented the
        // mirror, so 6 published − 4 drained = 2 outstanding against depth 1.
        let data = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        let separate_shape = vec![r(K::DrainedBatch, 6, R::Drain), r(K::Served, 4, R::Body)];
        assert_eq!(
            run(std::slice::from_ref(&data), separate_shape.clone()),
            (
                Some(4),
                Some(ConservationBreach::OverRun { outstanding: 2 }),
                vec![]
            ),
            "only the PROBED body subscriber's pops return credit"
        );

        // ── (b) SYNC trigger + block, in the shape per-set really produces.
        //
        // The body read is served from the FROZEN slot and records NOTHING
        // (accounting-once), so an ordinary per-set stream is DRAIN-ONLY — and
        // those pops are on the body subscriber, because per-set unifies onto
        // it (`graph/runtime.rs:5683`). One role, so both readings of the Sync
        // fork give the same number and it is counted exactly.
        let sync = node(
            "sink",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["inp"]),
            },
        );
        assert_eq!(
            run(
                std::slice::from_ref(&sync),
                vec![r(K::DrainedBatch, 6, R::Drain)]
            ),
            (None, None, vec![]),
            "a per-set Sync boundary drain runs on the PROBED sub, so its pops \
             are credit — 6 of 6 drained is clean"
        );

        // …and the shape the wire CANNOT settle: pops under BOTH roles on a
        // Sync trigger input. Per-set (unified, sum = 6, clean) and legacy
        // (separate + unprobed drain sub, body-only = 1, a 5-frame over-run)
        // disagree, and `per_set_capable` (`graph/runtime.rs:5587`) depends on
        // SYMBOL PRESENCE (`graph/node.rs:5617`, an ADDITIVE export with no ABI
        // bump per `graph/node.rs:3917`) and on an env knob — neither of which
        // is in the bag. So it declines rather than pick.
        assert_eq!(
            run(
                std::slice::from_ref(&sync),
                vec![r(K::DrainedBatch, 5, R::Drain), r(K::Served, 1, R::Body)]
            ),
            (None, None, vec![StandDownReason::UnattributableCredit]),
            "the Sync fork is not on the wire, and the two readings differ by 5 \
             frames on this very stream"
        );

        // …but a CAPTURE-TIME Sync node only builds per-set, so the same
        // two-role stream is one port and sums exactly: 5 + 1 = 6 of 6, clean.
        let capture = node(
            "sink",
            TriggerDecl::SyncOnCaptureTime {
                trigger_inputs: inputs(&["inp"]),
            },
        );
        assert_eq!(
            run(
                std::slice::from_ref(&capture),
                vec![r(K::DrainedBatch, 5, R::Drain), r(K::Served, 1, R::Body)]
            ),
            (None, None, vec![]),
            "capture-time Sync has no legacy reading, so both roles are credit"
        );
        assert_eq!(
            run(
                std::slice::from_ref(&capture),
                vec![r(K::DrainedBatch, 3, R::Drain), r(K::Served, 1, R::Body)]
            ),
            (
                Some(4),
                Some(ConservationBreach::OverRun { outstanding: 2 }),
                vec![]
            ),
            "summed, not declined: 2 outstanding against depth 1 is judged an over-run"
        );

        // ── (c) A NON-TRIGGER `block` input has NO drain subscriber at all
        //    (`graph/runtime.rs:11440` excludes it from the snapshot), so the
        //    identical record stream from (a) is ONE port and sums to 10 —
        //    which EXCEEDS what was published and is a visible under-run
        //    report, not a silent wrong number.
        let non_trigger = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["other"]),
                drain: FifoDrain::Unified,
            },
        );
        assert_eq!(
            run(std::slice::from_ref(&non_trigger), separate_shape.clone()),
            (Some(10), Some(ConservationBreach::UnderRun), vec![]),
            "the SAME records under a different basis give a different answer — \
             which is why the basis is read from the graph and not guessed"
        );

        // ── (d) A pop under a role the wire did not NAME is placeable by
        //    nothing, whatever the basis says.
        assert_eq!(
            run(
                std::slice::from_ref(&data),
                vec![r(K::DrainedBatch, 4, R::Unstamped)]
            ),
            (None, None, vec![StandDownReason::UnattributableCredit]),
        );

        // ── The consumer is not in the declarations at all ⇒ no basis. Guessing
        //    would be a guess about which PORT the pops came from.
        assert_eq!(
            run(&[], separate_shape.clone()),
            (None, None, vec![StandDownReason::UnattributableCredit]),
        );

        // ── (e) The ARCHIVED arm ignores every word above: `DrainedBatch`
        //    popped, and only that, exactly as before roles existed.
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: Vec::new(),
            reads: separate_shape,
        }];
        let archived = verify_unrestored(
            std::slice::from_ref(&data),
            &steps,
            &edges,
            RoleTrust::Declined,
        );
        assert_eq!(
            archived
                .conservation
                .iter()
                .map(|c| (c.drained, c.breach))
                .collect::<Vec<_>>(),
            vec![],
            "6 published, 6 drain-batch pops ⇒ 0 outstanding: the pre-roles rule, clean"
        );
        assert!(
            archived
                .stand_downs
                .iter()
                .all(|s| s.decider != Decider::BlockCredit),
            "…and the archived arm never reaches the role decline: {:?}",
            archived.stand_downs
        );
    }

    /// A conservation finding on a BELIEVED bag carries NO
    /// read-site census.
    ///
    /// A census arm annotating one, filtered to `UnderRun`, would name
    /// the direction role exclusion CANNOT manufacture — excluding
    /// reads only LOWERS `drained`, which makes an under-run harder and an
    /// over-run easier. There is no such arm, flipped or otherwise, because
    /// `verify_conservation` excludes nothing by role: it sums every
    /// pop or declines. This is the pin that fails if an arm is added.
    #[test]
    fn a_believed_bag_conservation_finding_carries_no_read_site_census() {
        let edges = vec![BlockEdgeObservation {
            topic: "/t".to_string(),
            consumer_node: "sink".to_string(),
            consumer_input: "inp".to_string(),
            depth: 1,
            published_frames: 5,
        }];
        // A body-HEAVY stream (3 body records to 1 drain) that still yields a
        // real over-run: the shape an annotating arm would have fired on.
        let sink = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: Vec::new(),
            reads: vec![
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Body,
                ),
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::Served,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Body,
                ),
                read_with_role(
                    "sink",
                    "inp",
                    ReadOutcomeKind::Served,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Body,
                ),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&sink),
            &steps,
            &edges,
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(
            report
                .conservation
                .iter()
                .map(|c| (c.drained, c.breach))
                .collect::<Vec<_>>(),
            vec![(3, ConservationBreach::OverRun { outstanding: 2 })],
            "every body pop is credit, and 3 of 5 at depth 1 still over-runs"
        );
        assert!(
            report
                .read_site_census
                .iter()
                .all(|c| c.decider != Decider::BlockCredit),
            "no census annotates a credit finding: {:?}",
            report.read_site_census
        );
    }

    // -- With the format-5 role definition: the peek/head mark -----------------------------

    /// **The fold is EXACT for a per-set Sync descent, because the wire now
    /// says which record was the head.**
    ///
    /// Without the format-5 peek/head mark a peek record and a head record
    /// are byte-indistinguishable
    /// (both `DrainedBatch` under `Drain`), so a last-wins fold cannot
    /// tell them apart and the correct answer is to judge nothing. With
    /// [`ReadSiteRole::Peek`] on the wire the fold takes each input's stamp
    /// from its last `Drain`-role record — the fill, an `Advance`/`DiscardTie`
    /// refill, or a promotion — and that record IS the head at fire time
    /// however deep the descent went.
    ///
    /// FOUR vectors, and each kills a DIFFERENT variant:
    ///
    /// 1. **NON-IMPROVING PEEK** — the head aligns; the peeked frame is 400 ms
    ///    out, far outside the 50 ms window. This is the shape that produces a
    ///    FALSE `ScheduleFinding` (exit 6, not report-only) under a role-blind
    ///    fold, and it must read
    ///    CLEAN. A fold that takes the last record REGARDLESS of role reports a
    ///    divergence here.
    /// 2. **ONE DISCARD** — a fill, a peek, and the PROMOTION of that peeked
    ///    frame. The head at fire time is the PROMOTED frame, so the fold must
    ///    move to it: the fill is 100 ms from the partner and the promotion is
    ///    10 ms from it, so a fold that ignored the promotion record (which is
    ///    what a recorder without the head mark does — the promotion stages nothing)
    ///    reports a divergence on a recording that is fine.
    /// 3. **CONTROL** — one drain record per input, judged normally.
    /// 4. **ARCHIVED** — the identical descent on a `trace_format` <= 4 bag is
    ///    two or more kind-inferred `DrainedBatch` records, which the pre-roles
    ///    collision detector still stands down as `AmbiguousReadSite`. That arm
    ///    does not read the role bits, which proves the believed-role reading is gated on the
    ///    FORMAT rather than applied to every bag.
    ///
    /// # What vectors 1-2 pin
    ///
    /// Vectors 1 and 2 pass through arm B's FEASIBILITY sweep, which asks
    /// whether SOME in-window tuple exists over ALL the candidates — a question
    /// the peek/head distinction cannot change, because the transversal admits
    /// peeks as candidates outright (vector 1 is feasible at `EPOCH`, vector 2
    /// at `(EPOCH+90, EPOCH+100)`). They are therefore NOT the pin for the peek
    /// EXCLUSION: that job belongs to
    /// `a_peek_stamp_never_explains_a_missing_fire`, which drives arm C — the
    /// one arm reading the NARROW map — and fails when `Peek` is admitted into
    /// [`is_sync_head_record`].
    #[test]
    fn a_per_set_sync_descent_folds_its_head_not_its_peeks() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let at = |input: &str, stamp: u64, role: ReadSiteRole, popped: u32| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                popped,
                Some(stamp),
                role,
            )
        };
        let reasons = |report: &RederivationReport| {
            report
                .stand_downs
                .iter()
                .map(|s| s.reason.clone())
                .collect::<Vec<_>>()
        };

        // 1. NON-IMPROVING PEEK. `cam`'s head is EPOCH and aligns with
        //    `lidar`; the matcher looked at a frame 400 ms later and fired on
        //    the head anyway.
        let peeked = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                at("cam", EPOCH, ReadSiteRole::Drain, 1),
                at("cam", EPOCH + 400 * MS, ReadSiteRole::Peek, 1),
                at("lidar", EPOCH, ReadSiteRole::Drain, 1),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &peeked,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            report.is_clean(),
            "THE HEADLINE: a peeked frame is not the head, so a step the \
             scheduler fired on an aligned pair is CLEAN — folding the peek \
             reports a divergence on a healthy recording: {report:?}"
        );

        // 2. ONE DISCARD: fill(EPOCH) → peek(EPOCH+90ms) → PROMOTION of that
        //    same frame. `lidar` sits at EPOCH+100ms, so only the promotion's
        //    stamp is inside the 50 ms window — the fill is 100 ms away.
        let promoted = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                at("cam", EPOCH, ReadSiteRole::Drain, 1),
                at("cam", EPOCH + 90 * MS, ReadSiteRole::Peek, 1),
                // The promotion: same frame, `popped: 0` — the pop was
                // accounted at the peek.
                at("cam", EPOCH + 90 * MS, ReadSiteRole::Drain, 0),
                at("lidar", EPOCH + 100 * MS, ReadSiteRole::Drain, 1),
            ],
        }];
        assert!(
            verify_unrestored(
                std::slice::from_ref(&n),
                &promoted,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )
            .is_clean(),
            "the PROMOTION names the head, so the fold moves to it — without \
             that record the fold holds the fill's stamp, 100 ms from the \
             partner, and reports a divergence"
        );

        // 3. CONTROL: one drain record per input per step, judged normally.
        let single = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                at("cam", EPOCH, ReadSiteRole::Drain, 1),
                at("lidar", EPOCH + MS, ReadSiteRole::Drain, 1),
            ],
        }];
        assert!(
            verify_unrestored(
                std::slice::from_ref(&n),
                &single,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )
            .is_clean(),
            "the ordinary shape is unaffected"
        );

        // 4. ARCHIVED: the identical descent read WITHOUT believing the bits is
        //    two kind-inferred drain reads, and the pre-roles detector
        //    still stands them down.
        assert_eq!(
            reasons(&verify_unrestored(
                std::slice::from_ref(&n),
                &peeked,
                &[],
                RoleTrust::Declined,
            )),
            vec![StandDownReason::AmbiguousReadSite],
        );
    }

    /// **THE ANTI-FALSE-EXIT-6 ARM: a per-set burst of ALIGNED sets is not
    /// a schedule divergence.**
    ///
    /// Per-set Sync (the DEFAULT) answers an aligned step
    /// with `FireKind::Sync { max_sets }` and `tick_sync_burst` loops
    /// `fire → mark_sync_heads_emitted → align(Refill)` until the refill comes
    /// up `Incomplete`. So TWO arrivals per input in one step is TWO fires, and
    /// a `count > 1 && aligned ⇒ expected 1` arm brands that a
    /// `ScheduleFinding` — which is `DivergenceClass::FireSchedule`, i.e. EXIT
    /// 6, on a recording that is perfectly healthy.
    ///
    /// The rule is the SET-SUPPLY ceiling: `k` fires need `k` heads on
    /// every input, and each head is a WIDE record (or the carry). Two records
    /// per input supply two sets, so two fires are legal.
    ///
    /// A `count > 1 && aligned ⇒ expected 1` arm fails
    /// this test and `a_recorded_per_set_sync_burst_replays_without_a_schedule_divergence`.
    #[test]
    fn a_per_set_burst_of_aligned_sets_is_not_a_schedule_divergence() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let at = |input: &str, stamp: u64, role: ReadSiteRole, popped: u32| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                popped,
                Some(stamp),
                role,
            )
        };

        // TWO sets: a boundary fill and a burst refill on each input, all four
        // stamps mutually inside the 50 ms window, TWO fires.
        let two = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH), fire("fusion", EPOCH)],
            reads: vec![
                at("cam", EPOCH, ReadSiteRole::Drain, 1),
                at("lidar", EPOCH + 5 * MS, ReadSiteRole::Drain, 1),
                at("cam", EPOCH + 10 * MS, ReadSiteRole::Drain, 1),
                at("lidar", EPOCH + 15 * MS, ReadSiteRole::Drain, 1),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &two,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            report.is_clean(),
            "THE HEADLINE: two arrivals per input SUPPLY two sets, so a per-set \
             burst of two fires is legal — the earlier arm called this \
             exit 6 on a healthy recording: {report:?}"
        );

        // THREE sets, three records per input — the same claim one deeper, so
        // the arm pins a BOUND rather than a hard-coded "2 is fine".
        let three = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![
                fire("fusion", EPOCH),
                fire("fusion", EPOCH),
                fire("fusion", EPOCH),
            ],
            reads: vec![
                at("cam", EPOCH, ReadSiteRole::Drain, 1),
                at("lidar", EPOCH + 2 * MS, ReadSiteRole::Drain, 1),
                at("cam", EPOCH + 4 * MS, ReadSiteRole::Drain, 1),
                at("lidar", EPOCH + 6 * MS, ReadSiteRole::Drain, 1),
                at("cam", EPOCH + 8 * MS, ReadSiteRole::Drain, 1),
                at("lidar", EPOCH + 10 * MS, ReadSiteRole::Drain, 1),
            ],
        }];
        assert!(
            verify_unrestored(
                std::slice::from_ref(&n),
                &three,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )
            .is_clean(),
            "three supplied sets, three fires"
        );

        // THE PEEK-IN-THE-WIDE-SET ARM: one input's ENTIRE supply
        // for its second set is a bare `Peek`.
        //
        // That is the R-promote shape, and it is the reason the WIDE set admits peeks
        // at all: `sync_peek_next_stamp` pops a frame into `next_head` and
        // records the pop as a `Peek`, and `drain_for_trigger`'s R-promote then
        // makes it the head SILENTLY — `subscriber.rs` records nothing there,
        // deliberately and by measurement. So on this input the peek record is
        // the ONLY evidence a second head ever existed, and a supply model that
        // admitted `Drain` alone would count ONE head on `cam` against TWO
        // fires and convict a healthy burst.
        //
        // (The OTHER promote path — `sync_discard_head` — does mint a
        // `Drain`-at-`popped: 0` beside its peek, so that shape supplies TWO
        // units for one frame. The over-count is deliberate and harmless: arms
        // A and B are upper bounds, and an upper bound that is too high can
        // only decline to convict.)
        //
        // `lidar` carries two ordinary fills, so the finding a peek-excluding
        // model produces is attributable to `cam` alone.
        let peek_supplied = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH), fire("fusion", EPOCH)],
            reads: vec![
                at("cam", EPOCH, ReadSiteRole::Drain, 1),
                at("lidar", EPOCH + 2 * MS, ReadSiteRole::Drain, 1),
                // The look-ahead pop. Its silent R-promote leaves no record.
                at("cam", EPOCH + 12 * MS, ReadSiteRole::Peek, 1),
                at("lidar", EPOCH + 14 * MS, ReadSiteRole::Drain, 1),
            ],
        }];
        assert!(
            verify_unrestored(
                std::slice::from_ref(&n),
                &peek_supplied,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )
            .is_clean(),
            "a peeked frame silently promoted into the head is a set the burst \
             really fired, so it must count toward SUPPLY — excluding `Peek` \
             from the WIDE set convicts this burst"
        );
    }

    /// **The SECOND false-exit-6 class: a burst whose refills end OUT OF
    /// WINDOW is still a legal step.**
    ///
    /// `tick_sync_burst` runs `fire → align(Refill)` in a loop, so the LAST
    /// records of a step describe the set that was NOT fired — the refill that
    /// came up `Incomplete`. A LAST-WINS fold judges the
    /// step against exactly that unfired tuple: here `(1000 ms, 2000 ms)`,
    /// a full second apart against a 50 ms window ⇒ "recorded 1 fire while
    /// misaligned" ⇒ `expected: none` ⇒ exit 6.
    ///
    /// The set the scheduler actually fired on is `(0, 20 ms)`, and it is
    /// right there in the candidates. So the question is FEASIBILITY — does
    /// SOME choice of one candidate per input fit the window — not what the
    /// last record happened to say.
    ///
    /// Replacing the transversal with a last-wins fold fails this test.
    #[test]
    fn a_burst_whose_refills_end_out_of_window_is_still_a_legal_step() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let at = |input: &str, stamp: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                ReadSiteRole::Drain,
            )
        };
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                // The FIRED set.
                at("cam", EPOCH),
                at("lidar", EPOCH + 20 * MS),
                // The refill that came up Incomplete — a full second apart, so
                // a last-wins fold reads the step as wildly misaligned.
                at("cam", EPOCH + 1000 * MS),
                at("lidar", EPOCH + 2000 * MS),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            report.is_clean(),
            "the fired set (0, 20 ms) is among the candidates, so the step is \
             FEASIBLE — a last-wins fold judges it against the unfired refill \
             tuple (1000 ms, 2000 ms) and reports exit 6: {report:?}"
        );

        // ANTI-TAUTOLOGY: with NO feasible tuple at all — every candidate pair
        // more than the window apart — the step IS a finding. Without this the
        // arm above is satisfied by a rule that never reports anything.
        let infeasible = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                at("cam", EPOCH),
                at("cam", EPOCH + 1000 * MS),
                at("lidar", EPOCH + 400 * MS),
                at("lidar", EPOCH + 2000 * MS),
            ],
        }];
        let bad = verify_unrestored(
            std::slice::from_ref(&n),
            &infeasible,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(!bad.is_clean(), "no tuple fits the window: {bad:?}");
        assert_eq!(bad.findings[0].expected, StepFires::none());
        assert_eq!(bad.findings[0].decider, Decider::Sync);
    }

    /// **Arm A's teeth: a step that fired more sets than its arrivals
    /// could supply.**
    ///
    /// One arrival per input with no carry supplies exactly ONE set, so three
    /// fires is arithmetic no schedule can produce. The bound is
    /// `min_i supply(i)`, and this arm is what makes that term load-bearing —
    /// dropping it leaves only the `SYNC_BURST_MAX_SETS` clamp, which 3 fires
    /// clears easily.
    #[test]
    fn a_sync_step_that_fired_more_sets_than_its_arrivals_could_supply_is_caught() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let steps = vec![RecordedStep {
            step: 7,
            clock_ns: EPOCH,
            fires: vec![
                fire("fusion", EPOCH),
                fire("fusion", EPOCH),
                fire("fusion", EPOCH),
            ],
            reads: vec![
                read_with_role(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ),
                read_with_role(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 10 * MS),
                    ReadSiteRole::Drain,
                ),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(!report.is_clean());
        let f = &report.findings[0];
        assert_eq!(f.step, 7);
        assert_eq!(f.decider, Decider::Sync);
        assert_eq!(
            f.expected,
            StepFires::count(1),
            "one arrival per input bounds the step at one set"
        );
        assert_eq!(f.recorded, StepFires::count(3));
        assert!(
            f.to_string()
                .contains("re-derived 1 fire(s), recorded 3 fire(s)"),
            "the UPPER BOUND renders as a count and reads correctly: {f}"
        );
    }

    /// **The scheduler's own burst ceiling, pinned on BOTH sides.**
    ///
    /// `tick_sync_burst` stops at `FireKind::Sync { max_sets }`, and `max_sets`
    /// is `cerulion_core`'s `DATA_PENDING_CARRY_CLAMP`. So a step with supply to
    /// spare is STILL bounded: `SYNC_BURST_MAX_SETS` fires is legal and one more
    /// is not, whatever the arrivals say.
    ///
    /// Both sides, because the ceiling is the half of arm A the supply term
    /// cannot cover — with 100 arrivals per input, `min_i supply` is 100 and
    /// only the clamp can catch 65. Its value comes from the core by
    /// RE-EXPORT, so this arm also pins that the two never drift.
    #[test]
    fn a_sync_burst_beyond_the_scheduler_clamp_is_caught() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        // 100 arrivals per input, every stamp inside the 50 ms window, so the
        // SUPPLY term is 100 and only the clamp can bound the step.
        let mut reads = Vec::new();
        for i in 0..100u64 {
            for input in ["cam", "lidar"] {
                reads.push(read_with_role(
                    "fusion",
                    input,
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + i * 100_000),
                    ReadSiteRole::Drain,
                ));
            }
        }
        let at_ceiling = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH); SYNC_BURST_MAX_SETS as usize],
            reads: reads.clone(),
        }];
        assert!(
            verify_unrestored(
                std::slice::from_ref(&n),
                &at_ceiling,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )
            .is_clean(),
            "exactly `SYNC_BURST_MAX_SETS` sets is what the scheduler allows"
        );

        let over = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH); SYNC_BURST_MAX_SETS as usize + 1],
            reads,
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &over,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(!report.is_clean());
        assert_eq!(
            report.findings[0].expected,
            StepFires::count(SYNC_BURST_MAX_SETS),
            "the ceiling comes from `cerulion_core`, never a literal here"
        );
        assert_eq!(
            report.findings[0].recorded,
            StepFires::count(SYNC_BURST_MAX_SETS + 1)
        );
    }

    /// **A head CARRIED across a quiet step supplies the next step's set.**
    ///
    /// A step that supplies more heads than it fires leaves one standing, and
    /// the scheduler really does: `align_sync_pass` fills a head and leaves it
    /// `Filled` until a fire tombstones it. So an input that arrived at step 0
    /// and stayed silent at step 1 is still a member of step 1's set.
    ///
    /// ANTI-TAUTOLOGY in the same body: the identical shape with the two stamps
    /// a full window apart IS a finding, so this arm pins the carry rather than
    /// a rule that never reports.
    #[test]
    fn a_carried_head_supplies_the_next_steps_set() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        );
        let drain = |input: &str, stamp: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                ReadSiteRole::Drain,
            )
        };
        let two_steps = |b_stamp: u64| {
            vec![
                // Step 0: `a` arrives alone, nothing fires (correctly — `b` has
                // no head, so the set is incomplete).
                RecordedStep {
                    step: 0,
                    clock_ns: EPOCH,
                    fires: Vec::new(),
                    reads: vec![drain("a", EPOCH)],
                },
                // Step 1: `b` arrives and the set completes on the head `a`
                // has been holding since step 0.
                RecordedStep {
                    step: 1,
                    clock_ns: EPOCH + 100 * MS,
                    fires: vec![fire("fusion", EPOCH + 100 * MS)],
                    reads: vec![drain("b", b_stamp)],
                },
            ]
        };

        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &two_steps(EPOCH + 10 * MS),
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            report.is_clean(),
            "`a`'s head survived step 0 (supply 1 > 0 fires), so step 1's set is \
             `(EPOCH, EPOCH+10ms)` — inside the window: {report:?}"
        );

        // ANTI-TAUTOLOGY: carry the head and the pair STILL does not fit.
        let bad = verify_unrestored(
            std::slice::from_ref(&n),
            &two_steps(EPOCH + 400 * MS),
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(!bad.is_clean(), "400 ms apart against a 50 ms window");
        assert_eq!(bad.findings[0].step, 1);
        assert_eq!(bad.findings[0].expected, StepFires::none());
    }

    /// **A PEEK stamp never explains a missing fire.**
    ///
    /// This is the arm that keeps the format-5 peek/head mark load-bearing
    /// after arms A and B moved onto the WIDE set (which admits
    /// peeks outright). Arm C — "a set was aligned and nothing fired" — is the
    /// one rule still reading the NARROW map, so it is the only place the
    /// distinction can still be pinned.
    ///
    /// `cam`'s HEAD is at `EPOCH` and aligns with `lidar`; the descent looked at
    /// a frame 400 ms out and parked it. Nothing fired, so the step owes a fire.
    ///
    /// Admitting `Peek` into `is_sync_head_record` makes `cam` read
    /// `EPOCH+400ms`, the pair reads unaligned, and the finding VANISHES.
    #[test]
    fn a_peek_stamp_never_explains_a_missing_fire() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let at = |input: &str, stamp: u64, role: ReadSiteRole| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                role,
            )
        };
        let steps = vec![RecordedStep {
            step: 2,
            clock_ns: EPOCH,
            fires: Vec::new(),
            reads: vec![
                at("cam", EPOCH, ReadSiteRole::Drain),
                at("cam", EPOCH + 400 * MS, ReadSiteRole::Peek),
                at("lidar", EPOCH, ReadSiteRole::Drain),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(!report.is_clean(), "an aligned set owed a fire: {report:?}");
        let f = &report.findings[0];
        assert_eq!(f.step, 2);
        assert_eq!(f.decider, Decider::Sync);
        assert_eq!(f.expected, StepFires::count(1));
        assert_eq!(f.recorded, StepFires::none());
    }

    /// **The monotonicity guard: a head stamp that moves BACKWARD stands the node down.**
    ///
    /// Within one publisher epoch a head-naming stamp is non-decreasing — the
    /// fill, the refill and the promotion each name a frame at or after the one
    /// they replace. A backward jump is therefore an EPOCH RESET, and
    /// `Scheduler::apply_sync_epoch_reset` VOIDS every other input's held head
    /// with no record at all (`sync_void_head` stages nothing). Nothing on the
    /// wire says which heads went, so the map is no longer the scheduler's.
    ///
    /// The guard is keyed on the RECORD STREAM's floor, not on the live head:
    /// every fire consumes the head it would otherwise have compared against,
    /// so a map-keyed guard would be silent on exactly this shape (steps 0 and 1
    /// both fire).
    ///
    /// ANTI-TAUTOLOGY twin: the identical shape with step 2's stamps ASCENDING
    /// is judged normally and produces the arm-C finding.
    #[test]
    fn a_head_stamp_that_moves_backward_stands_the_node_down() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let drain = |input: &str, stamp: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                ReadSiteRole::Drain,
            )
        };
        // Steps 0 and 1 fire on aligned pairs, consuming their heads. Step 2's
        // records are the variable: BELOW step 1's stamps (a reset) or above.
        let run = |step2: u64| {
            vec![
                RecordedStep {
                    step: 0,
                    clock_ns: EPOCH,
                    fires: vec![fire("fusion", EPOCH)],
                    reads: vec![
                        drain("cam", EPOCH + 100 * MS),
                        drain("lidar", EPOCH + 100 * MS),
                    ],
                },
                RecordedStep {
                    step: 1,
                    clock_ns: EPOCH + MS,
                    fires: vec![fire("fusion", EPOCH + MS)],
                    reads: vec![
                        drain("cam", EPOCH + 200 * MS),
                        drain("lidar", EPOCH + 200 * MS),
                    ],
                },
                // Aligned and UNFIRED — an arm-C finding, unless the node stood
                // down first.
                RecordedStep {
                    step: 2,
                    clock_ns: EPOCH + 2 * MS,
                    fires: Vec::new(),
                    reads: vec![drain("cam", step2), drain("lidar", step2)],
                },
            ]
        };

        let reset = verify_unrestored(
            std::slice::from_ref(&n),
            &run(EPOCH + 50 * MS),
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            reset.stand_downs.contains(&StandDown {
                node_id: "fusion".to_string(),
                decider: Decider::Sync,
                reason: StandDownReason::SyncHeadStampRegressed,
            }),
            "a backward head stamp is an epoch reset: {:?}",
            reset.stand_downs
        );
        assert!(
            reset.findings.is_empty(),
            "and nothing at or after the discontinuity is judged: {:?}",
            reset.findings
        );

        // ANTI-TAUTOLOGY: the same three steps with step 2 ASCENDING are judged,
        // and the step really would have produced a finding.
        let judged = verify_unrestored(
            std::slice::from_ref(&n),
            &run(EPOCH + 300 * MS),
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            judged
                .stand_downs
                .iter()
                .all(|s| s.reason != StandDownReason::SyncHeadStampRegressed),
            "ascending stamps are one epoch: {:?}",
            judged.stand_downs
        );
        assert_eq!(judged.findings.len(), 1);
        assert_eq!(judged.findings[0].step, 2);
        assert_eq!(judged.findings[0].expected, StepFires::count(1));
    }

    /// **A node with a NON-TRIGGER input keeps its carry across a fire, and
    /// says so.**
    ///
    /// The macro's generated tick nests one `try_view` per input in DECLARATION
    /// order, and an earlier input yielding nothing collapses the chain (the
    /// pre-first-delivery WAIT). A fire proves every TRIGGER head is
    /// `Filled`, so with no non-trigger input the chain cannot collapse and
    /// every trigger head is read; with one, a head can survive the fire in the
    /// frozen slot and the NEXT boundary re-offers it — silently, at the same
    /// stamp, with no record at either end.
    ///
    /// TWO `NodeDecl`s differing in EXACTLY that flag, over ONE read log. Both
    /// directions are the oracle: the widening is deliberate, and its COST — a
    /// finding it declines to make — is what the operator-visible
    /// [`CarriedHeadsNote`] exists to disclose.
    #[test]
    fn a_node_with_a_non_trigger_input_keeps_its_carry_across_a_fire() {
        let trigger_only = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let with_context = NodeDecl {
            has_non_trigger_inputs: true,
            ..trigger_only.clone()
        };
        let drain = |input: &str, stamp: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                ReadSiteRole::Drain,
            )
        };
        let steps = vec![
            // Step 0: an ordinary aligned fire on `(cam, lidar)`.
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("fusion", EPOCH)],
                reads: vec![drain("cam", EPOCH), drain("lidar", EPOCH + 5 * MS)],
            },
            // Step 1: only `lidar` arrives, and the node fires again — which is
            // possible ONLY if `cam`'s head came back.
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 10 * MS,
                fires: vec![fire("fusion", EPOCH + 10 * MS)],
                reads: vec![drain("lidar", EPOCH + 20 * MS)],
            },
        ];

        let widened = verify_unrestored(
            std::slice::from_ref(&with_context),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            widened.is_clean(),
            "the re-offered `cam` head is a candidate, so step 1's set exists: \
             {widened:?}"
        );
        assert_eq!(
            widened.carried_heads,
            vec![CarriedHeadsNote {
                node_id: "fusion".to_string()
            }],
            "and the widening is OPERATOR-VISIBLE, once per node"
        );

        let narrow = verify_unrestored(
            std::slice::from_ref(&trigger_only),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            !narrow.is_clean(),
            "with every input trigger-marked the fire provably CONSUMED `cam`'s \
             head, so step 1 has no `cam` candidate at all"
        );
        assert_eq!(narrow.findings[0].step, 1);
        assert_eq!(narrow.findings[0].expected, StepFires::none());
        assert!(
            narrow.carried_heads.is_empty(),
            "…and nothing was widened, so there is nothing to disclose"
        );
    }

    /// **The widened carry's `depth + 2` cut is a THRESHOLD
    /// pinned on BOTH sides**, not merely a direction. `cam` accumulates `N`
    /// head-naming records in one step (no fires), so the widened carry
    /// (`survivors = supply.min(depth + 2)`) keeps the newest
    /// `min(N, depth + 2)` of them — dropping the OLDEST once `N` exceeds the
    /// cap. A LATER step's `lidar` record supplies exactly `cam`'s oldest
    /// stamp and the node fires: the fire's set exists (CLEAN) iff the
    /// oldest stamp survived the cut.
    ///
    /// `window_ns: Some(1)` (1 ns) makes only an EXACT stamp match count as
    /// in-window, so "the oldest stamp survived" is the ONLY way the
    /// transversal can be found — no coarser alignment can rescue a wrong
    /// answer on either side.
    #[test]
    fn the_widened_carry_cap_is_a_threshold_pinned_on_both_sides() {
        const DEPTH: u32 = 5;
        const CAP: u32 = DEPTH + 2; // 7

        let widened = NodeDecl {
            node_id: "fusion".to_string(),
            trigger: TriggerDecl::Sync {
                window_ns: Some(1),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
            throttle_ns: None,
            may_be_held_by: BlockHoldEdges::none(),
            held_across_ranks: false,
            has_non_trigger_inputs: true,
            trigger_input_capacities: [("cam".to_string(), DEPTH)].into_iter().collect(),
        };

        let drive = |cam_count: u32| -> RederivationReport {
            // Step 0: `cam` supplies `cam_count` head-naming records, oldest
            // stamp EPOCH, each later one strictly greater by 1 ms — no
            // fires (arm B only runs on `k > 0`, and this step's own
            // candidates are irrelevant to it either way).
            let cam_reads: Vec<RecordedRead> = (0..cam_count)
                .map(|i| {
                    read_with_role(
                        "fusion",
                        "cam",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH + u64::from(i) * MS),
                        ReadSiteRole::Drain,
                    )
                })
                .collect();
            // Step 1: `lidar` supplies ONE record at EXACTLY `cam`'s oldest
            // stamp (EPOCH) and the node fires — in-window with `cam`'s
            // carry iff EPOCH survived the `depth + 2` cut.
            let steps = vec![
                RecordedStep {
                    step: 0,
                    clock_ns: EPOCH,
                    fires: Vec::new(),
                    reads: cam_reads,
                },
                RecordedStep {
                    step: 1,
                    clock_ns: EPOCH + 100 * MS,
                    fires: vec![fire("fusion", EPOCH + 100 * MS)],
                    reads: vec![read_with_role(
                        "fusion",
                        "lidar",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH),
                        ReadSiteRole::Drain,
                    )],
                },
            ];
            verify_unrestored(
                std::slice::from_ref(&widened),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
            )
        };

        let at_cap = drive(CAP);
        assert!(
            at_cap.is_clean(),
            "N == depth + 2 ({CAP}): every stamp fits under the cap, \
             including the oldest, so step 1's fire finds a legal \
             (cam=EPOCH, lidar=EPOCH) transversal: {at_cap:?}"
        );

        let over_cap = drive(CAP + 1);
        assert_eq!(
            over_cap.findings.len(),
            1,
            "N == depth + 3 ({}): the oldest stamp is CUT (only the newest \
             {CAP} of {} records survive), so step 1's fire finds no legal \
             transversal and CONVICTS: {:?}",
            CAP + 1,
            CAP + 1,
            over_cap.findings
        );
        assert_eq!(over_cap.findings[0].step, 1);
        assert_eq!(over_cap.findings[0].expected, StepFires::none());
    }

    /// **The collapse × carry shape: a fire that consumed NOTHING
    /// must not cost an input its held head.**
    ///
    /// On a node with a non-trigger input a recorded fire can be a tick chain
    /// that COLLAPSED on the context input before reading any trigger head —
    /// nothing is consumed, every head is re-offered next boundary. Step 0:
    /// `cam` arrives twice (a head `H` and a parked `next_head` `P`, 300 ms
    /// apart) and `lidar` once, in window with `H`; the node "fires" once (the
    /// collapsed tick). Step 1: `lidar` arrives again, in window with `H` and
    /// NOT with `P`, and the node fires for real on `(H, lidar')`.
    ///
    /// A carry that credited the step-0 fire with consuming ONE head and
    /// kept `max(supply − k, 1) = 1` survivor — the LAST stamp, `P` — so step
    /// 1's candidates held `P` alone, arm B found no in-window tuple and
    /// convicted a byte-faithful recording (exit 6). Crediting a fire on such a
    /// node with consuming ZERO heads keeps both `H` and `P`, and the real fire
    /// is feasible on `H`. CONTROL: with every input trigger-marked the fire
    /// provably consumed `H`, so step 1's real fire IS infeasible and the
    /// finding stands — the widening is exactly as wide as the collapse.
    #[test]
    fn a_collapsed_fire_does_not_cost_a_widened_node_its_held_head() {
        let trigger_only = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let with_context = NodeDecl {
            has_non_trigger_inputs: true,
            ..trigger_only.clone()
        };
        let drain = |input: &str, stamp: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                ReadSiteRole::Drain,
            )
        };
        let steps = vec![
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("fusion", EPOCH)],
                reads: vec![
                    drain("cam", EPOCH),            // H
                    drain("cam", EPOCH + 300 * MS), // P, parked
                    drain("lidar", EPOCH + 5 * MS),
                ],
            },
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 10 * MS,
                fires: vec![fire("fusion", EPOCH + 10 * MS)],
                reads: vec![drain("lidar", EPOCH + 20 * MS)],
            },
        ];

        let widened = verify_unrestored(
            std::slice::from_ref(&with_context),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            widened.is_clean(),
            "the collapsed fire consumed nothing, so `H` is still a candidate and step 1's \
             real fire on (H, lidar') is feasible: {widened:?}"
        );
        assert_eq!(
            widened.carried_heads,
            vec![CarriedHeadsNote {
                node_id: "fusion".to_string()
            }]
        );

        let narrow = verify_unrestored(
            std::slice::from_ref(&trigger_only),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(!narrow.is_clean(), "CONTROL: a real fire consumed `H`");
        assert_eq!(narrow.findings[0].step, 1);
        assert_eq!(narrow.findings[0].expected, StepFires::none());
    }

    /// **A node the Sync rule STOOD DOWN on carries no
    /// carried-heads note.**
    ///
    /// The note says "judged on widened evidence"; a stand-down says "not
    /// judged". A `Truncated` marker on a trigger input stands the node down
    /// mid-loop, and the note pushed before the loop must be withdrawn with it
    /// — CONTROL: the same declaration over an intact log carries the note.
    #[test]
    fn a_stood_down_node_carries_no_carried_heads_note() {
        let n = NodeDecl {
            has_non_trigger_inputs: true,
            ..node(
                "fusion",
                TriggerDecl::Sync {
                    window_ns: Some(50 * MS),
                    trigger_inputs: inputs(&["cam", "lidar"]),
                },
            )
        };
        let drain = |input: &str, stamp: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                ReadSiteRole::Drain,
            )
        };
        let truncated = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: Vec::new(),
            reads: vec![
                read_with_role(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::Truncated,
                    0,
                    None,
                    ReadSiteRole::Drain,
                ),
                drain("lidar", EPOCH + 5 * MS),
            ],
        }];
        let stood_down = verify_unrestored(
            std::slice::from_ref(&n),
            &truncated,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(
            stood_down
                .stand_downs
                .iter()
                .map(|s| s.reason.clone())
                .collect::<Vec<_>>(),
            vec![StandDownReason::TruncatedReadLog]
        );
        assert!(
            stood_down.carried_heads.is_empty(),
            "a node that was not judged was not judged on carried heads: {:?}",
            stood_down.carried_heads
        );

        let intact = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![drain("cam", EPOCH), drain("lidar", EPOCH + 5 * MS)],
        }];
        let judged = verify_unrestored(
            std::slice::from_ref(&n),
            &intact,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(judged.stand_downs.is_empty());
        assert_eq!(
            judged.carried_heads.len(),
            1,
            "CONTROL: judged, and says so"
        );
    }

    /// **A stamp-less WIDE-only (`Peek`) record stands the node
    /// down, exactly like a stamp-less head.**
    ///
    /// The stamp check is asked over the WIDE set: a peek is a unit of SUPPLY,
    /// and dropping one silently lowers supply and narrows the candidates —
    /// both in the CONVICTING direction. A variant that moved the `wire_stamp_ns`
    /// check inside `is_sync_head_record` would pass every head-only arm while
    /// a stamp-less peek vanished from supply; this arm carries one.
    #[test]
    fn a_stamp_less_peek_stands_the_node_down_rather_than_lowering_supply() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: vec![
                read_with_role(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ),
                // The peek: WIDE-only, and stamp-less.
                read_with_role(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    None,
                    ReadSiteRole::Peek,
                ),
                read_with_role(
                    "fusion",
                    "lidar",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + 2 * MS),
                    ReadSiteRole::Drain,
                ),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(
            report
                .stand_downs
                .iter()
                .map(|s| s.reason.clone())
                .collect::<Vec<_>>(),
            vec![StandDownReason::MissingWireStamp],
            "the stamp-less PEEK is refused, not dropped: {report:?}"
        );
        assert!(report.findings.is_empty());
    }

    /// The FEASIBILITY sweep against a hand-written oracle, apart from the
    /// engine that calls it.
    ///
    /// Six shapes, each a different way the sweep can be wrong:
    /// EMPTY (nothing declared — vacuous, like the core's own rule), ONE INPUT,
    /// a pair that aligns only on a NON-LAST choice (the whole reason a
    /// last-wins fold is wrong), a pair that aligns on NOTHING, the exact
    /// window boundary on BOTH sides (inclusivity, single-sourced through
    /// [`sync_aligned`]), and UNBOUNDED (presence alone).
    #[test]
    fn the_transversal_sweep_answers_one_hand_oracle() {
        let cand = |pairs: &[(&str, &[u64])]| {
            pairs
                .iter()
                .map(|(k, v)| (k.to_string(), v.to_vec()))
                .collect::<BTreeMap<String, Vec<u64>>>()
        };
        let w = Some(50 * MS);

        // EMPTY declaration: no spread to judge — vacuously feasible, exactly
        // as `cerulion_core::scheduler::sync_aligned` answers it.
        assert!(in_window_transversal(&cand(&[]), &[], w));

        // ONE input: any single candidate is a tuple of one, spread 0.
        assert!(in_window_transversal(
            &cand(&[("a", &[EPOCH + 900 * MS])]),
            &inputs(&["a"]),
            w
        ));
        // …and a declared input with NO candidate fails the presence rule.
        assert!(!in_window_transversal(&cand(&[]), &inputs(&["a"]), w));
        assert!(!in_window_transversal(
            &cand(&[("a", &[])]),
            &inputs(&["a"]),
            w
        ));

        // ALIGNS ON A NON-LAST CHOICE: the last candidate of each input is a
        // full second from the other, but the FIRST pair is 20 ms apart. This
        // is the per-set burst's own shape — the refill that came up
        // Incomplete lands last — and it is what a last-wins fold gets wrong.
        assert!(in_window_transversal(
            &cand(&[
                ("cam", &[EPOCH, EPOCH + 1000 * MS]),
                ("lidar", &[EPOCH + 20 * MS, EPOCH + 2000 * MS]),
            ]),
            &inputs(&["cam", "lidar"]),
            w
        ));
        // …and the mirror image, where only the LAST pair fits: the sweep must
        // not be biased toward early candidates either.
        assert!(in_window_transversal(
            &cand(&[
                ("cam", &[EPOCH, EPOCH + 1000 * MS]),
                ("lidar", &[EPOCH + 500 * MS, EPOCH + 1010 * MS]),
            ]),
            &inputs(&["cam", "lidar"]),
            w
        ));

        // ALIGNS ON NOTHING: every cross pair is more than the window apart.
        assert!(!in_window_transversal(
            &cand(&[
                ("cam", &[EPOCH, EPOCH + 1000 * MS]),
                ("lidar", &[EPOCH + 400 * MS, EPOCH + 2000 * MS]),
            ]),
            &inputs(&["cam", "lidar"]),
            w
        ));

        // THE BOUNDARY, both sides — `<=` is inclusive.
        for (spread, feasible) in [(50 * MS - 1, true), (50 * MS, true), (50 * MS + 1, false)] {
            assert_eq!(
                in_window_transversal(
                    &cand(&[("a", &[EPOCH]), ("b", &[EPOCH + spread])]),
                    &inputs(&["a", "b"]),
                    w
                ),
                feasible,
                "spread {spread} against a {} ns window",
                50 * MS
            );
        }

        // UNBOUNDED: presence is the whole condition, however far apart.
        assert!(in_window_transversal(
            &cand(&[("a", &[EPOCH]), ("b", &[EPOCH + 9_000 * MS])]),
            &inputs(&["a", "b"]),
            None
        ));
        assert!(!in_window_transversal(
            &cand(&[("a", &[EPOCH])]),
            &inputs(&["a", "b"]),
            None
        ));
    }

    /// The candidate CAP takes the CONSERVATIVE arm: a verifier must not
    /// convict because it ran out of room.
    ///
    /// A step whose candidates overflow [`SYNC_CANDIDATE_CAP`] on an input
    /// SKIPS the feasibility arm entirely — the transversal is treated as
    /// EXISTING. The SUPPLY arm is unaffected, because it counts records rather
    /// than storing them, and this arm pins both halves in one body: the same
    /// over-cap step with an impossible FIRE COUNT is still caught.
    #[test]
    fn an_over_cap_candidate_set_declines_feasibility_but_keeps_its_supply_bound() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        // `cam` overflows the cap with stamps spread a full second apart, so no
        // tuple with `lidar` could ever fit the 1 ms window. Feasibility is
        // DECLINED rather than convicting.
        let over = SYNC_CANDIDATE_CAP + 1;
        let mut reads = Vec::new();
        for i in 0..over as u64 {
            reads.push(read_with_role(
                "fusion",
                "cam",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH + i * MS),
                ReadSiteRole::Drain,
            ));
        }
        reads.push(read_with_role(
            "fusion",
            "lidar",
            ReadOutcomeKind::DrainedBatch,
            1,
            Some(EPOCH + 9_000_000 * MS),
            ReadSiteRole::Drain,
        ));

        let one_fire = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH)],
            reads: reads.clone(),
        }];
        assert!(
            verify_unrestored(
                std::slice::from_ref(&n),
                &one_fire,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false
                },
            )
            .is_clean(),
            "the cap bit, so no feasibility claim is made — a verifier must not \
             convict because it ran out of room"
        );

        // The SUPPLY bound still bites on the same step: `lidar` supplied ONE
        // head, so two fires is arithmetic no schedule can produce.
        let two_fires = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("fusion", EPOCH), fire("fusion", EPOCH)],
            reads,
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &two_fires,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(report.findings.len(), 1, "{report:?}");
        assert_eq!(report.findings[0].expected, StepFires::count(1));
        assert_eq!(report.findings[0].recorded, StepFires::count(2));
    }

    /// Candidate-cap carry: a step whose records
    /// OVERFLOW the candidate cap still carries the REAL surviving head into
    /// the next step, not the stamp of the record that happened to land at the
    /// cap boundary.
    ///
    /// The feasibility vector stops retaining stamps at [`SYNC_CANDIDATE_CAP`],
    /// which is fine for the feasibility arm (it declines rather than
    /// convicts), but not for a cross-step carry read off THAT vector's
    /// last entry — with 1,025 records on `a` that carry is record 1,024's
    /// stamp while the head the matcher really kept is record 1,025's. A
    /// next-step `b` record aligning only with the real head then convicts a
    /// VALID trace with a Sync finding (exit 6) — the exact false-exit-6 class
    /// V exists to eliminate. Read that way the verdict is "step-1 Sync
    /// finding of expected zero versus one recorded fire".
    ///
    /// Driven at BOTH counts: exactly the cap (the carry was already right —
    /// the control that shows the arm is about the overflow, not the cap's
    /// existence) and cap + 1 (the discriminating case).
    #[test]
    fn an_over_cap_step_carries_the_real_surviving_head_not_the_cap_boundary_stamp() {
        const SEC: u64 = 1_000 * MS;
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        );
        for a_records in [SYNC_CANDIDATE_CAP, SYNC_CANDIDATE_CAP + 1] {
            // Step 0: `a` records a SECOND apart (no two within the 1 ms
            // window), `b` exactly as many heads as the burst clamp permits
            // fires — so the step's fire count is the maximum arm A allows,
            // feasibility declines on the over-cap count, and ONLY `a` carries
            // a head out of the step (its supply exceeds the fire count; `b`'s
            // equals it).
            let last_a = EPOCH + (a_records as u64 - 1) * SEC;
            let mut reads = Vec::new();
            for i in 0..a_records as u64 {
                reads.push(read_with_role(
                    "fusion",
                    "a",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + i * SEC),
                    ReadSiteRole::Drain,
                ));
            }
            for i in 0..SYNC_BURST_MAX_SETS as u64 {
                reads.push(read_with_role(
                    "fusion",
                    "b",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + i * MS),
                    ReadSiteRole::Drain,
                ));
            }
            let fires: Vec<RecordedFire> = (0..SYNC_BURST_MAX_SETS)
                .map(|_| fire("fusion", EPOCH))
                .collect();
            // Step 1: ONE `b` arrival stamped exactly at `a`'s REAL surviving
            // head, and one recorded fire. Feasible iff the carry is that head.
            let steps = vec![
                RecordedStep {
                    step: 0,
                    clock_ns: EPOCH,
                    fires,
                    reads,
                },
                RecordedStep {
                    step: 1,
                    clock_ns: EPOCH + SEC,
                    fires: vec![fire("fusion", EPOCH + SEC)],
                    reads: vec![read_with_role(
                        "fusion",
                        "b",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(last_a),
                        ReadSiteRole::Drain,
                    )],
                },
            ];
            let report = verify_unrestored(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
            );
            assert!(
                report.is_clean(),
                "{a_records} records on `a` in one step: the carried head must be the LAST \
                 record's stamp ({last_a}), so the next step's `b` aligns with it and the \
                 recorded fire is valid — got {report:?}"
            );
        }
    }

    fn sync_fusion() -> NodeDecl {
        node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(MS),
                trigger_inputs: inputs(&["a", "b"]),
            },
        )
    }

    /// The cross-step carry is cut at the input's PHYSICAL ceiling —
    /// `depth + 2` (queue + frozen head + parked `next_head`) — on every
    /// node, pinned as a THRESHOLD on both sides (without the cut
    /// the ordinary branch carries `supply − k` heads
    /// unbounded, growing by pops minus fires on a fast-input windowed pair
    /// until it hits the room cap and silences arm B for the rest of the run).
    ///
    /// Step 0: `a` carries `depth + 2 + 8` heads a second apart, `b` one head
    /// aligned with `a`'s first, ONE fire — the fire spends `a[0]`, the cut
    /// keeps the NEWEST `depth + 2` (drop-oldest is what the matcher does).
    /// Step 1: `b` arrives stamped exactly at ONE `a` head with one recorded
    /// fire. Aligned with the OLDEST kept head ⇒ feasible ⇒ CLEAN; aligned
    /// with the head one older — one the scheduler had already dropped, since
    /// `depth + 2` newer pops followed it — ⇒ infeasible ⇒ the arm CONVICTS.
    /// Unbounding the ordinary branch (`supply − k` alone) keeps that stale
    /// head and reads the infeasible fire as feasible — the failure this pins.
    #[test]
    fn the_carry_is_cut_at_the_inputs_physical_ceiling_on_every_node() {
        const SEC: u64 = 1_000 * MS;
        let default_depth = cerulion_core::graph::topology::DEFAULT_CONSUMER_DEPTH as u64;
        // Two capacities: the unnamed default (one connection at the default
        // depth) and a NAMED capacity twice that (the two-writer bus shape —
        // a ceiling read from the declared depth alone
        // dropped the second connection's heads and convicted a healthy
        // replay). A cut that ignored the field would pass the first and fail
        // the second's CLEAN side.
        for (label, capacity, named) in [
            ("default", default_depth, false),
            ("two-connection", 2 * default_depth, true),
        ] {
            let mut n = sync_fusion();
            if named {
                n.trigger_input_capacities =
                    [("a".to_string(), capacity as u32)].into_iter().collect();
            }
            let ceiling = capacity + 2;
            let a_records = ceiling + 8;
            // After the fire spends `a[0]`, the newest `ceiling` heads are
            // `a[a_records - ceiling ..]`; the oldest KEPT head is the first of
            // them, and the one before it is the newest DROPPED head.
            let oldest_kept = a_records - ceiling;
            for (aligned_with, clean) in [(oldest_kept, true), (oldest_kept - 1, false)] {
                let mut reads = Vec::new();
                for i in 0..a_records {
                    reads.push(read_with_role(
                        "fusion",
                        "a",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH + i * SEC),
                        ReadSiteRole::Drain,
                    ));
                }
                reads.push(read_with_role(
                    "fusion",
                    "b",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH),
                    ReadSiteRole::Drain,
                ));
                let steps = vec![
                    RecordedStep {
                        step: 0,
                        clock_ns: EPOCH,
                        fires: vec![fire("fusion", EPOCH)],
                        reads,
                    },
                    RecordedStep {
                        step: 1,
                        clock_ns: EPOCH + a_records * SEC,
                        fires: vec![fire("fusion", EPOCH + a_records * SEC)],
                        reads: vec![read_with_role(
                            "fusion",
                            "b",
                            ReadOutcomeKind::DrainedBatch,
                            1,
                            Some(EPOCH + aligned_with * SEC),
                            ReadSiteRole::Drain,
                        )],
                    },
                ];
                let report = verify_unrestored(
                    std::slice::from_ref(&n),
                    &steps,
                    &[],
                    RoleTrust::Believed {
                        consults_recorded: false,
                    },
                );
                assert_eq!(
                report.is_clean(),
                clean,
                "[{label}] a partner aligned with a[{aligned_with}] (ceiling {ceiling}, oldest \
                 kept a[{oldest_kept}]): clean={clean} expected: {:?}",
                report.findings
            );
                if !clean {
                    assert!(
                        report
                            .findings
                            .iter()
                            .any(|f| f.step == 1 && f.decider == Decider::Sync),
                        "[{label}] the conviction is the step-1 feasibility finding: {:?}",
                        report.findings
                    );
                }
            }
        }
    }

    /// The carry ROOM is a THRESHOLD pinned on both sides: a capacity
    /// whose ceiling is EXACTLY the room is judged — the cut keeps every head
    /// and an out-of-window fire on the next step CONVICTS (the carried 512
    /// plus one arrival is well under the candidate cap, so arm B runs) —
    /// while one head past the room STANDS DOWN with
    /// `queue_exceeds_verifier_room` and emits NO finding: the verifier says
    /// it cannot judge, never "clean". A clamp at the candidate cap
    /// would fill the vector at 1024 carried heads and accept the
    /// same fire.
    #[test]
    fn a_queue_past_the_carry_room_stands_down_and_one_at_the_room_is_judged() {
        const SEC: u64 = 1_000 * MS;
        for (capacity, judged) in [
            ((SYNC_CARRY_ROOM - 2) as u32, true),
            ((SYNC_CARRY_ROOM - 1) as u32, false),
        ] {
            let mut n = sync_fusion();
            n.trigger_input_capacities = [("a".to_string(), capacity)].into_iter().collect();
            // Step 0: `a` carries `capacity + 2` heads a second apart (exactly
            // the ceiling, so the cut drops nothing and every head is a
            // candidate next step), `b` one head aligned with `a[0]`, one
            // fire. Step 1: `b` arrives 500 ms from EVERY `a` head — no pair
            // inside the 1 ms window — with one recorded fire.
            let a_records = capacity as u64 + 3;
            let mut reads = Vec::new();
            for i in 0..a_records {
                reads.push(read_with_role(
                    "fusion",
                    "a",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + i * SEC),
                    ReadSiteRole::Drain,
                ));
            }
            reads.push(read_with_role(
                "fusion",
                "b",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH),
                ReadSiteRole::Drain,
            ));
            let t1 = EPOCH + a_records * SEC;
            let steps = vec![
                RecordedStep {
                    step: 0,
                    clock_ns: EPOCH,
                    fires: vec![fire("fusion", EPOCH)],
                    reads,
                },
                RecordedStep {
                    step: 1,
                    clock_ns: t1,
                    fires: vec![fire("fusion", t1)],
                    reads: vec![read_with_role(
                        "fusion",
                        "b",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH + 500 * MS),
                        ReadSiteRole::Drain,
                    )],
                },
            ];
            let report = verify_unrestored(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
            );
            let stood_down = report
                .stand_downs
                .iter()
                .any(|s| s.reason == StandDownReason::QueueExceedsVerifierRoom);
            if judged {
                assert!(
                    !stood_down,
                    "capacity {capacity}: a ceiling AT the room is judged, not stood down"
                );
                assert!(
                    report
                        .findings
                        .iter()
                        .any(|f| f.step == 1 && f.decider == Decider::Sync),
                    "capacity {capacity}: the out-of-window fire convicts — arm B still runs \
                     with {SYNC_CARRY_ROOM} carried heads: {:?}",
                    report.findings
                );
            } else {
                assert!(
                    stood_down,
                    "capacity {capacity}: one head past the room stands the node down: {:?}",
                    report.stand_downs
                );
                assert!(
                    report.is_clean(),
                    "…and emits NO finding (no claim, not a clean claim): {:?}",
                    report.findings
                );
            }
        }
    }

    /// The room stand-down is decided
    /// BEFORE the first step is judged. Decided at the carry cut — which only a
    /// step that passed arms B, A and C reaches — an over-room node whose FIRST
    /// step convicted would be judged after all, and the operator would see an exit-6
    /// verdict on a node the rule calls unjudgeable. The shape: one head on
    /// each input, TWO recorded fires on step 0 — arm A's supply ceiling
    /// convicts it on step 0 under any capacity (the control at `room − 2`
    /// proves the shape convicts); at `room − 1` it must stand down with NO
    /// finding, no carried-heads note, and nothing else in the report.
    #[test]
    fn an_over_room_node_is_stood_down_before_its_first_step_is_judged() {
        for (capacity, judged) in [
            ((SYNC_CARRY_ROOM - 2) as u32, true),
            ((SYNC_CARRY_ROOM - 1) as u32, false),
        ] {
            let mut n = sync_fusion();
            n.trigger_input_capacities = [("a".to_string(), capacity)].into_iter().collect();
            let steps = vec![RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("fusion", EPOCH), fire("fusion", EPOCH)],
                reads: vec![
                    read_with_role(
                        "fusion",
                        "a",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH),
                        ReadSiteRole::Drain,
                    ),
                    read_with_role(
                        "fusion",
                        "b",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH),
                        ReadSiteRole::Drain,
                    ),
                ],
            }];
            let report = verify_unrestored(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
            );
            let room_stand_downs = report
                .stand_downs
                .iter()
                .filter(|s| s.reason == StandDownReason::QueueExceedsVerifierRoom)
                .count();
            if judged {
                assert_eq!(
                    room_stand_downs, 0,
                    "capacity {capacity}: under the room, judged"
                );
                assert!(
                    report
                        .findings
                        .iter()
                        .any(|f| f.step == 0 && f.decider == Decider::Sync),
                    "capacity {capacity}: two fires on one head convict on step 0 (the control \
                     that proves the shape convicts before any carry cut): {:?}",
                    report.findings
                );
            } else {
                assert_eq!(
                    room_stand_downs, 1,
                    "capacity {capacity}: one head past the room stands the node down ONCE, \
                     before step 0 is judged: {:?}",
                    report.stand_downs
                );
                assert!(
                    report.is_clean(),
                    "…and the step-0 conviction never happens (no claim): {:?}",
                    report.findings
                );
                assert!(
                    report.carried_heads.is_empty(),
                    "a node that was never judged carries no carried-heads note: {:?}",
                    report.carried_heads
                );
            }
        }
    }

    /// The candidate cap is a THRESHOLD, pinned on both sides: at EXACTLY the
    /// cap the feasibility arm still RUNS (and convicts an infeasible set); one
    /// record past it the arm DECLINES. A `<=` in place of the `<` — or a cap
    /// consulted off by one — moves this boundary, and the over-cap sibling
    /// above cannot see which side it landed on.
    #[test]
    fn the_candidate_cap_is_a_threshold_pinned_on_both_sides() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        for (cam_records, convicts) in [(SYNC_CANDIDATE_CAP, true), (SYNC_CANDIDATE_CAP + 1, false)]
        {
            let mut reads = Vec::new();
            for i in 0..cam_records as u64 {
                reads.push(read_with_role(
                    "fusion",
                    "cam",
                    ReadOutcomeKind::DrainedBatch,
                    1,
                    Some(EPOCH + i * MS),
                    ReadSiteRole::Drain,
                ));
            }
            // `lidar` a full second past every `cam` stamp: no tuple fits 1 ms.
            reads.push(read_with_role(
                "fusion",
                "lidar",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH + 9_000_000 * MS),
                ReadSiteRole::Drain,
            ));
            let steps = vec![RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("fusion", EPOCH)],
                reads,
            }];
            let report = verify_unrestored(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
            );
            if convicts {
                assert_eq!(
                    report.findings.len(),
                    1,
                    "{cam_records} records is AT the cap: feasibility runs and convicts — \
                     {report:?}"
                );
                assert_eq!(report.findings[0].expected, StepFires::none());
                assert_eq!(report.findings[0].recorded, StepFires::count(1));
            } else {
                assert!(
                    report.is_clean(),
                    "{cam_records} records is PAST the cap: feasibility declines — {report:?}"
                );
            }
        }
    }

    /// Arm B under-approximation: a step that ends with an input
    /// holding a head AND a parked `next_head` carries BOTH into the next step,
    /// so the fire the deferred set finally takes is still feasible.
    ///
    /// The shape is the first-fire defer: the boundary align
    /// fills `cam@1000 ms` / `lidar@1010 ms` (in window), the descent peeks
    /// `cam`'s next frame `@5000 ms` into `next_head` (a `Peek` record) and
    /// answers `Fire`, and `tick_sync_burst`'s pre-fire check DEFERS it
    /// (`throttle_ms` — a `block` input is the other door). Nothing fires,
    /// nothing is promoted: `cam` ends the step with 1000 held and 5000 parked.
    /// Next step the throttle clears and the node fires the (1000, 1010) set;
    /// the post-fire refill promotes 5000, either SILENTLY
    /// (`drain_for_trigger`'s R-promote) or with `sync_discard_head`'s
    /// `Drain`-at-`popped: 0` record — both legs are driven, because which one
    /// the recording carries depends on the matcher's path and the verifier
    /// must be right on both.
    ///
    /// A narrow carry (one `bool` + one stamp per
    /// input, the stamp being the step's LAST wide record) fails this: step 1's
    /// candidates are `cam = [5000]`, `lidar = [1010]`, no tuple fits 50 ms,
    /// `ScheduleFinding { expected: none }` — exit 6 on a healthy bag. The
    /// third step is the one-BIT half of the same defect: two frames held
    /// across a boundary count as ONE unit of supply, so after the fire
    /// consumes one, `cam` carries nothing and the fire on the promoted 5000
    /// (paired with `lidar@5010`) is infeasible too.
    #[test]
    fn a_head_beside_a_parked_peek_survives_a_deferred_fire_into_the_next_step() {
        let n = NodeDecl {
            throttle_ns: Some(20 * MS),
            ..node(
                "fuse",
                TriggerDecl::Sync {
                    window_ns: Some(50 * MS),
                    trigger_inputs: inputs(&["cam", "lidar"]),
                },
            )
        };
        let drain = |input: &str, at: u64, popped: u32| {
            read_with_role(
                "fuse",
                input,
                ReadOutcomeKind::DrainedBatch,
                popped,
                Some(EPOCH + at),
                ReadSiteRole::Drain,
            )
        };
        let peek = |input: &str, at: u64| {
            read_with_role(
                "fuse",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH + at),
                ReadSiteRole::Peek,
            )
        };
        for recorded_promotion in [false, true] {
            let mut step1_reads = Vec::new();
            if recorded_promotion {
                step1_reads.push(drain("cam", 5000 * MS, 0));
            }
            let steps = vec![
                // The deferred step: aligned, peeked, NOT fired.
                RecordedStep {
                    step: 0,
                    clock_ns: EPOCH,
                    fires: vec![],
                    reads: vec![
                        drain("cam", 1000 * MS, 1),
                        drain("lidar", 1010 * MS, 1),
                        peek("cam", 5000 * MS),
                    ],
                },
                // The throttle clears: the (1000, 1010) set fires, the parked
                // 5000 is promoted.
                RecordedStep {
                    step: 1,
                    clock_ns: EPOCH + 5 * MS,
                    fires: vec![fire("fuse", EPOCH + 5 * MS)],
                    reads: step1_reads,
                },
                // The promoted head fires with lidar's next frame — a full
                // throttle interval later, so the throttle rule (judged on
                // every policy) has nothing to say.
                RecordedStep {
                    step: 2,
                    clock_ns: EPOCH + 30 * MS,
                    fires: vec![fire("fuse", EPOCH + 30 * MS)],
                    reads: vec![drain("lidar", 5010 * MS, 1)],
                },
            ];
            let report = verify_unrestored(
                std::slice::from_ref(&n),
                &steps,
                &[],
                RoleTrust::Believed {
                    consults_recorded: false,
                },
            );
            assert!(
                report.is_clean(),
                "recorded_promotion={recorded_promotion}: the head beside the parked peek \
                 is a carried candidate and a unit of supply, so both later fires are \
                 legal — {report:?}"
            );
            // The throttle stands the OWED-FIRE arm down (report-only), which is
            // exactly why arms A and B stay live on this node and had to be right.
            assert!(
                report
                    .stand_downs
                    .iter()
                    .any(|s| s.reason == StandDownReason::SuppressibleFire),
                "{report:?}"
            );
        }
    }

    /// Arm C phantom: a head the scheduler SPENT silently (a
    /// `DiscardTie` whose advance found an empty queue) is not credited as
    /// supply on the input's next fired step, so no phantom survives that fire
    /// to convict the quiet step after it.
    ///
    /// The four-step vector, with the scheduler's own moves beside it:
    ///
    /// | step | records | k | scheduler |
    /// |---|---|---|---|
    /// | 0 | `cam@0` | 0 | cam filled, lidar empty — `Wait` |
    /// | 1 | `lidar@200 ms` | 0 | (0, 200) out of window — `DiscardTie(cam)`, cam's queue empty — SPENT, no record |
    /// | 2 | `cam@210 ms` | 1 | cam refilled, (210, 200) fires — both tombstoned; refills find nothing |
    /// | 3 | `lidar@215 ms` | 0 | cam `Emitted` — `Wait` |
    ///
    /// A narrow carry fails this: step 1 leaves `cam@0`
    /// standing (out of window, harmless by monotonicity while cam stays
    /// quiet), step 2's supply rule reads it as carried-in (`1 + 1 = 2 > 1`)
    /// and KEEPS `cam@210` past the fire that consumed it, and step 3 then reads
    /// `(210, 215)` as an owed fire: `ScheduleFinding { expected: count(1),
    /// recorded: none }` — exit 6 on a recording the scheduler executed
    /// correctly. The robot shape is two sensors at different rates with ONE
    /// late (or lost) frame on the slower input.
    #[test]
    fn a_head_silently_spent_by_a_discard_tie_is_not_credited_on_the_next_fired_step() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let drain = |input: &str, at: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH + at),
                ReadSiteRole::Drain,
            )
        };
        let steps = vec![
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![],
                reads: vec![drain("cam", 0)],
            },
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 5 * MS,
                fires: vec![],
                reads: vec![drain("lidar", 200 * MS)],
            },
            RecordedStep {
                step: 2,
                clock_ns: EPOCH + 10 * MS,
                fires: vec![fire("fusion", EPOCH + 10 * MS)],
                reads: vec![drain("cam", 210 * MS)],
            },
            RecordedStep {
                step: 3,
                clock_ns: EPOCH + 15 * MS,
                fires: vec![],
                reads: vec![drain("lidar", 215 * MS)],
            },
        ];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            report.is_clean(),
            "the spent head must not survive the step-2 fire as a phantom — {report:?}"
        );

        // ANTI-TAUTOLOGY: the spend model drops ONLY the spent input. Make
        // step 2 fire NOTHING — cam's fresh fill (210) beside lidar's retained
        // 200 is then a genuinely aligned-and-unfired set, and arm C convicts.
        let mut owed = steps.clone();
        owed[2].fires.clear();
        owed.truncate(3);
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &owed,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(report.findings.len(), 1, "{report:?}");
        assert_eq!(report.findings[0].step, 2);
        assert_eq!(report.findings[0].expected, StepFires::count(1));
        assert_eq!(report.findings[0].recorded, StepFires::none());
    }

    /// The same spend, reached from a FIRED step: the post-fire refill fills
    /// `cam@300 ms` / `lidar@10 ms`, out of window, and the `DiscardTie` on
    /// lidar finds its queue empty. The step's own carry rule keeps both refill
    /// stamps (`2 > 1` on each input), so without the spend model `lidar@10`
    /// stood as a phantom, was credited on step 1's fire (`1 + 1 = 2 > 1`,
    /// keeping `lidar@305` past the fire that consumed it), and step 2's
    /// `cam@310` then read as an owed fire beside it. The model runs at EVERY
    /// step's end, not only on `k == 0` steps, and this is the arm that says so.
    #[test]
    fn a_discard_tie_spend_after_a_fire_leaves_no_phantom_for_the_next_quiet_step() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let drain = |input: &str, at: u64| {
            read_with_role(
                "fusion",
                input,
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH + at),
                ReadSiteRole::Drain,
            )
        };
        let steps = vec![
            // Fill (0, 5), fire, refill (300, 10): out of window, lidar spent.
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: vec![fire("fusion", EPOCH)],
                reads: vec![
                    drain("cam", 0),
                    drain("lidar", 5 * MS),
                    drain("cam", 300 * MS),
                    drain("lidar", 10 * MS),
                ],
            },
            // lidar's next frame completes (300, 305): fire.
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + 5 * MS,
                fires: vec![fire("fusion", EPOCH + 5 * MS)],
                reads: vec![drain("lidar", 305 * MS)],
            },
            // cam's next frame: lidar is spent, nothing to align — no fire.
            RecordedStep {
                step: 2,
                clock_ns: EPOCH + 10 * MS,
                fires: vec![],
                reads: vec![drain("cam", 310 * MS)],
            },
        ];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(report.is_clean(), "{report:?}");
    }

    /// The two site predicates ask DIFFERENT questions, and this is the table
    /// that says so — the anti-tautology for defining one in terms of the
    /// other.
    ///
    /// A `Peek` is a drain-SITE read (it popped the queue, and its record is
    /// the only place that pop is accounted) and is NOT a head record (the
    /// frame was parked, not fired on). Collapsing the two either way is a real
    /// failure: making `is_drain_site_read` refuse a peek loses a pop from the
    /// FIFO sum and from `block` credit; making `is_sync_head_record` admit one
    /// restores the false `ScheduleFinding`.
    #[test]
    fn the_head_predicate_is_strictly_narrower_than_the_site_predicate() {
        // (role, roles_stamped, is_drain_site, is_sync_head)
        let table = [
            (ReadSiteRole::Drain, true, true, true),
            (ReadSiteRole::Peek, true, true, false),
            (ReadSiteRole::Body, true, false, false),
            // Unbelieved bits take the KIND arm at BOTH predicates, so the two
            // answers coincide — which is what keeps an archived bag reading
            // exactly as it did.
            (ReadSiteRole::Unstamped, true, true, true),
            (ReadSiteRole::Peek, false, true, true),
            (ReadSiteRole::Body, false, true, true),
        ];
        for (role, stamped, site, head) in table {
            let r = read_with_role(
                "n",
                "i",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(EPOCH),
                role,
            );
            // Both site predicates read roles only, so the consult term does
            // not enter: the pre-7 arm keeps this table's meaning.
            let trust = RoleTrust::from_stamped(stamped, false);
            assert_eq!(
                is_drain_site_read(&r, trust),
                site,
                "is_drain_site_read({role:?}, roles_stamped={stamped})"
            );
            assert_eq!(
                is_sync_head_record(&r, trust),
                head,
                "is_sync_head_record({role:?}, roles_stamped={stamped})"
            );
            assert!(
                !head || site,
                "the head predicate must be STRICTLY narrower: {role:?}"
            );
        }
        // …and a non-`DrainedBatch` kind is neither, under either arm.
        for kind in [
            ReadOutcomeKind::Served,
            ReadOutcomeKind::Held,
            ReadOutcomeKind::NoFrame,
            ReadOutcomeKind::Decimated,
            ReadOutcomeKind::Truncated,
        ] {
            let r = read_with_role("n", "i", kind, 1, Some(EPOCH), ReadSiteRole::Drain);
            assert!(
                !is_drain_site_read(
                    &r,
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                ),
                "{kind:?}"
            );
            assert!(
                !is_sync_head_record(
                    &r,
                    RoleTrust::Believed {
                        consults_recorded: false
                    }
                ),
                "{kind:?}"
            );
        }
    }

    /// H2(i): the SYNC arm of the read-site census.
    ///
    /// Two inputs, so the census also pins the DECLARATION order a one-input
    /// fixture cannot see. `cam` is body-heavy (1 drain, 3 body) and the pair
    /// is unaligned, so the Sync rule produces a finding derived from the drain
    /// record alone — exactly the misattribution the census exists to explain.
    #[test]
    fn a_body_heavy_sync_finding_carries_its_read_site_census() {
        let n = node(
            "fusion",
            TriggerDecl::Sync {
                window_ns: Some(50 * MS),
                trigger_inputs: inputs(&["cam", "lidar"]),
            },
        );
        let cam = |role: ReadSiteRole, stamp: u64| {
            read_with_role(
                "fusion",
                "cam",
                ReadOutcomeKind::DrainedBatch,
                1,
                Some(stamp),
                role,
            )
        };
        // ONE drain record per input per step,
        // spread over three steps to carry the body records.
        let steps = vec![
            RecordedStep {
                step: 0,
                clock_ns: EPOCH,
                fires: Vec::new(),
                reads: vec![
                    cam(ReadSiteRole::Drain, EPOCH),
                    cam(ReadSiteRole::Body, EPOCH + 400 * MS),
                    read_with_role(
                        "fusion",
                        "lidar",
                        ReadOutcomeKind::DrainedBatch,
                        1,
                        Some(EPOCH + 400 * MS),
                        ReadSiteRole::Drain,
                    ),
                ],
            },
            RecordedStep {
                step: 1,
                clock_ns: EPOCH + MS,
                fires: vec![fire("fusion", EPOCH + MS)],
                reads: vec![cam(ReadSiteRole::Body, EPOCH + 400 * MS)],
            },
            RecordedStep {
                step: 2,
                clock_ns: EPOCH + 2 * MS,
                fires: Vec::new(),
                reads: vec![cam(ReadSiteRole::Body, EPOCH + 400 * MS)],
            },
        ];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(
            report
                .findings
                .iter()
                .map(|f| f.decider)
                .collect::<Vec<_>>(),
            vec![Decider::Sync],
            "the drain-only fold leaves the pair unaligned on a step that fired"
        );
        assert_eq!(
            report.read_site_census,
            vec![ReadSiteCensus {
                node_id: "fusion".to_string(),
                decider: Decider::Sync,
                inputs: vec![
                    InputReadSites {
                        input: "cam".to_string(),
                        drain_records: 1,
                        body_records: 3,
                        drain_popped: 1,
                        body_popped: 3,
                    },
                    InputReadSites {
                        input: "lidar".to_string(),
                        drain_records: 1,
                        body_records: 0,
                        drain_popped: 1,
                        body_popped: 0,
                    },
                ],
            }],
            "the census covers EVERY trigger input, in declaration order"
        );
    }

    /// The census is body-heavy on EITHER scale — records or POPS.
    ///
    /// The rules it annotates sum `popped`, so three drain batches of one frame
    /// beside one body batch of a hundred is a stream whose RECORDS read 3-vs-1
    /// "drain-heavy" while the exclusion removed 100 of its 103 pops. A
    /// record-count-only test cannot see that.
    #[test]
    fn the_census_fires_when_the_pops_are_body_heavy_and_the_records_are_not() {
        let n = node(
            "sink",
            TriggerDecl::Data {
                trigger_inputs: inputs(&["inp"]),
                drain: FifoDrain::Unified,
            },
        );
        let batch = |popped: u32, role: ReadSiteRole| {
            read_with_role(
                "sink",
                "inp",
                ReadOutcomeKind::DrainedBatch,
                popped,
                Some(EPOCH),
                role,
            )
        };
        // 3 drain records popping 1 each; 1 body record popping 100. Records
        // 3-vs-1 (drain-heavy) but pops 3-vs-100 (body-heavy). The FIFO rule
        // expects 3 pops against 1 recorded fire ⇒ a finding.
        let steps = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("sink", EPOCH)],
            reads: vec![
                batch(1, ReadSiteRole::Drain),
                batch(1, ReadSiteRole::Drain),
                batch(1, ReadSiteRole::Drain),
                batch(100, ReadSiteRole::Body),
            ],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &steps,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert_eq!(
            report.findings.len(),
            1,
            "the exclusion produces a finding: {:?}",
            report.findings
        );
        assert_eq!(
            report.read_site_census,
            vec![ReadSiteCensus {
                node_id: "sink".to_string(),
                decider: Decider::FifoPop,
                inputs: vec![InputReadSites {
                    input: "inp".to_string(),
                    drain_records: 3,
                    body_records: 1,
                    drain_popped: 3,
                    body_popped: 100,
                }],
            }],
            "record-heavy toward the drain, pop-heavy toward the body"
        );
        let rendered = report.read_site_census[0].to_string();
        assert!(
            rendered.contains("inp=records 3/1, pops 3/100"),
            "both scales render: {rendered}"
        );

        // BOUNDARY: an even split on BOTH scales is not body-heavy.
        let even = vec![RecordedStep {
            step: 0,
            clock_ns: EPOCH,
            fires: vec![fire("sink", EPOCH)],
            // 2 drain pops against 1 recorded fire ⇒ a finding to annotate;
            // records 1/1 and pops 2/2, so neither scale is body-heavy.
            reads: vec![batch(2, ReadSiteRole::Drain), batch(2, ReadSiteRole::Body)],
        }];
        let report = verify_unrestored(
            std::slice::from_ref(&n),
            &even,
            &[],
            RoleTrust::Believed {
                consults_recorded: false,
            },
        );
        assert!(
            !report.findings.is_empty(),
            "the finding is still there to annotate"
        );
        assert!(
            report.read_site_census.is_empty(),
            "an even split is not body-heavy: {:?}",
            report.read_site_census
        );
    }
}
