// SPDX-License-Identifier: AGPL-3.0-only
//! The divergence oracle and the replay verdict.
//!
//! The unit of comparison is a SEGMENT: the outputs one thread makes between
//! two consecutive rmw events on that thread (a window's wait return or a
//! take). A take opens the segment of the subscription callback it feeds; a
//! timer's outputs fall in the segment of the wait return before the next take
//! (rcl timer calls are invisible to the rmw, so back-to-back timers share one
//! segment and the culprit is named down to the segment, not the timer).
//!
//! Each replayed segment's `(entity, payload hash, return)` list is compared
//! with the recorded segment of the same anchor. The FIRST segment whose
//! inputs matched and whose outputs differ is the culprit; a difference after
//! an input mismatch is inherited and counted, never named as the culprit.
//! Outputs on `/rosout` are recorded and counted but never compared: rcl stamps
//! every log line with the wall clock. Nor are a thread's outputs before its
//! first rmw event (construction time): they cannot depend on a delivery, and
//! rclpy's construction-time `/parameter_events` publish carries a wall-clock
//! stamp, because `use_sim_time` takes effect only after it.
//!
//! A torn log (the recorded process was killed, or the recorder hit a write
//! error) lost an unknown suffix of records, so each recorded thread's LAST
//! segment may be missing outputs: that segment is compared only as far as
//! the recording goes (the recorded outputs must be the first replayed ones),
//! and the replayed outputs past it are counted, never compared.
//!
//! A thread that publishes and never calls `rmw_wait` (a plain thread outside
//! every executor) is not ordered by the replay at all. Its outputs made
//! after the process's first wait are counted as UNORDERED, and the verdict
//! refuses the process by name rather than calling it identical.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use serde::Serialize;

use super::log::{EntityId, LaneMap, OutputRec, Record};

/// The topic whose outputs are excluded from the comparison.
pub(crate) const ROSOUT: &str = "/rosout";

/// The comparable part of an output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Out {
    /// The RECORDED entity id (an unrecorded publisher is [`UNKNOWN_ENTITY`]).
    pub entity: EntityId,
    pub hash: u64,
    pub len: u32,
    pub has_payload: bool,
    pub ret: i32,
}

/// The entity id of a replayed output whose publisher the recording lacks.
pub(crate) const UNKNOWN_ENTITY: EntityId = u32::MAX;

impl Out {
    pub(crate) fn of(rec: &OutputRec) -> Out {
        Out {
            entity: rec.entity,
            hash: rec.hash,
            len: rec.len,
            has_payload: rec.has_payload,
            ret: rec.ret,
        }
    }
}

/// Where a recorded event sits, for naming a culprit.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct AnchorInfo {
    /// Index of the window (in the process's window order) at or before it.
    window: usize,
    /// Deliveries taken on that thread up to and including it.
    delivery: usize,
}

/// The first divergent segment whose inputs matched.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub(crate) struct Culprit {
    pub node: String,
    pub topic: String,
    pub entity: String,
    /// The process-wide window index of the segment's window.
    pub window: usize,
    /// Deliveries the thread had taken when the segment opened.
    pub delivery: usize,
    /// The recorded thread.
    pub thread: u32,
    /// The order key of the recorded event the segment follows (0: before the
    /// thread's first event).
    pub anchor_k: u64,
    /// What differs: `outputs differ`, or that the recording took a delivery
    /// here that the replay never took.
    pub what: String,
    /// Position of the first differing output in the segment.
    pub output_index: usize,
    pub recorded_outputs: usize,
    pub replayed_outputs: usize,
}

/// The first input that differed from the recording.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub(crate) struct InputMismatch {
    pub what: String,
    pub thread: Option<u32>,
}

/// A watchdog report.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub(crate) struct WatchdogReport {
    pub holder_thread: u32,
    pub entity: String,
    pub node: String,
    pub window: usize,
    pub waiting_thread: u32,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub(super) struct BuildIdentity {
    pub executable_digest: String,
    pub library_digest: String,
}

impl From<&super::log::ProcessHeader> for BuildIdentity {
    fn from(h: &super::log::ProcessHeader) -> Self {
        Self {
            executable_digest: h.executable_digest.clone(),
            library_digest: h.library_digest.clone(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub(super) struct ResumeVerdict {
    pub mode: super::flashback::ResumeMode,
    pub open_k: u64,
    pub pre_k: u64,
    pub verify_from_k: Option<u64>,
    pub anchor_k: Option<u64>,
    pub recorded_build: BuildIdentity,
    pub replay_build: BuildIdentity,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub warmup: Option<super::flashback::WarmupGrade>,
}

/// The verdict written to `<log>.verdict.json`. Contains no time or pid, so
/// two replays of one log write byte-identical verdicts when they behave the
/// same.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub(crate) struct Verdict {
    /// `identical`, `diverged`, `input_mismatch`, `log_exhausted_early`,
    /// `replay_stopped_early`, `watchdog`, `warmup_unconverged`,
    /// `warmup_unobserved` or `refused`; `running` until the replay writes one
    /// of those.
    pub verdict: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) resume: Option<ResumeVerdict>,
    pub process: String,
    pub log: String,
    pub log_complete: bool,
    pub windows_recorded: usize,
    pub units_recorded: usize,
    pub units_served: usize,
    pub windows_served_as_sets: usize,
    pub windows_split: usize,
    /// Served takes run without their cross-thread turn (made holding the
    /// Python GIL; see `gate.rs`).
    pub takes_unordered: usize,
    pub segments_compared: usize,
    pub segments_divergent: usize,
    pub segments_inherited: usize,
    pub outputs_compared: usize,
    pub outputs_excluded: usize,
    pub outputs_before_first_event: usize,
    pub outputs_off_window: usize,
    /// Outputs of threads that never wait, made after the first wait (see
    /// the module docs); nonzero refuses the process.
    pub outputs_unordered: usize,
    /// Torn log: replayed outputs past a thread's last recorded segment.
    pub outputs_past_log_end: usize,
    /// Outputs made after the schedule was used up and every segment closed.
    pub outputs_after_exhaustion: usize,
    /// Torn log: takes past a thread's last recorded take (served as not
    /// taken) and graph queries past the recorded answers (answered live).
    pub inputs_past_log_end: usize,
    /// Recorded takes the replay never made.
    pub takes_not_replayed: usize,
    pub guards_not_triggered_live: usize,
    pub culprit: Option<Culprit>,
    pub input_mismatch: Option<InputMismatch>,
    pub watchdog: Option<WatchdogReport>,
    pub refused: Option<String>,
    /// When the refusal came: `start` (at `rmw_init` or node creation,
    /// before the node ran), `run` (the replay stopped serving when the cause
    /// was seen) or `end` (the process ran to the end and its outputs were
    /// not all comparable).
    pub refused_at: Option<String>,
}

#[derive(Default)]
struct LiveSegment {
    /// The recorded thread this live thread replays (set at its first wait).
    rec_thread: Option<u32>,
    anchor: u64,
    /// Monotonic id identifying this live segment visit so torn-log tail
    /// truncation in [`Oracle::close`] filters the exact matching excess
    /// outputs from `replayed_entity_order`.
    seg_id: u64,
    outs: Vec<Out>,
    /// Outputs made before the thread was mapped (construction time): kept
    /// until the mapping names the recorded thread.
    pending_unmapped: bool,
    /// Outputs made while unmapped after some thread had waited, and the
    /// first one's entity: unordered unless this thread waits later.
    late_unmapped: usize,
    late_entity: Option<EntityId>,
    /// This live thread has called `rmw_wait`.
    waited: bool,
}

/// What the oracle needs to know about each recorded entity.
#[derive(Clone, Debug, Default)]
pub(crate) struct EntityNames {
    pub name: HashMap<EntityId, String>,
    pub topic: HashMap<EntityId, String>,
    pub node: HashMap<EntityId, String>,
}

#[derive(Clone, Copy)]
struct ReplayedEntityOut {
    anchor: u64,
    seg_id: u64,
    seg_idx: usize,
    out: Out,
}

/// The segment oracle.
pub(crate) struct Oracle {
    names: EntityNames,
    excluded: HashSet<EntityId>,
    lanes: LaneMap,
    recorded: HashMap<(u32, u64), Vec<Out>>,
    /// Per-entity recorded publish sequence on shared wait-set lanes in exact
    /// recording `k` order as `(anchor_k, Out)`, so cross-segment same-topic
    /// reorderings across concurrent sibling callbacks never report `identical`.
    recorded_entity_order: BTreeMap<(u32, EntityId), Vec<(u64, Out)>>,
    /// Per-entity replayed publish sequence on shared wait-set lanes in actual
    /// replay emission order.
    replayed_entity_order: BTreeMap<(u32, EntityId), Vec<ReplayedEntityOut>>,
    /// For torn-log tail segments closed by [`Oracle::close`]: `seg_id` ->
    /// number of leading segment outputs comparable against the recording
    /// (outputs at `seg_out_index >= kept` are allowed `outputs_past_log_end`).
    torn_tail_kept: HashMap<u64, usize>,
    next_seg_id: u64,
    anchors: HashMap<(u32, u64), AnchorInfo>,
    /// Recorded threads that ever waited or took (outputs of other threads are
    /// off-window and never compared).
    event_threads: HashSet<u32>,
    visited: HashSet<(u32, u64)>,
    live: BTreeMap<u32, LiveSegment>,
    inputs_ok: bool,
    pub(super) resume_open_k: Option<u64>,
    pub(super) verify_from_k: Option<u64>,
    warmup_segments: usize,
    warmup_outputs: usize,
    warmup_mismatch: Option<u64>,
    /// Torn log: every recorded thread's last event (open tail segments).
    tails: HashSet<u64>,
    /// Some live thread has waited.
    any_wait: bool,
    pub(crate) culprit: Option<Culprit>,
    pub(crate) input_mismatch: Option<InputMismatch>,
    pub(crate) segments_compared: usize,
    pub(crate) segments_divergent: usize,
    pub(crate) segments_inherited: usize,
    pub(crate) outputs_compared: usize,
    pub(crate) outputs_excluded: usize,
    pub(crate) outputs_before_first_event: usize,
    pub(crate) outputs_off_window: usize,
    pub(crate) outputs_past_log_end: usize,
}

impl Oracle {
    /// Build the recorded side from a log's records (in `k` order). `torn`:
    /// the log did not close cleanly (see the module docs).
    #[cfg(test)]
    pub(crate) fn new(records: &[Record], names: EntityNames, torn: bool) -> Oracle {
        Self::new_with_lanes(records, names, torn, &LaneMap::default())
    }

    /// Build the recorded side, mapping sibling threads of a shared wait set
    /// into one wait-set lane while preserving per-thread output attribution
    /// and cross-segment per-entity publish ordering.
    pub(crate) fn new_with_lanes(
        records: &[Record],
        names: EntityNames,
        torn: bool,
        lanes: &LaneMap,
    ) -> Oracle {
        let excluded: HashSet<EntityId> = names
            .topic
            .iter()
            .filter(|(_, t)| t.as_str() == ROSOUT)
            .map(|(id, _)| *id)
            .collect();
        let mut recorded: HashMap<(u32, u64), Vec<Out>> = HashMap::new();
        let mut recorded_entity_order: BTreeMap<(u32, EntityId), Vec<(u64, Out)>> = BTreeMap::new();
        let mut anchors = HashMap::new();
        let mut current: HashMap<u32, u64> = HashMap::new();
        let mut deliveries: HashMap<u32, usize> = HashMap::new();
        let mut last_window: HashMap<u32, usize> = HashMap::new();
        let mut window_index = 0usize;
        let mut event_threads = HashSet::new();
        for rec in records {
            match rec {
                Record::Wait(w) => {
                    let lane = lanes.lane_of(w.thread);
                    event_threads.insert(lane);
                    current.insert(w.thread, w.k);
                    last_window.insert(lane, window_index);
                    anchors.insert(
                        (lane, w.k),
                        AnchorInfo {
                            window: window_index,
                            delivery: deliveries.get(&lane).copied().unwrap_or(0),
                        },
                    );
                    window_index += 1;
                }
                Record::Take(t) => {
                    let lane = lanes.lane_of(t.thread);
                    event_threads.insert(lane);
                    current.insert(t.thread, t.k);
                    let d = deliveries.entry(lane).or_default();
                    if t.taken {
                        *d += 1;
                    }
                    anchors.insert(
                        (lane, t.k),
                        AnchorInfo {
                            window: last_window.get(&lane).copied().unwrap_or(0),
                            delivery: *d,
                        },
                    );
                }
                Record::Output(o) => {
                    let lane = lanes.lane_of(o.thread);
                    let anchor = current.get(&o.thread).copied().unwrap_or(0);
                    let out = Out::of(o);
                    recorded.entry((lane, anchor)).or_default().push(out);
                    if lanes.is_shared(lane) && anchor != 0 && !excluded.contains(&o.entity) {
                        recorded_entity_order
                            .entry((lane, o.entity))
                            .or_default()
                            .push((anchor, out));
                    }
                }
                _ => {}
            }
        }
        let tails = if torn {
            current.into_values().collect()
        } else {
            HashSet::new()
        };
        Oracle {
            names,
            excluded,
            lanes: lanes.clone(),
            recorded,
            recorded_entity_order,
            replayed_entity_order: BTreeMap::new(),
            torn_tail_kept: HashMap::new(),
            next_seg_id: 1,
            anchors,
            event_threads,
            visited: HashSet::new(),
            live: BTreeMap::new(),
            inputs_ok: true,
            resume_open_k: None,
            verify_from_k: None,
            warmup_segments: 0,
            warmup_outputs: 0,
            warmup_mismatch: None,
            tails,
            any_wait: false,
            culprit: None,
            input_mismatch: None,
            segments_compared: 0,
            segments_divergent: 0,
            segments_inherited: 0,
            outputs_compared: 0,
            outputs_excluded: 0,
            outputs_before_first_event: 0,
            outputs_off_window: 0,
            outputs_past_log_end: 0,
        }
    }

    /// The live thread `live` replays recorded thread `rec` (its first wait).
    /// Construction-time outputs made before this are compared against the
    /// recorded thread's pre-event segment.
    pub(crate) fn map_thread(&mut self, live: u32, rec: u32) {
        self.waited(live);
        let seg = self.live.entry(live).or_default();
        if seg.rec_thread.is_none() {
            seg.rec_thread = Some(rec);
            seg.pending_unmapped = false;
        }
    }

    /// The live thread `live` called `rmw_wait` (mapped or not): it is an
    /// executor thread, so its earlier outputs are construction time, not
    /// unordered.
    pub(crate) fn waited(&mut self, live: u32) {
        self.any_wait = true;
        let seg = self.live.entry(live).or_default();
        seg.waited = true;
        seg.late_unmapped = 0;
        seg.late_entity = None;
    }

    /// Whether `k` is a recorded thread's last event in a torn log: the
    /// recording may have stopped there, so a take at it that the replay never
    /// made is not a divergence.
    pub(crate) fn is_tail(&self, _thread: u32, k: u64) -> bool {
        self.tails.contains(&k)
    }

    /// Whether the live thread `live` is in a recorded thread's last segment
    /// of a torn log (past its last surviving record).
    pub(crate) fn at_tail(&self, live: u32) -> bool {
        self.live
            .get(&live)
            .is_some_and(|seg| seg.rec_thread.is_some() && self.tails.contains(&seg.anchor))
    }

    /// The outputs of live threads that never waited, made after some thread
    /// waited, and the first one's entity.
    pub(crate) fn unordered(&self) -> (usize, Option<EntityId>) {
        let mut n = 0;
        let mut first = None;
        for seg in self.live.values().filter(|s| !s.waited) {
            n += seg.late_unmapped;
            first = first.or(seg.late_entity);
        }
        (n, first)
    }

    /// Name a recorded take the replay never made as the culprit, unless an
    /// input differed first or an earlier culprit is named.
    pub(crate) fn untaken(&mut self, thread: u32, entity: EntityId, k: u64) {
        if !self.inputs_ok || self.culprit.as_ref().is_some_and(|c| c.anchor_k <= k) {
            return;
        }
        let info = self.anchors.get(&(thread, k)).copied().unwrap_or_default();
        let recorded = self
            .recorded
            .get(&(thread, k))
            .map(|v| {
                v.iter()
                    .filter(|o| !self.excluded.contains(&o.entity))
                    .count()
            })
            .unwrap_or(0);
        let lookup = |m: &HashMap<EntityId, String>| {
            m.get(&entity)
                .cloned()
                .unwrap_or_else(|| "<an entity the recording does not have>".to_string())
        };
        let entity_name = lookup(&self.names.name);
        self.culprit = Some(Culprit {
            node: lookup(&self.names.node),
            topic: lookup(&self.names.topic),
            what: format!(
                "the recording took a delivery from {entity_name} here, and the replay never did"
            ),
            entity: entity_name,
            window: info.window,
            delivery: info.delivery,
            thread,
            anchor_k: k,
            output_index: 0,
            recorded_outputs: recorded,
            replayed_outputs: 0,
        });
    }

    /// An input differed from the recording: every later difference is
    /// inherited.
    pub(crate) fn input_mismatch(&mut self, what: String, thread: Option<u32>) {
        self.inputs_ok = false;
        if self.input_mismatch.is_none() {
            self.input_mismatch = Some(InputMismatch { what, thread });
        }
    }

    /// A replayed rmw event on `live`, standing for the recorded event with key
    /// `anchor`: closes the open segment and opens the next.
    pub(crate) fn event(&mut self, live: u32, anchor: u64) {
        self.close(live);
        let seg_id = self.next_seg_id;
        self.next_seg_id += 1;
        let seg = self.live.entry(live).or_default();
        seg.anchor = anchor;
        seg.seg_id = seg_id;
    }

    /// A replayed output on `live`.
    pub(crate) fn output(&mut self, live: u32, out: Out) {
        if self.excluded.contains(&out.entity) {
            self.outputs_excluded += 1;
            return;
        }
        let any_wait = self.any_wait;
        let resume_open_k = self.resume_open_k;
        let seg = self.live.entry(live).or_default();
        if seg.rec_thread.is_none() {
            seg.pending_unmapped = true;
            if any_wait && !seg.waited {
                seg.late_unmapped += 1;
                seg.late_entity.get_or_insert(out.entity);
            }
        }
        let seg_idx = seg.outs.len();
        let seg_id = seg.seg_id;
        let shared_entry = seg
            .rec_thread
            .filter(|&lane| {
                self.lanes.is_shared(lane)
                    && seg.anchor != 0
                    && resume_open_k.is_none_or(|open| seg.anchor >= open)
            })
            .map(|lane| (lane, seg.anchor));
        seg.outs.push(out);
        if let Some((lane, anchor)) = shared_entry {
            self.replayed_entity_order
                .entry((lane, out.entity))
                .or_default()
                .push(ReplayedEntityOut {
                    anchor,
                    seg_id,
                    seg_idx,
                    out,
                });
        }
    }

    /// An output on `live` after every segment was closed: counted as
    /// unordered when `live` never waited (see [`Oracle::unordered`]).
    pub(crate) fn output_after_close(&mut self, live: u32, entity: EntityId) {
        if self.excluded.contains(&entity) || !self.any_wait {
            return;
        }
        let seg = self.live.entry(live).or_default();
        if seg.rec_thread.is_none() && !seg.waited {
            seg.late_unmapped += 1;
            seg.late_entity.get_or_insert(entity);
        }
    }

    fn close(&mut self, live: u32) {
        let Some(seg) = self.live.get_mut(&live) else {
            return;
        };
        let outs = std::mem::take(&mut seg.outs);
        let anchor = seg.anchor;
        let seg_id = seg.seg_id;
        let Some(rec_thread) = seg.rec_thread else {
            // A thread that never waits: its outputs are off-window.
            self.outputs_off_window += outs.len();
            return;
        };
        if !self.event_threads.contains(&rec_thread) {
            self.outputs_off_window += outs.len();
            return;
        }
        let key = (rec_thread, anchor);
        let first_visit = self.visited.insert(key);
        if anchor == 0 {
            // Construction time: counted, never compared (see the module docs).
            self.outputs_before_first_event += outs.len();
            return;
        }
        let tail = self.tails.contains(&anchor);
        let recorded: Vec<Out> = if first_visit {
            self.recorded
                .get(&key)
                .map(|v| {
                    v.iter()
                        .copied()
                        .filter(|o| !self.excluded.contains(&o.entity))
                        .collect()
                })
                .unwrap_or_default()
        } else {
            // A second segment for one anchor (a split window's later units
            // continue it): its outputs were already compared.
            Vec::new()
        };
        let mut outs = outs;
        if tail {
            // A torn log's last segment of this thread: compare as far as the
            // recording goes; the rest is past the log's end.
            self.torn_tail_kept.insert(seg_id, recorded.len());
            if outs.len() > recorded.len() {
                self.outputs_past_log_end += outs.len() - recorded.len();
                outs.truncate(recorded.len());
            }
        }
        if self.resume_open_k.is_some_and(|open| anchor < open) {
            if self.verify_from_k.is_some_and(|start| anchor >= start)
                && (first_visit || !outs.is_empty())
            {
                self.warmup_segments += usize::from(first_visit);
                if outs != recorded {
                    self.warmup_mismatch =
                        Some(self.warmup_mismatch.map_or(anchor, |k| k.min(anchor)));
                } else {
                    self.warmup_outputs +=
                        outs.iter().filter(|o| o.has_payload && o.ret == 0).count();
                }
            }
            return;
        }
        if outs.is_empty() && recorded.is_empty() {
            return;
        }
        self.segments_compared += 1;
        self.outputs_compared += outs.len().max(recorded.len());
        if outs == recorded {
            return;
        }
        if !self.inputs_ok {
            self.segments_inherited += 1;
            return;
        }
        self.segments_divergent += 1;
        if self.culprit.as_ref().is_some_and(|c| c.anchor_k <= anchor) {
            return;
        }
        let at = outs
            .iter()
            .zip(&recorded)
            .position(|(a, b)| a != b)
            .unwrap_or(outs.len().min(recorded.len()));
        let entity = outs
            .get(at)
            .or_else(|| recorded.get(at))
            .map(|o| o.entity)
            .unwrap_or(UNKNOWN_ENTITY);
        let info = self.anchors.get(&key).copied().unwrap_or_default();
        let lookup = |m: &HashMap<EntityId, String>| {
            m.get(&entity)
                .cloned()
                .unwrap_or_else(|| "<an entity the recording does not have>".to_string())
        };
        self.culprit = Some(Culprit {
            node: lookup(&self.names.node),
            topic: lookup(&self.names.topic),
            entity: lookup(&self.names.name),
            what: "outputs differ".to_string(),
            window: info.window,
            delivery: info.delivery,
            thread: rec_thread,
            anchor_k: anchor,
            output_index: at,
            recorded_outputs: recorded.len(),
            replayed_outputs: outs.len(),
        });
    }

    pub(super) fn warmup(&self) -> Option<super::flashback::WarmupGrade> {
        use super::flashback::WarmupGrade::*;
        let from = self.verify_from_k?;
        let open = self.resume_open_k?;
        let missing = self
            .anchors
            .keys()
            .filter(|key| (from..open).contains(&key.1) && !self.visited.contains(key))
            .map(|key| key.1)
            .min();
        Some(
            if let Some(k) = self.warmup_mismatch.into_iter().chain(missing).min() {
                Unconverged {
                    first_mismatch_k: k,
                }
            } else if self.warmup_outputs == 0 {
                Unobserved
            } else {
                ConvergedIdentical {
                    segments: self.warmup_segments,
                    outputs: self.warmup_outputs,
                }
            },
        )
    }

    /// Close every open segment (replay end) and verify cross-segment same-topic
    /// publish ordering on shared wait-set lanes.
    pub(crate) fn close_all(&mut self) {
        let keys: Vec<u32> = self.live.keys().copied().collect();
        for k in keys {
            self.close(k);
        }
        self.check_shared_entity_order();
    }

    /// Verify that for every entity on a shared wait-set lane, the cross-segment
    /// sequence of published outputs observed in replay matches the exact order
    /// recorded in the delivery log. Concurrent sibling callbacks that published
    /// to the SAME topic in reverse take order cannot be reproduced identically
    /// under serialized replay and must never report `identical`.
    fn check_shared_entity_order(&mut self) {
        if !self.inputs_ok {
            return;
        }
        let open = self.resume_open_k.unwrap_or(0);
        let mut entities: BTreeSet<(u32, EntityId)> = self
            .recorded_entity_order
            .keys()
            .chain(self.replayed_entity_order.keys())
            .copied()
            .collect();
        for (lane, entity) in std::mem::take(&mut entities) {
            let rec_seq: Vec<(u64, Out)> = self
                .recorded_entity_order
                .get(&(lane, entity))
                .map(|v| v.iter().copied().filter(|(a, _)| *a >= open).collect())
                .unwrap_or_default();
            let rep_seq: Vec<(u64, Out)> = self
                .replayed_entity_order
                .get(&(lane, entity))
                .map(|v| {
                    v.iter()
                        .copied()
                        .filter(|entry| {
                            self.torn_tail_kept
                                .get(&entry.seg_id)
                                .is_none_or(|&kept| entry.seg_idx < kept)
                        })
                        .map(|entry| (entry.anchor, entry.out))
                        .collect()
                })
                .unwrap_or_default();
            let rec_outs: Vec<Out> = rec_seq.iter().map(|(_, o)| *o).collect();
            let rep_outs: Vec<Out> = rep_seq.iter().map(|(_, o)| *o).collect();
            if rep_outs == rec_outs {
                continue;
            }
            let at = rep_outs
                .iter()
                .zip(&rec_outs)
                .position(|(a, b)| a != b)
                .unwrap_or(rep_outs.len().min(rec_outs.len()));
            let anchor = rep_seq
                .get(at)
                .map(|(a, _)| *a)
                .into_iter()
                .chain(rec_seq.get(at).map(|(a, _)| *a))
                .min()
                .unwrap_or(0);
            if self.segments_divergent == 0 {
                self.segments_divergent += 1;
            }
            if self.culprit.as_ref().is_some_and(|c| c.anchor_k <= anchor) {
                continue;
            }
            let info = self
                .anchors
                .get(&(lane, anchor))
                .copied()
                .unwrap_or_default();
            let lookup = |m: &HashMap<EntityId, String>| {
                m.get(&entity)
                    .cloned()
                    .unwrap_or_else(|| "<an entity the recording does not have>".to_string())
            };
            self.culprit = Some(Culprit {
                node: lookup(&self.names.node),
                topic: lookup(&self.names.topic),
                entity: lookup(&self.names.name),
                what: "outputs reordered across concurrent shared wait-set callbacks".to_string(),
                window: info.window,
                delivery: info.delivery,
                thread: lane,
                anchor_k: anchor,
                output_index: at,
                recorded_outputs: rec_outs.len(),
                replayed_outputs: rep_outs.len(),
            });
        }
    }

    /// The node and entity names of a recorded entity, for diagnostics.
    pub(crate) fn describe(&self, entity: EntityId) -> (String, String) {
        (
            self.names
                .name
                .get(&entity)
                .cloned()
                .unwrap_or_else(|| format!("entity#{entity}")),
            self.names.node.get(&entity).cloned().unwrap_or_default(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::replay::log::{OutputKind, TakeKind, TakeRec, WaitRec};

    const SUB: EntityId = 0;
    const OUT: EntityId = 1;
    const ROS: EntityId = 2;

    fn names() -> EntityNames {
        let mut n = EntityNames::default();
        for (id, name, topic) in [
            (SUB, "sub:/a#0", "/a"),
            (OUT, "pub:/out#0", "/out"),
            (ROS, "pub:/rosout#0", ROSOUT),
        ] {
            n.name.insert(id, name.into());
            n.topic.insert(id, topic.into());
            n.node.insert(id, "mixer".into());
        }
        n
    }

    fn wait(k: u64) -> Record {
        Record::Wait(WaitRec {
            k,
            thread: 0,
            ret: 0,
            timeout_ns: 0,
            attached: vec![SUB],
            ready: vec![SUB],
        })
    }
    fn take(k: u64) -> Record {
        Record::Take(TakeRec {
            k,
            thread: 0,
            entity: SUB,
            kind: TakeKind::Message,
            ret: 0,
            taken: true,
            seq: 0,
            source_ts: 0,
            received_ts: 0,
            guid: [0; 16],
            body: vec![],
        })
    }
    fn out(k: u64, entity: EntityId, hash: u64) -> Record {
        Record::Output(OutputRec {
            k,
            thread: 0,
            entity,
            kind: OutputKind::Publish,
            ret: 0,
            has_payload: true,
            len: 8,
            hash,
        })
    }
    fn live(entity: EntityId, hash: u64) -> Out {
        Out {
            entity,
            hash,
            len: 8,
            has_payload: true,
            ret: 0,
        }
    }

    /// wait(1) [timer outputs 2] take(3) [callback output 4] wait(5) [6]
    fn recording() -> Vec<Record> {
        vec![
            wait(1),
            out(2, OUT, 100),
            out(3, ROS, 7),
            take(4),
            out(5, OUT, 200),
            wait(6),
            out(7, OUT, 300),
        ]
    }

    #[test]
    fn identical_outputs_compare_clean_and_rosout_is_excluded() {
        let mut o = Oracle::new(&recording(), names(), false);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        o.output(0, live(ROS, 999)); // wall-clock stamped: never compared
        o.event(0, 4);
        o.output(0, live(OUT, 200));
        o.event(0, 6);
        o.output(0, live(OUT, 300));
        o.close_all();
        assert_eq!(o.culprit, None);
        assert_eq!(o.segments_compared, 3);
        assert_eq!(o.outputs_excluded, 1);
    }

    #[test]
    fn shared_lane_keeps_overlapping_thread_outputs_separate_and_picks_earliest_culprit() {
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let w = |k, thread| {
            Record::Wait(WaitRec {
                k,
                thread,
                ret: 0,
                timeout_ns: 0,
                attached: vec![SUB],
                ready: vec![SUB],
            })
        };
        let t = |k, thread| {
            Record::Take(TakeRec {
                k,
                thread,
                entity: SUB,
                kind: TakeKind::Message,
                ret: 0,
                taken: true,
                seq: k as i64,
                source_ts: 0,
                received_ts: 0,
                guid: [0; 16],
                body: vec![],
            })
        };
        let o_rec = |k, thread, entity, hash| {
            Record::Output(OutputRec {
                k,
                thread,
                entity,
                kind: OutputKind::Publish,
                ret: 0,
                has_payload: true,
                len: 8,
                hash,
            })
        };
        const OUT2: EntityId = 3;
        let mut names2 = names();
        names2.name.insert(OUT2, "pub:/out2#0".into());
        names2.topic.insert(OUT2, "/out2".into());
        names2.node.insert(OUT2, "mixer".into());

        // 1. Overlapping sibling callbacks publishing to DIFFERENT topics
        // (OUT vs OUT2): segment attribution stays separate and per-topic
        // order matches, so replay is identical.
        let diff_topics = vec![
            w(1, 0),
            t(2, 0),
            w(3, 5),
            t(4, 5),
            o_rec(5, 5, OUT2, 500),
            o_rec(6, 0, OUT, 100),
        ];
        let mut o = Oracle::new_with_lanes(&diff_topics, names2.clone(), false, &lanes);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.event(0, 2);
        o.output(0, live(OUT, 100));
        o.event(0, 3);
        o.event(0, 4);
        o.output(0, live(OUT2, 500));
        o.close_all();
        assert_eq!(o.culprit, None);
        assert_eq!(o.segments_divergent, 0);
        assert_eq!(o.segments_compared, 2);

        // 2. Overlapping sibling callbacks publishing to the SAME topic (OUT)
        // in reverse take order (500 at k=5, 100 at k=6): serialized replay
        // emits 100 then 500, which MUST NOT report identical.
        let same_topic_reordered = vec![
            w(1, 0),
            t(2, 0),
            w(3, 5),
            t(4, 5),
            o_rec(5, 5, OUT, 500),
            o_rec(6, 0, OUT, 100),
        ];
        let mut o = Oracle::new_with_lanes(&same_topic_reordered, names(), false, &lanes);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.event(0, 2);
        o.output(0, live(OUT, 100));
        o.event(0, 3);
        o.event(0, 4);
        o.output(0, live(OUT, 500));
        o.close_all();
        assert_eq!(o.segments_divergent, 1);
        let c = o.culprit.expect("same-topic reorder must name culprit");
        assert_eq!(c.anchor_k, 2);
        assert_eq!(c.topic, "/out");
        assert!(c.what.contains("reordered"), "{c:?}");

        // 3. Divergent replay where two live workers close out of order (live 1
        // closes anchor 4 before live 0 closes anchor 2): earliest anchor (2)
        // must still be named as the culprit.
        let mut o = Oracle::new_with_lanes(&diff_topics, names2, false, &lanes);
        o.map_thread(0, 0);
        o.map_thread(1, 0);
        o.event(0, 2);
        o.output(0, live(OUT, 101)); // wrong
        o.event(1, 4);
        o.output(1, live(OUT2, 501)); // wrong
        o.event(1, 3); // closes live 1's anchor 4 first
        o.close_all(); // closes live 0's anchor 2 second
        let c = o.culprit.expect("culprit");
        assert_eq!(c.anchor_k, 2, "earliest divergent anchor wins: {c:?}");

        // 4. Torn log on a shared lane: worker A recorded X (tail segment, log
        // ended before A published Z) and worker B recorded Y on the same
        // publisher. Serialized replay emits [X, Z] for A and [Y] for B ->
        // combined [X, Z, Y]. Only A's allowed tail output Z is excluded, so
        // comparable cross-segment order is [X, Y] == [X, Y] (identical).
        let torn_same_topic = vec![
            Record::SharedWaitSet {
                k: 0,
                lane: 0,
                thread: 5,
            },
            w(1, 0),
            t(2, 0),
            o_rec(3, 0, OUT, 100), // X (thread 0's tail segment; Z lost to torn log)
            w(4, 5),
            t(5, 5),
            o_rec(6, 5, OUT, 500), // Y (thread 5's tail segment)
        ];
        let mut o = Oracle::new_with_lanes(&torn_same_topic, names(), true, &lanes);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.event(0, 2);
        o.output(0, live(OUT, 100)); // X
        o.output(0, live(OUT, 999)); // Z (past log end on torn tail anchor 2)
        o.event(0, 4);
        o.event(0, 5);
        o.output(0, live(OUT, 500)); // Y
        o.close_all();
        assert_eq!(
            o.culprit, None,
            "allowed torn tail output Z must not diverge"
        );
        assert_eq!(o.segments_divergent, 0);
        assert_eq!(o.outputs_past_log_end, 1);

        // A genuine cross-segment reorder on a torn log ([Y, X] recorded vs
        // [X, Z, Y] replayed) still diverges after excluding Z.
        let torn_reordered = vec![
            Record::SharedWaitSet {
                k: 0,
                lane: 0,
                thread: 5,
            },
            w(1, 0),
            t(2, 0),
            w(3, 5),
            t(4, 5),
            o_rec(5, 5, OUT, 500), // Y recorded before X
            o_rec(6, 0, OUT, 100), // X recorded after Y
        ];
        let mut o = Oracle::new_with_lanes(&torn_reordered, names(), true, &lanes);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.event(0, 2);
        o.output(0, live(OUT, 100)); // X
        o.output(0, live(OUT, 999)); // Z (past log end on tail anchor 2)
        o.event(0, 3);
        o.event(0, 4);
        o.output(0, live(OUT, 500)); // Y
        o.close_all();
        assert_eq!(o.segments_divergent, 1);
        let c = o.culprit.expect("genuine reorder on torn log must diverge");
        assert!(c.what.contains("reordered"), "{c:?}");
    }

    #[test]
    fn the_first_divergent_segment_with_matching_inputs_is_named() {
        let mut o = Oracle::new(&recording(), names(), false);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        o.event(0, 4);
        o.output(0, live(OUT, 201)); // differs
        o.event(0, 6);
        o.output(0, live(OUT, 301)); // differs too, but not the culprit
        o.close_all();
        let c = o.culprit.expect("culprit");
        assert_eq!(
            (
                c.node.as_str(),
                c.topic.as_str(),
                c.window,
                c.delivery,
                c.anchor_k
            ),
            ("mixer", "/out", 0, 1, 4)
        );
        assert_eq!(o.segments_divergent, 2);
    }

    #[test]
    fn a_difference_after_an_input_mismatch_is_inherited_not_named() {
        let mut o = Oracle::new(&recording(), names(), false);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        o.input_mismatch("took beyond the recording".into(), Some(0));
        o.event(0, 4);
        o.output(0, live(OUT, 201));
        o.close_all();
        assert_eq!(o.culprit, None);
        assert_eq!(o.segments_inherited, 1);
        assert!(o.input_mismatch.is_some());
    }

    #[test]
    fn a_missing_output_names_the_recorded_publisher() {
        let mut o = Oracle::new(&recording(), names(), false);
        o.map_thread(0, 0);
        o.event(0, 1);
        // The replayed timer did not fire (a wall timer): nothing published.
        o.event(0, 4);
        o.close_all();
        let c = o.culprit.expect("culprit");
        assert_eq!(
            (c.topic.as_str(), c.window, c.replayed_outputs),
            ("/out", 0, 0)
        );
    }

    #[test]
    fn a_torn_logs_last_segment_is_compared_only_as_far_as_the_log_goes() {
        // The log lost its suffix after wait(6): the output at 7 is gone.
        let mut torn = recording();
        torn.pop();
        let mut o = Oracle::new(&torn, names(), true);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        o.event(0, 4);
        o.output(0, live(OUT, 200));
        o.event(0, 6);
        assert!(
            o.at_tail(0),
            "wait(6) is this thread's last surviving record"
        );
        o.output(0, live(OUT, 300));
        o.close_all();
        assert_eq!(
            o.culprit, None,
            "an output lost with the log's tail is not a culprit"
        );
        assert_eq!(o.outputs_past_log_end, 1);

        // The log lost its suffix after take(4) and out(5): the recorded
        // outputs that survive must still be the first replayed ones.
        let torn: Vec<Record> = recording().into_iter().take(5).collect();
        let mut o = Oracle::new(&torn, names(), true);
        assert!(
            o.is_tail(0, 4) && !o.is_tail(0, 1),
            "take(4) is the last surviving event"
        );
        assert!(!Oracle::new(&recording(), names(), false).is_tail(0, 6));
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        o.event(0, 4);
        o.output(0, live(OUT, 201));
        o.output(0, live(OUT, 300));
        o.close_all();
        let c = o
            .culprit
            .expect("a surviving recorded output that differs is named");
        assert_eq!((c.anchor_k, c.output_index), (4, 0));

        // The same replay of a log that closed cleanly names the missing
        // output: only a torn log has a tail.
        let mut o = Oracle::new(&recording(), names(), false);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        o.event(0, 4);
        o.output(0, live(OUT, 200));
        o.event(0, 6);
        assert!(!o.at_tail(0));
        o.close_all();
        assert_eq!(o.culprit.expect("culprit").anchor_k, 6);
    }

    #[test]
    fn outputs_of_a_thread_that_never_waits_are_unordered_after_the_first_wait() {
        let mut o = Oracle::new(&recording(), names(), false);
        // Before any thread waits: construction time, whatever the thread.
        o.output(5, live(OUT, 1));
        o.output(7, live(OUT, 2));
        assert_eq!(o.unordered(), (0, None));
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        // Thread 5 publishes on its own and never waits.
        o.output(5, live(OUT, 3));
        // /rosout is excluded, never counted.
        o.output(5, live(ROS, 4));
        // Thread 7 publishes, then waits: an executor thread after all.
        o.output(7, live(OUT, 5));
        o.waited(7);
        o.close_all();
        assert_eq!(o.unordered(), (1, Some(OUT)));
        // After every segment is closed (the schedule is used up), thread 5
        // still counts; the waiting thread 0 does not.
        o.output_after_close(5, OUT);
        o.output_after_close(5, ROS);
        o.output_after_close(0, OUT);
        assert_eq!(o.unordered(), (2, Some(OUT)));
    }

    #[test]
    fn a_recorded_take_the_replay_never_made_is_named() {
        let mut o = Oracle::new(&recording(), names(), false);
        o.map_thread(0, 0);
        o.event(0, 1);
        o.output(0, live(OUT, 100));
        o.close_all();
        assert_eq!(o.culprit, None);
        o.untaken(0, SUB, 4);
        let c = o.culprit.expect("the untaken delivery is named");
        assert_eq!(
            (
                c.node.as_str(),
                c.entity.as_str(),
                c.anchor_k,
                c.recorded_outputs
            ),
            ("mixer", "sub:/a#0", 4, 1)
        );
        assert!(c.what.contains("never did"), "{}", c.what);
        // After an input mismatch the untaken delivery is inherited.
        let mut o = Oracle::new(&recording(), names(), false);
        o.input_mismatch("x".into(), Some(0));
        o.untaken(0, SUB, 4);
        assert_eq!(o.culprit, None);
    }

    #[test]
    fn construction_time_outputs_are_counted_and_never_compared() {
        let mut rec = vec![out(1, OUT, 50)];
        rec.extend(recording().into_iter().map(|mut r| {
            r.set_k(r.k() + 10);
            r
        }));
        let mut o = Oracle::new(&rec, names(), false);
        // A wall-clock-stamped construction publish differs from the recording.
        o.output(0, live(OUT, 51));
        o.map_thread(0, 0);
        o.event(0, 11);
        o.output(0, live(OUT, 100));
        o.close_all();
        assert_eq!(o.culprit, None);
        assert_eq!(o.outputs_before_first_event, 1);
        assert_eq!(o.segments_compared, 1);
    }
}
