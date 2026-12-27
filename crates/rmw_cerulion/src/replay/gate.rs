// SPDX-License-Identifier: AGPL-3.0-only
//! The replay gate: what each `rmw_wait` reports and which thread may run.
//!
//! # Serving units
//!
//! A recorded window (one `rmw_wait` return) is served as one or more UNITS,
//! one unit per replayed `rmw_wait` call:
//!
//! - a timeout, an error or an empty ready set is one unit with that return;
//! - otherwise each entity the executor TOOK from after that wait, in the
//!   recorded take order, is its own unit; ready entities that were never
//!   taken from (guard conditions, timers' guards) ride the LAST unit, after
//!   the takes, because both rclcpp and rclpy order guard-condition and
//!   waitable callbacks after subscriptions;
//! - a window in which a `/clock` take precedes a take from another entity is
//!   served as its recorded SET, in one unit. Splitting it would put an extra
//!   rcl timer check after the time jump that live rcl never made (rcl decides
//!   a ROS-time timer's readiness from the clock at `rcl_wait`, not from the
//!   rmw's report), and rclpy would then run a timer callback the live run
//!   ran one window later.
//!
//! Units are ordered by the order key of their take (a unit without a take by
//! its window's key), which is the order the recorded callbacks ran in, also
//! across threads.
//!
//! # The process token
//!
//! A thread that is served a unit holds the token until it calls `rmw_wait`
//! again, so the callbacks that unit releases run before any other thread is
//! served. A waiting thread is served only when the token is free and the head
//! unit is its own. With one executor thread this costs nothing; with several
//! single-threaded executors on several threads (the rclcpp clock thread, a
//! tf2 listener) it makes their callbacks interleave in the recorded order.
//!
//! # Takes in order across threads
//!
//! A served take also waits for its turn: it runs once every unit and every
//! other thread's waiting take with a smaller order key is served and the
//! token is free, and then holds the token until its thread's next rmw call.
//! So a thread's window that the recording returned between another thread's
//! wait return and that thread's take is served in between, as recorded. This
//! is what keeps an rclcpp clock thread's `/clock` take (and the ROS time its
//! callback sets) on the recorded side of the executor thread's rcl timer
//! check, which runs right after that thread's `rmw_wait` returns, while it
//! holds the token.
//!
//! # The watchdog
//!
//! A thread that has waited [`WATCHDOG`] for its turn with no rmw progress
//! anywhere in the process reports who holds the token: a callback is blocked
//! on something the replay cannot serve. The watchdog names the holder; it
//! cannot rescue the run.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Condvar, Mutex};
use std::time::{Duration, Instant};

use super::log::{EntityId, GraphQuery, GraphRec, LaneMap, TakeKind, TakeRec, WaitRec};
use crate::ffi::RMW_RET_OK;

/// How long a waiting thread waits with no rmw progress before it reports the
/// token holder.
pub(crate) const WATCHDOG: Duration = Duration::from_secs(5);

/// One served `rmw_wait` return.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Unit {
    /// Ordering key (the take's `k`, or the window's for a unit without one).
    pub key: u64,
    /// The recorded thread the unit belongs to.
    pub thread: u32,
    /// Index of the unit's window in [`Schedule::windows`].
    pub window: usize,
    /// The first unit of its window (the window's wait return opens a
    /// segment for the oracle; later units continue it).
    pub first: bool,
    pub ret: i32,
    pub ready: Vec<EntityId>,
    /// Non-guard entities proven locked by the callback this specific unit
    /// releases (timer group only on a leading timer unit; taken subscription
    /// entities only on subscription units).
    pub locked_entities: Vec<EntityId>,
    /// On a shared wait-set lane, when this unit is an `RMW_RET_OK` delivery
    /// ordered at or before its take key (`key <= take_k`) whose `ready` set
    /// contains `entity` plus zero or more guards, stores
    /// `Some((take_k, entity))` so [`Gate::take_turn_for`] can retire the unit
    /// (or strip `entity` while deferring its guards) if a drain callback takes
    /// `take_k` directly without returning to `rmw_wait`, while still serving
    /// it normally if the previous callback exited and the executor calls
    /// `rmw_wait` to start a second callback.
    pub retire_on_take: Option<(u64, EntityId)>,
}

/// The whole recorded wait schedule of a process.
#[derive(Debug, Default)]
pub(crate) struct Schedule {
    pub units: Vec<Unit>,
    /// Every recorded window, in `k` order.
    pub windows: Vec<WaitRec>,
    /// Windows served as their recorded set because a `/clock` take preceded
    /// another take.
    pub set_served_windows: usize,
    /// Windows served as more than one unit.
    pub split_windows: usize,
    /// Per shared lane: non-guard entities observed omitted from a sibling
    /// wait while another worker was busy on them (proving a
    /// `MutuallyExclusive` callback group).
    pub mutex_entities: HashMap<u32, HashSet<EntityId>>,
}

/// Associate each take in `takes` with the serving wait in `waits` (both sorted
/// by `k`) using lane-aware matching for shared wait-set lanes.
///
/// Returns `take.k -> wait.k` for every take that has a preceding wait on its
/// lane. Both [`Schedule::build_with_lanes`] and Flashback priming use this
/// exact association so retained sibling deliveries taken before a worker's
/// first `rmw_wait` resolve to the sibling wait that reported them ready.
///
/// Runs in O(W + T) amortized time using per-entity FIFO queues of waits with
/// unmatched ready entities.
pub(crate) fn match_takes_to_waits(
    waits: &[WaitRec],
    takes: &[TakeRec],
    lanes: &LaneMap,
) -> HashMap<u64, u64> {
    let mut takes_by_lane: BTreeMap<u32, Vec<&TakeRec>> = BTreeMap::new();
    for t in takes {
        takes_by_lane
            .entry(lanes.lane_of(t.thread))
            .or_default()
            .push(t);
    }
    let mut waits_by_lane: BTreeMap<u32, Vec<&WaitRec>> = BTreeMap::new();
    for w in waits {
        waits_by_lane
            .entry(lanes.lane_of(w.thread))
            .or_default()
            .push(w);
    }
    let mut out = HashMap::with_capacity(takes.len());
    for (&lane, lane_takes) in &takes_by_lane {
        let Some(lane_waits) = waits_by_lane.get(&lane) else {
            continue;
        };
        if !lanes.is_shared(lane) {
            let mut wp = 0usize;
            let mut last_wait_k = None;
            for &t in lane_takes {
                while wp < lane_waits.len() && lane_waits[wp].k <= t.k {
                    last_wait_k = Some(lane_waits[wp].k);
                    wp += 1;
                }
                if let Some(wk) = last_wait_k {
                    out.insert(t.k, wk);
                }
            }
            continue;
        }
        let matched = match_shared_lane_takes(lane_waits, lane_takes);
        for (pos, group) in matched.into_iter().enumerate() {
            let wk = lane_waits[pos].k;
            for t in group {
                out.insert(t.k, wk);
            }
        }
    }
    out
}

/// Match each take on a shared wait-set lane to the position in `lane_waits`
/// that reported its entity ready, in O(W + T) amortized time.
fn match_shared_lane_takes<'a>(
    lane_waits: &[&WaitRec],
    lane_takes: &[&'a TakeRec],
) -> Vec<Vec<&'a TakeRec>> {
    let mut matched_takes: Vec<Vec<&'a TakeRec>> = vec![Vec::new(); lane_waits.len()];
    let mut unmatched_ready: Vec<HashSet<EntityId>> = lane_waits
        .iter()
        .map(|w| w.ready.iter().copied().collect())
        .collect();
    let ready_sets: Vec<HashSet<EntityId>> = unmatched_ready.clone();
    let mut last_matched_by_thread_entity: HashMap<(u32, EntityId), usize> = HashMap::new();
    let mut ready_waits_by_entity: HashMap<EntityId, VecDeque<usize>> = HashMap::new();
    let mut last_wait_of_thread: HashMap<u32, usize> = HashMap::new();
    let mut wp = 0usize;

    // Per thread, the entities it took since its latest wait on this lane.
    let mut took_since_wait: HashMap<u32, HashSet<EntityId>> = HashMap::new();
    // owner_delivery[(p, entity)]: lane_takes index of the first successful
    // take of entity by the thread that owns lane wait p, after wait p and
    // before that thread's next wait.
    let mut owner_delivery: HashMap<(usize, EntityId), usize> = HashMap::new();
    {
        let mut latest_wait_of: HashMap<u32, usize> = HashMap::new();
        let mut wi = 0usize;
        for (i, &t) in lane_takes.iter().enumerate() {
            while wi < lane_waits.len() && lane_waits[wi].k <= t.k {
                latest_wait_of.insert(lane_waits[wi].thread, wi);
                wi += 1;
            }
            if t.taken {
                if let Some(&p) = latest_wait_of.get(&t.thread) {
                    owner_delivery.entry((p, t.entity)).or_insert(i);
                }
            }
        }
    }

    for (idx, &t) in lane_takes.iter().enumerate() {
        while wp < lane_waits.len() && lane_waits[wp].k <= t.k {
            last_wait_of_thread.insert(lane_waits[wp].thread, wp);
            took_since_wait.remove(&lane_waits[wp].thread);
            for &entity in &ready_sets[wp] {
                ready_waits_by_entity
                    .entry(entity)
                    .or_default()
                    .push_back(wp);
            }
            wp += 1;
        }
        // Priority:
        // 1. This thread's most recent wait if it still has an unmatched ready
        //    entry for `t.entity`.
        // 2. Otherwise, any earlier wait on the shared lane that still has an
        //    unmatched ready entry for t.entity (a sibling worker leftover
        //    ready entity taken without this thread calling rmw_wait again). A
        //    drain take consumed by the same callback without returning to
        //    rmw_wait is retired at runtime by Gate::take_turn_for.
        // 3. A subsequent take on the same entity from the wait this thread
        //    most recently matched for it.
        // 4. Fallback to this thread's most recent wait.
        let own_unmatched = last_wait_of_thread
            .get(&t.thread)
            .copied()
            .filter(|&p| unmatched_ready[p].contains(&t.entity));
        let chosen = own_unmatched
            .or_else(|| {
                let q = ready_waits_by_entity.get_mut(&t.entity)?;
                // An empty take does not claim a sibling wait whose owner has
                // not taken t.entity since that wait and takes t.entity
                // successfully before its next wait: that later take is the
                // sibling's own delivery, and binding the empty take here
                // would put both in one window, where push_window_units keeps
                // only the empty take. A take of another entity by the owner
                // does not end the reservation. Reserved waits stay queued, in
                // order, for their owner.
                let mut reserved: Vec<usize> = Vec::new();
                let mut found = None;
                while let Some(p) = q.pop_front() {
                    if !unmatched_ready[p].contains(&t.entity) {
                        continue;
                    }
                    let owner = lane_waits[p].thread;
                    let owner_delivers_later = !t.taken
                        && owner != t.thread
                        && !took_since_wait
                            .get(&owner)
                            .is_some_and(|entities| entities.contains(&t.entity))
                        && owner_delivery.get(&(p, t.entity)).is_some_and(|&j| j > idx);
                    if owner_delivers_later {
                        reserved.push(p);
                        continue;
                    }
                    found = Some(p);
                    break;
                }
                for p in reserved.into_iter().rev() {
                    q.push_front(p);
                }
                found
            })
            .or_else(|| {
                last_matched_by_thread_entity
                    .get(&(t.thread, t.entity))
                    .copied()
            })
            .or_else(|| last_wait_of_thread.get(&t.thread).copied());
        if let Some(p) = chosen {
            unmatched_ready[p].remove(&t.entity);
            last_matched_by_thread_entity.insert((t.thread, t.entity), p);
            matched_takes[p].push(t);
        }
        took_since_wait
            .entry(t.thread)
            .or_default()
            .insert(t.entity);
    }
    matched_takes
}

struct SharedKeyCtx<'a> {
    clock_take_ks: &'a [u64],
    wait_outputs: &'a HashMap<u64, u64>,
    guards: &'a HashSet<EntityId>,
    mutex_entities: &'a HashSet<EntityId>,
    timer_mutex_entities: &'a HashMap<usize, Vec<EntityId>>,
    prev_drain_take_k: &'a HashMap<u64, u64>,
}

impl Schedule {
    /// Build the schedule from the recorded waits and takes (each in `k`
    /// order). `clock_subs` are the `/clock` subscriptions.
    #[cfg(test)]
    pub(crate) fn build(
        waits: &[WaitRec],
        takes: &[TakeRec],
        clock_subs: &HashSet<EntityId>,
    ) -> Schedule {
        Self::build_with_lanes(
            waits,
            takes,
            clock_subs,
            &HashSet::new(),
            &LaneMap::default(),
            &HashMap::new(),
        )
    }

    /// Build the schedule with shared wait-set lane grouping.
    ///
    /// Single-threaded lanes use the exact per-thread windowing algorithm.
    /// Shared wait-set lanes (`rclcpp::MultiThreadedExecutor`) merge sibling
    /// worker threads into one lane, match takes to the wait that reported
    /// their entity ready across sibling threads, elide a 0-take 0-output
    /// sibling wait only when it is an infinite-timeout `RMW_RET_OK` wait
    /// (`timeout_ns < 0`) omitting a busy sibling's locked callback-group
    /// entity and that entity's next re-attach proves an overdue timer
    /// (`timeout_ns == 0` or a wait output), preserve all finite-timeout
    /// (`timeout_ns >= 0`), `RMW_RET_TIMEOUT`, and independent-group timer
    /// boundaries, split timer-and-take windows so a sibling worker's
    /// `rcl_wait_set_clear` cannot wipe a leftover ready subscription while
    /// the timer runs (keeping continuation unit keys before any intervening
    /// `/clock` tick so `rcl_wait` does not fire a newly due timer ahead of
    /// the recorded subscription), strip untaken non-guard entities from
    /// shared-lane units, and order single-take units by take `k` when no
    /// `/clock` take or wait-segment output intervenes.
    ///
    /// `wait_outputs` maps each recorded `WaitRec.k` that emitted at least
    /// one output before its thread's next wait or take to the maximum
    /// `OutputRec.k` emitted in that wait segment.
    pub(crate) fn build_with_lanes(
        waits: &[WaitRec],
        takes: &[TakeRec],
        clock_subs: &HashSet<EntityId>,
        guards: &HashSet<EntityId>,
        lanes: &LaneMap,
        wait_outputs: &HashMap<u64, u64>,
    ) -> Schedule {
        let mut s = Schedule {
            windows: waits.to_vec(),
            ..Schedule::default()
        };
        let mut takes_by_lane: BTreeMap<u32, Vec<&TakeRec>> = BTreeMap::new();
        let mut clock_take_ks: Vec<u64> = Vec::new();
        for t in takes {
            takes_by_lane
                .entry(lanes.lane_of(t.thread))
                .or_default()
                .push(t);
            if t.taken && clock_subs.contains(&t.entity) {
                clock_take_ks.push(t.k);
            }
        }
        let mut windows_by_lane: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for (i, w) in s.windows.iter().enumerate() {
            windows_by_lane
                .entry(lanes.lane_of(w.thread))
                .or_default()
                .push(i);
        }
        let mut units = Vec::new();
        for (&lane, idxs) in &windows_by_lane {
            let lane_takes = takes_by_lane.get(&lane).map(Vec::as_slice).unwrap_or(&[]);
            if !lanes.is_shared(lane) {
                let mut tp = 0usize;
                for (n, &wi) in idxs.iter().enumerate() {
                    let w = &s.windows[wi];
                    let end_k = idxs
                        .get(n + 1)
                        .map(|&next| s.windows[next].k)
                        .unwrap_or(u64::MAX);
                    while tp < lane_takes.len() && lane_takes[tp].k < w.k {
                        tp += 1;
                    }
                    let start = tp;
                    while tp < lane_takes.len() && lane_takes[tp].k < end_k {
                        tp += 1;
                    }
                    let in_window = &lane_takes[start..tp];
                    Self::push_window_units(
                        &mut s, &mut units, lane, wi, in_window, clock_subs, None,
                    );
                }
                continue;
            }

            let lane_waits: Vec<&WaitRec> = idxs.iter().map(|&wi| &s.windows[wi]).collect();
            let matched_takes = match_shared_lane_takes(&lane_waits, lane_takes);

            // Identify 0-take, 0-output sibling waits that occurred while
            // another worker held a MutuallyExclusive callback group locked
            // (so `rclcpp::collect_entities` omitted that busy group's entity
            // from `w.attached`) AND where the recording provides positive
            // RMW-level evidence both that:
            //   1. `w` itself had no wall/steady timer armed and no timer
            //      already overdue on entry (`w.ret == RMW_RET_OK &&
            //      w.timeout_ns < 0`, i.e. infinite timeout; `rcl_wait`
            //      passes `timeout_ns >= 0` whenever any wall/steady timer is
            //      armed or any timer is already due), AND
            //   2. a timer in that locked group was overdue when the omitted
            //      entity was next re-attached (`timeout_ns == 0` or a
            //      recorded wait output on the re-attach wait).
            //
            // In the same pass, record non-guard entities observed omitted
            // during a sibling's busy span so `Gate` can hand off the replay
            // token per unit as soon as `can_be_taken_from` unlocks and
            // re-attaches the entity on a sibling wait.
            //
            // All finite-timeout (`timeout_ns >= 0`), `RMW_RET_TIMEOUT`,
            // full-attached, and non-overdue independent-group waits are
            // preserved. Runs in O(W + T).
            #[derive(Clone, Copy)]
            enum BusySpan {
                Take(EntityId),
                Wait(usize, usize),
            }
            let mut active_busy: HashMap<u32, BusySpan> = HashMap::new();
            let mut candidate_omitted: Vec<Vec<EntityId>> = vec![Vec::new(); idxs.len()];
            let mut timer_mutex_entities: HashMap<usize, Vec<EntityId>> = HashMap::new();
            let mut tp = 0usize;

            for (pos, &wi) in idxs.iter().enumerate() {
                let w = &s.windows[wi];
                while tp < lane_takes.len() && lane_takes[tp].k < w.k {
                    let t = lane_takes[tp];
                    active_busy.insert(t.thread, BusySpan::Take(t.entity));
                    tp += 1;
                }
                active_busy.remove(&w.thread);
                let in_window = &matched_takes[pos];
                let has_wait_output = wait_outputs.contains_key(&w.k);
                let infinite_ok_wake = w.ret == RMW_RET_OK && w.timeout_ns < 0;
                let record_elide = in_window.is_empty() && !has_wait_output && infinite_ok_wake;
                if !active_busy.is_empty() {
                    let omitted = &mut candidate_omitted[pos];
                    for span in active_busy.values() {
                        match *span {
                            BusySpan::Take(busy_entity) => {
                                if !guards.contains(&busy_entity)
                                    && !w.attached.contains(&busy_entity)
                                {
                                    s.mutex_entities
                                        .entry(lane)
                                        .or_default()
                                        .insert(busy_entity);
                                    if record_elide {
                                        omitted.push(busy_entity);
                                    }
                                }
                            }
                            BusySpan::Wait(prev_pos, prev_wi) => {
                                let prev_w = &s.windows[prev_wi];
                                // When prev_wi also has matched takes (e.g. a
                                // timer in group A followed by a subscription
                                // in group B), only sibling waits that ran
                                // BEFORE prev_wi's timer output prove that the
                                // timer callback itself locked the omitted
                                // entity; a later sibling wait may be observing
                                // group B's lock before its take is recorded.
                                // Require prev_wi to be the sole busy sibling
                                // so an omission caused by a third worker's
                                // callback group is never attributed to this
                                // timer unit.
                                let during_timer = active_busy.len() == 1
                                    && (matched_takes[prev_pos].is_empty()
                                        || wait_outputs
                                            .get(&prev_w.k)
                                            .is_some_and(|&max_out_k| w.k < max_out_k));
                                for &e in &prev_w.attached {
                                    if !guards.contains(&e) && !w.attached.contains(&e) {
                                        s.mutex_entities.entry(lane).or_default().insert(e);
                                        if during_timer {
                                            let entry =
                                                timer_mutex_entities.entry(prev_wi).or_default();
                                            if !entry.contains(&e) {
                                                entry.push(e);
                                            }
                                        }
                                        if record_elide {
                                            omitted.push(e);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if has_wait_output {
                    active_busy.insert(w.thread, BusySpan::Wait(pos, wi));
                } else if let Some(first_own_take) = in_window.iter().find(|t| t.thread == w.thread)
                {
                    active_busy.insert(w.thread, BusySpan::Take(first_own_take.entity));
                }
            }

            let mut elide = vec![false; idxs.len()];
            let mut next_attach_overdue: HashMap<EntityId, bool> = HashMap::new();
            for pos in (0..idxs.len()).rev() {
                let w = &s.windows[idxs[pos]];
                if !candidate_omitted[pos].is_empty()
                    && candidate_omitted[pos]
                        .iter()
                        .any(|e| next_attach_overdue.get(e).copied().unwrap_or(false))
                {
                    elide[pos] = true;
                }
                let overdue = w.timeout_ns == 0 || wait_outputs.contains_key(&w.k);
                for &e in &w.attached {
                    next_attach_overdue.insert(e, overdue);
                }
            }

            let mut prev_drain_take_k: HashMap<u64, u64> = HashMap::new();
            let mut last_take_on_thread_entity: HashMap<(u32, EntityId), (u64, Option<usize>)> =
                HashMap::new();
            let mut last_wait_for_thread: HashMap<u32, usize> = HashMap::new();
            let mut dwp = 0usize;
            for &t in lane_takes {
                while dwp < lane_waits.len() && lane_waits[dwp].k <= t.k {
                    last_wait_for_thread.insert(lane_waits[dwp].thread, dwp);
                    dwp += 1;
                }
                let cur_wait = last_wait_for_thread.get(&t.thread).copied();
                if let Some((prev_k, prev_wait)) =
                    last_take_on_thread_entity.insert((t.thread, t.entity), (t.k, cur_wait))
                {
                    if prev_wait == cur_wait {
                        prev_drain_take_k.insert(t.k, prev_k);
                    }
                }
            }
            let lane_mutex = s.mutex_entities.get(&lane).cloned().unwrap_or_default();
            let ctx = SharedKeyCtx {
                clock_take_ks: &clock_take_ks,
                wait_outputs,
                guards,
                mutex_entities: &lane_mutex,
                timer_mutex_entities: &timer_mutex_entities,
                prev_drain_take_k: &prev_drain_take_k,
            };
            for (pos, &wi) in idxs.iter().enumerate() {
                if elide[pos] {
                    continue;
                }
                let in_window = &matched_takes[pos];
                Self::push_window_units(
                    &mut s,
                    &mut units,
                    lane,
                    wi,
                    in_window,
                    clock_subs,
                    Some(&ctx),
                );
            }
        }
        units.sort_by_key(|u| (u.key, !u.first, u.window));
        s.units = units;
        s
    }

    fn push_window_units(
        s: &mut Schedule,
        units: &mut Vec<Unit>,
        lane: u32,
        wi: usize,
        in_window: &[&TakeRec],
        clock_subs: &HashSet<EntityId>,
        shared_key_ctx: Option<&SharedKeyCtx<'_>>,
    ) {
        let w = &s.windows[wi];
        let mut push = |key: u64,
                        first: bool,
                        ready: Vec<EntityId>,
                        ret: i32,
                        locked_entities: Vec<EntityId>,
                        retire_on_take: Option<(u64, EntityId)>| {
            let retire_on_take = retire_on_take.filter(|&(tk, ent)| {
                shared_key_ctx.is_some_and(|ctx| {
                    ret == RMW_RET_OK
                        && key <= tk
                        && ready.contains(&ent)
                        && ready.iter().all(|e| *e == ent || ctx.guards.contains(e))
                })
            });
            units.push(Unit {
                key,
                thread: lane,
                window: wi,
                first,
                ret,
                ready,
                locked_entities,
                retire_on_take,
            })
        };
        if w.ret != RMW_RET_OK || w.ready.is_empty() {
            let timer_locked = shared_key_ctx
                .and_then(|ctx| ctx.timer_mutex_entities.get(&wi).cloned())
                .unwrap_or_default();
            push(w.k, true, w.ready.clone(), w.ret, timer_locked, None);
            return;
        }
        let clock_split_hazard = in_window.iter().enumerate().any(|(i, t)| {
            t.taken
                && clock_subs.contains(&t.entity)
                && in_window[i + 1..]
                    .iter()
                    .any(|later| later.entity != t.entity)
        });
        if clock_split_hazard {
            s.set_served_windows += 1;
            let locked = shared_key_ctx
                .map(|ctx| {
                    w.ready
                        .iter()
                        .copied()
                        .filter(|e| ctx.mutex_entities.contains(e))
                        .collect()
                })
                .unwrap_or_default();
            push(w.k, true, w.ready.clone(), w.ret, locked, None);
            return;
        }
        // The distinct ready entities taken from, in take order.
        let mut order: Vec<(EntityId, u64)> = Vec::new();
        for t in in_window {
            if w.ready.contains(&t.entity) && !order.iter().any(|(e, _)| *e == t.entity) {
                order.push((t.entity, t.k));
            }
        }
        let rest: Vec<EntityId> = w
            .ready
            .iter()
            .copied()
            .filter(|e| {
                !order.iter().any(|(o, _)| o == e)
                    && shared_key_ctx.is_none_or(|ctx| ctx.guards.contains(e))
            })
            .collect();
        // Pinning a subscription unit earlier than a prior take on the same
        // entity would block that prior take in `take_turn_for` behind this
        // unit before a batch/drain callback can reach `take_k` to retire it,
        // allowing a sibling worker to dequeue `take_k` out of the batch.
        let blocked_by_prior_take = |take_k: u64, pinned_k: u64| -> bool {
            shared_key_ctx.is_some_and(|ctx| {
                ctx.prev_drain_take_k
                    .get(&take_k)
                    .is_some_and(|&prev_k| prev_k > pinned_k)
            })
        };
        let timer_first = shared_key_ctx.is_some_and(|ctx| {
            !order.is_empty() && (ctx.wait_outputs.contains_key(&w.k) || w.timeout_ns == 0)
        });
        if timer_first {
            // On a shared wait set, rclcpp::Executor checks timers before
            // subscriptions and locks the MutuallyExclusive callback group
            // before releasing wait_mutex_. Leaving a ready subscription in
            // wait_set_ while the timer runs lets a sibling worker clear
            // wait_set_ via rcl_wait_set_clear() and drop that take forever.
            // Serve the timer check first (guards only), then each taken
            // entity on its own unit.
            //
            // If a /clock take landed between prev_k (starting at w.k) and a
            // continuation's take_k, pin that continuation unit's key to
            // (clock_k - 1).max(prev_k) so its extra rmw_wait return runs
            // BEFORE /clock advances ROS time (preventing rcl_wait from firing
            // a newly due timer ahead of the recorded subscription) without
            // jumping ahead of earlier sibling units; take_turn_for(take_k)
            // still runs /clock before the subscription callback executes.
            let ctx = shared_key_ctx.expect("timer_first requires shared_key_ctx");
            s.split_windows += 1;
            let timer_locked = ctx
                .timer_mutex_entities
                .get(&wi)
                .cloned()
                .unwrap_or_default();
            push(w.k, true, rest, w.ret, timer_locked, None);
            let mut prev_k = w.k;
            for (entity, take_k) in &order {
                let idx = ctx.clock_take_ks.partition_point(|&ck| ck <= prev_k);
                let unit_key = match ctx.clock_take_ks.get(idx).copied() {
                    Some(ck) if ck < *take_k => {
                        let pinned = ck.saturating_sub(1).max(prev_k);
                        if blocked_by_prior_take(*take_k, pinned) {
                            *take_k
                        } else {
                            pinned
                        }
                    }
                    _ => *take_k,
                };
                let sub_locked = if ctx.mutex_entities.contains(entity) {
                    vec![*entity]
                } else {
                    Vec::new()
                };
                push(
                    unit_key,
                    false,
                    vec![*entity],
                    w.ret,
                    sub_locked,
                    Some((*take_k, *entity)),
                );
                prev_k = *take_k;
            }
            return;
        }
        let first_key = |take_k: u64| -> u64 {
            if let Some(ctx) = shared_key_ctx {
                let idx = ctx.clock_take_ks.partition_point(|&ck| ck <= w.k);
                let clock_between = ctx.clock_take_ks.get(idx).is_some_and(|&ck| ck < take_k);
                if !clock_between && !ctx.wait_outputs.contains_key(&w.k) {
                    return take_k;
                }
            }
            w.k
        };
        if order.len() <= 1 {
            if let (Some(&(entity, tk)), Some(ctx)) = (order.first(), shared_key_ctx) {
                let raw_key = first_key(tk);
                if raw_key < tk && blocked_by_prior_take(tk, raw_key) {
                    let sub_locked = if ctx.mutex_entities.contains(&entity) {
                        vec![entity]
                    } else {
                        Vec::new()
                    };
                    if !rest.is_empty() {
                        s.split_windows += 1;
                        let timer_locked = ctx
                            .timer_mutex_entities
                            .get(&wi)
                            .cloned()
                            .unwrap_or_default();
                        push(w.k, true, rest, w.ret, timer_locked, None);
                        push(
                            tk,
                            false,
                            vec![entity],
                            w.ret,
                            sub_locked,
                            Some((tk, entity)),
                        );
                    } else {
                        push(
                            tk,
                            true,
                            vec![entity],
                            w.ret,
                            sub_locked,
                            Some((tk, entity)),
                        );
                    }
                    return;
                }
            }
            let key = order.first().map_or(w.k, |&(_, tk)| first_key(tk));
            let (ready, locked) = if let Some(ctx) = shared_key_ctx {
                let mut r: Vec<EntityId> = order.iter().map(|(e, _)| *e).collect();
                r.extend_from_slice(&rest);
                let locked = if let Some(&(entity, _)) = order.first() {
                    if ctx.mutex_entities.contains(&entity) {
                        vec![entity]
                    } else {
                        Vec::new()
                    }
                } else {
                    ctx.timer_mutex_entities
                        .get(&wi)
                        .cloned()
                        .unwrap_or_default()
                };
                (r, locked)
            } else {
                (w.ready.clone(), Vec::new())
            };
            let retire = order.first().map(|&(e, tk)| (tk, e));
            push(key, true, ready, w.ret, locked, retire);
            return;
        }
        s.split_windows += 1;
        let first_idx = order.iter().position(|&(_, tk)| {
            let raw = first_key(tk);
            raw >= tk || !blocked_by_prior_take(tk, raw)
        });
        let guard_split = first_idx.is_none() && !rest.is_empty() && shared_key_ctx.is_some();
        if guard_split {
            let ctx = shared_key_ctx.expect("guard_split requires shared_key_ctx");
            let timer_locked = ctx
                .timer_mutex_entities
                .get(&wi)
                .cloned()
                .unwrap_or_default();
            push(w.k, true, rest.clone(), w.ret, timer_locked, None);
        }
        let last = order.len() - 1;
        for (i, (entity, take_k)) in order.iter().enumerate() {
            let mut ready = vec![*entity];
            if !guard_split && i == last {
                ready.extend_from_slice(&rest);
            }
            let locked = shared_key_ctx
                .filter(|ctx| ctx.mutex_entities.contains(entity))
                .map(|_| vec![*entity])
                .unwrap_or_default();
            let is_first = match first_idx {
                Some(fi) => i == fi,
                None => !guard_split && i == 0,
            };
            let key = if first_idx == Some(i) {
                first_key(*take_k)
            } else {
                *take_k
            };
            push(
                key,
                is_first,
                ready,
                w.ret,
                locked,
                Some((*take_k, *entity)),
            );
        }
    }
}

/// What a waiting thread is told.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Turn {
    /// Serve the unit at this index of [`Schedule::units`].
    Serve(usize),
    /// A sibling thread on the same shared wait-set lane currently holds the
    /// token or is waiting in `take_turn`. Return `RMW_RET_TIMEOUT` so rclcpp
    /// releases `wait_mutex_` and the sibling can re-enter `rmw_wait`.
    YieldSibling,
    /// This thread has no recorded window left (others may).
    NoMore,
    /// The recorded schedule is fully served and no thread holds the token
    /// or waits for a take's turn: every served unit's callbacks are done.
    Exhausted,
}

/// The token holder at a watchdog report.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Stall {
    /// The recorded lane holding the token, or the owner of the head unit
    /// when no thread holds it.
    pub holder_thread: u32,
    /// The unit the holder was last served (or the head unit).
    pub unit: usize,
    pub waiting_thread: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Holder {
    live_thread: u32,
    lane: u32,
    unit: usize,
    /// Non-guard entities proven to belong to a `MutuallyExclusive` callback
    /// group locked by this hold. If a sibling worker enters `rmw_wait` on the
    /// same shared lane with any of these entities attached, the holder's
    /// callback has already returned and set `can_be_taken_from = true`.
    locked_entities: Vec<EntityId>,
    /// Candidate non-guard entities attached on the holder's wait (or taken by
    /// the holder) that a sibling wait has observed omitted during this hold.
    observed_omitted: Vec<EntityId>,
    /// Non-guard entities attached when this hold began, used to detect
    /// runtime omissions on sibling waits.
    candidate_entities: Vec<EntityId>,
}

struct TokenState {
    next: usize,
    holder: Option<Holder>,
    remaining: HashMap<u32, usize>,
    /// Waiting takes as `(order_key, lane, live_thread, entity)`.
    waiting_takes: BTreeSet<(u64, u32, u32, EntityId)>,
    /// Entities retired at runtime by [`Gate::take_turn_for`] on unserved units
    /// (keyed by local unit index). Guard-bearing remainders move off the main
    /// cursor into `deferred_guards` so no cross-lane wait or take can stall
    /// behind them while the owning lane finishes its drain callback.
    retired_entities: HashMap<usize, EntityId>,
    /// Per-lane guard-only remainders of retired guard-bearing units waiting
    /// for their lane's next `rmw_wait`.
    deferred_guards: HashMap<u32, VecDeque<usize>>,
    /// Total queued entries across `deferred_guards`.
    deferred_guard_count: usize,
    /// The schedule is used up and the last holder stalled (reported once).
    stalled_at_end: bool,
    /// The schedule is used up and a thread still holds the token: since
    /// when, and the work counter then.
    end_watch: Option<(Instant, u64)>,
    /// A sibling thread yielded because another worker on the same shared wait
    /// set held the token: since when, and the progress counter then.
    sibling_watch: Option<(Instant, u64)>,
    sibling_stalled: bool,
}

/// The token and the unit cursor.
pub(crate) struct Gate {
    units_thread: Vec<u32>,
    units_key: Vec<u64>,
    units_locked: Vec<Vec<EntityId>>,
    units_has_guards: Vec<bool>,
    /// O(1) lookup from `(lane, take_k, entity)` to the local unit index that
    /// [`Gate::take_turn_for`] retires when a drain callback consumes that take
    /// directly without returning to `rmw_wait`.
    retire_index: HashMap<(u32, u64, EntityId), usize>,
    mutex_entities: HashMap<u32, HashSet<EntityId>>,
    state: Mutex<TokenState>,
    cv: Condvar,
    /// Bumped on every rmw event of the replaying process: the watchdog's
    /// "no progress" is this counter standing still.
    progress: AtomicU64,
    /// Bumped on every take, output and graph query (not on waits): once the
    /// schedule is used up, idle threads keep waiting, so the last holder's
    /// stall is this counter standing still.
    work: AtomicU64,
}

impl Gate {
    pub(crate) fn new(schedule: &Schedule) -> Gate {
        let mut remaining: HashMap<u32, usize> = HashMap::new();
        let mut retire_index: HashMap<(u32, u64, EntityId), usize> = HashMap::new();
        for (idx, u) in schedule.units.iter().enumerate() {
            *remaining.entry(u.thread).or_default() += 1;
            if let Some((tk, ent)) = u.retire_on_take {
                retire_index.insert((u.thread, tk, ent), idx);
            }
        }
        Gate {
            units_thread: schedule.units.iter().map(|u| u.thread).collect(),
            units_key: schedule.units.iter().map(|u| u.key).collect(),
            units_locked: schedule
                .units
                .iter()
                .map(|u| u.locked_entities.clone())
                .collect(),
            units_has_guards: schedule.units.iter().map(|u| u.ready.len() > 1).collect(),
            retire_index,
            mutex_entities: schedule.mutex_entities.clone(),
            state: Mutex::new(TokenState {
                next: 0,
                holder: None,
                remaining,
                waiting_takes: BTreeSet::new(),
                retired_entities: HashMap::new(),
                deferred_guards: HashMap::new(),
                deferred_guard_count: 0,
                stalled_at_end: false,
                end_watch: None,
                sibling_watch: None,
                sibling_stalled: false,
            }),
            cv: Condvar::new(),
            progress: AtomicU64::new(0),
            work: AtomicU64::new(0),
        }
    }

    /// If `take_turn_for` already retired a consumed subscription from local
    /// unit `idx` while preserving its ready guard(s), returns that entity so
    /// the caller omits it when populating the wait set.
    pub(crate) fn retired_entity(&self, idx: usize) -> Option<EntityId> {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .retired_entities
            .get(&idx)
            .copied()
    }

    /// Advance `st.next` past any retired units once no thread holds the token,
    /// moving guard-bearing remainders into `st.deferred_guards` so other
    /// lanes' waits and takes never stall behind them while the owning lane
    /// finishes its drain. Leaving `st.next` untouched while `st.holder` is
    /// occupied preserves the `st.next == idx + 1` invariant for `give_back_for`.
    fn skip_retired(&self, st: &mut TokenState) {
        if st.holder.is_some() {
            return;
        }
        while st.next < self.units_thread.len() && st.retired_entities.contains_key(&st.next) {
            let idx = st.next;
            let u_lane = self.units_thread[idx];
            st.next += 1;
            if self.units_has_guards[idx] {
                st.deferred_guards.entry(u_lane).or_default().push_back(idx);
                st.deferred_guard_count += 1;
            } else if let Some(r) = st.remaining.get_mut(&u_lane) {
                *r = r.saturating_sub(1);
            }
        }
    }

    /// Resolve the `(holder_thread, unit)` pair to attribute a watchdog stall to.
    fn stall_target(&self, st: &TokenState, fallback_lane: u32) -> (u32, usize) {
        if let Some(h) = &st.holder {
            return (h.lane, h.unit);
        }
        if let Some(&t) = self.units_thread.get(st.next) {
            return (t, st.next);
        }
        if let Some((&d_lane, &d_idx)) = st
            .deferred_guards
            .iter()
            .filter_map(|(l, q)| q.front().map(|i| (l, i)))
            .min_by_key(|&(_, &i)| i)
        {
            return (d_lane, d_idx);
        }
        let last = self.units_thread.len().saturating_sub(1);
        (
            self.units_thread
                .get(last)
                .copied()
                .unwrap_or(fallback_lane),
            last,
        )
    }

    /// Record rmw progress (a wait).
    #[cfg(test)]
    pub(crate) fn note_progress(&self) {
        self.progress.fetch_add(1, Ordering::Relaxed);
    }

    /// Record rmw work (a take, an output or a graph query): progress too.
    pub(crate) fn note_work(&self) {
        self.work.fetch_add(1, Ordering::Relaxed);
        self.progress.fetch_add(1, Ordering::Relaxed);
    }

    /// The number of units served (or fully retired) so far.
    pub(crate) fn served(&self) -> usize {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.next.saturating_sub(st.deferred_guard_count)
    }

    /// Single-thread convenience wrapper for unit tests where `live == lane`.
    #[cfg(test)]
    pub(crate) fn take_turn(&self, thread: u32, k: u64, on_stall: impl FnMut(Stall)) {
        self.take_turn_for(thread, thread, k, EntityId::MAX, on_stall);
    }

    /// Block until the served take with order key `k` on live thread `live`
    /// (in recorded lane `lane`) may run (see "Takes in order across threads"),
    /// then hold the token. Releases the token first if `live` holds it.
    /// `on_stall` is called once per stall that lasts [`WATCHDOG`] with no
    /// progress; the take then runs.
    pub(crate) fn take_turn_for(
        &self,
        live: u32,
        lane: u32,
        k: u64,
        entity: EntityId,
        mut on_stall: impl FnMut(Stall),
    ) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if matches!(st.holder, Some(ref h) if h.live_thread == live) {
            st.holder = None;
            st.sibling_watch = None;
            st.sibling_stalled = false;
            self.cv.notify_all();
        }
        let entry = (k, lane, live, entity);
        st.waiting_takes.insert(entry);
        // Entering `rmw_take` for `(lane, k, entity)` while its delivery unit
        // is still unserved proves a drain callback took directly without
        // returning to `rmw_wait`. Retire it immediately before parking so
        // earlier cross-lane waits and takes (such as `/clock`) never stall
        // behind the unit, even when its key was pinned earlier than `k`.
        if let Some(&idx) = self.retire_index.get(&(lane, k, entity)) {
            if idx >= st.next && !st.retired_entities.contains_key(&idx) {
                st.retired_entities.insert(idx, entity);
                self.skip_retired(&mut st);
                self.progress.fetch_add(1, Ordering::Relaxed);
                self.cv.notify_all();
            }
        }
        let mut last_progress = self.progress.load(Ordering::Relaxed);
        let mut since = Instant::now();
        loop {
            self.skip_retired(&mut st);
            let units_before = st.next < self.units_key.len() && self.units_key[st.next] < k;
            let takes_before = st
                .waiting_takes
                .first()
                .is_some_and(|&(first_k, _, _, _)| first_k < k);
            if st.holder.is_none() && !units_before && !takes_before {
                break;
            }
            let (guard, _) = self
                .cv
                .wait_timeout(st, Duration::from_millis(100))
                .unwrap_or_else(|e| e.into_inner());
            st = guard;
            let now_progress = self.progress.load(Ordering::Relaxed);
            if now_progress != last_progress {
                last_progress = now_progress;
                since = Instant::now();
            } else if since.elapsed() >= WATCHDOG {
                let (holder_thread, unit) = self.stall_target(&st, lane);
                st.waiting_takes.remove(&entry);
                self.cv.notify_all();
                drop(st);
                on_stall(Stall {
                    holder_thread,
                    unit,
                    waiting_thread: lane,
                });
                return;
            }
        }
        st.waiting_takes.remove(&entry);
        let locked_entities = self
            .mutex_entities
            .get(&lane)
            .filter(|set| set.contains(&entity))
            .map(|_| vec![entity])
            .unwrap_or_default();
        st.holder = Some(Holder {
            live_thread: live,
            lane,
            unit: st.next.saturating_sub(1),
            locked_entities,
            observed_omitted: Vec::new(),
            candidate_entities: vec![entity],
        });
        st.sibling_watch = None;
        st.sibling_stalled = false;
        self.progress.fetch_add(1, Ordering::Relaxed);
        self.cv.notify_all();
    }

    #[cfg(test)]
    pub(crate) fn give_back(&self, thread: u32, idx: usize) {
        self.give_back_for(thread, thread, idx);
    }

    /// Undo the [`Turn::Serve`] of unit `idx` to live thread `live` (in lane
    /// `lane`): the unit is the next one again, still `lane`'s, and the token
    /// is free.
    pub(crate) fn give_back_for(&self, live: u32, lane: u32, idx: usize) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let matches_holder = st
            .holder
            .as_ref()
            .is_some_and(|h| h.live_thread == live && h.lane == lane && h.unit == idx);
        if !matches_holder {
            debug_assert!(matches_holder);
            return;
        }
        if st.retired_entities.contains_key(&idx) {
            st.deferred_guards.entry(lane).or_default().push_front(idx);
            st.deferred_guard_count += 1;
        } else {
            debug_assert_eq!(st.next, idx + 1);
            if st.next != idx + 1 {
                return;
            }
            st.next = idx;
        }
        st.holder = None;
        st.sibling_watch = None;
        st.sibling_stalled = false;
        *st.remaining.entry(lane).or_default() += 1;
        self.cv.notify_all();
    }

    #[cfg(test)]
    pub(crate) fn wait_turn(&self, thread: u32, on_stall: impl FnMut(Stall)) -> Turn {
        self.wait_turn_for(thread, thread, on_stall)
    }

    #[cfg(test)]
    pub(crate) fn wait_turn_for(&self, live: u32, lane: u32, on_stall: impl FnMut(Stall)) -> Turn {
        self.wait_turn_for_attached(live, lane, &[], on_stall)
    }

    /// Block until it is `lane`'s turn. Releases the token if `live` holds it
    /// (it is back in `rmw_wait`). On a shared wait set where a sibling thread
    /// of `lane` still holds the token, first checks whether `attached`
    /// re-attaches a non-guard entity that the holder's `MutuallyExclusive`
    /// callback group had locked (proving the holder's callback has already
    /// returned and unlocked `can_be_taken_from = true`, so this sibling can
    /// safely hand off the token and wait in order instead of returning a
    /// premature `RMW_RET_TIMEOUT` that could fire a timer in `rcl_wait`).
    /// Otherwise returns [`Turn::YieldSibling`] immediately so rclcpp's
    /// `wait_mutex_` is released for the sibling. `on_stall` is called once
    /// per stall that lasts [`WATCHDOG`] with no progress.
    pub(crate) fn wait_turn_for_attached(
        &self,
        live: u32,
        lane: u32,
        attached: &[EntityId],
        mut on_stall: impl FnMut(Stall),
    ) -> Turn {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if matches!(st.holder, Some(ref h) if h.live_thread == live) {
            st.holder = None;
            st.sibling_watch = None;
            st.sibling_stalled = false;
            self.progress.fetch_add(1, Ordering::Relaxed);
            self.cv.notify_all();
        }
        let mut last_progress = self.progress.load(Ordering::Relaxed);
        let mut since = Instant::now();
        let mut reported = false;
        loop {
            let sibling_taking = st
                .waiting_takes
                .iter()
                .any(|&(_, t_lane, t_live, _)| t_lane == lane && t_live != live);
            if !sibling_taking {
                let handoff = if let Some(h) = st.holder.as_mut() {
                    if h.lane == lane && h.live_thread != live {
                        let unlocked = h.locked_entities.iter().any(|e| attached.contains(e))
                            || h.observed_omitted.iter().any(|e| attached.contains(e));
                        if unlocked {
                            true
                        } else {
                            for &e in &h.candidate_entities {
                                if !attached.contains(&e) && !h.observed_omitted.contains(&e) {
                                    h.observed_omitted.push(e);
                                }
                            }
                            false
                        }
                    } else {
                        false
                    }
                } else {
                    false
                };
                if handoff {
                    st.holder = None;
                    st.sibling_watch = None;
                    st.sibling_stalled = false;
                    self.progress.fetch_add(1, Ordering::Relaxed);
                    self.cv.notify_all();
                }
            }
            let sibling_holds = st
                .holder
                .as_ref()
                .is_some_and(|h| h.lane == lane && h.live_thread != live);
            let sibling_active = sibling_holds || sibling_taking;

            self.skip_retired(&mut st);
            if st.holder.is_none() && !sibling_taking {
                if let Some(idx) = st
                    .deferred_guards
                    .get(&lane)
                    .and_then(|q| q.front().copied())
                {
                    let deferred_take_before = st
                        .waiting_takes
                        .first()
                        .is_some_and(|&(t_k, _, _, _)| t_k < self.units_key[idx]);
                    if !deferred_take_before {
                        st.deferred_guards
                            .get_mut(&lane)
                            .and_then(VecDeque::pop_front);
                        st.deferred_guard_count -= 1;
                        let retired = st.retired_entities.get(&idx).copied();
                        let locked_entities = match retired {
                            Some(r) => self.units_locked[idx]
                                .iter()
                                .copied()
                                .filter(|&e| e != r)
                                .collect(),
                            None => self.units_locked[idx].clone(),
                        };
                        st.holder = Some(Holder {
                            live_thread: live,
                            lane,
                            unit: idx,
                            locked_entities,
                            observed_omitted: Vec::new(),
                            candidate_entities: attached.to_vec(),
                        });
                        st.sibling_watch = None;
                        st.sibling_stalled = false;
                        if let Some(r) = st.remaining.get_mut(&lane) {
                            *r = r.saturating_sub(1);
                        }
                        self.progress.fetch_add(1, Ordering::Relaxed);
                        self.cv.notify_all();
                        return Turn::Serve(idx);
                    }
                }
            }
            let lane_has_work = st.remaining.get(&lane).copied().unwrap_or(0) > 0;
            if st.next >= self.units_thread.len()
                && (st.deferred_guard_count == 0 || sibling_active || !lane_has_work)
            {
                if st.deferred_guard_count == 0
                    && st.holder.is_none()
                    && st.waiting_takes.is_empty()
                {
                    return Turn::Exhausted;
                }
                // Another thread is inside the callbacks of the last units (or
                // still owes a deferred guard): their outputs belong to
                // recorded segments still open, so exhaustion waits until the
                // holder is back in rmw_wait (or the process ends). This
                // thread idles meanwhile (`NoMore`, or `YieldSibling` if the
                // holder shares this wait set). A holder that does no rmw work
                // (take, output or graph query) for [`WATCHDOG`] is reported
                // once as a stall; its open segment is never compared half done.
                if !st.stalled_at_end {
                    let work = self.work.load(Ordering::Relaxed);
                    match st.end_watch {
                        Some((at, w)) if w == work => {
                            if at.elapsed() >= WATCHDOG {
                                st.stalled_at_end = true;
                                let (holder_thread, unit) = self.stall_target(&st, lane);
                                drop(st);
                                on_stall(Stall {
                                    holder_thread,
                                    unit,
                                    waiting_thread: lane,
                                });
                                return if sibling_active {
                                    Turn::YieldSibling
                                } else {
                                    Turn::NoMore
                                };
                            }
                        }
                        _ => st.end_watch = Some((Instant::now(), work)),
                    }
                }
                return if sibling_active {
                    Turn::YieldSibling
                } else {
                    Turn::NoMore
                };
            }
            if st.next < self.units_thread.len() {
                let take_before = st
                    .waiting_takes
                    .first()
                    .is_some_and(|&(t_k, _, _, _)| t_k < self.units_key[st.next]);
                if st.holder.is_none() && self.units_thread[st.next] == lane && !take_before {
                    let idx = st.next;
                    st.next += 1;
                    st.holder = Some(Holder {
                        live_thread: live,
                        lane,
                        unit: idx,
                        locked_entities: self.units_locked[idx].clone(),
                        observed_omitted: Vec::new(),
                        candidate_entities: attached.to_vec(),
                    });
                    st.sibling_watch = None;
                    st.sibling_stalled = false;
                    if let Some(r) = st.remaining.get_mut(&lane) {
                        *r -= 1;
                    }
                    self.progress.fetch_add(1, Ordering::Relaxed);
                    self.cv.notify_all();
                    return Turn::Serve(idx);
                }
            }
            if sibling_active {
                let now_progress = self.progress.load(Ordering::Relaxed);
                match st.sibling_watch {
                    Some((at, p)) if p == now_progress => {
                        if !st.sibling_stalled && at.elapsed() >= WATCHDOG {
                            st.sibling_stalled = true;
                            let (holder_thread, unit) = self.stall_target(&st, lane);
                            drop(st);
                            on_stall(Stall {
                                holder_thread,
                                unit,
                                waiting_thread: lane,
                            });
                            return Turn::YieldSibling;
                        }
                    }
                    _ => {
                        st.sibling_watch = Some((Instant::now(), now_progress));
                        st.sibling_stalled = false;
                    }
                }
                return Turn::YieldSibling;
            }
            if !lane_has_work {
                return Turn::NoMore;
            }
            let (guard, _) = self
                .cv
                .wait_timeout(st, Duration::from_millis(100))
                .unwrap_or_else(|e| e.into_inner());
            st = guard;
            let now_progress = self.progress.load(Ordering::Relaxed);
            if now_progress != last_progress {
                last_progress = now_progress;
                since = Instant::now();
                reported = false;
            } else if !reported
                && since.elapsed() >= WATCHDOG
                && (st.next < self.units_thread.len() || st.deferred_guard_count > 0)
            {
                reported = true;
                let (holder_thread, unit) = self.stall_target(&st, lane);
                let stall = Stall {
                    holder_thread,
                    unit,
                    waiting_thread: lane,
                };
                // Report with the lock released: the caller logs and writes
                // the verdict.
                drop(st);
                on_stall(stall);
                st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            }
        }
    }
}

/// The recorded takes, served per entity, with each lane's recorded take
/// order kept to check the replayed order against.
#[derive(Default)]
pub(crate) struct TakeQueues {
    per_entity: HashMap<(EntityId, TakeKind), VecDeque<TakeRec>>,
    /// Each recorded lane's takes not yet served: (entity, kind, order key,
    /// original recorded thread).
    per_thread: HashMap<u32, VecDeque<(EntityId, TakeKind, u64, u32)>>,
    /// Lanes shared by multiple recorded threads.
    shared_lanes: HashSet<u32>,
    /// The log was torn (see [`TakeQueues::new_with_lanes`]).
    torn: bool,
}

/// A take served from the log.
#[derive(Debug)]
pub(crate) struct Served {
    /// The recorded take, or `None` past the end of the entity's recording.
    pub rec: Option<TakeRec>,
    /// Set when the replayed take differs from the recording: the replayed
    /// process took from an entity in an order the live run did not.
    pub mismatch: Option<String>,
    /// A take past this thread's last recorded take in a torn log: the
    /// recording may have made it after its last surviving record. Served as
    /// not taken; not a mismatch.
    pub past_end: bool,
}

impl TakeQueues {
    /// `torn`: the log did not close cleanly, so a take past a thread's last
    /// recorded take may be one the recording made after the log's end.
    #[cfg(test)]
    pub(crate) fn new(takes: &[TakeRec], torn: bool) -> TakeQueues {
        Self::new_with_lanes(takes, torn, &LaneMap::default())
    }

    pub(crate) fn new_with_lanes(takes: &[TakeRec], torn: bool, lanes: &LaneMap) -> TakeQueues {
        let mut q = TakeQueues {
            torn,
            ..TakeQueues::default()
        };
        for t in takes {
            let lane = lanes.lane_of(t.thread);
            if lanes.is_shared(lane) {
                q.shared_lanes.insert(lane);
            }
            q.per_entity
                .entry((t.entity, t.kind))
                .or_default()
                .push_back(t.clone());
            q.per_thread
                .entry(lane)
                .or_default()
                .push_back((t.entity, t.kind, t.k, t.thread));
        }
        q
    }

    /// The shared lane that recorded the next take for `(entity, kind)`, if
    /// any. Used when a shared wait-set worker picks a leftover ready entity
    /// before its first `rmw_wait`.
    pub(crate) fn shared_lane_for_entity(&self, entity: EntityId, kind: TakeKind) -> Option<u32> {
        let next_k = self.per_entity.get(&(entity, kind))?.front()?.k;
        self.shared_lanes.iter().copied().find(|lane| {
            self.per_thread.get(lane).is_some_and(|q| {
                q.iter()
                    .any(|&(e, k, tk, _)| e == entity && k == kind && tk == next_k)
            })
        })
    }

    /// The recorded take with the smallest order key that the replay has not
    /// made, as (lane, entity, order key).
    #[cfg(test)]
    pub(crate) fn first_unserved(&self) -> Option<(u32, EntityId, u64)> {
        self.first_unserved_where(|_, _| true)
    }

    /// [`TakeQueues::first_unserved`] among the takes `keep(lane, k)` accepts.
    pub(crate) fn first_unserved_where(
        &self,
        keep: impl Fn(u32, u64) -> bool,
    ) -> Option<(u32, EntityId, u64)> {
        self.per_thread
            .iter()
            .flat_map(|(t, q)| q.iter().map(move |&(e, _, k, _)| (*t, e, k)))
            .filter(|&(t, _, k)| keep(t, k))
            .min_by_key(|&(_, _, k)| k)
    }

    /// The number of recorded takes the replay has not made.
    pub(crate) fn unserved(&self) -> usize {
        self.per_thread.values().map(VecDeque::len).sum()
    }

    /// Serve the next recorded take of `entity` to the recorded lane `thread`
    /// (`None` when the replaying thread maps to no recorded one).
    pub(crate) fn serve(
        &mut self,
        thread: Option<u32>,
        entity: EntityId,
        kind: TakeKind,
        entity_name: &str,
    ) -> Served {
        let mut mismatch = None;
        let is_shared = thread.is_some_and(|t| self.shared_lanes.contains(&t));
        let next_entity_k = self
            .per_entity
            .get(&(entity, kind))
            .and_then(VecDeque::front)
            .map(|r| r.k);
        let order = match thread {
            Some(t) if self.torn => Some(self.per_thread.entry(t).or_default()),
            Some(t) => self.per_thread.get_mut(&t),
            None => None,
        };
        match order {
            Some(order) => match order.front() {
                Some(&(e, k, _, _)) if (e, k) == (entity, kind) => {
                    order.pop_front();
                }
                Some(_) => {
                    let concurrent_sibling_overlap = is_shared
                        .then(|| {
                            let target_k = next_entity_k?;
                            let pos = order.iter().position(|&(e, k, tk, _)| {
                                e == entity && k == kind && tk == target_k
                            })?;
                            let target_rec_thread = order[pos].3;
                            order
                                .iter()
                                .take(pos)
                                .all(|&(_, _, _, rec_t)| rec_t != target_rec_thread)
                                .then_some(pos)
                        })
                        .flatten();
                    if let Some(pos) = concurrent_sibling_overlap {
                        order.remove(pos);
                    } else {
                        mismatch = Some(format!(
                            "took from {entity_name} where the recording took from another entity \
                             next on this thread"
                        ));
                        if let Some(pos) = order
                            .iter()
                            .position(|&(e, k, _, _)| (e, k) == (entity, kind))
                        {
                            order.remove(pos);
                        }
                    }
                }
                None if self.torn => {
                    return Served {
                        rec: None,
                        mismatch: None,
                        past_end: true,
                    };
                }
                None => {
                    mismatch = Some(format!(
                        "took from {entity_name} after this thread's last recorded take"
                    ));
                }
            },
            None => {
                mismatch = Some(format!(
                    "took from {entity_name} on a thread the recording does not have"
                ));
            }
        }
        let rec = self
            .per_entity
            .get_mut(&(entity, kind))
            .and_then(VecDeque::pop_front);
        if rec.is_none() && mismatch.is_none() {
            mismatch = Some(format!("took from {entity_name} beyond its recording"));
        }
        Served {
            rec,
            mismatch,
            past_end: false,
        }
    }
}

/// The recorded graph-query answers, served per (query, name) in order.
#[derive(Default)]
pub(crate) struct GraphAnswers {
    queues: HashMap<(GraphQuery, String), VecDeque<GraphRec>>,
}

impl GraphAnswers {
    pub(crate) fn new(recs: &[GraphRec]) -> GraphAnswers {
        let mut g = GraphAnswers::default();
        for r in recs {
            g.queues
                .entry((r.query, r.name.clone()))
                .or_default()
                .push_back(r.clone());
        }
        g
    }

    /// The next recorded answer, or `None` when the recording has no more.
    pub(crate) fn next(&mut self, query: GraphQuery, name: &str) -> Option<GraphRec> {
        self.queues
            .get_mut(&(query, name.to_string()))
            .and_then(VecDeque::pop_front)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ffi::RMW_RET_TIMEOUT;
    use std::sync::Arc;

    fn wait(k: u64, thread: u32, ret: i32, ready: &[EntityId]) -> WaitRec {
        WaitRec {
            k,
            thread,
            ret,
            timeout_ns: -1,
            attached: vec![0, 1, 2, 3, 9],
            ready: ready.to_vec(),
        }
    }

    fn take(k: u64, thread: u32, entity: EntityId) -> TakeRec {
        TakeRec {
            k,
            thread,
            entity,
            kind: TakeKind::Message,
            ret: 0,
            taken: true,
            seq: k as i64,
            source_ts: 0,
            received_ts: 0,
            guid: [0; 16],
            body: vec![k as u8],
        }
    }

    const CLOCK: EntityId = 0;
    const A: EntityId = 1;
    const B: EntityId = 2;
    const GUARD: EntityId = 9;

    fn clock_set() -> HashSet<EntityId> {
        [CLOCK].into_iter().collect()
    }

    #[test]
    fn a_window_is_split_in_take_order_with_untaken_guards_on_the_last_unit() {
        let waits = [wait(10, 0, RMW_RET_OK, &[A, B, GUARD])];
        // The executor took B first, then A.
        let takes = [take(11, 0, B), take(12, 0, A)];
        let s = Schedule::build(&waits, &takes, &clock_set());
        let readies: Vec<_> = s.units.iter().map(|u| u.ready.clone()).collect();
        assert_eq!(readies, vec![vec![B], vec![A, GUARD]]);
        assert!(s.units[0].first && !s.units[1].first);
        assert_eq!(s.split_windows, 1);
        assert_eq!(s.set_served_windows, 0);
    }

    #[test]
    fn a_clock_take_before_another_take_serves_the_window_as_its_set() {
        let waits = [wait(10, 0, RMW_RET_OK, &[CLOCK, A])];
        let takes = [take(11, 0, CLOCK), take(12, 0, A)];
        let s = Schedule::build(&waits, &takes, &clock_set());
        assert_eq!(s.units.len(), 1);
        assert_eq!(s.units[0].ready, vec![CLOCK, A]);
        assert_eq!(s.set_served_windows, 1);
        // A clock take that comes LAST is split like any other window.
        let takes = [take(11, 0, A), take(12, 0, CLOCK)];
        let s = Schedule::build(&waits, &takes, &clock_set());
        assert_eq!(s.units.len(), 2);
        assert_eq!(s.set_served_windows, 0);
    }

    #[test]
    fn timeouts_and_empty_windows_are_one_unit_with_their_return() {
        let waits = [
            wait(10, 0, RMW_RET_TIMEOUT, &[]),
            wait(20, 0, RMW_RET_OK, &[GUARD]),
        ];
        let s = Schedule::build(&waits, &[], &clock_set());
        assert_eq!(s.units.len(), 2);
        assert_eq!(s.units[0].ret, RMW_RET_TIMEOUT);
        assert_eq!(s.units[1].ready, vec![GUARD]);
    }

    #[test]
    fn units_of_two_threads_interleave_in_recorded_take_order() {
        // Thread 0's window at 10 takes A (11) and B (15); thread 1's window
        // at 12 takes the clock (13). The callbacks ran A, clock, B.
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A, B]),
            wait(12, 1, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [take(11, 0, A), take(13, 1, CLOCK), take(15, 0, B)];
        let s = Schedule::build(&waits, &takes, &clock_set());
        let order: Vec<(u32, Vec<EntityId>)> = s
            .units
            .iter()
            .map(|u| (u.thread, u.ready.clone()))
            .collect();
        assert_eq!(order, vec![(0, vec![A]), (1, vec![CLOCK]), (0, vec![B])]);
    }

    #[test]
    fn the_token_serves_two_threads_in_schedule_order() {
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A, B]),
            wait(12, 1, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [take(11, 0, A), take(13, 1, CLOCK), take(15, 0, B)];
        let s = Schedule::build(&waits, &takes, &clock_set());
        let gate = Arc::new(Gate::new(&s));
        let log = Arc::new(Mutex::new(Vec::new()));
        let spawn = |thread: u32| {
            let gate = Arc::clone(&gate);
            let log = Arc::clone(&log);
            std::thread::spawn(move || loop {
                match gate.wait_turn(thread, |_| panic!("no stall expected")) {
                    Turn::Serve(i) => log.lock().unwrap().push(i),
                    Turn::YieldSibling => panic!("no shared lane expected"),
                    Turn::NoMore | Turn::Exhausted => {
                        // Release the token by calling once more.
                        return;
                    }
                }
            })
        };
        // Start thread 1 first: it must still wait for thread 0's unit.
        let t1 = spawn(1);
        std::thread::sleep(Duration::from_millis(50));
        let t0 = spawn(0);
        t0.join().unwrap();
        t1.join().unwrap();
        assert_eq!(*log.lock().unwrap(), vec![0, 1, 2]);
        assert_eq!(gate.served(), 3);
    }

    #[test]
    fn a_take_waits_for_another_threads_window_recorded_before_it() {
        // The rclcpp clock thread (1) returns from its wait at k 10 and takes
        // /clock at k 12; the executor thread (0) returned from its wait at
        // k 11 in between, and checked its timers before the time moved.
        let waits = [
            wait(10, 1, RMW_RET_OK, &[CLOCK]),
            wait(11, 0, RMW_RET_OK, &[A]),
        ];
        let takes = [take(12, 1, CLOCK), take(13, 0, A)];
        let s = Schedule::build(&waits, &takes, &clock_set());
        let gate = Arc::new(Gate::new(&s));
        let order = Arc::new(Mutex::new(Vec::new()));
        // Thread 1 is served its window and goes to take at once.
        assert_eq!(gate.wait_turn(1, |_| panic!("no stall")), Turn::Serve(0));
        let (g, o) = (Arc::clone(&gate), Arc::clone(&order));
        let clock = std::thread::spawn(move || {
            g.take_turn(1, 12, |_| panic!("no stall"));
            o.lock().unwrap().push("take clock k12");
            // Back in rmw_wait: the token passes on. Thread 0 may hold it by
            // now (its take at k 13), so this thread idles or sees the end.
            let t = g.wait_turn(1, |_| panic!("no stall"));
            assert!(matches!(t, Turn::NoMore | Turn::Exhausted), "{t:?}");
        });
        std::thread::sleep(Duration::from_millis(50));
        assert!(
            order.lock().unwrap().is_empty(),
            "the /clock take waits for thread 0's window at k 11"
        );
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::Serve(1));
        order.lock().unwrap().push("serve window k11");
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(
            order.lock().unwrap().len(),
            1,
            "thread 0 holds the token until its next rmw call (its timer check)"
        );
        // Thread 0's take at k 13 waits for the clock take at k 12.
        gate.take_turn(0, 13, |_| panic!("no stall"));
        order.lock().unwrap().push("take a k13");
        clock.join().unwrap();
        assert_eq!(
            *order.lock().unwrap(),
            vec!["serve window k11", "take clock k12", "take a k13"]
        );
        // Thread 0 back in rmw_wait: the schedule is used up.
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::Exhausted);
    }

    #[test]
    fn a_thread_holding_the_token_without_progress_trips_the_watchdog() {
        let waits = [wait(10, 0, RMW_RET_OK, &[A]), wait(20, 1, RMW_RET_OK, &[B])];
        let s = Schedule::build(&waits, &[take(11, 0, A), take(21, 1, B)], &clock_set());
        let gate = Arc::new(Gate::new(&s));
        // Thread 0 is served its unit and does not come back (a blocked
        // callback): it holds the token.
        assert_eq!(gate.wait_turn(0, |_| {}), Turn::Serve(0));
        let started = Instant::now();
        let (tx, rx) = std::sync::mpsc::channel();
        let g = Arc::clone(&gate);
        let waiter = std::thread::spawn(move || {
            g.wait_turn(1, move |stall| {
                let _ = tx.send(stall);
            })
        });
        let stall = rx
            .recv_timeout(WATCHDOG * 3)
            .expect("the watchdog reported the stall");
        assert!(started.elapsed() >= WATCHDOG);
        assert_eq!(
            stall,
            Stall {
                holder_thread: 0,
                unit: 0,
                waiting_thread: 1
            }
        );
        // Thread 0 comes back: the token passes and thread 1 is served.
        assert_eq!(gate.wait_turn(0, |_| {}), Turn::NoMore);
        assert_eq!(waiter.join().unwrap(), Turn::Serve(1));
    }

    #[test]
    fn a_unit_given_back_is_served_again_to_its_thread_and_keeps_the_order() {
        let waits = [wait(10, 1, RMW_RET_OK, &[B]), wait(12, 0, RMW_RET_OK, &[A])];
        let s = Schedule::build(&waits, &[take(11, 1, B), take(13, 0, A)], &clock_set());
        let gate = Gate::new(&s);
        assert_eq!(gate.wait_turn(1, |_| panic!("no stall")), Turn::Serve(0));
        // Thread 1's wait could not take unit 0 (a stale wait): given back,
        // the token is free and unit 0 is still the next one, so thread 0
        // is not served unit 1 ahead of it.
        gate.give_back(1, 0);
        assert_eq!(gate.served(), 0);
        let g = std::sync::Arc::new(gate);
        let g0 = g.clone();
        let t0 = std::thread::spawn(move || g0.wait_turn(0, |_| panic!("no stall")));
        std::thread::sleep(Duration::from_millis(150));
        assert!(
            !t0.is_finished(),
            "thread 0 waits for unit 0 to be served first"
        );
        assert_eq!(g.wait_turn(1, |_| panic!("no stall")), Turn::Serve(0));
        assert_eq!(g.wait_turn(1, |_| panic!("no stall")), Turn::NoMore);
        assert_eq!(t0.join().unwrap(), Turn::Serve(1));
        assert_eq!(g.wait_turn(0, |_| panic!("no stall")), Turn::Exhausted);
    }

    #[test]
    fn exhaustion_waits_until_the_last_holder_is_back_in_rmw_wait() {
        let waits = [wait(10, 0, RMW_RET_OK, &[A]), wait(12, 1, RMW_RET_OK, &[B])];
        let s = Schedule::build(&waits, &[take(11, 0, A), take(13, 1, B)], &clock_set());
        let gate = Gate::new(&s);
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::Serve(0));
        // Thread 0 is back in rmw_wait with nothing left of its own.
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::NoMore);
        // Thread 1 is served the last unit and holds the token inside its
        // callback.
        assert_eq!(gate.wait_turn(1, |_| panic!("no stall")), Turn::Serve(1));
        // Thread 0 idles, never told Exhausted while thread 1 holds the
        // token, and is not held either (one of three calls returns at once: a paused
        // machine makes one late, a call that parks is late every time).
        let mut quickest = Duration::MAX;
        for _ in 0..3 {
            let t = Instant::now();
            assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::NoMore);
            quickest = quickest.min(t.elapsed());
        }
        assert!(quickest < Duration::from_secs(1), "held for {quickest:?}");
        // Thread 1 is back in rmw_wait: the schedule is exhausted for both.
        assert_eq!(gate.wait_turn(1, |_| panic!("no stall")), Turn::Exhausted);
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::Exhausted);
    }

    #[test]
    fn a_last_holder_that_stalls_is_reported_and_its_segment_is_never_closed() {
        let waits = [wait(10, 0, RMW_RET_OK, &[A]), wait(12, 1, RMW_RET_OK, &[B])];
        let s = Schedule::build(&waits, &[take(11, 0, A), take(13, 1, B)], &clock_set());
        let gate = Gate::new(&s);
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::Serve(0));
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::NoMore);
        // Thread 1 takes the last unit and never comes back to rmw_wait.
        assert_eq!(gate.wait_turn(1, |_| panic!("no stall")), Turn::Serve(1));
        let started = Instant::now();
        let mut stalls = Vec::new();
        // Thread 0 polls the way an idle executor thread does. Its own waits
        // do not count as the holder's work; the holder's outputs do.
        let mut worked = false;
        while stalls.is_empty() {
            gate.note_progress();
            assert_eq!(gate.wait_turn(0, |st| stalls.push(st)), Turn::NoMore);
            if !worked && started.elapsed() >= Duration::from_secs(1) {
                // The holder publishes once: the stall clock restarts.
                gate.note_work();
                worked = true;
            }
            assert!(started.elapsed() < WATCHDOG * 3, "no stall reported");
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(started.elapsed() >= WATCHDOG + Duration::from_secs(1));
        assert_eq!(
            stalls,
            vec![Stall {
                holder_thread: 1,
                unit: 1,
                waiting_thread: 0
            }],
            "the stall names the holder and its unit"
        );
        // Reported once; still not Exhausted (which would close the
        // holder's open segment).
        assert_eq!(gate.wait_turn(0, |_| panic!("reported once")), Turn::NoMore);
        // The holder comes back: the schedule is exhausted.
        assert_eq!(gate.wait_turn(1, |_| panic!("no stall")), Turn::Exhausted);
        assert_eq!(gate.wait_turn(0, |_| panic!("no stall")), Turn::Exhausted);
    }

    #[test]
    fn a_torn_logs_takes_past_a_threads_last_record_are_past_the_end() {
        let takes = [take(11, 0, A), take(12, 0, B)];
        let mut q = TakeQueues::new(&takes, true);
        assert_eq!(q.unserved(), 2);
        assert_eq!(q.first_unserved(), Some((0, A, 11)));
        assert!(q
            .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
            .rec
            .is_some());
        assert!(q
            .serve(Some(0), B, TakeKind::Message, "sub:/b#0")
            .rec
            .is_some());
        assert_eq!((q.unserved(), q.first_unserved()), (0, None));
        let s = q.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        assert!(
            s.past_end && s.rec.is_none() && s.mismatch.is_none(),
            "{s:?}"
        );
        // A thread with no recorded take at all, in a torn log.
        let s = q.serve(Some(3), A, TakeKind::Message, "sub:/a#0");
        assert!(s.past_end && s.mismatch.is_none(), "{s:?}");
        // The same take in a log that closed cleanly is a mismatch.
        let mut q = TakeQueues::new(&takes, false);
        q.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        q.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        let s = q.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        assert!(!s.past_end && s.mismatch.is_some(), "{s:?}");
    }

    #[test]
    fn a_recorded_take_never_made_stays_unserved() {
        let takes = [take(11, 0, A), take(12, 0, B), take(14, 1, A)];
        let mut q = TakeQueues::new(&takes, false);
        q.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        assert_eq!(q.unserved(), 2);
        assert_eq!(q.first_unserved(), Some((0, B, 12)));
        assert_eq!(
            q.first_unserved_where(|t, k| (t, k) != (0, 12)),
            Some((1, A, 14))
        );
    }

    #[test]
    fn takes_are_served_per_entity_and_out_of_order_takes_are_named() {
        let takes = [take(11, 0, A), take(12, 0, B), take(13, 0, A)];
        let mut q = TakeQueues::new(&takes, false);
        let s = q.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        assert_eq!(s.rec.unwrap().k, 11);
        assert!(s.mismatch.is_none());
        // The recording took B next; the replay takes A.
        let s = q.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        assert_eq!(s.rec.unwrap().k, 13);
        assert!(s.mismatch.unwrap().contains("sub:/a#0"));
        let s = q.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert_eq!(s.rec.unwrap().k, 12);
        let s = q.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert!(s.rec.is_none());
        assert!(s.mismatch.is_some());
    }

    #[test]
    fn graph_answers_are_served_in_recorded_order_per_query() {
        let rec = |k, answer| GraphRec {
            k,
            thread: 0,
            query: GraphQuery::CountSubscribers,
            name: "/clock".into(),
            ret: 0,
            answer,
        };
        let mut g = GraphAnswers::new(&[rec(1, 0), rec(2, 2)]);
        assert_eq!(
            g.next(GraphQuery::CountSubscribers, "/clock")
                .unwrap()
                .answer,
            0
        );
        assert_eq!(
            g.next(GraphQuery::CountSubscribers, "/clock")
                .unwrap()
                .answer,
            2
        );
        assert!(g.next(GraphQuery::CountSubscribers, "/clock").is_none());
        assert!(g.next(GraphQuery::CountPublishers, "/clock").is_none());
    }

    #[test]
    fn shared_wait_set_schedule_merges_sibling_threads_handles_leftovers_and_preserves_timeouts() {
        // Threads 0 and 5 share one wait set (canonical lane 0); thread 2 is
        // a separate clock executor lane.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            // Thread 0 wakes with [A, B]; thread 0 takes A, thread 5 grabs
            // leftover B without calling rmw_wait first.
            wait(10, 0, RMW_RET_OK, &[A, B]),
            // While thread 0 is busy before its next wait at k=25, thread 5
            // times out with no ready entities and no outputs: preserved so
            // non-publishing rcl timers checked at that ROS time still fire.
            wait(15, 5, RMW_RET_TIMEOUT, &[]),
            // Thread 5 times out at k=18 WITH a recorded timer output -> kept.
            wait(18, 5, RMW_RET_TIMEOUT, &[]),
            // Inverted overlapping waits/takes: Wait(t0, k=25, [A]) and
            // Wait(t5, k=26, [B]), then Take(t5, k=27, B) before Take(t0, k=28, A).
            wait(25, 0, RMW_RET_OK, &[A]),
            wait(26, 5, RMW_RET_OK, &[B]),
        ];
        let takes = [
            take(11, 0, A),
            take(12, 5, B),
            take(27, 5, B),
            take(28, 0, A),
        ];
        let wait_outputs: HashMap<u64, u64> = [(18, 19)].into_iter().collect();
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let summary: Vec<(u32, u64, Vec<EntityId>)> = s
            .units
            .iter()
            .map(|u| (u.thread, u.key, u.ready.clone()))
            .collect();
        assert_eq!(
            summary,
            vec![
                (0, 11, vec![A]),
                (0, 12, vec![B]),
                (0, 15, vec![]),
                (0, 18, vec![]),
                (0, 27, vec![B]),
                (0, 28, vec![A]),
            ]
        );
        // Shared match_takes_to_waits maps sibling leftover take k=12 to wait k=10.
        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(matched.get(&11), Some(&10));
        assert_eq!(matched.get(&12), Some(&10));
        assert_eq!(matched.get(&27), Some(&26));
        assert_eq!(matched.get(&28), Some(&25));
    }

    /// CPU time this thread has used. Stays still while the runner is stalled.
    fn thread_cpu_time() -> Duration {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: `ts` is a valid, writable `timespec` for the call to fill in.
        let rc = unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut ts) };
        assert_eq!(rc, 0, "the thread CPU clock must be readable");
        Duration::new(ts.tv_sec as u64, ts.tv_nsec as u32)
    }

    #[test]
    fn shared_wait_set_schedule_builds_in_near_linear_time_for_long_recordings() {
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let n = 10_000u64;
        let mut waits = Vec::with_capacity(n as usize);
        let mut takes = Vec::with_capacity(n as usize);
        for i in 0..n {
            let base = i * 4 + 1;
            let thread = if i % 2 == 0 { 0 } else { 5 };
            let entity = if i % 2 == 0 { A } else { B };
            waits.push(wait(base, thread, RMW_RET_OK, &[entity]));
            let take_thread = if i % 5 == 0 { 5 - thread } else { thread };
            takes.push(take(base + 1, take_thread, entity));
        }
        // CPU time of this thread, not wall time: the bound is on the work the build
        // does, and a stalled runner adds wall time but no CPU time.
        let started = thread_cpu_time();
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        assert_eq!(s.units.len(), n as usize);
        let took = thread_cpu_time() - started;
        assert!(
            took < Duration::from_secs(2),
            "10k shared-lane schedule took {took:?} of CPU time"
        );
    }

    #[test]
    fn shared_wait_set_gate_yields_to_sibling_holder_without_deadlock() {
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [wait(10, 0, RMW_RET_OK, &[A]), wait(20, 5, RMW_RET_OK, &[B])];
        let takes = [take(11, 0, A), take(21, 5, B)];
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let gate = Gate::new(&s);
        // Live thread 10 (on lane 0) is served unit 0 and holds the token.
        assert_eq!(
            gate.wait_turn_for(10, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        // Sibling live thread 11 (same lane 0) enters rmw_wait while thread 10
        // is still inside its callback: must yield immediately instead of
        // parking (which would deadlock on rclcpp's wait_mutex_).
        // A paused machine makes one of three calls late, a call that parks all three.
        let mut quickest = Duration::MAX;
        for _ in 0..3 {
            let started = Instant::now();
            assert_eq!(
                gate.wait_turn_for(11, 0, |_| panic!("no stall")),
                Turn::YieldSibling
            );
            quickest = quickest.min(started.elapsed());
        }
        assert!(
            quickest < Duration::from_millis(50),
            "parked for {quickest:?}"
        );
        // Thread 10 finishes its callback and re-enters rmw_wait: releases
        // token and receives unit 1 (or thread 11 could receive it next).
        assert_eq!(
            gate.wait_turn_for(10, 0, |_| panic!("no stall")),
            Turn::Serve(1)
        );
        // Last unit held by thread 10: sibling thread 11 yields rather than
        // claiming Exhausted early.
        assert_eq!(
            gate.wait_turn_for(11, 0, |_| panic!("no stall")),
            Turn::YieldSibling
        );
        // Thread 10 returns -> Exhausted for both.
        assert_eq!(
            gate.wait_turn_for(10, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(
            gate.wait_turn_for(11, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
    }

    #[test]
    fn shared_lane_take_queue_allows_sibling_overlap_and_catches_same_thread_reorder() {
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let takes = [take(12, 5, B), take(13, 0, A), take(14, 0, B)];
        let mut q = TakeQueues::new_with_lanes(&takes, false, &lanes);
        assert_eq!(q.shared_lane_for_entity(A, TakeKind::Message), Some(0));
        // Taking A (rec_thread 0) ahead of B (rec_thread 5) is allowed on a
        // shared lane because only a different recorded thread precedes it.
        let s = q.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        assert!(s.mismatch.is_none(), "{s:?}");
        assert_eq!(s.rec.unwrap().k, 13);
        let s = q.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert!(s.mismatch.is_none(), "{s:?}");
        assert_eq!(s.rec.unwrap().k, 12);
        let s = q.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert!(s.mismatch.is_none(), "{s:?}");
        assert_eq!(s.rec.unwrap().k, 14);
        assert_eq!(q.unserved(), 0);

        // Same-thread reorder (rec_thread 0 took A then B) is still a mismatch.
        let same = [take(10, 0, A), take(11, 0, B)];
        let mut q = TakeQueues::new_with_lanes(&same, false, &lanes);
        let s = q.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert!(s.mismatch.is_some(), "same-thread reorder must mismatch");
    }

    #[test]
    fn shared_lane_leftover_after_prior_wait_splits_window_and_swapped_workers_replay_cleanly() {
        // Reproduce the shared wait-set race where worker thread 5 already
        // waited on and took B earlier (w1), then worker thread 0 wakes with
        // [A, B] (w2) and worker 5 grabs leftover B from the ready queue
        // without calling rmw_wait again, taking B BEFORE thread 0 takes A.
        // match_shared_lane_takes must bind thread 5's leftover take(21, B) to
        // w2 (NOT stale w1) so w2 splits into two 1-entity units [B] then [A].
        let lanes = LaneMap::from_pairs(&[(1, 2)]);
        let waits = [
            wait(10, 1, RMW_RET_OK, &[A]),
            wait(12, 2, RMW_RET_OK, &[B]),
            wait(20, 1, RMW_RET_OK, &[A, B]),
            wait(30, 2, RMW_RET_OK, &[A, B]),
        ];
        let takes = [
            take(11, 1, A),
            take(13, 2, B),
            // Thread 2 takes leftover B from wait(20) BEFORE thread 1 takes A,
            // even though thread 2's own last wait was wait(12) on B.
            take(21, 2, B),
            take(22, 1, A),
            // Next window: thread 2 takes both B then A on its own wait(30).
            take(31, 2, B),
            take(32, 2, A),
        ];
        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(matched.get(&13), Some(&12));
        assert_eq!(
            matched.get(&21),
            Some(&20),
            "leftover take on thread 2 must match sibling wait(20), not stale wait(12)"
        );
        assert_eq!(matched.get(&22), Some(&20));

        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        assert_eq!(s.split_windows, 2, "both [A, B] windows must split");
        let unit_ready: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(
            unit_ready,
            vec![
                (11, vec![A]),
                (13, vec![B]),
                (21, vec![B]),
                (22, vec![A]),
                (31, vec![B]),
                (32, vec![A]),
            ]
        );

        // Replay with two live workers (live 20 and live 10) swapping roles on
        // canonical lane 1 across both split windows: live 20 handles units 0-1,
        // gives back unit 2 (stale wait) so live 10 takes over for units 2-5.
        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        let mut served_ks = Vec::new();
        for (expected_idx, &live_worker) in [20u32, 20, 10, 10, 10, 10].iter().enumerate() {
            if expected_idx == 2 {
                // Live 20 finishes unit 1, enters rmw_wait (releasing its token)
                // and returns stale unit 2 back to the gate so sibling live 10
                // picks up the remaining units on lane 1.
                assert_eq!(
                    gate.wait_turn_for(20, 1, |_| panic!("no stall")),
                    Turn::Serve(2)
                );
                gate.give_back_for(20, 1, 2);
            }
            let other_worker = if live_worker == 10 { 20 } else { 10 };
            let turn = gate.wait_turn_for(live_worker, 1, |_| panic!("no stall"));
            assert_eq!(turn, Turn::Serve(expected_idx));
            assert_eq!(
                gate.wait_turn_for(other_worker, 1, |_| panic!("no stall")),
                Turn::YieldSibling
            );
            let entity = s.units[expected_idx].ready[0];
            let served = tq.serve(Some(1), entity, TakeKind::Message, "sub");
            assert!(
                served.mismatch.is_none(),
                "unit {expected_idx} on swapped live worker {live_worker} must not mismatch: {served:?}"
            );
            let rec = served.rec.expect("recorded take");
            gate.take_turn_for(live_worker, 1, rec.k, rec.entity, |_| panic!("no stall"));
            served_ks.push((rec.k, rec.entity));
        }
        assert_eq!(
            gate.wait_turn_for(10, 1, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(
            served_ks,
            vec![(11, A), (13, B), (21, B), (22, A), (31, B), (32, A)]
        );
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_overlapping_drain_takes_do_not_create_mid_drain_unit_or_stall() {
        // Worker 0 waits for A and takes a message; worker 5 then returns a
        // wait with [A, B] ready; worker 0 drains another A message and an
        // empty A take before waiting again; worker 5 takes B.
        // The schedule keeps unit (13, [A]) so an executor whose callback 1
        // exited after k=11 can start callback 2 and drain through empty k=14,
        // while Gate::take_turn_for(13, A) atomically retires unit (13, [A])
        // when callback 1 drains k=13 and empty k=14 without waiting again.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, B]),
        ];
        let mut empty_a = take(14, 0, A);
        empty_a.taken = false;
        let takes = [take(11, 0, A), take(13, 0, A), empty_a, take(15, 5, B)];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(matched.get(&11), Some(&10));
        assert_eq!(matched.get(&13), Some(&12));
        assert_eq!(matched.get(&14), Some(&12));
        assert_eq!(matched.get(&15), Some(&12));

        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(summary, vec![(11, vec![A]), (13, vec![A]), (15, vec![B])]);

        // Replay with worker 0 draining all three A takes (including empty k=14)
        // before returning to rmw_wait: take_turn_for(13) retires unit 1
        // ((13, [A])), so take_turn_for(14) passes without stalling and the
        // next wait_turn_for serves unit 2 ([B]) with no duplicate A readiness.
        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        for want_k in [11u64, 13, 14] {
            let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
            assert!(served.mismatch.is_none(), "{served:?}");
            let rec = served.rec.expect("take");
            assert_eq!(rec.k, want_k);
            gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("drain must not stall"));
        }
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(2)
        );
        assert_eq!(s.units[2].ready, vec![B]);
        let served = tq.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert!(served.mismatch.is_none(), "{served:?}");
        let rec = served.rec.unwrap();
        gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.unserved(), 0);

        // An immediate empty take by thread 0 after sibling wait(12) reported A
        // ready, with no non-empty take on wait(12). wait(12)'s A entry is still
        // unmatched, so the empty take binds to wait(12) and keeps its A unit:
        // a later callback that starts from that readiness and finds nothing
        // must still be served. If the same callback that took k=11 instead
        // drains the empty take without returning to rmw_wait,
        // take_turn_for(13, A) retires that unit at runtime.
        let mut immediate_empty = take(13, 0, A);
        immediate_empty.taken = false;
        let imm_takes = [take(11, 0, A), immediate_empty, take(15, 5, B)];
        let imm_matched = match_takes_to_waits(&waits, &imm_takes, &lanes);
        assert_eq!(imm_matched.get(&13), Some(&12));
        let s_imm = Schedule::build_with_lanes(
            &waits,
            &imm_takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let imm_summary: Vec<(u64, Vec<EntityId>)> = s_imm
            .units
            .iter()
            .map(|u| (u.key, u.ready.clone()))
            .collect();
        assert_eq!(
            imm_summary,
            vec![(11, vec![A]), (13, vec![A]), (15, vec![B])]
        );
        assert_eq!(s_imm.units[1].retire_on_take, Some((13, A)));

        // Drain path: thread 0 takes k=11 and drains empty k=13 in one callback.
        let gate = Gate::new(&s_imm);
        let mut tq = TakeQueues::new_with_lanes(&imm_takes, false, &lanes);
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        for want_k in [11u64, 13] {
            let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
            assert!(served.mismatch.is_none(), "{served:?}");
            let rec = served.rec.expect("take");
            assert_eq!(rec.k, want_k);
            gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                panic!("immediate empty drain must not stall")
            });
        }
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(2)
        );
        let served = tq.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert!(served.mismatch.is_none(), "{served:?}");
        let rec = served.rec.unwrap();
        assert_eq!(rec.k, 15);
        gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(tq.unserved(), 0);

        // Second-callback path: thread 0 takes k=11 and returns to rmw_wait;
        // the next wait is served the A unit from wait(12) and takes empty k=13.
        let gate = Gate::new(&s_imm);
        let mut tq = TakeQueues::new_with_lanes(&imm_takes, false, &lanes);
        let mut served_units = Vec::new();
        loop {
            match gate.wait_turn_for(0, 0, |_| panic!("no stall")) {
                Turn::Serve(idx) => {
                    served_units.push(idx);
                    let ent = s_imm.units[idx].ready[0];
                    let served = tq.serve(Some(0), ent, TakeKind::Message, "sub");
                    assert!(served.mismatch.is_none(), "{served:?}");
                    let rec = served.rec.expect("take");
                    gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
        }
        assert_eq!(served_units, vec![0, 1, 2]);
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_finite_drain_without_empty_take_does_not_create_mid_drain_unit_or_stall() {
        // Scenario A (finite drain in callback 1):
        // Worker 0 waits for A at k=10 and takes A at k=11; worker 5 reports
        // [A, B] ready at k=12; worker 0 drains A at k=13 and k=14 (both
        // taken=true, no trailing empty take) without waiting again; worker 5
        // takes B at k=15.
        // The schedule preserves the ready unit (13, [A]) from wait(12) so a
        // second callback can start when callback 1 exits after k=11 (Scenario
        // B below). When callback 1 instead drains k=13 without returning to
        // rmw_wait, Gate::take_turn_for(13, A) retires unit (13, [A]) at
        // runtime so take_turn_for(14, A) never stalls and the next rmw_wait
        // receives [B] directly with no duplicate A readiness.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, B]),
        ];
        let takes = [
            take(11, 0, A),
            take(13, 0, A),
            take(14, 0, A),
            take(15, 5, B),
        ];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(matched.get(&11), Some(&10));
        assert_eq!(
            matched.get(&13),
            Some(&12),
            "first post-wait take consumes wait(12)'s credit so Scenario B can start callback 2"
        );
        assert_eq!(
            matched.get(&14),
            Some(&12),
            "uncredited drain take k=14 stays on wait(12) alongside k=13"
        );
        assert_eq!(matched.get(&15), Some(&12));

        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(summary, vec![(11, vec![A]), (13, vec![A]), (15, vec![B])]);

        // Replay Scenario A: callback 1 drains all three taken=true A messages
        // before returning to rmw_wait. take_turn_for(13) retires unit 1
        // ((13, [A])), so take_turn_for(14) passes without stalling and the
        // next wait_turn_for serves unit 2 ([B]) with no duplicate A readiness.
        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        for want_k in [11u64, 13, 14] {
            let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
            assert!(served.mismatch.is_none(), "{served:?}");
            let rec = served.rec.expect("take");
            assert_eq!(rec.k, want_k);
            gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                panic!("finite drain must not stall")
            });
        }
        // Unit 1 ((13, [A])) was retired by take_turn_for(13); next wait serves [B].
        let next_turn = gate.wait_turn_for(5, 0, |_| panic!("no stall"));
        // Worker 0 still holds the token until it returns to rmw_wait.
        assert_eq!(next_turn, Turn::YieldSibling);
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(2)
        );
        assert_eq!(s.units[2].ready, vec![B]);
        let served = tq.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
        assert!(served.mismatch.is_none(), "{served:?}");
        let rec = served.rec.unwrap();
        gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_second_callback_starts_from_sibling_wait_and_drains_extra_take() {
        // Scenario B (same recorded trace as Scenario A above):
        // Worker 0 runs callback 1 on A (takes 1 message at k=11) and exits.
        // Sibling wait(12) reported [A, B] ready. Worker 0 then selects ready A
        // to start callback 2 (taking k=13 and draining k=14), and worker 5
        // selects ready B to run callback 3 (taking k=15).
        // Explicitly drives an executor wait -> select ready entity -> callback
        // loop so callback 2 only starts if rmw_wait reports A ready a second time.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, B]),
        ];
        let takes = [
            take(11, 0, A),
            take(13, 0, A),
            take(14, 0, A),
            take(15, 5, B),
        ];
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );

        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        let mut a_callbacks_started = 0usize;
        let mut b_callbacks_started = 0usize;
        let mut taken_ks: Vec<(EntityId, u64)> = Vec::new();

        // Simulate executor callback selection on worker 0 and sibling worker 5:
        // - First A callback takes 1 message and returns to rmw_wait.
        // - Second A callback takes 2 messages (13 and drain 14) and returns.
        // - B callback takes 1 message (15) and returns.
        let mut active_worker = 0u32;
        loop {
            match gate.wait_turn_for(active_worker, 0, |_| panic!("no stall")) {
                Turn::Serve(idx) => {
                    let ready = &s.units[idx].ready;
                    assert_eq!(ready.len(), 1, "each split unit selects one callback");
                    match ready[0] {
                        A => {
                            a_callbacks_started += 1;
                            let takes_in_cb = if a_callbacks_started == 1 { 1 } else { 2 };
                            for _ in 0..takes_in_cb {
                                let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
                                assert!(served.mismatch.is_none(), "{served:?}");
                                let rec = served.rec.expect("recorded A take");
                                gate.take_turn_for(active_worker, 0, rec.k, rec.entity, |_| {
                                    panic!("callback must not stall")
                                });
                                taken_ks.push((A, rec.k));
                            }
                        }
                        B => {
                            b_callbacks_started += 1;
                            let served = tq.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
                            assert!(served.mismatch.is_none(), "{served:?}");
                            let rec = served.rec.expect("recorded B take");
                            gate.take_turn_for(active_worker, 0, rec.k, rec.entity, |_| {
                                panic!("callback must not stall")
                            });
                            taken_ks.push((B, rec.k));
                        }
                        other => panic!("unexpected ready entity {other}"),
                    }
                    // Hand off to sibling on the last unit once active_worker finishes.
                    if a_callbacks_started == 2 && b_callbacks_started == 0 {
                        // active_worker still holds token until it re-enters rmw_wait;
                        // sibling yields while active_worker finishes, then active_worker
                        // releases and takes B (or sibling after release).
                        assert_eq!(
                            gate.wait_turn_for(5, 0, |_| panic!("no stall")),
                            Turn::YieldSibling
                        );
                    }
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
            active_worker = 0;
        }

        assert_eq!(
            a_callbacks_started, 2,
            "executor must start both A callbacks (unit 0 and sibling delivery unit 1)"
        );
        assert_eq!(b_callbacks_started, 1);
        assert_eq!(taken_ks, vec![(A, 11), (A, 13), (A, 14), (B, 15)]);
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_second_callback_starts_from_sibling_wait_and_drains_through_empty_take() {
        // Callback 1 takes A at k=11 (taken=true) and exits; sibling wait(12)
        // reports [A, B] ready; callback 2 starts from A, takes k=13
        // (taken=true), and drains through an empty take k=14 (taken=false)
        // before exiting; callback B selects B and takes k=15.
        // Removing empty-take prefix stripping preserves unit (13, [A]) so
        // callback 2 starts and drains cleanly through the empty take.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, B]),
        ];
        let mut empty_a = take(14, 0, A);
        empty_a.taken = false;
        let takes = [take(11, 0, A), take(13, 0, A), empty_a, take(15, 5, B)];
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );

        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        let mut a_callbacks_started = 0usize;
        let mut b_callbacks_started = 0usize;
        let mut taken_log: Vec<(EntityId, u64, bool)> = Vec::new();

        loop {
            match gate.wait_turn_for(0, 0, |_| panic!("no stall")) {
                Turn::Serve(idx) => {
                    let ready = &s.units[idx].ready;
                    assert_eq!(ready.len(), 1);
                    match ready[0] {
                        A => {
                            a_callbacks_started += 1;
                            if a_callbacks_started == 1 {
                                let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
                                assert!(served.mismatch.is_none(), "{served:?}");
                                let rec = served.rec.expect("cb1 A take");
                                gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                                    panic!("cb1 must not stall")
                                });
                                taken_log.push((A, rec.k, rec.taken));
                            } else {
                                // Callback 2 drains until taken == false (k=13 then empty k=14).
                                loop {
                                    let served =
                                        tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
                                    assert!(served.mismatch.is_none(), "{served:?}");
                                    let rec = served.rec.expect("cb2 A take");
                                    gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                                        panic!("cb2 empty-terminated drain must not stall")
                                    });
                                    taken_log.push((A, rec.k, rec.taken));
                                    if !rec.taken {
                                        break;
                                    }
                                }
                            }
                        }
                        B => {
                            b_callbacks_started += 1;
                            let served = tq.serve(Some(0), B, TakeKind::Message, "sub:/b#0");
                            assert!(served.mismatch.is_none(), "{served:?}");
                            let rec = served.rec.expect("cb B take");
                            gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                                panic!("cb B must not stall")
                            });
                            taken_log.push((B, rec.k, rec.taken));
                        }
                        other => panic!("unexpected ready entity {other}"),
                    }
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
        }

        assert_eq!(
            a_callbacks_started, 2,
            "second A callback draining through empty k=14 must still start"
        );
        assert_eq!(b_callbacks_started, 1);
        assert_eq!(
            taken_log,
            vec![(A, 11, true), (A, 13, true), (A, 14, false), (B, 15, true)]
        );
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_back_to_back_sibling_waits_before_first_take_preserve_all_units() {
        // Two back-to-back waits on worker 0 (k=8 and k=10) both report [A, B]
        // ready before worker 5 issues its first B take (k=12) since worker 5's
        // last wait (k=5), followed by a second B take (k=13) from the sibling
        // ready queue without worker 5 waiting again. Both B takes are
        // non-empty and must consume the two unmatched B entries on waits 8
        // and 10 instead of collapsing k=13 onto wait 8 and dropping wait 10's
        // B unit.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            wait(1, 0, RMW_RET_OK, &[A]),
            wait(3, 5, RMW_RET_OK, &[B]),
            wait(5, 5, RMW_RET_OK, &[A, B]),
            wait(8, 0, RMW_RET_OK, &[A, B]),
            wait(10, 0, RMW_RET_OK, &[A, B]),
        ];
        let takes = [
            take(2, 0, A),
            take(4, 5, B),
            take(6, 5, A),
            take(7, 0, B),
            take(9, 0, A),
            take(11, 0, A),
            take(12, 5, B),
            take(13, 5, B),
        ];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(matched.get(&12), Some(&8));
        assert_eq!(
            matched.get(&13),
            Some(&10),
            "second B take must consume wait(10)'s unmatched B entry"
        );

        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(
            summary,
            vec![
                (2, vec![A]),
                (4, vec![B]),
                (6, vec![A]),
                (7, vec![B]),
                (9, vec![A]),
                (11, vec![A]),
                (12, vec![B]),
                (13, vec![B]),
            ]
        );

        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        let mut delivered = Vec::new();
        loop {
            match gate.wait_turn_for(0, 0, |_| panic!("no stall")) {
                Turn::Serve(idx) => {
                    for &ent in &s.units[idx].ready {
                        let name = if ent == A { "sub:/a#0" } else { "sub:/b#0" };
                        let served = tq.serve(Some(0), ent, TakeKind::Message, name);
                        assert!(served.mismatch.is_none(), "{served:?}");
                        let rec = served.rec.expect("take");
                        gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
                        delivered.push((ent, rec.k));
                    }
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
        }
        assert_eq!(
            delivered,
            vec![
                (A, 2),
                (B, 4),
                (A, 6),
                (B, 7),
                (A, 9),
                (A, 11),
                (B, 12),
                (B, 13),
            ]
        );
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_clock_update_does_not_split_replayed_batch_behind_sibling_wait() {
        // Worker 0 waits for A at k=10. Worker 5 waits for [A, B] at k=12 and
        // selects B. Another lane takes /clock at k=14. Worker 0 drains A at
        // k=15 and k=16 in one batch (e.g. rmw_take_sequence), and worker 5
        // takes B at k=17.
        // The sibling unit for wait(12) must expose B at k=12 (before /clock)
        // and leave the speculative A unit at k=16 (after take 15), so worker 0
        // receives both 15 and 16 in its batch without worker 5 stealing 16,
        // while a two-callback replay can still run 16 on unit (16, [A]).
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 9,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, B]),
        ];
        let takes = [
            take(14, 1, CLOCK),
            take(15, 0, A),
            take(16, 0, A),
            take(17, 5, B),
        ];

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(
            summary,
            vec![
                (9, vec![CLOCK]),
                (10, vec![A]),
                (12, vec![B]),
                (16, vec![A]),
            ]
        );
        assert_eq!(s.units[3].retire_on_take, Some((16, A)));

        // Path 1: Worker 0 drains both A messages (15 and 16) in one batch
        // without returning to rmw_wait; worker 5 runs B (17); clock runs 14.
        {
            let gate = Arc::new(Gate::new(&s));
            let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
                &takes, false, &lanes,
            )));
            let events = Arc::new(Mutex::new(Vec::<(&'static str, u64)>::new()));

            assert_eq!(
                gate.wait_turn_for(20, 1, |_| panic!("no stall")),
                Turn::Serve(0)
            );
            let g_clk = Arc::clone(&gate);
            let tq_clk = Arc::clone(&tq);
            let ev_clk = Arc::clone(&events);
            let clk = std::thread::spawn(move || {
                let rec = tq_clk
                    .lock()
                    .unwrap()
                    .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, 14);
                g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                    panic!("clock take(14) stalled: {st:?}")
                });
                ev_clk.lock().unwrap().push(("clock", rec.k));
                assert_eq!(
                    g_clk.wait_turn_for(20, 1, |_| panic!("no stall")),
                    Turn::NoMore
                );
            });

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(1)
            );
            assert_eq!(s.units[1].ready, vec![A]);

            let g_w0 = Arc::clone(&gate);
            let tq_w0 = Arc::clone(&tq);
            let ev_w0 = Arc::clone(&events);
            let w0 = std::thread::spawn(move || {
                let mut batch = Vec::new();
                for _ in 0..2 {
                    let rec = tq_w0
                        .lock()
                        .unwrap()
                        .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                        .rec
                        .unwrap();
                    g_w0.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                        panic!("batch take({}) stalled: {st:?}", rec.k)
                    });
                    batch.push(rec.k);
                    ev_w0.lock().unwrap().push(("w0_a", rec.k));
                }
                assert_eq!(batch, vec![15, 16]);
                loop {
                    match g_w0.wait_turn_for(0, 0, |_| panic!("no stall")) {
                        Turn::YieldSibling => std::thread::yield_now(),
                        Turn::Exhausted => break,
                        other => panic!("unexpected w0 turn {other:?}"),
                    }
                }
            });

            // Worker 5 serves unit 2 ([B]) at k=12 once worker 0 parks on
            // take_turn_for(15) and never sees A ready at k=12.
            let w5_turn = loop {
                match gate.wait_turn_for(5, 0, |_| panic!("no stall")) {
                    Turn::YieldSibling => std::thread::yield_now(),
                    Turn::Serve(idx) => break idx,
                    other => panic!("unexpected w5 turn {other:?}"),
                }
            };
            assert_eq!(w5_turn, 2);
            assert_eq!(s.units[2].ready, vec![B]);
            let rec = tq
                .lock()
                .unwrap()
                .serve(Some(0), B, TakeKind::Message, "sub:/b#0")
                .rec
                .unwrap();
            assert_eq!(rec.k, 17);
            gate.take_turn_for(5, 0, rec.k, rec.entity, |st| {
                panic!("w5 take(17) stalled: {st:?}")
            });
            events.lock().unwrap().push(("w5_b", rec.k));
            loop {
                match gate.wait_turn_for(5, 0, |_| panic!("no stall")) {
                    Turn::YieldSibling => std::thread::yield_now(),
                    Turn::Exhausted => break,
                    other => panic!("unexpected w5 end turn {other:?}"),
                }
            }

            w0.join().unwrap();
            clk.join().unwrap();
            assert_eq!(
                *events.lock().unwrap(),
                vec![("clock", 14), ("w0_a", 15), ("w0_a", 16), ("w5_b", 17)]
            );
            assert_eq!(gate.served(), s.units.len());
            assert_eq!(tq.lock().unwrap().unserved(), 0);
        }

        // Path 2: Worker 0 takes 15 and returns to rmw_wait, then takes 16
        // from unit 3 ((16, [A])) while worker 5 takes 17 from unit 2 ([B]).
        {
            let gate = Arc::new(Gate::new(&s));
            let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
                &takes, false, &lanes,
            )));
            let events = Arc::new(Mutex::new(Vec::<(&'static str, u64)>::new()));

            assert_eq!(
                gate.wait_turn_for(20, 1, |_| panic!("no stall")),
                Turn::Serve(0)
            );
            let g_clk = Arc::clone(&gate);
            let tq_clk = Arc::clone(&tq);
            let ev_clk = Arc::clone(&events);
            let clk = std::thread::spawn(move || {
                let rec = tq_clk
                    .lock()
                    .unwrap()
                    .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                    .rec
                    .unwrap();
                g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                    panic!("clock take(14) stalled: {st:?}")
                });
                ev_clk.lock().unwrap().push(("clock", rec.k));
                assert_eq!(
                    g_clk.wait_turn_for(20, 1, |_| panic!("no stall")),
                    Turn::NoMore
                );
            });

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(1)
            );
            let g_w0 = Arc::clone(&gate);
            let tq_w0 = Arc::clone(&tq);
            let ev_w0 = Arc::clone(&events);
            let w0 = std::thread::spawn(move || {
                let rec15 = tq_w0
                    .lock()
                    .unwrap()
                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                    .rec
                    .unwrap();
                assert_eq!(rec15.k, 15);
                g_w0.take_turn_for(0, 0, rec15.k, rec15.entity, |_| panic!("no stall"));
                ev_w0.lock().unwrap().push(("a", rec15.k));

                let next = loop {
                    match g_w0.wait_turn_for(0, 0, |_| panic!("no stall")) {
                        Turn::YieldSibling => std::thread::yield_now(),
                        Turn::Serve(idx) => break idx,
                        other => panic!("unexpected w0 second turn {other:?}"),
                    }
                };
                assert_eq!(next, 3);
                let rec16 = tq_w0
                    .lock()
                    .unwrap()
                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                    .rec
                    .unwrap();
                assert_eq!(rec16.k, 16);
                g_w0.take_turn_for(0, 0, rec16.k, rec16.entity, |_| panic!("no stall"));
                ev_w0.lock().unwrap().push(("a", rec16.k));

                loop {
                    match g_w0.wait_turn_for(0, 0, |_| panic!("no stall")) {
                        Turn::YieldSibling => std::thread::yield_now(),
                        Turn::Exhausted => break,
                        other => panic!("unexpected w0 end turn {other:?}"),
                    }
                }
            });

            let w5_turn = loop {
                match gate.wait_turn_for(5, 0, |_| panic!("no stall")) {
                    Turn::YieldSibling => std::thread::yield_now(),
                    Turn::Serve(idx) => break idx,
                    other => panic!("unexpected w5 turn {other:?}"),
                }
            };
            assert_eq!(w5_turn, 2);
            let rec17 = tq
                .lock()
                .unwrap()
                .serve(Some(0), B, TakeKind::Message, "sub:/b#0")
                .rec
                .unwrap();
            gate.take_turn_for(5, 0, rec17.k, rec17.entity, |_| panic!("no stall"));
            events.lock().unwrap().push(("b", rec17.k));
            loop {
                match gate.wait_turn_for(5, 0, |_| panic!("no stall")) {
                    Turn::YieldSibling => std::thread::yield_now(),
                    Turn::Exhausted => break,
                    other => panic!("unexpected w5 end turn {other:?}"),
                }
            }

            w0.join().unwrap();
            clk.join().unwrap();
            assert_eq!(
                *events.lock().unwrap(),
                vec![("clock", 14), ("a", 15), ("a", 16), ("b", 17)]
            );
            assert_eq!(gate.served(), s.units.len());
            assert_eq!(tq.lock().unwrap().unserved(), 0);
        }
    }

    #[test]
    fn shared_lane_timer_first_keeps_pre_clock_pin_for_separate_worker_callbacks() {
        // Worker 0 waits for A at k=8; worker 5 waits for [A, GUARD] at k=10
        // and emits a timer output at k=11; /clock advances at k=13; then
        // worker 0 takes A at k=14 and worker 5 separately takes A at k=15.
        // Because k=14 and k=15 are on different workers (not a same-thread
        // batch/drain), wait(10)'s continuation unit for A must stay pinned at
        // k=12 (before /clock at 13) so the executor does not observe the later
        // clock tick and fire an extra timer before serving A.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 7,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            wait(8, 0, RMW_RET_OK, &[A]),
            wait(10, 5, RMW_RET_OK, &[A, GUARD]),
        ];
        let takes = [take(13, 1, CLOCK), take(14, 0, A), take(15, 5, A)];
        let mut wait_outputs = HashMap::new();
        wait_outputs.insert(10u64, 11u64);

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(
            summary,
            vec![
                (7, vec![CLOCK]),
                (8, vec![A]),
                (10, vec![GUARD]),
                (12, vec![A]),
            ]
        );
        assert_eq!(s.units[3].retire_on_take, Some((15, A)));
    }

    #[test]
    fn shared_lane_multi_message_drain_preserves_order_and_never_matches_future_wait() {
        // Worker 0 waits once at k=10 for A and drains three non-empty A
        // messages (k=11, 12, 13) before a sibling wait at k=14 reports A
        // ready for a fourth take at k=15. FIFO matching must never attach
        // k=11..13 to the later wait(14), and all four A takes replay in
        // recorded order.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [wait(10, 0, RMW_RET_OK, &[A]), wait(14, 5, RMW_RET_OK, &[A])];
        let takes = [
            take(11, 0, A),
            take(12, 0, A),
            take(13, 0, A),
            take(15, 5, A),
        ];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(matched.get(&11), Some(&10));
        assert_eq!(matched.get(&12), Some(&10));
        assert_eq!(matched.get(&13), Some(&10));
        assert_eq!(matched.get(&15), Some(&14));

        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(summary, vec![(11, vec![A]), (15, vec![A])]);

        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        for want_k in [11u64, 12, 13] {
            let rec = tq
                .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                .rec
                .unwrap();
            assert_eq!(rec.k, want_k);
            gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
        }
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(1)
        );
        let rec15 = tq
            .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
            .rec
            .unwrap();
        assert_eq!(rec15.k, 15);
        gate.take_turn_for(0, 0, rec15.k, rec15.entity, |_| panic!("no stall"));
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_guarded_drain_retires_subscription_preserving_guard_and_supports_second_callback(
    ) {
        // Worker 0 waits A at k=10 and takes A at k=11; sibling wait(12)
        // reports [B, A, GUARD]; worker 5 takes B at k=13; worker 0 takes A at
        // k=14 and an empty A take at k=15.
        // Wait(12) splits into (13, [B]) and (14, [A, GUARD]).
        // Both runtime paths must succeed cleanly on the same schedule:
        //   Path 1 (guarded drain): W0 drains 11, 14, and empty 15 without
        //     waiting again while W5 takes B at 13 -> take_turn_for(14, A)
        //     retires A from unit 2 while keeping GUARD, so take_turn_for(15)
        //     passes without stalling and the next wait serves unit 2 with
        //     ONLY [GUARD] (no duplicate A readiness).
        //   Path 2 (guarded second callback): W0 takes 11 and exits, W5 serves
        //     [B] and takes 13, then rmw_wait serves [A, GUARD] unretired so
        //     callback 2 starts on A and drains 14 and empty 15.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[B, A, GUARD]),
        ];
        let mut empty_a = take(15, 0, A);
        empty_a.taken = false;
        let takes = [take(11, 0, A), take(13, 5, B), take(14, 0, A), empty_a];

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<_> = s
            .units
            .iter()
            .map(|u| (u.key, u.ready.clone(), u.retire_on_take))
            .collect();
        assert_eq!(
            summary,
            vec![
                (11, vec![A], Some((11, A))),
                (13, vec![B], Some((13, B))),
                (14, vec![A, GUARD], Some((14, A))),
            ]
        );

        // Path 1: guarded drain in a single callback on W0 while W5 runs B.
        {
            let gate = Arc::new(Gate::new(&s));
            let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
                &takes, false, &lanes,
            )));

            // W0 receives unit 0 ([A]) and takes k=11.
            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(0)
            );
            let rec11 = tq
                .lock()
                .unwrap()
                .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                .rec
                .unwrap();
            assert_eq!(rec11.k, 11);
            gate.take_turn_for(0, 0, rec11.k, rec11.entity, |_| panic!("no stall"));

            // W0 stays in callback 1 and calls take_turn_for(14, A), which
            // parks behind unit 1 ((13, [B])), then retires A from unit 2
            // ((14, [A, GUARD])) and drains empty take k=15 without stalling.
            let g_w0 = Arc::clone(&gate);
            let tq_w0 = Arc::clone(&tq);
            let w0 = std::thread::spawn(move || {
                for want_k in [14u64, 15] {
                    let rec = {
                        let served =
                            tq_w0
                                .lock()
                                .unwrap()
                                .serve(Some(0), A, TakeKind::Message, "sub:/a#0");
                        assert!(served.mismatch.is_none(), "{served:?}");
                        served.rec.expect("drain A take")
                    };
                    assert_eq!(rec.k, want_k);
                    g_w0.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                        panic!("guarded drain take {want_k} must not stall")
                    });
                }
            });

            // W5 serves unit 1 ([B]), takes k=13, and yields while W0 finishes
            // draining k=14 and k=15.
            loop {
                match gate.wait_turn_for(5, 0, |_| panic!("no stall")) {
                    Turn::YieldSibling => std::thread::yield_now(),
                    Turn::Serve(1) => {
                        assert_eq!(gate.retired_entity(1), None);
                        let rec13 = tq
                            .lock()
                            .unwrap()
                            .serve(Some(0), B, TakeKind::Message, "sub:/b#0")
                            .rec
                            .unwrap();
                        assert_eq!(rec13.k, 13);
                        gate.take_turn_for(5, 0, rec13.k, rec13.entity, |_| panic!("no stall"));
                        // Release W5's token so W0 wakes up for k=14 and k=15.
                        assert_eq!(
                            gate.wait_turn_for(5, 0, |_| panic!("no stall")),
                            Turn::YieldSibling
                        );
                        break;
                    }
                    other => panic!("unexpected W5 turn {other:?}"),
                }
            }
            w0.join().unwrap();

            // W0 finishes callback 1 and re-enters rmw_wait: receives unit 2
            // with A retired, leaving ONLY [GUARD] (no duplicate A readiness).
            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(2)
            );
            let retired = gate.retired_entity(2);
            assert_eq!(retired, Some(A));
            let effective_ready: Vec<EntityId> = s.units[2]
                .ready
                .iter()
                .copied()
                .filter(|&e| retired != Some(e))
                .collect();
            assert_eq!(effective_ready, vec![GUARD]);

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Exhausted
            );
            assert_eq!(gate.served(), s.units.len());
            assert_eq!(tq.lock().unwrap().unserved(), 0);
        }

        // Path 2: guarded second callback starts from unit 2 ([A, GUARD]).
        {
            let gate = Gate::new(&s);
            let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
            let mut a_callbacks_started = 0usize;
            let mut b_callbacks_started = 0usize;
            let mut guard_deliveries = 0usize;
            let mut taken_log: Vec<(EntityId, u64, bool)> = Vec::new();

            loop {
                match gate.wait_turn_for(0, 0, |_| panic!("no stall")) {
                    Turn::Serve(idx) => {
                        let retired = gate.retired_entity(idx);
                        assert_eq!(
                            retired, None,
                            "no entity retired when callbacks exit cleanly"
                        );
                        let ready: Vec<EntityId> = s.units[idx]
                            .ready
                            .iter()
                            .copied()
                            .filter(|&e| retired != Some(e))
                            .collect();
                        if ready.contains(&GUARD) {
                            guard_deliveries += 1;
                        }
                        if ready.contains(&A) {
                            a_callbacks_started += 1;
                            if a_callbacks_started == 1 {
                                let rec = tq
                                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                                    .rec
                                    .unwrap();
                                gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
                                taken_log.push((A, rec.k, rec.taken));
                            } else {
                                loop {
                                    let rec = tq
                                        .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                                        .rec
                                        .unwrap();
                                    gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                                        panic!("cb2 drain must not stall")
                                    });
                                    taken_log.push((A, rec.k, rec.taken));
                                    if !rec.taken {
                                        break;
                                    }
                                }
                            }
                        } else if ready.contains(&B) {
                            b_callbacks_started += 1;
                            let rec = tq
                                .serve(Some(0), B, TakeKind::Message, "sub:/b#0")
                                .rec
                                .unwrap();
                            gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
                            taken_log.push((B, rec.k, rec.taken));
                        }
                    }
                    Turn::Exhausted => break,
                    other => panic!("unexpected turn {other:?}"),
                }
            }

            assert_eq!(a_callbacks_started, 2);
            assert_eq!(b_callbacks_started, 1);
            assert_eq!(guard_deliveries, 1);
            assert_eq!(
                taken_log,
                vec![(A, 11, true), (B, 13, true), (A, 14, true), (A, 15, false)]
            );
            assert_eq!(gate.served(), s.units.len());
            assert_eq!(tq.unserved(), 0);
        }
    }

    #[test]
    fn shared_lane_cross_lane_pending_take_does_not_stall_behind_retired_guarded_unit() {
        // Lane 0 (shared 0, 5) has a guarded drain unit (14, [A, GUARD]) whose
        // A is retired by W0's take(14); lane 1 (/clock) has a pending
        // take(15, CLOCK) between W0's take(14) and empty take(16).
        // Even with no sibling worker available to serve [GUARD] mid-drain,
        // lane 1's take(15) must not stall behind the retired guarded unit.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 9,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[B, A, GUARD]),
        ];
        let mut empty_a = take(16, 0, A);
        empty_a.taken = false;
        let takes = [
            take(11, 0, A),
            take(13, 5, B),
            take(14, 0, A),
            take(15, 1, CLOCK),
            empty_a,
        ];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let gate = Arc::new(Gate::new(&s));
        let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
            &takes, false, &lanes,
        )));
        let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));

        assert_eq!(
            gate.wait_turn_for(20, 1, |_| panic!("clock wait must not stall")),
            Turn::Serve(0)
        );
        let g_clk = Arc::clone(&gate);
        let tq_clk = Arc::clone(&tq);
        let ev_clk = Arc::clone(&events);
        let clk = std::thread::spawn(move || {
            let rec = tq_clk
                .lock()
                .unwrap()
                .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                .rec
                .unwrap();
            assert_eq!(rec.k, 15);
            g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                panic!("cross-lane clock take(15) stalled behind retired guarded unit: {st:?}")
            });
            ev_clk.lock().unwrap().push("clock_15");
            assert_eq!(
                g_clk.wait_turn_for(20, 1, |_| panic!("clock tail must not stall")),
                Turn::NoMore
            );
        });

        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(1)
        );
        let rec11 = tq
            .lock()
            .unwrap()
            .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
            .rec
            .unwrap();
        gate.take_turn_for(0, 0, rec11.k, rec11.entity, |_| panic!("no stall"));
        events.lock().unwrap().push("a_11");

        let g_w0 = Arc::clone(&gate);
        let tq_w0 = Arc::clone(&tq);
        let ev_w0 = Arc::clone(&events);
        let w0 = std::thread::spawn(move || {
            for (want_k, label) in [(14u64, "a_14"), (16u64, "a_16_empty")] {
                let rec = tq_w0
                    .lock()
                    .unwrap()
                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, want_k);
                g_w0.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                    panic!("drain take({want_k}) stalled: {st:?}")
                });
                ev_w0.lock().unwrap().push(label);
            }
        });

        loop {
            match gate.wait_turn_for(5, 0, |_| panic!("no stall")) {
                Turn::YieldSibling => std::thread::yield_now(),
                Turn::Serve(2) => {
                    let rec13 = tq
                        .lock()
                        .unwrap()
                        .serve(Some(0), B, TakeKind::Message, "sub:/b#0")
                        .rec
                        .unwrap();
                    assert_eq!(rec13.k, 13);
                    gate.take_turn_for(5, 0, rec13.k, rec13.entity, |_| panic!("no stall"));
                    events.lock().unwrap().push("b_13");
                    assert_eq!(
                        gate.wait_turn_for(5, 0, |_| panic!("no stall")),
                        Turn::YieldSibling
                    );
                    break;
                }
                other => panic!("unexpected W5 turn {other:?}"),
            }
        }

        w0.join().unwrap();
        clk.join().unwrap();

        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(3)
        );
        assert_eq!(gate.retired_entity(3), Some(A));
        let remaining_ready: Vec<EntityId> = s.units[3]
            .ready
            .iter()
            .copied()
            .filter(|&e| gate.retired_entity(3) != Some(e))
            .collect();
        assert_eq!(remaining_ready, vec![GUARD]);
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(
            *events.lock().unwrap(),
            vec!["a_11", "b_13", "a_14", "clock_15", "a_16_empty"]
        );
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.lock().unwrap().unserved(), 0);
    }

    #[test]
    fn shared_lane_clock_intervening_guarded_drain_and_second_callback() {
        // Shared lane (0, 5) plus separate /clock lane 1.
        // Wait(10, W0, [A]), Take(11, W0, A), sibling Wait(12, W5, [A, GUARD]),
        // /clock Take(13, lane 1), W0 Take(14, A) and empty Take(15, A).
        // Wait(12) is pinned to key=12 (< take_k=14) because /clock(13) falls
        // between w.k and take_k.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();

        // Variant A: /clock wait preceded Wait(12) (at k=9), /clock take at k=13.
        let waits_early = [
            WaitRec {
                k: 9,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, GUARD]),
        ];
        let mut empty_a = take(15, 0, A);
        empty_a.taken = false;
        let takes_early = [take(11, 0, A), take(13, 1, CLOCK), take(14, 0, A), empty_a];
        let s_early = Schedule::build_with_lanes(
            &waits_early,
            &takes_early,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        assert_eq!(s_early.units[2].key, 12);
        assert_eq!(s_early.units[2].ready, vec![A, GUARD]);
        assert_eq!(s_early.units[2].retire_on_take, Some((14, A)));

        // Path 1 (drain inside callback 1 without returning to rmw_wait).
        {
            let gate = Arc::new(Gate::new(&s_early));
            let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
                &takes_early,
                false,
                &lanes,
            )));
            let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));

            assert_eq!(
                gate.wait_turn_for(20, 1, |_| panic!("no stall")),
                Turn::Serve(0)
            );
            let g_clk = Arc::clone(&gate);
            let tq_clk = Arc::clone(&tq);
            let ev_clk = Arc::clone(&events);
            let clk = std::thread::spawn(move || {
                let rec = tq_clk
                    .lock()
                    .unwrap()
                    .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, 13);
                g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                    panic!("clock take(13) stalled on guarded clock-pinned unit: {st:?}")
                });
                ev_clk.lock().unwrap().push("clock_13");
                assert_eq!(
                    g_clk.wait_turn_for(20, 1, |_| panic!("no stall")),
                    Turn::NoMore
                );
            });

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(1)
            );
            for (want_k, label) in [(11u64, "a_11"), (14u64, "a_14"), (15u64, "a_15_empty")] {
                let rec = tq
                    .lock()
                    .unwrap()
                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, want_k);
                gate.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                    panic!("guarded drain take({want_k}) stalled: {st:?}")
                });
                events.lock().unwrap().push(label);
            }
            clk.join().unwrap();

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(2)
            );
            assert_eq!(gate.retired_entity(2), Some(A));
            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Exhausted
            );
            assert_eq!(
                *events.lock().unwrap(),
                vec!["a_11", "clock_13", "a_14", "a_15_empty"]
            );
            assert_eq!(gate.served(), s_early.units.len());
            assert_eq!(tq.lock().unwrap().unserved(), 0);
        }

        // Path 2 (callback 1 exits after 11; callback 2 starts from unit 2 before /clock(13)).
        {
            let gate = Arc::new(Gate::new(&s_early));
            let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
                &takes_early,
                false,
                &lanes,
            )));
            let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));

            assert_eq!(
                gate.wait_turn_for(20, 1, |_| panic!("no stall")),
                Turn::Serve(0)
            );
            let g_clk = Arc::clone(&gate);
            let tq_clk = Arc::clone(&tq);
            let ev_clk = Arc::clone(&events);
            let clk = std::thread::spawn(move || {
                let rec = tq_clk
                    .lock()
                    .unwrap()
                    .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, 13);
                g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                    panic!("clock take(13) stalled on second-callback path: {st:?}")
                });
                ev_clk.lock().unwrap().push("clock_13");
                assert_eq!(
                    g_clk.wait_turn_for(20, 1, |_| panic!("no stall")),
                    Turn::NoMore
                );
            });

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(1)
            );
            let rec11 = tq
                .lock()
                .unwrap()
                .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                .rec
                .unwrap();
            gate.take_turn_for(0, 0, rec11.k, rec11.entity, |_| panic!("no stall"));
            events.lock().unwrap().push("a_11");

            // Callback 1 exited: next wait receives full [A, GUARD] BEFORE /clock(13).
            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(2)
            );
            assert_eq!(gate.retired_entity(2), None);
            events.lock().unwrap().push("unit2_wait_pre_clock");
            for (want_k, label) in [(14u64, "a_14"), (15u64, "a_15_empty")] {
                let rec = tq
                    .lock()
                    .unwrap()
                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, want_k);
                gate.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                    panic!("cb2 take({want_k}) stalled: {st:?}")
                });
                events.lock().unwrap().push(label);
            }
            clk.join().unwrap();
            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Exhausted
            );
            assert_eq!(
                *events.lock().unwrap(),
                vec![
                    "a_11",
                    "unit2_wait_pre_clock",
                    "clock_13",
                    "a_14",
                    "a_15_empty"
                ]
            );
            assert_eq!(gate.served(), s_early.units.len());
            assert_eq!(tq.lock().unwrap().unserved(), 0);
        }

        // Variant B: /clock wait itself lands AFTER Wait(12) (Wait(13, CLOCK),
        // Take(14, CLOCK), W0 drain Take(15, A) + empty Take(16, A)).
        let waits_mid = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, GUARD]),
            WaitRec {
                k: 13,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
        ];
        let mut empty_mid = take(16, 0, A);
        empty_mid.taken = false;
        let takes_mid = [
            take(11, 0, A),
            take(14, 1, CLOCK),
            take(15, 0, A),
            empty_mid,
        ];
        let s_mid = Schedule::build_with_lanes(
            &waits_mid,
            &takes_mid,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let gate = Arc::new(Gate::new(&s_mid));
        let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
            &takes_mid, false, &lanes,
        )));
        let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));

        let g_clk = Arc::clone(&gate);
        let tq_clk = Arc::clone(&tq);
        let ev_clk = Arc::clone(&events);
        let clk = std::thread::spawn(move || {
            assert_eq!(
                g_clk.wait_turn_for(20, 1, |st| {
                    panic!("clock wait(13) stalled behind guarded drain unit: {st:?}")
                }),
                Turn::Serve(2)
            );
            let rec = tq_clk
                .lock()
                .unwrap()
                .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                .rec
                .unwrap();
            assert_eq!(rec.k, 14);
            g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                panic!("clock take(14) stalled: {st:?}")
            });
            ev_clk.lock().unwrap().push("clock_14");
            assert_eq!(
                g_clk.wait_turn_for(20, 1, |_| panic!("no stall")),
                Turn::NoMore
            );
        });

        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        for (want_k, label) in [(11u64, "a_11"), (15u64, "a_15"), (16u64, "a_16_empty")] {
            let rec = tq
                .lock()
                .unwrap()
                .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                .rec
                .unwrap();
            assert_eq!(rec.k, want_k);
            gate.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                panic!("mid-clock drain take({want_k}) stalled: {st:?}")
            });
            events.lock().unwrap().push(label);
        }
        clk.join().unwrap();

        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(1)
        );
        assert_eq!(gate.retired_entity(1), Some(A));
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(
            *events.lock().unwrap(),
            vec!["a_11", "clock_14", "a_15", "a_16_empty"]
        );
        assert_eq!(gate.served(), s_mid.units.len());
        assert_eq!(tq.lock().unwrap().unserved(), 0);
    }

    #[test]
    fn shared_lane_clock_intervening_unguarded_drain_and_second_callback() {
        // Same clock-intervening shape as above, with unguarded [A] on Wait(12).
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 9,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A]),
        ];
        let mut empty_a = take(15, 0, A);
        empty_a.taken = false;
        let takes = [take(11, 0, A), take(13, 1, CLOCK), take(14, 0, A), empty_a];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        assert_eq!(s.units[2].key, 12);
        assert_eq!(s.units[2].ready, vec![A]);
        assert_eq!(s.units[2].retire_on_take, Some((14, A)));

        // Path 1: drain inside callback 1 retires unguarded unit 2 completely.
        {
            let gate = Arc::new(Gate::new(&s));
            let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
                &takes, false, &lanes,
            )));
            let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));

            assert_eq!(
                gate.wait_turn_for(20, 1, |_| panic!("no stall")),
                Turn::Serve(0)
            );
            let g_clk = Arc::clone(&gate);
            let tq_clk = Arc::clone(&tq);
            let ev_clk = Arc::clone(&events);
            let clk = std::thread::spawn(move || {
                let rec = tq_clk
                    .lock()
                    .unwrap()
                    .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, 13);
                g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                    panic!("clock take(13) stalled on unguarded clock-pinned unit: {st:?}")
                });
                ev_clk.lock().unwrap().push("clock_13");
                assert_eq!(
                    g_clk.wait_turn_for(20, 1, |_| panic!("no stall")),
                    Turn::NoMore
                );
            });

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(1)
            );
            for (want_k, label) in [(11u64, "a_11"), (14u64, "a_14"), (15u64, "a_15_empty")] {
                let rec = tq
                    .lock()
                    .unwrap()
                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, want_k);
                gate.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                    panic!("unguarded drain take({want_k}) stalled: {st:?}")
                });
                events.lock().unwrap().push(label);
            }
            clk.join().unwrap();

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Exhausted
            );
            assert_eq!(
                *events.lock().unwrap(),
                vec!["a_11", "clock_13", "a_14", "a_15_empty"]
            );
            assert_eq!(gate.served(), s.units.len());
            assert_eq!(tq.lock().unwrap().unserved(), 0);
        }

        // Path 2: callback 1 exits after 11; unit 2 serves [A] before /clock(13).
        {
            let gate = Arc::new(Gate::new(&s));
            let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
                &takes, false, &lanes,
            )));
            let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));

            assert_eq!(
                gate.wait_turn_for(20, 1, |_| panic!("no stall")),
                Turn::Serve(0)
            );
            let g_clk = Arc::clone(&gate);
            let tq_clk = Arc::clone(&tq);
            let ev_clk = Arc::clone(&events);
            let clk = std::thread::spawn(move || {
                let rec = tq_clk
                    .lock()
                    .unwrap()
                    .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, 13);
                g_clk.take_turn_for(20, 1, rec.k, rec.entity, |st| {
                    panic!("clock take(13) stalled on unguarded cb2 path: {st:?}")
                });
                ev_clk.lock().unwrap().push("clock_13");
                assert_eq!(
                    g_clk.wait_turn_for(20, 1, |_| panic!("no stall")),
                    Turn::NoMore
                );
            });

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(1)
            );
            let rec11 = tq
                .lock()
                .unwrap()
                .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                .rec
                .unwrap();
            gate.take_turn_for(0, 0, rec11.k, rec11.entity, |_| panic!("no stall"));
            events.lock().unwrap().push("a_11");

            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(2)
            );
            assert_eq!(gate.retired_entity(2), None);
            events.lock().unwrap().push("unit2_wait_pre_clock");
            for (want_k, label) in [(14u64, "a_14"), (15u64, "a_15_empty")] {
                let rec = tq
                    .lock()
                    .unwrap()
                    .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                    .rec
                    .unwrap();
                assert_eq!(rec.k, want_k);
                gate.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                    panic!("unguarded cb2 take({want_k}) stalled: {st:?}")
                });
                events.lock().unwrap().push(label);
            }
            clk.join().unwrap();
            assert_eq!(
                gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Exhausted
            );
            assert_eq!(
                *events.lock().unwrap(),
                vec![
                    "a_11",
                    "unit2_wait_pre_clock",
                    "clock_13",
                    "a_14",
                    "a_15_empty"
                ]
            );
            assert_eq!(gate.served(), s.units.len());
            assert_eq!(tq.lock().unwrap().unserved(), 0);
        }
    }

    #[test]
    fn shared_lane_stale_wait_give_back_succeeds_when_sibling_retired_later_unit() {
        // W0 retires a later delivery (unit 2: [A, GUARD]) and parks behind
        // lane 1's unit 1 ([CLOCK]). Lane 1 receives Turn::Serve(1); while
        // lane 1 still holds unit 1 (before stale_wait runs), another thread
        // runs skip_retired. Lane 1 then returns unit 1 via give_back_for:
        // st.next must still equal idx + 1 so unit 1 is restored cleanly.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            WaitRec {
                k: 12,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            wait(13, 5, RMW_RET_OK, &[A, GUARD]),
        ];
        let takes = [take(11, 0, A), take(13, 1, CLOCK), take(14, 0, A)];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let gate = Arc::new(Gate::new(&s));
        let tq = Arc::new(Mutex::new(TakeQueues::new_with_lanes(
            &takes, false, &lanes,
        )));

        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        let rec11 = tq
            .lock()
            .unwrap()
            .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
            .rec
            .unwrap();
        gate.take_turn_for(0, 0, rec11.k, rec11.entity, |_| panic!("no stall"));

        // W0 retires unit 2 ((14, [A, GUARD])) at entry and parks behind unit 1.
        let g_w0 = Arc::clone(&gate);
        let tq_w0 = Arc::clone(&tq);
        let w0 = std::thread::spawn(move || {
            let rec14 = tq_w0
                .lock()
                .unwrap()
                .serve(Some(0), A, TakeKind::Message, "sub:/a#0")
                .rec
                .unwrap();
            assert_eq!(rec14.k, 14);
            g_w0.take_turn_for(0, 0, rec14.k, rec14.entity, |st| {
                panic!("drain take(14) stalled after stale give_back: {st:?}")
            });
        });

        // Wait until W0 has entered take_turn_for(14) (releasing holder and
        // marking unit 2 retired), then serve unit 1 to lane 1.
        assert_eq!(
            gate.wait_turn_for(20, 1, |_| panic!("no stall")),
            Turn::Serve(1)
        );
        // While lane 1 still holds freshly served unit 1 (before stale_wait),
        // sibling W5 enters wait_turn_for, invoking skip_retired synchronously.
        assert_eq!(
            gate.wait_turn_for(5, 0, |_| panic!("no stall")),
            Turn::YieldSibling
        );
        // Lane 1 discovers a stale wait and gives unit 1 back: must succeed
        // without panicking or losing unit 1.
        gate.give_back_for(20, 1, 1);

        // Lane 1 retries and receives unit 1 again, takes /clock, and finishes.
        assert_eq!(
            gate.wait_turn_for(20, 1, |_| panic!("no stall")),
            Turn::Serve(1)
        );
        let rec13 = tq
            .lock()
            .unwrap()
            .serve(Some(1), CLOCK, TakeKind::Message, "sub:/clock#0")
            .rec
            .unwrap();
        gate.take_turn_for(20, 1, rec13.k, rec13.entity, |_| panic!("no stall"));
        assert_eq!(
            gate.wait_turn_for(20, 1, |_| panic!("no stall")),
            Turn::NoMore
        );

        w0.join().unwrap();
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(2)
        );
        assert_eq!(gate.retired_entity(2), Some(A));
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(gate.served(), s.units.len());
        assert_eq!(tq.lock().unwrap().unserved(), 0);
    }

    #[test]
    fn shared_lane_end_watchdog_reports_stalled_callback_while_deferred_guard_queued() {
        // W0 retires unit 2 ([A, GUARD]) into deferred_guards[0] so st.next
        // reaches the end with deferred_guard_count == 1, then stalls inside
        // its drain callback. Another lane polling rmw_wait must keep the end
        // watchdog active and report the stalled callback once.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 9,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 5, RMW_RET_OK, &[A, GUARD]),
        ];
        let takes = [take(11, 0, A), take(14, 0, A)];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let gate = Gate::new(&s);

        assert_eq!(
            gate.wait_turn_for(20, 1, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        assert_eq!(
            gate.wait_turn_for(20, 1, |_| panic!("no stall")),
            Turn::NoMore
        );
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(1)
        );
        gate.take_turn_for(0, 0, 11, A, |_| panic!("no stall"));
        // Retires unit 2 into deferred_guards[0]; st.next == 3 == units.len().
        gate.take_turn_for(0, 0, 14, A, |_| panic!("no stall"));

        // Lane 1 polls while W0 is stalled inside its drain callback.
        let mut stalls = Vec::new();
        assert_eq!(
            gate.wait_turn_for(20, 1, |st| stalls.push(st)),
            Turn::NoMore
        );
        assert!(
            stalls.is_empty(),
            "first poll arms end_watch without firing early"
        );
        // Fast-forward end_watch past WATCHDOG to exercise the real threshold
        // check deterministically with no sleep.
        {
            let mut st = gate.state.lock().unwrap();
            let (at, _) = st
                .end_watch
                .as_mut()
                .expect("end_watch must arm even while deferred_guards is non-empty");
            *at = at.checked_sub(WATCHDOG).unwrap();
        }
        assert_eq!(
            gate.wait_turn_for(20, 1, |st| stalls.push(st)),
            Turn::NoMore
        );
        assert_eq!(
            stalls.len(),
            1,
            "stalled drain callback must be reported once while deferred guard is queued"
        );
        assert_eq!(stalls[0].holder_thread, 0);
        assert_eq!(stalls[0].waiting_thread, 1);
        // Subsequent polls do not double-report.
        assert_eq!(
            gate.wait_turn_for(20, 1, |_| panic!("reported once")),
            Turn::NoMore
        );

        // Once W0 recovers and returns to rmw_wait, it serves its deferred
        // guard and replay exhausts cleanly.
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(2)
        );
        assert_eq!(gate.retired_entity(2), Some(A));
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(gate.served(), s.units.len());
    }

    #[test]
    fn shared_lane_elides_blocked_sibling_polls_and_preserves_positive_timeout_and_output_waits() {
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        const GUARD: EntityId = 99;

        // 1. Busy span whose re-attach HAS overdue-timer evidence (k=18 has
        //    timeout_ns == 0 and a wait output):
        //    - k=12: infinite-timeout RMW_RET_OK guard wake omitting A -> ELIDE.
        //    - k=13: RMW_RET_OK with timeout_ns == 0 omitting A (independent
        //      timer already due on entry) -> PRESERVE.
        //    - k=14: RMW_RET_OK with timeout_ns > 0 omitting A (independent
        //      wall/steady timer armed) -> PRESERVE.
        //    - k=15: RMW_RET_TIMEOUT with timeout_ns == 0 omitting A -> PRESERVE.
        //    - k=16: RMW_RET_TIMEOUT with timeout_ns > 0 omitting A -> PRESERVE.
        //    - k=17: infinite-timeout RMW_RET_OK with A STILL attached -> PRESERVE.
        //    - k=18: re-attach of A with timeout_ns == 0 and wait output -> PRESERVE.
        //    - k=20: worker 0's own wait -> PRESERVE.
        let waits = [
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![A, GUARD],
                ready: vec![A],
            },
            WaitRec {
                k: 12,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 13,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: 0,
                attached: vec![GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 14,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: 20_000_000,
                attached: vec![GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 15,
                thread: 5,
                ret: RMW_RET_TIMEOUT,
                timeout_ns: 0,
                attached: vec![GUARD],
                ready: vec![],
            },
            WaitRec {
                k: 16,
                thread: 5,
                ret: RMW_RET_TIMEOUT,
                timeout_ns: 20_000_000,
                attached: vec![GUARD],
                ready: vec![],
            },
            WaitRec {
                k: 17,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![A, GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 18,
                thread: 5,
                ret: RMW_RET_TIMEOUT,
                timeout_ns: 0,
                attached: vec![A, GUARD],
                ready: vec![],
            },
            WaitRec {
                k: 20,
                thread: 0,
                ret: RMW_RET_TIMEOUT,
                timeout_ns: 20_000_000,
                attached: vec![A, GUARD],
                ready: vec![],
            },
        ];
        // Note: k=17 re-attaches A with timeout_ns == -1 (not overdue), so put
        // k=18 (overdue re-attach) BEFORE k=17 to test k=12..16 against an
        // overdue re-attach, and keep k=17 as a separate full-attached test.
        let mut waits_overdue = waits.to_vec();
        waits_overdue.retain(|w| w.k != 17);
        let takes = [take(11, 0, A)];
        let wait_outputs: HashMap<u64, u64> = [(18, 19)].into_iter().collect();
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits_overdue,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let keys: Vec<u64> = s.units.iter().map(|u| u.key).collect();
        assert_eq!(
            keys,
            vec![11, 13, 14, 15, 16, 18, 20],
            "only infinite-timeout RMW_RET_OK wait omitting A (12) before overdue re-attach (18) \
             must be elided; finite-timeout (13, 14) and RMW_RET_TIMEOUT (15, 16) waits stay"
        );

        // Full-attached infinite-timeout wait (k=17) before overdue re-attach (k=18)
        // is also preserved because A is not omitted.
        let waits_full = [
            waits[0].clone(),
            waits[6].clone(), // k=17: attached=[A, GUARD], timeout_ns=-1
            waits[7].clone(), // k=18: overdue re-attach
            waits[8].clone(), // k=20
        ];
        let s_full = Schedule::build_with_lanes(
            &waits_full,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let full_keys: Vec<u64> = s_full.units.iter().map(|u| u.key).collect();
        assert_eq!(full_keys, vec![11, 17, 18, 20]);

        // 2. Independent non-publishing ROS-time timer in another callback group:
        //    worker 5 omits A (locked by worker 0) with infinite timeout (-1)
        //    and wakes on GUARD, while worker 0's re-attach (k=20) has NO
        //    overdue-timer evidence (timeout_ns != 0, no wait output). Wait 12
        //    MUST be preserved!
        let indep_waits = [
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![A, GUARD],
                ready: vec![A],
            },
            WaitRec {
                k: 12,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 20,
                thread: 0,
                ret: RMW_RET_TIMEOUT,
                timeout_ns: 20_000_000,
                attached: vec![A, GUARD],
                ready: vec![],
            },
        ];
        let s_indep = Schedule::build_with_lanes(
            &indep_waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let indep_keys: Vec<u64> = s_indep.units.iter().map(|u| u.key).collect();
        assert_eq!(
            indep_keys,
            vec![11, 12, 20],
            "group-omitted infinite-timeout wait with no overdue re-attach must be preserved for independent timers"
        );
    }

    #[test]
    fn shared_lane_splits_timer_and_take_window_and_strips_untaken_non_guards() {
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            // Window 0 (k=10): timer output AND ready sub A taken at k=12.
            // Must split into timer-first [GUARD] at k=10 (first=true) and
            // [A] at k=12 (first=false) so a sibling worker's rcl_wait_set_clear
            // while the timer runs cannot wipe A from wait_set_.
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: 0,
                attached: vec![A, GUARD],
                ready: vec![A, GUARD],
            },
            // Window 1 (k=20): timer due (timeout_ns == 0) with ready sub A
            // that was wiped by a sibling in recording (no take matched here;
            // taken later on wait k=30). Untaken non-guard A must be stripped,
            // leaving only [GUARD].
            WaitRec {
                k: 20,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: 0,
                attached: vec![A, GUARD],
                ready: vec![A, GUARD],
            },
            // Window 2 (k=30): A taken cleanly at k=31.
            WaitRec {
                k: 30,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![A, GUARD],
                ready: vec![A, GUARD],
            },
        ];
        let takes = [take(12, 0, A), take(31, 5, A)];
        let wait_outputs: HashMap<u64, u64> = [(10, 11), (20, 21)].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let summary: Vec<(u64, bool, Vec<EntityId>)> = s
            .units
            .iter()
            .map(|u| (u.key, u.first, u.ready.clone()))
            .collect();
        assert_eq!(
            summary,
            vec![
                (10, true, vec![GUARD]),
                (12, false, vec![A]),
                (20, true, vec![GUARD]),
                (31, true, vec![A, GUARD]),
            ]
        );
        assert_eq!(s.split_windows, 1);
    }

    #[test]
    fn shared_lane_gate_hands_off_token_when_mutually_exclusive_entity_reattaches() {
        // Threads 0 and 5 share lane 0; thread 1 is the /clock lane.
        // While thread 0 holds A (k=10..11), sibling thread 5 waits with A
        // omitted (k=12), proving A belongs to a MutuallyExclusive group.
        // Between A's take (k=11) and the timer wait (k=20), /clock ticks at
        // k=15.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![A, GUARD],
                ready: vec![A],
            },
            WaitRec {
                k: 12,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 14,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            WaitRec {
                k: 20,
                thread: 0,
                ret: RMW_RET_TIMEOUT,
                timeout_ns: 0,
                attached: vec![A, GUARD],
                ready: vec![],
            },
        ];
        let takes = [take(11, 0, A), take(15, 1, CLOCK)];
        let wait_outputs: HashMap<u64, u64> = [(20, 21)].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        assert!(
            s.mutex_entities.get(&0).is_some_and(|set| set.contains(&A)),
            "A omitted on sibling wait must be classified as MutuallyExclusive"
        );
        // Unit order: 0: (lane 0, k=11, [A]), 1: (lane 1, k=14, [CLOCK]), 2: (lane 0, k=20, []).
        assert_eq!(s.units.len(), 3);
        let gate = Arc::new(Gate::new(&s));

        // Live worker 10 takes unit 0 and enters take_turn_for(k=11, A).
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[A], |_| panic!("no stall")),
            Turn::Serve(0)
        );
        gate.take_turn_for(10, 0, 11, A, |_| panic!("no stall"));

        // While worker 10 is inside /a's callback, A is omitted on worker 11:
        // worker 11 MUST yield (never release worker 10 mid-callback).
        assert_eq!(
            gate.wait_turn_for_attached(11, 0, &[], |_| panic!("no stall")),
            Turn::YieldSibling
        );

        // Worker 10 finishes /a's callback and sets can_be_taken_from = true,
        // BEFORE worker 10 re-enters rmw_wait. Worker 11 wins wait_mutex_ and
        // enters rmw_wait with A re-attached: Gate hands off worker 10's token,
        // parks worker 11 until the /clock thread finishes unit 1, and then
        // serves unit 2 directly to worker 11 (never YieldSibling!).
        let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));
        let g_w11 = Arc::clone(&gate);
        let ev_w11 = Arc::clone(&events);
        let w11 = std::thread::spawn(move || {
            let turn = g_w11.wait_turn_for_attached(11, 0, &[A], |_| panic!("no stall"));
            ev_w11.lock().unwrap().push("w11_served_timer");
            turn
        });

        // Clock thread (lane 1) is now unblocked by worker 11's handoff and
        // runs unit 1 BEFORE worker 11 receives unit 2.
        assert_eq!(
            gate.wait_turn_for_attached(20, 1, &[CLOCK], |_| panic!("no stall")),
            Turn::Serve(1)
        );
        gate.take_turn_for(20, 1, 15, CLOCK, |_| panic!("no stall"));
        events.lock().unwrap().push("clock_ran");
        assert_eq!(
            gate.wait_turn_for_attached(20, 1, &[CLOCK], |_| panic!("no stall")),
            Turn::NoMore
        );
        assert_eq!(w11.join().unwrap(), Turn::Serve(2));
        assert_eq!(
            *events.lock().unwrap(),
            vec!["clock_ran", "w11_served_timer"]
        );

        // Runtime omission -> re-attach handoff also works for timer waits even
        // when the recording did not omit A during window 20:
        // Worker 10 sees A omitted while worker 11 runs timer -> YieldSibling.
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[], |_| panic!("no stall")),
            Turn::YieldSibling
        );
        // Once worker 11 unlocks can_be_taken_from = true, worker 10 enters
        // with A re-attached -> hands off worker 11's token and reaches Exhausted.
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[A], |_| panic!("no stall")),
            Turn::Exhausted
        );

        // Negative control: when A is NEVER omitted in recording or runtime
        // (Reentrant / non-omitting caller), a sibling wait with A attached
        // must STILL yield Turn::YieldSibling rather than releasing the holder.
        let non_mutex_waits = [wait(10, 0, RMW_RET_OK, &[A]), wait(20, 5, RMW_RET_OK, &[B])];
        let non_mutex_takes = [take(11, 0, A), take(21, 5, B)];
        let s_reentrant = Schedule::build_with_lanes(
            &non_mutex_waits,
            &non_mutex_takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        assert!(s_reentrant.mutex_entities.is_empty());
        let g_re = Gate::new(&s_reentrant);
        assert_eq!(
            g_re.wait_turn_for_attached(10, 0, &[A, B], |_| panic!("no stall")),
            Turn::Serve(0)
        );
        g_re.take_turn_for(10, 0, 11, A, |_| panic!("no stall"));
        assert_eq!(
            g_re.wait_turn_for_attached(11, 0, &[A, B], |_| panic!("no stall")),
            Turn::YieldSibling
        );
    }

    #[test]
    fn shared_lane_batched_sibling_takes_across_multiple_waits_do_not_drop_ready_units() {
        // Worker 0 produces two consecutive waits reporting B ready (k=20, k=30)
        // while worker 5 is busy after taking B from k=10; worker 5 then pops
        // both queued B entries (k=31, k=32) without calling rmw_wait in
        // between. Both takes are backed by distinct intervening waits (+2
        // entity epoch credit), so neither may be misclassified as a drain
        // take on k=10 (which would strip B from k=20/k=30 and drop a message).
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(10, 5, RMW_RET_OK, &[B]),
            wait(20, 0, RMW_RET_OK, &[A, B]),
            wait(30, 0, RMW_RET_OK, &[A, B]),
            wait(40, 5, RMW_RET_OK, &[B]),
        ];
        let takes = [
            take(11, 5, B),
            take(21, 0, A),
            take(31, 0, A),
            take(32, 5, B),
            take(33, 5, B),
            take(41, 5, B),
        ];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(matched.get(&11), Some(&10));
        assert_eq!(
            matched.get(&32),
            Some(&20),
            "first batched sibling take must bind to wait(20), not drain onto wait(10)"
        );
        assert_eq!(
            matched.get(&33),
            Some(&30),
            "second batched sibling take must bind to wait(30), not drain onto wait(10)"
        );
        assert_eq!(matched.get(&41), Some(&40));

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let b_units = s.units.iter().filter(|u| u.ready.contains(&B)).count();
        let a_units = s.units.iter().filter(|u| u.ready.contains(&A)).count();
        assert_eq!(b_units, 4, "all 4 recorded B takes must keep a ready unit");
        assert_eq!(a_units, 2, "both A takes must keep a ready unit");
    }

    #[test]
    fn shared_lane_two_groups_timer_unit_does_not_inherit_post_output_sub_b_omission() {
        // Two separate MutuallyExclusive callback groups: Group A owns the
        // timer and entity A; Group B owns entity B.
        // Wait k=10 runs Timer A (emits output at k=12) and then picks Sub B
        // (locked before Take k=15).
        // Sibling thread 5 waits at k=11 omitting A (during Timer A) and at
        // k=14 omitting B (after Timer A finished and Group B was locked).
        // The leading timer unit must only carry locked_entities=[A], NOT B,
        // so attaching [B] while Timer A runs never clears Timer A's token.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: 0,
                attached: vec![A, B, GUARD],
                ready: vec![B, GUARD],
            },
            WaitRec {
                k: 11,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![B, GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 14,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![A, GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 20,
                thread: 0,
                ret: RMW_RET_TIMEOUT,
                timeout_ns: 20_000_000,
                attached: vec![A, B, GUARD],
                ready: vec![],
            },
        ];
        let takes = [take(15, 0, B)];
        let wait_outputs: HashMap<u64, u64> = [(10, 12)].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let timer_unit = &s.units[0];
        assert_eq!(timer_unit.key, 10);
        assert!(timer_unit.first);
        assert_eq!(
            timer_unit.locked_entities,
            vec![A],
            "leading timer unit must not inherit post-output Group B omission"
        );
        let sub_unit = s
            .units
            .iter()
            .find(|u| !u.first && u.ready == vec![B])
            .expect("split continuation unit for B");
        assert_eq!(sub_unit.locked_entities, vec![B]);

        let gate = Gate::new(&s);
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[A, B], |_| panic!("no stall")),
            Turn::Serve(0)
        );
        // While Timer A holds Group A, sibling attaches Group B ([B] only):
        // must yield rather than clearing Timer A's token early.
        assert_eq!(
            gate.wait_turn_for_attached(11, 0, &[B], |_| panic!("no stall")),
            Turn::YieldSibling
        );
        // Once Timer A finishes and unlocks Group A, sibling attaches [A, B]
        // and hands off Timer A's token cleanly to advance to the next unit.
        assert_eq!(
            gate.wait_turn_for_attached(11, 0, &[A, B], |_| panic!("no stall")),
            Turn::Serve(1)
        );
    }

    #[test]
    fn shared_lane_two_groups_continuation_sub_unit_does_not_inherit_timer_lock_and_end_replay_early(
    ) {
        // Final window k=10 has Timer A (Group A, output k=12, omitted at
        // k=11) followed by split continuation Sub B (Group B, Take k=15).
        // When worker 10 is served the final continuation unit [B] and locks
        // Group B before calling rmw_take(B), a sibling worker entering
        // rmw_wait with Group A's entity [A] attached must yield instead of
        // handing off worker 10's token and falsely declaring Turn::Exhausted.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: 0,
                attached: vec![A, B, GUARD],
                ready: vec![B, GUARD],
            },
            WaitRec {
                k: 11,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![B, GUARD],
                ready: vec![GUARD],
            },
            WaitRec {
                k: 16,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![A, GUARD],
                ready: vec![GUARD],
            },
        ];
        let takes = [take(15, 0, B)];
        let wait_outputs: HashMap<u64, u64> = [(10, 12)].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        // Pick the final schedule with only window 0's timer + continuation units
        // (remove the trailing k=16 wait so the continuation unit [B] is last).
        let final_waits = [waits[0].clone(), waits[1].clone()];
        let s_final = Schedule::build_with_lanes(
            &final_waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        assert_eq!(s_final.units.len(), 3);
        // Unit 0: Timer A (k=10, locked=[A]); Unit 1: k=11 guard; Unit 2: final [B] (k=15, locked=[]).
        assert_eq!(s_final.units[0].locked_entities, vec![A]);
        assert_eq!(s_final.units[2].ready, vec![B]);
        assert!(
            !s_final.units[2].locked_entities.contains(&A),
            "continuation unit [B] must not inherit Timer A's lock on A"
        );
        // Also verify when B IS a known mutex entity (from full waits with k=16).
        let sub_unit = s
            .units
            .iter()
            .find(|u| !u.first && u.ready == vec![B])
            .expect("continuation unit [B]");
        assert_eq!(sub_unit.locked_entities, vec![B]);

        let gate = Gate::new(&s_final);
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[A, B], |_| panic!("no stall")),
            Turn::Serve(0)
        );
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[A, B], |_| panic!("no stall")),
            Turn::Serve(1)
        );
        // Worker 10 is served the final continuation unit [B].
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[A, B], |_| panic!("no stall")),
            Turn::Serve(2)
        );
        // Before worker 10 calls rmw_take(B), sibling worker 11 enters rmw_wait
        // with Group A's entity [A] attached (and Group B omitted): must NOT
        // declare Turn::Exhausted prematurely!
        assert_eq!(
            gate.wait_turn_for_attached(11, 0, &[A], |_| panic!("no stall")),
            Turn::YieldSibling
        );
        // Worker 10 completes its final take and returns to rmw_wait -> Exhausted.
        gate.take_turn_for(10, 0, 15, B, |_| panic!("no stall"));
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[A, B], |_| panic!("no stall")),
            Turn::Exhausted
        );
    }

    #[test]
    fn shared_lane_timer_sub_split_keeps_continuation_before_intervening_clock_tick() {
        // Shared lane 0 has Wait(10) with Timer output (k=11) AND Sub B taken
        // at k=15, while separate /clock lane 1 takes CLOCK at k=13.
        // Splitting Wait(10) must place [B]'s extra rmw_wait return BEFORE
        // /clock(13) runs (so rcl_wait checks timers at pre-clock ROS time),
        // while take_turn_for(15, B) still waits for /clock(13) to execute
        // before B's callback runs.
        const D: EntityId = 4;
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();

        // Case 1: /clock wait at k=12, /clock take at k=13, Sub B take at k=15.
        let waits_mid = [
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: 0,
                attached: vec![B, GUARD],
                ready: vec![B, GUARD],
            },
            WaitRec {
                k: 12,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
        ];
        let takes_mid = [take(13, 1, CLOCK), take(15, 0, B)];
        let wait_outputs: HashMap<u64, u64> = [(10, 11)].into_iter().collect();
        let s_mid = Schedule::build_with_lanes(
            &waits_mid,
            &takes_mid,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let cont = s_mid
            .units
            .iter()
            .find(|u| !u.first && u.ready == vec![B])
            .expect("continuation unit [B]");
        assert!(
            cont.key < 13,
            "continuation unit key ({}) must precede /clock take k=13",
            cont.key
        );

        let gate = Arc::new(Gate::new(&s_mid));
        let events = Arc::new(Mutex::new(Vec::<&'static str>::new()));

        // Worker 10 runs Timer (unit 0).
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[B], |_| panic!("no stall")),
            Turn::Serve(0)
        );
        events.lock().unwrap().push("timer_ran");

        // Clock thread (lane 1) enters rmw_wait -> served [CLOCK] wait (unit 1)
        // and parks in take_turn_for(13, CLOCK) because unit 2 ([B]) has key 12 < 13.
        let g_clk = Arc::clone(&gate);
        let ev_clk = Arc::clone(&events);
        let clk_handle = std::thread::spawn(move || {
            assert_eq!(
                g_clk.wait_turn_for_attached(20, 1, &[CLOCK], |_| panic!("no stall")),
                Turn::Serve(1)
            );
            g_clk.take_turn_for(20, 1, 13, CLOCK, |_| panic!("no stall"));
            ev_clk.lock().unwrap().push("clock_applied");
            assert_eq!(
                g_clk.wait_turn_for_attached(20, 1, &[CLOCK], |_| panic!("no stall")),
                Turn::NoMore
            );
        });

        // Worker 10 re-enters rmw_wait: receives continuation [B] (unit 2)
        // BEFORE /clock(13) runs its callback, then parks in take_turn_for(15, B)
        // until /clock(13) finishes.
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[B], |_| panic!("no stall")),
            Turn::Serve(2)
        );
        events.lock().unwrap().push("sub_b_wait_returned");
        gate.take_turn_for(10, 0, 15, B, |_| panic!("no stall"));
        events.lock().unwrap().push("sub_b_took");
        clk_handle.join().unwrap();
        assert_eq!(
            gate.wait_turn_for_attached(10, 0, &[B], |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(
            *events.lock().unwrap(),
            vec![
                "timer_ran",
                "sub_b_wait_returned",
                "clock_applied",
                "sub_b_took"
            ]
        );

        // Case 2: /clock wait preceded Wait(10) (k=9), sibling D took at k=13,
        // /clock took at k=14, and Sub B took at k=16. Continuation [B] must
        // stay AFTER D(13) and strictly BEFORE /clock(14).
        let waits_early_clk = [
            WaitRec {
                k: 9,
                thread: 1,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![CLOCK],
                ready: vec![CLOCK],
            },
            WaitRec {
                k: 10,
                thread: 0,
                ret: RMW_RET_OK,
                timeout_ns: 0,
                attached: vec![B, D, GUARD],
                ready: vec![B, GUARD],
            },
            WaitRec {
                k: 12,
                thread: 5,
                ret: RMW_RET_OK,
                timeout_ns: -1,
                attached: vec![B, D, GUARD],
                ready: vec![D],
            },
        ];
        let takes_early_clk = [take(13, 5, D), take(14, 1, CLOCK), take(16, 0, B)];
        let s_early = Schedule::build_with_lanes(
            &waits_early_clk,
            &takes_early_clk,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let summary: Vec<(u32, u64, bool, Vec<EntityId>)> = s_early
            .units
            .iter()
            .map(|u| (u.thread, u.key, u.first, u.ready.clone()))
            .collect();
        assert_eq!(
            summary,
            vec![
                (1, 9, true, vec![CLOCK]),
                (0, 10, true, vec![GUARD]),
                (0, 13, true, vec![D]),
                (0, 13, false, vec![B]),
            ]
        );
    }

    #[test]
    fn shared_lane_empty_take_with_unmatched_sibling_wait_preserves_unit_and_supports_drain() {
        // W1 takes B from W0's wait(10) without calling rmw_wait itself. W0's
        // wait(20) reports [A, B]; W1 pops B from the shared ready queue and is
        // preempted before its take. W0 finishes A and waits again (wait(22)),
        // which sees B still ready. W0 wins take(23, B, true) on its own
        // wait(22); W1 then gets the empty take(24, B, false) while wait(20)'s
        // B is still unmatched (available_waits > 0).
        let lanes = LaneMap::from_pairs(&[(0, 1)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A, B]),
            wait(20, 0, RMW_RET_OK, &[A, B]),
            wait(22, 0, RMW_RET_OK, &[B]),
            wait(30, 0, RMW_RET_OK, &[B]),
        ];
        let mut empty_b = take(24, 1, B);
        empty_b.taken = false;
        let takes = [
            take(11, 0, A),
            take(12, 1, B),
            take(21, 0, A),
            take(23, 0, B),
            empty_b,
            take(31, 1, B),
        ];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(
            matched.get(&24),
            Some(&20),
            "empty take with unmatched sibling wait(20) must bind to wait(20), not stale wait(10)"
        );

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert_eq!(
            summary,
            vec![
                (11, vec![A]),
                (12, vec![B]),
                (21, vec![A]),
                (23, vec![B]),
                (24, vec![B]),
                (31, vec![B]),
            ],
            "no unit may be dropped for empty take k=24"
        );
        assert_eq!(s.units[4].retire_on_take, Some((24, B)));

        // Path A: shared ready queue / single-take callbacks. Every unit served,
        // all 6 takes consumed.
        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        let mut replayed = Vec::new();
        loop {
            match gate.wait_turn_for(0, 0, |_| panic!("no stall")) {
                Turn::Serve(idx) => {
                    let ent = s.units[idx].ready[0];
                    let served = tq.serve(Some(0), ent, TakeKind::Message, "sub");
                    assert!(served.mismatch.is_none(), "{served:?}");
                    let rec = served.rec.expect("recorded take");
                    gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
                    replayed.push((rec.k, rec.entity, rec.taken));
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
        }
        assert_eq!(
            replayed,
            vec![
                (11, A, true),
                (12, B, true),
                (21, A, true),
                (23, B, true),
                (24, B, false),
                (31, B, true),
            ]
        );
        assert_eq!(tq.unserved(), 0);

        // Path B: drain callback takes empty k=24 directly after k=23 without
        // rmw_wait; take_turn_for(24, B) retires unit 4.
        let gate_d = Gate::new(&s);
        let mut tq_d = TakeQueues::new_with_lanes(&takes, false, &lanes);
        for (expected_idx, unit) in s.units.iter().enumerate().take(4) {
            assert_eq!(
                gate_d.wait_turn_for(0, 0, |_| panic!("no stall")),
                Turn::Serve(expected_idx)
            );
            let ent = unit.ready[0];
            let rec = tq_d
                .serve(Some(0), ent, TakeKind::Message, "sub")
                .rec
                .unwrap();
            gate_d.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
        }
        let rec24 = tq_d
            .serve(Some(0), B, TakeKind::Message, "sub")
            .rec
            .unwrap();
        assert_eq!((rec24.k, rec24.taken), (24, false));
        gate_d.take_turn_for(0, 0, rec24.k, rec24.entity, |_| {
            panic!("drain must not stall")
        });
        assert_eq!(
            gate_d.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(5)
        );
        let rec31 = tq_d
            .serve(Some(0), B, TakeKind::Message, "sub")
            .rec
            .unwrap();
        assert_eq!((rec31.k, rec31.taken), (31, true));
        gate_d.take_turn_for(0, 0, rec31.k, rec31.entity, |_| panic!("no stall"));
        assert_eq!(
            gate_d.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Exhausted
        );
        assert_eq!(tq_d.unserved(), 0);
    }

    #[test]
    fn shared_lane_empty_drain_take_does_not_drop_sibling_delivery() {
        // Thread 0 takes A at k=11 and later drains an empty A take at k=15.
        // Thread 1 returns from wait(12) with A ready and pauses before its
        // take. Thread 2 returns from wait(13) with A ready and takes the
        // queued message at k=14. Thread 0 finds nothing at k=15. A new
        // message arrives and thread 1 takes it at k=16 without waiting again.
        // The empty k=15 must not claim wait(12), or wait(12) holds both 15
        // and 16, keeps only the empty take, and thread 1's delivery is lost.
        let lanes = LaneMap::from_pairs(&[(0, 1), (0, 2)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 1, RMW_RET_OK, &[A]),
            wait(13, 2, RMW_RET_OK, &[A]),
        ];
        let mut empty_a = take(15, 0, A);
        empty_a.taken = false;
        let takes = [take(11, 0, A), take(14, 2, A), empty_a, take(16, 1, A)];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(
            matched.get(&16),
            Some(&12),
            "thread 1's successful take k=16 must bind to its own wait(12): {matched:?}"
        );
        assert_eq!(
            matched.get(&15),
            Some(&10),
            "empty drain take k=15 must stay on thread 0's wait(10): {matched:?}"
        );

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert!(
            s.units
                .iter()
                .any(|u| u.retire_on_take == Some((16, A)) || (u.key == 16 && u.ready == vec![A])),
            "schedule must keep a delivery unit for take k=16: {summary:?}"
        );
        assert!(
            !s.units.iter().any(|u| u.retire_on_take == Some((15, A))),
            "empty drain take k=15 must not own a delivery unit: {summary:?}"
        );

        // Drain path: thread 0 takes k=11, thread 2 takes k=14, then thread 0
        // drains empty k=15 directly without returning to rmw_wait.
        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        assert_eq!(
            gate.wait_turn_for(0, 0, |_| panic!("no stall")),
            Turn::Serve(0)
        );
        for want_k in [11u64, 14] {
            let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
            assert!(served.mismatch.is_none(), "{served:?}");
            let rec = served.rec.expect("take");
            assert_eq!((rec.k, rec.taken), (want_k, true));
            gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
            if want_k == 11 {
                assert_eq!(
                    gate.wait_turn_for(0, 0, |_| panic!("no stall")),
                    Turn::Serve(1)
                );
            }
        }
        let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
        let rec = served.rec.expect("empty take");
        assert_eq!((rec.k, rec.taken), (15, false));
        gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
            panic!("empty drain must not stall")
        });

        // Thread 1's later successful take k=16 must still be delivered.
        let mut delivered = None;
        loop {
            match gate.wait_turn_for(0, 0, |_| panic!("no stall")) {
                Turn::Serve(_) => {
                    let served = tq.serve(Some(0), A, TakeKind::Message, "sub:/a#0");
                    assert!(served.mismatch.is_none(), "{served:?}");
                    let rec = served.rec.expect("take");
                    gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
                    delivered = Some((rec.k, rec.taken));
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
        }
        assert_eq!(
            delivered,
            Some((16, true)),
            "sibling thread 1's delivery k=16 was lost"
        );
        assert_eq!(tq.unserved(), 0);
    }

    #[test]
    fn shared_lane_empty_drain_take_keeps_sibling_delivery_after_owner_took_other_entity() {
        // Thread 1 returns from wait(12) with [A, B] ready and takes B at
        // k=14, a different entity, before its take of A. Thread 0 takes A at
        // k=11 and later drains an empty A take at k=15. Thread 1 then takes
        // A at k=16 without waiting again. Thread 1's take of B must not end
        // the reservation of wait(12)'s A entry for k=16, or the empty k=15
        // claims wait(12), which then holds both 15 and 16, keeps only the
        // empty take, and thread 1's A delivery is lost.
        let lanes = LaneMap::from_pairs(&[(0, 1)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 1, RMW_RET_OK, &[A, B]),
        ];
        let mut empty_a = take(15, 0, A);
        empty_a.taken = false;
        let takes = [take(11, 0, A), take(14, 1, B), empty_a, take(16, 1, A)];

        let matched = match_takes_to_waits(&waits, &takes, &lanes);
        assert_eq!(
            matched.get(&16),
            Some(&12),
            "thread 1's successful take k=16 must bind to its own wait(12): {matched:?}"
        );
        assert_eq!(
            matched.get(&15),
            Some(&10),
            "empty drain take k=15 must stay on thread 0's wait(10): {matched:?}"
        );

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, Vec<EntityId>)> =
            s.units.iter().map(|u| (u.key, u.ready.clone())).collect();
        assert!(
            s.units
                .iter()
                .any(|u| u.retire_on_take == Some((16, A)) || (u.key == 16 && u.ready == vec![A])),
            "schedule must keep a delivery unit for take k=16: {summary:?}"
        );
        assert!(
            !s.units.iter().any(|u| u.retire_on_take == Some((15, A))),
            "empty drain take k=15 must not own a delivery unit: {summary:?}"
        );

        // Replay in recorded take order: each served unit yields the next
        // recorded take of its entity. Thread 0 drains empty k=15 directly
        // after k=14 without returning to rmw_wait.
        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        let mut replayed = Vec::new();
        loop {
            match gate.wait_turn_for(0, 0, |_| panic!("no stall")) {
                Turn::Serve(idx) => {
                    let ent = s.units[idx]
                        .ready
                        .iter()
                        .copied()
                        .find(|&e| e != GUARD)
                        .expect("unit with a take entity");
                    let served = tq.serve(Some(0), ent, TakeKind::Message, "sub");
                    assert!(served.mismatch.is_none(), "{served:?}");
                    let rec = served.rec.expect("recorded take");
                    gate.take_turn_for(0, 0, rec.k, rec.entity, |_| panic!("no stall"));
                    replayed.push((rec.k, rec.entity, rec.taken));
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
            if replayed.last().map(|r| r.0) == Some(14) {
                let served = tq.serve(Some(0), A, TakeKind::Message, "sub");
                let rec = served.rec.expect("empty take");
                assert_eq!((rec.k, rec.taken), (15, false));
                gate.take_turn_for(0, 0, rec.k, rec.entity, |_| {
                    panic!("empty drain must not stall")
                });
                replayed.push((rec.k, rec.entity, rec.taken));
            }
        }
        assert!(
            replayed.contains(&(16, A, true)),
            "sibling thread 1's A delivery k=16 was lost: {replayed:?}"
        );
    }

    #[test]
    fn shared_lane_clock_pin_does_not_jump_ahead_of_earlier_take_on_different_subscription() {
        // Worker 0 waits once at k=5 with [A, C] ready, takes A at k=6 and C
        // at k=9. Sibling worker 5 waits at k=8 with [A] ready, and /clock
        // ticks at k=11. Worker 0 then takes A at k=13 without returning to
        // rmw_wait. Pinning wait(8)'s unit to k=8 places it ahead of worker
        // 0's earlier take(9, C) from the same wait, stalling take_turn_for(9, C)
        // until the 5 s watchdog fires because unit(8) cannot retire until
        // take(13, A).
        const C: EntityId = 3;
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            wait(5, 0, RMW_RET_OK, &[A, C]),
            wait(8, 5, RMW_RET_OK, &[A]),
            wait(10, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [
            take(6, 0, A),
            take(9, 0, C),
            take(11, 9, CLOCK),
            take(13, 0, A),
        ];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &HashSet::new(),
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<_> = s
            .units
            .iter()
            .map(|u| (u.key, u.thread, u.ready.clone(), u.retire_on_take))
            .collect();
        assert_eq!(
            summary,
            vec![
                (6, 0, vec![A], Some((6, A))),
                (9, 0, vec![C], Some((9, C))),
                (10, 9, vec![CLOCK], None),
                (13, 0, vec![A], Some((13, A))),
            ],
            "unit released by take(13, A) must not be placed before earlier take(9, C) on thread 0"
        );

        let gate = Arc::new(Gate::new(&s));
        let g_clk = Arc::clone(&gate);
        let clk_thread = std::thread::spawn(move || {
            assert_eq!(
                g_clk.wait_turn_for(9, 9, |st| panic!("clock wait stalled: {st:?}")),
                Turn::Serve(2)
            );
            g_clk.take_turn_for(9, 9, 11, CLOCK, |st| panic!("clock take stalled: {st:?}"));
            assert_eq!(
                g_clk.wait_turn_for(9, 9, |st| panic!("clock exit stalled: {st:?}")),
                Turn::NoMore
            );
        });

        assert_eq!(
            gate.wait_turn_for(0, 0, |st| panic!("w0 wait stalled: {st:?}")),
            Turn::Serve(0)
        );
        gate.take_turn_for(0, 0, 6, A, |st| panic!("w0 take 6 stalled: {st:?}"));
        gate.take_turn_for(0, 0, 9, C, |st| panic!("w0 take 9 stalled: {st:?}"));
        gate.take_turn_for(0, 0, 13, A, |st| panic!("w0 take 13 stalled: {st:?}"));
        assert_eq!(
            gate.wait_turn_for(0, 0, |st| panic!("w0 exit stalled: {st:?}")),
            Turn::Exhausted
        );
        clk_thread.join().unwrap();

        // Also cover the case where thread 0 never previously took A at all:
        // it waits for [C] at k=5, worker 5 waits for [A] at k=8, thread 0
        // takes C at k=9, /clock ticks at k=11, and thread 0 takes A at k=13.
        let waits_no_prior_a = [
            wait(5, 0, RMW_RET_OK, &[C]),
            wait(8, 5, RMW_RET_OK, &[A]),
            wait(10, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes_no_prior_a = [take(9, 0, C), take(11, 9, CLOCK), take(13, 0, A)];
        let s2 = Schedule::build_with_lanes(
            &waits_no_prior_a,
            &takes_no_prior_a,
            &clock_set(),
            &HashSet::new(),
            &lanes,
            &HashMap::new(),
        );
        let summary2: Vec<_> = s2
            .units
            .iter()
            .map(|u| (u.key, u.thread, u.ready.clone(), u.retire_on_take))
            .collect();
        assert_eq!(
            summary2,
            vec![
                (9, 0, vec![C], Some((9, C))),
                (10, 9, vec![CLOCK], None),
                (13, 0, vec![A], Some((13, A))),
            ],
            "unit released by take(13, A) must not jump ahead of earlier take(9, C) even with no prior A take"
        );
    }

    #[test]
    fn seeded_random_shared_lane_traces_never_place_unit_before_earlier_same_wait_take() {
        const C: EntityId = 3;
        const D: EntityId = 4;
        const SUBS: [EntityId; 4] = [A, B, C, D];
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let mut rng: u64 = 0x5EED_1620_CAFE_BABE;
        let mut next_u64 = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            rng
        };

        let mut same_sub_violations = 0usize;
        let mut diff_sub_violations = 0usize;
        let mut checked_retires = 0usize;

        for _case in 0..2000 {
            let mut waits: Vec<WaitRec> = Vec::new();
            let mut takes: Vec<TakeRec> = Vec::new();
            let mut wait_outputs: HashMap<u64, u64> = HashMap::new();
            let mut k = 1u64;
            let n_steps = 8 + (next_u64() % 14) as usize;
            let mut pending_entities: Vec<EntityId> = Vec::new();

            for _ in 0..n_steps {
                let kind = next_u64() % 10;
                if kind < 4 {
                    let thr = if (next_u64() & 1) == 0 { 0 } else { 5 };
                    let mut ready = Vec::new();
                    let n_r = 1 + (next_u64() % 3) as usize;
                    for _ in 0..n_r {
                        let e = SUBS[(next_u64() as usize) % SUBS.len()];
                        if !ready.contains(&e) {
                            ready.push(e);
                            pending_entities.push(e);
                        }
                    }
                    if (next_u64() % 4) == 0 {
                        ready.push(GUARD);
                    }
                    let timeout_ns = if (next_u64() % 5) == 0 { 0 } else { -1 };
                    if (next_u64() % 6) == 0 {
                        wait_outputs.insert(k, k);
                    }
                    waits.push(WaitRec {
                        k,
                        thread: thr,
                        ret: RMW_RET_OK,
                        timeout_ns,
                        attached: vec![A, B, C, D, GUARD],
                        ready,
                    });
                } else if kind < 8 && !pending_entities.is_empty() {
                    let thr = if (next_u64() & 1) == 0 { 0 } else { 5 };
                    let idx = (next_u64() as usize) % pending_entities.len();
                    let e = pending_entities.swap_remove(idx);
                    takes.push(take(k, thr, e));
                } else {
                    waits.push(WaitRec {
                        k,
                        thread: 9,
                        ret: RMW_RET_OK,
                        timeout_ns: -1,
                        attached: vec![CLOCK],
                        ready: vec![CLOCK],
                    });
                    k += 1;
                    takes.push(take(k, 9, CLOCK));
                }
                k += 1;
            }

            let s = Schedule::build_with_lanes(
                &waits,
                &takes,
                &clock_set(),
                &guards,
                &lanes,
                &wait_outputs,
            );

            // Track each take's thread and wait epoch (index of latest wait by that thread).
            let mut take_info: HashMap<(u64, EntityId), (u32, Option<usize>)> = HashMap::new();
            let mut last_wait: HashMap<u32, usize> = HashMap::new();
            let mut wp = 0usize;
            for t in &takes {
                while wp < waits.len() && waits[wp].k <= t.k {
                    last_wait.insert(waits[wp].thread, wp);
                    wp += 1;
                }
                take_info.insert(
                    (t.k, t.entity),
                    (t.thread, last_wait.get(&t.thread).copied()),
                );
            }

            // Invariant: for every unit retired by (tk, ent) on thread thr in wait epoch ep,
            // no earlier take prev by the same thread in the same wait epoch has prev.k > u.key.
            for u in &s.units {
                let Some((tk, ent)) = u.retire_on_take else {
                    continue;
                };
                let Some(&(thr, ep)) = take_info.get(&(tk, ent)) else {
                    continue;
                };
                checked_retires += 1;
                for prev in &takes {
                    if prev.thread == thr
                        && prev.k < tk
                        && take_info.get(&(prev.k, prev.entity)).map(|x| x.1) == Some(ep)
                        && u.key < prev.k
                    {
                        if prev.entity == ent {
                            same_sub_violations += 1;
                        } else {
                            diff_sub_violations += 1;
                        }
                        break;
                    }
                }
            }
        }

        assert!(
            checked_retires > 1000,
            "anti-vacuity: checked {checked_retires} retire units"
        );
        assert_eq!(
            same_sub_violations + diff_sub_violations,
            0,
            "found {same_sub_violations} same-sub and {diff_sub_violations} diff-sub violations across 2000 seeded traces"
        );
    }

    #[test]
    fn shared_lane_intervening_wait_on_same_thread_preserves_pre_clock_pin() {
        // Thread 0 takes B at k=6, then returns to rmw_wait at k=7 before
        // taking A at k=10 from sibling worker 5's wait(4). Because thread 0
        // waited between k=6 and k=10 (prev_wait != cur_wait), wait(4)'s unit
        // must keep its pre-clock pin at k=4 ahead of /clock at k=9.
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let waits = [
            wait(2, 0, RMW_RET_OK, &[B]),
            wait(4, 5, RMW_RET_OK, &[A]),
            wait(7, 0, RMW_RET_OK, &[GUARD]),
            wait(8, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [take(6, 0, B), take(9, 9, CLOCK), take(10, 0, A)];
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let a_unit = s
            .units
            .iter()
            .find(|u| u.retire_on_take == Some((10, A)))
            .expect("unit for take(10, A)");
        assert_eq!(
            a_unit.key, 4,
            "intervening wait(7) on thread 0 must allow wait(4) to stay pinned at 4 before /clock(9)"
        );
    }

    #[test]
    fn shared_lane_prior_take_equal_to_pinned_key_keeps_pre_clock_pin() {
        // Thread 0 waits at k=5 for A and takes A at k=8. Sibling worker 5
        // waits at k=6 for [B, GUARD] with a timer output at k=7 (timer_first).
        // /clock ticks at k=9, so pinned = (9 - 1).max(6) = 8 == prev_k (8).
        // Because Gate::take_turn_for checks unit.key < k (strictly less),
        // pinning B's unit at k=8 does NOT block take(8, A) and must stay
        // pinned at k=8 before /clock(9).
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(5, 0, RMW_RET_OK, &[A]),
            wait(6, 5, RMW_RET_OK, &[B, GUARD]),
            wait(8, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [take(8, 0, A), take(9, 9, CLOCK), take(10, 0, B)];
        let mut wait_outputs = HashMap::new();
        wait_outputs.insert(6u64, 7u64);
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let b_unit = s
            .units
            .iter()
            .find(|u| u.retire_on_take == Some((10, B)))
            .expect("unit for take(10, B)");
        assert_eq!(
            b_unit.key, 8,
            "prev_k == pinned (8) must not suppress the pre-clock pin"
        );
    }

    #[test]
    fn shared_lane_timer_first_avoids_clock_pin_ahead_of_same_wait_prior_take() {
        // Worker 0 waits at k=5 for C; worker 5 waits at k=6 for [A, GUARD]
        // with a timer output at k=7 (timer_first). /clock ticks at k=9,
        // giving pinned = (9 - 1).max(6) = 8. Worker 0 takes C at k=10 (> 8)
        // and then takes A at k=12 without waiting again. In timer_first,
        // blocked_by_prior_take(12, 8) is true, so A's unit must stay at k=12
        // while GUARD remains at k=6.
        const C: EntityId = 3;
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(5, 0, RMW_RET_OK, &[C]),
            wait(6, 5, RMW_RET_OK, &[A, GUARD]),
            wait(8, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [take(9, 9, CLOCK), take(10, 0, C), take(12, 0, A)];
        let mut wait_outputs = HashMap::new();
        wait_outputs.insert(6u64, 7u64);
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &wait_outputs,
        );
        let summary: Vec<_> = s
            .units
            .iter()
            .map(|u| (u.key, u.ready.clone(), u.retire_on_take))
            .collect();
        assert!(
            summary.contains(&(6, vec![GUARD], None)),
            "timer_first guard unit must stay at k=6: {summary:?}"
        );
        assert!(
            summary.contains(&(12, vec![A], Some((12, A)))),
            "timer_first continuation unit blocked by prior take(10, C) must stay at k=12: {summary:?}"
        );
    }

    #[test]
    fn shared_lane_single_order_blocked_by_prior_take_splits_guard_unit() {
        // Non-timer_first window wait(8, 5, [A, GUARD]) has order=[(A, 13)]
        // and rest=[GUARD]. Because thread 0 took C at k=9 from wait(5)
        // without waiting again, raw_key(13)=8 is blocked by prev_k=9.
        // The order.len() <= 1 branch must split out (8, [GUARD]) and place
        // (13, [A]) at k=13 rather than dropping GUARD.
        const C: EntityId = 3;
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(5, 0, RMW_RET_OK, &[C]),
            wait(8, 5, RMW_RET_OK, &[A, GUARD]),
            wait(10, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [take(9, 0, C), take(11, 9, CLOCK), take(13, 0, A)];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<_> = s
            .units
            .iter()
            .map(|u| (u.key, u.ready.clone(), u.retire_on_take))
            .collect();
        assert_eq!(
            summary,
            vec![
                (8, vec![GUARD], None),
                (9, vec![C], Some((9, C))),
                (10, vec![CLOCK], None),
                (13, vec![A], Some((13, A))),
            ],
            "single-order blocked window with GUARD must split GUARD at w.k=8 and A at 13"
        );
    }

    #[test]
    fn shared_lane_multi_order_all_blocked_by_prior_take_splits_guard_unit() {
        // Non-timer_first window wait(8, 5, [A, B, GUARD]) has order=[(A, 13), (B, 14)]
        // and rest=[GUARD]. Thread 0 took C at k=9 from wait(5) and then takes
        // both A(13) and B(14) without waiting again, so EVERY entry in order
        // is blocked by a prior take (first_idx == None) and guard_split must
        // emit (8, [GUARD]) ahead of /clock(11) while A and B stay at 13 and 14.
        const C: EntityId = 3;
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(5, 0, RMW_RET_OK, &[C]),
            wait(8, 5, RMW_RET_OK, &[A, B, GUARD]),
            wait(10, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [
            take(9, 0, C),
            take(11, 9, CLOCK),
            take(13, 0, A),
            take(14, 0, B),
        ];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<_> = s
            .units
            .iter()
            .map(|u| (u.key, u.ready.clone(), u.retire_on_take))
            .collect();
        assert_eq!(
            summary,
            vec![
                (8, vec![GUARD], None),
                (9, vec![C], Some((9, C))),
                (10, vec![CLOCK], None),
                (13, vec![A], Some((13, A))),
                (14, vec![B], Some((14, B))),
            ],
            "multi-order window with all entries blocked must split GUARD at w.k=8"
        );
    }

    #[test]
    fn shared_lane_bt_navigator_eight_delivery_empty_in_b_take_does_not_drop_delivery_8() {
        // Reproduces the 8-delivery /bt_navigator (/in_a=A, /in_b=B, no /clock)
        // trace behind the /in_b delivery-8 divergence: 4 deliveries on /in_a
        // and 4 on /in_b, with worker 1 receiving an empty /in_b take from a
        // stale ready_q entry (worker 0's wait(30) saw [A, B], worker 1 popped
        // B and paused, worker 0 waited again at wait(32) and took delivery 7
        // on B, then worker 1 got empty B before delivery 8 on B).
        // Keeping PR 1662's match_shared_lane_takes ensures the empty take binds
        // to wait(30)'s unmatched B entry so delivery 8 is never left unserved.
        let lanes = LaneMap::from_pairs(&[(0, 1)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let waits = [
            wait(10, 0, RMW_RET_OK, &[A]),
            wait(12, 1, RMW_RET_OK, &[B]),
            wait(20, 0, RMW_RET_OK, &[A, B]),
            wait(24, 0, RMW_RET_OK, &[A]),
            wait(30, 0, RMW_RET_OK, &[A, B]),
            wait(32, 0, RMW_RET_OK, &[B]),
            wait(40, 0, RMW_RET_OK, &[B]),
        ];
        let mut empty_b = take(34, 1, B);
        empty_b.taken = false;
        let takes = [
            take(11, 0, A), // delivery 1: /in_a 10
            take(13, 1, B), // delivery 2: /in_b 100
            take(21, 0, A), // delivery 3: /in_a 20
            take(22, 1, B), // delivery 4: /in_b 200
            take(25, 0, A), // delivery 5: /in_a 30
            take(31, 0, A), // delivery 6: /in_a 40
            take(33, 0, B), // delivery 7: /in_b 300
            empty_b,        // stale ready_q empty take on /in_b
            take(41, 1, B), // delivery 8: /in_b 400
        ];

        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &guards,
            &lanes,
            &HashMap::new(),
        );
        let gate = Gate::new(&s);
        let mut tq = TakeQueues::new_with_lanes(&takes, false, &lanes);
        let mut delivered_a = 0usize;
        let mut delivered_b = 0usize;
        loop {
            match gate.wait_turn_for(0, 0, |st| panic!("replay stalled: {st:?}")) {
                Turn::Serve(idx) => {
                    let ent = s.units[idx].ready[0];
                    let name = if ent == A {
                        "sub:/in_a#0"
                    } else {
                        "sub:/in_b#0"
                    };
                    let served = tq.serve(Some(0), ent, TakeKind::Message, name);
                    assert!(served.mismatch.is_none(), "{served:?}");
                    let rec = served.rec.expect("recorded take");
                    gate.take_turn_for(0, 0, rec.k, rec.entity, |st| {
                        panic!("take stalled: {st:?}")
                    });
                    if rec.taken {
                        if ent == A {
                            delivered_a += 1;
                        } else {
                            delivered_b += 1;
                        }
                    }
                }
                Turn::Exhausted => break,
                other => panic!("unexpected turn {other:?}"),
            }
        }
        assert_eq!(
            (delivered_a, delivered_b),
            (4, 4),
            "all 8 deliveries must replay"
        );
        assert_eq!(tq.unserved(), 0, "takes_not_replayed must be 0");
    }
}
