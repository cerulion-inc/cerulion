// SPDX-License-Identifier: AGPL-3.0-only
//! A 1 kHz node keeps its grid on the wall clock, release only, on Linux.
//!
//! The live loop waits to a Period node's exact deadline, so a `period_ms = 1`
//! node whose tick takes 300 µs fires once per 1 ms slot. With the old 1 ms
//! floor on every wait, each fire landed about 300 µs later than the last until
//! a slot was passed and caught up with a double fire: roughly one fire in
//! four. Two wall-clock pins:
//!
//! - **The grid**: after the warm-up, on steps where the test thread was not
//!   descheduled by the OS scheduler or hypervisor (measured from the end of the
//!   step before, via wall time, `/proc/thread-self/schedstat` on-CPU and
//!   runqueue time, and tick wall duration), at most 2 % of judged gaps come less
//!   than half a period after the previous fire, and the median gap is the period
//!   (within 100 µs).
//! - **The wait after a slow step**: once the node is on its grid, the wait the
//!   loop sizes after a step that fired is the time left to the next deadline,
//!   not a whole period.
//!
//! Both judge wall time, so they live in the release latency tier: the
//! `test-latency` job runs this file on pushes to main
//! (`cargo test -p cerulion_core --test exact_deadline_grid_latency_test
//! --release -- --nocapture --test-threads=1`), and no pull-request shard does,
//! because a loaded shared runner delays the park's wake and the node then
//! catches up in double fires that say nothing about the code. Linux only: the
//! grid needs a park that wakes within a few hundred µs of its deadline, and
//! macOS parks in a degraded nap. The wait sizing itself is pinned without a
//! wall clock in `live_exact_deadline_iox2_test` and by the `live_wait_tests`
//! oracle.
//!
//! Drives the production `live_step` with its own `live_timeout`, on the
//! monitor-wait park the live loop runs by default. Per-test SHM roots;
//! `#[serial]` because the assertions are about wall-clock timing. A green run
//! prints the measured double-fire share and median gap.

#![cfg(all(not(debug_assertions), target_os = "linux"))]

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::clock::Clock;
use cerulion_core::graph::config::{GraphConfig, NodeDef, OutputDef};
use cerulion_core::graph::node::NodeEntry;
use cerulion_core::graph::GraphRuntime;
use cerulion_core::prelude::*;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::RealClock;
use indexmap::IndexMap;
use native_ros2_messages::geometry_msgs::Vector3;
use serial_test::serial;

/// The producer's period and the time each of its ticks takes.
const PERIOD: Duration = Duration::from_millis(1);
const TICK_WORK: Duration = Duration::from_micros(300);
/// Fires the run collects before it judges.
const FIRES: usize = 1_000;
/// Fires discarded first. The node's first deadline is set when the graph is
/// built, so the first live step finds it several periods behind and catches
/// up with a burst (each tick costing `TICK_WORK`); the grid is judged after.
const WARMUP: usize = 100;
/// The longest the run may take; a stalled loop fails instead of hanging. A busy
/// machine delays most steps, so the judged gaps take several seconds to collect.
const BUDGET: Duration = Duration::from_secs(20);
/// The most fires closer than half a period to the previous one that a passing
/// run may have, as a share of all fires: 2 %, where a 1 ms floor gives about
/// 25 %.
const DOUBLE_FIRE_BUDGET: f64 = 0.02;

#[cerulion_node(period_ms = 1)]
#[derive(Default)]
struct SlowTicker {
    #[output]
    out: Vector3,
    /// Each tick's start, `real_ns()` (the wall clock this test judges).
    ticks: Arc<Mutex<Vec<u64>>>,
    /// Longest single tick wall duration observed since the caller last reset it.
    max_tick_ns: Arc<AtomicU64>,
}

#[cerulion_node_impl]
impl SlowTicker {
    fn tick(&mut self) -> Result<(), NodeError> {
        let started = self.real_ns();
        self.ticks
            .lock()
            .map_err(|_| NodeError::Logic("tick log poisoned".to_string()))?
            .push(started);
        while self.real_ns().saturating_sub(started) < TICK_WORK.as_nanos() as u64 {
            std::hint::spin_loop();
        }
        let elapsed = self.real_ns().saturating_sub(started);
        self.max_tick_ns.fetch_max(elapsed, Ordering::Relaxed);
        self.out.x = 1.0;
        Ok(())
    }
}

fn transport() -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: "cerulion_exact_deadline_grid".into(),
            clock: Arc::new(RealClock) as Arc<dyn Clock>,
            subscriber_buffer_size: 8,
            network: None,
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("init per-test live transport")
}

/// The one-node graph on the monitor-wait park with the doorbell off (the
/// graph has no input written from outside it).
fn runtime(ticks: Arc<Mutex<Vec<u64>>>, transport: &Arc<TransportManager>) -> GraphRuntime {
    runtime_with_tick_probe(ticks, Arc::new(AtomicU64::new(0)), transport)
}

fn runtime_with_tick_probe(
    ticks: Arc<Mutex<Vec<u64>>>,
    max_tick_ns: Arc<AtomicU64>,
    transport: &Arc<TransportManager>,
) -> GraphRuntime {
    let config = GraphConfig {
        level_assignments: None,
        network: None,
        process_groups: Default::default(),
        process_group_order: Default::default(),
        multi_publisher_topics: Vec::new(),
        name: None,
        identity: "exact_deadline_grid".to_string(),
        prefix: "xdg".to_string(),
        nodes: vec![NodeDef {
            isolate: None,
            params: Default::default(),
            ros2: None,
            id: "ticker".to_string(),
            node_type: "slow_ticker".to_string(),
            inputs: vec![],
            outputs: vec![OutputDef {
                name: "out".to_string(),
                schema: "Vector3".to_string(),
                max_slice_len: None,
                history_size: 0,
                topic: None,
            }],
        }],
    };
    let mut factories: IndexMap<String, Box<dyn NodeEntry>> = IndexMap::new();
    factories.insert(
        "ticker".to_string(),
        Box::new(SlowTickerEntry::with_state(SlowTicker {
            ticks,
            max_tick_ns,
            ..Default::default()
        })),
    );
    GraphRuntime::build_live_with_schema_hashes_and_policy(
        config,
        factories,
        transport,
        Arc::new(RealClock),
        None,
        cerulion_core::MonitorWaitPolicy::new(true, false, format!("xdg{}", std::process::id())),
    )
    .expect("build the live graph")
}

/// Minimum judged gaps from un-descheduled, on-grid steps required before the
/// test declares a pass. Prevents a runtime that oversleeps on every step from
/// passing with an empty judged set.
const MIN_CLEAN_GAPS: usize = 100;
/// Threshold above which scheduler runqueue delay, excess off-CPU wait beyond
/// the runtime's requested timeout, or mid-tick preemption classifies a step
/// as descheduled by the OS/hypervisor rather than a runtime grid miss.
const DESCHED_SLACK_NS: u64 = 200_000;

/// Per-thread scheduler counters read from `/proc/thread-self/schedstat`.
#[derive(Clone, Copy, Debug, Default)]
struct ThreadSchedStat {
    /// Nanoseconds spent executing on CPU (`sum_exec_runtime`).
    cpu_ns: u64,
    /// Nanoseconds spent runnable in the kernel runqueue (`run_delay`).
    runq_ns: u64,
}

fn read_thread_schedstat() -> ThreadSchedStat {
    let raw = std::fs::read_to_string("/proc/thread-self/schedstat")
        .expect("read /proc/thread-self/schedstat on Linux");
    let mut fields = raw.split_whitespace();
    let cpu_ns = fields
        .next()
        .and_then(|v| v.parse::<u64>().ok())
        .expect("parse schedstat sum_exec_runtime");
    let runq_ns = fields
        .next()
        .and_then(|v| v.parse::<u64>().ok())
        .expect("parse schedstat run_delay");
    ThreadSchedStat { cpu_ns, runq_ns }
}

/// Measured wall and CPU timing for one live-loop step.
#[derive(Clone, Copy, Debug)]
struct StepTiming {
    timeout_ns: u64,
    wall_ns: u64,
    cpu_ns: u64,
    runq_ns: u64,
    max_tick_wall_ns: u64,
}

impl StepTiming {
    /// True when the OS scheduler or hypervisor delayed this step rather than
    /// the runtime missing its grid while running on CPU:
    /// - `runq_ns > DESCHED_SLACK_NS`: thread waited runnable in the runqueue.
    /// - `(wall_ns - cpu_ns) - timeout_ns > DESCHED_SLACK_NS`: thread spent
    ///   more time off-CPU than the timeout the runtime requested (runtime CPU
    ///   overhead raises `cpu_ns` with `wall_ns`, so it is NOT excused here,
    ///   and a 1 ms poll-floor wait raises `timeout_ns`, so it is NOT excused).
    /// - `max_tick_wall_ns - TICK_WORK > DESCHED_SLACK_NS`: the 300 us spin
    ///   loop inside `SlowTicker::tick` was preempted mid-tick (catches KVM
    ///   vCPU steal that the guest kernel charges to `cpu_ns`).
    fn is_descheduled(&self) -> bool {
        let off_cpu_ns = self.wall_ns.saturating_sub(self.cpu_ns);
        let excess_off_cpu_ns = off_cpu_ns.saturating_sub(self.timeout_ns);
        let tick_preempt_ns = self
            .max_tick_wall_ns
            .saturating_sub(TICK_WORK.as_nanos() as u64);
        self.runq_ns > DESCHED_SLACK_NS
            || excess_off_cpu_ns > DESCHED_SLACK_NS
            || tick_preempt_ns > DESCHED_SLACK_NS
    }
}

/// Times each step from the end of the step before it, so a stall between two
/// steps is charged to the step whose fires it delays.
struct StepSampler {
    wall_ns: u64,
    sched: ThreadSchedStat,
}

impl StepSampler {
    fn end_step(
        &mut self,
        wall_ns: u64,
        sched: ThreadSchedStat,
        timeout_ns: u64,
        max_tick_wall_ns: u64,
    ) -> StepTiming {
        let timing = StepTiming {
            timeout_ns,
            wall_ns: wall_ns.saturating_sub(self.wall_ns),
            cpu_ns: sched.cpu_ns.saturating_sub(self.sched.cpu_ns),
            runq_ns: sched.runq_ns.saturating_sub(self.sched.runq_ns),
            max_tick_wall_ns,
        };
        *self = Self { wall_ns, sched };
        timing
    }
}

/// Classifies per-step fire timestamps into on-grid (judged) gaps vs
/// scheduler-delayed and post-stall catch-up steps.
struct GridStepTracker {
    in_recovery: bool,
    prev_clean_fire: Option<u64>,
    clean_gaps: Vec<Duration>,
    desched_steps: usize,
    recovery_steps: usize,
    clean_steps: usize,
}

impl GridStepTracker {
    fn new(capacity: usize) -> Self {
        Self {
            // Start in recovery right after warmup so the first un-descheduled
            // single-fire step establishes a clean on-grid baseline.
            in_recovery: true,
            prev_clean_fire: None,
            clean_gaps: Vec::with_capacity(capacity),
            desched_steps: 0,
            recovery_steps: 0,
            clean_steps: 0,
        }
    }

    fn record_step(&mut self, timing: StepTiming, fire_timestamps: &[u64]) {
        if timing.is_descheduled() {
            self.desched_steps += 1;
            self.in_recovery = true;
            self.prev_clean_fire = None;
            return;
        }
        if self.in_recovery {
            self.recovery_steps += 1;
            if fire_timestamps.len() == 1 {
                self.in_recovery = false;
                // When this step waited for an exact future deadline (`< PERIOD`)
                // without descheduling, it already fired on-grid, so it can anchor
                // the next clean step's gap even under 1 ms phase-locked contention.
                if timing.timeout_ns < PERIOD.as_nanos() as u64 {
                    self.prev_clean_fire = Some(fire_timestamps[0]);
                } else {
                    self.prev_clean_fire = None;
                }
            } else {
                self.prev_clean_fire = None;
            }
            return;
        }
        self.clean_steps += 1;
        for &ts in fire_timestamps {
            if let Some(prev) = self.prev_clean_fire {
                self.clean_gaps
                    .push(Duration::from_nanos(ts.saturating_sub(prev)));
            }
            self.prev_clean_fire = Some(ts);
        }
    }
}

#[test]
#[serial]
fn a_one_kilohertz_node_with_a_slow_tick_stays_on_its_grid() {
    let transport = transport();
    let ticks = Arc::new(Mutex::new(Vec::with_capacity(WARMUP + FIRES + 64)));
    let max_tick_ns = Arc::new(AtomicU64::new(0));
    let mut rt = runtime_with_tick_probe(Arc::clone(&ticks), Arc::clone(&max_tick_ns), &transport);
    let started = Instant::now();
    let mut tracker = GridStepTracker::new(FIRES);
    let mut sampler = StepSampler {
        wall_ns: cerulion_core::clock::real_ns(),
        sched: read_thread_schedstat(),
    };
    loop {
        let before_n = ticks.lock().expect("tick log").len();
        if (before_n >= WARMUP + FIRES && tracker.clean_gaps.len() >= MIN_CLEAN_GAPS)
            || started.elapsed() >= BUDGET
        {
            break;
        }
        max_tick_ns.store(0, Ordering::Relaxed);
        let timeout = rt.live_timeout_for_test();
        rt.run_live_step_once_for_test(timeout);
        let sched = read_thread_schedstat();
        let timing = sampler.end_step(
            cerulion_core::clock::real_ns(),
            sched,
            timeout.as_nanos() as u64,
            max_tick_ns.swap(0, Ordering::Relaxed),
        );
        let log = ticks.lock().expect("tick log");
        if before_n >= WARMUP {
            tracker.record_step(timing, &log[before_n..]);
        }
        drop(log);
    }
    let all = ticks.lock().expect("tick log").clone();
    assert!(
        all.len() >= WARMUP + FIRES,
        "the live loop ran {} fires in {BUDGET:?}; expected {}",
        all.len(),
        WARMUP + FIRES
    );
    assert!(
        tracker.clean_gaps.len() >= MIN_CLEAN_GAPS,
        "only {} un-descheduled on-grid gaps in {BUDGET:?} (clean={}, desched={}, recovery={}); \
         expected at least {MIN_CLEAN_GAPS}",
        tracker.clean_gaps.len(),
        tracker.clean_steps,
        tracker.desched_steps,
        tracker.recovery_steps,
    );

    let gaps = &tracker.clean_gaps;
    let doubles = gaps.iter().filter(|g| **g < PERIOD / 2).count();
    let share = doubles as f64 / gaps.len() as f64;
    let mut sorted = gaps.clone();
    sorted.sort();
    let median = sorted[sorted.len() / 2];
    println!(
        "exact-deadline grid: {doubles} of {} judged gaps under half a period after the last \
         ({:.2} %), median gap {median:?} (steps: clean={}, desched={}, recovery={})",
        gaps.len(),
        share * 100.0,
        tracker.clean_steps,
        tracker.desched_steps,
        tracker.recovery_steps,
    );
    assert!(
        share <= DOUBLE_FIRE_BUDGET,
        "{doubles} of {} judged gaps came less than half a period after the previous one \
         ({:.1} %, budget {:.1} %): the loop is not waiting to the exact deadline",
        gaps.len(),
        share * 100.0,
        DOUBLE_FIRE_BUDGET * 100.0
    );
    assert!(
        median >= PERIOD - Duration::from_micros(100)
            && median <= PERIOD + Duration::from_micros(100),
        "the median gap between fires is {median:?}; the grid is {PERIOD:?}"
    );
}

/// Lower bound on the node's pending grid deadline, with a known error.
///
/// The grid is fixed: a Period node's deadline only moves forward by whole
/// periods (`period_advance`). `deadline_lb <= deadline` always, and
/// `deadline - deadline_lb <= err`.
#[derive(Clone, Copy)]
struct GridBound {
    deadline_lb: u64,
    err: u64,
}

#[test]
#[serial]
fn after_a_slow_step_the_wait_is_the_time_left_not_a_period() {
    let transport = transport();
    let ticks = Arc::new(Mutex::new(Vec::new()));
    let mut rt = runtime(Arc::clone(&ticks), &transport);
    let started = Instant::now();
    let period_ns = PERIOD.as_nanos() as u64;
    let floor = Duration::from_nanos(10_000);
    let mut grid: Option<GridBound> = None;
    let mut judged = 0;
    while judged < 20 && started.elapsed() < BUDGET {
        let before = ticks.lock().expect("tick log").len();
        let sized_at = cerulion_core::clock::real_ns();
        let timeout = rt.live_timeout_for_test();
        let sized_done = cerulion_core::clock::real_ns();
        // Re-anchor on the pending deadline whenever it is still ahead. The
        // clock read inside `live_timeout` lies between `sized_at` and
        // `sized_done`, so the deadline is in
        // [sized_at + timeout, sized_done + timeout] for an exact wait, and in
        // [sized_at, sized_done + 10 us] when the 10 us deadline floor applied.
        // A poll-floor wait (the node is due) says nothing new; keep the bound
        // carried from earlier steps.
        let call_ns = sized_done.saturating_sub(sized_at);
        if timeout > floor && timeout < PERIOD {
            grid = Some(GridBound {
                deadline_lb: sized_at.saturating_add(timeout.as_nanos() as u64),
                err: call_ns,
            });
        } else if timeout == floor {
            grid = Some(GridBound {
                deadline_lb: sized_at,
                err: call_ns.saturating_add(floor.as_nanos() as u64),
            });
        }
        rt.run_live_step_once_for_test(timeout);
        let log = ticks.lock().expect("tick log").clone();
        let fired = log.len().saturating_sub(before) as u64;
        let pending = grid;
        // Each fire moves the deadline forward by one period (uncapped
        // catch-up), so the bound follows it.
        if let (Some(g), true) = (grid.as_mut(), fired > 0) {
            g.deadline_lb = g
                .deadline_lb
                .saturating_add(fired.saturating_mul(period_ns));
        }
        // Judge only a step that fired exactly once, past the warm-up burst.
        if log.len() < WARMUP || fired != 1 {
            continue;
        }
        let Some(pending) = pending else {
            continue;
        };
        // One fire means the step decided before the next slot, so the next
        // deadline is the pending one plus one period.
        let next_lb = pending.deadline_lb.saturating_add(period_ns);
        let fired_at = log[log.len() - 1];
        let before_wait = cerulion_core::clock::real_ns();
        let wait = rt.live_timeout_for_test();
        let after_wait = cerulion_core::clock::real_ns();
        // Judge only when the next grid deadline is still ahead after `wait`
        // is read. Past it the live loop uses its 1 ms poll floor on purpose.
        // `next_lb <= next deadline`, so this never judges a read taken past
        // the deadline, however late the tick fired.
        if after_wait >= next_lb {
            continue;
        }
        let left = Duration::from_nanos(next_lb.saturating_sub(before_wait));
        // The bound is at most `err` below the deadline, so allow `err`.
        let slack = Duration::from_micros(100).saturating_add(Duration::from_nanos(pending.err));
        assert!(
            wait < PERIOD,
            "the wait after a {TICK_WORK:?} step that fired is {wait:?}: a whole period or more"
        );
        assert!(
            wait <= left + slack,
            "the wait {wait:?} overshoots the {left:?} left to the scheduled deadline \
             (fired {} us after it)",
            fired_at.saturating_sub(pending.deadline_lb) / 1_000
        );
        judged += 1;
    }
    assert_eq!(judged, 20, "the run reached 20 judged steps in {BUDGET:?}");
}

#[test]
fn step_timing_distinguishes_descheduling_from_runtime_grid_failures() {
    let tick_ns = TICK_WORK.as_nanos() as u64;
    let us = 1_000;

    // Normal on-grid step: 700 us wait + 300 us tick, no descheduling.
    let on_grid = StepTiming {
        timeout_ns: 700 * us,
        wall_ns: 1_050 * us,
        cpu_ns: 320 * us,
        runq_ns: 0,
        max_tick_wall_ns: tick_ns + 5 * us,
    };
    assert!(!on_grid.is_descheduled());

    // Old 1 ms poll-floor bug: runtime asked for 1 ms wait and slept 1 ms.
    // Must NOT be excused as descheduled.
    let one_ms_floor_bug = StepTiming {
        timeout_ns: 1_000 * us,
        wall_ns: 1_350 * us,
        cpu_ns: 320 * us,
        runq_ns: 0,
        max_tick_wall_ns: tick_ns + 5 * us,
    };
    assert!(!one_ms_floor_bug.is_descheduled());

    // Runtime CPU-overhead bug: runtime burned 800 us on CPU with no runq wait.
    // Because off_cpu = wall - cpu = 700 us <= timeout, it must NOT be excused.
    let runtime_cpu_bug = StepTiming {
        timeout_ns: 700 * us,
        wall_ns: 1_500 * us,
        cpu_ns: 800 * us,
        runq_ns: 0,
        max_tick_wall_ns: tick_ns + 5 * us,
    };
    assert!(!runtime_cpu_bug.is_descheduled());

    // Linux CFS contention: thread waited in runqueue for 1.5 ms.
    let runq_delayed = StepTiming {
        timeout_ns: 700 * us,
        wall_ns: 2_500 * us,
        cpu_ns: 320 * us,
        runq_ns: 1_500 * us,
        max_tick_wall_ns: tick_ns + 5 * us,
    };
    assert!(runq_delayed.is_descheduled());

    // Excess off-CPU sleep overshoot without runq accounting.
    let off_cpu_overshoot = StepTiming {
        timeout_ns: 700 * us,
        wall_ns: 1_600 * us,
        cpu_ns: 320 * us,
        runq_ns: 0,
        max_tick_wall_ns: tick_ns + 5 * us,
    };
    assert!(off_cpu_overshoot.is_descheduled());

    // Mid-tick preemption (e.g. hypervisor vCPU steal charged to cpu_ns).
    let mid_tick_preempt = StepTiming {
        timeout_ns: 700 * us,
        wall_ns: 4_700 * us,
        cpu_ns: 4_000 * us,
        runq_ns: 0,
        max_tick_wall_ns: 4_000 * us,
    };
    assert!(mid_tick_preempt.is_descheduled());
}

#[test]
fn a_stall_between_two_steps_is_charged_to_the_step_after_it() {
    let us = 1_000;
    let tick_ns = TICK_WORK.as_nanos() as u64;
    let wait_ns = 700 * us;
    let start = 100_000 * us;
    let mut sampler = StepSampler {
        wall_ns: start,
        sched: ThreadSchedStat::default(),
    };
    let mut tracker = GridStepTracker::new(8);
    let sched = |cpu_us: u64, runq_us: u64| ThreadSchedStat {
        cpu_ns: cpu_us * us,
        runq_ns: runq_us * us,
    };

    // Two clean 1 ms steps: the first leaves the start-up recovery.
    let first = sampler.end_step(start + 1_000 * us, sched(310, 0), wait_ns, tick_ns);
    tracker.record_step(first, &[start + 700 * us]);
    let second = sampler.end_step(start + 2_000 * us, sched(620, 0), wait_ns, tick_ns);
    tracker.record_step(second, &[start + 1_700 * us]);
    assert_eq!(tracker.clean_gaps, [PERIOD]);

    // The thread waits 1.8 ms for a CPU before the next step starts. That step
    // does not wait, and fires twice to catch up.
    let late = sampler.end_step(start + 4_420 * us, sched(1_240, 1_800), 0, tick_ns);
    assert!(late.is_descheduled(), "{late:?}");
    tracker.record_step(late, &[start + 3_810 * us, start + 4_110 * us]);
    assert_eq!(tracker.clean_gaps, [PERIOD], "the catch-up is not judged");

    // The stall is charged once.
    let next = sampler.end_step(start + 5_000 * us, sched(1_550, 1_800), 270 * us, tick_ns);
    assert!(!next.is_descheduled(), "{next:?}");
}

#[test]
fn grid_step_tracker_excludes_scheduler_stalls_and_catches_one_ms_floor_regression() {
    let us = 1_000;
    let ms = 1_000_000;
    let tick_ns = TICK_WORK.as_nanos() as u64;
    let clean = StepTiming {
        timeout_ns: 700 * us,
        wall_ns: 1_020 * us,
        cpu_ns: 310 * us,
        runq_ns: 0,
        max_tick_wall_ns: tick_ns,
    };
    let stalled = StepTiming {
        timeout_ns: 700 * us,
        wall_ns: 3_200 * us,
        cpu_ns: 620 * us,
        runq_ns: 1_800 * us,
        max_tick_wall_ns: tick_ns,
    };
    let catchup = StepTiming {
        timeout_ns: ms,
        wall_ns: 1_650 * us,
        cpu_ns: 620 * us,
        runq_ns: 0,
        max_tick_wall_ns: tick_ns,
    };

    // Contended good runtime: scheduler stalls + multi-fire catch-up steps
    // interleaved with clean 1 ms on-grid steps.
    let mut good = GridStepTracker::new(200);
    let mut t = 100 * ms;
    for _ in 0..10 {
        // Stall + 2-fire catch-up + single-fire recovery exit.
        good.record_step(stalled, &[t, t + 300 * us]);
        t += 1_700 * us;
        good.record_step(catchup, &[t, t + 300 * us]);
        t += 800 * us;
        good.record_step(clean, &[t]);
        // 15 clean on-grid steps at exact 1 ms spacing.
        for _ in 0..15 {
            t += ms;
            good.record_step(clean, &[t]);
        }
    }
    assert!(good.clean_gaps.len() >= MIN_CLEAN_GAPS);
    let good_doubles = good.clean_gaps.iter().filter(|g| **g < PERIOD / 2).count();
    assert_eq!(good_doubles, 0);

    // Regressed runtime (old 1 ms poll floor): 3 steps of 1.3 ms gap followed
    // by a 2-fire catch-up step (300 us gap) with no descheduling.
    let floor_step = StepTiming {
        timeout_ns: ms,
        wall_ns: 1_320 * us,
        cpu_ns: 310 * us,
        runq_ns: 0,
        max_tick_wall_ns: tick_ns,
    };
    let mut regressed = GridStepTracker::new(200);
    let mut rt = 100 * ms;
    // First single-fire step exits initial recovery.
    regressed.record_step(floor_step, &[rt]);
    for _ in 0..40 {
        rt += 1_300 * us;
        regressed.record_step(floor_step, &[rt]);
        rt += 1_300 * us;
        regressed.record_step(floor_step, &[rt]);
        rt += 1_300 * us;
        regressed.record_step(floor_step, &[rt]);
        rt += 1_000 * us;
        regressed.record_step(catchup, &[rt, rt + 300 * us]);
        rt += 300 * us;
    }
    let bad_doubles = regressed
        .clean_gaps
        .iter()
        .filter(|g| **g < PERIOD / 2)
        .count();
    let bad_share = bad_doubles as f64 / regressed.clean_gaps.len() as f64;
    assert!(
        bad_share > DOUBLE_FIRE_BUDGET,
        "1 ms floor regression must exceed double-fire budget (got {:.2} %)",
        bad_share * 100.0
    );
}
