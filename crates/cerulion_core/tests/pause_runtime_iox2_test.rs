// SPDX-License-Identifier: AGPL-3.0-only
//! A paused `GraphRuntime`: the hold, the stopped clock, and the barrier.
//!
//! # What is pinned, and why each arm is a hand oracle
//!
//! * **A paused live loop steps no node and its run clock stands still.** While
//!   the pause page says paused the ticker's fire counter does not move and the
//!   `PausableClock` the runtime was built on reads one value; after the resume
//!   the clock continues from that value, so a `period_ms` node neither skips
//!   ticks nor bursts (the fires in the window after the resume stay under what the
//!   window's own length allows, where a catch-up of the second the run stood still
//!   would add hundreds). The clock's own bound is the real time that passed across
//!   the same reads, and a clock that counts the hold is shown to break it.
//! * **A clock that follows the wall excludes the paused time.** The recording
//!   shape (a controlled gating clock advanced by each step's measured wall time)
//!   stands still across the pause too, so a recorded timestamp does not jump.
//! * **A barrier wait outlasts a pause, and only a pause.** A lockstep participant
//!   whose peer is held waits past the five-second boundary timeout without
//!   poisoning the runtime; the same wait with no pause poisons it, so the arm
//!   cannot pass on a timeout that never fires.
//!
//! Every manager is an `init_for_test` per-test SHM root and every page is named by
//! a per-test tag, so the file is parallel-safe and needs no nextest fence entry.

#![cfg(unix)]

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerulion_core::barrier::MappedBarrier;
use cerulion_core::clock::{real_ns, Clock, VirtualClock};
use cerulion_core::graph::config::{GraphConfig, InputDef, NodeDef, OutputDef};
use cerulion_core::graph::node::NodeEntry;
use cerulion_core::graph::CrossProcessWiring;
use cerulion_core::graph::GraphRuntime;
use cerulion_core::pause_page::MappedPausePage;
use cerulion_core::prelude::*;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::MaxSliceLen;
use cerulion_core::PausableClock;
use indexmap::IndexMap;
use native_ros2_messages::geometry_msgs::Vector3;

/// A pure-`Period` producer: the schedule a pause must neither skip nor burst.
#[cerulion_node(period_ms = 4)]
#[derive(Default)]
struct Ticker {
    #[output]
    out: Vector3,
    fires: Arc<AtomicU64>,
}

#[cerulion_node_impl]
impl Ticker {
    fn tick(&mut self) -> Result<(), NodeError> {
        self.out.x = 1.0;
        self.fires.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }
}

fn ticker_graph(
    prefix: &str,
    fires: Arc<AtomicU64>,
) -> (GraphConfig, IndexMap<String, Box<dyn NodeEntry>>) {
    let config = GraphConfig {
        level_assignments: None,
        network: None,
        process_groups: Default::default(),
        process_group_order: Default::default(),
        multi_publisher_topics: Vec::new(),
        name: None,
        identity: format!("{prefix}_ticker"),
        prefix: prefix.to_string(),
        nodes: vec![NodeDef {
            isolate: None,
            params: Default::default(),
            ros2: None,
            id: "ticker".to_string(),
            node_type: "ticker".to_string(),
            inputs: vec![],
            outputs: vec![OutputDef {
                name: "out".to_string(),
                schema: "geometry_msgs/Vector3".to_string(),
                max_slice_len: None,
                history_size: 0,
                topic: None,
            }],
        }],
    };
    let mut factories: IndexMap<String, Box<dyn NodeEntry>> = IndexMap::new();
    factories.insert(
        "ticker".to_string(),
        Box::new(TickerEntry::with_state(Ticker {
            fires,
            ..Default::default()
        })),
    );
    (config, factories)
}

/// A data-trigger consumer of an absolute external topic: it fires only when a step
/// drains a frame, so it is the node a held loop must NOT fire however many frames
/// arrive.
#[cerulion_node]
#[derive(Default)]
struct Consumer {
    #[input(trigger)]
    inp: Vector3,
    fires: Arc<AtomicU64>,
    /// The `x` of the last frame this node was stepped for: the identity of the frame.
    last_x: Arc<AtomicU64>,
}

#[cerulion_node_impl]
impl Consumer {
    fn tick(&mut self) -> Result<(), NodeError> {
        self.last_x.store(self.inp.x as u64, Ordering::Relaxed);
        self.fires.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }
}

fn consumer_graph(
    prefix: &str,
    topic: &str,
    fires: Arc<AtomicU64>,
    last_x: Arc<AtomicU64>,
) -> (GraphConfig, IndexMap<String, Box<dyn NodeEntry>>) {
    let config = GraphConfig {
        level_assignments: None,
        network: None,
        process_groups: Default::default(),
        process_group_order: Default::default(),
        multi_publisher_topics: Vec::new(),
        name: None,
        identity: format!("{prefix}_consumer"),
        prefix: prefix.to_string(),
        nodes: vec![NodeDef {
            isolate: None,
            params: Default::default(),
            ros2: None,
            id: "consumer".to_string(),
            node_type: "consumer".to_string(),
            inputs: vec![InputDef {
                name: "inp".to_string(),
                source: topic.to_string(),
                ..Default::default()
            }],
            outputs: vec![],
        }],
    };
    let mut factories: IndexMap<String, Box<dyn NodeEntry>> = IndexMap::new();
    factories.insert(
        "consumer".to_string(),
        Box::new(ConsumerEntry::with_state(Consumer {
            fires,
            last_x,
            ..Default::default()
        })),
    );
    (config, factories)
}

fn manager(node_name: &str, clock: Arc<dyn Clock>) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: node_name.into(),
            clock,
            subscriber_buffer_size: 16,
            network: None,
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("init per-test transport")
}

fn page(what: &str) -> Arc<MappedPausePage> {
    Arc::new(
        MappedPausePage::create_owned(&format!("pause_rt_{what}_{}", std::process::id()))
            .expect("create the pause page"),
    )
}

/// One live run: its keep-running flag and the count of holds its loop took.
///
/// `page.pause()` returns before the loop has seen the pause: a loop in the middle of a
/// wait, or on a stalled host, takes the hold only later. The count says when it did, so
/// no fixed sleep has to guess when the fire count is safe to read.
struct LiveRun {
    running: AtomicBool,
    holds_taken: Arc<AtomicU64>,
}

impl LiveRun {
    fn new(rt: &GraphRuntime) -> Self {
        Self {
            running: AtomicBool::new(true),
            holds_taken: rt.holds_taken_for_test(),
        }
    }

    fn holds(&self) -> bool {
        self.holds_taken.load(Ordering::Acquire) > 0
    }

    fn stop(&self) {
        self.running.store(false, Ordering::Relaxed);
    }
}

/// What the helper thread observed around a pause.
#[derive(Debug)]
struct Observed {
    /// Fires once the hold is in place, and at the end of the hold.
    held_start: u64,
    held_end: u64,
    /// The clock under test, once the hold is in place, at the end of the hold, and
    /// after the post-resume window.
    clock_held_start: u64,
    clock_held_end: u64,
    clock_after: u64,
    /// Real time from just before the `clock_held_end` read to just after the
    /// `clock_after` read, so a clock that only follows real time cannot exceed it.
    real_across: Duration,
    /// Fires after the post-resume window.
    after: u64,
    /// The instant of the `clock_after` read, and the total time the run spent paused.
    clock_after_at: Instant,
    paused: Duration,
}

/// How many steps the node under test must have taken before the pause lands. The
/// helper WAITS for this (a slow or loaded host reaches it late, not never), so a
/// pause always catches a run that is demonstrably stepping.
const RAN_BEFORE_PAUSE: u64 = 25;

/// Drive the helper side of one pause against a runtime `run_live`-ing on the
/// calling thread: let it run, pause it for `hold`, resume it, let it run `window`,
/// stop it. `clock_now` reads the clock under test; `before_resume` runs once, at the
/// end of the hold, just before the resume.
fn pause_around(
    page: &MappedPausePage,
    run: &LiveRun,
    fires: &AtomicU64,
    clock_now: impl Fn() -> u64,
    hold: Duration,
    window: Duration,
    before_resume: impl FnOnce(),
) -> Observed {
    let started = Instant::now();
    while fires.load(Ordering::Relaxed) < RAN_BEFORE_PAUSE
        && started.elapsed() < Duration::from_secs(30)
    {
        std::thread::sleep(Duration::from_millis(5));
    }
    page.pause();
    // Wait until the loop holds: until then it may still take one more step.
    // The backstop only stops a loop that never holds, which fails below.
    let waited = Instant::now();
    while !run.holds() && waited.elapsed() < Duration::from_secs(30) {
        std::thread::sleep(Duration::from_millis(5));
    }
    if !run.holds() {
        run.stop();
        // A caller's feeder thread ends only here; without it the panic would hang.
        before_resume();
        panic!("the live loop never took the hold after the run was paused");
    }
    let held_start = fires.load(Ordering::Relaxed);
    let clock_held_start = clock_now();
    std::thread::sleep(hold);
    let held_end = fires.load(Ordering::Relaxed);
    let across_from = Instant::now();
    let clock_held_end = clock_now();
    before_resume();
    page.resume();
    std::thread::sleep(window);
    let after = fires.load(Ordering::Relaxed);
    let clock_after = clock_now();
    let clock_after_at = Instant::now();
    let real_across = across_from.elapsed();
    let paused = Duration::from_nanos(page.paused_ns());
    run.stop();
    Observed {
        held_start,
        held_end,
        clock_held_start,
        clock_held_end,
        clock_after,
        real_across,
        after,
        clock_after_at,
        paused,
    }
}

impl Observed {
    /// How far the clock under test moved from the end of the hold to the end of the
    /// post-resume window.
    fn clock_across(&self) -> u64 {
        self.clock_after - self.clock_held_end
    }

    /// Whether the clock under test moved further than real time did. The bound is
    /// measured rather than the nominal window, because a loaded host stretches the
    /// window's sleep and the run clock rightly follows it.
    fn clock_outran_real_time(&self) -> bool {
        u128::from(self.clock_across()) > self.real_across.as_nanos()
    }
}

/// Run the ticker live on `clock` through a 1 s hold and a nominal 400 ms window. The
/// scheduler, the transport and the runtime all read `clock`.
fn run_ticker_through_a_pause(
    what: &str,
    page: Arc<MappedPausePage>,
    clock: Arc<dyn Clock>,
) -> Observed {
    let fires = Arc::new(AtomicU64::new(0));
    let mgr = manager(&format!("pause_rt_{what}"), Arc::clone(&clock));
    let (config, factories) = ticker_graph(&format!("prt{what}"), Arc::clone(&fires));
    let mut rt = GraphRuntime::build_live_free_run(
        config,
        factories,
        &mgr,
        Arc::clone(&clock),
        None,
        cerulion_core::MonitorWaitPolicy::off(),
        CrossProcessWiring::requirements_only(None),
    )
    .expect("build the live ticker");
    rt.attach_pause(Arc::clone(&page));

    let run = LiveRun::new(&rt);
    let hold = Duration::from_millis(1000);
    let window = Duration::from_millis(400);
    let observed = std::thread::scope(|s| {
        let helper =
            s.spawn(|| pause_around(&page, &run, &fires, || clock.now_ns(), hold, window, || {}));
        rt.run_live(&run.running).expect("run_live");
        helper.join().expect("helper")
    });
    rt.shutdown();
    observed
}

/// The plain live build on the pausable run clock.
#[test]
fn a_paused_run_steps_no_node_and_resumes_without_skipping_or_bursting() {
    let page = page("plain");
    let clock = Arc::new(PausableClock::new(Arc::clone(&page)));
    let observed = run_ticker_through_a_pause("plain", page, clock);

    assert!(
        observed.held_start >= RAN_BEFORE_PAUSE,
        "the ticker ran before the pause: {observed:?}"
    );
    assert_eq!(
        observed.held_end, observed.held_start,
        "no node steps while the run is paused: {observed:?}"
    );
    assert_eq!(
        observed.clock_held_end, observed.clock_held_start,
        "the run clock stands still while the run is paused: {observed:?}"
    );
    let resumed_fires = observed.after - observed.held_end;
    assert!(
        resumed_fires >= 10,
        "the ticker steps again after the resume: {observed:?}"
    );
    // The window is nominally 400 ms of a 4 ms period, but a loaded host stretches it, so
    // the bound follows the run time that actually passed across it. A clock that kept
    // the hardware time would owe the ticker the whole 1 s it stood still (250 more),
    // and the clamp that bounds that burst still leaves it far above the slack here.
    let run_time_across = observed.clock_across();
    let owed_fires = run_time_across / 4_000_000;
    assert!(
        resumed_fires <= owed_fires + 40,
        "a resume must not catch up the time the run stood still: {resumed_fires} fires \
         against {owed_fires} owed for the time that passed; {observed:?}"
    );
    assert!(
        !observed.clock_outran_real_time(),
        "the run clock continues from the frozen value instead of jumping by the pause: it \
         advanced {run_time_across} ns while {} ns of real time passed after a 1 s hold; \
         {observed:?}",
        observed.real_across.as_nanos()
    );
}

/// A broken run clock: it stands still while the run is paused, then jumps to the
/// hardware time at the resume, so the hold is counted after all.
struct HoldCountingClock {
    page: Arc<MappedPausePage>,
}

impl Clock for HoldCountingClock {
    fn now_ns(&self) -> u64 {
        if self.page.is_paused() {
            self.page.run_clock_ns()
        } else {
            real_ns()
        }
    }
}

/// The negative control for the bound above: the same run on a clock that counts the
/// hold must break it.
#[test]
fn a_run_clock_that_counts_the_hold_outruns_real_time() {
    let page = page("counts");
    let clock = Arc::new(HoldCountingClock {
        page: Arc::clone(&page),
    });
    let observed = run_ticker_through_a_pause("counts", page, clock);

    assert_eq!(
        observed.clock_held_end, observed.clock_held_start,
        "the broken clock also stands still during the hold, so only the bound across the \
         resume can catch it: {observed:?}"
    );
    assert!(
        observed.clock_outran_real_time(),
        "a clock that counts the 1 s hold must fail the real-time bound: {observed:?}"
    );
}

/// The hold is not only a stopped clock: a data-driven node is fed by frames that
/// keep arriving from outside the graph, and a held loop must not step it for them.
/// The frames wait in the input's queue, and the node fires on them after the resume.
///
/// The feed STOPS when the resume lands, so nothing published after the resume can
/// make the node fire: a fire after it is a frame that was queued during the hold, and
/// the last frame the node saw must be one published after the hold began.
#[test]
fn a_held_run_does_not_step_a_data_driven_node_for_frames_that_keep_arriving() {
    const TOPIC: &str = "/prtdata/ext/frames";
    let page = page("data");
    let clock: Arc<dyn Clock> = Arc::new(PausableClock::new(Arc::clone(&page)));
    let fires = Arc::new(AtomicU64::new(0));
    let last_x = Arc::new(AtomicU64::new(0));
    let mgr = manager("pause_rt_data", Arc::clone(&clock));
    let (config, factories) =
        consumer_graph("prtdata", TOPIC, Arc::clone(&fires), Arc::clone(&last_x));
    let mut rt = GraphRuntime::build_live_free_run(
        config,
        factories,
        &mgr,
        Arc::clone(&clock),
        None,
        cerulion_core::MonitorWaitPolicy::off(),
        CrossProcessWiring::requirements_only(None),
    )
    .expect("build the live consumer");
    rt.attach_pause(Arc::clone(&page));
    let mut publisher = mgr
        .create_publisher(TOPIC, MaxSliceLen::const_new(256), 0)
        .expect("an out-of-graph publisher attaches to the absolute external topic");

    let run = LiveRun::new(&rt);
    let feeding = AtomicBool::new(true);
    // Held by the feeder across each check-and-publish, and by the resume callback
    // while it stops the feed and reads the count: after the callback releases it, no
    // frame can be published, so the count it read is the last one.
    let feed_gate = std::sync::Mutex::new(());
    // The identity (`x`) of the last frame the node was stepped for when the hold
    // ended, and of the last frame the outside world published by the resume.
    let seen_at_hold_end = AtomicU64::new(0);
    let published_by_resume = AtomicU64::new(0);
    let published = AtomicU64::new(0);
    let observed = std::thread::scope(|s| {
        // The outside world: one frame every 5 ms, paused or not, until the resume.
        let feeder = s.spawn(|| {
            let mut x = 0.0;
            loop {
                {
                    let _gate = feed_gate.lock().expect("feed gate");
                    if !feeding.load(Ordering::Relaxed) {
                        break;
                    }
                    {
                        let mut proxy = publisher.loan_proxy::<Vector3>().expect("loan");
                        proxy.x = x;
                    }
                    published.store(x as u64, Ordering::Relaxed);
                }
                x += 1.0;
                std::thread::sleep(Duration::from_millis(5));
            }
        });
        let helper = s.spawn(|| {
            pause_around(
                &page,
                &run,
                &fires,
                || clock.now_ns(),
                Duration::from_millis(1000),
                Duration::from_millis(600),
                || {
                    seen_at_hold_end.store(last_x.load(Ordering::Relaxed), Ordering::Relaxed);
                    let _gate = feed_gate.lock().expect("feed gate");
                    feeding.store(false, Ordering::Relaxed);
                    published_by_resume.store(published.load(Ordering::Relaxed), Ordering::Relaxed);
                },
            )
        });
        rt.run_live(&run.running).expect("run_live");
        feeder.join().expect("feeder");
        helper.join().expect("helper")
    });
    rt.shutdown();

    assert!(
        observed.held_start >= RAN_BEFORE_PAUSE,
        "the consumer ran on the frames before the pause: {observed:?}"
    );
    assert_eq!(
        observed.held_end, observed.held_start,
        "a held run must not step a node for the frames that keep arriving: {observed:?}"
    );
    assert!(
        observed.after > observed.held_end,
        "the frames that queued during the hold are served after the resume: {observed:?}"
    );
    let before = seen_at_hold_end.load(Ordering::Relaxed);
    let last = last_x.load(Ordering::Relaxed);
    let by_resume = published_by_resume.load(Ordering::Relaxed);
    // The hold was a second of a frame every 5 ms, so the frames published during it
    // have identities well above the last one the node saw before it. The feed stopped
    // at the resume, so the last frame the node saw can only be one of those.
    assert!(
        last > before + 1 && last <= by_resume,
        "after the resume the node must be stepped for a frame published DURING the hold \
         (last seen before the hold: {before}; last published by the resume: {by_resume}; \
         last seen at the end: {last}); {observed:?}"
    );
}

/// The recording shape: a controlled clock advanced by each step's measured wall time.
#[test]
fn a_clock_that_follows_the_wall_excludes_the_paused_time() {
    let page = page("wall");
    let gating = Arc::new(VirtualClock::new());
    let clock: Arc<dyn Clock> = gating.clone();
    let fires = Arc::new(AtomicU64::new(0));
    let mgr = manager("pause_rt_wall", Arc::clone(&clock));
    let (config, factories) = ticker_graph("prtwall", Arc::clone(&fires));
    let mut rt = GraphRuntime::build_live_deterministic_free_run(
        config,
        factories,
        &mgr,
        Arc::clone(&gating),
        None,
        cerulion_core::MonitorWaitPolicy::off(),
        None,
        CrossProcessWiring::requirements_only(None),
    )
    .expect("build the free-run recording ticker");
    rt.set_gating_follows_wall(true)
        .expect("a controlled clock can follow the wall");
    rt.attach_pause(Arc::clone(&page));

    let run = LiveRun::new(&rt);
    let hold = Duration::from_millis(1000);
    let window = Duration::from_millis(400);
    let run_began = Instant::now();
    let observed = std::thread::scope(|s| {
        let helper =
            s.spawn(|| pause_around(&page, &run, &fires, || gating.now_ns(), hold, window, || {}));
        rt.run_live(&run.running).expect("run_live");
        helper.join().expect("helper")
    });
    rt.shutdown();

    assert!(
        observed.held_start >= RAN_BEFORE_PAUSE,
        "the run must step before the pause, or the hold proves nothing: {observed:?}"
    );
    assert_eq!(
        observed.held_end, observed.held_start,
        "no node steps while the run is paused: {observed:?}"
    );
    assert_eq!(
        observed.clock_held_end, observed.clock_held_start,
        "the gating clock must not advance during the hold: {observed:?}"
    );
    let across = observed.clock_after - observed.clock_held_end;
    assert!(
        across > 0,
        "the gating clock advances again after the resume: {observed:?}"
    );
    // The clock follows the wall, so it can never read more than the real time since the
    // run began less the time it spent paused. A host that stretches the window only
    // moves the real time up with it, where a clock that counted the 1 s hold would
    // read that much above the bound. The window's nominal length is not a bound.
    let run_time_bound = observed
        .clock_after_at
        .duration_since(run_began)
        .saturating_sub(observed.paused);
    assert!(
        u128::from(observed.clock_after) <= run_time_bound.as_nanos(),
        "the gating clock must not count the 1 s hold: it read {} ns after a run that was \
         live for {} ns and paused for {} ns; {observed:?}",
        observed.clock_after,
        run_time_bound.as_nanos(),
        observed.paused.as_nanos()
    );
}

/// When the peer of [`lockstep_participant_waiting`] reaches the boundary.
#[derive(Clone, Copy)]
enum PeerArrives {
    /// This long after the pause is over.
    AfterResume(Duration),
    /// Only once the participant's step has returned. A step that never gives up on its
    /// own meets the peer after 30 s, and then it did not fail.
    AfterTheStep,
}

/// A lockstep participant whose only peer is held. The barrier here has two
/// participants and only this runtime steps; the peer is a thread that arrives at
/// the first boundary as `peer_arrives` says. A `pause_for` starts 500 ms into the wait.
///
/// Returns whether the wait poisoned the runtime, and how long the step took.
fn lockstep_participant_waiting(
    what: &str,
    pause_for: Option<Duration>,
    peer_arrives: PeerArrives,
) -> (bool, Duration) {
    let page = page(what);
    let clock: Arc<dyn Clock> = Arc::new(PausableClock::new(Arc::clone(&page)));
    let mgr = manager(&format!("pause_rt_{what}"), Arc::clone(&clock));
    let (config, factories) = ticker_graph(&format!("prt{what}"), Arc::new(AtomicU64::new(0)));
    let ns = format!("pause_rt_bar_{what}_{}", std::process::id());
    let owner = Arc::new(MappedBarrier::create_owned(&ns, "g", 2).expect("barrier owner"));
    let peer = Arc::new(MappedBarrier::open_unowned(&ns, "g").expect("barrier peer"));
    let mut rt = GraphRuntime::build_live_free_run(
        config,
        factories,
        &mgr,
        Arc::clone(&clock),
        None,
        cerulion_core::MonitorWaitPolicy::off(),
        CrossProcessWiring::requirements_only(None),
    )
    .expect("build the participant");
    rt.set_barrier_participant_for_test(owner, vec![Some(0)], 0);
    if pause_for.is_some() {
        rt.attach_pause(Arc::clone(&page));
    }

    let (step_done, stepped) = std::sync::mpsc::channel();
    let took = std::thread::scope(|s| {
        s.spawn(move || {
            if let Some(pause_for) = pause_for {
                std::thread::sleep(Duration::from_millis(500));
                page.pause();
                std::thread::sleep(pause_for);
                page.resume();
            }
            match peer_arrives {
                PeerArrives::AfterResume(delay) => std::thread::sleep(delay),
                PeerArrives::AfterTheStep => {
                    let _ = stepped.recv_timeout(Duration::from_secs(30));
                }
            }
            let _ = peer.arrive(0);
        });
        // One step: it arrives at the first boundary and waits for the peer.
        let began = Instant::now();
        rt.step(Duration::from_millis(4));
        let took = began.elapsed();
        // The peer of an `AfterResume` arm does not listen.
        let _ = step_done.send(());
        took
    });
    let failed = rt.is_barrier_failed();
    rt.shutdown();
    (failed, took)
}

/// The peer never comes, so the wait must poison the runtime, and in less than `limit`.
/// A machine that pauses for seconds makes one of three tries late. A wait that is too
/// long is late in all of them.
fn assert_poisons_within(limit: Duration, what: &str, pause_for: Option<Duration>) {
    let mut late = Vec::new();
    while late.len() < 3 {
        let what = format!("{what}{}", late.len());
        let (failed, took) =
            lockstep_participant_waiting(&what, pause_for, PeerArrives::AfterTheStep);
        assert!(
            failed,
            "a peer that never arrives must time the wait out and poison the runtime"
        );
        if took < limit {
            return;
        }
        late.push(took);
    }
    panic!("the poison must arrive within {limit:?}; three waits took {late:?}");
}

#[test]
fn a_barrier_wait_that_a_pause_outlasts_does_not_poison_the_runtime() {
    // The pause covers 0.5 s to 7.2 s and the peer arrives after it; the boundary
    // timeout is 5 s. Without the pause-aware wait the runtime would poison at 5 s.
    let (failed, _) = lockstep_participant_waiting(
        "held",
        Some(Duration::from_millis(6700)),
        PeerArrives::AfterResume(Duration::from_millis(300)),
    );
    assert!(
        !failed,
        "a peer held by a pause is not a dead peer: the wait must outlast the 5 s timeout"
    );
}

/// The negative control: nothing is paused, and the timeout is the stall it has always
/// meant. Without it the arm above proves nothing.
#[test]
fn the_same_wait_with_no_pause_poisons_the_runtime_at_the_boundary_timeout() {
    assert_poisons_within(Duration::from_millis(7500), "control", None);
}

/// The wait is only extended for a pause that overlaps it: a 300 ms pause at the start
/// leaves the next five seconds as an ordinary window. The wait owes at most one extra
/// window for the pause, then times out.
#[test]
fn a_pause_that_ended_early_does_not_excuse_a_peer_that_is_late_afterwards() {
    assert_poisons_within(
        Duration::from_secs(11),
        "early",
        Some(Duration::from_millis(300)),
    );
}

/// A free-run `PausableClock` worker paused across its shared start epoch must
/// anchor its first `Period` deadline on the frozen run clock, not on the raw
/// boot-monotonic shared epoch (which fell during the pause and would delay the
/// first tick after resume by the pre-epoch pause span).
#[test]
fn shared_start_during_startup_pause_anchors_period_on_run_clock() {
    let page = page("shared_start_pause");
    let clock: Arc<dyn Clock> = Arc::new(PausableClock::new(Arc::clone(&page)));
    let fires = Arc::new(AtomicU64::new(0));
    let mgr = manager("pause_rt_shared_start", Arc::clone(&clock));
    let (config, factories) = ticker_graph("prtssp", Arc::clone(&fires));
    let mut rt = GraphRuntime::build_live_free_run(
        config,
        factories,
        &mgr,
        Arc::clone(&clock),
        None,
        cerulion_core::MonitorWaitPolicy::off(),
        CrossProcessWiring::requirements_only(None),
    )
    .expect("build the live ticker");
    rt.attach_pause(Arc::clone(&page));

    // Pause BEFORE the shared start epoch (200ms ahead in raw wall time), so
    // the run clock stays frozen at `frozen_at` while raw wall time crosses the
    // epoch and `run_live` takes `SharedStart::OnTime`.
    page.pause();
    let frozen_at = clock.now_ns();
    let shared_epoch_ns = real_ns().saturating_add(200_000_000);
    rt.start_live_at_shared_epoch(shared_epoch_ns)
        .expect("arm shared start");

    let run = LiveRun::new(&rt);
    std::thread::scope(|s| {
        let helper = s.spawn(|| {
            let started = Instant::now();
            while !run.holds() && started.elapsed() < Duration::from_secs(30) {
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(
                run.holds(),
                "run_live must cross the shared start and enter the pause hold"
            );
            run.stop();
        });
        rt.run_live(&run.running).expect("run_live");
        helper.join().expect("helper");
    });

    assert_eq!(fires.load(Ordering::Relaxed), 0, "no tick ran while paused");
    assert_eq!(clock.now_ns(), frozen_at, "run clock stayed frozen");
    // Ticker has period_ms = 4. Seeding from raw `shared_epoch_ns` would put
    // the first deadline ~204ms ahead of the frozen run clock; seeding from the
    // run clock places it at exactly 4ms.
    assert_eq!(
        rt.live_timeout_for_test(),
        Duration::from_millis(4),
        "first Period deadline after startup pause across shared epoch must \
         sit one period (4ms) past the frozen run clock, not past raw wall epoch"
    );
    rt.shutdown();
}
