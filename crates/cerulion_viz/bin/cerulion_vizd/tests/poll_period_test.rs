// SPDX-License-Identifier: AGPL-3.0-only
//! The frame-drain loop's PERIOD: measured, then paced.
//!
//! **Why the observable exists.** A measurement of the desk chain found the
//! frame's SHM residency between netd's re-inject and vizd's drain to be
//! **11.8 ms p50 / 19.4 ms p90** against **78 µs** of actual work. Residency is
//! produced by one loop, so those two order statistics imply its period
//! (`p50 = 0.5T` ⇒ `T ≈ 23.6 ms`, `p90 = 0.9T` ⇒ `T ≈ 21.6 ms`) against a
//! nominal [`DEFAULT_POLL_INTERVAL`] of 16 ms. That is an **inference**, and it
//! has a second candidate explanation (contention on the daemon's state lock
//! with the control plane) which order statistics alone cannot separate from a
//! post-work fixed sleep. The period register measures the quantity directly instead of
//! resting the pacing on the inference.
//!
//! **What the deadline ticker does.** `std::thread::sleep(poll_interval)` taken AFTER
//! the loop's work makes the effective period `interval + work`, never
//! `interval`. A deadline ticker (`sleep` until the next grid point, catch-up
//! clamped) recovers the difference. It changes only WHEN the loop wakes, never
//! what it drains or in what order.
//!
//! **Assertion discipline (the load-robustness lesson).** Contention can only push a
//! period UP, so:
//! * a CEILING on a period is load-UNSAFE in general — every ceiling here is
//!   taken over the **minimum** of several samples, which a loaded runner can
//!   only invert by stalling *every* sampled iteration;
//! * a FLOOR on a period is load-safe, but the deadline ticker's on-grid resume
//!   can legitimately produce ONE short period after a stall, so floors here are
//!   taken over the **median**, never the minimum;
//! * the anti-hardcode oracle is DISTINCTNESS, not a magic number — a wall
//!   measurement varies between iterations, a constant does not.
//!
//! Sampling is bounded by a deadline but ends on evidence, so a pause cannot
//! turn a short window into an empty or unrepresentative sample.
//!
//! Hermetic: an isolated per-test SHM root + a unique temp socket + a memory
//! Rerun sink, with the [`DemandPlane`] injected so no `cerulion-netd` is
//! spawned and no LAN state reaches a verdict ⇒ parallel-safe, no `#[serial]`.

#![cfg(unix)]

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerulion_core::clock::VirtualClock;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::{MaxSliceLen, WireHeader};
use cerulion_viz::schema_registry::builtin_walker;
use cerulion_viz::sink::SinkState;
use cerulion_viz::worker::VizLogWorker;
use cerulion_vizd::daemon::{start_with_demand_plane, DemandPlane, RunningDaemon};
use cerulion_vizd::DEFAULT_POLL_INTERVAL;

// ── Harness ─────────────────────────────────────────────────────────────────

/// A demand plane that refuses everything: this file measures the LOCAL drain
/// loop, and an inert plane keeps `cerulion-netd` (and whatever robot is on the
/// desk's LAN) out of every number reported here.
struct NoNetdPlane;

impl DemandPlane for NoNetdPlane {
    fn demand(&self, _robot: &str, _topic: &str, _schema_hash: u64) -> Result<(), String> {
        Err("hermetic test: no netd".to_string())
    }
    fn release(&self, _robot: &str, _topic: &str) -> Result<(), String> {
        Ok(())
    }
    fn query_catalog(&self, _robot: &str) -> Result<Vec<cerulion_core::CatalogReply>, String> {
        Ok(Vec::new())
    }
    fn query_catalog_all(&self) -> Result<Vec<cerulion_core::CatalogReply>, String> {
        Ok(Vec::new())
    }
    fn query_schema(
        &self,
        _robot: &str,
        _requested: &str,
    ) -> Result<Vec<cerulion_core::SchemaReply>, String> {
        Ok(Vec::new())
    }
}

fn temp_socket(tag: &str) -> (PathBuf, PathBuf) {
    use std::sync::atomic::AtomicU64;
    static N: AtomicU64 = AtomicU64::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("{tag}_{}_{n}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("mk tempdir");
    (dir.join("vizd.sock"), dir)
}

fn isolated_transport(node_name: &str) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: node_name.to_string(),
            clock: Arc::new(VirtualClock::new()),
            subscriber_buffer_size: 16,
            network: None,
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("init isolated transport")
}

fn memory_worker(recording_id: &str) -> VizLogWorker {
    let (rec, _storage) = rerun::RecordingStreamBuilder::new("vizd")
        .recording_id(recording_id)
        .memory()
        .expect("memory sink");
    VizLogWorker::spawn(rec, builtin_walker(), SinkState::new()).expect("spawn worker")
}

/// A daemon plus the temp dir keeping its socket alive.
struct Harness {
    daemon: RunningDaemon,
    socket: PathBuf,
    _dir: PathBuf,
    manager: Arc<TransportManager>,
}

fn start(tag: &str, poll_interval: Duration) -> Harness {
    let manager = isolated_transport(tag);
    let (socket, dir) = temp_socket(tag);
    let daemon = start_with_demand_plane(
        socket.clone(),
        poll_interval,
        Arc::clone(&manager),
        memory_worker(tag),
        builtin_walker(),
        None, // a memory sink hosts no endpoint
        Arc::new(NoNetdPlane),
    )
    .expect("daemon starts");
    Harness {
        daemon,
        socket,
        _dir: dir,
        manager,
    }
}

/// A background `geometry_msgs/Vector3` publisher at ~100 Hz — a REAL producer
/// on a REAL iceoryx2 service (Principle #13), so the "busy" measurement is of
/// the drain loop doing its actual work, not of an empty pass.
struct Publisher {
    stop: Arc<AtomicBool>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl Publisher {
    fn spawn(mgr: Arc<TransportManager>, topic: &str) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let stop_c = Arc::clone(&stop);
        let seq = AtomicU32::new(0);
        // The port is created on THIS thread, so `spawn` returning IS the service
        // being discoverable (the `vizd_e2e_test::Publisher::spawn` precedent).
        let mut publisher = mgr
            .create_publisher(topic, MaxSliceLen::const_new(1 << 16), 0)
            .unwrap_or_else(|e| panic!("producer attaches on '{topic}': {e}"));
        let handle = std::thread::spawn(move || {
            while !stop_c.load(Ordering::Relaxed) {
                let s = seq.fetch_add(1, Ordering::Relaxed);
                let _ = publisher.publish_raw(&vector3_frame(s));
                std::thread::sleep(Duration::from_millis(10));
            }
        });
        Publisher {
            stop,
            handle: Some(handle),
        }
    }
}

impl Drop for Publisher {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

/// A `geometry_msgs/Vector3` wire frame: the 40-byte header + three f64s.
fn vector3_frame(seq: u32) -> Vec<u8> {
    use native_ros2_messages::geometry_msgs::Vector3;
    let mut buf = vec![0u8; WireHeader::SIZE + 24];
    let header = WireHeader {
        schema_hash: <Vector3 as cerulion_core::message::ShmMessage>::SCHEMA_HASH,
        total_size: buf.len() as u32,
        offset_table_offset: 0,
        offset_table_count: 0,
        sequence: seq,
        timestamp_ns: 10_000_000 * (seq as u64 + 1),
        step_tag: cerulion_core::wire::StepTag::UNTAGGED,
    };
    header.write_to_buf(&mut buf);
    for (i, v) in [seq as f64, 2.0, 3.0].iter().enumerate() {
        let at = WireHeader::SIZE + i * 8;
        buf[at..at + 8].copy_from_slice(&v.to_le_bytes());
    }
    buf
}

/// A minimal control client: read the banner, then line request → line response.
struct Client {
    writer: UnixStream,
    reader: BufReader<UnixStream>,
}

impl Client {
    fn connect(socket: &std::path::Path) -> Self {
        let deadline = Instant::now() + TEST_TIMEOUT;
        let stream = loop {
            match UnixStream::connect(socket) {
                Ok(s) => break s,
                Err(_) if Instant::now() < deadline => {
                    std::thread::sleep(Duration::from_millis(10))
                }
                Err(e) => panic!("connect {}: {e}", socket.display()),
            }
        };
        stream
            .set_read_timeout(Some(TEST_TIMEOUT))
            .expect("read timeout");
        stream
            .set_write_timeout(Some(TEST_TIMEOUT))
            .expect("write timeout");
        let writer = stream.try_clone().expect("clone");
        let mut reader = BufReader::new(stream);
        let mut banner = String::new();
        reader.read_line(&mut banner).expect("banner");
        Client { writer, reader }
    }

    fn request(&mut self, line: &str) -> serde_json::Value {
        writeln!(self.writer, "{line}").expect("write");
        let mut resp = String::new();
        self.reader.read_line(&mut resp).expect("read");
        serde_json::from_str(&resp).expect("json")
    }
}

// ── Sampling ────────────────────────────────────────────────────────────────

const TEST_TIMEOUT: Duration = Duration::from_secs(30);
const MIN_SAMPLES: usize = 12;
// Leave room for sustained timer wake lag before it consumes a whole grid step.
const SLOW_POLL_INTERVAL: Duration = Duration::from_millis(250);

fn sample_periods(daemon: &RunningDaemon) -> Stats {
    sample_periods_until(daemon, MIN_SAMPLES, || true)
}

/// Collect at least `min_samples` newly changed readings and let the caller
/// wait for its workload as well. Seed `last` from the current register value
/// so a stale reading taken before the workload started cannot enter `seen`.
/// A pause may hide writes to this last-value register; keep sampling afterward
/// instead of assuming a fixed number of writes.
fn sample_periods_until(
    daemon: &RunningDaemon,
    min_samples: usize,
    workload_observed: impl Fn() -> bool,
) -> Stats {
    let deadline = Instant::now() + TEST_TIMEOUT;
    let mut seen = Vec::new();
    let mut last = daemon.poll_loop_period_ns();
    loop {
        let value = daemon.poll_loop_period_ns();
        if value != 0 && value != last {
            seen.push(value);
            last = value;
        }
        if (seen.len() >= min_samples && workload_observed()) || Instant::now() >= deadline {
            break;
        }
        std::thread::sleep(Duration::from_micros(500));
    }
    assert!(
        seen.len() >= min_samples,
        "only {} changed period sample(s) in {TEST_TIMEOUT:?} (need {min_samples}, last: {last} ns); \
         the poll loop must report a changing measurement",
        seen.len()
    );
    Stats::of(seen)
}

/// Wait for the first nonzero measurement so a dead register fails separately
/// from one that reports a constant.
fn await_first_period(daemon: &RunningDaemon) {
    let deadline = Instant::now() + TEST_TIMEOUT;
    while daemon.poll_loop_period_ns() == 0 {
        assert!(
            Instant::now() < deadline,
            "the drain loop reported no period within {TEST_TIMEOUT:?}; \
             the poll thread did not start or never stored a measurement"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// min / median / max / mean, in milliseconds, for reporting AND for the
/// direction-aware assertions (see the module header).
struct Stats {
    n: usize,
    min_ns: u64,
    median_ns: u64,
    max_ns: u64,
    mean_ns: u64,
}

impl Stats {
    fn of(mut periods: Vec<u64>) -> Stats {
        assert!(!periods.is_empty(), "no periods sampled");
        periods.sort_unstable();
        let n = periods.len();
        Stats {
            n,
            min_ns: periods[0],
            median_ns: periods[n / 2],
            max_ns: periods[n - 1],
            mean_ns: (periods.iter().map(|v| *v as u128).sum::<u128>() / n as u128) as u64,
        }
    }

    fn report(&self, label: &str) -> String {
        format!(
            "{label}: n={} min={:.3}ms median={:.3}ms mean={:.3}ms max={:.3}ms",
            self.n,
            self.min_ns as f64 / 1e6,
            self.median_ns as f64 / 1e6,
            self.mean_ns as f64 / 1e6,
            self.max_ns as f64 / 1e6,
        )
    }
}

// ── The observable ────────────────────────────────────────────────

/// The loop reports a nonzero period that changes between passes. A constant
/// fails the sampler, including one that merely echoes the configured interval.
/// The minimum also has to be within a generous ceiling of the interval: a
/// pause can inflate an individual reading, so we use the fastest one.
#[test]
fn the_drain_loop_reports_its_own_measured_period() {
    let h = start("observable", DEFAULT_POLL_INTERVAL);
    await_first_period(&h.daemon);

    let stats = sample_periods(&h.daemon);
    println!(
        "poll period [idle, configured {:?}] {}",
        DEFAULT_POLL_INTERVAL,
        stats.report("period")
    );

    let ceiling_ns = DEFAULT_POLL_INTERVAL.as_nanos() as u64 * 20;
    assert!(
        stats.min_ns < ceiling_ns,
        "the FASTEST reported period was {:.3}ms against a configured {:?} \
         (ceiling {:.0}ms) — every sampled iteration stalled, or the observable is \
         not measuring this loop. {}",
        stats.min_ns as f64 / 1e6,
        DEFAULT_POLL_INTERVAL,
        ceiling_ns as f64 / 1e6,
        stats.report("period"),
    );
}

/// The periods must separate at half the slow interval: a median floor for the
/// slow daemon and a minimum ceiling for the fast one. Give the fast daemon room
/// for sustained wake lag without letting both configurations report fast periods.
#[test]
fn the_reported_period_tracks_the_configured_interval() {
    const FAST: Duration = Duration::from_millis(16);
    const SLOW: Duration = SLOW_POLL_INTERVAL;

    let fast = start("cfgfast", FAST);
    let slow = start("cfgslow", SLOW);
    await_first_period(&fast.daemon);
    await_first_period(&slow.daemon);

    let fast_stats = sample_periods(&fast.daemon);
    let slow_stats = sample_periods(&slow.daemon);
    println!(
        "poll period [config tracking, {FAST:?} vs {SLOW:?}] {} | {}",
        fast_stats.report("fast"),
        slow_stats.report("slow")
    );

    assert!(
        slow_stats.median_ns >= (SLOW.as_nanos() as u64) / 2,
        "a daemon configured at {SLOW:?} reported a MEDIAN period of {:.3}ms — the \
         observable is not tracking its configuration. {}",
        slow_stats.median_ns as f64 / 1e6,
        slow_stats.report("slow")
    );
    assert!(
        fast_stats.min_ns < (SLOW.as_nanos() as u64) / 2,
        "a daemon configured at {FAST:?} never reported a period below {:.0}ms — \
         the observable is not tracking its configuration. {}",
        (SLOW.as_nanos() as f64 / 2.0) / 1e6,
        fast_stats.report("fast")
    );
}

/// Measure the loop with a live publisher and attached topic. Require the
/// topic's frame count to advance while sampling: attachment can succeed even
/// when the poll loop never drains, since schema resolution has its own tap.
#[test]
fn the_reported_period_covers_the_loops_real_drain_work() {
    let h = start("busy", DEFAULT_POLL_INTERVAL);
    let topic = "/vel";
    let _pub = Publisher::spawn(Arc::clone(&h.manager), topic);

    let mut client = Client::connect(&h.socket);
    let att = client.request(&format!(
        r#"{{"id":1,"method":"attach","topic":"{topic}"}}"#
    ));
    assert_eq!(
        att["ok"].as_bool(),
        Some(true),
        "the topic must attach so the drain loop has real work: {att}"
    );

    await_first_period(&h.daemon);
    // Wait for the first drained frame after attach so pre-attach idle periods
    // cannot satisfy the busy-loop minimum ceiling.
    let first_frame_deadline = Instant::now() + TEST_TIMEOUT;
    while h.daemon.poll_loop_frames_drained() == 0 {
        assert!(
            Instant::now() < first_frame_deadline,
            "the drain loop drained no frames for {topic} within {TEST_TIMEOUT:?} after attach"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
    let frames_before = h.daemon.poll_loop_frames_drained();
    let stats = sample_periods_until(&h.daemon, MIN_SAMPLES, || {
        h.daemon.poll_loop_frames_drained() > frames_before
    });

    // There is only one tap. Use the aggregate counter to wait without taking
    // the state lock, then verify delivery for the specific topic via status.
    let status = client.request(r#"{"id":2,"method":"status"}"#);
    let st = status["topics"]
        .as_array()
        .and_then(|a| {
            a.iter()
                .find(|e| e.get("topic").and_then(|t| t.as_str()) == Some(topic))
        })
        .unwrap_or_else(|| panic!("attached topic must appear in status: {status}"));
    let frames = st["frames"].as_u64().unwrap_or(0);
    assert!(
        frames > frames_before,
        "the drain loop did not drain any frames for {topic} while sampling \
         (started at {frames_before}, got {frames}): {st}"
    );

    let drained = frames - frames_before;
    println!(
        "poll period [busy: 1 attached topic @~100Hz, configured {:?}, \
         {drained} frames drained] {}",
        DEFAULT_POLL_INTERVAL,
        stats.report("period")
    );

    let ceiling_ns = DEFAULT_POLL_INTERVAL.as_nanos() as u64 * 20;
    assert!(
        stats.min_ns < ceiling_ns,
        "the FASTEST reported period on a BUSY loop was {:.3}ms against a configured \
         {:?} (ceiling {:.0}ms). {}",
        stats.min_ns as f64 / 1e6,
        DEFAULT_POLL_INTERVAL,
        ceiling_ns as f64 / 1e6,
        stats.report("period"),
    );
}

// ── The deadline ticker ───────────────────────────────────────────

/// A fixed post-work sleep waits at least one interval on every pass. A grid
/// wait can make up the previous pass's excess lag and produce a shorter
/// period. Use an interval wider than sustained wake lag so missed grid steps
/// do not mask that correction. The median floor separately rejects a spin.
#[test]
fn the_drain_loop_is_paced_to_a_grid_not_to_a_fixed_sleep_after_its_work() {
    let interval = SLOW_POLL_INTERVAL;
    let h = start("ticker", interval);
    await_first_period(&h.daemon);

    let stats = sample_periods(&h.daemon);
    println!(
        "poll period [deadline ticker, configured {interval:?}] {}",
        stats.report("period")
    );

    let interval_ns = interval.as_nanos() as u64;
    assert!(
        stats.min_ns < interval_ns,
        "no sampled period was below the configured {interval:?}. A fixed \
         post-work sleep cannot return early; sustained wake lag longer than \
         the interval can also mask grid correction. {}",
        stats.report("period")
    );

    let floor_ns = interval_ns * 4 / 5;
    assert!(
        stats.median_ns >= floor_ns,
        "the median period was below the {:.1}ms floor for {interval:?}; \
         the loop is running faster than its interval and may be spinning. {}",
        floor_ns as f64 / 1e6,
        stats.report("period")
    );
}

/// Inject enough work to miss every deadline, then check that the late arm
/// still waits. A long interval separates the injected work from timer lag so
/// runner contention alone cannot supply the overrun stimulus.
#[test]
fn a_persistently_late_drain_loop_still_yields_on_every_pass() {
    const MIN_PASSES: u64 = 8;

    let interval = SLOW_POLL_INTERVAL;
    let h = start("overrun", interval);
    await_first_period(&h.daemon);

    let injected = interval * 2;
    h.daemon
        .inject_poll_work_for_test(injected.as_nanos() as u64);

    let before_sleepless = h.daemon.poll_loop_sleepless_passes();
    let before_late = h.daemon.poll_loop_late_passes();
    let before_iters = h.daemon.poll_loop_iterations();
    // Keep the injector armed until both the pass and sample counts are met.
    let stats = sample_periods_until(&h.daemon, MIN_PASSES as usize, || {
        h.daemon.poll_loop_iterations() - before_iters >= MIN_PASSES
    });
    // Read iterations first here and last above so a pause between counter
    // reads cannot exclude late waits for passes that were counted.
    let iters = h.daemon.poll_loop_iterations() - before_iters;
    let late = h.daemon.poll_loop_late_passes() - before_late;
    let sleepless = h.daemon.poll_loop_sleepless_passes() - before_sleepless;
    h.daemon.inject_poll_work_for_test(0);

    println!(
        "poll period [sustained overrun: {injected:?}/pass, configured {interval:?}] \
         iterations={iters} late={late} sleepless={sleepless} | {}",
        stats.report("period")
    );

    assert!(
        iters >= MIN_PASSES,
        "only {iters} passes in {TEST_TIMEOUT:?}; need {MIN_PASSES} to check sustained overrun"
    );
    // Allow a pass that was in flight when injection started and a final pass
    // that has been counted but has not reached its wait yet.
    assert!(
        late + 2 >= iters,
        "only {late} of {iters} passes reached the already-late arm; \
         the injected work did not drive the loop into sustained overrun"
    );
    let period_floor_ns = injected.as_nanos() as u64 * 3 / 4;
    assert!(
        stats.median_ns >= period_floor_ns,
        "the median period during overrun was below the {:.1}ms floor for {injected:?} \
         of injected work per pass. {}",
        period_floor_ns as f64 / 1e6,
        stats.report("period")
    );
    assert_eq!(
        sleepless, 0,
        "the drain loop skipped its wait on {sleepless} of {iters} passes with \
         {injected:?} of work per pass; plan_tick_sleep must floor its already-late arm"
    );
}
