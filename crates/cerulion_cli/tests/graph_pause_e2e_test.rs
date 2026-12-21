// SPDX-License-Identifier: AGPL-3.0-only
//! END-TO-END coverage of `cerulion graph pause` and `cerulion graph resume` over
//! the REAL binary: spawn a recorded `graph run`, pause it for five seconds, resume
//! it, stop it, and read what the bag says happened.
//!
//! # What is pinned
//!
//! 1. **A pause leaves no gap and no burst in a recording.** The ticker publishes
//!    every 50 ms. Across a five-second pause the recorded timestamps of its
//!    frames stay contiguous (the largest gap between two consecutive frames is a
//!    fraction of the pause, not the pause), and no two frames land on top of each
//!    other when the run resumes (the burst that follows a stopped process). The
//!    frame count also stands still for the whole hold.
//! 2. **The counter-test: stopping the run's processes does leave the gap.** The
//!    same run, with `SIGSTOP` and `SIGCONT` sent to every process of the run in
//!    place of the verbs, records a gap about as long as the stop. It is what
//!    makes the assertion above able to fail.
//! 3. **Every executor unit of every process of a multi-process run is held**,
//!    free-run (the default, with `relay` declaring `isolate: true` so a process
//!    hosts two units) and lockstep, and the lockstep run is not poisoned by a
//!    pause longer than its five-second boundary timeout.
//! 4. **The state is reported.** `run.json` carries `"paused": true` while the run
//!    is held and `"paused": false` after, and a repeat of a verb succeeds and says
//!    "already".
//! 5. **The exit codes.** 4 for a run that is not running, 1 for a run that cannot
//!    be paused (virtual time has no clock to stop), 2 for a missing argument.
//!
//! Harness follows `mp_record_e2e_test.rs` (tempdir workspace, prebuilt fixture
//! cdylibs, redirected child logs, bounded waits, `#[serial]`, unique prefixes).
//! Prerequisite, as for that file:
//! `cargo build -p test_node_macro_period_cdylib -p test_node_macro_data_trigger_cdylib`
//!
//! Runs on the GLOBAL iceoryx2 namespace (the production `graph run` path has no
//! isolation seam), so the verbs always address a run by its full run id, read from
//! the run's own `run.json` in an isolated `CERULION_HOME`, never by graph name.

#![cfg(not(target_os = "macos"))]
// WAIVED WHOLE on macOS: upstream iceoryx2 0.10.0 defect 2034. Every arm here
// spawns a `cerulion` child that loads plugin nodes, and the multi-process arms ask
// that supervisor for further event resources after the load, which fails on macOS
// (measured: both multi-process arms refused to pre-create their first topic). The
// whole binary is gated rather than those arms for the reason stated once in
// `cerulion_core/tests/upstream_waivers_test.rs`. Runs normally on Linux.
#![cfg(unix)]

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use cerulion_bag::BagReader;
use serial_test::serial;

mod mp_support;
use mp_support::*;

/// How long every run in this file is held.
const PAUSE: Duration = Duration::from_secs(5);

/// The largest gap between two consecutive frames that a five-second pause may
/// leave: half the pause. A hold that was not a stop of the clock leaves the whole
/// pause (five seconds and a tenth, measured); the wake interval a paused graph can
/// overshoot by is two orders of magnitude under this.
const MAX_ALLOWED_GAP_NS: u64 = PAUSE.as_nanos() as u64 / 5;

/// Two consecutive frames closer than this are a BURST: the ticker is 50 ms, so a
/// healthy pair is tens of milliseconds apart, and the burst a stopped process
/// produces on resume lands four frames within five.
const BURST_GAP_NS: u64 = 5_000_000;

/// What the verbs were given and what they said.
struct VerbOutcome {
    code: Option<i32>,
    stdout: String,
    stderr: String,
}

/// Run `cerulion graph <verb> <target>` with its output captured.
fn graph_verb(home: &Path, verb: &str, target: &str) -> VerbOutcome {
    let out = Command::new(env!("CARGO_BIN_EXE_cerulion"))
        .args(["graph", verb, target])
        .env("CERULION_HOME", home)
        .env("CERULION_NETWORK", "off")
        .env("NO_COLOR", "1")
        .stdin(Stdio::null())
        .output()
        .expect("spawn cerulion graph pause|resume");
    VerbOutcome {
        code: out.status.code(),
        stdout: String::from_utf8_lossy(&out.stdout).into_owned(),
        stderr: String::from_utf8_lossy(&out.stderr).into_owned(),
    }
}

/// The run id a `graph run` wrote into its (isolated) run directory, polled until it
/// appears.
fn wait_for_run_id(home: &Path, timeout: Duration) -> String {
    let start = Instant::now();
    while start.elapsed() < timeout {
        if let Ok(runs) = std::fs::read_dir(home.join("runs")) {
            for dir in runs.flatten() {
                if let Ok(bytes) = std::fs::read(dir.path().join("run.json")) {
                    if let Ok(doc) = serde_json::from_slice::<serde_json::Value>(&bytes) {
                        if let Some(id) = doc["run_id"].as_str() {
                            return id.to_string();
                        }
                    }
                }
            }
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    panic!("no run.json appeared under {}", home.display());
}

/// `"paused"` as the run's `run.json` says it right now (`None` when the key is
/// absent).
fn manifest_paused(home: &Path) -> Option<bool> {
    let runs = std::fs::read_dir(home.join("runs")).ok()?;
    let dir = runs.flatten().next()?;
    let bytes = std::fs::read(dir.path().join("run.json")).ok()?;
    let doc: serde_json::Value = serde_json::from_slice(&bytes).ok()?;
    doc.get("paused").and_then(serde_json::Value::as_bool)
}

/// The consecutive-frame spacing of one topic in a finalized bag.
#[derive(Debug)]
struct Spacing {
    frames: usize,
    max_gap_ns: u64,
    /// How many consecutive frame pairs are closer than [`BURST_GAP_NS`].
    coincident_pairs: usize,
}

fn spacing(bag: &Path, topic: &str) -> Spacing {
    let reader = BagReader::open(bag).expect("open bag");
    let (msgs, completeness) = reader.recover_messages().expect("recover messages");
    assert!(
        completeness.is_finalized(),
        "the bag must be finalized, got {completeness:?}"
    );
    let mut times: Vec<u64> = msgs
        .iter()
        .filter(|m| m.topic == topic)
        .map(|m| m.log_time)
        .collect();
    times.sort_unstable();
    assert!(times.len() >= 20, "{topic}: only {} frames", times.len());
    let gaps: Vec<u64> = times.windows(2).map(|w| w[1] - w[0]).collect();
    Spacing {
        frames: times.len(),
        max_gap_ns: gaps.iter().copied().max().expect("gaps"),
        coincident_pairs: gaps.iter().filter(|g| **g <= BURST_GAP_NS).count(),
    }
}

/// `s` with ANSI CSI escape sequences removed: a styled `key=value` field opens
/// with an escape, so its key is found only once the escapes are gone.
fn strip_ansi(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut chars = s.chars();
    while let Some(c) = chars.next() {
        if c != '\u{1b}' {
            out.push(c);
            continue;
        }
        // CSI: ESC '[', parameter and intermediate bytes, then a final byte in
        // 0x40..=0x7e. Anything else after ESC is dropped with the ESC.
        if chars.next() == Some('[') {
            for f in chars.by_ref() {
                if ('\u{40}'..='\u{7e}').contains(&f) {
                    break;
                }
            }
        }
    }
    out
}

/// The `key=` field of every line of `log` that carries `needle`, sorted. `log`
/// is plain text (see [`strip_ansi`]).
fn fields_of(log: &str, needle: &str, key: &str) -> Vec<String> {
    let mut out: Vec<String> = log
        .lines()
        .filter(|line| line.contains(needle))
        .filter_map(|line| {
            line.split_whitespace()
                .find_map(|tok| tok.strip_prefix(key)?.strip_prefix('='))
        })
        .map(str::to_string)
        .collect();
    out.sort();
    out
}

/// The scheduler state letter of `pid` (`R`, `S`, `T`...), read from
/// `/proc/<pid>/stat`; `None` once the process is gone.
fn process_state(pid: u32) -> Option<char> {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    // `pid (comm) state ...`: the command name may hold spaces and parentheses,
    // so the state is the first field after the LAST `)`.
    stat.rsplit_once(')')?
        .1
        .split_whitespace()
        .next()?
        .chars()
        .next()
}

/// Send `sig` to every process of the run. `graph run` leads its own process
/// group (the harness spawns it as a group leader) and the worker processes it
/// spawns join that group, so the signal reaches the nodes whichever process runs
/// them; bagd leads a group of its own and keeps recording.
fn signal_run_processes(run: &Recorded, sig: libc::c_int) {
    let pgid = run.guard.id();
    assert!(pgid > 1, "refusing to signal process group {pgid}");
    // SAFETY: killpg(2) on the run's own process group; no memory is touched.
    let rc = unsafe { libc::killpg(pgid as libc::pid_t, sig) };
    assert_eq!(
        rc,
        0,
        "killpg({pgid}, {sig}): {}",
        std::io::Error::last_os_error()
    );
}

/// Reaps the bagd THIS run started, whatever point the run reached. bagd runs in its
/// own process group, so a panic that kills the run would otherwise orphan it.
///
/// Armed before the spawn with the run's own recordings directory, and it decides
/// only when dropped: every bag in that directory names its recorder by the bag's
/// unique filename, which is looked up THEN, so the guard never acts on a stale
/// process group (a recorder that already exited is simply not found) and never on
/// a recorder another test started, whatever order the two spawned in.
struct RunBagd {
    recordings: PathBuf,
}

impl Drop for RunBagd {
    fn drop(&mut self) {
        let Ok(entries) = std::fs::read_dir(&self.recordings) else {
            return;
        };
        for bag in entries.filter_map(Result::ok) {
            let Ok(out) = Command::new("pgrep")
                .arg("-f")
                .arg(bag.file_name())
                .output()
            else {
                continue;
            };
            let pids = String::from_utf8_lossy(&out.stdout)
                .lines()
                .filter_map(|l| l.trim().parse::<libc::pid_t>().ok())
                .filter(|pid| *pid > 1)
                .collect::<Vec<_>>();
            for pid in pids {
                // SAFETY: killpg(2) on the recorder's own process group (pgid == pid,
                // it is spawned with process_group(0)); no memory is touched.
                unsafe {
                    libc::killpg(pid, libc::SIGKILL);
                }
            }
        }
    }
}

/// A recorded run in flight: its guard, bag, run id and isolated home.
struct Recorded {
    guard: ChildGuard,
    _bagd: RunBagd,
    /// Held so the workspace outlives the run.
    _tmp: tempfile::TempDir,
    stderr_path: PathBuf,
    bag: PathBuf,
    run_id: String,
    home: PathBuf,
}

impl Recorded {
    fn home_of(tmp: &tempfile::TempDir) -> PathBuf {
        tmp.path().join("home")
    }

    /// Start a recorded run of `mpdemo`, each node of `isolate` declaring
    /// `isolate: true`.
    fn start(prefix: &str, extra: &[&str], mode: SpawnExecutionMode, isolate: &[&str]) -> Self {
        let tmp = tempfile::tempdir().unwrap();
        build_mp_workspace(tmp.path(), prefix);
        isolate_nodes(tmp.path(), "mpdemo", isolate);
        let home = Self::home_of(&tmp);
        std::fs::create_dir_all(&home).unwrap();
        let home_str = home.display().to_string();
        let bagd = RunBagd {
            recordings: tmp.path().join("recordings"),
        };
        let (guard, _stdout, stderr_path) = spawn_graph_run_graph(
            tmp.path(),
            "mpdemo",
            true,
            extra,
            &[("CERULION_HOME", home_str.as_str())],
            mode,
        );
        let bag = wait_for_bag(&tmp.path().join("recordings"), Duration::from_secs(90))
            .unwrap_or_else(|| {
                panic!(
                    "bagd never created the bag\nstderr:\n{}",
                    read_file(&stderr_path)
                )
            });
        let run_id = wait_for_run_id(&home, Duration::from_secs(30));
        let run = Self {
            guard,
            _bagd: bagd,
            _tmp: tmp,
            stderr_path,
            bag,
            run_id,
            home,
        };
        // Wait for the run to be stepping and recording, so every arm pauses a run
        // that is demonstrably live.
        let topic = format!("/{prefix}/ticker/cmd");
        wait_for_bag_state(
            &run.bag,
            "the ticker's first frames",
            RECORDED_WINDOW_TIMEOUT,
            |snap| snap.frames_on(&topic) >= 10,
        );
        run
    }

    fn frames_on(&self, topic: &str) -> usize {
        bag_snapshot(&self.bag).map_or(0, |s| s.frames_on(topic))
    }

    /// Frames already recorded on `topic`, and the step boundaries already recorded
    /// for each of `ranks` in order, read from one snapshot of the bag. Panics when
    /// the bag or, with ranks asked for, its scheduler trace cannot be read, so an
    /// unreadable bag never passes as a count of zero.
    fn progress(&self, topic: &str, ranks: &[u32]) -> (usize, Vec<usize>) {
        let snap = bag_snapshot(&self.bag).expect("the bag is readable mid-run");
        if !ranks.is_empty() {
            assert!(
                snap.trace_error.is_none(),
                "the scheduler trace is readable mid-run: {:?}",
                snap.trace_error
            );
        }
        let steps = ranks
            .iter()
            .map(|rank| snap.boundaries_for_rank(*rank))
            .collect();
        (snap.frames_on(topic), steps)
    }

    /// Stop the run with the production Ctrl-C and return its log.
    fn stop(&mut self) -> String {
        send_signal(self.guard.id(), libc::SIGINT);
        let status = self
            .guard
            .wait_bounded(Duration::from_secs(90))
            .expect("the run did not exit after SIGINT");
        let log = read_file(&self.stderr_path);
        assert!(
            status.success(),
            "the run must exit 0 on SIGINT, got {status:?}\nlog:\n{log}"
        );
        log
    }

    fn assert_no_gap_no_burst(&self, topic: &str) -> Spacing {
        let s = spacing(&self.bag, topic);
        assert!(
            s.max_gap_ns < MAX_ALLOWED_GAP_NS,
            "{topic}: a pause must leave no gap in the recording, but the largest gap between \
             two frames is {} ms (limit {} ms); {s:?}",
            s.max_gap_ns / 1_000_000,
            MAX_ALLOWED_GAP_NS / 1_000_000
        );
        // The burst a stopped process makes on resume lands four frames within five
        // milliseconds: three coincident pairs. One pair can appear on a host that
        // stalls a step for a whole tick, with or without a pause, so a single pair
        // is not a burst.
        assert!(
            s.coincident_pairs <= 1,
            "{topic}: resuming must not burst, but {} frame pairs are within {} ns of each \
             other; {s:?}",
            s.coincident_pairs,
            BURST_GAP_NS
        );
        s
    }
}

/// Pause the run, hold it for [`PAUSE`], resume it, and wait for it to publish on
/// `topic` again. The verbs' own output is checked on the way.
///
/// Every rank in `ranks` must also record no step boundary during the hold and at
/// least twenty after the resume: its step counter stands still while paused and
/// moves again once resumed.
fn pause_hold_resume(run: &Recorded, topic: &str, hold: Duration, ranks: &[u32]) {
    let first = graph_verb(&run.home, "pause", &run.run_id);
    assert_eq!(first.code, Some(0), "pause: {}", first.stderr);
    assert!(
        first.stdout.contains("is now paused"),
        "the verb says what it did: {}",
        first.stdout
    );
    assert_eq!(
        manifest_paused(&run.home),
        Some(true),
        "run.json must say the run is paused"
    );
    let again = graph_verb(&run.home, "pause", &run.run_id);
    assert_eq!(
        again.code,
        Some(0),
        "a repeated pause succeeds: {}",
        again.stderr
    );
    assert!(
        again.stdout.contains("already paused"),
        "a repeated pause says so: {}",
        again.stdout
    );

    // The hold publishes NOTHING: once the run has reached its boundary and the bag
    // has caught up, the frame count stands still until the resume. Without this a
    // runtime that ignored the page could keep publishing and still satisfy the
    // spacing assertions that follow.
    const SETTLE: Duration = Duration::from_secs(2);
    assert!(hold > SETTLE, "the hold must outlast the settle");
    std::thread::sleep(SETTLE);
    let (held_start, steps_start) = run.progress(topic, ranks);
    std::thread::sleep(hold - SETTLE);
    let (held_end, steps_end) = run.progress(topic, ranks);
    assert_eq!(
        steps_end, steps_start,
        "a paused run must step no rank, but the step boundaries recorded for ranks {ranks:?} \
         went from {steps_start:?} to {steps_end:?} during the hold"
    );
    assert_eq!(
        held_end, held_start,
        "{topic}: a paused run must publish nothing, but the bag grew from {held_start} to \
         {held_end} frames during the hold"
    );

    let resumed = graph_verb(&run.home, "resume", &run.run_id);
    assert_eq!(resumed.code, Some(0), "resume: {}", resumed.stderr);
    assert!(
        resumed.stdout.contains("is now running"),
        "the verb says what it did: {}",
        resumed.stdout
    );
    assert_eq!(
        manifest_paused(&run.home),
        Some(false),
        "run.json must say the run is no longer paused"
    );
    let again = graph_verb(&run.home, "resume", &run.run_id);
    assert_eq!(
        again.code,
        Some(0),
        "a repeated resume succeeds: {}",
        again.stderr
    );
    assert!(again.stdout.contains("already running"), "{}", again.stdout);

    // The run publishes and steps again: waited for in the bag, not slept.
    let (before, steps_before) = run.progress(topic, ranks);
    wait_for_bag_state(
        &run.bag,
        "the ticker publishing and every rank stepping again after the resume",
        RECORDED_WINDOW_TIMEOUT,
        |snap| {
            snap.frames_on(topic) >= before + 20
                && ranks
                    .iter()
                    .zip(&steps_before)
                    .all(|(rank, n)| snap.boundaries_for_rank(*rank) >= n + 20)
        },
    );
}

/// Arm 1: a single-process recorded run, paused for five seconds.
#[test]
#[serial]
fn a_pause_leaves_no_gap_and_no_burst_in_a_single_process_recording() {
    let prefix = "gpe2ea";
    let mut run = Recorded::start(
        prefix,
        &["--single-process"],
        SpawnExecutionMode::Default,
        &[],
    );
    let topic = format!("/{prefix}/ticker/cmd");

    pause_hold_resume(&run, &topic, PAUSE, &[]);
    let log = run.stop();
    assert!(
        log.contains("run paused at a step boundary") && log.contains("run resumed"),
        "the run logs the hold it took; log was:\n{log}"
    );
    let s = run.assert_no_gap_no_burst(&topic);
    eprintln!("single-process spacing: {s:?}");
    assert!(
        s.frames >= 40,
        "frames published before and after the pause are both in the bag: {s:?}"
    );
}

/// Arm 2: the counter-test. `SIGSTOP` and `SIGCONT` in place of the verbs leave the
/// gap the verbs exist to remove. Without this arm, arm 1's assertion could pass
/// for a reason that has nothing to do with the pause.
///
/// The stop goes to every process of the run, as a terminal's job-control stop
/// does: this graph is one executor unit and runs in the `graph run` process,
/// but a `--single-process` run on the real clock whose nodes split into
/// several units runs them in one worker process beside `graph run`, where
/// stopping `graph run` alone would leave the nodes stepping.
#[test]
#[serial]
fn stopping_the_process_instead_of_pausing_it_leaves_the_gap() {
    let prefix = "gpe2eb";
    let mut run = Recorded::start(
        prefix,
        &["--single-process"],
        SpawnExecutionMode::Default,
        &[],
    );
    let topic = format!("/{prefix}/ticker/cmd");

    let mut stopped = vec![run.guard.id()];
    stopped.extend_from_slice(run.guard.note_workers());
    signal_run_processes(&run, libc::SIGSTOP);
    // Every process the nodes can run in is stopped before the hold is timed
    // (read from `/proc`, so on Linux).
    let deadline = Instant::now() + Duration::from_secs(2);
    while cfg!(target_os = "linux") && stopped.iter().any(|pid| process_state(*pid) != Some('T')) {
        assert!(
            Instant::now() < deadline,
            "SIGSTOP to the run's process group must stop every process of the run, but \
             the states of {stopped:?} are {:?}",
            stopped
                .iter()
                .map(|p| process_state(*p))
                .collect::<Vec<_>>()
        );
        std::thread::sleep(Duration::from_millis(20));
    }
    std::thread::sleep(PAUSE);
    signal_run_processes(&run, libc::SIGCONT);
    let before = run.frames_on(&topic);
    wait_for_bag_state(
        &run.bag,
        "the ticker publishing again after SIGCONT",
        RECORDED_WINDOW_TIMEOUT,
        |snap| snap.frames_on(&topic) >= before + 20,
    );
    run.stop();

    let s = spacing(&run.bag, &topic);
    eprintln!("SIGSTOP spacing (processes stopped: {stopped:?}): {s:?}");
    assert!(
        s.max_gap_ns >= 4_500_000_000,
        "stopping the run's processes {stopped:?} for five seconds must show as a gap of about \
         five seconds in the recording (that is the fault a pause removes), got {} ms; {s:?}",
        s.max_gap_ns / 1_000_000
    );
}

/// Arm 3: a multi-process run on the free-run default. Every executor unit of both
/// worker processes is held, and every node's recorded stream is contiguous across
/// the pause.
///
/// Each unit runs its own live loop and takes the pause on its own. The workspace
/// has no profile, so each process would be one unit; `relay` declares
/// `isolate: true`, so p0 runs the ticker and the relay as two units
/// (`p0.ticker`, `p0.relay`) and p1 runs the sink as one (`p1`). The expected
/// units are written out here, not read from the run's log, so a run whose p0
/// starts one unit fails this arm.
#[test]
#[serial]
fn a_pause_holds_every_worker_of_a_free_run_deployment() {
    let prefix = "gpe2ec";
    let mut run = Recorded::start(prefix, &[], SpawnExecutionMode::Default, &["relay"]);
    let ticker = format!("/{prefix}/ticker/cmd");

    pause_hold_resume(&run, &ticker, PAUSE, &[]);
    let log = strip_ansi(&run.stop());
    assert_eq!(
        fields_of(&log, "worker live loop starting", "group"),
        ["p0.relay", "p0.ticker", "p1"],
        "p0 starts two units and p1 one; log was:\n{log}"
    );
    let unit_graphs = ["mpdemo_p0.relay", "mpdemo_p0.ticker", "mpdemo_p1"];
    assert_eq!(
        fields_of(&log, "run paused at a step boundary", "graph"),
        unit_graphs,
        "EVERY unit of BOTH workers holds, once; log was:\n{log}"
    );
    assert_eq!(
        fields_of(&log, "run resumed", "graph"),
        unit_graphs,
        "EVERY unit of BOTH workers resumes, once; log was:\n{log}"
    );
    for node in ["ticker", "relay", "sink"] {
        let s = run.assert_no_gap_no_burst(&format!("/{prefix}/{node}/cmd"));
        eprintln!("free-run {node} spacing: {s:?}");
    }
}

/// Arm 4: a lockstep deployment held for longer than its five-second boundary
/// timeout. The workers wait at a barrier for each other, so a pause that outlasts
/// the timeout must not read as a dead peer.
#[test]
#[serial]
fn a_pause_longer_than_the_barrier_timeout_does_not_poison_a_lockstep_run() {
    let prefix = "gpe2ed";
    let mut run = Recorded::start(prefix, &[], SpawnExecutionMode::Lockstep, &[]);
    let ticker = format!("/{prefix}/ticker/cmd");

    // Both workers' step counters stand still for the hold and move after it. A
    // worker can take the pause at the top of its loop, or inside a step it began
    // an instant before the pause, standing at that step's barrier for the whole
    // hold without logging it. A rank records a step boundary when it begins a
    // step, so either way it records none while held.
    pause_hold_resume(&run, &ticker, Duration::from_secs(7), &[0, 1]);
    let log = run.stop();
    assert!(
        !log.contains("barrier boundary wait timed out")
            && !log.contains("barrier mid-level wait timed out"),
        "a held lockstep run must not be poisoned by its own pause; log was:\n{log}"
    );
    run.assert_no_gap_no_burst(&ticker);
}

/// Arm 5: the verbs' exit codes.
#[test]
#[serial]
fn the_verbs_exit_4_for_a_run_that_is_not_running_and_2_for_a_missing_argument() {
    let ghost = "0x00000000000000000000000000000001";
    let empty_home = tempfile::tempdir().unwrap();
    for verb in ["pause", "resume"] {
        let out = graph_verb(empty_home.path(), verb, ghost);
        assert_eq!(
            out.code,
            Some(4),
            "{verb} of a run that is not running exits 4: {}",
            out.stderr
        );
        assert!(
            out.stderr.contains("is not running"),
            "the message says why: {}",
            out.stderr
        );
    }
    for verb in ["pause", "resume"] {
        let out = Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["graph", verb])
            .env("CERULION_NETWORK", "off")
            .output()
            .expect("spawn");
        assert_eq!(
            out.status.code(),
            Some(2),
            "{verb} without a run is a usage error"
        );
    }
}

/// Arm 6: a run on virtual time has no clock to stop, so it has no pause page, and the
/// verb says so rather than pretending.
#[test]
#[serial]
fn a_virtual_time_run_cannot_be_paused_and_the_verb_says_why() {
    let tmp = tempfile::tempdir().unwrap();
    build_mp_workspace(tmp.path(), "gpe2ee");
    let home = Recorded::home_of(&tmp);
    std::fs::create_dir_all(&home).unwrap();
    let home_str = home.display().to_string();
    let (mut guard, _out, stderr_path) = spawn_graph_run_graph(
        tmp.path(),
        "mpdemo",
        false,
        &["--single-process", "--time-source", "virtual"],
        &[("CERULION_HOME", home_str.as_str())],
        SpawnExecutionMode::Default,
    );
    let run_id = wait_for_run_id(&home, Duration::from_secs(60));
    // Let the run register in the live-run registry.
    std::thread::sleep(Duration::from_secs(2));

    let out = graph_verb(&home, "pause", &run_id);
    assert_eq!(
        out.code,
        Some(1),
        "a run with no pause page is refused with exit 1: {}",
        out.stderr
    );
    assert!(
        out.stderr.contains("no pause page") && out.stderr.contains("virtual"),
        "the refusal names the cause: {}",
        out.stderr
    );
    assert_eq!(
        manifest_paused(&home),
        None,
        "a refused verb must not write the manifest"
    );
    send_signal(guard.id(), libc::SIGINT);
    let status = guard
        .wait_bounded(Duration::from_secs(60))
        .unwrap_or_else(|| panic!("the run did not stop\nlog:\n{}", read_file(&stderr_path)));
    assert!(status.success(), "{status:?}");
}

fn parse_run_id_hex(run_id_str: &str) -> u128 {
    u128::from_str_radix(run_id_str.trim_start_matches("0x"), 16)
        .unwrap_or_else(|e| panic!("bad run_id '{run_id_str}': {e}"))
}

fn assert_pause_page_unlinked(tag: &str) {
    use cerulion_core::pause_page::MappedPausePage;

    let err = MappedPausePage::open_unowned(tag)
        .expect_err("graceful exit must unlink this run's /cer_pau_ pause page");
    assert_eq!(err.kind(), std::io::ErrorKind::NotFound, "{err}");

    #[cfg(target_os = "linux")]
    {
        let shm_file = cerulion_core::pause_page::pause_page_shm_name(tag)
            .trim_start_matches('/')
            .to_string();
        assert!(
            !Path::new("/dev/shm").join(&shm_file).exists(),
            "/dev/shm/{shm_file} must not remain after graceful exit"
        );
    }
}

#[cfg(target_os = "linux")]
fn dev_shm_cer_entries() -> std::collections::BTreeSet<String> {
    std::fs::read_dir("/dev/shm")
        .expect("read /dev/shm")
        .filter_map(Result::ok)
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|name| name.starts_with("cer_"))
        .collect()
}

/// Arm 7: a graceful single-process live `graph run` (real clock) unlinks its
/// `/cer_pau_<hex>` POSIX SHM object on SIGINT exit even though
/// `TransportManager`'s process-global `OnceLock` retains `PausableClock`.
#[test]
#[serial]
fn graceful_single_process_live_exit_unlinks_pause_page() {
    use cerulion_core::pause_page::{pause_tag_for_run, MappedPausePage};

    let tmp = tempfile::tempdir().unwrap();
    build_mp_workspace(tmp.path(), "gpe2e7");
    let home = Recorded::home_of(&tmp);
    std::fs::create_dir_all(&home).unwrap();
    let home_str = home.display().to_string();
    let (mut guard, _out, stderr_path) = spawn_graph_run_graph(
        tmp.path(),
        "mpdemo",
        false,
        &["--single-process", "--local", "--no-rings"],
        &[("CERULION_HOME", home_str.as_str())],
        SpawnExecutionMode::Default,
    );
    let run_id_str = wait_for_run_id(&home, Duration::from_secs(60));
    let tag = pause_tag_for_run(parse_run_id_hex(&run_id_str));

    // Wait until the live run has created its pause page (proving the control).
    let start = Instant::now();
    while MappedPausePage::open_unowned(&tag).is_err() {
        assert!(
            start.elapsed() < Duration::from_secs(30),
            "pause page for run {run_id_str} never appeared\nlog:\n{}",
            read_file(&stderr_path)
        );
        std::thread::sleep(Duration::from_millis(50));
    }

    send_signal(guard.id(), libc::SIGINT);
    let status = guard
        .wait_bounded(Duration::from_secs(60))
        .unwrap_or_else(|| panic!("the run did not stop\nlog:\n{}", read_file(&stderr_path)));
    assert!(
        status.success(),
        "expected clean exit 0, got {status:?}\nlog:\n{}",
        read_file(&stderr_path)
    );
    guard.finish().assert_clean();

    assert_pause_page_unlinked(&tag);
}

/// Arm 8: a graceful single-process `graph run --record` unlinks its
/// `/cer_pau_<hex>` pause page on SIGINT exit.
#[test]
#[serial]
fn graceful_single_process_record_exit_unlinks_pause_page() {
    use cerulion_core::pause_page::{pause_tag_for_run, MappedPausePage};

    let mut run = Recorded::start(
        "gpe2e8",
        &["--single-process", "--local"],
        SpawnExecutionMode::Default,
        &[],
    );
    let tag = pause_tag_for_run(parse_run_id_hex(&run.run_id));
    assert!(
        MappedPausePage::open_unowned(&tag).is_ok(),
        "control: single-process --record must hold a live pause page while running"
    );

    run.stop();
    run.guard.finish().assert_clean();

    assert_pause_page_unlinked(&tag);
}

/// Arm 9: a graceful default multi-process `graph run --record` unlinks the
/// supervisor's `/cer_pau_<hex>` pause page on SIGINT exit.
#[test]
#[serial]
fn graceful_multiprocess_record_exit_unlinks_pause_page() {
    use cerulion_core::pause_page::{pause_tag_for_run, MappedPausePage};

    let mut run = Recorded::start("gpe2e9", &["--local"], SpawnExecutionMode::Default, &[]);
    let tag = pause_tag_for_run(parse_run_id_hex(&run.run_id));
    assert!(
        MappedPausePage::open_unowned(&tag).is_ok(),
        "control: multi-process --record must hold a live pause page while running"
    );

    run.stop();
    run.guard.finish().assert_clean();

    assert_pause_page_unlinked(&tag);
}

/// Arm 10: a clean `graph run --record` stopped with SIGINT followed by two
/// `cerulion bag play --resim all --verify` runs leaves no `/cer_pau_<hex>`
/// pause page behind (the by-design `cer_resim_` slot management segment is
/// pinned separately by `replay_cli_test`).
#[test]
#[serial]
fn record_plus_two_resims_leaves_no_pause_page() {
    use cerulion_core::pause_page::{pause_tag_for_run, MappedPausePage};

    #[cfg(target_os = "linux")]
    let before_cer = dev_shm_cer_entries();

    let mut run = Recorded::start("gpe2ea", &["--local"], SpawnExecutionMode::Default, &[]);
    let tag = pause_tag_for_run(parse_run_id_hex(&run.run_id));
    assert!(
        MappedPausePage::open_unowned(&tag).is_ok(),
        "control: recorded run must hold a live pause page while running"
    );

    run.stop();
    run.guard.finish().assert_clean();

    for attempt in 1..=2 {
        let out = Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["bag", "play"])
            .arg(&run.bag)
            .args(["--resim", "all", "--verify"])
            .current_dir(run._tmp.path())
            .env("CERULION_HOME", &run.home)
            .env("CERULION_NETWORK", "off")
            .env("NO_COLOR", "1")
            .env_remove("CARGO_TARGET_DIR")
            .stdin(Stdio::null())
            .output()
            .expect("spawn cerulion bag play --resim");
        assert!(
            out.status.success(),
            "resim #{attempt} must exit 0, got {:?}\nstdout:\n{}\nstderr:\n{}",
            out.status,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
    }

    assert_pause_page_unlinked(&tag);

    let leftover_run_dirs: Vec<PathBuf> = std::fs::read_dir(run.home.join("runs"))
        .into_iter()
        .flatten()
        .filter_map(Result::ok)
        .map(|e| e.path())
        .collect();
    assert!(
        leftover_run_dirs.is_empty(),
        "record + resims must leave no run directory under CERULION_HOME/runs: {leftover_run_dirs:?}"
    );

    #[cfg(target_os = "linux")]
    {
        let after_cer = dev_shm_cer_entries();
        let new_cer: Vec<&String> = after_cer.difference(&before_cer).collect();
        let new_pause_pages: Vec<&&String> = new_cer
            .iter()
            .filter(|name| name.starts_with("cer_pau_"))
            .collect();
        // `cer_resim_` slot lock/management files are left by design for slot
        // reuse (pinned by `two_resims_in_a_row_reuse_one_slot_and_leave_one_namespaces_files`);
        // only `cer_pau_` entries are forbidden here.
        assert!(
            new_pause_pages.is_empty(),
            "no new cer_pau_ pause page may remain in /dev/shm after record + two resims; \
             new cer_pau_={new_pause_pages:?}, all new cer_ entries={new_cer:?}"
        );
    }
}
