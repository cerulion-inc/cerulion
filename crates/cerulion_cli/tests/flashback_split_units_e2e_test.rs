// SPDX-License-Identifier: AGPL-3.0-only
//! **A free run whose process hosts several executor units takes a Flashback
//! checkpoint in EVERY unit**, over the real binary.
//!
//! A checkpoint of a single-unit worker forks its process. A process that runs
//! several units on several threads cannot be forked safely (the child copies one
//! thread, and a lock a sibling unit holds stays held in the copy), so each unit of
//! such a process captures on its own thread instead. This file proves the whole
//! chain reaches a user: the supervisor arms the plane for a split deployment,
//! every unit creates its own state ring, and a capture taken with
//! `cerulion flashback` carries a complete checkpoint for every rank.
//!
//! # The fixture, and the hand-written oracle
//!
//! `mpdemo` is the 3-node chain `ticker -> relay -> sink` in two process groups,
//! `p0: [ticker, relay]` and `p1: [sink]`. `relay` declares `isolate: true`, so
//! with no cost profile `p0` runs as two executor units (`p0.ticker` and
//! `p0.relay`) in one process and `p1` runs as one unit in its own. Three units,
//! one node each, so three ranks:
//!
//! * the run log has two "state arm attached without fork" lines (the two units
//!   of `p0`) and three "checkpoint state ring created" lines (one per rank);
//! * the capture's `anchor.per_rank` has exactly the keys `0`, `1` and `2`, each
//!   with `nodes == 1` and `complete == 1`, and `anchor.missing_ranks` is empty;
//! * the run is younger than its 300 s back window, so age never drops a step; when
//!   the capture also holds the run's first step on every rank (checked from the
//!   capture itself), it reads `resimmable: true` and `cerulion bag play --resim
//!   all` re-executes it from the start with exit 0; when a slow start cost it the
//!   first frame, it reads `resimmable: false` and the replay (`--resim all` for a
//!   trimmed trace, `--resim all --verify` for a step-0 trace with a missing
//!   consumed frame) is refused with exit 2.
//!
//! The positive control on the log is the supervisor's "capture plane ARMED for
//! this deployment" line, so an empty capture of stderr cannot pass the negative
//! ones: no process logs that it takes no checkpoints ("flashback checkpoints
//! are OFF", the kill switch's "Flashback is OFF for this run", or a rank's own
//! "Flashback STATE capture is OFF").
//!
//! A capture whose window begins mid run is refused, since per-rank resume is not
//! supported. How slowly the run started decides which of the two the capture is,
//! so the arm measures the window from the capture first
//! (`window_reaches_step_zero`) and asserts the verdict and the replay that match
//! it, never one fixed outcome. The measure is what the verdict judges: each rank's
//! first step boundary, and every frame a kept read consumed. A topic no node reads
//! (`sink/cmd`) is not asked for, since the verdict never asks.
//!
//! Hermetic: `CERULION_NETWORK=off`, an owned `CERULION_HOME` and
//! `CERULION_FLASHBACK_DIR`, the execution mode REMOVED from the child's
//! environment (the free-run default). `#[serial]`: the data plane and the
//! `/__cerulion/flashback` trigger channel are on the default iceoryx2 namespace.
//!
//! Prerequisites (the helpers PANIC with the exact instruction if missing):
//! `cargo build -p test_node_macro_period_cdylib -p test_node_macro_data_trigger_cdylib`
//!
//! ```bash
//! cargo test -p cerulion_cli --test flashback_split_units_e2e_test -- --test-threads=1
//! ```

#![cfg(unix)]

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use cerulion_core::flashback::{FLASHBACK_CADENCE_MS_ENV, FLASHBACK_ENV, FLASHBACK_WINDOW_MS_ENV};
use cerulion_core::trace_ring::RECORD_TYPE_STEP_BOUNDARY;
use serial_test::serial;

mod mp_support;
use mp_support::*;

/// Liveness ceilings, in seconds. Load can only delay these.
const READY_DEADLINE: Duration = Duration::from_secs(90);
/// The capture verb waits out the shipped post window (15 s) and then the bag
/// write, so its ceiling is generous by a wide margin.
const CAPTURE_COMPLETES: Duration = Duration::from_secs(240);
const EXIT_DEADLINE: Duration = Duration::from_secs(90);
const RESIM_COMPLETES: Duration = Duration::from_secs(240);

/// The run anchors every 2 s, so the 15 s post window holds several checkpoints
/// of every rank.
const ANCHOR_CADENCE_MS: &str = "2000";

/// A back window far longer than the run's age at the capture, so age never
/// drops a rank's step 0. The recorder's start can still miss it: see
/// `window_reaches_step_zero`.
const BACK_WINDOW_MS: &str = "300000";

/// The window recorder is up and holding.
const WINDOW_HELD: &str = "flashback: holding a rolling window";

/// Strip ANSI SGR escapes: the default formatter wraps each field name and its
/// `=` in their own escapes, so `key=value` is not a substring of the raw line.
fn strip_ansi(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = String::with_capacity(s.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == 0x1b && i + 1 < bytes.len() && bytes[i + 1] == b'[' {
            i += 2;
            while i < bytes.len() && !(0x40..=0x7e).contains(&bytes[i]) {
                i += 1;
            }
            i += 1;
            continue;
        }
        out.push(bytes[i] as char);
        i += 1;
    }
    out
}

/// Bounded poll for `needle` in the run's log; a run that exits first fails here.
fn wait_for_line(guard: &mut ChildGuard, stdout: &Path, stderr: &Path, needle: &str) {
    let start = Instant::now();
    loop {
        if read_file(stdout).contains(needle) || read_file(stderr).contains(needle) {
            return;
        }
        if let Ok(Some(status)) = guard.try_wait_noting() {
            panic!(
                "graph run EXITED ({status:?}) before logging {needle:?}; stderr:\n{}",
                read_file(stderr)
            );
        }
        assert!(
            start.elapsed() < READY_DEADLINE,
            "log line {needle:?} not seen within {READY_DEADLINE:?}; stderr so far:\n{}",
            read_file(stderr)
        );
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// Every `.mcap` directly under `dir`, sorted.
fn mcaps(dir: &Path) -> Vec<PathBuf> {
    let mut out: Vec<PathBuf> = std::fs::read_dir(dir)
        .map(|rd| {
            rd.filter_map(|e| e.ok().map(|e| e.path()))
                .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("mcap"))
                .collect()
        })
        .unwrap_or_default();
    out.sort();
    out
}

/// The capture's own manifest, `__cerulion/flashback.json`.
fn capture_manifest(capture: &Path) -> serde_json::Value {
    let reader = cerulion_bag::BagReader::open(capture).expect("open the capture");
    serde_json::from_slice(
        &reader
            .attachment("__cerulion/flashback.json")
            .expect("read the capture manifest")
            .expect("a capture carries its own manifest")
            .data,
    )
    .expect("the capture manifest is valid JSON")
}

/// One finished split deployment and the one capture it took.
struct SplitRun {
    /// Owns the run's directories; dropped last.
    _tmp: tempfile::TempDir,
    root: PathBuf,
    home: PathBuf,
    /// The graph prefix, which names the topics (`/<prefix>/ticker/cmd`).
    prefix: String,
    /// The run's stdout and stderr, ANSI stripped.
    log: String,
    capture: PathBuf,
}

/// Run `mpdemo` free, take ONE capture through `cerulion flashback`, stop the run
/// with SIGINT and return what it left behind.
fn run_split_deployment_and_capture() -> SplitRun {
    let tmp = tempfile::tempdir().expect("tempdir");
    let root = tmp.path().to_path_buf();
    let prefix = format!("fbsplit{}", std::process::id());
    build_mp_workspace(&root, &prefix);
    isolate_nodes(&root, "mpdemo", &["relay"]);
    let home = root.join("cerhome");
    let flashbacks = root.join("flashbacks");
    std::fs::create_dir_all(&home).unwrap();
    std::fs::create_dir_all(&flashbacks).unwrap();
    let home_str = home.to_str().expect("tempdir paths are UTF-8").to_owned();
    let flashbacks_str = flashbacks
        .to_str()
        .expect("tempdir paths are UTF-8")
        .to_owned();

    let (mut run, stdout_path, stderr_path) = spawn_graph_run_graph(
        &root,
        "mpdemo",
        false,
        &[],
        &[
            ("CERULION_HOME", &home_str),
            ("CERULION_FLASHBACK_DIR", &flashbacks_str),
            // SET, never inherited: a developer's `CERULION_FLASHBACK=off` would
            // turn every arm of this file into a refusal.
            (FLASHBACK_ENV, "on"),
            (FLASHBACK_CADENCE_MS_ENV, ANCHOR_CADENCE_MS),
            (FLASHBACK_WINDOW_MS_ENV, BACK_WINDOW_MS),
            (
                "RUST_LOG",
                "cerulion=info,cerulion_core=info,cerulion_cli_engine=info,cerulion_bagd=info",
            ),
        ],
        SpawnExecutionMode::Default,
    );
    let _bagd_guard = BagdGuard::arm();
    wait_for_line(
        &mut run,
        &stdout_path,
        &stderr_path,
        "GO signaled; deployment live",
    );
    wait_for_line(&mut run, &stdout_path, &stderr_path, WINDOW_HELD);

    // CAPTURE, through the operator's own verb. It waits out the post window
    // and prints the finished verdict, so its exit is the capture's.
    let mut flash = ChildGuard::single_process(
        Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["flashback", "--note", "split units probe"])
            .current_dir(&root)
            .env_remove("CARGO_TARGET_DIR")
            .env("CERULION_NETWORK", "off")
            .env("CERULION_HOME", &home)
            .env("CERULION_FLASHBACK_DIR", &flashbacks)
            .stdout(Stdio::from(
                std::fs::File::create(root.join("flash.stdout")).unwrap(),
            ))
            .stderr(Stdio::from(
                std::fs::File::create(root.join("flash.stderr")).unwrap(),
            ))
            .spawn()
            .expect("spawn cerulion flashback"),
    );
    let flash_status = flash
        .wait_bounded(CAPTURE_COMPLETES)
        .unwrap_or_else(|| panic!("`cerulion flashback` never returned"));
    flash.finish().assert_clean();
    assert!(
        flash_status.success(),
        "`cerulion flashback` must capture: {flash_status:?}\nstdout:\n{}\nstderr:\n{}\n\
         run log:\n{}",
        read_file(&root.join("flash.stdout")),
        read_file(&root.join("flash.stderr")),
        read_file(&stderr_path)
    );

    // Reap first, then signal: a run that exited on its own must fail here, not
    // pass a signal that landed on a zombie.
    assert!(
        run.try_wait_noting()
            .expect("polling the graph run must not fail")
            .is_none(),
        "the graph run exited on its own during the capture\nstderr:\n{}",
        read_file(&stderr_path)
    );
    signal_live_process(run.id(), libc::SIGINT);
    let status = run
        .wait_bounded(EXIT_DEADLINE)
        .expect("graph run did not exit after SIGINT");
    assert!(
        status.success(),
        "graph run must exit 0 on SIGINT, got {status:?}\nstderr:\n{}",
        read_file(&stderr_path)
    );
    run.finish().assert_clean();
    let log = strip_ansi(&format!(
        "{}\n{}",
        read_file(&stdout_path),
        read_file(&stderr_path)
    ));

    let flashbacks = root.join("flashbacks");
    let mut captures = mcaps(&flashbacks);
    assert_eq!(
        captures.len(),
        1,
        "exactly one capture in this run's own directory, got {captures:?}"
    );
    SplitRun {
        capture: captures.remove(0),
        _tmp: tmp,
        root,
        home,
        prefix,
        log,
    }
}

/// A kept read that consumed one frame: the consumer's step and the frame's
/// wire sequence, as the capture's scheduler trace names them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ConsumedRead {
    step: u64,
    sequence: u32,
}

/// The three facts `judge_resimmable` decides a from-start capture on.
struct WindowFacts {
    /// The wire sequences the window holds, per graph topic.
    held: BTreeMap<String, Vec<u32>>,
    /// The topic each rank reads and the frames its kept reads consumed.
    consumed: Vec<(String, ConsumedRead)>,
    /// Each rank's first kept step boundary.
    first_step: BTreeMap<u32, u64>,
}

/// Why the window does not replay from the run's start.
#[derive(Debug, PartialEq, Eq)]
enum WindowMiss {
    /// A rank's trace begins past step 0: the capture resumes from a checkpoint,
    /// and the verdict names the state rings.
    Steps(String),
    /// Every rank begins at step 0 but a frame a kept read consumed is not held:
    /// the verdict names the frame.
    Frames(String),
}

/// PURE: whether `facts` describe a window that replays from the run's start.
///
/// Asks what `judge_resimmable` asks of a from-start capture, in its order: the
/// authoritative rank 0 begins at step 0, the worker ranks do not begin apart
/// (`mixed_start`) and none lacks a boundary stream, and then every frame a kept
/// read consumed is held (`first_frame_gap`, the judge's own predicate). A topic
/// no node reads is never asked for: its first frame can be missing and the
/// capture is still resimmable.
fn judge_window(facts: &WindowFacts, worker_ranks: &[u32]) -> Result<(), WindowMiss> {
    use cerulion_core::flashback::resim::{first_frame_gap, mixed_start, HeldFrames, NamedFrame};
    if facts.first_step.get(&0) != Some(&0) {
        return Err(WindowMiss::Steps(format!(
            "rank 0 must begin at step 0, but its first step per rank is {:?}",
            facts.first_step
        )));
    }
    if mixed_start(&facts.first_step).is_some() {
        return Err(WindowMiss::Steps(format!(
            "the ranks begin apart: {:?}",
            facts.first_step
        )));
    }
    if let Some(rank) = worker_ranks
        .iter()
        .find(|rank| !facts.first_step.contains_key(rank))
    {
        return Err(WindowMiss::Steps(format!(
            "rank {rank} has no step boundary: {:?}",
            facts.first_step
        )));
    }
    // A writer token names one publisher, and a publisher one topic, so the
    // topic stands in for the token the recorder mints.
    let token = |topic: &str| -> u64 {
        facts
            .held
            .keys()
            .position(|held| held == topic)
            .map_or(u64::MAX, |index| index as u64)
    };
    let held: BTreeMap<u64, HeldFrames> = facts
        .held
        .iter()
        .map(|(topic, sequences)| {
            (
                token(topic),
                HeldFrames::new(topic.clone(), sequences.clone()),
            )
        })
        .collect();
    let named: Vec<NamedFrame> = facts
        .consumed
        .iter()
        .map(|(topic, read)| NamedFrame {
            step: read.step,
            writer: token(topic),
            sequence: read.sequence,
        })
        .collect();
    match first_frame_gap(&named, &held) {
        None => Ok(()),
        Some(gap) => Err(WindowMiss::Frames(format!("{gap:?}"))),
    }
}

/// Read the facts `judge_window` needs from the capture itself.
///
/// The recorder attaches its frame taps when the deployment goes live, a few
/// milliseconds before the first step, so a runner slow enough to run the first
/// step before the taps are up leaves the first frame of a topic out of the window.
/// The manifest alone cannot say which case a capture is, so the held frames come
/// from the capture's frames, the consumed ones from the kept reads of its
/// scheduler trace (the way the recorder names them), and the first steps from its
/// step boundaries.
fn read_window_facts(capture: &Path, prefix: &str) -> WindowFacts {
    use cerulion_core::trace_ring as tr;
    let reader = cerulion_bag::BagReader::open(capture).expect("open the capture");
    let mut held: BTreeMap<String, Vec<u32>> = BTreeMap::new();
    for message in reader.messages().expect("read the capture's frames") {
        let message = message.expect("a capture frame is readable");
        // The capture also carries Cerulion's own channels (`__cerulion/...`).
        if !message.topic.starts_with(&format!("/{prefix}/")) {
            continue;
        }
        let header = cerulion_core::wire::WireHeader::read_from_buf(&message.data)
            .unwrap_or_else(|| panic!("a frame on {} carries no wire header", message.topic));
        held.entry(message.topic).or_default().push(header.sequence);
    }
    // Rank 1 (`relay`) reads `ticker/cmd` and rank 2 (`sink`) reads `relay/cmd`;
    // rank 0 (`ticker`) reads nothing.
    let input_topic = |rank: u32| match rank {
        1 => format!("/{prefix}/ticker/cmd"),
        2 => format!("/{prefix}/relay/cmd"),
        other => panic!("rank {other} reads no topic in this graph"),
    };
    let mut first_step: BTreeMap<u32, u64> = BTreeMap::new();
    let mut consumed = Vec::new();
    // The producer annotation that opens a read site's writer run: a read names
    // a frame only after one (`name_consumed_frame` in the recorder).
    let mut writers: BTreeSet<(u32, u32, u16, usize)> = BTreeSet::new();
    for record in reader
        .scheduler_trace()
        .expect("read the capture's scheduler trace")
    {
        if record.record_type == RECORD_TYPE_STEP_BOUNDARY {
            let step = first_step.entry(record.rank()).or_insert(record.step);
            *step = (*step).min(record.step);
            continue;
        }
        if record.record_type != tr::RECORD_TYPE_READ_OUTCOME {
            continue;
        }
        let (input, kind, role) = tr::unpack_read_outcome_meta_full(record.global_level);
        let key = (
            record.rank(),
            record.node_idx,
            input,
            cerulion_core::read_outcome::writer_run_site(role),
        );
        let popped = tr::unpack_read_outcome_popped(record.duration_ns) > 0;
        let consumed_a_frame = match kind {
            tr::READ_OUTCOME_PRODUCER => {
                writers.insert(key);
                continue;
            }
            tr::READ_OUTCOME_TRUNCATED if popped => {
                writers.remove(&key);
                continue;
            }
            tr::READ_OUTCOME_BATCH_FRAME => true,
            tr::READ_OUTCOME_SERVED
            | tr::READ_OUTCOME_TAKEN
            | tr::READ_OUTCOME_HELD
            | tr::READ_OUTCOME_NONE
            | tr::READ_OUTCOME_DRAINED_BATCH => popped,
            _ => false,
        };
        if let (true, true, Ok(sequence)) = (
            consumed_a_frame,
            writers.contains(&key),
            u32::try_from(record.fire_time_ns),
        ) {
            consumed.push((
                input_topic(record.rank()),
                ConsumedRead {
                    step: record.step,
                    sequence,
                },
            ));
        }
    }
    WindowFacts {
        held,
        consumed,
        first_step,
    }
}

/// Whether the capture's window replays from the run's start, from the capture
/// itself. `Err` names which fact failed.
fn window_reaches_step_zero(capture: &Path, prefix: &str) -> Result<(), WindowMiss> {
    judge_window(&read_window_facts(capture, prefix), &[0, 1, 2])
}

/// The `cerulion bag play` flags that match `judge_resimmable`'s verdict.
///
/// `FrameNotHeld` models a fed `--verify` replay's `read_identity_frame_missing`
/// refusal (bare `--resim all` is not fed and re-executes a step-0 trace from the
/// start). `Ok(())` keeps bare `--resim all` because an unconsumed output topic
/// (`sink/cmd`) is not checked by `judge_resimmable` and may still miss frame 0.
fn resim_args_for_window(from_start: &Result<(), WindowMiss>) -> &'static [&'static str] {
    match from_start {
        Err(WindowMiss::Frames(_)) => &["--resim", "all", "--verify"],
        Ok(()) | Err(WindowMiss::Steps(_)) => &["--resim", "all"],
    }
}

#[test]
#[serial]
fn a_process_that_hosts_several_units_takes_a_checkpoint_in_every_unit() {
    let run = run_split_deployment_and_capture();
    let SplitRun {
        root,
        home,
        log,
        capture,
        ..
    } = &run;
    let (root, home, log) = (root.as_path(), home.as_path(), log.as_str());
    let captures = [capture.clone()];

    // ------------------------------------------------------------ the run log
    assert!(
        log.contains("Flashback capture plane ARMED for this deployment"),
        "POSITIVE CONTROL: the supervisor must arm the plane for a split deployment; \
         log:\n{log}"
    );
    // Every sentence that says a process takes no checkpoints.
    for off in [
        "flashback checkpoints are OFF",
        "Flashback is OFF for this run",
        "Flashback STATE capture is OFF",
    ] {
        assert!(
            !log.contains(off),
            "no process of a split deployment may turn its checkpoints off ({off:?}); \
             log:\n{log}"
        );
    }
    assert_eq!(
        log.matches("state arm attached without fork").count(),
        2,
        "the two units of `p0` share a process, so each is armed without fork; log:\n{log}"
    );
    assert_eq!(
        log.matches("checkpoint state ring created").count(),
        3,
        "every one of the three units creates its own state ring; log:\n{log}"
    );

    // ------------------------------------------------------- the capture's claim
    let manifest = capture_manifest(&captures[0]);
    let anchor = &manifest["anchor"];
    let per_rank: BTreeMap<String, (u64, u64)> = anchor["per_rank"]
        .as_object()
        .unwrap_or_else(|| panic!("the capture must embed a per-rank anchor block: {manifest}"))
        .iter()
        .map(|(rank, entry)| {
            let count = |key: &str| {
                entry[key]
                    .as_u64()
                    .unwrap_or_else(|| panic!("rank {rank} `{key}` is a count: {entry}"))
            };
            (rank.clone(), (count("nodes"), count("complete")))
        })
        .collect();
    let want: BTreeMap<String, (u64, u64)> = [
        ("0".to_string(), (1, 1)),
        ("1".to_string(), (1, 1)),
        ("2".to_string(), (1, 1)),
    ]
    .into_iter()
    .collect();
    assert_eq!(
        per_rank, want,
        "every unit (three ranks, one node each) must carry a complete checkpoint: {manifest}"
    );
    assert_eq!(
        anchor["missing_ranks"],
        serde_json::json!([]),
        "no rank may be missing from the checkpoint: {manifest}"
    );
    // The verdict follows the window, whichever way a slow start left it. The
    // capture is its own witness: a window that holds the run's first step on every
    // rank replays from the start; one that does not keeps the cut trace and is
    // refused, since per-rank resume is not supported.
    let from_start = window_reaches_step_zero(&captures[0], &run.prefix);
    let reason = anchor["resimmable_reason"]
        .as_str()
        .unwrap_or_else(|| panic!("a verdict states its reason: {manifest}"));
    match &from_start {
        Ok(()) => {
            assert_eq!(
                anchor["resimmable"],
                serde_json::json!(true),
                "a capture whose window reaches step 0 on every rank replays from the start: \
                 {manifest}"
            );
            assert!(
                reason.contains("step 0"),
                "the verdict names the window: {reason}"
            );
        }
        Err(missed) => {
            assert_eq!(
                anchor["resimmable"],
                serde_json::json!(false),
                "a capture whose window missed what the replay needs ({missed:?}) is not \
                 resimmable: {manifest}"
            );
            // The sentence names the fact that failed: a trace cut past step 0 needs
            // the per-rank resume, a frame a kept read consumed is named as a frame.
            let (needle, why) = match missed {
                WindowMiss::Steps(_) => ("state rings", "the per-rank resume it needs"),
                WindowMiss::Frames(_) => ("a frame", "the frame the window lacks"),
            };
            assert!(reason.contains(needle), "the refusal names {why}: {reason}");
        }
    }

    // ------------------------------------------------- the verdict, replayed
    // The replay the verdict predicts: from the start, reading no checkpoint, or a refusal.
    let resim_args = resim_args_for_window(&from_start);
    let resim_stderr = root.join("resim.stderr");
    let mut resim = ChildGuard::single_process(
        Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["bag", "play"])
            .arg(&captures[0])
            .args(resim_args)
            .current_dir(root)
            .env_remove("CARGO_TARGET_DIR")
            .env("CERULION_NETWORK", "off")
            .env("CERULION_HOME", home)
            .stdout(Stdio::from(
                std::fs::File::create(root.join("resim.stdout")).unwrap(),
            ))
            .stderr(Stdio::from(std::fs::File::create(&resim_stderr).unwrap()))
            .spawn()
            .expect("spawn cerulion bag play --resim"),
    );
    let resim_status = resim
        .wait_bounded(RESIM_COMPLETES)
        .unwrap_or_else(|| panic!("`cerulion bag play --resim` never returned"));
    resim.finish().assert_clean();
    match &from_start {
        Ok(()) => assert_eq!(
            resim_status.code(),
            Some(0),
            "`cerulion bag play --resim all` re-executes the capture from the start\nstderr:\n{}",
            read_file(&resim_stderr)
        ),
        Err(missed) => assert_eq!(
            resim_status.code(),
            Some(2),
            "`cerulion bag play {}` refuses (exit 2) a capture whose window missed what \
             the replay needs ({missed:?})\nstderr:\n{}",
            resim_args.join(" "),
            read_file(&resim_stderr)
        ),
    }
}

// ---------------------------------------------------------------------------
// The window precondition, against hand-written captures. `relay` reads
// `ticker/cmd` and `sink` reads `relay/cmd`; nothing reads `sink/cmd`.
// ---------------------------------------------------------------------------

fn seqs(range: std::ops::Range<u32>) -> Vec<u32> {
    range.collect()
}

fn reads(topic: &str, steps_and_sequences: &[(u64, u32)]) -> Vec<(String, ConsumedRead)> {
    steps_and_sequences
        .iter()
        .map(|&(step, sequence)| (topic.to_string(), ConsumedRead { step, sequence }))
        .collect()
}

/// A window with every rank at step 0 and every consumed frame held, which each
/// test then breaks in one place.
fn whole_window() -> WindowFacts {
    let mut consumed = reads("/p/ticker/cmd", &[(0, 0), (1, 1), (2, 2)]);
    consumed.extend(reads("/p/relay/cmd", &[(0, 0), (1, 1), (2, 2)]));
    WindowFacts {
        held: BTreeMap::from([
            ("/p/ticker/cmd".to_string(), seqs(0..10)),
            ("/p/relay/cmd".to_string(), seqs(0..10)),
            ("/p/sink/cmd".to_string(), seqs(0..10)),
        ]),
        consumed,
        first_step: BTreeMap::from([(0, 0), (1, 0), (2, 0)]),
    }
}

#[test]
#[serial]
fn a_window_holding_every_consumed_frame_replays_from_the_start() {
    assert_eq!(judge_window(&whole_window(), &[0, 1, 2]), Ok(()));
}

#[test]
#[serial]
fn a_topic_no_node_reads_may_miss_its_first_frame() {
    let mut facts = whole_window();
    facts.held.insert("/p/sink/cmd".to_string(), seqs(3..10));
    assert_eq!(
        judge_window(&facts, &[0, 1, 2]),
        Ok(()),
        "`sink/cmd` is read by no node, so `judge_resimmable` never asks for its frame 0"
    );
}

#[test]
#[serial]
fn a_consumed_frame_the_taps_missed_is_a_frame_gap() {
    let mut facts = whole_window();
    facts.held.insert("/p/ticker/cmd".to_string(), seqs(1..10));
    assert!(
        matches!(judge_window(&facts, &[0, 1, 2]), Err(WindowMiss::Frames(_))),
        "`relay` read `ticker/cmd` sequence 0 at step 0 and the window lacks it"
    );
}

#[test]
#[serial]
fn a_consumed_frame_lost_mid_window_is_a_frame_gap() {
    let mut facts = whole_window();
    facts
        .held
        .insert("/p/relay/cmd".to_string(), vec![0, 2, 3, 4]);
    assert!(
        matches!(judge_window(&facts, &[0, 1, 2]), Err(WindowMiss::Frames(_))),
        "`sink` read `relay/cmd` sequence 1 at step 1 and the window lost it"
    );
}

#[test]
#[serial]
fn a_topic_with_no_held_frame_at_all_is_a_frame_gap() {
    let mut facts = whole_window();
    facts.held.remove("/p/relay/cmd");
    assert!(matches!(
        judge_window(&facts, &[0, 1, 2]),
        Err(WindowMiss::Frames(_))
    ));
}

#[test]
#[serial]
fn a_rank_that_begins_past_step_zero_is_a_step_miss() {
    for first_step in [
        BTreeMap::from([(0, 0), (1, 3), (2, 0)]),
        BTreeMap::from([(0, 3), (1, 3), (2, 3)]),
        BTreeMap::from([(0, 0), (1, 0)]),
        BTreeMap::new(),
    ] {
        let mut facts = whole_window();
        facts.first_step = first_step.clone();
        assert!(
            matches!(judge_window(&facts, &[0, 1, 2]), Err(WindowMiss::Steps(_))),
            "first steps {first_step:?} are not a from-start window"
        );
    }
}

#[test]
#[serial]
fn a_step_miss_is_named_before_a_frame_gap() {
    let mut facts = whole_window();
    facts.first_step = BTreeMap::from([(0, 5), (1, 5), (2, 5)]);
    facts.held.insert("/p/ticker/cmd".to_string(), seqs(4..10));
    assert!(
        matches!(judge_window(&facts, &[0, 1, 2]), Err(WindowMiss::Steps(_))),
        "the judge resumes a trace cut past step 0 and never asks for the frames"
    );
}

#[test]
#[serial]
fn the_window_judgement_is_deterministic() {
    let mut facts = whole_window();
    facts.held.insert("/p/ticker/cmd".to_string(), seqs(1..10));
    assert_eq!(
        judge_window(&facts, &[0, 1, 2]),
        judge_window(&facts, &[0, 1, 2])
    );
}

#[test]
#[serial]
fn frame_gap_uses_verified_resim_while_start_and_step_miss_use_bare_resim() {
    assert_eq!(resim_args_for_window(&Ok(())), &["--resim", "all"]);
    assert_eq!(
        resim_args_for_window(&Err(WindowMiss::Steps("rank 1".to_string()))),
        &["--resim", "all"]
    );
    assert_eq!(
        resim_args_for_window(&Err(WindowMiss::Frames("gap".to_string()))),
        &["--resim", "all", "--verify"]
    );
}
